"""Hardware and capture service for the desktop station (no GUI dependencies)."""
from __future__ import annotations

import asyncio
import base64
import json
import math
import os
import shutil
import signal
import time
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
from pathlib import Path

from capture_common import _atomic, _filename, _payload, positions, utc_now
from pine2_ble import find_pine, CHARACTERISTIC_UUID

ZABER_TRAVEL_MM = 1500.0
ZABER_POSITION_TOLERANCE_MM = 0.5
ZABER_TARGET_UPDATE_MM = 1.0


class CaptureInbox:
    def __init__(self):
        self.queue = asyncio.Queue(maxsize=8)

    async def recv(self):
        item = await self.queue.get()
        if isinstance(item, Exception):
            raise item
        return item


class CaptureJob:
    def __init__(self, capture_id, directory):
        self.capture_id = capture_id
        self.directory = directory
        self.accept_upload = True
        self.uploaded = False
        self.metadata = None
        self.reset_attempt()

    def reset_attempt(self):
        loop = asyncio.get_running_loop()
        self.exposed = loop.create_future()
        self.ready = loop.create_future()
        self.result = loop.create_future()
        self.uploaded = False
        self.metadata = None


def scan_positions(start, end, step, limit=1000):
    if not all(math.isfinite(x) for x in (start, end, step)) or step <= 0:
        raise ValueError("Positions must be finite and step must be positive")
    if math.ceil(abs(end - start) / step) + 1 > limit:
        raise ValueError(f"Scan exceeds {limit} photos; increase the step")
    return positions(start, end, step, limit)


class Station:
    def __init__(self, emit, demo=False):
        self.emit = emit
        self.demo = demo
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="zaber")
        self.pine = None
        self.pine_address = None
        self.zaber = None
        self.zaber_port = None
        self.zaber_homed = False
        self.zaber_device_min_mm = 0.
        self.zaber_device_max_mm = ZABER_TRAVEL_MM
        self.zaber_travel_mm = ZABER_TRAVEL_MM
        self.axis = None
        self.phone = None
        self.preview_phone = None
        self.inbox = CaptureInbox()
        self.motor_ports = (1, 2)
        self.position = {"pine1": 0., "pine2": 0., "zaber": 0.}
        self.references = {}
        self.pine_targets = {"pine1": None, "pine2": None}
        self.pine_commanded_targets = {"pine1": None, "pine2": None}
        self.demands = {}
        self.last_detection_errors = {}
        self.connected = set()
        self.scan = None
        self.scan_active = False
        self.pass_continue_future = None
        self.capture_decisions = {}
        self.capture_jobs = {}
        self.active_upload = None
        self.manual_pass_campaign = None
        self.loop_demo_task = None
        self.loop_demo_running = False
        self.loop_demo_starting = False
        self.reference_task = None
        self.detecting = False
        self.homing = False
        self.pine_lock = asyncio.Lock()
        self.notifications = asyncio.Queue()
        self.buffer = ""
        self.zaber_speed = 0.
        self.zaber_target = None
        self.zaber_tracking = False
        self.zaber_velocity_jog = False
        self.zaber_target_updated = 0.
        self.zaber_configured_speed = None
        self.zaber_last_commanded_target = None
        self.zaber_force_target_update = False
        self.motion_epoch = 0
        self.speeds = {"pine1": 1, "pine2": 1, "zaber": 10.}
        self.tml_client = None
        self.tml_available = bool(demo)
        self.tml_enabled = False
        self.tml_target_speed_rpm = 0.0
        self._tml_link_poll_at = 0.0
        self.tml_process = None
        self.tml_process_managed = False
        self.tml_process_external = False
        self.tml_output_task = None
        self.tml_wait_task = None

    def status(self, message):
        self.emit("status", message)

    def zaber_device_to_station_mm(self, position_mm):
        """Reflect device coordinates because the Zaber is mounted end-for-end."""
        return self.zaber_device_max_mm - float(position_mm)

    def zaber_station_to_device_mm(self, position_mm):
        return self.zaber_device_max_mm - float(position_mm)

    async def set_camera_setting(self, settings):
        if not self.phone:
            raise RuntimeError("GridCapture is not connected")
        await self.phone.send(json.dumps({"type": "camera_settings", "settings": settings}))

    async def serial(self, function, *args, **kwargs):
        import functools
        return await asyncio.get_running_loop().run_in_executor(
            self.pool, functools.partial(function, *args, **kwargs))

    async def start(self, host, port):
        import websockets
        self.server = await websockets.serve(self.phone_client, host, port, max_size=100*1024*1024)
        self.mdns = None
        try:
            from zeroconf import ServiceInfo, Zeroconf, IPVersion
            import ipaddress
            import socket
            from zeroconf.utils.ip_addresses import get_all_addresses
            packed = list({socket.inet_aton(address) for address in get_all_addresses()
                           if ipaddress.ip_address(address).version == 4
                           and ipaddress.ip_address(address).is_private
                           and not ipaddress.ip_address(address).is_loopback})
            if packed:
                service_name = "GridCapture Control._gridsim-control._tcp.local."
                info = ServiceInfo("_gridsim-control._tcp.local.", service_name,
                    addresses=packed, port=self.server.sockets[0].getsockname()[1],
                    properties={"path": "/", "protocol": "websocket"},
                    server=socket.gethostname().split(".")[0] + ".local.")
                self.mdns = Zeroconf(ip_version=IPVersion.V4Only)
                self.mdns.register_service(info)
                self.emit("station_ready", True)
                self.status("Bonjour discovery active: GridCapture can connect automatically")
            else:
                self.emit("station_ready", False)
                self.status("No LAN IPv4 address for Bonjour; use manual iPhone address")
        except Exception as exc:
            self.emit("station_ready", False)
            self.status(f"Bonjour unavailable ({exc}); use manual iPhone address")
        self.ticker = asyncio.create_task(self.tick())
        self.watchdog = asyncio.create_task(self.watch_deadman())
        if self.demo:
            self.emit("tml_link", True)
        else:
            try:
                from tml_ros_bridge import TmlRosBridge
                self.tml_client = TmlRosBridge(self.emit)
                self.emit("tml_link", self.tml_client.available)
            except Exception as exc:
                self.status(f"TML ROS connection unavailable: {exc}")
                self.emit("tml_link", False)
        self.status(f"Listening for GridCapture on port {port}" + (" — DEMO: simulated motors" if self.demo else ""))

    async def phone_client(self, socket, _path=None):
        request_path = (_path or getattr(socket, "path", None) or
                        getattr(getattr(socket, "request", None), "path", None))
        if request_path in {"/preview", "/preview/"}:
            await self.preview_client(socket)
            return
        if self.phone is not None:
            await socket.close(code=1013, reason="An iPhone is already connected")
            return
        self.phone = socket
        self.inbox = CaptureInbox()
        self.emit("phone", True)
        try:
            await socket.send(json.dumps({"type": "hello", "mode": "control-station"}))
            async for raw in socket:
                if isinstance(raw, str):
                    message = json.loads(raw)
                    # Keep compatibility with GridCapture builds that still send
                    # the preview on the control websocket.
                    if message.get("type") == "preview":
                        self.emit_preview(message)
                        continue
                    if message.get("type") == "camera_state":
                        self.emit("camera_state", message)
                        continue
                    if message.get("type") in {"capture_exposed", "capture_ready",
                                                "capture_upload_start", "capture_result"}:
                        await self.handle_capture_message(raw)
                        continue
                if isinstance(raw, bytes) and self.active_upload is not None:
                    await self.handle_capture_message(raw)
                    continue
        finally:
            self.phone = None
            self.emit("phone", False)
            await self.stop()
            self.status("iPhone disconnected")

    async def preview_client(self, socket):
        if self.preview_phone is not None:
            await self.preview_phone.close(code=1013, reason="Replacing camera preview stream")
        self.preview_phone = socket
        try:
            async for raw in socket:
                if not isinstance(raw, str):
                    continue
                message = json.loads(raw)
                if message.get("type") in {"capture_exposed", "capture_ready"}:
                    await self.handle_capture_message(raw)
                    continue
                if message.get("type") != "preview":
                    continue
                self.emit_preview(message)
        finally:
            if self.preview_phone is socket:
                self.preview_phone = None

    def emit_preview(self, message):
        try:
            data = base64.b64decode(message.get("jpeg", ""), validate=True)
        except (ValueError, TypeError):
            return
        if 0 < len(data) <= 2_000_000:
            self.emit("preview", data)

    async def handle_capture_message(self, raw):
        if isinstance(raw, bytes):
            upload = self.active_upload
            if upload is None:
                return
            upload["parts"].append(raw)
            if len(upload["parts"]) < 2:
                return
            self.active_upload = None
            header, job, (photo, metadata) = upload["header"], upload["job"], upload["parts"]
            photo = _payload(photo, header.get("photo_size"), header.get("photo_sha256"), "photo")
            metadata = _payload(metadata, header.get("metadata_size"), header.get("metadata_sha256"), "metadata")
            if job is None or not job.accept_upload:
                return
            photo_name = _filename(header.get("photo_filename"), ".jpg")
            metadata_name = _filename(header.get("metadata_filename"), ".json")
            _atomic(job.directory / "images" / photo_name, photo)
            _atomic(job.directory / "metadata" / metadata_name, metadata)
            try:
                job.metadata = json.loads(metadata)
            except (UnicodeDecodeError, json.JSONDecodeError):
                job.metadata = None
            job.uploaded = True
            self.emit("capture_saved", {"capture_id": job.capture_id,
                                        "image_path": str(job.directory / "images" / photo_name),
                                        "metadata_path": str(job.directory / "metadata" / metadata_name),
                                        "pass_index": (job.metadata or {}).get("pass_index")})
            return

        message = json.loads(raw)
        capture_id = message.get("capture_id")
        job = self.capture_jobs.get(capture_id)
        kind = message.get("type")
        if kind in {"capture_exposed", "capture_ready"}:
            future = getattr(job, "exposed" if kind == "capture_exposed" else "ready", None)
            if future is not None and not future.done():
                future.set_result(True)
        elif kind == "capture_upload_start":
            self.active_upload = {"header": message, "job": job, "parts": []}
            # Older GridCapture builds do not send explicit exposure/ready
            # signals. Upload starts only after the local JPEG is captured and
            # saved, so it is a safe backwards-compatible motion trigger.
            if job is not None:
                for future in (job.exposed, job.ready):
                    if not future.done():
                        future.set_result(True)
        elif kind == "capture_result" and job is not None and not job.result.done():
            if message.get("success") and not job.uploaded:
                job.result.set_exception(RuntimeError("iPhone reported success without a complete upload"))
                return
            if message.get("success") and job.metadata:
                camera = job.metadata.get("camera") or {}
                message["actual_image_width"] = camera.get("image_width")
                message["actual_image_height"] = camera.get("image_height")
                selected = camera.get("selected_resolution") or {}
                message["requested_image_width"] = selected.get("width")
                message["requested_image_height"] = selected.get("height")
            job.result.set_result(message)

    def notify(self, _, data):
        self.buffer += bytes(data).decode("ascii", errors="replace")
        while ">" in self.buffer:
            frame, self.buffer = self.buffer.split(">", 1)
            self.notifications.put_nowait(frame.strip() + ">")
        self.buffer = self.buffer[-4096:]

    async def pine_command(self, name, *args, position=False):
        import re
        async with self.pine_lock:
            while not self.notifications.empty():
                self.notifications.get_nowait()
            frame = f"<1,{name},{len(args)}" + "".join(f",{v}" for v in args) + ">\r\n"
            await asyncio.wait_for(self.pine.write_gatt_char(CHARACTERISTIC_UUID, frame.encode(), response=True), 2)
            if position:
                async with asyncio.timeout(2):
                    while True:
                        response = await self.notifications.get()
                        match = re.search(rf"<1,{args[0]}\.(-?\d+)>", response)
                        if match:
                            return int(match[1])

    async def detect(self, port, address, motor1, motor2, automatic=False, required_devices=None):
        if self.detecting or self.scan or self.homing or self.loop_demo_running or self.loop_demo_starting:
            raise RuntimeError("Stop the current operation before detecting")
        # The GUI sends zero-demand updates when it releases controls. Those
        # entries are not active moves and must not block startup detection.
        if automatic and any(value for value, _ in self.demands.values()):
            return
        if automatic and self.zaber_target is not None and abs(self.zaber_speed) > .1:
            return
        required_devices = set(("pine", "zaber") if required_devices is None else required_devices)
        if "pine" in required_devices and motor1 == motor2:
            raise ValueError("Choose two different PINE ports")
        self.detecting = True
        if not automatic:
            await self.stop()
        try:
            self.motor_ports = (motor1, motor2)
            if self.demo:
                self.connected = {"pine1", "pine2", "zaber"}
                self.position["zaber"] = 0.
                self.zaber_homed = True
                self.emit("zaber_homed", True)
                return
            if not automatic:
                if "pine" in required_devices:
                    self.references.clear()
                    if self.pine:
                        await self.pine.disconnect()
                        self.pine = None
                        self.pine_address = None
                if "zaber" in required_devices:
                    self.zaber_homed = False
                    self.emit("zaber_homed", False)
                    if self.zaber:
                        await self.serial(self.zaber.connection.close)
                        self.zaber = self.axis = None
                        self.zaber_port = None
                    self.connected.discard("zaber")
                if "pine" in required_devices:
                    self.connected.difference_update(("pine1", "pine2"))
            if "pine" in required_devices and self.pine is None:
                try:
                    from bleak import BleakClient
                    pine_address = await find_pine(address or None)
                    self.pine = BleakClient(pine_address,
                                            disconnected_callback=lambda _: self.pine_disconnected())
                    await self.pine.connect()
                    await self.pine.start_notify(CHARACTERISTIC_UUID, self.notify)
                    await self.pine.write_gatt_char(CHARACTERISTIC_UUID, b"<0,ID,1,1>\r\n", response=True)
                    await asyncio.sleep(.2)
                    for key, motor in zip(("pine1", "pine2"), self.motor_ports):
                        self.position[key] = await self.pine_command("MGP", motor, position=True)
                        self.pine_targets[key] = None
                        self.pine_commanded_targets[key] = None
                    self.pine_address = str(pine_address)
                    self.connected.update(("pine1", "pine2"))
                    self.last_detection_errors.pop("pine", None)
                    self.status("PINE II connected · BLE")
                except (Exception, SystemExit) as exc:
                    message = str(exc) or type(exc).__name__
                    if not automatic or self.last_detection_errors.get("pine") != message:
                        self.status(f"PINE II: {exc}")
                    self.last_detection_errors["pine"] = message
                    if self.pine:
                        await self.pine.disconnect()
                        self.pine = None
            if "zaber" in required_devices and self.zaber is None:
                try:
                    from serial.tools import list_ports
                    from zaber_stage import detect_ascii
                    candidates = [port] if port else [
                        item.device for item in list_ports.comports()
                        if item.vid is not None or item.device.startswith(("/dev/ttyUSB", "/dev/ttyACM"))
                    ]
                    for candidate in candidates:
                        result = None
                        try:
                            result = await self.serial(detect_ascii, candidate, True)
                            if result.devices:
                                self.zaber = result
                                self.zaber_port = candidate
                                self.axis = result.devices[0].get_axis(1)
                                from zaber_motion import Units
                                self.zaber_device_min_mm = await self.serial(
                                    self.axis.settings.get, "limit.min", Units.LENGTH_MILLIMETRES
                                )
                                self.zaber_device_max_mm = await self.serial(
                                    self.axis.settings.get, "limit.max", Units.LENGTH_MILLIMETRES
                                )
                                self.zaber_travel_mm = (
                                    self.zaber_device_max_mm - self.zaber_device_min_mm
                                )
                                if (not math.isfinite(self.zaber_travel_mm)
                                        or self.zaber_travel_mm <= 0):
                                    raise RuntimeError("Zaber reported invalid travel limits")
                                await self.read_zaber()
                                self.zaber_homed = await self.serial(self.axis.is_homed)
                                self.connected.add("zaber")
                                self.emit("zaber_homed", self.zaber_homed)
                                self.emit("zaber_travel", self.zaber_travel_mm)
                                self.last_detection_errors.pop("zaber", None)
                                self.status(f"Zaber connected · {candidate} · " + ("homed" if self.zaber_homed else "home required"))
                                break
                        except Exception as exc:
                            message = f"{candidate}: {exc}"
                            if not automatic or self.last_detection_errors.get("zaber") != message:
                                self.status(message)
                            self.last_detection_errors["zaber"] = message
                            if self.zaber is result:
                                self.zaber = self.axis = None
                                self.zaber_port = None
                                self.zaber_homed = False
                        if result:
                            await self.serial(result.connection.close)
                            self.zaber = self.axis = None
                            self.zaber_port = None
                    if self.zaber is None:
                        message = "No Zaber ASCII axis found on USB ports"
                        if not automatic or self.last_detection_errors.get("zaber") != message:
                            self.status(message + "; check USB permissions or select a port in settings")
                        self.last_detection_errors["zaber"] = message
                except Exception as exc:
                    message = str(exc) or type(exc).__name__
                    if not automatic or self.last_detection_errors.get("zaber") != message:
                        self.status(f"Zaber: {exc}")
                    self.last_detection_errors["zaber"] = message
        finally:
            self.detecting = False
            self.emit("connected", sorted(self.connected))
            self.emit("positions", dict(self.position))
            self.emit("zaber_travel", self.zaber_travel_mm)
            self.emit("connection_details", {"pine": self.pine_address, "zaber": self.zaber_port})
            pine_state = "connected" if {"pine1", "pine2"}.issubset(self.connected) else "disconnected"
            zaber_state = "disconnected" if "zaber" not in self.connected else "homed" if self.zaber_homed else "connected · home required"
            self.status("Detection complete · PINE " + (pine_state if "pine" in required_devices else "not required")
                        + " · Zaber " + (zaber_state if "zaber" in required_devices else "not required"))

    def pine_disconnected(self):
        self.pine = None
        self.pine_address = None
        self.connected.difference_update(("pine1", "pine2"))
        self.demands.pop("pine1", None)
        self.demands.pop("pine2", None)
        self.references.clear()
        self.emit("connected", sorted(self.connected))
        self.emit("connection_details", {"pine": None, "zaber": self.zaber_port})

    async def read_zaber(self):
        from zaber_motion import Units
        device_position = await self.serial(self.axis.get_position, Units.LENGTH_MILLIMETRES)
        self.position["zaber"] = self.zaber_device_to_station_mm(device_position)
        return self.position["zaber"]

    def set_speed(self, key, value):
        if key not in self.speeds or not math.isfinite(value):
            raise ValueError("Invalid motor speed")
        minimum = .001 if key == "zaber" else 1
        if not minimum <= value <= 100 or (key != "zaber" and value != int(value)):
            raise ValueError("Zaber speed must be 0.001–100 mm/s; PINE speed 1–100%")
        self.speeds[key] = float(value) if key == "zaber" else int(value)
        if key in self.pine_commanded_targets:
            self.pine_commanded_targets[key] = None

    def set_tml_target_speed(self, speed_rpm):
        if not math.isfinite(speed_rpm) or abs(speed_rpm) > 5.0:
            raise ValueError("TML manual speed must be between -5 and +5 output rpm")
        self.tml_target_speed_rpm = float(speed_rpm)
        if self.tml_enabled:
            if self.demo:
                self.emit("tml_telemetry", {
                    "speed_rpm": self.tml_target_speed_rpm,
                    "motor_current_a": 0.0,
                    "current_command_a": 0.0,
                    "motor_voltage_v": 0.0,
                })
            elif self.tml_client is not None:
                self.tml_client.publish_target(self.tml_target_speed_rpm)

    async def start_tml_node(self):
        if self.demo:
            raise RuntimeError("The TML hardware node is disabled in demo mode")
        if self.tml_process is not None:
            if self.tml_process.returncode is None:
                return "TML node is already running from the Control Station"
            self.tml_process = None
        if self.tml_client is None:
            raise RuntimeError("ROS 2 is unavailable; start the station from a sourced ROS environment")
        if self.tml_client.available:
            self.tml_process_external = True
            message = "Connected to an existing TML ROS node; its external process will not be stopped here"
            self.emit("tml_process", {"running": True, "managed": False, "message": message})
            return message

        ros2 = shutil.which("ros2")
        if not ros2:
            raise RuntimeError("Could not find ros2; source /opt/ros/jazzy/setup.bash and install/setup.bash")
        command = [
            ros2,
            "launch",
            "gridsim_ros",
            "tml_controller.launch.py",
            "axis_id:=127",
            "communication_device:=/dev/serial/by-id/usb-Infineon_IFX_CDC-if00",
            "drive_supply_voltage_v:=25.537",
            "allow_comm_error_test:=true",
        ]
        self.emit("tml_log", "$ " + " ".join(command))
        workspace = Path(__file__).resolve().parents[1]
        self.tml_process = await asyncio.create_subprocess_exec(
            *command,
            cwd=workspace,
            env=os.environ.copy(),
            stdout=asyncio.subprocess.PIPE,
            stderr=asyncio.subprocess.STDOUT,
        )
        process = self.tml_process
        self.tml_process_managed = True
        self.tml_process_external = False
        self.tml_output_task = asyncio.create_task(self._read_tml_output(process))
        self.tml_wait_task = asyncio.create_task(self._watch_tml_process(process))
        deadline = time.monotonic() + 20.0
        try:
            while time.monotonic() < deadline:
                if process.returncode is not None:
                    raise RuntimeError(f"TML launch exited with code {process.returncode}; see the TML log")
                if self.tml_client.available:
                    message = "TML node started by the Control Station"
                    self.emit("tml_process", {"running": True, "managed": True, "message": message})
                    return message
                await asyncio.sleep(.1)
            raise TimeoutError("TML ROS service did not become available within 20 seconds")
        except Exception:
            await self.stop_tml_node()
            raise

    async def _read_tml_output(self, process):
        if process.stdout is None:
            return
        while True:
            line = await process.stdout.readline()
            if not line:
                return
            text = line.decode(errors="replace").rstrip()
            if text:
                self.emit("tml_log", text)

    async def _watch_tml_process(self, process):
        return_code = await process.wait()
        if process is not self.tml_process:
            return
        self.tml_process = None
        self.tml_process_managed = False
        if self.tml_enabled:
            self.tml_enabled = False
            self.emit("tml_control", {
                "enabled": False,
                "error": f"TML node exited unexpectedly (code {return_code}); power state was forced off",
            })
        self.emit("tml_process", {
            "running": False,
            "managed": False,
            "message": f"TML node exited (code {return_code})",
        })

    async def stop_tml_node(self):
        process = self.tml_process
        if process is None:
            if self.tml_process_external:
                self.tml_process_external = False
                message = "Disconnected from the external TML node; its process remains running"
                self.emit("tml_process", {"running": True, "managed": False, "message": message})
                return message
            return "No station-managed TML node is running"

        self.tml_process = None
        self.tml_process_managed = False
        if process.returncode is None:
            try:
                process.send_signal(signal.SIGINT)
                await asyncio.wait_for(process.wait(), timeout=6.0)
            except asyncio.TimeoutError:
                process.terminate()
                try:
                    await asyncio.wait_for(process.wait(), timeout=2.0)
                except asyncio.TimeoutError:
                    process.kill()
                    await process.wait()
        if self.tml_output_task is not None:
            await asyncio.gather(self.tml_output_task, return_exceptions=True)
            self.tml_output_task = None
        if self.tml_wait_task is not None and self.tml_wait_task is not asyncio.current_task():
            await asyncio.gather(self.tml_wait_task, return_exceptions=True)
            self.tml_wait_task = None
        message = "Station-managed TML node stopped"
        self.emit("tml_process", {"running": False, "managed": False, "message": message})
        return message

    async def set_tml_enabled(self, enabled):
        enabled = bool(enabled)
        try:
            if enabled == self.tml_enabled:
                return
            if enabled:
                if abs(self.tml_target_speed_rpm) < 0.05:
                    raise ValueError("Set a non-zero TML manual speed before enabling the drive")
                if self.demo:
                    message = "DEMO · TML speed control simulated"
                elif self.tml_client is None:
                    raise RuntimeError("TML ROS client is unavailable; start ROS with the sourced environment")
                else:
                    if not self.tml_client.available:
                        await self.start_tml_node()
                    message = await self.tml_client.set_enabled(True, self.tml_target_speed_rpm)
            elif self.demo:
                message = "DEMO · TML speed control stopped"
            elif self.tml_client is None:
                message = "TML ROS client unavailable; no control command sent"
            else:
                if self.tml_client.available:
                    message = await self.tml_client.set_enabled(False)
                elif self.tml_process is None and not self.tml_process_external:
                    message = "TML node is already stopped"
                else:
                    message = "TML ROS service unavailable; stopping the TML node"
                if self.tml_process is not None:
                    await self.stop_tml_node()
                elif self.tml_process_external:
                    message = await self.stop_tml_node()
            self.tml_enabled = enabled
            if not enabled:
                self.tml_target_speed_rpm = 0.0
                self.emit("tml_telemetry", {
                    "speed_rpm": None,
                    "motor_current_a": None,
                    "current_command_a": None,
                    "motor_voltage_v": None,
                })
            self.emit("tml_control", {"enabled": self.tml_enabled, "message": message})
        except Exception as exc:
            if enabled and not self.tml_enabled and self.tml_process is not None:
                await self.stop_tml_node()
            self.emit("tml_control", {"enabled": self.tml_enabled, "error": str(exc)})
            raise

    def set_pine_target(self, key, target):
        if key not in self.pine_targets or not math.isfinite(target):
            raise ValueError("Invalid PINE target")
        target = int(round(target))
        if not -(2**31) <= target < 2**31:
            raise ValueError("PINE target is outside the controller position range")
        if (key not in self.connected or self.scan or self.detecting or self.homing):
            return
        self.pine_targets[key] = target
        self.demands[key] = (0., time.monotonic())
        self.emit("pine_target", {"key": key, "target": target})

    def set_zaber_target(self, target):
        if not math.isfinite(target) or not 0 <= target <= self.zaber_travel_mm:
            raise ValueError(f"Zaber target must be between 0 and {self.zaber_travel_mm:g} mm")
        if "zaber" not in self.connected or not self.zaber_homed or self.scan or self.detecting or self.homing:
            return
        target = float(target)
        self.zaber_velocity_jog = False
        self.demands["zaber"] = (1., time.monotonic())
        self.zaber_target = target
        self.zaber_tracking = True
        self.zaber_target_updated = time.monotonic()

    def release_zaber_target(self):
        """Freeze the last slider setpoint and keep tracking it after release."""
        if "zaber" not in self.connected or not self.zaber_homed or self.zaber_target is None:
            return
        self.zaber_tracking = False
        self.zaber_velocity_jog = False
        self.demands["zaber"] = (0., time.monotonic())
        self.zaber_force_target_update = True
        self.zaber_target_updated = time.monotonic()

    def jog(self, key, value):
        if not math.isfinite(value):
            raise ValueError("Invalid jog speed")
        if value and (key not in self.connected or (key == "zaber" and not self.zaber_homed)
                      or self.scan or self.detecting or self.homing):
            return
        if key == "zaber":
            self.zaber_target = None
            self.zaber_tracking = False
            self.zaber_velocity_jog = bool(value)
            self.zaber_last_commanded_target = None
            self.zaber_force_target_update = False
        self.demands[key] = (max(-1., min(1., value)), time.monotonic())

    async def watch_deadman(self):
        while True:
            await asyncio.sleep(.05)
            if (self.zaber_tracking and self.zaber_target is not None
                    and time.monotonic() - self.zaber_target_updated >= .4):
                self.release_zaber_target()

    async def set_zaber_velocity(self, velocity, epoch):
        from zaber_motion import Units
        limit = self.speeds["zaber"]
        velocity = max(-limit, min(limit, velocity))
        if abs(velocity) < .05:
            velocity = 0.
        if velocity == 0.:
            if self.zaber_speed != 0.:
                await self.serial(self.axis.stop, wait_until_idle=False)
                self.zaber_speed = 0.
            return
        if self.zaber_configured_speed != limit:
            await self.serial(self.axis.settings.set, "maxspeed", limit, Units.VELOCITY_MILLIMETRES_PER_SECOND)
            self.zaber_configured_speed = limit
        if epoch != self.motion_epoch:
            return
        device_velocity = -velocity
        if abs(device_velocity - self.zaber_speed) >= .15:
            await self.serial(self.axis.move_velocity, device_velocity, Units.VELOCITY_MILLIMETRES_PER_SECOND)
            self.zaber_speed = device_velocity

    async def update_zaber_servo(self, epoch):
        """Track a target with the Zaber's built-in position controller."""
        if self.demo:
            if self.zaber_velocity_jog:
                value, stamp = self.demands.get("zaber", (0., 0.))
                value = value if time.monotonic() - stamp < .4 else 0.
                self.position["zaber"] += value * self.speeds["zaber"] * .1
            elif self.zaber_target is not None:
                error = self.zaber_target - self.position["zaber"]
                step = min(abs(error), self.speeds["zaber"] * .1)
                self.position["zaber"] += math.copysign(step, error) if step else 0.
            return
        if self.zaber_velocity_jog:
            value, stamp = self.demands.get("zaber", (0., 0.))
            value = value if time.monotonic() - stamp < .4 else 0.
            await self.set_zaber_velocity(value * self.speeds["zaber"], epoch)
            return
        target = self.zaber_target
        if target is None:
            await self.set_zaber_velocity(0., epoch)
            return
        error = target - self.position["zaber"]
        if abs(error) <= ZABER_POSITION_TOLERANCE_MM:
            previous_target = self.zaber_last_commanded_target
            if (previous_target is not None
                    and abs(previous_target - target) > ZABER_POSITION_TOLERANCE_MM):
                await self.serial(self.axis.stop, wait_until_idle=False)
                self.zaber_last_commanded_target = target
            self.zaber_force_target_update = False
            return

        speed_changed = self.zaber_configured_speed != self.speeds["zaber"]
        target_changed = (
            self.zaber_last_commanded_target is None
            or abs(target - self.zaber_last_commanded_target) >= ZABER_TARGET_UPDATE_MM
            or self.zaber_force_target_update
        )
        if not (speed_changed or target_changed) or epoch != self.motion_epoch:
            return

        from zaber_motion import Units
        if speed_changed:
            await self.serial(self.axis.settings.set, "maxspeed", self.speeds["zaber"],
                              Units.VELOCITY_MILLIMETRES_PER_SECOND)
            self.zaber_configured_speed = self.speeds["zaber"]
        if epoch != self.motion_epoch:
            return
        await self.serial(self.axis.move_absolute, self.zaber_station_to_device_mm(target),
                          Units.LENGTH_MILLIMETRES, wait_until_idle=False)
        self.zaber_last_commanded_target = target
        self.zaber_force_target_update = False

    async def tick(self):
        while True:
            try:
                if time.monotonic() >= self._tml_link_poll_at:
                    self._tml_link_poll_at = time.monotonic() + 1.0
                    available = self.demo or (
                        self.tml_client is not None and self.tml_client.available
                    )
                    self.tml_available = available
                    self.emit("tml_link", available)
                    if self.demo and self.tml_enabled:
                        self.emit("tml_telemetry", {
                            "speed_rpm": self.tml_target_speed_rpm,
                            "motor_current_a": 0.0,
                            "current_command_a": 0.0,
                            "motor_voltage_v": 0.0,
                        })
                if not self.scan and not self.homing and not self.loop_demo_running:
                    epoch = self.motion_epoch
                    for key in tuple(self.connected):
                        if epoch != self.motion_epoch or self.scan or self.homing:
                            break
                        if self.detecting and key != "zaber":
                            continue
                        demand, stamp = self.demands.get(key, (0., 0.))
                        value = demand if time.monotonic() - stamp < .4 else 0.
                        if key == "zaber":
                            await self.update_zaber_servo(epoch)
                            if not self.demo:
                                await self.read_zaber()
                        elif key in self.pine_targets:
                            motor = self.motor_ports[0 if key == "pine1" else 1]
                            if self.demo:
                                target = self.pine_targets[key]
                                if target is not None:
                                    distance = target - self.position[key]
                                    step = min(abs(distance), max(1., self.speeds[key] * 2.))
                                    self.position[key] += math.copysign(step, distance) if step else 0.
                            else:
                                self.position[key] = await self.pine_command("MGP", motor, position=True)
                                target = self.pine_targets[key]
                                if (target is not None and target != self.pine_commanded_targets[key]
                                        and epoch == self.motion_epoch and not self.scan and not self.homing):
                                    await self.pine_command("MPS", motor, target, self.speeds[key])
                                    self.pine_commanded_targets[key] = target
                        elif self.demo:
                            self.position[key] += value * self.speeds[key] * 2
                        else:
                            motor = self.motor_ports[0 if key == "pine1" else 1]
                            current = await self.pine_command("MGP", motor, position=True)
                            self.position[key] = current
                            if (value and epoch == self.motion_epoch
                                    and self.demands.get(key, (0., 0.))[0] == value
                                    and time.monotonic() - stamp < .4):
                                # Finite, tiny moves: loss of BLE cannot leave a velocity move running.
                                step = (1 if value > 0 else -1) * max(1, round(abs(value) * 10))
                                await self.pine_command("MPS", motor, current + step, self.speeds[key])
                    self.emit("positions", dict(self.position))
            except Exception as exc:
                self.status(f"Motor fault: {exc}")
                await self.stop()
                self.connected.clear()
                if self.pine:
                    try:
                        await self.pine.disconnect()
                    except Exception:
                        pass
                if self.zaber:
                    try:
                        await self.serial(self.zaber.connection.close)
                    except Exception:
                        pass
                self.pine = self.zaber = self.axis = None
                self.pine_address = self.zaber_port = None
                self.zaber_homed = False
                self.emit("zaber_homed", False)
                self.emit("connected", [])
                self.emit("connection_details", {"pine": None, "zaber": None})
            await asyncio.sleep(.1)

    async def stop(self):
        if self.tml_enabled:
            try:
                await self.set_tml_enabled(False)
            except Exception as exc:
                self.status(f"TML disable failed: {exc}")
        self.motion_epoch += 1
        was_starting_loop = self.loop_demo_starting
        self.loop_demo_starting = False
        if was_starting_loop:
            self.emit("loop_demo_starting", False)
        self.demands.clear()
        self.pine_targets = {key: None for key in self.pine_targets}
        self.zaber_target = None
        self.zaber_tracking = False
        self.zaber_velocity_jog = False
        self.zaber_last_commanded_target = None
        self.zaber_force_target_update = False
        if self.scan and self.scan is not asyncio.current_task():
            task = self.scan
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
        if self.loop_demo_task and self.loop_demo_task is not asyncio.current_task():
            task = self.loop_demo_task
            self.loop_demo_task = None
            self.loop_demo_running = False
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
        if self.reference_task and self.reference_task is not asyncio.current_task():
            task = self.reference_task
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
        self.homing = False
        self.zaber_speed = 0.
        if self.axis and not self.demo:
            try:
                await self.serial(self.axis.stop, wait_until_idle=False)
            except Exception as exc:
                self.status(f"Zaber stop failed: {exc}")
        # An accepted PINE position move cannot be cancelled via a verified BLE stop command.
        self.emit("busy", False)

    async def start_loop_demo(self, pine_units_per_revolution):
        if self.scan or self.homing or self.detecting or self.loop_demo_running or self.loop_demo_starting:
            raise RuntimeError("Stop the current operation before starting Loop demo")
        if not {"pine1", "pine2", "zaber"}.issubset(self.connected) or not self.zaber_homed:
            raise RuntimeError("Connect both PINE motors and home the Zaber first")
        units = {key: float(pine_units_per_revolution.get(key, 0)) for key in ("pine1", "pine2")}
        if self.demo:
            units = {key: value if value > 0 else 200. for key, value in units.items()}
        if any(not math.isfinite(value) or value <= 0 for value in units.values()):
            raise RuntimeError("Set both PINE raw units per revolution in Settings first")
        pending_pine_targets = dict(self.pine_commanded_targets)
        await self.stop()
        self.loop_demo_starting = True
        self.emit("loop_demo_starting", True)
        try:
            if not self.demo:
                deadline = time.monotonic() + 300
                while True:
                    if not self.loop_demo_starting:
                        return
                    pending = False
                    for key, motor in zip(("pine1", "pine2"), self.motor_ports):
                        current = await self.pine_command("MGP", motor, position=True)
                        self.position[key] = current
                        target = pending_pine_targets.get(key)
                        pending = pending or (target is not None and abs(current - target) > 2)
                    if not pending:
                        break
                    if time.monotonic() >= deadline:
                        raise RuntimeError("Waited for the current PINE move to finish; Loop demo was not started")
                    await asyncio.sleep(.1)
                self.position["zaber"] = await self.read_zaber()
            if not self.loop_demo_starting:
                return
            centers = {key: int(round(self.position[key])) for key in ("pine1", "pine2")}
            self.loop_demo_running = True
            self.loop_demo_starting = False
            self.motion_epoch += 1
            self.loop_demo_task = asyncio.create_task(self._run_loop_demo(centers, units, self.motion_epoch))
        except Exception:
            self.loop_demo_starting = False
            self.emit("loop_demo_starting", False)
            raise

    async def _run_loop_demo(self, centers, units, epoch):
        self.emit("loop_demo", True)
        self.emit("busy", True)
        self.status("LOOP DEMO · ZABER 300–900 mm @ 40 mm/s · PINE ±45° opposition")
        phase = 1
        endpoint = 300.
        try:
            if not self.demo:
                from zaber_motion import Units
                await self.serial(self.axis.settings.set, "maxspeed", 40., Units.VELOCITY_MILLIMETRES_PER_SECOND)
                self.zaber_configured_speed = 40.
            while self.loop_demo_running and epoch == self.motion_epoch:
                pine_targets = {
                    "pine1": centers["pine1"] + round(phase * units["pine1"] / 8),
                    "pine2": centers["pine2"] - round(phase * units["pine2"] / 8),
                }
                if self.demo:
                    start_zaber = self.position["zaber"]
                    start_pine = {key: self.position[key] for key in pine_targets}
                    durations = [abs(endpoint - start_zaber) / 40.]
                    for key, target in pine_targets.items():
                        durations.append(abs(target - start_pine[key]) / max(1., self.speeds[key] * 10.))
                    duration = max(durations)
                    started = time.monotonic()
                    while self.loop_demo_running and time.monotonic() - started < duration:
                        fraction = min(1., (time.monotonic() - started) / max(.001, duration))
                        self.position["zaber"] = start_zaber + (endpoint - start_zaber) * fraction
                        for key, target in pine_targets.items():
                            self.position[key] = start_pine[key] + (target - start_pine[key]) * fraction
                        self.emit("positions", dict(self.position))
                        await asyncio.sleep(.05)
                else:
                    for key, motor in zip(("pine1", "pine2"), self.motor_ports):
                        await self.pine_command("MPS", motor, pine_targets[key], self.speeds[key])
                        self.pine_commanded_targets[key] = pine_targets[key]
                    await self.serial(self.axis.move_absolute, self.zaber_station_to_device_mm(endpoint),
                                      Units.LENGTH_MILLIMETRES, wait_until_idle=False)
                    while self.loop_demo_running and epoch == self.motion_epoch:
                        self.position["zaber"] = await self.read_zaber()
                        for key, motor in zip(("pine1", "pine2"), self.motor_ports):
                            self.position[key] = await self.pine_command("MGP", motor, position=True)
                        self.emit("positions", dict(self.position))
                        zaber_busy = await self.serial(self.axis.is_busy)
                        pine_done = all(abs(self.position[key] - pine_targets[key]) <= 2 for key in pine_targets)
                        if not zaber_busy and pine_done:
                            break
                        await asyncio.sleep(.1)
                if not self.loop_demo_running or epoch != self.motion_epoch:
                    break
                endpoint = 900. if endpoint == 300. else 300.
                phase *= -1
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            self.status(f"LOOP DEMO ERROR · {exc}")
            await self.stop()
        finally:
            self.loop_demo_running = False
            self.loop_demo_task = None
            self.emit("loop_demo", False)
            self.emit("busy", False)
            if epoch == self.motion_epoch:
                self.status("LOOP DEMO · stopped")

    async def reference(self, key, return_home=False):
        if self.reference_task:
            raise RuntimeError("A reference operation is already active")
        self.reference_task = asyncio.current_task()
        try:
            await self._reference(key, return_home)
        finally:
            self.reference_task = None

    async def home_zaber(self):
        if self.loop_demo_running or self.loop_demo_starting:
            raise RuntimeError("Stop Loop demo before homing")
        if self.demo:
            self.position["zaber"] = 0.
            self.zaber_homed = True
            self.emit("zaber_homed", True)
            return
        if self.axis is None:
            raise RuntimeError("Zaber axis is not connected")
        from zaber_motion import Units
        self.zaber_homed = False
        self.homing = True
        self.emit("busy", True)
        self.emit("zaber_homing", True)
        try:
            await self.serial(self.axis.settings.set, "maxspeed", self.speeds["zaber"], Units.VELOCITY_MILLIMETRES_PER_SECOND)
            self.zaber_configured_speed = self.speeds["zaber"]
            await self.serial(self.axis.home, wait_until_idle=False)
            while self.homing and await self.serial(self.axis.is_busy):
                await self.read_zaber()
                self.emit("positions", dict(self.position))
                await asyncio.sleep(.1)
            if not self.homing:
                raise RuntimeError("Zaber homing stopped before completion")
            await self.read_zaber()
            self.zaber_homed = True
            self.emit("zaber_homed", True)
        except Exception:
            self.zaber_homed = False
            self.emit("zaber_homed", False)
            raise
        finally:
            self.homing = False
            self.emit("zaber_homing", False)
            self.emit("busy", False)

    async def _reference(self, key, return_home=False):
        if self.scan or self.detecting or self.homing or self.loop_demo_running or self.loop_demo_starting or key not in self.connected:
            raise RuntimeError("Axis unavailable or busy")
        await self.stop()
        if key == "zaber":
            await self.home_zaber()
        elif not return_home:
            if not self.demo:
                motor = self.motor_ports[0 if key == "pine1" else 1]
                self.position[key] = await self.pine_command("MGP", motor, position=True)
            self.references[key] = self.position[key]
            self.pine_targets[key] = int(round(self.position[key]))
            self.pine_commanded_targets[key] = self.pine_targets[key]
            self.emit("pine_target", {"key": key, "target": self.pine_targets[key]})
            self.status(f"{key}: reference saved at {self.position[key]} (valid until reconnection)")
        else:
            if key not in self.references:
                raise RuntimeError("Set a reference first")
            self.set_pine_target(key, self.references[key])

    async def resolve_capture_retry(self, capture_id, retry):
        decision = self.capture_decisions.get(capture_id)
        if decision is not None and not decision.done():
            decision.set_result(bool(retry))

    async def continue_passes(self):
        future = self.pass_continue_future
        if future is not None and not future.done():
            future.set_result(True)

    async def ask_capture_retry(self, capture_id, target, reason):
        future = asyncio.get_running_loop().create_future()
        self.capture_decisions[capture_id] = future
        self.status(f"PHOTO MISSING · {capture_id} · {reason}")
        self.emit("capture_missing", {"capture_id": capture_id, "target_mm": target,
                                     "timeout_s": self.capture_timeout_s, "reason": reason})
        try:
            return await future
        finally:
            self.capture_decisions.pop(capture_id, None)

    async def reset_manual_passes(self):
        if self.scan:
            raise RuntimeError("Stop the current pass before resetting the pass set")
        self.manual_pass_campaign = None
        self.status("Manual pass set reset")

    def _prepare_manual_pass_campaign(self, config):
        pass_count = int(config.get("pass_count", 1))
        spacing_mm = float(config.get("pass_spacing_mm", 200.0))
        if not 1 <= pass_count <= 100 or not math.isfinite(spacing_mm):
            raise ValueError("Pass count must be 1–100 and horizontal step must be finite")
        signature = tuple(config.get(key) for key in
                          ("start_current", "start", "end", "step", "speed", "settle", "timeout", "output")) + (pass_count, spacing_mm)
        campaign = self.manual_pass_campaign
        if campaign is None:
            session = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
            start_mm = self.position["zaber"] if config["start_current"] else config["start"]
            campaign = {
                "session": session,
                "directory": Path(config["output"]).expanduser() / f"session_{session}_multipass",
                "start_mm": start_mm,
                "pass_count": pass_count,
                "spacing_mm": spacing_mm,
                "signature": signature,
                "next_pass": 0,
                "global_capture_index": 0,
            }
            self.manual_pass_campaign = campaign
        elif campaign["signature"] != signature:
            raise RuntimeError("Pass settings changed; reset the pass set before starting a new one")
        if campaign["next_pass"] >= campaign["pass_count"]:
            raise RuntimeError("All vertical passes are complete; reset to start another pass set")
        return campaign

    async def record(self, config):
        if self.scan or self.detecting or self.homing or self.loop_demo_running or self.loop_demo_starting:
            raise RuntimeError("An operation is already active")
        if not self.phone or "zaber" not in self.connected or not self.zaber_homed:
            raise RuntimeError("Connect GridCapture and home the Zaber first")
        if config.get("require_pine") and not {"pine1", "pine2"}.issubset(self.connected):
            raise RuntimeError("PINE II is selected as a required device but is disconnected")
        if not all(math.isfinite(config[k]) for k in ("speed", "settle", "timeout")) or config["speed"] <= 0 or config["settle"] < 0 or config["timeout"] <= 0:
            raise ValueError("Invalid speed, settle time or timeout")
        campaign = self._prepare_manual_pass_campaign(config)
        targets = scan_positions(campaign["start_mm"], config["end"], config["step"])
        if any(target < 0 or target > self.zaber_travel_mm for target in targets):
            raise ValueError(f"Scan positions must stay within 0–{self.zaber_travel_mm:g} mm")
        pass_index = campaign["next_pass"]
        pass_offset_mm = pass_index * campaign["spacing_mm"]
        pass_offset_cm = pass_offset_mm / 10.0
        # Alternate direction so every pass starts where the previous one ended.
        if pass_index % 2:
            targets.reverse()
        if not config.get("_continuation"):
            await self.stop()
        self.scan = asyncio.current_task()
        self.emit("busy", True)
        self.scan_active = True
        self.emit("scan_state", True)
        session = campaign["session"]
        directory = campaign["directory"]
        global_capture_index = campaign["global_capture_index"]
        pending_captures = []
        self.capture_timeout_s = config["timeout"]

        async def request_photo(index, target, attempt=0):
            capture_id = f"{session}-p{pass_index:02d}-{index:05d}"
            if attempt:
                capture_id += f"-r{attempt}"
            job = CaptureJob(capture_id, directory)
            self.capture_jobs[capture_id] = job
            command = {"type": "capture", "capture_id": capture_id,
                       "target_position_mm": target,
                       "measured_position_mm": self.position["zaber"],
                       "pass_index": pass_index,
                       "pass_capture_index": index,
                       "global_capture_index": global_capture_index + index,
                       "x_offset_cm": pass_offset_cm,
                       "x_offset_m": pass_offset_cm / 100.0,
                       "sent_at": utc_now()}
            await self.phone.send(json.dumps(command))
            return capture_id, command, job, time.monotonic() + config["timeout"]

        async def handle_failed_capture(entry, reason):
            if not self.demo and self.axis:
                await self.serial(self.axis.stop, wait_until_idle=False)
                await self.read_zaber()
            while True:
                retry = await self.ask_capture_retry(entry["capture_id"], entry["target"], reason)
                if not retry:
                    await save_result(entry["command"], {"success": False, "error": reason})
                    entry["handled"] = True
                    return
                attempt = entry.get("attempt", 0) + 1
                # Return to the missed frame, capture again, and keep the rest
                # of the scan paused until the replacement upload is complete.
                await move_to(entry["target"], check_failures=False)
                await asyncio.sleep(config["settle"])
                capture_id, command, job, deadline = await request_photo(
                    entry["index"], entry["target"], attempt
                )
                entry.update(capture_id=capture_id, command=command, job=job,
                             deadline=deadline, attempt=attempt)
                try:
                    await await_capture_future(job.exposed, min(5., config["timeout"]), "exposure")
                    await await_capture_future(job.ready, config["timeout"], "camera ready")
                    result = await await_capture_future(
                        job.result, max(0., deadline - time.monotonic()), "photo upload"
                    )
                except Exception as exc:
                    reason = str(exc)
                    continue
                if result.get("success"):
                    await save_result(command, result)
                    entry["handled"] = True
                    return
                reason = result.get("error") or "iPhone reported capture failure"

        async def pending_failure():
            now = time.monotonic()
            for entry in pending_captures:
                if entry["handled"]:
                    continue
                job = entry["job"]
                if job.result.done():
                    try:
                        result = job.result.result()
                    except Exception as exc:
                        return entry, str(exc) or "Photo upload failed"
                    if not result.get("success"):
                        return entry, result.get("error") or "iPhone reported capture failure"
                    continue
                if now >= entry["deadline"]:
                    return entry, "Photo/upload timeout"
            return None

        async def move_to(target_mm, check_failures=True):
            while True:
                interrupted = False
                if self.demo:
                    self.position["zaber"] = target_mm
                else:
                    await self.serial(self.axis.move_absolute, self.zaber_station_to_device_mm(target_mm),
                                      Units.LENGTH_MILLIMETRES, wait_until_idle=False)
                    async with asyncio.timeout(300):
                        while await self.serial(self.axis.is_busy):
                            await self.read_zaber()
                            self.emit("positions", dict(self.position))
                            await asyncio.sleep(.1)
                            failure = await pending_failure() if check_failures else None
                            if failure:
                                await self.serial(self.axis.stop, wait_until_idle=False)
                                await self.read_zaber()
                                await handle_failed_capture(*failure)
                                interrupted = True
                                break
                    if not interrupted:
                        await self.read_zaber()
                if interrupted:
                    continue
                failure = await pending_failure() if check_failures else None
                if failure:
                    await handle_failed_capture(*failure)
                    continue
                self.emit("positions", dict(self.position))
                return

        async def await_capture_future(future, timeout, description):
            try:
                async with asyncio.timeout(timeout):
                    return await asyncio.shield(future)
            except TimeoutError:
                raise RuntimeError(f"Timed out waiting for iPhone {description}")

        async def save_result(command, result):
            with (directory / "manifest.jsonl").open("a") as log:
                log.write(json.dumps({**command, "iphone_result": result,
                                      "ack_received_at": utc_now()}) + "\n")

        continuing = False
        try:
            (directory / "images").mkdir(parents=True, exist_ok=True)
            (directory / "metadata").mkdir(exist_ok=True)
            if pass_index == 0:
                self.emit("session_started", {"directory": str(directory)})
            self.status(f"Saving pass {pass_index + 1}/{campaign['pass_count']} to {directory.resolve()} · x={pass_offset_mm:.1f} mm")
            if not self.demo:
                from zaber_motion import Units
                await self.serial(self.axis.settings.set, "maxspeed", config["speed"], Units.VELOCITY_MILLIMETRES_PER_SECOND)
            current_target = None
            for index, target in enumerate(targets):
                if current_target != target:
                    await move_to(target)
                    current_target = target
                await asyncio.sleep(config["settle"])
                capture_id, command, job, deadline = await request_photo(index, target)
                capture_entry = {"index": index, "target": target,
                                 "capture_id": capture_id, "command": command,
                                 "job": job, "deadline": deadline,
                                 "attempt": 0, "handled": False}
                pending_captures.append(capture_entry)
                try:
                    await await_capture_future(
                        job.exposed, min(5., config["timeout"]), "exposure signal"
                    )
                    exposed_ok = True
                except Exception as exc:
                    exposed_ok = False
                    reason = str(exc)
                    await handle_failed_capture(capture_entry, reason)
                    capture_id, command, job, deadline = (
                        capture_entry["capture_id"], capture_entry["command"],
                        capture_entry["job"], capture_entry["deadline"]
                    )

                next_target = targets[index + 1] if index + 1 < len(targets) else None
                if exposed_ok and next_target is not None:
                    # The iPhone has exposed the sensor; move while it finishes
                    # processing and uploading the full-resolution image.
                    await move_to(next_target)
                    current_target = next_target
                    self.emit("progress", (index + 1, len(targets)))

                # Wait only until the iPhone finishes its local save, never for
                # the full-resolution network upload. This prevents overlapping
                # camera requests while allowing upload and stage motion to overlap.
                camera_ready = True
                try:
                    await await_capture_future(job.ready, config["timeout"], "camera ready")
                except Exception as exc:
                    reason = str(exc)
                    camera_ready = False

                if not camera_ready:
                    raise RuntimeError("iPhone did not report camera ready; pass stopped before the next capture")
                if next_target is not None and current_target != next_target:
                    await move_to(next_target)
                    current_target = next_target
                if next_target is None:
                    self.emit("progress", (index + 1, len(targets)))

            # Full-resolution transfers continue in the background while the
            # stage and camera advance. Drain their acknowledgements after motion.
            for entry in pending_captures:
                if entry["handled"]:
                    continue
                index, target = entry["index"], entry["target"]
                capture_id, command, job, deadline = (entry["capture_id"], entry["command"],
                                                       entry["job"], entry["deadline"])
                try:
                    remaining = max(0., deadline - time.monotonic())
                    result = await await_capture_future(job.result, remaining, "photo upload")
                except Exception as exc:
                    result = {"success": False, "error": str(exc) or "photo/upload timeout"}
                while not result.get("success"):
                    reason = result.get("error") or "iPhone reported capture failure"
                    retry = await self.ask_capture_retry(capture_id, target, reason)
                    if not retry:
                        await save_result(command, result)
                        break
                    if current_target != target:
                        await move_to(target)
                        current_target = target
                    await asyncio.sleep(config["settle"])
                    capture_id, command, job, deadline = await request_photo(
                        index, target, entry.get("attempt", 0) + 1
                    )
                    entry.update(capture_id=capture_id, command=command, job=job,
                                 deadline=deadline, attempt=entry.get("attempt", 0) + 1)
                    try:
                        await await_capture_future(job.exposed, config["timeout"], "exposure")
                        await await_capture_future(job.ready, config["timeout"], "camera ready")
                        result = await await_capture_future(job.result, config["timeout"], "photo upload")
                    except Exception as exc:
                        result = {"success": False, "error": str(exc)}
                if result.get("success"):
                    await save_result(command, result)
                    width = result.get("actual_image_width")
                    height = result.get("actual_image_height")
                    if width and height:
                        requested = (result.get("requested_image_width"),
                                     result.get("requested_image_height"))
                        actual = (width, height)
                        tag = "" if actual == requested else " · RESOLUTION MISMATCH"
                        self.status(f"PHOTO SAVED · {width} × {height} px{tag}")
            campaign["next_pass"] += 1
            campaign["global_capture_index"] += len(targets)
            completed = campaign["next_pass"]
            all_complete = completed == campaign["pass_count"]
            if not all_complete:
                self.pass_continue_future = asyncio.get_running_loop().create_future()
            self.emit("pass_complete", {"completed": completed,
                                         "total": campaign["pass_count"],
                                         "offset_cm": pass_offset_cm,
                                         "offset_mm": pass_offset_mm,
                                         "directory": str(directory),
                                         "all_complete": all_complete})
            self.status(f"Pass {completed}/{campaign['pass_count']} complete · {len(targets)} photos · x={pass_offset_mm:.1f} mm")
            if self.phone:
                await self.phone.send(json.dumps({"type": "pass_complete",
                                                  "completed": completed,
                                                  "total": campaign["pass_count"]}))
            if all_complete:
                await self.phone.send(json.dumps({"type": "scan_complete",
                                                  "captures": campaign["global_capture_index"],
                                                  "passes": completed}))
                self.manual_pass_campaign = None
            else:
                await self.pass_continue_future
                self.pass_continue_future = None
                self.scan = None
                continuing = True
                await self.record({**config, "_continuation": True})
        finally:
            self.scan = None
            await self.stop()
            if not continuing:
                self.scan_active = False
                self.emit("scan_state", False)
            if self.pass_continue_future is not None and not self.pass_continue_future.done():
                self.pass_continue_future.cancel()
            self.pass_continue_future = None
            if self.phone:
                try:
                    await self.phone.send(json.dumps({"type": "scan_idle"}))
                except Exception:
                    pass
            # Keep the passive iPhone connected. It is controlled by the user and
            # should continue to provide its live camera after a pass.

    async def close(self):
        await self.stop()
        self.ticker.cancel()
        self.watchdog.cancel()
        await asyncio.gather(self.ticker, self.watchdog, return_exceptions=True)
        self.server.close()
        await self.server.wait_closed()
        if self.mdns:
            self.mdns.close()
        if self.pine:
            await self.pine.disconnect()
        if self.zaber:
            await self.serial(self.zaber.connection.close)
        if self.tml_client:
            if self.tml_process is not None:
                await self.stop_tml_node()
            try:
                self.tml_client.close()
            except Exception as exc:
                self.status(f"TML ROS client shutdown failed: {exc}")
            self.tml_client = None
        self.pool.shutdown(wait=False, cancel_futures=True)
