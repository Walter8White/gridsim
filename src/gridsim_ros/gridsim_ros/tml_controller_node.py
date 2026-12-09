"""ROS 2 bridge to a Technosoft drive through TML_LIB."""

from __future__ import annotations

import ctypes
import ctypes.util
from pathlib import Path
from typing import Any

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from std_msgs.msg import Int32
from std_srvs.srv import SetBool, Trigger


CHANNEL_SOCKET_CAN = 11
CHANNEL_RS232 = 0
CHANNEL_RS232_USB_VCP = 30
PROTOCOL_TMLCAN = 0x00
UPDATE_IMMEDIATE = 1
FROM_REFERENCE = 1


class TMLLibrary:
    """Small typed wrapper around the vendor's C API."""

    def __init__(self, library_path: str) -> None:
        try:
            # This vendor build leaves zlib symbols unresolved until load time.
            zlib_path = ctypes.util.find_library("z") or "libz.so.1"
            self._zlib = ctypes.CDLL(zlib_path, mode=ctypes.RTLD_GLOBAL)
            self._lib = ctypes.CDLL(library_path)
        except OSError as exc:
            raise RuntimeError(f"Cannot load TML_LIB '{library_path}': {exc}") from exc

        self._bind("TS_OpenChannel", ctypes.c_int, ctypes.c_char_p, ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint32)
        self._bind("TS_CloseChannel", None, ctypes.c_int)
        self._bind("TS_LoadSetup", ctypes.c_int, ctypes.c_char_p)
        self._bind("TS_SetupAxis", ctypes.c_int, ctypes.c_uint8, ctypes.c_int)
        self._bind("TS_SelectAxis", ctypes.c_int, ctypes.c_uint8)
        self._bind("TS_DriveInitialisation", ctypes.c_int)
        self._bind("TS_Power", ctypes.c_int, ctypes.c_int)
        self._bind(
            "TS_MoveAbsolute",
            ctypes.c_int,
            ctypes.c_int32,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_int16,
            ctypes.c_int16,
        )
        self._bind("TS_Stop", ctypes.c_int)
        self._bind("TS_DownloadSwFile", ctypes.c_int, ctypes.c_char_p)
        self._bind("TS_GetLastErrorText", ctypes.c_char_p)

    def _bind(self, name: str, result: Any, *arguments: Any) -> None:
        try:
            function = getattr(self._lib, name)
        except AttributeError as exc:
            raise RuntimeError(f"TML_LIB is missing required function {name}") from exc
        function.restype = result
        function.argtypes = list(arguments)

    def error_text(self) -> str:
        error = self._lib.TS_GetLastErrorText()
        return error.decode(errors="replace") if error else "unknown TML_LIB error"

    def require_ok(self, name: str, result: int) -> None:
        if not result:
            raise RuntimeError(f"{name} failed: {self.error_text()}")


class TMLControllerNode(Node):
    def __init__(self) -> None:
        super().__init__("tml_controller_node")
        package_config = Path(get_package_share_directory("gridsim_ros")) / "config" / "tml"
        self.declare_parameter("library_path", "libTML_lib.so")
        self.declare_parameter("setup_file", str(package_config / "without_sensor.t.zip"))
        self.declare_parameter("software_file", str(package_config / "without_sensor.sw"))
        self.declare_parameter("transport", "usb_vcp")
        self.declare_parameter("communication_device", "/dev/ttyUSB0")
        self.declare_parameter("serial_baudrate", 115200)
        self.declare_parameter("can_interface", "can0")
        self.declare_parameter("can_bitrate", 500000)
        self.declare_parameter("host_id", 0)
        self.declare_parameter("axis_id", 127)
        self.declare_parameter("speed_iu_per_second", 0.0)
        self.declare_parameter("acceleration_iu_per_second_squared", 0.0)

        self._axis_id = int(self.get_parameter("axis_id").value)
        if not 1 <= self._axis_id <= 255:
            raise RuntimeError("Set parameter axis_id to the drive's configured Axis ID (1-255).")

        setup_file = Path(str(self.get_parameter("setup_file").value)).expanduser().resolve()
        software_file = Path(str(self.get_parameter("software_file").value)).expanduser().resolve()
        if not setup_file.is_file():
            raise RuntimeError(f"TML setup archive not found: {setup_file}")
        if not software_file.is_file():
            raise RuntimeError(f"TML software file not found: {software_file}")
        self._software_file = software_file
        self._speed = float(self.get_parameter("speed_iu_per_second").value)
        self._acceleration = float(self.get_parameter("acceleration_iu_per_second_squared").value)

        self._tml = TMLLibrary(str(self.get_parameter("library_path").value))
        transport = str(self.get_parameter("transport").value).lower()
        device = str(self.get_parameter("communication_device").value)
        bitrate = int(self.get_parameter("serial_baudrate").value)
        host_id = int(self.get_parameter("host_id").value)
        if host_id == 0:
            # With a direct USB/serial link the attached drive is also the host.
            host_id = self._axis_id
        if not 1 <= host_id <= 255:
            raise RuntimeError("host_id must be between 1 and 255.")
        if transport == "usb_vcp":
            channel_type = CHANNEL_RS232_USB_VCP
        elif transport == "serial":
            channel_type = CHANNEL_RS232
        elif transport == "socketcan":
            channel_type = CHANNEL_SOCKET_CAN
            device = str(self.get_parameter("can_interface").value)
            bitrate = int(self.get_parameter("can_bitrate").value)
        else:
            raise RuntimeError("transport must be 'usb_vcp', 'serial' or 'socketcan'.")

        channel = self._tml._lib.TS_OpenChannel(
            device.encode(), channel_type | PROTOCOL_TMLCAN, host_id, bitrate
        )
        if channel < 0:
            raise RuntimeError(f"TS_OpenChannel failed for {transport} device {device}: {self._tml.error_text()}")
        self._channel = channel

        try:
            setup_index = self._tml._lib.TS_LoadSetup(str(setup_file).encode())
            if setup_index < 0:
                raise RuntimeError(f"TS_LoadSetup failed: {self._tml.error_text()}")
            self._tml.require_ok("TS_SetupAxis", self._tml._lib.TS_SetupAxis(self._axis_id, setup_index))
            self._tml.require_ok("TS_SelectAxis", self._tml._lib.TS_SelectAxis(self._axis_id))
            self._tml.require_ok("TS_DriveInitialisation", self._tml._lib.TS_DriveInitialisation())
        except Exception:
            self._tml._lib.TS_CloseChannel(self._channel)
            raise

        self._powered = False
        self.create_subscription(Int32, "~/move_absolute_iu", self._move_absolute, 10)
        self.create_service(SetBool, "~/power", self._set_power)
        self.create_service(Trigger, "~/stop", self._stop)
        self.create_service(Trigger, "~/download_software", self._download_software)
        self.get_logger().info(
            f"TML_LIB connected via {transport} device {device}; host {host_id}, axis {self._axis_id}. "
            "Motor power is off; use the ~/power service to enable it."
        )

    def _move_absolute(self, message: Int32) -> None:
        if not self._powered:
            self.get_logger().warning("Ignoring target: enable motor power with ~/power first.")
            return
        try:
            self._tml.require_ok(
                "TS_MoveAbsolute",
                self._tml._lib.TS_MoveAbsolute(
                    message.data,
                    self._speed,
                    self._acceleration,
                    UPDATE_IMMEDIATE,
                    FROM_REFERENCE,
                ),
            )
        except RuntimeError as exc:
            self.get_logger().error(str(exc))

    def _set_power(self, request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
        try:
            self._tml.require_ok("TS_Power", self._tml._lib.TS_Power(int(request.data)))
            self._powered = bool(request.data)
            response.success = True
            response.message = "Motor power enabled." if self._powered else "Motor power disabled."
        except RuntimeError as exc:
            response.success = False
            response.message = str(exc)
        return response

    def _stop(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        try:
            self._tml.require_ok("TS_Stop", self._tml._lib.TS_Stop())
            response.success = True
            response.message = "Stop command sent."
        except RuntimeError as exc:
            response.success = False
            response.message = str(exc)
        return response

    def _download_software(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        if self._powered:
            response.success = False
            response.message = "Disable motor power before downloading the software file."
            return response
        try:
            self._tml.require_ok(
                "TS_DownloadSwFile",
                self._tml._lib.TS_DownloadSwFile(str(self._software_file).encode()),
            )
            response.success = True
            response.message = "Software file downloaded to drive non-volatile memory; reset or power-cycle the drive to activate its setup table."
        except RuntimeError as exc:
            response.success = False
            response.message = str(exc)
        return response

    def destroy_node(self) -> bool:
        if hasattr(self, "_tml") and hasattr(self, "_channel"):
            try:
                if getattr(self, "_powered", False):
                    self._tml._lib.TS_Stop()
                    self._tml._lib.TS_Power(0)
            finally:
                self._tml._lib.TS_CloseChannel(self._channel)
        return super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node: TMLControllerNode | None = None
    try:
        node = TMLControllerNode()
        rclpy.spin(node)
    except (RuntimeError, OSError) as exc:
        print(f"TML controller startup failed: {exc}")
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
