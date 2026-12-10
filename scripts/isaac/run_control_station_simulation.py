#!/usr/bin/env python3
"""Run the A-LST1500x-E simulation plant and its virtual camera in Isaac Sim.

The simulator connects to the desktop station as a GridCapture-compatible
camera client on /simulation. The station remains the operator interface;
Isaac Sim owns the joint physics and rendered images.
"""

from __future__ import annotations

import asyncio
import base64
import hashlib
import json
import math
import os
import queue
import threading
import time
from datetime import datetime, timezone
from io import BytesIO
from pathlib import Path

import numpy as np
import yaml
from isaacsim import SimulationApp


SIMULATION_APP = SimulationApp({"headless": False, "renderer": "RayTracedLighting"})

import omni.timeline
import omni.usd
from pxr import Gf, Usd, UsdGeom, UsdPhysics
from isaacsim.asset.importer.urdf.impl import URDFImporter, URDFImporterConfig
from isaacsim.core.experimental.prims import Articulation
from isaacsim.core.experimental.utils import app as app_utils
from isaacsim.sensors.experimental.rtx import CameraSensor, RtxCamera


REPO_ROOT = Path(__file__).resolve().parents[2]
CONFIG_PATH = REPO_ROOT / "configs/control_station_simulation.yaml"
ASSET_ROOT = Path(os.environ.get(
    "A_LST1500X_E_ASSET_DIR", REPO_ROOT / ".isaac_sim/robots/a_lst1500x_e"
)).expanduser().resolve()
URDF_PATH = Path(os.environ.get(
    "A_LST1500X_E_URDF", ASSET_ROOT / "a_lst1500x_e/urdf/a_lst1500x_e.urdf"
)).expanduser().resolve()
OUTPUT_DIR = REPO_ROOT / ".isaac_sim/imported/a_lst1500x_e_collision"
MANIFEST_PATH = OUTPUT_DIR / ".scene_manifest.json"


class StationLink:
    """WebSocket client isolated from Kit's main thread."""

    def __init__(self, endpoint: str):
        self.endpoint = endpoint
        self.incoming: queue.Queue[dict] = queue.Queue()
        self.loop = None
        self.socket = None
        self.send_lock = None
        self.thread = threading.Thread(target=self._thread_main, daemon=True)
        self.thread.start()

    def _thread_main(self):
        asyncio.run(self._connect_forever())

    async def _connect_forever(self):
        import websockets

        while SIMULATION_APP.is_running():
            try:
                async with websockets.connect(self.endpoint, max_size=100 * 1024 * 1024) as socket:
                    self.loop = asyncio.get_running_loop()
                    self.socket = socket
                    self.send_lock = asyncio.Lock()
                    self.incoming.put({"type": "_connected"})
                    async for raw in socket:
                        if isinstance(raw, str):
                            try:
                                self.incoming.put(json.loads(raw))
                            except json.JSONDecodeError:
                                continue
            except Exception as exc:
                self.socket = None
                self.incoming.put({"type": "_disconnected", "message": str(exc)})
                await asyncio.sleep(2.0)

    async def _send(self, payload):
        socket = self.socket
        if socket is not None:
            async with self.send_lock:
                await socket.send(payload)

    def send_json(self, message):
        if self.loop and self.socket:
            asyncio.run_coroutine_threadsafe(
                self._send(json.dumps(message, separators=(",", ":"))), self.loop
            )

    def send_capture(self, capture_id: str, jpeg: bytes, metadata: dict):
        metadata_bytes = json.dumps(metadata, separators=(",", ":")).encode("utf-8")
        header = {
            "type": "capture_upload_start",
            "capture_id": capture_id,
            "photo_filename": f"{capture_id}.jpg",
            "metadata_filename": f"{capture_id}.json",
            "photo_size": len(jpeg),
            "photo_sha256": hashlib.sha256(jpeg).hexdigest(),
            "metadata_size": len(metadata_bytes),
            "metadata_sha256": hashlib.sha256(metadata_bytes).hexdigest(),
        }

        async def upload():
            async with self.send_lock:
                await self.socket.send(json.dumps(header))
                await self.socket.send(jpeg)
                await self.socket.send(metadata_bytes)
                await self.socket.send(json.dumps({"type": "capture_result", "capture_id": capture_id,
                                                   "success": True}))

        if self.loop and self.socket:
            asyncio.run_coroutine_threadsafe(upload(), self.loop)


def load_config():
    return yaml.safe_load(CONFIG_PATH.read_text(encoding="utf-8"))


def create_or_open_robot_stage(config):
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    cached = None
    urdf_hash = hashlib.sha256(URDF_PATH.read_bytes()).hexdigest() if URDF_PATH.is_file() else None
    try:
        manifest = json.loads(MANIFEST_PATH.read_text(encoding="utf-8"))
        path = Path(manifest["usd_path"])
        if (path.is_file() and manifest.get("collision_type") == "Bounding Cube"
                and manifest.get("collision_from_visuals") is True
                and manifest.get("merge_mesh") is True
                and manifest.get("usd_format") == "usdc"
                and manifest.get("urdf_sha256") == urdf_hash):
            cached = path
    except (OSError, KeyError, TypeError, json.JSONDecodeError):
        pass

    if cached is None:
        if not URDF_PATH.is_file():
            raise FileNotFoundError(
                f"Prepared URDF missing: {URDF_PATH}. Prepare the URDF package once; "
                "the Simulation runner does not unpack the Onshape ZIP."
            )
        print("Importing URDF with convex-hull collision shapes for the Simulation scene.")
        importer_config = URDFImporterConfig()
        importer_config.urdf_path = str(URDF_PATH)
        importer_config.usd_path = str(OUTPUT_DIR)
        importer_config.ros_package_paths = [{"name": "a_lst1500x_e", "path": str(ASSET_ROOT / "a_lst1500x_e")}]
        importer_config.merge_fixed_joints = True
        importer_config.merge_mesh = True
        importer_config.fix_base = True
        importer_config.allow_self_collision = False
        importer_config.collision_from_visuals = True
        importer_config.collision_type = "Bounding Cube"
        importer_config.joint_target_type = "position"
        importer_config.joint_drive_type = "force"
        importer_config.run_asset_transformer = False
        imported = URDFImporter(importer_config).import_urdf()
        if not imported:
            raise RuntimeError("Isaac Sim URDF importer did not produce a USD stage")
        imported = Path(imported).resolve()
        imported_stage = Usd.Stage.Open(str(imported))
        if imported_stage is None:
            raise RuntimeError(f"Could not reopen the imported robot USD: {imported}")
        cached = imported.with_suffix(".usdc")
        if not imported_stage.GetRootLayer().Export(str(cached), "GridSim optimized binary robot USD"):
            raise RuntimeError(f"Could not write the optimized binary USD: {cached}")
        if not cached.is_file():
            raise RuntimeError(f"Binary USD export did not create a file: {cached}")
        MANIFEST_PATH.write_text(json.dumps({
            "usd_path": str(cached), "urdf_sha256": urdf_hash,
            "collision_type": "Bounding Cube",
            "collision_from_visuals": True,
            "merge_mesh": True,
            "usd_format": "usdc",
        }, indent=2) + "\n")

    # Keep generated colliders/material meshes in their own USD. The Simulation stage
    # is a tiny wrapper layer, so adding the camera never rewrites the 400+ MB
    # imported robot file.
    scene_path = REPO_ROOT / ".isaac_sim/scenes/a_lst1500x_e_simulation.usda"
    scene_path.parent.mkdir(parents=True, exist_ok=True)
    if scene_path.exists():
        scene_path.unlink()
    stage = Usd.Stage.CreateNew(str(scene_path))
    stage.GetRootLayer().subLayerPaths.append(str(cached))
    robot_prim = stage.GetPrimAtPath(config["robot"]["prim_path"])
    if not robot_prim:
        raise RuntimeError(f"Robot default prim missing from imported USD: {cached}")
    stage.SetDefaultPrim(robot_prim)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    physics = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    physics.CreateGravityDirectionAttr().Set(Gf.Vec3f(0, 0, -1))
    physics.CreateGravityMagnitudeAttr().Set(9.81)
    extents = robot_prim.GetAttribute("extentsHint").Get()
    lowest_z = float(extents[0][2]) if extents else 0.0
    ground = UsdGeom.Cube.Define(stage, "/World/Ground")
    ground.CreateSizeAttr(1.0)
    set_translation_and_scale(
        ground.GetPrim(), (0, 0, lowest_z - .025), (100, 100, .05)
    )
    UsdPhysics.CollisionAPI.Apply(ground.GetPrim())
    ground.CreateDisplayColorAttr([Gf.Vec3f(.35, .37, .40)])
    add_facade(stage, config)
    stage.GetRootLayer().Save()

    context = omni.usd.get_context()
    context.open_stage(str(scene_path))
    for _ in range(3):
        SIMULATION_APP.update()
    stage = context.get_stage()
    if stage is None:
        raise RuntimeError("Could not open the Simulation wrapper USD")
    return stage, scene_path, cached


def add_facade(stage, config):
    facade = config["facade"]
    box = UsdGeom.Cube.Define(stage, "/World/SimulationFacade")
    box.CreateSizeAttr(1.0)
    center = facade["center_m"]
    size = facade["size_m"]
    set_translation_and_scale(box.GetPrim(), center, size)
    box.CreateDisplayColorAttr([Gf.Vec3f(.74, .72, .68)])


def set_translation_and_scale(prim, translation, scale):
    """Set cube transforms without duplicating the ops authored by Cube.Define."""
    xform = UsdGeom.Xformable(prim)
    ops = {op.GetOpType(): op for op in xform.GetOrderedXformOps()}
    translate_op = ops.get(UsdGeom.XformOp.TypeTranslate)
    scale_op = ops.get(UsdGeom.XformOp.TypeScale)
    if translate_op is None:
        translate_op = xform.AddTranslateOp()
    if scale_op is None:
        scale_op = xform.AddScaleOp()
    translate_op.Set(Gf.Vec3d(*(float(value) for value in translation)))
    scale_op.Set(Gf.Vec3f(*(float(value) for value in scale)))


def make_jpeg(rgb):
    from PIL import Image

    if hasattr(rgb, "numpy"):
        rgb = rgb.numpy()
    image = np.asarray(rgb)
    if image.dtype != np.uint8:
        image = np.clip(image * (255 if float(np.nanmax(image)) <= 1.0 else 1.0), 0, 255).astype(np.uint8)
    if image.ndim != 3 or image.shape[2] < 3:
        raise RuntimeError(f"Unexpected camera RGB shape: {image.shape}")
    output = BytesIO()
    Image.fromarray(image[:, :, :3], "RGB").save(output, format="JPEG", quality=92)
    return output.getvalue()


def main():
    config = load_config()
    stage, scene_path, robot_usd_path = create_or_open_robot_stage(config)
    robot_path = config["robot"]["prim_path"]
    robot_prim = stage.GetPrimAtPath(robot_path)
    if not robot_prim:
        raise RuntimeError(f"Robot prim not found in USD: {robot_path}")

    camera_cfg = config["camera"]
    parent = stage.GetPrimAtPath(camera_cfg["parent_prim"])
    if not parent:
        raise RuntimeError(f"Camera mount prim not found: {camera_cfg['parent_prim']}")
    if parent.IsInstanceable():
        parent.SetInstanceable(False)
    camera_path = camera_cfg["parent_prim"] + "/SimulationCamera"
    camera = RtxCamera(
        camera_path,
        tick_rate=float(camera_cfg["tick_rate_hz"]),
        translations=[camera_cfg["translation_m"]],
        orientations=[camera_cfg["orientation_wxyz"]],
        attributes={"focalLength": float(camera_cfg["focal_length_mm"])},
    )
    camera_sensor = CameraSensor(
        camera,
        resolution=(int(camera_cfg["resolution_height"]), int(camera_cfg["resolution_width"])),
        annotators=["rgb"],
    )

    zaber_cfg = config["robot"]["zaber"]
    motor_cfgs = {name: config["robot"][name] for name in ("pine1", "pine2")}
    needed = {"zaber": zaber_cfg["joint"], **{key: value["joint"] for key, value in motor_cfgs.items()}}
    for axis_key, joint_name in needed.items():
        drive_cfg = zaber_cfg if axis_key == "zaber" else motor_cfgs[axis_key]
        joint_prim = stage.GetPrimAtPath(f"{robot_path}/Physics/{joint_name}")
        if not joint_prim:
            joint_prim = next((prim for prim in stage.Traverse()
                               if prim.GetName() == joint_name and prim.IsA(UsdPhysics.Joint)), None)
        if not joint_prim:
            raise RuntimeError(f"Configured Simulation joint is missing from the USD: {joint_name}")
        drive_type = "linear" if axis_key == "zaber" else "angular"
        drive = UsdPhysics.DriveAPI.Apply(joint_prim, drive_type)
        drive.CreateStiffnessAttr().Set(float(drive_cfg["stiffness"]))
        drive.CreateDampingAttr().Set(float(drive_cfg["damping"]))
        effort = drive_cfg["max_force_n"] if axis_key == "zaber" else drive_cfg["max_torque_nm"]
        drive.CreateMaxForceAttr().Set(float(effort))
    stage.GetRootLayer().Save()

    app_utils.play(commit=True)
    for _ in range(5):
        SIMULATION_APP.update()
    robot = Articulation(robot_path)
    dof_names = robot.dof_names
    dof_indices = {name: index for index, name in enumerate(dof_names)}
    missing = {key: joint for key, joint in needed.items() if joint not in dof_indices}
    if missing:
        raise RuntimeError(f"Configured Simulation joints are missing from the USD articulation: {missing}; available={dof_names}")

    timeline = omni.timeline.get_timeline_interface()
    link_cfg = config["station"]
    endpoint = f"ws://{link_cfg['host']}:{link_cfg['port']}{link_cfg['websocket_path']}"
    station_link = StationLink(endpoint)
    print(f"Simulation station endpoint: {endpoint}")
    print(f"Simulation articulation joints: {dof_names}")
    station_link.send_json({"type": "simulation_status", "message": "Isaac Sim simulation ready · simulated motors and RTX camera active"})

    state = {
        "targets": {"pine1": None, "pine2": None, "zaber": None},
        "demands": {"pine1": 0.0, "pine2": 0.0, "zaber": 0.0},
        "speeds": {"pine1": 1.0, "pine2": 1.0, "zaber": 10.0},
        "units": {"pine1": 200.0, "pine2": 200.0},
        "goal": {},
        "homing": False,
        "homed": False,
        "last_state": 0.0,
        "last_preview": 0.0,
        "last_rgb": None,
        "pending_captures": [],
    }

    def q_values():
        values = robot.get_dof_positions().numpy()[0]
        return {name: float(values[index]) for index, name in enumerate(dof_names)}

    def refresh_sensor():
        rgb, _info = camera_sensor.get_data("rgb")
        if rgb is not None:
            state["last_rgb"] = rgb

    def capture_photo(capture_id):
        if state["last_rgb"] is None:
            return False
        jpeg = make_jpeg(state["last_rgb"])
        metadata = {
            "capture_id": capture_id,
            "captured_at": datetime.now(timezone.utc).isoformat(),
            "camera": {
                "camera_id": "isaac-sim-rtx",
                "selected_camera": "A-LST1500x-E Simulation camera",
                "selected_resolution": {"width": int(camera_cfg["resolution_width"]),
                                        "height": int(camera_cfg["resolution_height"])},
                "image_width": int(camera_cfg["resolution_width"]),
                "image_height": int(camera_cfg["resolution_height"]),
                "focal_length": float(camera_cfg["focal_length_mm"]),
                "source": "Isaac Sim RTX CameraSensor",
            },
            "simulation": {"joint_positions": q_values(), "usd": str(scene_path),
                           "robot_source_usd": str(robot_usd_path)},
        }
        station_link.send_json({"type": "capture_exposed", "capture_id": capture_id})
        station_link.send_json({"type": "capture_ready", "capture_id": capture_id})
        station_link.send_capture(capture_id, jpeg, metadata)
        return True

    previous_time = time.monotonic()
    try:
        while SIMULATION_APP.is_running():
            SIMULATION_APP.update()
            now = time.monotonic()
            dt = max(.001, min(.05, now - previous_time))
            previous_time = now
            current = q_values()
            for name, joint in needed.items():
                state["goal"].setdefault(joint, current[joint])

            while True:
                try:
                    message = station_link.incoming.get_nowait()
                except queue.Empty:
                    break
                kind = message.get("type")
                if kind == "_connected":
                    station_link.send_json({"type": "simulation_status", "message": "Isaac Sim simulation camera and motors connected"})
                elif kind == "simulation_control":
                    state["targets"].update(message.get("targets") or {})
                    state["demands"].update(message.get("demands") or {})
                    state["speeds"].update(message.get("speeds") or {})
                    state["units"].update(message.get("pine_units_per_revolution") or {})
                    if message.get("stop") and state["homing"]:
                        state["homing"] = False
                elif kind == "simulation_home":
                    state["homing"] = True
                    state["homed"] = False
                    state["targets"]["zaber"] = 0.0
                elif kind == "capture":
                    state["pending_captures"].append(message.get("capture_id"))
                elif kind == "camera_settings":
                    station_link.send_json({"type": "camera_state", "camera_state": "Isaac Sim camera settings are configured in control_station_simulation.yaml"})

            if timeline.is_playing():
                current = q_values()
                z_joint = zaber_cfg["joint"]
                lo = float(zaber_cfg["joint_lower_m"])
                hi = float(zaber_cfg["joint_upper_m"])
                travel = float(zaber_cfg["station_travel_mm"])
                if state["homing"]:
                    desired = lo
                    home_speed = min(float(zaber_cfg["max_speed_mm_s"]), 100.0)
                    speed = home_speed / travel * (hi - lo)
                    state["goal"][z_joint] = approach(state["goal"][z_joint], desired, speed * dt)
                    if abs(current[z_joint] - lo) < .0005:
                        state["goal"][z_joint] = lo
                        state["homing"] = False
                        state["homed"] = True
                else:
                    target_mm = state["targets"].get("zaber")
                    jog = float(state["demands"].get("zaber", 0.0))
                    if target_mm is not None:
                        desired = lo + min(travel, max(0.0, float(target_mm))) / travel * (hi - lo)
                    elif abs(jog) > .001:
                        old_mm = (state["goal"][z_joint] - lo) / (hi - lo) * travel
                        desired_mm = min(travel, max(0.0, old_mm + jog * float(state["speeds"]["zaber"]) * dt))
                        desired = lo + desired_mm / travel * (hi - lo)
                    else:
                        desired = current[z_joint]
                    speed_mm_s = min(float(zaber_cfg["max_speed_mm_s"]), float(state["speeds"]["zaber"]))
                    speed_joint_s = speed_mm_s / travel * (hi - lo)
                    state["goal"][z_joint] = approach(state["goal"][z_joint], desired, speed_joint_s * dt)
                robot.set_dof_position_targets([state["goal"][z_joint]], dof_indices=[dof_indices[z_joint]])

                for key, axis_cfg in motor_cfgs.items():
                    joint = axis_cfg["joint"]
                    target_raw = state["targets"].get(key)
                    units = max(1.0, float(state["units"].get(key, 200.0)))
                    direction = float(axis_cfg["direction"])
                    if target_raw is not None:
                        desired = direction * float(target_raw) / units * 2.0 * math.pi
                    else:
                        demand = float(state["demands"].get(key, 0.0))
                        if abs(demand) > .001:
                            max_speed = float(axis_cfg["max_speed_rad_s"]) * float(state["speeds"][key]) / 100.0
                            desired = state["goal"][joint] + direction * demand * max_speed * dt
                        else:
                            desired = current[joint]
                    max_speed = float(axis_cfg["max_speed_rad_s"]) * float(state["speeds"][key]) / 100.0
                    state["goal"][joint] = approach(state["goal"][joint], desired, max_speed * dt)
                    robot.set_dof_position_targets([state["goal"][joint]], dof_indices=[dof_indices[joint]])

                if now - state["last_state"] >= .1:
                    current = q_values()
                    positions = {
                        "zaber": min(travel, max(0.0, (current[z_joint] - lo) / (hi - lo) * travel)),
                    }
                    for key, axis_cfg in motor_cfgs.items():
                        units = max(1.0, float(state["units"].get(key, 200.0)))
                        positions[key] = current[axis_cfg["joint"]] / (2.0 * math.pi) * units * float(axis_cfg["direction"])
                    station_link.send_json({"type": "simulation_state", "positions": positions,
                                            "homed": state["homed"]})
                    state["last_state"] = now

                refresh_sensor()
                if state["last_rgb"] is not None and now - state["last_preview"] >= 1.0 / float(camera_cfg["tick_rate_hz"]):
                    jpeg = make_jpeg(state["last_rgb"])
                    if len(jpeg) <= 2_000_000:
                        station_link.send_json({"type": "preview", "jpeg": base64.b64encode(jpeg).decode("ascii")})
                    state["last_preview"] = now
                remaining = []
                for capture_id in state["pending_captures"]:
                    if not capture_photo(capture_id):
                        remaining.append(capture_id)
                state["pending_captures"] = remaining
            else:
                if now - state["last_state"] > 1.0:
                    station_link.send_json({"type": "simulation_status", "message": "Isaac Sim is paused · press Play to enable Simulation motion"})
                    state["last_state"] = now
    finally:
        timeline.stop()
        SIMULATION_APP.close()


def approach(current: float, target: float, step: float) -> float:
    delta = target - current
    if abs(delta) <= step:
        return target
    return current + math.copysign(step, delta)


if __name__ == "__main__":
    main()
