#!/usr/bin/env python3
"""Open the prepared robot USD with collision geometry, a floor, and gravity.

The source URDF must already be extracted. This script never reads or unpacks
the Onshape ZIP. On the first run it converts that URDF to a collision-enabled
USD; later runs open the cached USD directly.
"""

from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path

from isaacsim import SimulationApp


simulation_app = SimulationApp({"headless": False})

import omni.usd
from pxr import Gf, UsdGeom, UsdPhysics
from isaacsim.asset.importer.urdf.impl import URDFImporter, URDFImporterConfig


def add_physics_scene(stage) -> None:
    """Author Z-up gravity and a simple static, collidable floor."""
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)

    physics_scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    physics_scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0.0, 0.0, -1.0))
    physics_scene.CreateGravityMagnitudeAttr().Set(9.81)

    root = stage.GetDefaultPrim()
    extents = root.GetAttribute("extentsHint").Get() if root else None
    lowest_z = float(extents[0][2]) if extents else 0.0

    floor = UsdGeom.Cube.Define(stage, "/World/Ground")
    floor.CreateSizeAttr(1.0)
    floor_xform = UsdGeom.Xformable(floor.GetPrim())
    floor_xform.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, lowest_z - 0.025))
    floor_xform.AddScaleOp().Set(Gf.Vec3f(100.0, 100.0, 0.05))
    UsdPhysics.CollisionAPI.Apply(floor.GetPrim())

    # Keep the ground visible in the viewport.
    floor.CreateDisplayColorAttr([Gf.Vec3f(0.35, 0.37, 0.40)])


def wait_for_stage(context, usd_path: Path):
    context.open_stage(str(usd_path))
    while simulation_app.is_running():
        stage = context.get_stage()
        if stage is not None:
            return stage
        simulation_app.update()
    raise RuntimeError("Isaac Sim closed before the USD stage finished opening")


def main() -> None:
    repo_root = Path(__file__).resolve().parents[2]
    asset_root = Path(os.environ.get(
        "A_LST1500X_E_ASSET_DIR", repo_root / ".isaac_sim/robots/a_lst1500x_e"
    )).expanduser().resolve()
    urdf_path = Path(os.environ.get(
        "A_LST1500X_E_URDF",
        asset_root / "a_lst1500x_e/urdf/a_lst1500x_e.urdf",
    )).expanduser().resolve()
    if not urdf_path.is_file():
        raise FileNotFoundError(
            f"Prepared URDF not found: {urdf_path}\n"
            "This launcher does not extract the Onshape ZIP. Set A_LST1500X_E_URDF "
            "to an already-extracted URDF and keep its mesh package alongside it."
        )

    output_dir = repo_root / ".isaac_sim/imported/a_lst1500x_e_collision"
    output_dir.mkdir(parents=True, exist_ok=True)
    manifest_path = output_dir / ".scene_manifest.json"
    urdf_hash = hashlib.sha256(urdf_path.read_bytes()).hexdigest()
    rebuild = os.environ.get("REBUILD_SCENE", "0").lower() in {"1", "true", "yes"}
    usd_path: Path | None = None

    if not rebuild and manifest_path.is_file():
        try:
            manifest = json.loads(manifest_path.read_text())
            cached = Path(manifest["usd_path"])
            if manifest.get("urdf_sha256") == urdf_hash and cached.is_file():
                usd_path = cached
                print(f"Opening cached collision scene: {usd_path}")
        except (OSError, KeyError, TypeError, json.JSONDecodeError):
            pass

    stage_is_open = False
    if usd_path is None:
        print("Building collision-enabled USD from the already-extracted URDF.")
        print("This conversion is done once; later launches reuse the resulting USD.")
        config = URDFImporterConfig()
        config.urdf_path = str(urdf_path)
        config.usd_path = str(output_dir)
        config.ros_package_paths = [{"name": "a_lst1500x_e", "path": str(asset_root / "a_lst1500x_e")}]
        config.merge_fixed_joints = True
        config.fix_base = True
        config.allow_self_collision = False
        config.collision_from_visuals = True
        config.collision_type = "Convex Hull"
        config.joint_target_type = "position"
        config.joint_drive_type = "force"
        config.run_asset_transformer = False

        imported_path = URDFImporter(config).import_urdf()
        if not imported_path:
            raise RuntimeError("Isaac Sim URDF importer did not produce a USD stage")
        usd_path = Path(imported_path).resolve()
        stage = wait_for_stage(omni.usd.get_context(), usd_path)
        stage_is_open = True
        add_physics_scene(stage)
        stage.GetRootLayer().Save()
        manifest_path.write_text(json.dumps({
            "urdf_sha256": urdf_hash,
            "usd_path": str(usd_path),
            "collision_type": "Convex Hull",
            "floor": True,
            "gravity_m_s2": 9.81,
        }, indent=2) + "\n")
        print(f"Saved scene USD: {usd_path}")

    if not stage_is_open:
        wait_for_stage(omni.usd.get_context(), usd_path)

    print("Scene ready. Press Play in Isaac Sim to run the physics simulation.")
    while simulation_app.is_running():
        simulation_app.update()
    simulation_app.close()


if __name__ == "__main__":
    main()
