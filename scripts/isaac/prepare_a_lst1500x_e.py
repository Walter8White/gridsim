#!/usr/bin/env python3
"""Unpack the Onshape URDF and apply a simulation-only total mass estimate."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import shutil
import zipfile
from pathlib import Path, PurePosixPath
import xml.etree.ElementTree as ET


REPO_ROOT = Path(__file__).resolve().parents[2]
ARCHIVE = REPO_ROOT / "assets/robots/a_lst1500x_e/A-LST1500x-E.zip"
DEFAULT_OUTPUT = REPO_ROOT / ".isaac_sim/robots/a_lst1500x_e"
URDF_RELATIVE = Path("a_lst1500x_e/urdf/a_lst1500x_e.urdf")


def safe_extract(archive: zipfile.ZipFile, destination: Path) -> None:
    root = destination.resolve()
    for member in archive.infolist():
        member_path = PurePosixPath(member.filename)
        if member_path.is_absolute() or ".." in member_path.parts:
            raise ValueError(f"Unsafe path in ZIP: {member.filename}")
        target = (destination / Path(*member_path.parts)).resolve()
        if target != root and root not in target.parents:
            raise ValueError(f"ZIP entry escapes output directory: {member.filename}")
    archive.extractall(destination)


def scale_inertias(urdf_path: Path, target_mass_kg: float) -> tuple[float, int]:
    tree = ET.parse(urdf_path)
    robot = tree.getroot()
    inertials = []
    for link in robot.findall("link"):
        inertial = link.find("inertial")
        mass = inertial.find("mass") if inertial is not None else None
        if mass is not None:
            value = float(mass.attrib["value"])
            if value > 0:
                inertials.append((link.attrib.get("name", ""), inertial, mass, value))

    source_mass = sum(item[3] for item in inertials)
    if source_mass <= 0:
        raise ValueError("URDF contains no positive link masses to scale")
    factor = target_mass_kg / source_mass

    for _name, inertial, mass, original_mass in inertials:
        mass.set("value", f"{original_mass * factor:.12g}")
        inertia = inertial.find("inertia")
        if inertia is not None:
            for key in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz"):
                if key in inertia.attrib:
                    inertia.set(key, f"{float(inertia.attrib[key]) * factor:.12g}")

    ET.indent(tree, space="  ")
    tree.write(urdf_path, encoding="utf-8", xml_declaration=True)
    return source_mass, len(inertials)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--target-mass-kg", type=float, default=17.5)
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUTPUT)
    args = parser.parse_args()
    if not math.isfinite(args.target_mass_kg) or args.target_mass_kg <= 0:
        parser.error("--target-mass-kg must be a positive finite number")
    if not ARCHIVE.is_file():
        parser.error(f"Onshape export not found: {ARCHIVE}")

    output = args.output_dir.resolve()
    manifest_path = output / ".prepare_manifest.json"
    archive_hash = hashlib.sha256(ARCHIVE.read_bytes()).hexdigest()
    if manifest_path.is_file():
        try:
            manifest = json.loads(manifest_path.read_text())
        except (OSError, json.JSONDecodeError):
            manifest = {}
        if (
            manifest.get("archive_sha256") == archive_hash
            and manifest.get("target_mass_kg") == args.target_mass_kg
            and (output / URDF_RELATIVE).is_file()
        ):
            print(f"Using prepared URDF cache: {output / URDF_RELATIVE}")
            print(f"Simulation total mass: {args.target_mass_kg:.3f} kg (cached)")
            return 0

    if output.exists():
        shutil.rmtree(output)
    output.mkdir(parents=True)
    with zipfile.ZipFile(ARCHIVE) as archive:
        safe_extract(archive, output)

    urdf_path = output / URDF_RELATIVE
    if not urdf_path.is_file():
        parser.error(f"Expected URDF missing from archive: {urdf_path}")
    source_mass, link_count = scale_inertias(urdf_path, args.target_mass_kg)
    manifest_path.write_text(json.dumps({
        "archive_sha256": archive_hash,
        "target_mass_kg": args.target_mass_kg,
    }, indent=2) + "\n")
    print(f"Prepared URDF: {urdf_path}")
    print(f"Original total mass: {source_mass:.6f} kg")
    print(f"Simulation total mass: {args.target_mass_kg:.3f} kg across {link_count} links")
    print("Masses and inertias were scaled proportionally; replace with measured values for dynamics.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
