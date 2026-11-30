#!/usr/bin/env python3
"""Prepare a derived GridCapture image set for Pix4D calibration experiments."""

from __future__ import annotations

import argparse
import shutil
import tempfile
from pathlib import Path

import cv2
import numpy as np
from PIL import Image


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session-dir", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument(
        "--scale",
        type=float,
        default=0.5,
        help="Image scale factor. 0.5 turns 8064x6048 into 4032x3024.",
    )
    parser.add_argument(
        "--clahe-clip",
        type=float,
        default=2.0,
        help="CLAHE clip limit for local contrast.",
    )
    parser.add_argument(
        "--sharpen",
        type=float,
        default=0.8,
        help="Unsharp mask amount.",
    )
    parser.add_argument("--quality", type=int, default=98, help="JPEG quality.")
    parser.add_argument(
        "--multi-view-inpaint",
        action="store_true",
        help="Replace planar-facade occlusions using aligned neighboring captures before enhancement.",
    )
    parser.add_argument("--mvi-window", type=int, default=4,
                        help="Neighbor captures checked on either side for multi-view filling.")
    parser.add_argument("--mvi-max-side", type=int, default=1600,
                        help="Proxy image maximum side for alignment and occlusion detection.")
    parser.add_argument("--mvi-min-neighbors", type=int, default=2,
                        help="Minimum agreeing neighboring views required before filling.")
    return parser.parse_args()


def enhance_image(path: Path, output_path: Path, scale: float, clahe_clip: float, sharpen: float, quality: int) -> None:
    image = Image.open(path)
    exif = image.info.get("exif")
    rgb = np.asarray(image.convert("RGB"))
    if scale != 1.0:
        rgb = cv2.resize(rgb, (0, 0), fx=scale, fy=scale, interpolation=cv2.INTER_AREA)

    lab = cv2.cvtColor(rgb, cv2.COLOR_RGB2LAB)
    l_channel, a_channel, b_channel = cv2.split(lab)
    clahe = cv2.createCLAHE(clipLimit=clahe_clip, tileGridSize=(8, 8))
    l_channel = clahe.apply(l_channel)
    enhanced = cv2.cvtColor(cv2.merge((l_channel, a_channel, b_channel)), cv2.COLOR_LAB2RGB)

    if sharpen > 0:
        blur = cv2.GaussianBlur(enhanced, (0, 0), sigmaX=1.1)
        enhanced = cv2.addWeighted(enhanced, 1.0 + sharpen, blur, -sharpen, 0)

    output = Image.fromarray(np.clip(enhanced, 0, 255).astype(np.uint8), mode="RGB")
    save_kwargs = {"quality": quality, "subsampling": 0, "optimize": True}
    if exif:
        save_kwargs["exif"] = exif
    output.save(output_path, **save_kwargs)


def main() -> int:
    args = parse_args()
    source = args.session_dir
    target = args.output_dir
    if target.exists():
        raise SystemExit(f"Output already exists: {target}")

    image_source = source / "images"
    image_target = target / "images"
    metadata_source = source / "metadata"
    metadata_target = target / "metadata"
    image_target.mkdir(parents=True)
    metadata_target.mkdir()

    for item in ("manifest.jsonl",):
        if (source / item).exists():
            shutil.copy2(source / item, target / item)
    if metadata_source.exists():
        for metadata_path in metadata_source.glob("*.json"):
            shutil.copy2(metadata_path, metadata_target / metadata_path.name)

    images = sorted(image_source.glob("*.jpg"))
    if not images:
        raise SystemExit(f"No JPG images found under {image_source}")
    stage = tempfile.TemporaryDirectory(prefix="gridsim_multiview_") if args.multi_view_inpaint else None
    try:
        source_for_enhancement = image_source
        if args.multi_view_inpaint:
            from multiview_inpaint_facade import process_session

            source_for_enhancement = Path(stage.name) / "images"
            report = process_session(
                source,
                source_for_enhancement,
                target / "masks",
                target / "multiview_report.json",
                window=args.mvi_window,
                max_side=args.mvi_max_side,
                min_neighbors=args.mvi_min_neighbors,
            )
            print(f"[prep] multi-view fills: {report['filled_images']}/{report['image_count']} images")

        for index, image_path in enumerate(images, start=1):
            enhance_image(
                source_for_enhancement / image_path.name,
                image_target / image_path.name,
                scale=args.scale,
                clahe_clip=args.clahe_clip,
                sharpen=args.sharpen,
                quality=args.quality,
            )
            if index % 20 == 0 or index == len(images):
                print(f"[prep] {index}/{len(images)} images")
    finally:
        if stage is not None:
            stage.cleanup()

    print(f"[prep] output: {target}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
