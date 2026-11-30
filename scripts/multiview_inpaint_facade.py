#!/usr/bin/env python3
"""Fill planar-facade occlusions by reprojection from neighboring photographs.

No generative model is used: every replacement pixel is taken from another
capture in the same session. The input photographs are never modified.
"""

from __future__ import annotations

import argparse
import json
import shutil
import warnings
from collections import OrderedDict
from dataclasses import dataclass
from pathlib import Path
from typing import Callable

import cv2
import numpy as np
from PIL import Image


@dataclass
class Features:
    small_rgb: np.ndarray
    keypoints: list
    descriptors: np.ndarray | None
    scale_x: float
    scale_y: float


def image_files(images_dir: Path) -> list[Path]:
    files = sorted(path for path in images_dir.iterdir()
                   if path.is_file() and path.suffix.lower() in {".jpg", ".jpeg"})
    if not files:
        raise ValueError(f"No JPEG images found in {images_dir}")
    return files


def read_rgb(path: Path) -> np.ndarray:
    flags = cv2.IMREAD_COLOR | getattr(cv2, "IMREAD_IGNORE_ORIENTATION", 0)
    bgr = cv2.imread(str(path), flags)
    if bgr is None:
        raise ValueError(f"Could not read image: {path}")
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)


def scaled_image(image: np.ndarray, max_side: int) -> tuple[np.ndarray, float, float]:
    height, width = image.shape[:2]
    scale = min(1.0, max_side / max(height, width))
    small = cv2.resize(image, (max(1, round(width * scale)), max(1, round(height * scale))),
                       interpolation=cv2.INTER_AREA if scale < 1 else cv2.INTER_LINEAR)
    return small, small.shape[1] / width, small.shape[0] / height


def make_detector():
    if hasattr(cv2, "SIFT_create"):
        return cv2.SIFT_create(nfeatures=2500), cv2.NORM_L2
    return cv2.ORB_create(nfeatures=3500, fastThreshold=8), cv2.NORM_HAMMING


def feature_cache(files: list[Path], max_side: int, cache_size: int):
    detector, norm = make_detector()
    cache: OrderedDict[int, Features] = OrderedDict()

    def get(index: int) -> Features:
        if index in cache:
            cache.move_to_end(index)
            return cache[index]
        rgb = read_rgb(files[index])
        small, sx, sy = scaled_image(rgb, max_side)
        gray = cv2.cvtColor(small, cv2.COLOR_RGB2GRAY)
        keypoints, descriptors = detector.detectAndCompute(gray, None)
        item = Features(small, keypoints or [], descriptors, sx, sy)
        cache[index] = item
        while len(cache) > cache_size:
            cache.popitem(last=False)
        return item

    return get, norm


def estimate_source_to_target(source: Features, target: Features, norm: int):
    if source.descriptors is None or target.descriptors is None:
        return None
    matcher = cv2.BFMatcher(norm)
    try:
        pairs = matcher.knnMatch(source.descriptors, target.descriptors, k=2)
    except cv2.error:
        return None
    good = [first for first, second in pairs if first.distance < 0.76 * second.distance]
    if len(good) < 12:
        return None
    src_points = np.float32([source.keypoints[item.queryIdx].pt for item in good])
    dst_points = np.float32([target.keypoints[item.trainIdx].pt for item in good])
    matrix, inlier_mask = cv2.findHomography(src_points, dst_points, cv2.RANSAC, 3.0)
    if matrix is None or inlier_mask is None:
        return None
    keep = inlier_mask.ravel().astype(bool)
    inlier_count = int(keep.sum())
    ratio = inlier_count / len(good)
    if inlier_count < 10 or ratio < 0.22:
        return None
    height, width = target.small_rgb.shape[:2]
    xy = dst_points[keep]
    coverage = ((xy[:, 0].max() - xy[:, 0].min()) *
                (xy[:, 1].max() - xy[:, 1].min())) / (width * height)
    if coverage < 0.035:
        return None
    projected = cv2.perspectiveTransform(src_points[keep, None, :], matrix)[:, 0, :]
    error = np.linalg.norm(projected - dst_points[keep], axis=1)
    median_error = float(np.median(error))
    if median_error > 2.5:
        return None
    return matrix, {"inliers": inlier_count, "match_ratio": ratio,
                    "coverage": float(coverage), "median_error_px": median_error,
                    "matches": good, "inlier_mask": keep}


def exposure_gain(source: Features, target: Features, match_info: dict) -> np.ndarray:
    matches = match_info["matches"]
    inliers = match_info["inlier_mask"]
    src_xy = np.rint([source.keypoints[matches[i].queryIdx].pt
                      for i, keep in enumerate(inliers) if keep]).astype(int)
    dst_xy = np.rint([target.keypoints[matches[i].trainIdx].pt
                      for i, keep in enumerate(inliers) if keep]).astype(int)
    sh, sw = source.small_rgb.shape[:2]
    th, tw = target.small_rgb.shape[:2]
    src_xy[:, 0] = np.clip(src_xy[:, 0], 0, sw - 1)
    src_xy[:, 1] = np.clip(src_xy[:, 1], 0, sh - 1)
    dst_xy[:, 0] = np.clip(dst_xy[:, 0], 0, tw - 1)
    dst_xy[:, 1] = np.clip(dst_xy[:, 1], 0, th - 1)
    src_values = source.small_rgb[src_xy[:, 1], src_xy[:, 0]].astype(np.float32)
    dst_values = target.small_rgb[dst_xy[:, 1], dst_xy[:, 0]].astype(np.float32)
    src_median = np.median(src_values, axis=0) + 1.
    dst_median = np.median(dst_values, axis=0) + 1.
    return np.clip(dst_median / src_median, 0.72, 1.38).astype(np.float32)


def full_resolution_homography(matrix_small: np.ndarray, source: Features,
                               target: Features) -> np.ndarray:
    source_scale = np.diag([source.scale_x, source.scale_y, 1.0])
    target_scale = np.diag([target.scale_x, target.scale_y, 1.0])
    return np.linalg.inv(target_scale) @ matrix_small @ source_scale


def process_session(session_dir: Path, image_output_dir: Path, masks_output_dir: Path,
                    report_path: Path, *, window: int = 20, max_side: int = 1600,
                    min_neighbors: int = 2, difference_threshold: float = 25.,
                    consensus_threshold: float = 17., max_fill_fraction: float = 0.90,
                    feather_px: int = 1,
                    frame_callback: Callable[[dict], None] | None = None) -> dict:
    images_dir = session_dir / "images"
    files = image_files(images_dir)
    image_output_dir.mkdir(parents=True, exist_ok=True)
    masks_output_dir.mkdir(parents=True, exist_ok=True)
    get_features, matcher_norm = feature_cache(files, max_side, 2 * window + 3)
    report = {"method": "planar-homography-multiview-reprojection",
              "source_session": str(session_dir), "image_count": len(files),
              "parameters": {"window": window, "max_side": max_side,
                             "min_neighbors": min_neighbors,
                             "difference_threshold": difference_threshold,
                             "consensus_threshold": consensus_threshold,
                             "max_fill_fraction": max_fill_fraction},
              "images": []}

    reference_size = None
    for index, path in enumerate(files):
        target_features = get_features(index)
        target_small = target_features.small_rgb
        small_h, small_w = target_small.shape[:2]
        candidates = []
        pair_reports = []
        candidate_indices = [j for j in range(max(0, index - window),
                                               min(len(files), index + window + 1)) if j != index]
        # Keep nearby coverage while sampling throughout long passes so distant
        # unobstructed views can contribute without an unbounded all-pairs cost.
        if len(candidate_indices) > 16:
            nearby = sorted(candidate_indices, key=lambda j: abs(j - index))[:8]
            remaining = [j for j in candidate_indices if j not in set(nearby)]
            slots = np.linspace(0, len(remaining) - 1, 8).round().astype(int)
            candidate_indices = sorted(set(nearby) | {remaining[slot] for slot in slots})
        for source_index in candidate_indices:
            source_features = get_features(source_index)
            alignment = estimate_source_to_target(source_features, target_features, matcher_norm)
            if alignment is None:
                continue
            matrix_small, match_info = alignment
            warped_small = cv2.warpPerspective(source_features.small_rgb, matrix_small,
                                               (small_w, small_h), flags=cv2.INTER_LINEAR,
                                               borderMode=cv2.BORDER_CONSTANT)
            source_valid = np.ones(source_features.small_rgb.shape[:2], np.uint8) * 255
            valid = cv2.warpPerspective(source_valid, matrix_small, (small_w, small_h),
                                        flags=cv2.INTER_NEAREST,
                                        borderMode=cv2.BORDER_CONSTANT) > 0
            gain = exposure_gain(source_features, target_features, match_info)
            warped_small = np.clip(warped_small.astype(np.float32) * gain, 0, 255)
            candidates.append({"index": source_index, "features": source_features,
                               "matrix": matrix_small, "gain": gain,
                               "rgb": warped_small, "valid": valid})
            pair_reports.append({"image": files[source_index].name,
                                 "inliers": match_info["inliers"],
                                 "match_ratio": round(match_info["match_ratio"], 3),
                                 "overlap_coverage": round(match_info["coverage"], 3),
                                 "median_reprojection_error_px": round(match_info["median_error_px"], 3)})

        target_full = read_rgb(path)
        if reference_size is None:
            reference_size = target_full.shape[:2]
        if target_full.shape[:2] != reference_size:
            raise ValueError("All images must have matching pixel dimensions and orientation")

        blank_mask = np.zeros((small_h, small_w), dtype=np.uint8)
        confidence_small = np.zeros((small_h, small_w), dtype=np.uint8)
        filled = target_full.copy()
        status = "no-aligned-neighbors" if len(candidates) < min_neighbors else "no-stable-occlusion-candidate"
        replaced_fraction = 0.0
        stable_fraction = 0.0
        changed_fraction = 0.0
        filtered_fraction = 0.0
        if len(candidates) >= min_neighbors:
            neighbor_rgb = np.stack([item["rgb"] for item in candidates], axis=0)
            neighbor_valid = np.stack([item["valid"] for item in candidates], axis=0)
            neighbor_count = neighbor_valid.sum(axis=0)
            values = np.where(neighbor_valid[..., None], neighbor_rgb, np.nan)
            with warnings.catch_warnings():
                warnings.simplefilter("ignore", RuntimeWarning)
                consensus = np.nanmedian(values, axis=0)
                deviation = np.nanmedian(np.abs(values - consensus[None, ...]).mean(axis=3), axis=0)
            target_delta = np.abs(target_small.astype(np.float32) - consensus).mean(axis=2)
            stable = (neighbor_count >= min_neighbors) & (deviation <= consensus_threshold)
            replace = stable & (target_delta >= difference_threshold)
            stable_fraction = float(stable.mean())
            changed_fraction = float(replace.mean())
            if np.any(replace):
                # Thresholded difference maps contain scattered texture and
                # compression noise. Remove isolated pixels before expanding
                # the edge slightly for a clean replacement boundary.
                cleanup = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
                replace = cv2.morphologyEx(replace.astype(np.uint8),
                                           cv2.MORPH_OPEN, cleanup) > 0
                filtered_fraction = float(replace.mean())
            if np.any(replace):
                dilate_size = max(0, int(feather_px))
                if dilate_size:
                    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE,
                                                       (2 * dilate_size + 1, 2 * dilate_size + 1))
                    replace = cv2.dilate(replace.astype(np.uint8), kernel) > 0
                    replace &= (neighbor_count >= min_neighbors)
                if float(replace.mean()) > max_fill_fraction:
                    replace[:] = False
                    status = "rejected-large-mask"
                else:
                    distances = np.abs(neighbor_rgb - consensus[None, ...]).mean(axis=3)
                    distances[~neighbor_valid] = np.inf
                    source_choice = distances.argmin(axis=0)
                    source_choice[~replace] = 255
                    # Upsample the same geometric transform and source choice,
                    # preserving the original capture resolution.
                    replace_full = cv2.resize(replace.astype(np.uint8),
                                              (target_full.shape[1], target_full.shape[0]),
                                              interpolation=cv2.INTER_NEAREST).astype(bool)
                    choices_full = cv2.resize(source_choice.astype(np.uint8),
                                              (target_full.shape[1], target_full.shape[0]),
                                              interpolation=cv2.INTER_NEAREST)
                    source_valid_full = np.zeros(replace_full.shape, dtype=bool)
                    for choice, candidate in enumerate(candidates):
                        if not np.any(choices_full == choice):
                            continue
                        source_full = read_rgb(files[candidate["index"]])
                        matrix_full = full_resolution_homography(
                            candidate["matrix"], candidate["features"], target_features)
                        warped_full = cv2.warpPerspective(source_full, matrix_full,
                                                         (target_full.shape[1], target_full.shape[0]),
                                                         flags=cv2.INTER_LINEAR,
                                                         borderMode=cv2.BORDER_CONSTANT)
                        gain = candidate["gain"]
                        warped_full = np.clip(warped_full.astype(np.float32) * gain,
                                              0, 255).astype(np.uint8)
                        source_valid = np.ones(source_full.shape[:2], np.uint8) * 255
                        valid_full = cv2.warpPerspective(source_valid, matrix_full,
                                                        (target_full.shape[1], target_full.shape[0]),
                                                        flags=cv2.INTER_NEAREST,
                                                        borderMode=cv2.BORDER_CONSTANT) > 0
                        selected = replace_full & (choices_full == choice) & valid_full
                        filled[selected] = warped_full[selected]
                        source_valid_full |= selected
                    replace_full &= source_valid_full
                    if feather_px > 0 and np.any(replace_full):
                        # Soften only the replacement boundary; interior texture
                        # remains copied from a real neighboring capture.
                        alpha = cv2.GaussianBlur(replace_full.astype(np.float32),
                                                 (0, 0), sigmaX=max(1., feather_px * 2.))
                        alpha = np.clip(alpha, 0, 1)[..., None]
                        filled = np.clip(filled.astype(np.float32) * alpha +
                                         target_full.astype(np.float32) * (1 - alpha),
                                         0, 255).astype(np.uint8)
                    # Record only pixels that actually received a valid source
                    # pixel at full resolution (not merely the proxy decision).
                    blank_mask = replace_full.astype(np.uint8) * 255
                    confidence = np.clip(1. - deviation / max(1., consensus_threshold), 0, 1)
                    confidence *= np.minimum(1., neighbor_count / max(1, min_neighbors))
                    confidence_small = np.where(replace, confidence * 255, 0).astype(np.uint8)
                    replaced_fraction = float(replace_full.mean())
                    status = "filled" if replaced_fraction > 0 else "no-valid-source-pixels"

        out_path = image_output_dir / path.name
        if status == "filled":
            with Image.open(path) as original:
                exif = original.info.get("exif")
                save_kwargs = {"quality": 98, "subsampling": 0, "optimize": True}
                if exif:
                    save_kwargs["exif"] = exif
                Image.fromarray(filled, mode="RGB").save(out_path, **save_kwargs)
        else:
            shutil.copy2(path, out_path)
        cv2.imwrite(str(masks_output_dir / f"{path.name}.png"),
                    blank_mask)
        cv2.imwrite(str(masks_output_dir / f"{path.name}.confidence.png"),
                    cv2.resize(confidence_small, (target_full.shape[1], target_full.shape[0]),
                               interpolation=cv2.INTER_LINEAR))
        image_report = {"capture": path.name, "status": status,
                        "aligned_neighbor_count": len(candidates),
                        "stable_pixel_fraction": round(stable_fraction, 6),
                        "occlusion_candidate_fraction": round(changed_fraction, 6),
                        "filtered_candidate_fraction": round(filtered_fraction, 6),
                        "replaced_pixel_fraction": round(replaced_fraction, 6),
                        "neighbors": pair_reports}
        report["images"].append(image_report)
        if frame_callback is not None:
            frame_callback({**image_report, "image_path": str(out_path),
                            "mask_path": str(masks_output_dir / f"{path.name}.png"),
                            "index": index + 1, "total": len(files)})
        if (index + 1) % 10 == 0 or index + 1 == len(files):
            print(f"[mvi] {index + 1}/{len(files)} images")

    report["filled_images"] = sum(item["status"] == "filled" for item in report["images"])
    report_path.parent.mkdir(parents=True, exist_ok=True)
    report_path.write_text(json.dumps(report, indent=2), encoding="utf-8")
    return report


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session-dir", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True,
                        help="Directory for inpainted images, masks and report")
    parser.add_argument("--window", type=int, default=20,
                        help="Neighbor captures to inspect on either side")
    parser.add_argument("--max-side", type=int, default=1600,
                        help="Maximum side for alignment and occlusion detection")
    parser.add_argument("--min-neighbors", type=int, default=2)
    parser.add_argument("--difference-threshold", type=float, default=25.)
    parser.add_argument("--consensus-threshold", type=float, default=17.)
    parser.add_argument("--max-fill-fraction", type=float, default=.90,
                        help="Reject large candidate masks only when explicitly set below 1")
    parser.add_argument("--feather-px", type=int, default=1)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if args.output_dir.exists():
        raise SystemExit(f"Output already exists: {args.output_dir}")
    report = process_session(args.session_dir, args.output_dir / "images",
                             args.output_dir / "masks",
                             args.output_dir / "multiview_report.json",
                             window=args.window, max_side=args.max_side,
                             min_neighbors=args.min_neighbors,
                             difference_threshold=args.difference_threshold,
                             consensus_threshold=args.consensus_threshold,
                             max_fill_fraction=args.max_fill_fraction,
                             feather_px=args.feather_px)
    for name in ("manifest.jsonl",):
        source = args.session_dir / name
        if source.exists():
            shutil.copy2(source, args.output_dir / name)
    metadata = args.session_dir / "metadata"
    if metadata.exists():
        shutil.copytree(metadata, args.output_dir / "metadata")
    print(f"[mvi] output: {args.output_dir} · filled {report['filled_images']}/{report['image_count']} images")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
