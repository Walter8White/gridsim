# Multi-view facade inpainting

This preprocessing step tries to remove an object that temporarily covers a
flat facade by copying facade pixels from other photographs in the same
capture sequence. It does not generate or hallucinate pixels, and it never
edits the original capture directory.

## Where it runs

Run it after a complete photo capture and before importing the derived set into
Pix4D. The order is:

1. Capture and save the original photographs and their metadata.
2. For each photograph, align nearby photographs to it with a planar
   homography. SIFT features are used when OpenCV provides them, otherwise ORB
   is used. RANSAC rejects inconsistent correspondences.
3. Warp the aligned neighboring views into the target photograph. Require
   agreeing pixels from multiple views and use their median and disagreement
   to find stable facade content that differs from the target (a possible
   occlusion).
4. Copy the aligned pixel from the neighbor closest to the multi-view median.
   If alignment, coverage, agreement, or the fill-area limit is inadequate,
   leave that image region unchanged.
5. Run the existing scale, CLAHE, and sharpening preparation, then send the
   derived image set to Pix4D.

The homography assumes the facade is planar. Moving camera viewpoints and
high overlap help. It can fail where the facade has little texture, strong
reflections or lighting changes, or where a foreground object dominates the
matching features. A region hidden in every photograph cannot be recovered and
is left alone. Inspect the masks and report before using a result for a final
reconstruction.

## Run with the Pix4D preparation script

Install the optional image tools if needed:

```sh
pip install -e '.[image-preprocessing]'
```

Then prepare a separate derived directory:

```sh
python scripts/prepare_pix4d_image_set.py \
  --session-dir captures/iphone_zaber/session_<timestamp> \
  --output-dir captures/processed/session_<timestamp> \
  --multi-view-inpaint
```

The output contains enhanced images in `images/`, binary replacement masks and
confidence maps in `masks/`, copied capture metadata, and
`multiview_report.json`. The report lists each image's accepted alignments and
the fraction of pixels replaced. To inspect just the inpainting result without
the scale/contrast/sharpening stage, use:

```sh
python scripts/multiview_inpaint_facade.py \
  --session-dir captures/iphone_zaber/session_<timestamp> \
  --output-dir captures/inpainted/session_<timestamp>
```

This is an initial classical-vision implementation. Thresholds and alignment
quality should be reviewed against real capture sequences before treating the
derived set as production-ready.
