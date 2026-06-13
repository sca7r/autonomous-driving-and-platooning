# Object Processing

**Layer:** Perception (helper)

Standalone image/number-plate helper scripts that support the perception pipeline. Not a ROS 2 package (no `package.xml`), so colcon does not build it; the scripts are imported or run directly.

## How it works

`numberplate_to_text.py` loads an image, applies OpenCV pre-processing (grayscale, filtering, edge/contour detection) to localize the plate region, and runs Tesseract OCR to extract the text — the same approach used by the `number_plate_reader` node, in a form convenient for offline testing on a single image.

## Contents

- `numberplate_to_text.py` — extract plate text from an image file.
- `test/` — scratch and validation scripts.

## Notes

Image paths are placeholders (`/home/user/...`); pass your own image path when running.
