# Number Plate Reader

**Layer:** Perception

Detects and reads the number plate of the vehicle directly ahead from the camera feed, so the decision component can confirm the host is following the correct lead.

## How it works

On each `/color/image_raw` frame the node converts the ROS image to OpenCV with `cv_bridge`, then runs a classic plate-localization pipeline:

1. **Pre-process.** Resize to 600 px wide, convert to grayscale, and apply a bilateral filter (`d=11`, `sigma=17`) to smooth noise while keeping edges sharp.
2. **Edge + contour detection.** Run Canny (`170, 200`) and `findContours`, then keep the ten largest contours by area.
3. **Find the plate.** For each candidate, approximate the polygon with `approxPolyDP` at 2% of its perimeter; the first contour that reduces to **four vertices** is taken to be the rectangular plate.
4. **Crop and OCR.** Build a mask for that contour, crop its bounding box from the grayscale image, and pass it to **Tesseract** (`--psm 8`, single-word mode) to read the text.
5. **Publish** the recognized string on `detected_number_plate`.

If no four-sided contour is found the node reports `No Plate Found` and publishes nothing for that frame.

## Inputs

| From | Topic | Message | Description |
|---|---|---|---|
| Camera | /color/image_raw | sensor_msgs/Image | Raw colour image |

## Outputs

| To | Topic | Message | Description |
|---|---|---|---|
| Decision | detected_number_plate | std_msgs/String | Recognized plate text of the vehicle ahead |

## Running

```bash
ros2 run number_plate_reader number_plate_reader
```

## Notes

Requires OpenCV, `imutils`, and the Tesseract OCR engine with the `pytesseract` binding (`tesseract_cmd` defaults to `/usr/bin/tesseract`). The decision component reads the plate on `/numberplate`; remap on launch if needed (`--ros-args -r detected_number_plate:=/numberplate`).

## Build

```bash
colcon build --packages-select number_plate_reader
source install/setup.bash
```
