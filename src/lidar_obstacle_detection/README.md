# LiDAR Obstacle Detector

**Layer:** Perception

Flags whether there is an obstacle directly ahead of the vehicle, so the safety and decision layers can fall back to manual control before a collision.

## How it works

The node subscribes to the LiDAR `LaserScan` with a best-effort sensor QoS and runs this on every scan:

1. **Define the frontal cone.** The scan is an array of ranges spanning the sensor's field of view. The node computes the index of the array centre (`len(ranges)//2`), applies a fixed mounting offset of `-45°` converted to index units via `angle_increment`, and takes a window of `±angle_range/2` around that point. This isolates a narrow wedge pointing straight ahead.
2. **Threshold the cone.** It scans the indices in that window and, ignoring invalid `0.0` returns, checks whether any measured range is `<= distance_threshold`.
3. **Publish the verdict.** A `std_msgs/Bool` is published on `/obstacle` — `True` as soon as one beam in the cone is within the threshold, otherwise `False`.

The check is intentionally cheap (a single bounded loop with early exit) so it keeps up with the full LiDAR rate.

## Inputs

| From | Topic | Message | Description |
|---|---|---|---|
| LiDAR | /scan | sensor_msgs/LaserScan | Raw scan (best-effort sensor QoS) |

## Outputs

| To | Topic | Message | Description |
|---|---|---|---|
| Decision / Safety | /obstacle | std_msgs/Bool | True if any beam in the frontal cone is within the distance threshold |

## Parameters

| Name | Default | Description |
|---|---|---|
| `angle_range` | 36° | Angular width of the frontal cone that is checked |
| `distance_threshold` | 0.8 m | A return at or below this distance counts as an obstacle |

## Running

```bash
ros2 run lidar_obstacle_detector lidar_obstacle_detector
```

## Build

```bash
colcon build --packages-select lidar_obstacle_detector
source install/setup.bash
```
