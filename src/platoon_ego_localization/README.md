# Ego Localization

**Layer:** Perception

Provides the ego vehicle's pose, its georeferenced position, and a smoothed velocity/turn-rate estimate.

## How it works

The node subscribes to the OptiTrack `/pose_modelcars` stream and, for each update, selects the rigid body whose name matches `car_id`, then produces three outputs:

1. **Pose.** The selected rigid-body pose is republished directly as a `PoseStamped` on `/ego_pose`.
2. **Georeferenced position.** The local ENU `(x, y)` is converted to latitude/longitude/altitude with `pymap3d.enu2geodetic`, using the model-city origin (`lat_0, lon_0, alt_0`). The result is scaled by 1e7 to integer microdegrees and published as `EgoLatLon`.
3. **Velocity (Kalman filter).** A 9-state constant-acceleration Kalman filter (via `filterpy`) tracks position, velocity, and acceleration for `x`, `y`, and yaw `phi`. The state-transition matrix `F` integrates acceleration over `dt = 1/30 s`; the measurement matrix `H` exposes only `[x, y, phi]` (yaw is recovered from the pose quaternion). Each cycle runs `predict()` then `update(measurement)`, and the estimated `[x_dot, y_dot, yaw_dot]` are published as a `TwistStamped` on `/ego_twist`.

A finite-difference ground truth is also published on `/gt` for evaluating the filter, and the filter state is appended to a timestamped CSV in `log_dir`.

## Inputs

| From | Topic | Message | Description |
|---|---|---|---|
| OptiTrack | /pose_modelcars | mocap_msgs/RigidBodies | Motion-capture poses of all model cars |

## Outputs

| To | Topic | Message | Description |
|---|---|---|---|
| Path / Trajectory | /ego_pose | geometry_msgs/PoseStamped | Ego pose |
| Trajectory | /ego_twist | geometry_msgs/TwistStamped | Kalman-filtered velocity and turn rate |
| Decision / Planning | /ego_lat_lon | platoon_msgs/EgoLatLon | Georeferenced ego position |
| (eval) | /gt | geometry_msgs/TwistStamped | Finite-difference ground-truth velocity |

## Parameters

| Name | Default | Description |
|---|---|---|
| `log_dir` | `./src/platoon_ego_localization/logs` | Directory for Kalman-filter CSV logs (created if missing) |

## Running

```bash
ros2 run platoon_ego_localization platoon_ego_localization
```

## Notes

The constant-acceleration model assumes a ~30 Hz OptiTrack rate. The origin coordinates and `car_id` are set in the node and can be promoted to parameters.

## Build

```bash
colcon build --packages-select platoon_ego_localization
source install/setup.bash
```
