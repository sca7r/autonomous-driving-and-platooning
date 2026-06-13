# Trajectory Planner

**Layer:** Decision / Control

Tracks the planned path and turns it into steering and speed commands. Hosts the `ros2can` controller that drives the vehicle along the path.

## How it works

The controller runs a 20 Hz control loop combining two classic algorithms:

1. **Pure Pursuit (steering).** A dynamic look-ahead distance `L = min + gain · v` is clipped to `[min_lookahead, max_lookahead]`. The node finds the point on the path roughly `L` ahead of the vehicle and computes the steering angle that curves the vehicle onto it, scaled by `steering_amplification` and clamped.
2. **PID (speed).** A PID controller (`kp, ki, kd`) drives the measured speed (from `/ego_twist`) toward `max_speed`, with an integral term accumulated over the loop.
3. **Stopping.** When the vehicle is within `goal_tolerance` of the final path point, or there is no valid path/look-ahead point, it commands zero speed and steering.

The resulting `AckermannDrive` is published every cycle.

## Inputs

| From | Topic | Message | Description |
|---|---|---|---|
| Ego Localization | /ego_pose | geometry_msgs/PoseStamped | Current pose |
| Ego Localization | /ego_twist | geometry_msgs/TwistStamped | Current speed (for PID + look-ahead) |
| Path Planner | /planned_path | nav_msgs/Path | Path to track |

## Outputs

| To | Topic | Message | Description |
|---|---|---|---|
| Actuators (CAN) / Arbiter | ackermann_drive | ackermann_msgs/AckermannDrive | Steering + speed command |

## Running

```bash
ros2 run platoon_trajectoryplanner controller
```

## Notes

Gains were tuned empirically. With the supervision layer, publish to `/cmd/autonomous` so the command arbiter can mediate (`--ros-args -r ackermann_drive:=/cmd/autonomous`).

## Build

```bash
colcon build --packages-select platoon_trajectoryplanner
source install/setup.bash
```
