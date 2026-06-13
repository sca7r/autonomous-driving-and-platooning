# Lateral Controller

**Layer:** Control

A standalone geometric steering controller that converts a desired velocity into a steering angle using the Ackermann (bicycle) model.

## How it works

It stores the most recent `/trj_vel` `Twist` and, on a 1 Hz timer, computes the steering angle as `atan2(wheelbase · angular_z, linear_x)` — the Ackermann relationship between path curvature and front-wheel angle. The result is clamped to `±max_steering_angle` and published as an `AckermannDrive` (with a fixed steering-rate and zero speed; speed is owned by the longitudinal/trajectory controllers).

## Inputs

| From | Topic | Message | Description |
|---|---|---|---|
| Trajectory Planner | /trj_vel | geometry_msgs/Twist | Desired linear/angular velocity |

## Outputs

| To | Topic | Message | Description |
|---|---|---|---|
| Arbiter / CAN | /ackermann_cmd | ackermann_msgs/AckermannDrive | Steering angle and rate |

## Parameters

| Name | Default | Description |
|---|---|---|
| `wheelbase` | 2.5 m | Distance between axles, used in the Ackermann formula |
| `max_steering_angle` | 0.5 rad | Steering clamp |

## Running

```bash
ros2 run platoon_lateral_controller platoon_lateral_controller
```

## Notes

Remap `/ackermann_cmd` to `/cmd/autonomous` when running with the command arbiter.

## Build

```bash
colcon build --packages-select platoon_lateral_controller
source install/setup.bash
```
