# Longitudinal Controller

**Layer:** Control

Controls speed and the gap to the vehicle ahead. Two nodes are provided: a simple pub/sub scaffold and a PID variant.

## How it works

`longitudinal_pubsub_node` subscribes to `/trj_vel` and, on a timer, publishes an `AccelStamped` acceleration command on `/accel_command` — it currently emits a fixed demonstration acceleration and is the integration scaffold for the controller. `lc_pid_node` is the PID variant that closes the loop on the desired versus measured speed to produce the acceleration/speed command for gap keeping.

## Inputs

| From | Topic | Message | Description |
|---|---|---|---|
| Trajectory Planner | /trj_vel | geometry_msgs/Twist | Desired longitudinal velocity |

## Outputs

| To | Topic | Message | Description |
|---|---|---|---|
| Arbiter / CAN | /accel_command | geometry_msgs/AccelStamped | Acceleration command |

## Running

```bash
ros2 run platoon_longitudinal_controller longitudinal_pubsub_node
# PID variant:
ros2 run platoon_longitudinal_controller lc_pid_node
```

## Build

```bash
colcon build --packages-select platoon_longitudinal_controller
source install/setup.bash
```
