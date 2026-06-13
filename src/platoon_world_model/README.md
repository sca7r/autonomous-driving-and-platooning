# World Model

**Layer:** World Model

Aggregates the perception outputs into a single, consistent situational snapshot that decision and safety read from — instead of each subscribing to many raw topics.

## How it works

Implemented as a **managed (lifecycle) node**. On `configure` it creates its publishers and subscriptions; on `activate` it starts the publish timer and a heartbeat. While active it:

1. **Caches the latest value** of every perception input (ego pose, georeferenced position, obstacle flag, plate, vehicle state, neighbour positions), each with the appropriate QoS from `platoon_common`.
2. **Debounces the obstacle flag.** A streak counter requires `obstacle_debounce_frames` consecutive positive frames before `/world_model/obstacle_ahead` flips true (and the same to clear), so a single noisy return cannot trip the safety layer.
3. **Publishes a snapshot.** On a fixed timer it serializes the cached state to JSON and publishes it on `/world_model/state` with latched (transient-local) QoS, so any consumer that starts late immediately receives the current world state.

## Inputs

| From | Topic | Message | Description |
|---|---|---|---|
| Ego Localization | /ego_pose | geometry_msgs/PoseStamped | Ego pose |
| Ego Localization | /ego_lat_lon | platoon_msgs/EgoLatLon | Georeferenced position |
| Obstacle Detector | /obstacle | std_msgs/Bool | Raw obstacle flag |
| Number Plate Reader | /numberplate | std_msgs/String | Detected plate |
| Decision | /vehicle_state | yasmin_msgs/State | Current FSM state |
| V2X | /filtered_vehicles_enu | geometry_msgs/PoseArray | Neighbour positions |

## Outputs

| To | Topic | Message | Description |
|---|---|---|---|
| Decision / Safety | /world_model/state | std_msgs/String (JSON) | Latched situational snapshot |
| Safety | /world_model/obstacle_ahead | std_msgs/Bool | Debounced obstacle flag |

## Parameters

| Name | Default | Description |
|---|---|---|
| `publish_period_s` | 0.1 | Snapshot publish period |
| `obstacle_debounce_frames` | 3 | Consecutive frames required to flip the obstacle flag |
| `heartbeat_period_s` | 1.0 | Heartbeat period |

## Running

```bash
# brought up automatically by the bringup launch; or manually:
ros2 run platoon_world_model world_model --ros-args --params-file <world_model.yaml>
ros2 lifecycle set /world_model configure
ros2 lifecycle set /world_model activate
```

## Build

```bash
colcon build --packages-select platoon_world_model
source install/setup.bash
```
