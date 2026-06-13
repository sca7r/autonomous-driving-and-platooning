# Safety Layer

**Layer:** Safety / Operations

The cross-cutting safety layer: a supervisor that can preempt the stack, a command arbiter that is the single writer of `/ackermann_cmd`, and a diagnostics aggregator that turns heartbeats into standard diagnostics.

## How it works

**`safety_supervisor` (lifecycle node).** Continuously evaluates three hazards and latches an e-stop if any holds: an obstacle ahead (from `/world_model/obstacle_ahead`), a neighbour closer than `min_gap_m` (computed from the world-model snapshot), or a node failure (an `ERROR` on `/diagnostics`, or a missing heartbeat detected directly). When tripped it publishes `/safety/estop=true` and a zero `/safety/override_cmd`; it releases automatically once all hazards clear. It is independent of the decision FSM, so hazards are handled the same way in any state.

**`command_arbiter`.** The only node that publishes `/ackermann_cmd`. It merges three command sources by fixed priority — safety override (1) > manual/teleop (2) > autonomous (3) — and forwards only the highest-priority source that has published within `input_timeout_s`. A latched e-stop forces a zero command; if no source is fresh it holds the vehicle stopped. This keeps controllers decoupled from the actuator.

**`diagnostics_aggregator`.** Watches the heartbeats of key nodes and republishes their liveness as a `diagnostic_msgs/DiagnosticArray` on `/diagnostics` (OK / ERROR), which the supervisor and standard ROS monitors consume.

## Inputs

| From | Topic | Message | Description |
|---|---|---|---|
| World Model | /world_model/obstacle_ahead | std_msgs/Bool | Debounced obstacle flag |
| World Model | /world_model/state | std_msgs/String (JSON) | Snapshot, for neighbour-gap check |
| Controllers | /cmd/autonomous | ackermann_msgs/AckermannDrive | Autonomous command (arbiter input) |
| Teleop | /cmd/manual | ackermann_msgs/AckermannDrive | Manual command (arbiter input) |
| (internal) | /heartbeat/* | std_msgs/String | Node heartbeats |

## Outputs

| To | Topic | Message | Description |
|---|---|---|---|
| Arbiter | /safety/estop | std_msgs/Bool | Latched emergency-stop state |
| Arbiter | /safety/override_cmd | ackermann_msgs/AckermannDrive | Zero override command |
| Actuators (CAN) | /ackermann_cmd | ackermann_msgs/AckermannDrive | Final arbitrated command |
| Supervisor / monitors | /diagnostics | diagnostic_msgs/DiagnosticArray | Per-node liveness |

## Parameters

| Name | Default | Description |
|---|---|---|
| `min_gap_m` | 0.4 | Minimum allowed gap to a neighbour before e-stop |
| `input_timeout_s` | 0.5 | Freshness window for arbiter command sources |
| `heartbeat_timeout_s` | 3.0 | Heartbeat age before a node is considered failed |
| `watched_nodes` | see config | Nodes whose heartbeats are monitored |

## Running

```bash
# brought up automatically by the bringup launch; or manually:
ros2 run platoon_safety command_arbiter --ros-args --params-file <safety.yaml>
ros2 run platoon_safety diagnostics_aggregator --ros-args --params-file <safety.yaml>
ros2 run platoon_safety safety_supervisor --ros-args --params-file <safety.yaml>
ros2 lifecycle set /safety_supervisor configure && ros2 lifecycle set /safety_supervisor activate
```

## Notes

Controllers should publish on `/cmd/autonomous` (remap their `ackermann` output) so the arbiter mediates the final `/ackermann_cmd`.

## Build

```bash
colcon build --packages-select platoon_safety
source install/setup.bash
```
