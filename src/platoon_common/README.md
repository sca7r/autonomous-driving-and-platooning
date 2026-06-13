# platoon_common

**Layer:** Shared library

Common utilities every package can import: matched QoS profiles, heartbeat publishing, and a heartbeat monitor. Keeping these in one place prevents the QoS mismatches and ad-hoc liveness checks that otherwise creep across packages.

## What it provides

### QoS profiles (`platoon_common.qos`)

| Profile | Reliability | Durability | Use for |
|---|---|---|---|
| `SENSOR_QOS` | best-effort | volatile | high-rate sensor streams (LiDAR, camera, pose) |
| `COMMAND_QOS` | reliable | volatile | actuator / control commands |
| `STATE_QOS` | reliable | transient-local | latched state (a late subscriber gets the current value) |
| `EVENT_QOS` | reliable | volatile | one-shot events (e-stop, answers) |

### Heartbeats (`platoon_common.heartbeat`)

- `Heartbeat(node, period_s)` — publishes the node name on `/heartbeat/<node>` on a timer.
- `HeartbeatMonitor(node, watched, timeout_s)` — subscribes to those topics, records last-seen times, and reports `stale_nodes()` / `all_alive()`.

## Usage

```python
from platoon_common import SENSOR_QOS, Heartbeat
self.create_subscription(LaserScan, '/scan', cb, SENSOR_QOS)
self._hb = Heartbeat(self, period_s=1.0)
```

## Build

```bash
colcon build --packages-select platoon_common
source install/setup.bash
```
