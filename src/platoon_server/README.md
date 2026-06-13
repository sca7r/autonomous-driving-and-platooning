# Server

**Layer:** Communications

Central registry and matchmaker. Keeps the list of active platoons and routes a host vehicle's join request to the chosen lead vehicle.

## How it works

The server maintains an `active_platoons` dictionary keyed by lead-vehicle id. Its logic is event-driven plus a 20 Hz publish timer:

1. **Register platoons.** Each `/response_lv` (`LvInfo`) updates that lead vehicle's entry (plate, destination, ETA, distance). The server rebuilds a `PlatoonList` from the dictionary, parsing the ETA (`'28min'` → `28`) and distance (`'25.8km'` → `25.8`) into numeric fields.
2. **Route requests.** A `/request_to_server` (`HvInfo`) names the lead vehicle the host wants to join; the server forwards it on `/request_to_lv` and, when that lead vehicle's `LvInfo` matches the request, relays the accept/deny and the assigned vacant slot back on `/lv_info`.
3. **Broadcast.** The timer continuously republishes the current platoon list, the lead-vehicle response, and the routed request so all parties stay in sync.

## Inputs

| From | Topic | Message | Description |
|---|---|---|---|
| Lead Vehicle | /response_lv | platoon_msgs/LvInfo | Lead-vehicle status + answer |
| Host Vehicle | /request_to_server | platoon_msgs/HvInfo | Join request naming a lead vehicle |

## Outputs

| To | Topic | Message | Description |
|---|---|---|---|
| Host Vehicle / UI | /server_info | platoon_msgs/PlatoonList | Available platoons |
| Host Vehicle | /lv_info | platoon_msgs/LvInfo | Routed lead-vehicle answer + slot |
| Lead Vehicle | /request_to_lv | platoon_msgs/HvInfo | Forwarded join request |

## Running

```bash
ros2 run platoon_server platoon_server
```

## Build

```bash
colcon build --packages-select platoon_server
source install/setup.bash
```
