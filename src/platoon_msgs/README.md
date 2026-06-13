# platoon_msgs

**Layer:** Interfaces

Shared ROS 2 message definitions used across the workspace. Build this package first so the generated bindings are available to every other package.

## How it works

Builds with `ament_cmake` and `rosidl`, generating Python/C++ bindings for each `.msg` in [`msg/`](msg). Components depend on it and import e.g. `from platoon_msgs.msg import LvInfo`.

## Messages

| Message | Fields (summary) | Purpose |
|---|---|---|
| `UserInputs` | request_list, reject_initiation, confirm_handover, abort_joining, confirm_takeover, initiate_leaving, selected_lv_id | Driver intent |
| `PlatoonList` | lv_id[], numberplate[], destination[], eta[], distance_to_destination[] | Offered platoons |
| `LvInfo` | answer, vacant_spot, lv_id, numberplate, destination, eta, distance | Lead-vehicle response |
| `LvAnswer` | accept, deny | Accept/deny flags |
| `HvInfo` | hv_id, lv_id, numberplate, destination, eta, distance, car_model, colour | Host identity/assignment |
| `ServerMsg` | flag, data, sender, receiver | Generic server envelope |
| `EgoLatLon` | latitude, longitude, altitude | Georeferenced ego position |
| `VehicleState` | state | Current state id |

## Build

```bash
colcon build --packages-select platoon_msgs
source install/setup.bash
```
