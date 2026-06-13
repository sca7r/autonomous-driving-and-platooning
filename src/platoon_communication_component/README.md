# Communication Component

**Layer:** Communications

Application-side communication for the platoon join workflow. It relays user commands, lead-vehicle responses, and slot information between the user interface, the V2X transport, and the decision component.

## Inputs

| From | Topic | Message | Description |
|---|---|---|---|
| User Interface | /User_Inputs_Commands | platoon_msgs/UserInputs | Driver commands (request, abort, confirm/deny handover) |
| V2X Receiver | /Response_LV | platoon_msgs/LvAnswer | Lead-vehicle accept/deny answer |
| V2X Receiver | /Spot_info | geometry_msgs/Pose | Assigned slot pose in the platoon |
| Decision | /Vehicle_State | platoon_msgs/VehicleState | Current state of the system |

## Outputs

| To | Topic | Message | Description |
|---|---|---|---|
| Decision / V2X | various | platoon_msgs/* | Forwarded join-protocol messages |

## Running

```bash
ros2 run platoon_communication_component communication_node
ros2 run platoon_communication_component User_Inputs
ros2 run platoon_communication_component Lead_Vehicle
```

## Build

```bash
colcon build --packages-select platoon_communication_component
source install/setup.bash
```
