# Communication Handler

**Layer:** Communications

Glue between the user interface, the server, and the lead vehicle. Translates user selections into server requests and surfaces lead-vehicle answers to the rest of the stack.

## How it works

The handler keeps the latest platoon list and the currently selected lead-vehicle id, and reacts to three inputs:

1. **User selection** (`/user_inputs`): stores the chosen `lv_id`, builds an `HvInfo` with the host's details, and publishes it to the server on `/request_to_server`.
2. **Platoon list** (`/server_info`): cached and republished on `/platoon_list` for the UI.
3. **Lead-vehicle info** (`/lv_info`): the answer is forwarded on `/lv_answer` and the vacant slot on `/vacant_spot`.

It also derives the **expected number plate**: it looks up the selected lead-vehicle id in the platoon list and publishes that plate on `/expected_numberplate`, which the decision component compares against the plate detected ahead.

## Inputs

| From | Topic | Message | Description |
|---|---|---|---|
| User Interface | /user_inputs | platoon_msgs/UserInputs | Driver selection |
| Server | /server_info | platoon_msgs/PlatoonList | Available platoons |
| Server | /lv_info | platoon_msgs/LvInfo | Lead-vehicle answer + slot |

## Outputs

| To | Topic | Message | Description |
|---|---|---|---|
| Server | /request_to_server | platoon_msgs/HvInfo | Host join request |
| UI | /platoon_list | platoon_msgs/PlatoonList | Republished list |
| Decision | /expected_numberplate | std_msgs/String | Plate of the selected lead vehicle |
| Decision | /lv_answer | platoon_msgs/LvAnswer | Forwarded answer |
| Path Planner | /vacant_spot | geometry_msgs/PoseStamped | Assigned slot |

## Running

```bash
ros2 run communication_handler communication_handler_node
```

## Build

```bash
colcon build --packages-select communication_handler
source install/setup.bash
```
