# User Interface

**Layer:** HMI

Terminal-based driver interface that walks the operator through the join workflow and publishes their intent.

## How it works

The node tracks the current vehicle state and drives a step-by-step terminal dialog that mirrors the decision FSM:

1. In **manual**, it asks whether to start platooning; on yes it requests the platoon list, prints the available platoons, and asks which lead vehicle to join.
2. In **request_initiated**, it waits for the lead-vehicle answer and asks the driver to confirm handover (or reject).
3. During **joining/platooning**, it offers takeover and leave options.

Each choice is published as a `UserInputs` message (the booleans the decision component consumes), and the selected slot/answer are published for the rest of the stack.

## Inputs

| From | Topic | Message | Description |
|---|---|---|---|
| Server | /lv_info | platoon_msgs/LvInfo | Lead-vehicle answer + slot |
| Decision | /vehicle_state | yasmin_msgs/State | Current state, to drive the dialog |
| Communication | /platoon_list | platoon_msgs/PlatoonList | Platoons to display |

## Outputs

| To | Topic | Message | Description |
|---|---|---|---|
| Decision | /user_inputs | platoon_msgs/UserInputs | Driver intent |
| Decision | /lv_answer | platoon_msgs/LvAnswer | Forwarded answer |
| Path Planner | /vacant_spot | geometry_msgs/Pose | Selected slot |

## Running

```bash
ros2 run platoon_user_interface platoon_user_interface
```

## Build

```bash
colcon build --packages-select platoon_user_interface
source install/setup.bash
```
