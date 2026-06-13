# Decision Component

**Layer:** Decision

Runs the platooning state machine that decides who controls the vehicle and when it transitions between manual, joining, and platooning.

## How it works

The component is built on **YASMIN**, a hierarchical finite-state-machine library. A shared `Blackboard` holds every input flag; the ROS subscriptions only write to the blackboard, while the FSM runs in its own thread and reads from it. This separates I/O from control logic.

**States and transitions:**

- **Manual** → `request_initiated` when the driver requests the platoon list.
- **RequestInitiated** → `joining` when the driver confirms handover *and* the lead vehicle accepts; → `manual` on reject/deny.
- **Joining** → `obstacle_infront` if `/obstacle` is true; → `manual` on user abort; → `platooning` when the detected plate equals the expected plate (compared with spaces stripped).
- **ObstacleInfront** → `joining` once the obstacle clears; → `manual` on takeover.
- **Platooning** → `leaving` when the driver initiates leaving or the destination is reached.
- **Leaving** → `manual` when leaving completes.

Each state busy-waits on its blackboard conditions and returns the next outcome; a global `stop` flag forces a return to `manual`. A 20 Hz timer publishes the current state as a `yasmin_msgs/State` (with the integer id below). Detected plates are validated against an allow-list before being accepted.

**State id mapping:** 0 manual · 1 request_initiated · 2 joining · 3 obstacle_infront · 4 platooning · 5 leaving.

## Inputs

| From | Topic | Message | Description |
|---|---|---|---|
| User Interface | /user_inputs | platoon_msgs/UserInputs | Driver commands |
| Communication | /lv_answer | platoon_msgs/LvAnswer | Lead-vehicle accept/deny |
| Communication | /expected_numberplate | std_msgs/String | Plate of the vehicle to follow |
| Number Plate Reader | /numberplate | std_msgs/String | Detected plate ahead |
| Obstacle Detector | /obstacle | std_msgs/Bool | Obstacle-ahead flag |

## Outputs

| To | Topic | Message | Description |
|---|---|---|---|
| Path Planner | /vehicle_state | yasmin_msgs/State | Current state (name + id) |

## Running

```bash
ros2 run platoon_decision_component platoon_decision_component
```

## Notes

Depends on `yasmin` and `yasmin_msgs`. A `YasminViewerPub` is published so the FSM can be inspected live in the YASMIN viewer.

## Build

```bash
colcon build --packages-select platoon_decision_component
source install/setup.bash
```
