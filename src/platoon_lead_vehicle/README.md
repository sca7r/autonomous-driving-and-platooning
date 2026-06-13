# Lead Vehicle

**Layer:** Communications

Represents the lead vehicle of a platoon: answers join requests and tells the joining vehicle where to slot in.

## How it works

On startup the node reads its `lv_id` parameter and loads that vehicle's static platoon data (plate, destination, ETA, distance). Then:

1. **Answer requests.** When a `/request_to_lv` arrives whose id matches `lv_id`, the node prompts the operator (`yes/no`) and sets the `LvAnswer` accept/deny flags accordingly.
2. **Compute the vacant slot.** From the lead vehicle's OptiTrack pose it derives a pose `distance` metres behind the lead (using the lead's heading), which is where the joining vehicle should go.
3. **Publish.** A 10 Hz timer publishes the combined `LvInfo` (identity, answer, vacant slot) on `/response_lv`.

## Inputs

| From | Topic | Message | Description |
|---|---|---|---|
| Server | /request_to_lv | std_msgs/UInt8 | Forwarded request (lead-vehicle id) |
| OptiTrack | /pose_modelcars | mocap_msgs/RigidBodies | Lead-vehicle pose |

## Outputs

| To | Topic | Message | Description |
|---|---|---|---|
| Server / Host Vehicle | /response_lv | platoon_msgs/LvInfo | Identity, accept/deny, and vacant slot pose |

## Parameters

| Name | Default | Description |
|---|---|---|
| `lv_id` | (required) | Which predefined lead vehicle this node represents |
| `distance` | 0.5 m | Gap behind the lead at which the vacant slot is placed |

## Running

```bash
ros2 run platoon_lead_vehicle platoon_lead_vehicle --ros-args -p lv_id:=4
```

## Build

```bash
colcon build --packages-select platoon_lead_vehicle
source install/setup.bash
```
