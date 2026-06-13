# Path Planner

**Layer:** Decision

Plans a smooth, collision-aware route from the vehicle's current position to its assigned slot in the platoon, over the model-city road network.

## How it works

The road network is a weighted graph: each node has `coords` and a dict of `neighbors` with traversal costs. Planning runs whenever the vehicle is in the `joining` state (id 2) and both the ego pose and the vacant slot are known:

1. **Snap to graph.** The start and goal graph nodes are the nodes nearest (Euclidean) to the ego position and the vacant-spot position.
2. **Hybrid A\* search.** A priority-queue A* expands from the start. The cost of a neighbour is its edge cost plus a small turning penalty; the heuristic is the straight-line distance to the goal plus a turning-radius term and an outward bias, which steers the search toward gentler, more drivable turns.
3. **Collision avoidance.** Nodes whose footprint is within roughly one vehicle width/length of a tracked neighbour (from `/filtered_vehicles_enu`) are skipped, so the route avoids other vehicles.
4. **Path reconstruction + smoothing.** The node chain is reconstructed, then resampled with **cubic splines** in `x` and `y` to 50 points; each pose's orientation is taken from the spline tangent (`atan2(dy, dx)`).
5. **Publish.** The smoothed `nav_msgs/Path` is republished at 2 Hz so late subscribers always have the current plan.

## Inputs

| From | Topic | Message | Description |
|---|---|---|---|
| Ego Localization | /ego_pose | geometry_msgs/PoseStamped | Ego pose (start) |
| Communication | /vacant_spot | geometry_msgs/PoseStamped | Assigned slot (goal) |
| Decision | /vehicle_state | yasmin_msgs/State | Planning is active only in 'joining' |
| V2X | /filtered_vehicles_enu | geometry_msgs/PoseArray | Neighbour positions for collision checks |

## Outputs

| To | Topic | Message | Description |
|---|---|---|---|
| Trajectory Planner | /planned_path | nav_msgs/Path | Smoothed route to the slot |

## Running

```bash
ros2 run platoon_path_planner pathplanner_pubsub_node
```

## Notes

The roadmap graph is defined in the node. Vehicle footprint (~0.79 m × 0.40 m), max turning radius, and turning bias are set as members and can be promoted to parameters.

## Build

```bash
colcon build --packages-select platoon_path_planner
source install/setup.bash
```
