# RViz Panels

**Layer:** Tooling

Two C++ RViz plugins — a Host Vehicle (HV) panel and a Lead Vehicle (LV) panel — for monitoring and driving the join workflow from inside RViz.

## How it works

Each panel is an `rviz_common::Panel` subclass registered as a plugin via `pluginlib`. The HV panel subscribes to the platoon list and renders the available platoons with controls to initiate a request; the LV panel subscribes to incoming requests and the lead-vehicle response and lets the operator accept/deny. Building the package installs the plugin description so RViz can discover the panels.

## Inputs

| Panel | From | Topic | Message |
|---|---|---|---|
| HV | Communication Handler | `/platoon_list` | `platoon_msgs/PlatoonList` |
| LV | Server | `/ServerMsg` | `platoon_msgs/ServerMsg` |
| LV | Lead Vehicle | `/response_lv` | `platoon_msgs/LvInfo` |

## Build

```bash
colcon build --packages-select my_rviz_panels
source install/setup.bash
```

After building, add the **HV Panel** or **LV Panel** via *Panels → Add New Panel* in RViz.
