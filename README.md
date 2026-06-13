# Platoon

**Platoon** is a ROS 2 software stack for cooperative vehicle platooning on scaled
model cars. It lets a *Host Vehicle* (HV) discover a nearby platoon, request to
join through a central server and the platoon's *Lead Vehicle* (LV), and then
follow the platoon autonomously while the system continuously supervises safety.

This repository is a single [colcon](https://colcon.readthedocs.io/) workspace.
Every component is an independent ROS 2 package under [`src/`](src) that
communicates over ROS 2 topics and the shared message contracts in
[`platoon_msgs`](src/platoon_msgs).

---

## System architecture

The stack is organized into six layers. Data flows upward from sensors to a shared
world model, into decision and control, and out to the actuators. Safety and
operations are cross-cutting layers that observe and can override the main flow.

```mermaid
flowchart TB
    subgraph IN["1 · Inputs"]
        CAM["Camera<br/>/color/image_raw"]
        LIDAR["LiDAR<br/>/scan"]
        OPTI["OptiTrack<br/>/pose_modelcars"]
        V2XR["V2X Receiver<br/>/CAM, /SPATM"]
        UI_IN["Touchscreen UI"]
    end

    subgraph PERC["2 · Perception"]
        NPR["Number Plate Reader<br/>/numberplate"]
        OBST["Obstacle Detector<br/>/obstacle"]
        EGO["Ego Localization<br/>/ego_lat_lon"]
        V2XH["V2X Handler<br/>/vehicles_enu"]
    end

    WM["3 · World Model<br/>situational state: ego pose, obstacles,<br/>neighbours, platoon membership"]

    subgraph DEC["4 · Decision"]
        FSM["Platoon State Machine<br/>/Vehicle_State"]
        PP["Path Planner<br/>/planned_path"]
        TP["Trajectory Planner<br/>/trajectory"]
    end

    subgraph CTRL["5 · Control & Actuation"]
        LONG["Longitudinal Controller"]
        LAT["Lateral Controller"]
        MUX["Command Arbiter<br/>(priority mux)"]
        CAN["ros2can Bridge<br/>/ackermann_cmd"]
        ACT["Actuators<br/>throttle · brake · steering"]
    end

    SAFETY["Safety Supervisor<br/>emergency stop · takeover request"]
    OPS["Operations<br/>lifecycle · heartbeats · diagnostics"]

    IN --> PERC --> WM --> DEC
    FSM --> PP --> TP --> LONG & LAT --> MUX --> CAN --> ACT
    UI_IN -->|manual / teleop| MUX
    SAFETY -->|override| MUX
    WM --> SAFETY
    SAFETY -. monitors .- DEC
    OPS -. supervises .- PERC & DEC & CTRL
```

### Layer responsibilities

**1 · Inputs** gather raw data: a camera for plate recognition, LiDAR for obstacle
detection, OptiTrack for indoor ground-truth pose, a V2X receiver for messages from
other vehicles and infrastructure, and the touchscreen for driver intent.

**2 · Perception** turns raw data into facts: the plate of the vehicle ahead,
detected obstacles, the ego vehicle's georeferenced position, and the ENU positions
of neighbouring vehicles decoded from V2X.

**3 · World Model** is the integration point. Perception nodes publish into it, and
it maintains one consistent view of the situation — ego pose, nearby obstacles, known
neighbours, and current platoon membership. Decision and safety both read from it,
keeping decision logic independent of individual sensor topics.

**4 · Decision** runs the platooning logic. The state machine governs transitions
between *manual*, *request initiated*, *joining*, and *platooning*; the path planner
produces a route to the assigned slot; and the trajectory planner refines it into a
time-parameterized trajectory.

**5 · Control & Actuation** tracks the trajectory. Separate longitudinal and lateral
controllers produce a desired motion, the command arbiter selects the active source
by priority, and the `ros2can` bridge emits Ackermann commands onto the CAN bus.

**Safety Supervisor** is a cross-cutting layer. It watches the world model and the
decision layer and can inject an emergency stop or a takeover request that the
arbiter always honours first — so a safety event does not depend on the state machine
being in any particular state.

**Operations** provides managed startup/shutdown via ROS 2 lifecycle nodes, per-node
heartbeats, and a diagnostics aggregator so failures surface immediately.

### Command arbitration

Actuator commands can originate from three sources. The arbiter resolves them by a
fixed priority so the vehicle is always controllable and always safe:

```mermaid
flowchart LR
    A["Autonomous<br/>(trajectory tracking)"] -->|priority 3| MUX
    M["Manual / teleop<br/>(driver)"] -->|priority 2| MUX
    S["Safety override<br/>(e-stop)"] -->|priority 1 · highest| MUX
    MUX["Command Arbiter"] --> CAN["ros2can → /ackermann_cmd"]
```

Safety always wins; manual driver input overrides autonomous control; autonomous
control applies only when nothing higher-priority is active.

---

## The join workflow

The core user story: *a driver asks to join a nearby platoon, and the vehicle joins
automatically once the lead vehicle confirms and the plate of the car ahead matches.*

```mermaid
sequenceDiagram
    actor Driver
    participant HV as Host Vehicle
    participant SRV as Server
    participant LV as Lead Vehicle

    Driver->>HV: Initiate request
    HV->>SRV: request_to_server (list of nearby platoons)
    SRV-->>HV: PlatoonList (lv_id, plate, destination, ETA)
    Driver->>HV: Select platoon + confirm handover
    HV->>LV: request_to_lv (join)
    LV-->>HV: LvInfo (accept + vacant slot pose)
    HV->>HV: Drive to slot, verify plate ahead
    alt Plate matches
        HV->>HV: Transition to PLATOONING
    else Plate mismatch or obstacle ahead
        HV->>Driver: Fall back to MANUAL
    end
```

### Decision state machine

```mermaid
stateDiagram-v2
    [*] --> Manual
    Manual --> RequestInitiated: driver initiates request
    RequestInitiated --> Manual: reject / abort
    RequestInitiated --> Joining: confirm handover + LV accepts
    Joining --> Platooning: numberplate matches
    Joining --> Manual: numberplate mismatch
    Platooning --> Leaving: driver initiates leaving
    Leaving --> Manual: takeover confirmed
    Joining --> Manual: obstacle ahead
    Platooning --> Manual: obstacle ahead
```

The `obstacle ahead` transition is raised by the **Safety Supervisor**, which forces
a return to `Manual` from any state.

---

## Packages

| Package | Layer | Role |
|---|---|---|
| [`platoon_msgs`](src/platoon_msgs) | Interfaces | Shared message contracts for every component |
| [`platoon_common`](src/platoon_common) | Shared library | QoS profiles, heartbeats, and a heartbeat monitor |
| [`platoon_ego_localization`](src/platoon_ego_localization) | Perception | Fuses pose into georeferenced position (`/ego_lat_lon`) |
| [`lidar_obstacle_detection`](src/lidar_obstacle_detection) | Perception | Detects obstacles from LiDAR (`/obstacle`) |
| [`number_plate_reader`](src/number_plate_reader) | Perception | Reads the plate of the vehicle ahead |
| [`platoon_object_processing`](src/platoon_object_processing) | Perception | Image/plate post-processing helpers |
| [`platoon_world_model`](src/platoon_world_model) | World Model | Aggregates perception into one situational snapshot |
| [`platoon_communication_component`](src/platoon_communication_component) | Comms | Application-side V2X / join messaging |
| [`communication_handler`](src/communication_handler) | Comms | V2X transport handler and join glue |
| [`platoon_server`](src/platoon_server) | Comms | Central server: platoon registry and matching |
| [`platoon_lead_vehicle`](src/platoon_lead_vehicle) | Comms | Lead-vehicle join protocol and responses |
| [`platoon_decision_component`](src/platoon_decision_component) | Decision | Platoon state machine and high-level decisions |
| [`platoon_pathplanner`](src/platoon_pathplanner) | Decision | Route to the assigned platoon slot (`/planned_path`) |
| [`platoon_trajectoryplanner`](src/platoon_trajectoryplanner) | Decision/Control | Trajectory tracking and the `ros2can` bridge |
| [`platoon_longitudinalcontroller`](src/platoon_longitudinalcontroller) | Control | Speed / gap control |
| [`platoon_lateralcontroller`](src/platoon_lateralcontroller) | Control | Steering control |
| [`platoon_safety`](src/platoon_safety) | Safety / Operations | Safety supervisor, command arbiter, diagnostics aggregator |
| [`platoon_user_interface`](src/platoon_user_interface) | HMI | Driver inputs and feedback |
| [`my_rviz_panels`](src/my_rviz_panels) | Tooling | Custom RViz panels for HV/LV monitoring |
| [`platoon_main`](src/platoon_main) | Orchestration | Launch files and integration tests |

Each package has its own `README.md` with how the code works, its inputs and outputs, parameters, and run commands.

---

## Message contracts

All inter-component messages live in [`platoon_msgs`](src/platoon_msgs/msg):

| Message | Purpose |
|---|---|
| `UserInputs` | Driver intent: request, confirm/abort handover, takeover, leave |
| `PlatoonList` | Platoons offered to the HV: id, plate, destination, ETA, distance |
| `LvInfo` / `LvAnswer` | Lead-vehicle decision and the assigned vacant slot pose |
| `HvInfo` | Host-vehicle identity and assignment within a platoon |
| `ServerMsg` | Generic server message envelope (sender, receiver, payload) |
| `EgoLatLon` | Georeferenced ego position |
| `VehicleState` | Current state-machine state |

---

## Repository layout

```
platoon/
├── README.md
└── src/
    ├── platoon_msgs/                    (interfaces — build first)
    ├── platoon_common/                  (QoS, heartbeats, monitor)
    ├── platoon_ego_localization/
    ├── lidar_obstacle_detection/
    ├── number_plate_reader/
    ├── platoon_object_processing/
    ├── platoon_world_model/             (perception aggregation, lifecycle)
    ├── platoon_communication_component/
    ├── communication_handler/
    ├── platoon_server/
    ├── platoon_lead_vehicle/
    ├── platoon_decision_component/
    ├── platoon_pathplanner/
    ├── platoon_trajectoryplanner/
    ├── platoon_longitudinalcontroller/
    ├── platoon_lateralcontroller/
    ├── platoon_safety/                  (supervisor, arbiter, diagnostics)
    ├── platoon_user_interface/
    ├── my_rviz_panels/
    └── platoon_main/                    (launch + integration tests + config)
```

---

## Building

This is a ROS 2 workspace (developed against ROS 2 Humble, Ubuntu 22.04). From the
repository root:

```bash
# Resolve dependencies
rosdep install --from-paths src --ignore-src -r -y

# Build interfaces first, then the rest
colcon build --packages-select platoon_msgs
colcon build

# Source the overlay
source install/setup.bash
```

> **Configuration note.** A few nodes use absolute, machine-specific paths for maps,
> models, and recorded bags. Prefer passing these as launch arguments or ROS
> parameters (for example `model_path`, `map_path`) so the stack stays portable. The
> placeholder `/home/user/...` paths in the code mark where these parameters belong.

---

## Running

The supervision layer (world model, safety supervisor, command arbiter, diagnostics)
comes up with its own bring-up launch, which also drives the two lifecycle nodes
through `configure` → `activate`:

```bash
ros2 launch platoon_main platoon_bringup.launch.py
```

The orchestration package brings up the rest of the stack. Two profiles are provided:

```bash
# Workstation / simulation bring-up
ros2 launch platoon_main workstation_launch.py

# On-vehicle bring-up
ros2 launch platoon_main car_launch.py
```

Individual nodes can be run for development, e.g.:

```bash
ros2 run platoon_decision_component platoon_decision_component
ros2 run platoon_server platoon_server
ros2 run platoon_ego_localization platoon_ego_localization
```

Controllers publish their command on `/cmd/autonomous` so the command arbiter can
mediate the final `/ackermann_cmd`; remap on launch if a node still targets
`/ackermann_cmd` directly (`--ros-args -r /ackermann_cmd:=/cmd/autonomous`).

---

## Testing

Each package carries its own tests under `test/`. The standard ament linters
(`copyright`, `flake8`, `pep257`) and unit/integration tests run via:

```bash
colcon test
colcon test-result --verbose
```

---

## License

Released under the MIT License. See individual package manifests for details.
