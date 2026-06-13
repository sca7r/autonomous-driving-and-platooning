# Platoon Main

**Layer:** Orchestration

Top-level launch files, the central parameter file, and integration tests for the full stack.

## How it works

The launch files start the stack's nodes together. The supervision-layer bring-up (`launch/platoon_bringup.launch.py`) starts the world model, safety supervisor, command arbiter, and diagnostics aggregator, and automatically drives the two lifecycle nodes through `configure` → `activate`. Node parameters are loaded from [`config/platoon_params.yaml`](config/platoon_params.yaml) and the per-package `config/` files.

## Running

```bash
# Supervision layer (world model + safety + arbiter + diagnostics)
ros2 launch platoon_main platoon_bringup.launch.py

# Full workstation / simulation bring-up
ros2 launch platoon_main workstation_launch.py

# On-vehicle bring-up
ros2 launch platoon_main car_launch.py
```

## Tests

Integration tests live in [`test/`](test):

```bash
colcon test --packages-select platoon_main
colcon test-result --verbose
```

## Notes

Model, map, and bag paths are passed as launch arguments / parameters; replace the placeholder `/home/user/...` defaults with paths for your machine.

## Build

```bash
colcon build --packages-select platoon_main
source install/setup.bash
```
