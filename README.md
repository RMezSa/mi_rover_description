# mi_rover_description

URDF, meshes, controllers, and Gazebo Fortress world for the QUANTUM URC2026 rover.

This package is a dependency of [`autonomous_typing_zed`](https://github.com/RMezSa/autonomous_typing_zed) and is fetched alongside it via `vcstool`.

## Contents

- `urdf/` — rover chassis, 5DOF arm (`brazo.urdf`), wheels, and the composed `rover_completo.urdf.xacro`.
- `meshes/` — STL meshes for chassis, arm links, and wheels.
- `worlds/simulation.sdf` — Gazebo world with the rover spawn area and the vertical keyboard panel.
- `launch/gazebo.launch.py` — launches Gazebo Fortress, spawns the rover, loads `joint_state_broadcaster` and `brazo_controller`.
- `launch/display.launch.py` — RViz display only (no Gazebo).
- `config/` — `controllers.yaml` for `ros2_control`.
- `src/arm_bridge.py` — bridges `arm_teleop/joint1..4` (Float64, degrees) to `/brazo_controller/follow_joint_trajectory` (radians).

## Build

Inside a ROS 2 Humble workspace:

```bash
colcon build --symlink-install --packages-select mi_rover_description
source install/setup.bash
```

## Launch (sim only)

```bash
ros2 launch mi_rover_description gazebo.launch.py
```

See [SIM_CHECKPOINT.md](https://github.com/RMezSa/autonomous_typing_zed/blob/main/docs/dev/SIM_CHECKPOINT.md) in `autonomous_typing_zed` for the full bring-up.
