# HRC_Quad_ROS2

ROS 2 Jazzy / Gazebo Harmonic / RViz2 workspace on Ubuntu 24.04, copied from
`HRC_Quadroped` at `a894401` on 2026-11-29.

`sim_ws/src/` contains the complete `body_full_assembly` and `leg_assembly`
ROS packages: meshes, corrected and original URDFs, launch/configuration files,
package metadata, and export-fix tools. `Archive/` retains the original CAD,
STL, and older robot descriptions. `legacy_ros1/` files are historical references.
The ROS commissioning/control stack and its self-contained MuJoCo backend are also
in `sim_ws/src/`. Training artifacts remain separate in `~/dev/HRC_Quad_RL`.

Start with the [encoder calibration and commissioning guide](docs/COMMISSIONING.md)
for zeroing hips, selecting joints and tuning position/sinusoidal control.
See [CONTROL.md](docs/CONTROL.md) for simulation and validation, and the
[hardware setup reference](docs/HARDWARE_SETUP.md) for SDK, USB/RS-485 and power
setup. Calibration and commissioning launches open GUIs for encoder zeroing,
per-hip tuning, mode selection and command broadcasting. The commissioning node
replaces the gait and keyboard test; `gui:=false` supports headless operation.

To run either trained ONNX policy or a compatible custom model, follow the
[RL policy run guide](docs/RL_POLICY.md).

The packages build successfully with the system Python 3.12 interpreter. This
machine currently lacks the declared runtime dependencies `ros_gz_sim`,
`ros_gz_bridge`, `joint_state_publisher_gui`, and `xacro`. Install the declared
ROS dependencies before launching Gazebo or the full display:

```bash
cd ~/dev/HRC_Quad_ROS2
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths sim_ws/src --ignore-src --rosdistro jazzy -r -y
```

Build from this directory using the system ROS installation:

```bash
cd ~/dev/HRC_Quad_ROS2
source /opt/ros/jazzy/setup.bash
cd sim_ws
colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

Launch either package:

```bash
ros2 launch body_full_assembly gazebo.launch.py
ros2 launch leg_assembly gazebo.launch.py
ros2 launch body_full_assembly display.launch.py
ros2 launch leg_assembly display.launch.py
```

Gazebo defaults to a fixed base; add `fixed:=false` for free motion. Source the
system ROS setup and this workspace's `sim_ws/install/setup.bash` in new shells.
Build/install/log output must be generated here because old outputs contain
paths into the original repository.

For URDF regeneration, see `sim_ws/src/body_full_assembly/README_FIXES.md` and
each package's `tools/fix_export.py` (requires Python 3 and NumPy). The note
about `leg_assembly/mujoco/leg.xml` describes the historical source of foot
geometry; those values are already in the local export-fix tools.
The original repository and Git history remain in `~/dev/HRC_Quadroped`.
