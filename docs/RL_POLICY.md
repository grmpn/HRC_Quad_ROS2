# Run an RL policy on the robot

`rl_policy_node` runs at 50 Hz and controls all four hips through the existing
safety supervisor. Choose `initial`, `domain_randomized` (default), or a custom
ONNX file. It uses measured joint positions, velocities and torques; no IMU is
required. Knees remain passive.

## 1. Prepare and build

Use Ubuntu 24.04 / ROS 2 Jazzy and complete the
[hardware/SDK setup](HARDWARE_SETUP.md#4-obtain-and-build-the-sdk-backed-tools)
and [encoder calibration/commissioning](COMMISSIONING.md) first. Retain your
calibrated `local_config/hardware.yaml`. Support the robot for the first test,
with the verified physical E-stop accessible.

```bash
cd ~/dev/HRC_Quad_ROS2
# Create only if .venv does not already exist:
test -d .venv || /usr/bin/python3 -m venv --system-site-packages .venv
# Works for the existing uv-created environment too:
.venv/bin/python -m ensurepip --upgrade
.venv/bin/python -m pip install -r sim_ws/src/hrc_control/requirements-rl.txt
source /opt/ros/jazzy/setup.bash
cd sim_ws
colcon build --symlink-install --cmake-args \
  -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DUNITREE_SDK_PATH="$HOME/dev/vendor/unitree_actuator_sdk"
```

The SDK path must point to the checkout from the hardware guide. The build
installs both policy files and the Python wrapper; the sibling training repo
is unnecessary. In **every terminal**, including the launch terminal:

```bash
cd ~/dev/HRC_Quad_ROS2
source /opt/ros/jazzy/setup.bash
source sim_ws/install/setup.bash
source .venv/bin/activate
python -c 'import rclpy, onnxruntime, onnx_policy'
```

## 2. Launch one policy

Stop commissioning, calibration, other controllers and bus tools. Terminal 1:

```bash
ros2 launch hrc_control rl_policy.launch.py policy:=domain_randomized \
  config:="$PWD/local_config/control.yaml" \
  hardware_config:="$PWD/local_config/hardware.yaml"
```

Use `policy:=initial` for the other bundled policy. For arbitrary compatible
weights, replace `policy:=domain_randomized` with:

```text
policy_path:=/absolute/path/to/my_actor.onnx
```

`policy_path` takes precedence over `policy`. Selection and gains are startup
parameters: disable, stop the launch and restart to change them. Startup is
unarmed; it does not enable torque automatically.

## 3. Send a speed, inspect, then arm

Terminal 2 — keep a single command publisher running (20 Hz here):

```bash
ros2 topic pub -r 20 /policy/forward_command std_msgs/msg/Float64 '{data: 0.0}'
```

Terminal 3 — confirm fresh feedback, healthy backend status and `DISABLED`,
then arm deliberately:

```bash
ros2 topic echo /joint_states --once
ros2 topic echo /motor_status --once
ros2 topic echo /controller/state --once
ros2 service call /controller/enable std_srvs/srv/SetBool '{data: true}'
```

Zero speed requests learned standing **with torque**. Speed is in m/s, limited
to `[-0.3, 0.3]`; positive is toward the nose (CAD -x). To test another speed,
disable first, stop the Terminal 2 publisher, restart it with e.g. `{data: 0.05}`,
then rearm. Lateral/yaw commands are unsupported.

## 4. Stop, recover and switch

```bash
ros2 service call /controller/enable std_srvs/srv/SetBool '{data: false}'
```

Then Ctrl-C the command publisher and launch. Disabling releases motor torque;
it does not support the robot. A missing/invalid command, stale feedback,
inference failure or sampling gap releases torque and faults an armed
supervisor. Commands time out after 0.3 s. Restarting the command stream does
not automatically rearm. After resolving the cause, restore a valid stream:

```bash
ros2 service call /controller/enable std_srvs/srv/SetBool '{data: false}'
ros2 service call /controller/reset_fault std_srvs/srv/Trigger '{}'
ros2 topic echo /controller/state --once  # Wait for DISABLED.
ros2 service call /controller/enable std_srvs/srv/SetBool '{data: true}'
```

Inspect `/controller/timing` for actual rates; record `/policy/forward_command`,
`/joint_commands`, `/joint_commands_safe`, `/joint_states`, `/motor_status` and
`/controller/state` with `ros2 bag record` when evaluating a run.

## Compatible custom models and simulation

Any weights/network architecture supported by the installed ONNX Runtime CPU
backend can be used with this interface:

| Interface | Required meaning |
| --- | --- |
| Sole input `observation`, float32 `[batch, 65]` | Five 13-value frames, newest first; each frame is `[q(4), dq(4), measured_tau(4), forward_speed]` in joint-side SI units |
| Output `hip_targets`, float32 `[batch, 4]` | Absolute hip angles in radians, already scaled and bounded |
| Order and cadence | `Leg_1_Hip` through `Leg_4_Hip`; 20 ms per frame; repeat the first frame five times after reset |

Batch may be fixed at 1 or dynamic. Extra outputs (including `action`) are
ignored. Include normalization in the graph. A JSON sidecar or embedded
`contract` metadata is optional; declared interface metadata must agree with
the above. The loader checks shapes, types, metadata and a dry inference;
the exporter remains responsible for units, ordering and normalization.
Raw `.pt`, `.pkl` or state-dict files must first be exported to this ONNX
interface. See [the full contract](../policy/README.md) and
[ONNX Runtime's API](https://onnxruntime.ai/docs/api/python/api_summary.html).

Hardware-free rehearsal uses the same speed stream and arming commands:

```bash
.venv/bin/python -m pip install -r sim_ws/src/hrc_control/requirements-sim.txt
ros2 launch hrc_control rl_policy.launch.py sim:=true viewer:=true policy:=initial
```

Simulation defaults to fixed base; `fixed:=false` permits free motion. A sim-only
build can omit the SDK argument. The controller uses simulation time plus
steady-clock watchdogs, and discards history across disable/fault/timing gaps.

Default RL gains are `kp=30`, `kd=1` (joint-side); optional `rl_policy_node`
settings are in `config/control.yaml` and can be copied into your local file.
Existing local control files work with the node's defaults. Current limits
remain **5 N·m** and **2 rad/s target slew**, versus training's 10 N·m and no
target slew. This changes policy behavior; software validation is not evidence
of stable walking or safe gains on the physical robot.
