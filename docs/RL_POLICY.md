# Run an RL policy with the GUI

`rl_policy_node` controls all four hips at 50 Hz through the safety supervisor.
It uses calibrated joint position, velocity and measured torque, plus a forward
speed command; no IMU is required. Knees remain passive. Choose the bundled
`initial` (original duty-0.60 trot), `domain_randomized` (mild DR, default),
`domain_randomized_aggressive`, or a compatible custom ONNX file. The bundled
actors use a 67-value input, including a gait clock maintained by the wrapper.
The launch opens the policy GUI by default, with loading, velocity, arming,
and live feedback controls.
See [policy changes and provenance](../policy/README.md) for the three source runs.

## Prepare the workspace

Complete the [one-time setup and build](GUI_LAUNCH.md#one-time-setup).
For hardware, use the SDK-enabled build and complete
[encoder calibration](GUI_LAUNCH.md#launch-encoder-calibration) and
[commissioning](GUI_LAUNCH.md#launch-commissioning-on-hardware) first.
Keep your calibrated `local_config/hardware.yaml`.

Install the policy runtime once, using system Python 3.12:

```bash
cd ~/dev/HRC_Quad_ROS2
test -d .venv || /usr/bin/python3 -m venv --system-site-packages .venv
.venv/bin/python -m ensurepip --upgrade
.venv/bin/python -m pip install -r sim_ws/src/hrc_control/requirements-rl.txt
cp -n local_config/control.yaml local_config/rl_control.yaml
```

The workspace build installs all three ONNX models and their wrapper. Rebuild
`hrc_control` after updating the assets; [the policy README](../policy/README.md#ros-2-setup-and-selection)
gives the incremental build command. The sibling
training repository is not needed to run them. In **every terminal** below:

```bash
cd ~/dev/HRC_Quad_ROS2
source /opt/ros/jazzy/setup.bash
source sim_ws/install/setup.bash
source .venv/bin/activate
python -c 'import rclpy, onnxruntime, onnx_policy'
```

## Configure torque limits and RL PD gains

The shared torque limit is now **10 N·m** in the shipped config and both backend
defaults. Existing local YAML files keep their previous values: set
`limits.effort: 10.0` and `limits.position_slew: 15.0` under
`/**: ros__parameters:` in `local_config/rl_control.yaml` to use the current
10 N·m torque and 15 rad/s position-slew defaults. Keep the rest of the shared
limits in place. The GUI displays the loaded limits.

Edit the `rl_policy_node` section of `local_config/rl_control.yaml`, retaining the
shared `/**` limits and other settings in that file. Add this section if absent;
if present, edit it rather than creating a duplicate YAML key:

```yaml
rl_policy_node:
  ros__parameters:
    kp: 30.0
    kd: 1.0
    feedback_timeout: 0.15
    forward_timeout: 0.3
    state_timeout: 0.35
    history_timeout: 0.06
```

These are the current defaults, not newly validated hardware tuning. `kp` is in
N·m/rad and `kd` in N·m·s/rad, both joint-side. Each must be positive and within
`limits.kp` / `limits.kd`. The same scalar pair is applied to **all four hips**.
Per-hip RL gains are not implemented. Gains and limits are startup settings:
disarm, stop the launch, edit the file, then restart. Policies can be switched
inside the GUI while disabled.

The commissioning GUI's **Export tuning YAML…** saves commissioning's per-hip
gains and waveforms under `commissioning_node`, plus shared limits. It does not
populate this RL section. Passing that export as the RL config would reuse its
limits but leave RL gains at their defaults. To use a reviewed common gain pair
for RL, set it explicitly in the section above; different per-hip commissioning
gains cannot be imported directly by the current RL node.

The policy outputs hip position targets; the PD controller turns those targets
into motor torque. Changing PD gains changes the system the policy controls.
Current ROS defaults cap effort at **10 N·m**, matching the nominal training
cap. ROS still slews targets at **15 rad/s** and ramps gains; training had no
target slew filter. Account for these differences
when evaluating behavior; a passed software test does not establish hardware
walking performance.

## Launch the policy GUI

Stop calibration, commissioning, other controllers and bus tools first. Turning
off commissioning broadcasts is insufficient: its publisher still exists and
conflicts with the RL publisher. Support the robot for initial hardware tests
and keep the physical E-stop accessible.

Hardware:

```bash
ros2 launch hrc_control rl_policy.launch.py policy:=domain_randomized \
  config:="$PWD/local_config/rl_control.yaml" \
  hardware_config:="$PWD/local_config/hardware.yaml"
```

Use `policy:=initial` for the original trot or
`policy:=domain_randomized_aggressive` for aggressive DR. For a custom model:

```bash
ros2 launch hrc_control rl_policy.launch.py \
  policy_path:=/absolute/path/to/my_actor.onnx \
  config:="$PWD/local_config/rl_control.yaml" \
  hardware_config:="$PWD/local_config/hardware.yaml"
```

`policy_path` overrides `policy` for the initial selection. The GUI starts
unarmed at zero velocity and runs alongside the supervisor and one backend.
Use **Load selected policy** or **Load ONNX file…** to switch later. The
bundled choices are the three replacement trot actors in `policy/`; the old
December 1 actors are no longer bundled.

### Simulation instead of hardware

Install MuJoCo if needed, then use this launch **instead of** the hardware one:

```bash
.venv/bin/python -m pip install -r sim_ws/src/hrc_control/requirements-sim.txt
ros2 launch hrc_control rl_policy.launch.py sim:=true viewer:=true policy:=initial \
  config:="$PWD/local_config/rl_control.yaml"
```

No motor ports are opened. The body is fixed by default; `fixed:=false` permits
free motion. `viewer:=false` hides only the MuJoCo viewer; the policy GUI still opens.
Use `gui:=false viewer:=false` for a fully headless launch. The policy GUI
works the same way for simulation and hardware. The ROS simulator still uses the legacy
4.045104 kg / 40 mm-foot model, while these policies were trained on the updated
3.9 kg / 44.45 mm-foot model with feet-only contacts. This launch checks integration;
it does not reproduce the training plant exactly. See
[training differences](../policy/README.md#differences-from-the-training-plant).

## Load, set velocity and arm

1. Wait for **DISABLED** and fresh hip feedback. Check the displayed loaded file,
   PD gains and torque limit.
2. Choose `initial`, `domain_randomized` (mild DR), or
   `domain_randomized_aggressive`, then click **Load selected policy**. Use
   **Load ONNX file…** for a compatible custom actor. Loading requires fresh
   disabled supervision, validates the model, clears history/phase and returns
   the velocity target to zero. A rejected file leaves the previous model loaded.
3. Enter a forward target in `[-0.30, +0.30]` m/s and click **Apply velocity**.
   Positive is nose-forward (CAD -x). Editing the field alone changes nothing.
4. Click **Arm policy**. The supervisor checks backend health and applies its
   target/gain ramp. Loading or applying velocity never arms automatically.

**Apply velocity** also works while armed. **Zero velocity / stand** requests
learned standing with torque; **Disarm / release torque** releases torque and
resets the velocity target to zero. Lateral and yaw commands are unsupported.
The GUI supplies the sole `/policy/forward_command` stream at 20 Hz. Do not run
an additional velocity publisher while it is open.

Actual fixed-base simulator captures: [disabled GUI](images/rl-policy-gui.png)
and [armed policy](images/rl-policy-armed.png). These are integration checks,
not demonstrations of free walking. The captures predate the change from
2 to 15 rad/s default position slew.

## Stop, reset or switch policies

Click **Disarm / release torque** before changing models or exiting. Closing the
window also requests disarm and shuts down the launched stack. Disarming does
not support the robot. To switch policies, wait for **DISABLED**, load a model,
set the velocity, and arm explicitly. Gains and limits still require a restart.

A missing or invalid velocity command, stale feedback, inference failure or
sampling gap releases torque and faults an armed supervisor. The default
velocity-stream timeout is 0.3 s. Restoring inputs never automatically rearms.
After correcting the cause, click **Disarm / release torque**, then **Reset
fault**. Wait for **DISABLED**, review the target, and click **Arm policy**.
History and gait phase start fresh after recovery.

## Terminal control without the GUI

Add `gui:=false` to either launch above. Keep exactly one velocity publisher
running in a second sourced terminal:

```bash
ros2 topic pub -r 20 /policy/forward_command std_msgs/msg/Float64 '{data: 0.0}'
```

In another sourced terminal, check readiness and arm deliberately:

```bash
ros2 topic echo /joint_states --once
ros2 topic echo /motor_status --once
ros2 topic echo /controller/state --once  # Must be DISABLED.
ros2 param get /rl_policy_node kp
ros2 param get /rl_policy_node kd
ros2 param get /rl_policy_node limits.effort
ros2 service call /controller/enable std_srvs/srv/SetBool '{data: true}'
```

Disarm before changing the publisher's velocity, switching the startup policy
or stopping the launch:

```bash
ros2 service call /controller/enable std_srvs/srv/SetBool '{data: false}'
```

For fault recovery, keep the valid velocity stream running, disarm, then:

```bash
ros2 service call /controller/reset_fault std_srvs/srv/Trigger '{}'
ros2 topic echo /controller/state --once  # Wait for DISABLED.
ros2 service call /controller/enable std_srvs/srv/SetBool '{data: true}'
```

The policy resets its observation history and gait clock across disable/fault/timing gaps.
Inspect `/controller/timing` for measured rates. Record to a new directory:

```bash
ros2 bag record -o recordings/rl-first \
  /policy/forward_command /joint_commands /joint_commands_safe \
  /joint_states /motor_status /controller/state /controller/timing
```

Add `/clock` when recording simulation. Replay recordings only with the control
stack stopped and in a separate ROS domain.

## Custom model interface

| Interface | Requirement |
| --- | --- |
| Sole input `observation` | float32 `[batch, 67]` for phase-aware actors: five frames, newest first, followed by current phase sine/cosine; each frame is `[q(4), dq(4), measured_tau(4), forward_speed]` in joint-side SI units. Legacy actors use `[batch, 65]` without the clock |
| Output `hip_targets` | float32 `[batch, 4]`: absolute, scaled and bounded hip targets in radians |
| Order and timing | Hips 1–4, one frame per 20 ms; repeat the first valid frame five times and reset phase to zero after reset |

Batch may be fixed at 1 or dynamic. Include normalization in the graph. Extra
outputs, including `action`, are ignored. A JSON sidecar is optional. Legacy
65-input models may omit embedded metadata. Phase-aware 67-input models require
an ONNX `contract` with `gait_task: true`, `actor_clock_fields` equal to
`["sin(2*pi*phase)", "cos(2*pi*phase)"]`, and finite clock parameters `natural_hz`,
`gait_speed_scale`, and `gait_max_frequency`. See the
[exact clock update](../policy/README.md#gait-clock). Declared common interface
metadata must match. The loader checks
shapes, types, metadata and a dry inference; units, ordering and normalization
remain the exporter's responsibility. Export `.pt`, `.pkl` or state-dict weights
to this ONNX interface before use.

See [policy artifacts and the full model contract](../policy/README.md) for
architecture, provenance and inference examples. To run the existing RL checks:

```bash
.venv/bin/python -m pytest -q sim_ws/src/hrc_control/test/test_rl_policy.py
```

Optional `onnx==1.20.1` enables custom-model export checks. Physical zeros, bus
behavior and hardware stop performance require verification on the assembly;
see [limits and diagnostics](GUI_LAUNCH.md#limits-and-diagnostics).
