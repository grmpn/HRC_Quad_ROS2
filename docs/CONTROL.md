# HRC control stack

Start with the [calibration and commissioning guide](COMMISSIONING.md) for
zeroing encoders, selecting joints and tuning position/sinusoidal control.
The gait and keyboard nodes have been replaced by `commissioning_node`.
For learned control, [RL_POLICY.md](RL_POLICY.md) runs `rl_policy_node` in its
place with either bundled policy or a compatible custom ONNX model.

```text
commissioning_node → /joint_commands → safety_node → /joint_commands_safe
                                                         ↓
                                             sim_node OR motor_driver_node
                                                         ↓
                                             /joint_states, /motor_status
```

Run one backend in one ROS domain. Launches stop the stack if a child exits;
backends share a per-user/per-domain host lock. Duplicate publishers fault the
stack. The lock is local, and ROS topics are not an authenticated safety boundary.
Do not run joint_state_publisher, another controller or command bag replay in the
control domain.

## Build and run simulation

ROS 2 Jazzy must already be installed. From a clean Ubuntu installation of the
workspace, install the declared ROS dependencies (this also installs dependencies
for the existing Gazebo packages):

```bash
cd ~/dev/HRC_Quad_ROS2
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install python3-venv python3-colcon-common-extensions
rosdep install --from-paths sim_ws/src --ignore-src --rosdistro jazzy -r -y
```

Create a Python 3.12 environment that can see the system ROS packages and install
MuJoCo. The control stack has no dependency on the sibling RL workspace:

```bash
cd ~/dev/HRC_Quad_ROS2
/usr/bin/python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install -r sim_ws/src/hrc_control/requirements-sim.txt
source /opt/ros/jazzy/setup.bash
cd sim_ws
colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

If this machine already has the `.venv` created with `uv`, use
`uv pip install --python .venv/bin/python -r sim_ws/src/hrc_control/requirements-sim.txt`
to update it; `uv venv` does not install pip by default. No SDK is needed for sim.
Without `UNITREE_SDK_PATH`, the driver executable refuses hardware startup.
For an existing SDK-enabled build, explicitly clear it with
`colcon build --packages-select hrc_motor_driver --cmake-args -DUNITREE_SDK_PATH=`.

In **every terminal**, run this setup first:

```bash
cd ~/dev/HRC_Quad_ROS2
source /opt/ros/jazzy/setup.bash
source sim_ws/install/setup.bash
source .venv/bin/activate
```

Terminal 1 — fixed-base simulator and controller stack:

```bash
ros2 launch hrc_control sim_test.launch.py viewer:=true
```

Use `viewer:=false gui:=false` for headless operation. The default `fixed:=true` supports
the body while motors are unarmed. To explore ground contact with a free body:

```bash
ros2 launch hrc_control sim_test.launch.py viewer:=true fixed:=false
```

Stop the previous launch first. An unarmed free body may fall under gravity or
spring force; zero actuator torque does not freeze physics. Restart after a fall
before evaluating another trajectory. Free-base stability is not an acceptance
claim for this control MVP.

Use the commissioning GUI described in [COMMISSIONING.md](COMMISSIONING.md#test-and-tune).
The same per-joint settings and services work in
simulation; no keyboard or `/cmd_vel` publisher is needed.

## Command and safety behavior

`JointCommand` has four ordered hip names, position, velocity, feedforward effort,
`kp`, `kd`, `enable`, and `reset_fault`. Joint-side units are radians, rad/s and
N·m. Hardware feedback contains the four hips; simulation appends four passive
knees. Knee effort is zero actuator effort, not measured spring/contact force.

Commissioning starts idle, all hips unselected and gains zero. The global mode
is `idle`, `position` or `sinusoidal`; each hip independently has `enabled`,
`position`, `amplitude`, `frequency`, `kp` and `kd` parameters. Gains can change
live. Motion setup changes require a fresh `DISABLED` supervisor state. `idle`
is always accepted and requests zero gains/effort immediately. Idle still
publishes valid commands so fault reset works; the supervisor may remain ARMED
until explicitly disabled, but idle supplies no actuator torque.

The GUI also controls arming, disarming, fault reset and `broadcast_enabled`.
Stopping broadcasts requests disarm and stops `/joint_commands`; downstream
zero-torque packets continue. Resuming requires fresh disabled/fault state and
never arms automatically. The GUI opens by default; `gui:=false` keeps the
parameter/service interface available without a display.

The supervisor owns explicit arming and fault reset. It ramps positions from
feedback and gains from zero; zero-gain/zero-effort requests bypass ramp-down
so idle and unselected hips do not retain torque. Commands outside limits,
non-finite values, bad names, stale/replayed timestamps, duplicate publishers,
stale feedback/status and backend errors cause latched faults. Watchdogs use
steady time even if simulation time freezes. Reset requires fresh valid traffic,
stays disabled and never arms automatically. Limits and backend configuration
remain startup-only.

The simulator caps `tau_ff + kp*(q_des-q) + kd*(dq_des-dq)` at every 2 ms step.
The hardware driver converts to rotor-side embedded PD, scales the predicted
torque budget using latest feedback, and checks returned state at 250 Hz.
This is not an instantaneous device-side torque cap; see
[hardware limitations](HARDWARE_SETUP.md#10-limits-of-software-protection).
The [model notes](../sim_ws/src/hrc_control/model/README.md) describe unchanged
CAD dynamics, passive springs and provisional contact settings.

Alternative controllers replace `commissioning_node`, publishing complete stamped
commands at 50 Hz to `/joint_commands` with reliable, volatile, depth-one QoS.
They must use the backend's clock, never publish `/joint_commands_safe`, and
never request backend reset.

## Record and validate

```bash
ros2 bag record -o recordings/commissioning-first \
  /joint_commands /joint_commands_safe /joint_states /motor_status \
  /controller/state /controller/timing /clock
ros2 topic hz /joint_states
ros2 topic echo /controller/timing
```

Use a new recording directory each time; omit `/clock` for hardware. Inspect
recordings in a separate ROS domain with backends stopped. Timing diagnostics
report rolling rates and late intervals; normal ROS timers do not guarantee
hard real time.

Focused checks and simulator-only ROS acceptance:

```bash
cd ~/dev/HRC_Quad_ROS2
source /opt/ros/jazzy/setup.bash
source sim_ws/install/setup.bash
(cd sim_ws && colcon test --packages-select hrc_control hrc_motor_driver)
(cd sim_ws && colcon test-result --verbose)
.venv/bin/python tools/validate_sim.py
```

For RL interface/history and stop/rearm checks, install `requirements-rl.txt`
as described in [RL_POLICY.md](RL_POLICY.md), then run
`.venv/bin/python -m pytest -q sim_ws/src/hrc_control/test/test_rl_policy.py`.
Install `onnx==1.20.1` in that environment to include the custom-model export
checks. The system-Python colcon run skips RL tests when ONNX Runtime is absent.

The acceptance script uses localhost ROS domain 173 (`HRC_TEST_DOMAIN` overrides
it), writes logs/bags under `/tmp/hrc-sim-acceptance-*`, and opens no motor ports.
It checks idle startup, joint selection, position/sinusoidal targets, live gains,
atomic rejection, slew, backend exclusion, loss of commands/safety/feedback,
frozen clock, injected motor errors, reset, malformed commands and rosbag output.
Focused checks additionally cover selected/all zero capture, freshness/motion
rejection, YAML preservation, backups, concurrent edits and conversion math.

Software validation does not establish physical zero repeatability, bus timing,
E-stop response or approved hardware gains. Use the supported testing procedure
in [COMMISSIONING.md](COMMISSIONING.md) and the electrical/setup reference in
[HARDWARE_SETUP.md](HARDWARE_SETUP.md).
