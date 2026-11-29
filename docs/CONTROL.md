# HRC — Sinusoidal gait control MVP

## 1. Implemented stack

```text
keyboard_node ── /cmd_vel ──> gait_test_node (replaceable trajectory source)
                                      │ /joint_commands
                                      ▼
                                safety_node
                                      │ /joint_commands_safe
                            ┌─────────┴──────────┐
                            ▼                    ▼
                         sim_node        motor_driver_node
                            └─────────┬──────────┘
                            /joint_states, /motor_status
```

Run one backend. The launches stop the entire stack if any child exits. Both
backends also own a shared per-user/per-ROS-domain host lock; duplicate feedback
or safe-command publishers cause faults. Use one NUC and one ROS domain for the
physical robot. The lock is not distributed and ROS topics are not an authenticated
safety boundary. Do not launch Gazebo, joint_state_publisher, bag replay or a
second controller in the control domain.

Packages:

- `hrc_interfaces`: four-hip `JointCommand` message.
- `hrc_control`: keyboard, sinusoid, safety, MuJoCo, YAML and launches.
- `hrc_motor_driver`: optional C++ Unitree SDK backend and zero-command probe.

ROS topics and services match the starting spec. `/controller/timing` adds
`diagnostic_msgs/DiagnosticArray` at 1 Hz per active node, with a rolling measured
rate, maximum interval, late intervals (>1.5 nominal periods), and sample count.

## 2. Install and build for simulation

ROS 2 Jazzy must already be installed. From a clean Ubuntu installation of the
workspace, install the declared ROS dependencies (this also installs dependencies
for the existing Gazebo packages):

```bash
cd ~/dev/HRC_Quad_ROS2
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install python3-venv python3-tk python3-colcon-common-extensions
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

## 3. Run simulation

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

Use `viewer:=false` for headless operation. The default `fixed:=true` supports
the body while motors are unarmed. To explore ground contact with a free body:

```bash
ros2 launch hrc_control sim_test.launch.py viewer:=true fixed:=false
```

Stop the previous launch first. An unarmed free body may fall under gravity or
spring force; zero actuator torque does not freeze physics. Restart after a fall
before evaluating another trajectory. Free-base stability is not an acceptance
claim for this control MVP.

Terminal 2 — keyboard (run in its own terminal; a small focused input window opens):

```bash
ros2 run hrc_control keyboard_node --ros-args -p use_sim_time:=true
```

Hold **W** for positive phase, **S** for negative phase. Release the key, press
**Space**, or move focus away to publish zero. Both keys together produce zero.
**Q** closes the window. The window must stay focused. Sim and keyboard must
agree on `use_sim_time`; hardware uses `false`.

For an SSH/no-GUI terminal:

```bash
ros2 run hrc_control keyboard_node --ros-args -p use_sim_time:=true -p terminal:=true
```

A terminal cannot report key release. This fallback uses a 0.25 s timeout after
the last W/S character; terminal key-repeat delay can therefore cause pauses.
Space stops immediately. The focused GUI is the preferred release-aware mode.
If the keyboard node dies or input becomes stale, the gait node freezes phase.

Terminal 3 — inspect, arm and disable:

```bash
ros2 topic echo /controller/state --once
ros2 topic echo /motor_status --once
ros2 service call /controller/enable std_srvs/srv/SetBool '{data: true}'
```

Only arm after `DISABLED` and healthy feedback/status. Targets start at measured
hip positions and ramp toward the gait using the configured slew limits; gains
ramp from zero. Now hold W/S. **Keyboard stop holds the current joint target while
armed.** To remove commanded torque:

```bash
ros2 service call /controller/enable std_srvs/srv/SetBool '{data: false}'
```

Disable before exiting the launch with Ctrl+C. Faults also request zero torque
and zero gains. Resolve the cause before resetting:

```bash
ros2 service call /controller/enable std_srvs/srv/SetBool '{data: false}'
ros2 service call /controller/reset_fault std_srvs/srv/Trigger '{}'
ros2 topic echo /controller/state --once
```

Reset is asynchronous: success means a reset was requested. Wait for `DISABLED`;
if the fault persists, inspect `/motor_status`. Fresh valid controller commands,
feedback and a single backend are required even for reset. Restart a failed source
first. Reset never arms; `/controller/enable true` is a separate explicit action.

## 4. Configure the gait and limits

Edit a local copy and restart the disabled stack:

```bash
cd ~/dev/HRC_Quad_ROS2
mkdir -p local_config
cp sim_ws/src/hrc_control/config/control.yaml local_config/control.yaml
# Edit local_config/control.yaml, then:
ros2 launch hrc_control sim_test.launch.py \
  config:="$PWD/local_config/control.yaml" viewer:=true
```

`gait_test_node` parameters:

| Parameter | Unit / meaning | Default |
|---|---|---|
| `frequency` | cycles/s at full signed input | 1.5 |
| `amplitude` | four hip amplitudes, rad | 0.12 each |
| `phase_offsets` | rad, hip order 1–4 | 0, π, 0, π |
| `nominal` | four center positions, rad | 0 each |
| `gait_signs` | URDF trajectory sign, distinct from motor calibration | +1, -1, +1, +1 |
| `kp`, `kd` | joint stiffness N·m/rad, damping N·m·s/rad | 30, 1 |
| `rate` | output Hz | 50 |
| `input_timeout` | steady-clock seconds | 0.25 |

For hip `i`, `q = nominal[i] + gait_signs[i] * amplitude[i] * sin(phase + offset[i])`.
The phase rate is `2π * frequency * clamp(cmd_vel.twist.linear.x, -1, 1)` while
armed. Negative input reverses phase without resetting it. Zero freezes phase;
nominal offsets and amplitude do not jump when direction changes. Desired
velocity can change sign immediately; safety separately limits its slew.

Despite the `cmd_vel` topic name, `linear.x` is a normalized **signed phase-speed
command**, not a promised body velocity in m/s. Other Twist components are unused.
This is open-loop gait testing, without body velocity feedback or balance control.

All parameters are startup-only. Waveforms outside joint range or configured
velocity/position-slew bounds are rejected. Restarting a controller requires
fresh arming after any latched fault. No dynamic parameter update can silently
change an armed waveform.

`limits.*` applies to joint-side positions, velocity, effort, gains, command
slews and measured feedback. Raw out-of-range commands cause a fault; valid large
changes are rate limited. Invalid values, wrong joint names/order, stale/replayed
stamps, stale feedback/status, motor errors and duplicate publishers are rejected.
Maximum source age and receive watchdogs are separate: watchdogs use monotonic
time even if `/clock` stops. Backend faults remain latched until a fresh disabled
reset from the safety service.

## 5. Shared interface and future controllers

`JointCommand` contains a ROS header, four ordered joint names, position,
velocity, feedforward effort, `kp`, `kd`, `enable`, and `reset_fault`.
All commands and hardware feedback use hip order `Leg_1_Hip` through `Leg_4_Hip`.
Simulation publishes those hips first, then `Leg_1_Knee` through `Leg_4_Knee`.
Knee effort is zero actuator effort; passive spring/contact forces are not motor
effort. The hardware has no knee encoders and reports only the four hips.

A future RL node replaces `gait_test_node`, publishing the same complete,
stamped `JointCommand` at 50 Hz to `/joint_commands`. It must not publish to
`/joint_commands_safe` or request reset. Safety owns arming and reset. Commands
use reliable, volatile, depth-one QoS, so late subscribers do not receive a
latched enabled target. Stamp clocks must match the selected backend.

The sim executes capped `tau_ff + kp*(q_des-q) + kd*(dq_des-dq)` each 2 ms physics
step. The driver converts output-side commands to rotor units for embedded PD,
limits predicted torque demand, and checks returned state at 250 Hz. See the
[hardware guide](HARDWARE_SETUP.md) for the distinction between an exact simulated
torque cap and feedback-based hardware torque supervision.

MuJoCo preserves the CAD masses/inertias, eight joint axes/stops, four spatial
knee springs and ground-contact geometry from the existing gait baseline.
The chassis mesh is bundled locally; limb meshes come from `body_full_assembly`.
Spring preload and friction remain provisional, and simulated temperatures are
explicitly reported as `not modeled`. See the [model notes](../sim_ws/src/hrc_control/model/README.md).

## 6. Record and inspect

In a sourced terminal while the stack is running:

```bash
mkdir -p ~/dev/HRC_Quad_ROS2/recordings
ros2 bag record -o ~/dev/HRC_Quad_ROS2/recordings/sim-first \
  /cmd_vel /joint_commands /joint_commands_safe /joint_states /motor_status \
  /controller/state /controller/timing /clock
```

Ctrl+C stops recording. Use a new output directory for each recording.

```bash
ros2 bag info ~/dev/HRC_Quad_ROS2/recordings/sim-first
ros2 topic hz /joint_states
ros2 topic echo /controller/timing --once
ros2 topic echo /motor_status --once
```

Timing diagnostics measure wall-time loop intervals; `/clock` advances 2 ms per
physics step, so slower execution lowers real-time factor. ROS timers are best
effort on a normal desktop kernel. A reported target rate is not a hard real-time
guarantee. Each node publishes its own timing entry; use continuous `echo` to
see all nodes. DDS/CLI subscriptions can themselves affect measured rates.

Never replay command topics into an active control domain. Inspect recordings
in a separate ROS domain with both backends stopped.

## 7. Validation commands

Focused deterministic checks (no devices opened):

```bash
cd ~/dev/HRC_Quad_ROS2
source /opt/ros/jazzy/setup.bash
source sim_ws/install/setup.bash
cd sim_ws
colcon test --packages-select hrc_control hrc_motor_driver --event-handlers console_direct+
colcon test-result --verbose
```

Full headless acceptance check (real ROS nodes, services, faults and rosbag):

```bash
cd ~/dev/HRC_Quad_ROS2
source /opt/ros/jazzy/setup.bash
source sim_ws/install/setup.bash
.venv/bin/python tools/validate_sim.py
```

The script uses ROS domain 173 and localhost discovery; do not use that domain
for another stack. Override it with `HRC_TEST_DOMAIN=174` if needed. It starts
only the simulator backend, records under `/tmp/hrc-sim-acceptance-*`, prints
pass/fail checks and saves a timing/acceptance summary. The test never opens a
motor port. It deliberately terminates node processes and freezes sim feedback
to verify the independent watchdogs.

For hardware build, discovery, calibration and commissioning commands, follow
[HARDWARE_SETUP.md](HARDWARE_SETUP.md). The calibration and verification flags in
`hardware.yaml` are operator-supplied. The software checks below do not verify
hardware communication, final control-loop timing or physical E-stop behavior.

## 8. Validation result — 2026-11-29

On this Ubuntu/ROS Jazzy host, with MuJoCo 3.3.7:

| Check | Result |
|---|---|
| Build all five packages | Passed |
| SDK-linked driver/probe compile | Passed against Unitree SDK `5b79a42d81cd69adac1367db79efdb972a898fd1`; no motor connection |
| Hardware configuration interlock | Unconfigured YAML rejected before opening ports |
| Focused gait/safety and C++ conversion tests | 16 Python + 2 C++ cases passed |
| Real ROS headless acceptance | 12 checks passed, including independent watchdog and latched fault/reset behavior |
| Physics timing | 499.394 Hz rolling mean; 6.259 ms maximum interval, 1 late interval in 2500 samples |
| Gait / safety timing | 49.997 / 49.999 Hz; no late intervals in the reported 250-sample windows |
| JointState recording rate | 249.880 Hz over a 3 s healthy window, 750 samples |
| Keyboard GUI | Press/release, Space and focus-loss events passed; observed 20.16 Hz over a short window |
| Actual launch with passive viewer | 10 s fixed-base disabled startup passed; clean shutdown |
| Model regeneration | Masses, inertias, joint axes/ranges, springs and friction arrays unchanged |
| Free-base model | Short zero-command physics smoke passed without numerical warnings; walking stability unvalidated |
| Hardware communication/calibration/250 Hz timing | Pending physical hardware |
| Physical E-stop and unsupported ground test | Pending physical hardware; not authorized by simulation results |

The focused tests cover malformed values, names, gain/torque bounds, slew,
phase reversibility, feedback bounds and manual backend reset. The end-to-end
script additionally verifies real ROS arming, source/feedback loss, backend loss
of safety, diagnostic motor faults, frozen `/clock`, duplicate-backend exclusion,
NaN rejection, and readable rosbag output. Local test artifacts were saved under
`/tmp/hrc-sim-acceptance-6_ozpd62`; rerun the script to produce new artifacts.

Outstanding specification choices are recorded explicitly: zero torque is the
MVP fault response; keyboard zero holds phase; input magnitude scales phase
speed; gains/limits are startup-only; hardware effort uses the SDK estimate;
actual motor calibration, approved limits, adapter topology and physical stop
behavior still need the hardware guide's commissioning evidence.
