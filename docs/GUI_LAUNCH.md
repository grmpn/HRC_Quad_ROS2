# Launch the calibration and commissioning GUIs

Use this guide for encoder zeroing and position/sinusoidal motor tests. For
learned control, use [Run an RL policy](RL_POLICY.md). The four actuated joints
are `Leg_1_Hip` through `Leg_4_Hip`; the knees are passive.

## One-time setup

Ubuntu 24.04, ROS 2 Jazzy and system Python 3.12 are required. Install dependencies
from the repository root:

```bash
cd ~/dev/HRC_Quad_ROS2
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install python3-venv python3-tk python3-colcon-common-extensions
rosdep install --from-paths sim_ws/src --ignore-src --rosdistro jazzy -r -y
```

For simulation, create or reuse the ROS-compatible Python environment:

```bash
test -d .venv || /usr/bin/python3 -m venv --system-site-packages .venv
.venv/bin/python -m ensurepip --upgrade
.venv/bin/python -m pip install -r sim_ws/src/hrc_control/requirements-sim.txt
```

### Hardware build

Obtain the official SDK once. This is the revision used for this workspace's
compile validation; keep the directory in place for runtime linking:

```bash
mkdir -p ~/dev/vendor
git clone https://github.com/unitreerobotics/unitree_actuator_sdk.git ~/dev/vendor/unitree_actuator_sdk
git -C ~/dev/vendor/unitree_actuator_sdk checkout 5b79a42d81cd69adac1367db79efdb972a898fd1
```

If the checkout already exists, reuse it. Build from the repository root:

```bash
source /opt/ros/jazzy/setup.bash
(cd sim_ws && colcon build --symlink-install --cmake-args \
  -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DUNITREE_SDK_PATH="$HOME/dev/vendor/unitree_actuator_sdk")
```

For **simulation only**, use this build instead. The empty SDK argument also
clears an SDK path cached by an earlier build:

```bash
(cd sim_ws && colcon build --symlink-install --cmake-args \
  -DPython3_EXECUTABLE=/usr/bin/python3 -DUNITREE_SDK_PATH=)
```

An SDK-disabled driver refuses hardware startup. Simulation does not need the
SDK or the sibling training repository.

### Local configuration and hardware connection

Create local files without overwriting existing calibration or tuning:

```bash
mkdir -p local_config
cp -n sim_ws/src/hrc_control/config/hardware.yaml local_config/hardware.yaml
cp -n sim_ws/src/hrc_control/config/control.yaml local_config/control.yaml
ls -l /dev/serial/by-id/
```

`hardware.yaml` holds ports, motor IDs, directions, ratios and encoder offsets.
Arrays follow hip order 1–4. The supplied mapping uses the FTABO3GZ shared bus,
IDs `[0, 3, 4, 2]`, directions `[1.0, -1.0, -1.0, -1.0]` and ratios `6.33`.
Keep the direction entries as floats and retain your latest saved offsets.
Each `(port, motor ID)` pair must be unique; IDs may be 0–14.

Use the actual `/dev/serial/by-id/...` path in your local file. If the device is
owned by `dialout`, grant your user access with `sudo usermod -aG dialout "$USER"`,
then log out and back in. Run ROS as your normal user. Stop vendor tools and
other bus users before launching a driver.

The supplied `hardware_configured` and `estop_verified` flags are already true
from the operator-provided configuration. They are attestations, not live
E-stop feedback. Verify that they still describe the connected assembly. Support
the robot and keep the independent motor-power E-stop accessible: calibration,
idle and disarm release torque and do not hold the legs.

## Terminal setup

In each terminal used for the commands below:

```bash
cd ~/dev/HRC_Quad_ROS2
source /opt/ros/jazzy/setup.bash
source sim_ws/install/setup.bash
```

For simulation, also run `source .venv/bin/activate`. The GUIs require a working
desktop display. Stop the previous control launch before starting another;
commissioning, calibration and RL are separate operating modes.

## Launch encoder calibration

```bash
ros2 launch hrc_control calibration.launch.py \
  config:="$PWD/local_config/control.yaml" \
  hardware_config:="$PWD/local_config/hardware.yaml"
```

This opens the calibration GUI and starts the hardware driver in zero-command
calibration mode. It has no motion-command subscriber.

1. Check the hardware file path. **Verify driver** checks calibration mode and
   matching ports, IDs, directions, ratios and loaded offsets. **Open YAML…**
   selects another file in the GUI; it does not reconfigure the running driver.
2. Select the hips and place them at mechanical/URDF zero. The table shows raw
   rotor positions, joint estimates, speeds and staged offsets.
3. Hold still, then press **Capture selected zeros**. The defaults are maximum
   speed **0.2 rad/s**, maximum position drift **0.005 rad** and hold time
   **0.6 s**. Speed and drift are joint-side values after gear-ratio conversion.
   Both checks must pass over the hold time. You can adjust them in the GUI;
   hold time supports 0.2–10 s. These tolerances apply to the current session.
4. Review the staged zeros, then **Save offsets to YAML**. Only encoder offsets
   change; an initial `.bak` is retained and external file edits are detected.
   **Revert staged zeros** restores the last saved offsets.
5. Close calibration and restart the driver with the saved hardware file.
   Verify near-zero estimates at the fixture and the expected sign after a
   small manual displacement. Recheck zeros after a motor power cycle.

Fresh feedback from exactly one calibration driver is required; its timeout
remains 0.15 s. Estimated position limits are bypassed only in calibration mode.
The GUI uses staged offsets immediately; the driver applies saved offsets on
restart. Closing the launched GUI stops the calibration driver and asks before
discarding unsaved offsets.

## Launch commissioning on hardware

Stop calibration first:

```bash
ros2 launch hrc_control motor_test.launch.py \
  config:="$PWD/local_config/control.yaml" \
  hardware_config:="$PWD/local_config/hardware.yaml"
```

The supplied configuration starts idle, with all hips unselected and gains zero.

1. Wait for **DISABLED** and live feedback. Select a hip, choose **position** or
   **sinusoidal**, and enter its target/center, amplitude, frequency and PD gains.
2. Press **Apply settings**. Entries are validated together; rejected updates
   leave the applied setup intact. Editing a field alone changes no commands.
3. Press **Arm motors** deliberately. Unapplied edits prevent GUI arming.
   Unselected hips receive zero gains and effort.
4. Gains can be applied live without restarting the sinusoid. **Disarm** and
   wait for **DISABLED** before changing mode, selection, target or waveform.
   A sinusoid uses `center + amplitude*sin(2π*frequency*t)` and restarts at the
   center when armed. **Reload applied values** discards draft edits.

| Control | Effect |
| --- | --- |
| Idle / release | Requests zero torque on every hip; the supervisor may remain armed |
| Disarm | Switches to idle and requests supervisor disable |
| Reset fault | Requests reset after the cause is resolved and motors are disarmed; wait for DISABLED, then rearm explicitly |
| Stop broadcasting | Sends one final zero-torque request, requests disarm, then stops `/joint_commands` |
| Resume broadcasting | Restarts the command stream with fresh DISABLED/FAULT state; never arms automatically |

Broadcast OFF does not stop serial communication or remove motor power. The
supervisor and driver continue disabled/zero-torque packets. Resume broadcasting
in idle before resetting a fault, since reset requires fresh commands. Closing
the commissioning window requests release/disarm and stops its launched stack.

### Export tuning YAML

**Export tuning YAML…** saves the **applied commissioning configuration** after
disarming. It contains:

- Each hip's position/center, amplitude, frequency, `kp` and `kd`.
- Shared `limits.*` values under `/**`.
- Startup `mode: idle`, all hip `enabled` flags false, and broadcasting enabled.

It excludes unapplied edits, encoder offsets, calibration tolerances, policy
weights and other nodes' settings. Save it as a separate file, for example
`local_config/commissioning.yaml`, and reuse it with:

```bash
ros2 launch hrc_control motor_test.launch.py \
  config:="$PWD/local_config/commissioning.yaml" \
  hardware_config:="$PWD/local_config/hardware.yaml"
```

**This is not an RL gain export.** The file stores gains under
`commissioning_node`; the RL node reads `rl_policy_node.kp` and
`rl_policy_node.kd`. Passing this export to the RL launch would apply its shared
limits, but RL gains would remain at their own defaults unless explicitly set.
The RL implementation uses one scalar gain pair for all four hips, rather than
commissioning's per-hip pairs. See [Configure RL PD gains](RL_POLICY.md#configure-torque-limits-and-rl-pd-gains).

## Launch the same commissioning GUI in simulation

Activate the simulation environment after the terminal setup:

```bash
source .venv/bin/activate
ros2 launch hrc_control sim_test.launch.py viewer:=true \
  config:="$PWD/local_config/control.yaml"
```

`viewer:=true` adds the MuJoCo window; the commissioning GUI opens by default.
The body is fixed by default. `fixed:=false` permits free motion, including
falling while unarmed. `viewer:=false gui:=false` runs without either window.
The GUI controls and arming sequence are the same as for hardware.

All three GUI launches accept `gui:=false`. For calibration, this starts only
the driver; open a separate GUI with:

```bash
ros2 run hrc_control calibration_node --hardware-config "$PWD/local_config/hardware.yaml"
```

Add `--terminal` to that command for the optional text interface. A standalone
commissioning node accepts `--ros-args -p commissioning_node:gui:=false`
(the node-qualified parameter also overrides a named YAML section).

## Limits and diagnostics

The controller publishes `/joint_commands`; the supervisor gates
`/joint_commands_safe` to exactly one backend. Stop the commissioning launch
before running RL—even with broadcasting OFF, its publisher still exists and
would conflict with the RL publisher.

Shared limits and watchdogs still apply. Default effort and target-slew limits
are 10 N·m and 15 rad/s. The simulator clamps torque every physics step; the hardware
driver scales its predicted PD/feedforward budget from the latest feedback and
checks returned effort. This is not an instantaneous device-side torque cap.
A broken bus can prevent delivery of zero packets; software cannot disconnect
motor power. Verify hardware stops and calibration on the supported assembly.

Inspect `/controller/state`, `/motor_status`, `/joint_states` and
`/controller/timing` for faults, feedback and loop rates. Record a run with a new
output directory each time:

```bash
ros2 bag record -o recordings/commissioning-first \
  /joint_commands /joint_commands_safe /joint_states /motor_status /controller/state
```

For software validation, run the existing checks from a sourced terminal:

```bash
(cd sim_ws && colcon test --packages-select hrc_control hrc_motor_driver)
(cd sim_ws && colcon test-result --verbose)
.venv/bin/python tools/validate_sim.py
```

The acceptance script uses localhost domain 173 (`HRC_TEST_DOMAIN` overrides it),
records logs/bags under `/tmp/hrc-sim-acceptance-*` and opens no motor ports.

## GUI images

Actual windows captured with simulated/test feedback:

- [Encoder calibration](images/calibration-gui.png)
- [Commissioning](images/commissioning-gui.png)
- [Broadcast OFF](images/commissioning-broadcast-off.png)
