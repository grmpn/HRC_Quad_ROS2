# Encoder calibration and joint commissioning

The four motor joints are `Leg_1_Hip` through `Leg_4_Hip`; knees are passive.
The calibration and commissioning launches open desktop GUIs. Support the robot
and keep the verified physical E-stop accessible: idle and calibration apply zero
effort/gains and do not hold legs.

## Setup

Build with the [Unitree SDK setup](HARDWARE_SETUP.md#4-obtain-and-build-the-sdk-backed-tools).
The GUI uses `python3-tk`, declared in the package dependencies. In every terminal:

```bash
cd ~/dev/HRC_Quad_ROS2
source /opt/ros/jazzy/setup.bash
source sim_ws/install/setup.bash
```

Create local files once; retain existing local calibrations if present:

```bash
mkdir -p local_config
cp -n sim_ws/src/hrc_control/config/hardware.yaml local_config/hardware.yaml
cp -n sim_ws/src/hrc_control/config/control.yaml local_config/control.yaml
```

Older control files need the `commissioning_node` section from the source YAML.
Review the existing `limits.*` before motion; defaults are provisional.

## Zero encoders

Stop other control launches and bus tools, then start the calibration driver and GUI:

```bash
ros2 launch hrc_control calibration.launch.py \
  config:="$PWD/local_config/control.yaml" \
  hardware_config:="$PWD/local_config/hardware.yaml"
```

1. Check the hardware path. **Open YAML…** changes the file used by the GUI;
   the driver must have been launched with matching settings. **Verify driver**
   checks calibration mode, ports, IDs, directions, ratios and loaded offsets.
2. Set the capture tolerances if needed. **Max speed defaults to 0.2 rad/s**,
   measured on the joint side (`abs(rotor velocity) / gear ratio`). The default
   maximum position drift is 0.005 rad and hold time is 0.6 s. Both checks must
   pass over the full hold time. These session settings take effect on capture;
   **Defaults** restores them. Hold time may range from 0.2 to 10 s.
3. Select the hips, place them at mechanical zero and hold still. The table shows
   motor IDs/signs/ratios, raw rotor position, joint angle/speed and staged zeros.
   **Capture selected zeros** checks the driver and stages the selected offsets
   together. It rejects stale feedback, multiple encoder publishers, motion or
   a mismatched driver. Freshness remains fixed at 0.15 s.
4. Review the staged zeros and press **Save offsets to YAML**. Only
   `encoder_offsets` changes, with an initial `.bak` retained and external edits
   detected. **Revert staged zeros** restores the last saved offsets. Closing or
   opening another file asks before discarding unsaved captures.

Estimates immediately use staged zeros. The running driver's offsets change only
on restart. Close calibration, restart with the saved file and verify near-zero
estimates at the fixture and the expected sign/angle after a manual displacement.
Recheck after a power cycle; repeat zeroing if the encoder origin changes. Capture
records software offsets; it does not reset firmware or change assignments.
Calibration mode ignores estimated position limits and has no motion-command
subscriber; normal commissioning restores all limits.

For a separate GUI, launch with `gui:=false`, then run:

```bash
ros2 run hrc_control calibration_node --hardware-config "$PWD/local_config/hardware.yaml"
```

Add `--terminal` for the optional text interface (`zero 1 3`, `zero all`, `show`,
`save`, `quit`). Closing the GUI started by the launch shuts down its driver.

## Test and tune

Stop calibration, then launch commissioning:

```bash
ros2 launch hrc_control motor_test.launch.py \
  config:="$PWD/local_config/control.yaml" \
  hardware_config:="$PWD/local_config/hardware.yaml"
```

The default setup is idle, every hip unselected, with gains zero. The GUI shows
actual supervisor state, broadcast state, joint feedback and backend status.

1. Wait for **DISABLED** and live feedback. Select one hip and choose **position**.
   Set position in radians and small candidate gains, for example Kp 1.0 and
   Kd 0.1. These are starting candidates, not validated hardware tuning.
2. Press **Apply settings**. All entries are validated and applied atomically;
   a rejection leaves the previous settings intact. Editing fields alone does
   not change motor commands. **Reload applied values** discards draft edits.
3. Press **Arm motors** deliberately. Unapplied edits prevent GUI arming.
   Observe joint angle, velocity and effort; increase gains gradually. Gains
   may be applied live and ramp through the supervisor's limits.
4. Press **Disarm** before changing selection, targets, waveform or entering
   another active mode. Wait for **DISABLED**, choose **sinusoidal**, set the
   center position, amplitude and frequency per hip, then apply and arm.
   Target position is `center + amplitude*sin(2π*frequency*t)`, restarting at
   the center when armed. Unselected hips receive zero gains and effort.

**Idle / release** requests zero torque on every hip immediately, even while
armed. **Disarm** also switches to idle and requests supervisor disable.
Resolve a fault's cause, disarm, press **Reset fault**, wait for **DISABLED**,
then configure and rearm explicitly. The GUI labels stale feedback and supervisor
state; it does not treat a stale last value as current.

**Stop broadcasting** switches to idle, sends one final zero-torque request,
requests disarm and stops periodic publication on `/joint_commands`. The safety
supervisor and motor driver continue their disabled/zero-torque packets; this
button does not turn off serial communication or motor power. If disarm is
unavailable, the existing command watchdog faults. **Resume broadcasting** is
accepted only with fresh DISABLED or FAULT state and never arms automatically.
Resume in idle before resetting a fault, because reset requires fresh commands.
Closing the commissioning GUI releases torque, requests disarm and shuts down
the launched stack. The physical E-stop remains independent of the GUI.

After disarming, **Export tuning YAML…** saves the applied per-hip tuning and current limits to a
chosen file, with startup mode forced to idle and hips unselected. Use that file
as the next launch's `config:=...`; unapplied edits are excluded. Thresholds and
hardware settings remain separate from commissioning tuning.

Record `/joint_commands_safe`, `/joint_states`, `/motor_status` and
`/controller/state` with `ros2 bag record`. Verify stop/watchdog behavior on the
supported fixture before broader motion.

For a hardware-free rehearsal, use `sim_test.launch.py` with the same control
file and the [simulation environment](CONTROL.md#build-and-run-simulation).
`viewer:=true` adds the MuJoCo viewer; `gui:=false` disables the operator panel
for headless runs. The existing parameter and service interface remains available:

```bash
ros2 param set /commissioning_node Leg_1_Hip.enabled true
ros2 param set /commissioning_node Leg_1_Hip.kp 1.0
ros2 param set /commissioning_node Leg_1_Hip.kd 0.1
ros2 param set /commissioning_node mode position
ros2 service call /controller/enable std_srvs/srv/SetBool '{data: true}'
ros2 service call /controller/enable std_srvs/srv/SetBool '{data: false}'
ros2 param set /commissioning_node broadcast_enabled false
```

A standalone headless commissioning node uses `--ros-args -p gui:=false`.

## GUI review images

Actual windows captured using MuJoCo and a non-I/O encoder fixture; the values
shown are test data, not a physical motor calibration.

- [Encoder calibration](images/calibration-gui.png)
- [Commissioning with a sinusoidal target](images/commissioning-gui.png)
- [Commissioning with broadcasting stopped](images/commissioning-broadcast-off.png)
