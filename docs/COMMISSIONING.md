# Encoder calibration and joint commissioning

The four motor joints are `Leg_1_Hip` through `Leg_4_Hip`; knees are passive.
Motor assignments, directions and ratios are already configured. These utilities
replace the gait/keyboard test. Support the robot and keep the verified physical
E-stop accessible: idle and calibration apply zero effort/gains and do not hold legs.

## Setup

Build with the [Unitree SDK setup](HARDWARE_SETUP.md#4-obtain-and-build-the-sdk-backed-tools).
In every terminal:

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

Older control files need the new `commissioning_node` section from the source
YAML. Review the existing `limits.*` before motion; defaults are provisional.

## Zero encoders

Stop other control launches and bus tools. Terminal 1:

```bash
ros2 launch hrc_control calibration.launch.py \
  config:="$PWD/local_config/control.yaml" \
  hardware_config:="$PWD/local_config/hardware.yaml"
```

Terminal 2, using the **same hardware file**:

```bash
ros2 run hrc_control calibration_node \
  --hardware-config "$PWD/local_config/hardware.yaml"
```

The table refreshes every two seconds with raw rotor radians and estimated joint
radians/degrees. Manually place the desired hips at URDF zero and hold still for
at least 0.6 seconds. Enter one of:

```text
zero 2
zero 1 3
zero Leg_2_Hip Leg_4_Hip
zero all
```

Only selected offsets change. Estimates immediately use the staged zeros;
`show` prints them again. Use `save` to update `encoder_offsets` in the file,
then `quit` and stop the calibration launch. An initial `.bak` is retained;
quitting without saving discards staged changes. The utility rejects stale or
moving readings and mismatched driver configuration. This records software
offsets; it does not reset motor firmware or change directions/assignments.

Restart calibration with the saved file and verify near-zero estimates at the
fixture and the expected sign/angle after a small manual displacement. Recheck
after a power cycle; repeat zeroing if the encoder origin changes. Driver offsets
take effect on restart. Calibration mode ignores estimated position limits and
has no motion-command subscriber; normal commissioning restores all limits.

## Test and tune

Stop calibration, then launch commissioning (starts idle with every hip unselected):

```bash
ros2 launch hrc_control motor_test.launch.py \
  config:="$PWD/local_config/control.yaml" \
  hardware_config:="$PWD/local_config/hardware.yaml"
```

In another sourced terminal, check `/joint_states`, `/motor_status` and
`/controller/state` with `ros2 topic echo TOPIC --once`. Start with one hip:

```bash
ros2 param set /commissioning_node Leg_1_Hip.enabled true
ros2 param set /commissioning_node Leg_1_Hip.position 0.0
ros2 param set /commissioning_node Leg_1_Hip.kp 1.0
ros2 param set /commissioning_node Leg_1_Hip.kd 0.1
ros2 param set /commissioning_node mode position
ros2 service call /controller/enable std_srvs/srv/SetBool '{data: true}'
```

These small example gains are starting candidates, not validated hardware tuning.
Increase `kp` in small steps until holding/tracking is adequate; increase `kd`
to reduce oscillation, watching effort, noise and temperature. Gains update live
and ramp through safety limits. Each hip has its own `kp` (N·m/rad), `kd`
(N·m·s/rad), `enabled`, `position` (rad), `amplitude` (rad), and `frequency` (Hz).
Unselected hips always receive zero gains and effort.

Disable before changing selection, position, waveform or entering another active
mode; wait for `DISABLED`. For a small sinusoid on the selected hip:

```bash
ros2 service call /controller/enable std_srvs/srv/SetBool '{data: false}'
ros2 param set /commissioning_node Leg_1_Hip.amplitude 0.05
ros2 param set /commissioning_node Leg_1_Hip.frequency 0.5
ros2 param set /commissioning_node mode sinusoidal
ros2 service call /controller/enable std_srvs/srv/SetBool '{data: true}'
```

The target is `position + amplitude*sin(2π*frequency*t)`. It restarts at the center
on arming and runs continuously; no keyboard is required. Compare
`/joint_commands_safe` with `/joint_states`, tune gains, then increase amplitude
or frequency gradually within travel/slew limits. Repeat per hip before selecting
several. A zero-gain hip remains unpowered even when selected.

`ros2 param set /commissioning_node mode idle` releases torque at the next safety
cycle, including while armed. Explicitly disable before further setup or exit.
For faults, resolve the cause, disable, call
`ros2 service call /controller/reset_fault std_srvs/srv/Trigger '{}'`, wait for
`DISABLED`, then rearm deliberately.

Record `/joint_commands_safe`, `/joint_states`, `/motor_status` and
`/controller/state` with `ros2 bag record`. Verify stop/watchdog behavior on the
supported fixture before broader motion. Copy successful gains/waveforms into
the corresponding hip entries in `local_config/control.yaml`; live parameter
changes are not saved automatically. Keep startup `mode: idle` and hips unselected.

For a hardware-free rehearsal, use `sim_test.launch.py` with the same control
file and the [simulation environment](CONTROL.md#build-and-run-simulation).
