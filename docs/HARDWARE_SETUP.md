# HRC — GO-M8010-6 hardware setup guide

## 1. Purpose and current status

Prepare four hip motors for the ROS 2 sinusoidal gait stack. Simulation can be
validated now. Motor communication, calibration, USB timing, power-loss behavior,
and the physical emergency stop must be verified on the actual assembly.

**Do not copy simulation gains into an armed hardware test.** The supplied
`hardware.yaml` contains the operator-supplied calibration for the FTABO3GZ
shared bus, with `hardware_configured: true` and `estop_verified: true` as
supplied on 2026-11-29. These flags record operator attestations; they do not
automatically verify the assembly. The motor driver requires both flags before
opening ports. The separate
`motor_probe` utility is for zero-command calibration on a supported assembly.

## 2. Parts and information to collect

| Item | What is needed | How to obtain it |
|---|---|---|
| Motors | Four GO-M8010-6 units, serial numbers, firmware versions | Read labels; use the matching Unitree tool/manual for firmware information |
| USB interface | Model and serial number of each USB-to-RS485 adapter; support for 4 Mbps | Read adapter documentation; verify with an actual feedback test |
| Bus layout | Which hip connects to each adapter; one bus or multiple buses | Trace and label each cable |
| Power | Approved supply voltage, continuous/peak current capacity, fuse, cable and connector ratings | Review the motor manual and complete assembly load budget with the hardware owner |
| E-stop | Independently wired motor-power disconnect, accessible operator switch, restart interlock | Verify electrically and on a mechanically supported assembly |
| Motor ID | A unique ID per motor on each shared bus | Configure one motor at a time using GO MotorTools |
| Joint zero | Repeatable physical reference matching the URDF pose | Make a fixture or alignment marks; record encoder readings at that pose |
| Direction | +1 or -1 for each encoder relative to the URDF positive joint axis | Move a de-energized, supported joint a small known positive angle and compare readings |
| Gear ratio | Installed motor reduction, plus any external transmission | Confirm motor data and assembly drawing; default 6.33 is provisional |
| Limits | Mechanical travel, initial velocity, torque, temperature, gains and slew rates | Measure travel without driving against stops; review limits and increase only through supported tests |
| Power-cycle behavior | Whether raw position/turn count is repeatable after power loss | Repeat zero measurements after power cycles before permitting saved offsets |

The GO motor uses **RS-485 at 4 Mbps**, with a published 6.33 reduction. USB is
the host-side connection to a suitable RS-485 adapter. USB does not supply the
motor power. Unitree lists 12–30 V operation with 24 V recommended; the power
system still needs a reviewed current, wiring and regenerative-energy design.
See [Unitree GO motor specifications](https://www.unitree.com/mobile/go1/motor/).

Use the vendor harness/pinout for your exact revision. Verify polarity,
signal reference, shielding and termination against the motor/adapter manuals;
do not infer pin assignments from connector shape. Connect or rearrange motor
wiring only with motor power removed.

## 3. Discover USB devices on Ubuntu

Run these before and after plugging in an adapter:

```bash
lsusb
ls -l /dev/serial/by-id/ /dev/serial/by-path/
journalctl -k -n 60 --no-pager
```

Inspect a detected device (replace `ttyUSB0` if necessary):

```bash
udevadm info --query=property --name=/dev/ttyUSB0
stat -c '%A %U %G %n' /dev/ttyUSB0
id
```

Prefer `/dev/serial/by-id/...` in YAML. If adapters have missing or duplicate
serial numbers, use distinct `/dev/serial/by-path/...` paths and keep them in
fixed USB sockets, or create reviewed udev rules. `/dev/ttyUSB0` numbering can
change after reconnecting.

If the device group is `dialout` and your user is not a member:

```bash
sudo usermod -aG dialout "$USER"
```

Log out and back in, then verify `id`. Run ROS as your normal user. Avoid
world-writable device permissions. If a port is busy, find its owner:

```bash
fuser -v /dev/ttyUSB0
```

Only one application may control a motor bus. Stop ROS, vendor tools and probes
before switching between them. The repository backend lock protects the ROS
backend and probe in the same ROS domain on one host; it cannot exclude arbitrary
vendor programs or another computer. USB unplugging is not an E-stop.

## 4. Obtain and build the SDK-backed tools

These commands download the official SDK and build our driver/probe. They do not
open a serial port or command a motor. The pinned revision is the one used for
compile validation of this MVP.

```bash
mkdir -p ~/dev/vendor
git clone https://github.com/unitreerobotics/unitree_actuator_sdk.git ~/dev/vendor/unitree_actuator_sdk
git -C ~/dev/vendor/unitree_actuator_sdk checkout 5b79a42d81cd69adac1367db79efdb972a898fd1

cd ~/dev/HRC_Quad_ROS2
source /opt/ros/jazzy/setup.bash
cd sim_ws
colcon build --symlink-install --packages-up-to hrc_control hrc_motor_driver \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DUNITREE_SDK_PATH="$HOME/dev/vendor/unitree_actuator_sdk"
source install/setup.bash
```

Do not run the SDK's motion examples during discovery: the GO example commands
velocity. Our driver uses the supplied native C++ library, not the SDK's old
prebuilt Python extension. Keep the SDK directory in place for runtime linking.
See the [official SDK](https://github.com/unitreerobotics/unitree_actuator_sdk).

## 5. Assign and label motor IDs

Use the vendor's GO-M8010-6-compatible MotorTools instructions. Connect **one
motor only** to the bus while changing its ID; stop all other bus applications.
For a shared bus, suggested IDs are 0, 1, 2, 3 for hips 1, 2, 3, 4. The driver
accepts 0–14; 15 is a broadcast address and is rejected. Different buses may
reuse IDs, but the `(port, ID)` pair must be unique.

The SDK includes `motor_tools/Unitree_MotorTools_v1.2.4_x86_64_Linux/` for the
NUC. Read its instructions before use:

```bash
cat ~/dev/vendor/unitree_actuator_sdk/motor_tools/README.md
```

Follow that revision's `swboot`, `changeid`, and `swmotor` procedure. These change
motor state, so they are intentionally not bundled into a blind setup script.
Return the motor to normal operating mode, power-cycle as specified by Unitree,
and confirm its ID. The SDK's `example/changeID.cpp` sets `MotorType::B1`; do not
use that example for the GO motor.

Vendor references: [MotorTools instructions](https://github.com/unitreerobotics/unitree_actuator_sdk/blob/main/motor_tools/README.md),
[GO protocol IDs](https://github.com/unitreerobotics/unitree_actuator_sdk/blob/main/include/unitreeMotor/include/motor_msg_GO-M8010-6.h).

## 6. Read feedback with zero commanded torque

First support the body and limbs so gravity and the knee springs cannot cause
unexpected travel. Verify the physical motor-power disconnect. Leave the gait
launch stopped. Connect the one motor whose ID was just confirmed.

After sourcing the workspace, substitute the real adapter path and ID:

```bash
ros2 run hrc_motor_driver motor_probe /dev/serial/by-id/REPLACE_WITH_ADAPTER 0
```

`motor_probe` sends FOC packets with zero velocity, zero feedforward torque and
zero gains at 20 Hz; it prints raw rotor position/velocity/estimated torque,
temperature, ID and errors. It is an active bus exchange, **not a passive sniffer**.
Zero commanded torque does not hold a suspended joint. Ctrl+C stops the utility
and sends a final zero-command packet. Loss of power/USB/process execution must
still be handled by the independent power disconnect and verified actuator
behavior.

If communication fails, check power, wiring, baud-rate support, ID, normal motor
mode, permissions and competing bus users. Do not increase gains to diagnose
communication. Record error codes and consult the matching vendor manual.

## 7. Establish joint identity, zero and direction

The ROS hip order is always:

| Index | ROS joint | CAD location | Port | ID | Direction | Raw rotor zero (rad) | Ratio |
|---|---|---|---|---|---|---|---|
| 0 | `Leg_1_Hip` | Rear, larger CAD y | TBD | TBD | TBD | TBD | TBD |
| 1 | `Leg_2_Hip` | Front, larger CAD y | TBD | TBD | TBD | TBD | TBD |
| 2 | `Leg_3_Hip` | Front, smaller CAD y | TBD | TBD | TBD | TBD | TBD |
| 3 | `Leg_4_Hip` | Rear, smaller CAD y | TBD | TBD | TBD | TBD | TBD |

The nose points toward **negative CAD x**. Use CAD labels to identify legs;
do not infer encoder direction from front/rear or from the sinusoid's `gait_signs`.
The current URDF hip axes are local +z for hip 1 and local -z for hips 2–4.
Axes are expressed in each joint frame, not directly in the body frame.

1. Review the neutral URDF pose using the existing display launch or CAD.
   Establish a repeatable mechanical zero fixture for each hip.
2. With zero motor command and the assembly safely supported, place the hip at
   that zero. Record the probe's raw `rotor_q` as `encoder_offsets[i]`, in radians.
3. Move a small known positive URDF joint angle using a safe manual fixture;
   if rotor angle increases, `directions[i] = +1`; if it decreases, use `-1`.
4. Verify the converted position at zero and at a second known angle, then move
   back and repeat. A 0.10 rad joint movement should change rotor angle by about
   `ratio * 0.10` rad for a direct 6.33-ratio installation.
5. Power-cycle and repeat. If position wraps or its multi-turn origin changes,
   a saved offset alone is insufficient. Establish a homing/reference procedure
   and keep hardware arming blocked until it is implemented and verified.
6. Record joint travel with margin inside all mechanical/cable/spring limits.
   Never seek a stop by applying motor torque.

The driver uses joint-side radians, rad/s and estimated N·m:

```text
q_joint   = direction * (q_rotor - encoder_offset) / ratio
dq_joint  = direction * dq_rotor / ratio
tau_joint = direction * tau_rotor * ratio

q_rotor_target  = encoder_offset + direction * ratio * q_joint_target
dq_rotor_target = direction * ratio * dq_joint_target
tau_rotor_ff   = direction * tau_joint_ff / ratio
kp_rotor       = kp_joint / ratio²
kd_rotor       = kd_joint / ratio²
```

Effort is a motor estimate; gear losses are not calibrated. These transformations
follow the [SDK's rotor/output-side convention](https://github.com/unitreerobotics/unitree_actuator_sdk#tip).
An additional transmission requires its measured ratio and sign in the model.

## 8. Prepare local configuration

Keep machine-specific files outside the tracked defaults:

```bash
cd ~/dev/HRC_Quad_ROS2
mkdir -p local_config
cp sim_ws/src/hrc_control/config/hardware.yaml local_config/hardware.yaml
cp sim_ws/src/hrc_control/config/control.yaml local_config/control.yaml
```

Fill all four entries in `ports`, `motor_ids`, `directions`, `encoder_offsets`
and `gear_ratios`. A shared bus repeats the same port path four times. Review
`temperature_limit`, `serial_timeout_us`, and every `limits.*` parameter.
Configure startup gait amplitude/frequency/nominal/gains in `local_config/control.yaml`.
For initial supported arming, use **zero amplitude and zero gains**, then add only
reviewed small stiffness/damping and movement after feedback has been verified.
Nominal targets must be inside measured travel.

The default 5 N·m torque budget, 30 N·m/rad stiffness, 2 N·m·s/rad damping ceiling,
60 °C temperature cutoff and simulation gait are provisional. There is no approved
hardware tuning yet. Choose initial limits from the complete mechanism and test
fixture, not the motor's peak rating. Document who reviewed them and the date.

Set `hardware_configured: true` only after the table, limits and repeatable zeros
are verified. Set `estop_verified: true` only after the independent stop test is
complete. These flags are operator attestations, not electrical E-stop feedback.
No software service can verify the physical switch automatically.

## 9. Supported commissioning sequence

1. Verify motor-power removal with the physical E-stop, including when the NUC
   is unresponsive. Confirm deliberate reset/restart is required. Record the
   outcome and ensure the support withstands loss of all motor torque.
2. Probe each motor alone, then verify every configured motor on the final bus
   arrangement. Compare reported IDs, units, direction, zero, temperatures and errors.
3. Launch the stack with the reviewed configuration; it starts disabled:

   ```bash
   cd ~/dev/HRC_Quad_ROS2
   source /opt/ros/jazzy/setup.bash
   source sim_ws/install/setup.bash
   ros2 launch hrc_control motor_test.launch.py \
     config:="$PWD/local_config/control.yaml" \
     hardware_config:="$PWD/local_config/hardware.yaml"
   ```

4. In another sourced terminal inspect feedback and state:

   ```bash
   ros2 topic echo /joint_states --once
   ros2 topic echo /motor_status --once
   ros2 topic echo /controller/state --once
   ros2 topic echo /controller/timing --once
   ```

5. Record the test, arm only the reviewed zero/small-motion setup, and disable:

   ```bash
   mkdir -p ~/dev/HRC_Quad_ROS2/recordings
   ros2 bag record -o ~/dev/HRC_Quad_ROS2/recordings/hardware-first \
     /cmd_vel /joint_commands /joint_commands_safe /joint_states \
     /motor_status /controller/state /controller/timing
   # Run these in another sourced terminal while recording:
   ros2 service call /controller/enable std_srvs/srv/SetBool '{data: true}'
   ros2 service call /controller/enable std_srvs/srv/SetBool '{data: false}'
   ```

6. Before permitting gait, verify loss of raw commands, loss of the safety node,
   motor errors, stale feedback, USB loss and physical E-stop response on the
   supported fixture. Record actual stop latency and the need for manual reset.
   For a latched fault, first resolve the cause, then:

   ```bash
   ros2 service call /controller/enable std_srvs/srv/SetBool '{data: false}'
   ros2 service call /controller/reset_fault std_srvs/srv/Trigger '{}'
   ros2 topic echo /controller/state --once
   # Must read DISABLED. Rearm only after checking the cause and fixture.
   ```

7. Verify 250 Hz complete four-motor cycles on the actual NUC/USB topology using
   `/controller/timing` and bag timestamps. The serial timeout is per exchange;
   sequential transactions plus USB latency must fit the 4 ms cycle. Do not
   lengthen timeouts without rechecking watchdog latency and loop timing.
8. Start the keyboard in another terminal with hardware time:

   ```bash
   ros2 run hrc_control keyboard_node
   ```

   Hold W/S in its window for signed phase, release or Space to stop phase.
   Stop holds the current target while armed; `/controller/enable false` requests
   zero torque. These are different operations. See [CONTROL.md](CONTROL.md).
9. Allow unsupported ground testing only after the recorded E-stop, supported
   motion and fault tests pass. The MVP has no IMU, balance controller, or fall
   detection and does not guarantee stable walking.

## 10. Limits of software protection

The safety node and driver both validate commands. The driver has its own
steady-clock command watchdog and measured position/velocity/effort/temperature
checks. Disable/fault sends zero feedforward and zero PD gains, so it does not
hold the robot upright. Passive springs and gravity can still move the limbs.

Embedded PD packets have no configurable instantaneous joint-torque ceiling.
The driver scales the PD/feedforward budget against the latest feedback and
checks measured effort on the next exchange. This cannot guarantee the exact
instantaneous torque cap that MuJoCo can impose. Device-side limits and behavior
on communication loss must be verified before hardware use. A stopped process,
blocked serial exchange or broken bus may prevent delivery of a zero command;
the host watchdog cannot remove electrical power.

## 11. What to send back before hardware integration

- Adapter model(s), stable device paths and a sketch of the USB/RS-485 topology.
- The completed four-row motor table, including physical zero photos/drawings.
- Firmware versions and zero repeatability results across power cycles.
- Approved power/E-stop design and recorded stop test result.
- Approved mechanical, speed, torque, gain, temperature and slew limits.
- A short zero-command probe log for each motor and timing measurements for all
  four motors together.
