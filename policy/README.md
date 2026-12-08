# Duty-0.60 trot policies for ROS 2

Updated 2026-12-08 from `HRC_Quad_RL` revision
`4d6f8d1842fcaf7510025b85e9861accfd73f157`. These three ONNX files replace the
older December 1 motor-only policies. Each contains the complete deterministic
actor weights, frozen observation normalization, and joint-target mapping.
The matching JSON preserves the export contract and source checkpoint hash.

| File / ROS `policy` selection | Source run under `HRC_Quad_RL/experiments/mujoco-rl/runs/` | Transitions |
| --- | --- | ---: |
| `initial.onnx` / `initial` | `gaits-20261206/trot-4` | 15,052,800 |
| `domain_randomized.onnx` / `domain_randomized` (default, mild DR) | `trot-repeat-20261207/trot-4-dr-mild` | 30,105,600 |
| `domain_randomized_aggressive.onnx` / `domain_randomized_aggressive` | `trot-repeat-20261207/trot-4-dr-aggressive` | 30,105,600 |

`initial` is the **original seed-0, 0.60-duty-cycle policy**. The newer seed-1
`trot-4-duty060` repeat is a separate experiment and is not bundled. Both DR
policies independently fine-tune that original seed-0 checkpoint for 15,052,800
additional transitions. One is not a continuation of the other. Files are
byte-for-byte copies of each run's `actor.onnx` and `actor.json`; training pickle
checkpoints and critics remain in the RL repository and are unnecessary at runtime.

## What changed

- The actor input grows from 65 to **67 values**: five motor-feedback/command
  frames plus the current gait clock's sine and cosine. The included wrapper now
  maintains that clock and clears it with observation history. The old 65-input
  wrapper cannot run these exports.
- All three use four independent hip actions and a trot reward with phase offsets
  `[0, 0.5, 0, 0.5]`, pairing legs 1/3 and 2/4 in the desired contact schedule.
  A duty factor of 0.60 means desired stance occupies 60% of each moving cycle.
  It is a training contact target, not a PWM setting or a guaranteed footfall.
- Training uses the updated **3.9 kg model**, including four 50 g, 44.45 mm balls
  fitted to the shin cups. Knees and their springs remain passive. The task
  rewards forward tracking and foot-contact timing and penalizes lateral motion
  and yaw. No IMU, contact sensor, knee feedback, or estimated body velocity is
  required by the actor.
- Mild and aggressive DR vary physics, calibration, sensing, latency, and pushes.
  Their inference interface is identical; no artificial randomization is needed
  in the ROS controller.

| Training variation | Mild DR | Aggressive DR |
| --- | --- | --- |
| Sliding friction | 0.6–1.2 | 0.3–1.5 |
| Fixed hip encoder zero error | ±0.01 rad (±0.57°) | ±3° |
| Position / velocity / torque noise σ | 0.003 rad / 0.05 rad/s / 0.1 N·m | 0.006 rad / 0.1 rad/s / 0.2 N·m |
| Total extra action + observation delay | 0–10 ms | 0–16 ms |
| Torso / limb mass and inertia factors | 0.9–1.1 / 0.95–1.05 | 0.8–1.2 / 0.9–1.1 |
| Motor kp and kd factors | 0.9–1.1 | 0.8–1.2 |
| Horizontal pushes, 0.1 s every 3–6 s | 1–3 N | 2–5 N |

The JSON sidecars list all ranges, including COM, damping, armature, contact,
slope, torque calibration, and initial pose. Springs and joint limits were fixed.

Recorded native-MuJoCo results (20-second trials; simulation evidence only):

| Policy | Nominal survival | Mild survival | Aggressive survival | Nominal moving vx RMSE (m/s) |
| --- | ---: | ---: | ---: | ---: |
| Original | 8/8 | 123/128 | 112/128 | 0.02622 |
| Mild DR | 8/8 | 128/128 | 124/128 | 0.02569 |
| Aggressive DR | 8/8 | 128/128 | 127/128 | 0.02763 |

Mild DR gives better tracking in the tested mild conditions. Aggressive DR
survives more aggressive cases, with worse nominal yaw/contact timing. It still
falls at +0.30 m/s on aggressive seed 20009 after 13.14 s. DR policies also have
twice the original training budget, so the comparison does not isolate the
benefit of randomization. Full results and assumptions are in the
[trot experiment report](../../HRC_Quad_RL/experiments/mujoco-rl/TROT_EXPERIMENT_SUMMARY.md).

## Runtime contract

Use Python 3.12, NumPy, and ONNX Runtime (`requirements-rl.txt` pins 1.24.1).
ROS uses Jazzy and the built `hrc_control` / `hrc_interfaces` packages. Inference
needs neither JAX/Brax nor MuJoCo; MuJoCo is needed only for the simulation backend.
The graphs use float32, ONNX opset 17 and IR 10, with embedded weights.

| Tensor | Shape | Meaning |
| --- | --- | --- |
| `observation` | `[batch, 67]` | Raw SI history, then clock sine/cosine |
| `action` | `[batch, 4]` | Deterministic actions in [-1, 1] |
| `hip_targets` | `[batch, 4]` | Absolute joint-radian targets, already scaled/clamped |

Use batch 1 at **50 Hz**, one inference every 20 ms. Every four-element vector
uses this order, resolved by joint name rather than message array position:

| Index | Joint | Location |
| --- | --- | --- |
| 0 | `Leg_1_Hip` | Rear right |
| 1 | `Leg_2_Hip` | Front right |
| 2 | `Leg_3_Hip` | Front left |
| 3 | `Leg_4_Hip` | Rear left |

Each 13-value frame is `[position(4), velocity(4), measured_torque(4), forward]`.
Positions are joint radians, velocities joint rad/s, and torques signed joint-side
N·m. Use measured actuator effort, not commanded feedforward effort, absolute torque,
raw motor current, or passive knee data. The calibrated ROS backend already
handles motor direction, gearbox conversion, and encoder zeros; do not apply them
again in the policy wrapper. Joint zeros must match the model's joint convention.

Pack five frames **newest first** into entries `0:65`, then append sine/cosine at
`65:67`. After reset, repeat the first fresh frame five times, rather than padding
with zeros. The history spans samples at 0, 20, 40, 60, and 80 ms before the current
sample. The forward command is in m/s, clipped by the caller to the trained
`[-0.30, +0.30]` range (the wrapper rejects out-of-range values); positive means
nose-forward, CAD -x. Lateral and yaw commands are unsupported.

### Gait clock

The host maintains a scalar phase `p`, initially zero. For each valid sample:

1. Append `[sin(2*pi*p), cos(2*pi*p)]` to the history and run inference.
2. Compute `f = min(0.7692809217511606 * (1 + abs(forward)/0.3), 2.0)` Hz.
3. For `abs(forward) > 0.01`, set `p = (p + f*0.02) % 1`; otherwise set `p = 0`.

The update is **after inference**, including the first stop sample. A stop resets
the clock for the next sample; it does not clear sensor history. Cadence is about
1.154 Hz at ±0.15 m/s and 1.539 Hz at ±0.30 m/s. This is a command-driven clock,
not measured contact phase. Do not append a separate clock to each history frame.
Disable, fault, controller reset, or a broken sampling interval clears both
history and phase; the ROS adapter already calls `reset()` in these cases.

`MotorPolicy` implements this contract and validates tensor shapes, metadata,
measurements, and finite outputs. It also retains support for compatible legacy
65-input custom models. New 67-input custom models must embed `gait_task: true`,
the two `actor_clock_fields`, `natural_hz`, `gait_speed_scale`, and
`gait_max_frequency` in their ONNX `contract` metadata.

### Network and targets

The deterministic actor is `67 → 128 → 128 → 128 → 4`, with ELU hidden activations
and tanh output. The graph computes `(observation - mean) / std` using its frozen
statistics: supply raw values without additional normalization or clipping.
The graph then computes `hip_targets = clip(0.5 * action, lower, upper)` in radians.
Send these directly as absolute targets; do not add an offset, rescale, apply
paired-action signs, or sample the training Gaussian. All four outputs are
independent. There is no recurrent state beyond the host's history and clock.

A standalone inference check from this directory, with the runtime installed:

```python
from onnx_policy import MotorPolicy

policy = MotorPolicy("domain_randomized.onnx")
policy.reset()
targets = policy(position=[0.0] * 4, velocity=[0.0] * 4,
                 torque=[0.0] * 4, forward=0.0)
print(targets)  # Synthetic inputs for an API check only.
```

Create the session once, outside the ROS timer, and replace the synthetic inputs
with fresh calibrated feedback. The JSON-lines CLI accepts the same fields plus
an optional `reset` flag. C++ implementations can use ONNX Runtime with the same
float32 `[1,67]` buffer and host history/clock rules.

## ROS 2 setup and selection

See [Run an RL policy](../docs/RL_POLICY.md) for runtime installation, gains,
GUI policy loading, velocity targets, explicit arming, stop/reset, and hardware
launch steps. Terminal command streaming is available with `gui:=false`.
After replacing these assets, rebuild `hrc_control` so the installed models,
wrapper, and selector match (an already-built workspace is assumed below):

```bash
cd ~/dev/HRC_Quad_ROS2
source /opt/ros/jazzy/setup.bash
source sim_ws/install/setup.bash
cd sim_ws
colcon build --symlink-install --packages-select hrc_control \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
cd ..
source sim_ws/install/setup.bash
source .venv/bin/activate
(cd policy && sha256sum -c SHA256SUMS)
ros2 launch hrc_control rl_policy.launch.py sim:=true viewer:=true \
  policy:=domain_randomized_aggressive
```

Use `policy:=initial` or `policy:=domain_randomized` for the other exports.
An absolute `policy_path:=...` overrides the initial preset. The GUI opens by
default and can load any of these presets or a custom ONNX file while disabled.
Each successful GUI load resets velocity to zero and requires explicit arming.
The launch starts unarmed; the simulation is fixed-base by
default. A zero speed asks for learned standing and does not disable torque.

The existing adapter samples `/joint_states` and `/policy/forward_command`, then
publishes four named targets on `/joint_commands` through the safety supervisor.
It uses zero target velocity and feedforward effort, default joint-space `kp=30`
N·m/rad and `kd=1` N·m·s/rad, and explicit supervisor arming. Feedback freshness,
command timeout, inference deadline, and history-gap checks remain active.

### Differences from the training plant

Nominal training used 2 ms physics, ten substeps per target, and
`tau = clip(30*(target-q) - dq, -10, 10)` N·m, without target slew filtering.
Current ROS defaults cap torque at **10 N·m**, slew targets at **15 rad/s**, and
ramp gains. Existing local YAML copies must set `limits.effort: 10.0` and
`limits.position_slew: 15.0` to adopt the current defaults. These settings change
the controller's response and remain configured in
[control.yaml](../sim_ws/src/hrc_control/config/control.yaml).

The current ROS [simulation model](../sim_ws/src/hrc_control/model/README.md) is
still the legacy **4.045104 kg / 40 mm-foot** model. The new actors were trained
on the 3.9 kg / 44.45 mm-foot model, with only feet/floor contacts enabled.
Thus the existing ROS simulator is an integration test, not an exact replay of
the training plant. Matching physical masses, feet, passive springs, zeros,
feedback units, gains, limits, and timing is necessary for a meaningful rollout
comparison. The policy runtime now uses the new actors and a 10 N·m default torque cap;
model XML and calibration retain their existing settings.

## Provenance and checks

`SHA256SUMS` covers the three ONNX files, three JSON contracts, and the wrapper.
The JSON `checkpoint_sha256` identifies the original `latest.pkl`; `model_sha256`
identifies the training model. Source exports passed JAX/ONNX parity, with errors
recorded in `validation_max_action_error`. Copy validation checks source byte
identity, checkpoint hashes, ONNX graphs, dense-network reconstruction, and
history/clock inference parity. The existing ROS policy tests cover all three
presets, reset, malformed models, and controller interruption behavior.

The RL [exporter](../../HRC_Quad_RL/experiments/mujoco-rl/export_onnx.py) and
[reference wrapper](../../HRC_Quad_RL/experiments/mujoco-rl/onnx_policy.py) are the
implementation references. Those sibling links are for provenance; runtime
inference is standalone. Software validation does not establish hardware walking
performance.
