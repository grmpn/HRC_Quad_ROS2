# No-IMU policies for ROS 2

This directory contains the initial trained policy and its domain-randomized
fine-tune, copied from `HRC_Quad_RL` on 2026-12-02. Both control four hip position
targets from motor feedback and a forward/backward speed command. The ONNX files
contain the complete deterministic actor, learned weights, observation statistics,
and output mapping. Loading one with ONNX Runtime reconstructs the inference
network; training libraries and the critic are unnecessary for deployment.

For build, launch, speed commands and arming, see the short
[ROS 2 run guide](../docs/RL_POLICY.md). The installed node accepts either bundled
model or any compatible ONNX file through `policy_path`.

| File | Source under `HRC_Quad_RL/experiments/mujoco-rl/runs/` | Training transitions |
| --- | --- | --- |
| `initial.onnx` | `no-imu-forward-20261201/actor.onnx`, exported from `latest.pkl` | 15,052,800 |
| `domain_randomized.onnx` | `no-imu-dr-all-20261201/actor.onnx`, exported from `latest.pkl` | 30,105,600 total |

“Initial” means the trained no-IMU baseline before domain randomization. The
fine-tune added 15,052,800 transitions from that baseline. The two models have
identical interfaces and architecture, with different weights and statistics.

Each matching `.json` preserves the original export contract and checkpoint
SHA-256. `domain_randomized.json` also records the training randomization ranges.
The original `initial.json` predates that metadata field; its source run used
fixed physics. `onnx_policy.py` extends the RL workspace's NumPy / ONNX Runtime
history wrapper with tensor/contract/output validation and optional metadata for
custom models. Its history packing and inference mapping are unchanged.
`SHA256SUMS` covers both models, their contracts,
and that wrapper. All ONNX tensors are embedded; no external weight file is needed.

## Runtime interface and dependencies

The exports use ONNX opset **17**, IR version **10**, and float32 tensors.
The validated Python stack uses Python 3.12 and ONNX Runtime 1.24.1 on CPU.
`onnx==1.20.1` is needed only to inspect/extract/check the graph; runtime inference
needs NumPy and `onnxruntime`. ROS Python also needs the workspace's normal `rclpy`,
`sensor_msgs`, and `hrc_interfaces` packages.

Use the ROS workspace environment described in [Run an RL policy](../docs/RL_POLICY.md#prepare-the-workspace).
Install into the interpreter that will actually run the node:

```bash
cd ~/dev/HRC_Quad_ROS2
uv pip install --python .venv/bin/python -r sim_ws/src/hrc_control/requirements-rl.txt
# Optional: graph inspection and the reconstruction example below.
uv pip install --python .venv/bin/python 'onnx==1.20.1'
cd policy
sha256sum -c SHA256SUMS
```

| Tensor name | Shape | Meaning |
| --- | --- | --- |
| Input `observation` | `[batch, 65]` | Raw, unnormalized float32 history |
| Output `action` | `[batch, 4]` | Deterministic normalized actions in [-1, 1] |
| Output `hip_targets` | `[batch, 4]` | Absolute joint position targets in radians |

Use batch size 1 in the controller. The graph accepts dynamic batch sizes. Select
outputs by name. `hip_targets` already includes the 0.5 rad scale and joint-limit
clamp; send it as an absolute joint target without another scale or pose offset.

## Measurements, order, and history

Every four-element vector uses this order:

```text
Leg_1_Hip, Leg_2_Hip, Leg_3_Hip, Leg_4_Hip
```

Each 13-element frame is grouped by quantity, rather than interleaved by motor:

| Frame indices (zero based) | Values | Units |
| --- | --- | --- |
| 0–3 | q1, q2, q3, q4: measured output-side hip position | rad |
| 4–7 | dq1, dq2, dq3, dq4: measured output-side hip velocity | rad/s |
| 8–11 | tau1, tau2, tau3, tau4: measured applied motor torque | N·m |
| 12 | Desired forward speed | m/s |

Use measured torque feedback, not the requested target or feedforward torque.
Training used clipped actuator torque as idealized motor feedback. There are no
knee, IMU, base velocity, contact, previous-action, or gait-phase actor inputs.
The knees remain passive.

At each **20 ms / 50 Hz** policy tick, construct a fresh frame and flatten five
frames in row-major order, newest first:

```text
observation = [frame(t), frame(t-20ms), frame(t-40ms), frame(t-60ms), frame(t-80ms)]
offsets     = [0:13,     13:26,        26:39,        39:52,        52:65]
```

At startup/reset, repeat the first valid full frame five times. Subsequent ticks
shift the old frames back once and insert the new frame at the front. Preserve
the old command in each historical frame when the current command changes. The
graph itself is stateless; the host owns this history. Reset it after a controller
restart, model switch, simulation reset, or an interruption that invalidates the
20 ms sampling sequence. Do not fill history at the 250 Hz feedback rate.

Forward commands lie in **[-0.3, +0.3] m/s**. Positive means toward the robot's
nose (CAD -x); negative means reverse. The ROS node accepts this scalar on
`/policy/forward_command` (`std_msgs/msg/Float64`), with a 0.3 s receive timeout.
Lateral and yaw commands are unsupported by these actors. A zero speed command
asks the learned policy to stand; it does not disable motor torque.

The copied wrapper rejects malformed/nonfinite measurements and out-of-range
commands. Feedback freshness, duplicate/missing names, operator command timeout,
and controller lifecycle remain responsibilities of the ROS adapter.

## Exact network architecture

Both actors implement this float32 computation, using row vectors:

```text
h0 = (observation - mean) / std
h1 = ELU(h0 @ kernel_0 + bias_0)
h2 = ELU(h1 @ kernel_1 + bias_1)
h3 = ELU(h2 @ kernel_2 + bias_2)
action = tanh(h3 @ kernel_3 + bias_3)
hip_targets = min(max(action * action_scale, lower), upper)
```

ELU has alpha 1: `x` for `x >= 0`, otherwise `exp(x) - 1`. Normalization is
per input coordinate across all 65 entries. Use the saved standard deviation
directly: there is no additional square root, epsilon, input clipping, or online
statistics update in the exported graph. ONNX Runtime performs this normalization
internally, so supply raw SI measurements.

| Initializer | Shape | Purpose |
| --- | --- | --- |
| `mean`, `std` | `[65]` each | Frozen observation normalization |
| `kernel_0`, `bias_0` | `[65, 128]`, `[128]` | First dense layer + ELU |
| `kernel_1`, `bias_1` | `[128, 128]`, `[128]` | Second dense layer + ELU |
| `kernel_2`, `bias_2` | `[128, 128]`, `[128]` | Third dense layer + ELU |
| `kernel_3`, `bias_3` | `[128, 4]`, `[4]` | Action means + tanh |
| `action_scale` | scalar | 0.5 rad |
| `lower`, `upper` | `[4]` each | Absolute hip target limits |

The kernels are stored as `[input_features, output_features]`. For a framework
whose linear layer stores `[output_features, input_features]` (such as PyTorch),
transpose each kernel on import. Keep each model's weights and normalizer together.

```text
lower = [-1.57079637, -1.04719758, -1.57079637, -1.57079637]
upper = [ 1.04719758,  1.57079637,  1.04719758,  1.04719758]
```

These bounds are in radians; the action scale already restricts these exports
to approximately ±0.5 rad. There is no residual addition to measured position,
default pose, recurrent state, dropout, or batch normalization.

The training actor had eight outputs: four Gaussian means and four scale
parameters. The export retains only the mean columns and applies tanh for
deterministic inference. Do not add sampling or reconstruct the discarded scale
head to deploy these files. Training critics used 153 baseline / 221 randomized
inputs and three 256-wide ELU layers followed by one value output. Critic weights
and training-only state remain in the original pickle checkpoints, outside ONNX.

### Reconstruct and verify the dense network

Run this from `policy/` with the runtime environment active. It extracts the exact
weights/statistics from each ONNX and independently rebuilds the forward pass.
This also gives a reference for C++, Eigen, or another neural-network framework.

```python
import numpy as np
import onnx
from onnx import numpy_helper
import onnxruntime as ort

for path in ("initial.onnx", "domain_randomized.onnx"):
    model = onnx.load(path)
    onnx.checker.check_model(model, full_check=True)
    p = {t.name: numpy_helper.to_array(t) for t in model.graph.initializer}
    rng = np.random.default_rng(0)
    x = (p["mean"] + rng.normal(size=(64, 65)) * p["std"]).astype(np.float32)
    h = (x - p["mean"]) / p["std"]
    for i in range(3):
        h = h @ p[f"kernel_{i}"] + p[f"bias_{i}"]
        negative = h < 0
        h[negative] = np.expm1(h[negative])
    action = np.tanh(h @ p["kernel_3"] + p["bias_3"])
    targets = np.clip(action * p["action_scale"], p["lower"], p["upper"])
    options = ort.SessionOptions()
    options.intra_op_num_threads = 1
    session = ort.InferenceSession(path, sess_options=options,
                                   providers=["CPUExecutionProvider"])
    expected = session.run(["action", "hip_targets"], {"observation": x})
    for actual, reference in zip((action, targets), expected):
        np.testing.assert_allclose(actual, reference, atol=2e-5, rtol=2e-5)
    print(path, "reconstruction passed")
```

The tolerance permits normal float32 differences between matrix-multiply
implementations. Keep float32 as the baseline when checking another backend.

## Use the existing history wrapper

From `policy/`, this runnable example performs inference only:

```python
from onnx_policy import MotorPolicy

policy = MotorPolicy("domain_randomized.onnx")  # Or "initial.onnx".
policy.reset()
targets = policy(position=[0.0] * 4, velocity=[0.0] * 4,
                 torque=[0.0] * 4, forward=0.0)
print(targets)  # Synthetic inputs for an API check; not measured robot state.
```

Create the session once, outside the timer. In the ROS adapter, call `policy(...)`
once per 20 ms with fresh real feedback. The wrapper uses CPU inference with one
intra-operation thread and returns four joint-radian targets. It performs no ROS
publishing or motor communication. Its JSON-lines CLI also accepts `position`,
`velocity`, `torque`, `forward`, and optional `reset` fields on stdin.

For C++, create an ONNX Runtime CPU session once; keep a contiguous float32
`[1,65]` buffer; run input `observation` and output `hip_targets`; read four
float32 values before releasing the output tensor. Implement the same history
packing/reset logic on the host. No manual network construction is required
when using the ONNX Runtime C++ API.

## Connect to this ROS 2 workspace

`ros2 launch hrc_control rl_policy.launch.py` runs `rl_policy_node` as the
replacement command publisher in this chain. Existing commissioning launches
remain available separately. Follow [RL_POLICY.md](../docs/RL_POLICY.md) for the
complete operator sequence and custom-model interface.

```text
/joint_states -> policy node -> /joint_commands -> safety_node
                                                    |
                                          /joint_commands_safe
                                                    |
                                         sim_node or motor_driver_node
```

The adapter implements the following contract:

1. Subscribe to `sensor_msgs/msg/JointState` on `/joint_states`. Find each hip
   by `name` and reorder `position`, `velocity`, and `effort` into policy order.
   Simulation also publishes passive knees; exclude them. Check all four hips
   have finite position/velocity/effort values and fresh timestamps before use.
2. Sample that feedback and a bounded forward command at 50 Hz, using the
   backend's time domain (`use_sim_time` for a simulated clock). Preserve steady
   clock freshness/watchdogs when simulation time pauses. Discard a broken
   history after a timing gap instead of inventing backfilled measurements.
3. Publish `hrc_interfaces/msg/JointCommand` to `/joint_commands` using reliable,
   volatile, depth-one QoS (`hrc_control.common.COMMAND_QOS`). Supply the four
   ordered hip names, a fresh increasing header timestamp, and these arrays:

   | Field | Values for active policy control |
   | --- | --- |
   | `position` | Four `hip_targets` from the model |
   | `velocity` | `[0, 0, 0, 0]` |
   | `effort` | `[0, 0, 0, 0]` feedforward torque |
   | `kp` | `[30, 30, 30, 30]` N·m/rad |
   | `kd` | `[1, 1, 1, 1]` N·m·s/rad |
   | `enable` | `true` when requesting policy control |
   | `reset_fault` | `false` |

   `hrc_control.common.command()` constructs the message and timestamp. Explicit
   supervisor arming through `/controller/enable` remains required: a controller
   message alone does not arm the backend. Disabled messages must have zero
   velocity, effort, and gains. Fault reset belongs to the supervisor.
4. Replace the commissioning publisher in the launch. The supervisor checks
   that there is exactly one publisher on each control/backend topic. Continue
   through `/joint_commands`; the supervisor owns `/joint_commands_safe`.
5. `hrc_control/CMakeLists.txt` installs the executable, wrapper and policy
   artifacts. Bundled files resolve through the ament package index; an absolute
   `policy_path` overrides the `policy` selection. Model selection requires a
   restart. Optional embedded metadata is validated when present; a sidecar JSON
   and an `action` output are not required for custom models. Tensor checks and a
   dry inference reject incompatible graphs before the node publishes commands.

### Joint units and motor calibration

The ROS backend already exposes calibrated **joint-side SI units**. Feed those
values directly to the policy and return joint-side targets. Hardware motor IDs
are not the policy's array indices. The current mapping in
[`hardware.yaml`](../sim_ws/src/hrc_control/config/hardware.yaml) is:

| Joint | Motor ID | Direction | Rotor zero offset (rad) | Gear ratio |
| --- | --- | --- | --- | --- |
| Leg_1_Hip | 0 | +1 | 2.71 | 6.33 |
| Leg_2_Hip | 3 | -1 | 5.50 | 6.33 |
| Leg_3_Hip | 4 | -1 | 2.32 | 6.33 |
| Leg_4_Hip | 2 | -1 | 6.22 | 6.33 |

Treat the YAML as authoritative when calibration changes. The driver's
[`motor_math.hpp`](../sim_ws/src/hrc_motor_driver/include/hrc_motor_driver/motor_math.hpp)
implements, for direction `s`, ratio `r`, and rotor zero `o`:

```text
q_joint   = s * (q_rotor - o) / r
dq_joint  = s * dq_rotor / r
tau_joint = s * tau_rotor * r
q_rotor_target = o + s * r * q_joint_target
kp_rotor = kp_joint / r²; kd_rotor = kd_joint / r²
```

Those conversions belong in the backend. Applying them again in the policy
node would corrupt the input units, signs, and target angles. The motor zero
must match the model's URDF joint zero.

### Control differences that affect rollout reproduction

Training used a 2 ms physics step, ten substeps per policy action, and held each
position target for 20 ms. Nominal joint torque was
`clip(30*(target-q) - dq, -10, +10)` N·m, with no target slew filter. Domain
randomization varied the plant, noise, and delays during training; it does not
require injecting noise, random gains, or artificial delays in ROS inference.

The current [control configuration](../sim_ws/src/hrc_control/config/control.yaml)
caps effort at **5 N·m** and slews target positions at **2 rad/s** (at most
0.04 rad per 20 ms), with additional gain ramps. Those settings change the
closed-loop behavior relative to training. The hardware driver's predicted
torque-budget scaling also differs from MuJoCo's per-substep torque clamp.
Account for these differences when testing the policy through the ROS stack;
the supplied assets do not change the commissioned limits or gain settings.
See [limits and diagnostics](../docs/GUI_LAUNCH.md#limits-and-diagnostics) for
backend behavior and [RL PD gain configuration](../docs/RL_POLICY.md#configure-rl-pd-gains)
for the runtime gains. Commissioning's YAML export does not set the RL gains.

## Provenance and validation

The original exports passed JAX/ONNX parity: maximum action errors were
2.98e-7 (initial) and 4.17e-7 (randomized). Original native-rollout maximum target
errors were 3.73e-7 rad (initial, eight nominal cases) and 3.13e-7 rad (randomized,
136 nominal/randomized cases). These are recorded simulation/export results.
The handoff additionally checks byte identity, checkpoint hashes, ONNX graphs,
NumPy reconstruction, and history-wrapper inference/reset. It does not establish
ROS closed-loop or physical hardware performance.

Authoritative RL sources are
[`export_onnx.py`](../../HRC_Quad_RL/experiments/mujoco-rl/export_onnx.py),
[`onnx_policy.py`](../../HRC_Quad_RL/experiments/mujoco-rl/onnx_policy.py),
[`policy.py`](../../HRC_Quad_RL/experiments/mujoco-rl/policy.py), and the
[training README](../../HRC_Quad_RL/experiments/mujoco-rl/README.md).
The handoff uses RL source revision `b3d316b`. Those sibling links provide
provenance; runtime inference uses only the files in this directory and the
runtime dependencies above.

To regenerate an export, use the pinned RL environment and a **new** output path:

```bash
cd ~/dev/HRC_Quad_RL
.venv/bin/python experiments/mujoco-rl/export_onnx.py \
  experiments/mujoco-rl/runs/no-imu-dr-all-20261201/latest.pkl \
  --output /tmp/domain-randomized-reexport.onnx
```

For the baseline, substitute `no-imu-forward-20261201/latest.pkl` and another new
output filename. The exporter checks the source model hash, writes ONNX plus JSON,
and refuses existing outputs. Loading the preserved ONNX is sufficient to rebuild
the deployed actor; regenerating it needs the trusted original pickle, original
MJCF bytes, and the RL dependencies. The original checkpoints remain in the RL
workspace.
