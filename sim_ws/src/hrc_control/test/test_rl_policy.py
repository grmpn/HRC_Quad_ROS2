"""Policy interface, history and controller stop/rearm checks without motor I/O."""
import json
from importlib.util import find_spec
import math
from types import SimpleNamespace

import numpy as np
import pytest

has_runtime = find_spec('onnxruntime') is not None
pytestmark = pytest.mark.skipif(not has_runtime, reason='Install requirements-rl.txt to test RL control')
if has_runtime:
    from onnx_policy import MotorPolicy
    from hrc_control.rl_policy import RLPolicyNode, policy_path
from hrc_control.core import NAMES
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String
import rclpy
from rclpy.parameter import Parameter


@pytest.mark.parametrize('selection', ['initial', 'domain_randomized', 'domain_randomized_aggressive'])
def test_bundled_history_matches_direct_graph(selection):
    policy = MotorPolicy(policy_path(selection, ''))
    frames = []
    phase = 0.0
    assert policy.history is None and policy.phase == 0.0
    for tick, forward in enumerate([0., .15] + [.3] * 75 + [-.15, .01, 0., -.3]):
        q = np.arange(4, dtype=np.float32) * 0.03 + (tick % 8) * 0.01
        dq, tau = q * 2, q * 3
        frame = np.concatenate((q, dq, tau, [forward])).astype(np.float32)
        frames = [frame] * 5 if not frames else [frame, *frames[:4]]
        targets = policy(q, dq, tau, forward)
        np.testing.assert_array_equal(policy.history, frames)
        observation = np.r_[np.asarray(frames).ravel(), np.sin(2 * np.pi * phase),
                            np.cos(2 * np.pi * phase)].astype(np.float32)[None]
        reference = policy.session.run(['hip_targets'], {'observation': observation})[0][0]
        np.testing.assert_array_equal(targets, reference)
        hz = min(0.7692809217511606 * (1 + abs(forward) / .3), 2.)
        phase = (phase + hz * .02) % 1 if abs(forward) > .01 else 0.
        assert policy.phase == pytest.approx(phase)
    policy.reset()
    assert policy.phase == 0.0
    policy(q, dq, tau, forward)
    np.testing.assert_array_equal(policy.history, np.tile(frame, (5, 1)))


def custom_model(path, *, input_width=65, output_width=4, dtype=None, metadata=None, value=0.1):
    """Build a different architecture with no action output or export sidecar."""
    onnx = pytest.importorskip('onnx', reason='Optional graph-generation validation')
    helper, tensor = onnx.helper, onnx.TensorProto
    dtype = dtype or tensor.FLOAT
    graph = helper.make_graph([
        helper.make_node('Constant', [], ['hip_targets'], value=helper.make_tensor(
            'targets', dtype, [1, output_width], [value] * output_width)),
    ], 'custom-policy', [helper.make_tensor_value_info('observation', tensor.FLOAT, [1, input_width])],
        [helper.make_tensor_value_info('hip_targets', dtype, [1, output_width])])
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid('', 17)], ir_version=10)
    if metadata is not None:
        helper.set_model_props(model, {'contract': json.dumps(metadata)})
    onnx.save(model, path)
    return path


def test_arbitrary_architecture_weights_path_and_optional_metadata(tmp_path):
    path = custom_model(tmp_path / 'different weights.onnx')
    assert policy_path('not-a-preset', str(path)) == path
    policy = MotorPolicy(path)
    np.testing.assert_allclose(policy([0] * 4, [0] * 4, [0] * 4, -0.3), [0.1] * 4)
    for bad in (math.nan, math.inf, 0.31):
        with pytest.raises(ValueError):
            policy([0] * 4, [0] * 4, [0] * 4, bad)
    with pytest.raises(ValueError, match='absolute'):
        policy_path('initial', 'relative.onnx')
    with pytest.raises(ValueError):
        policy_path('unknown', '')


@pytest.mark.parametrize('changes', [dict(input_width=64), dict(output_width=3),
    dict(dtype=11), dict(metadata={'history_order': 'oldest_first'}),
    dict(metadata={'joint_order': list(reversed(NAMES))}), dict(value=math.nan),
    dict(input_width=67), dict(metadata={'gait_task': 'true'}),
    dict(input_width=67, metadata={'gait_task': True}),
    dict(input_width=67, metadata={'gait_task': True,
         'actor_clock_fields': ['sin(2*pi*phase)', 'cos(2*pi*phase)'],
         'natural_hz': math.nan, 'gait_speed_scale': 1., 'gait_max_frequency': 2.})])
def test_reject_incompatible_custom_models(tmp_path, changes):
    with pytest.raises(ValueError):
        MotorPolicy(custom_model(tmp_path / 'bad.onnx', **changes))


@pytest.fixture
def node(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros'))
    monkeypatch.setenv('ROS_DOMAIN_ID', '176')
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    rclpy.init(args=[])
    controller = RLPolicyNode()
    clock = SimpleNamespace(wall=100.0, ns=100_000_000_000)
    monkeypatch.setattr('hrc_control.rl_policy.time.monotonic', lambda: clock.wall)
    monkeypatch.setattr(controller, 'get_clock', lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=clock.ns)))
    monkeypatch.setattr(controller, 'count_publishers', lambda _: 1)
    messages = []
    controller.pub = SimpleNamespace(publish=messages.append)
    controller.on_state(String(data='DISABLED'))
    controller.on_forward(Float64(data=0.1))

    def feedback(**overrides):
        # Reversed hips plus a passive knee; pack distinct measured values.
        values = dict(name=['Leg_4_Hip', 'Leg_1_Knee', 'Leg_3_Hip', 'Leg_2_Hip', 'Leg_1_Hip'],
                      position=[0.4, 9.0, 0.3, 0.2, 0.1], velocity=[0.8, 9.0, 0.6, 0.4, 0.2],
                      effort=[1.2, 9.0, 0.9, 0.6, 0.3])
        values.update(overrides)
        msg = JointState(**values)
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(clock.ns, 1_000_000_000)
        controller.on_feedback(msg)

    def advance(dt=0.02):
        clock.wall += dt
        clock.ns += round(dt * 1e9)
        feedback()

    feedback()
    yield controller, clock, messages, feedback, advance
    controller.destroy_node()
    rclpy.shutdown()


def test_ordering_explicit_arming_reset_and_startup_only_parameters(node):
    controller, clock, messages, feedback, advance = node
    controller.tick()
    assert messages[-1].enable and list(messages[-1].kp) == [0.0] * 4
    assert controller.policy.history is None
    controller.on_state(String(data='ARMED'))
    advance()
    controller.tick()
    msg = messages[-1]
    assert msg.enable and list(msg.joint_names) == NAMES
    assert list(msg.kp) == [30.0] * 4 and list(msg.kd) == [1.0] * 4
    assert not any(msg.velocity) and not any(msg.effort) and not msg.reset_fault
    np.testing.assert_allclose(controller.policy.history[0],
                               [0.1, 0.2, 0.3, 0.4, 0.2, 0.4, 0.6, 0.8, 0.3, 0.6, 0.9, 1.2, 0.1])
    assert not controller.set_parameters_atomically([Parameter('policy', value='initial')]).successful
    controller.on_state(String(data='DISABLED'))
    assert controller.policy.history is None
    assert controller.policy.phase == 0.0


@pytest.mark.parametrize('failure', ['timeout', 'invalid_command', 'duplicate_command',
    'duplicate_names', 'missing_effort', 'nonfinite', 'replay', 'no_new_sample',
    'loop_gap', 'clock_pause', 'inference', 'bad_targets'])
def test_failures_release_and_require_supervisor_disarm(node, failure):
    controller, clock, messages, feedback, advance = node
    controller.on_state(String(data='ARMED'))
    controller.tick()
    assert messages[-1].enable
    if failure == 'timeout':
        advance(0.31)
        controller.on_state(String(data='ARMED'))
    elif failure == 'invalid_command':
        controller.on_forward(Float64(data=math.nan))
    elif failure == 'duplicate_command':
        controller.count_publishers = lambda _: 2
    elif failure == 'duplicate_names':
        feedback(name=['Leg_1_Hip'] * 5)
    elif failure == 'missing_effort':
        feedback(effort=[])
    elif failure == 'nonfinite':
        feedback(position=[math.nan] * 5)
    elif failure == 'replay':
        feedback()
    elif failure == 'loop_gap':
        advance(0.08)
    elif failure == 'clock_pause':
        clock.wall += 0.08
        controller.watchdog()
    elif failure in ('inference', 'bad_targets'):
        class BrokenPolicy:
            def reset(self):
                pass

            def __call__(self, *args):
                if failure == 'inference':
                    raise RuntimeError('injected failure')
                return [99.0] * 4
        controller.policy = BrokenPolicy()
        advance()
    controller.tick()
    assert not messages[-1].enable
    assert not any((*messages[-1].kp, *messages[-1].kd, *messages[-1].effort))
    assert controller.blocked
    # Valid inputs alone cannot resume while the last supervisor state is ARMED.
    controller.count_publishers = lambda _: 1
    advance()
    controller.on_forward(Float64(data=0.0))
    controller.tick()
    assert not messages[-1].enable
    controller.on_state(String(data='FAULT: controller not requesting motion'))
    advance()
    controller.tick()
    assert messages[-1].enable and not any(messages[-1].kp)
    assert not controller.blocked


@pytest.mark.parametrize('selection', ['initial', 'domain_randomized', 'domain_randomized_aggressive'])
def test_policy_replacement_requires_rearm_and_resets_history(node, selection):
    controller, clock, messages, feedback, advance = node
    controller.policy(*controller.feedback, controller.forward)
    result = controller.set_parameters_atomically([
        Parameter('policy', value=selection), Parameter('policy_path', value='')])
    assert result.successful, result.reason
    assert controller.loaded_path == policy_path(selection, '')
    assert controller.policy.gait_task
    assert controller.policy.history is None and controller.policy.phase == 0.0
    assert controller.state == 'DISABLED'
    advance()
    controller.tick()
    assert messages[-1].enable and not any(messages[-1].kp)
    assert controller.policy.history is None


@pytest.mark.parametrize('state,age', [('ARMED', 0.0), ('FAULT: interrupted', 0.0),
                                       ('DISABLED', 1.0), ('', 0.0)])
def test_policy_replacement_rejects_without_fresh_disabled_state(node, state, age):
    controller, clock, *_ = node
    old, path = controller.policy, controller.loaded_path
    controller.state, controller.state_time = state, clock.wall - age
    result = controller.set_parameters_atomically([Parameter('policy', value='initial')])
    assert not result.successful and 'DISABLED' in result.reason
    assert controller.policy is old and controller.loaded_path == path
    assert controller.get_parameter('policy').value == 'domain_randomized'


def test_invalid_policy_update_preserves_loaded_actor_and_parameters(node, tmp_path):
    controller, *_ = node
    old, path = controller.policy, controller.loaded_path
    invalid = tmp_path / 'invalid.onnx'
    invalid.write_text('invalid graph')
    for values in ({'policy_path': str(invalid)}, {'policy': 'unknown'}, {'policy': 3},
                   {'policy': 'initial', 'kp': 4.0}):
        result = controller.set_parameters_atomically([Parameter(k, value=v) for k, v in values.items()])
        assert not result.successful
        assert controller.policy is old and controller.loaded_path == path
        assert controller.get_parameter('policy').value == 'domain_randomized'
        assert controller.get_parameter('policy_path').value == ''


def test_custom_policy_switch_and_disarm_releases_immediately(node, tmp_path):
    controller, clock, messages, feedback, advance = node
    path = custom_model(tmp_path / 'custom.onnx')
    result = controller.set_parameters_atomically([Parameter('policy_path', value=str(path))])
    assert result.successful, result.reason
    assert controller.loaded_path == path and not controller.policy.gait_task
    controller.on_state(String(data='ARMED'))
    advance()
    controller.tick()
    assert any(messages[-1].kp)
    requests = []
    controller.enable_client = SimpleNamespace(service_is_ready=lambda: True,
                                               call_async=lambda req: requests.append(req.data))
    controller.disarm()
    assert requests == [False] and controller.blocked
    assert not messages[-1].enable and not any(messages[-1].kp)
    advance()
    controller.tick()
    assert not messages[-1].enable
