"""Focused safety, commissioning and calibration contract checks, requiring no simulator or motors."""
import math
from types import SimpleNamespace

import pytest
from hrc_control.core import BackendGuard, FIELDS, Limits, NAMES
from hrc_control.commissioning import JOINT_DEFAULTS, targets, validate_settings
from hrc_control.calibration import replace_offsets, save_offsets, selected_indices
import yaml
import time
import rclpy
from rclpy.parameter import Parameter
from hrc_control.calibration import CalibrationNode
from hrc_control.commissioning import CommissioningNode


def cmd(**overrides):
    values = dict(joint_names=NAMES.copy(), position=[0.0] * 4, velocity=[0.0] * 4,
                  effort=[0.0] * 4, kp=[10.0] * 4, kd=[1.0] * 4, enable=True, reset_fault=False)
    values.update(overrides)
    return SimpleNamespace(**values)



@pytest.mark.parametrize('field,value', [('position', math.nan), ('velocity', math.inf),
    ('effort', 10.01), ('kp', -1), ('kd', 2.1), ('position', 2.0)])
def test_bad_commands_rejected(field, value):
    c = cmd()
    getattr(c, field)[2] = value
    assert Limits().command_error(c)


def test_names_and_disabled_semantics():
    assert Limits().command_error(cmd(joint_names=list(reversed(NAMES))))
    assert Limits().command_error(cmd(enable=False))
    assert Limits().command_error(cmd(enable=True, reset_fault=True))
    assert not Limits().command_error(cmd(enable=False, kp=[0.0] * 4, kd=[0.0] * 4))


def test_slew_from_measured_pose_and_zero_gains():
    limits = Limits()
    previous = {key: [-0.6, 0.6, -0.1, 0.1] if key == 'position' else [0.0] * 4 for key in FIELDS}
    next_values = limits.slew(previous, cmd(), 0.02)
    assert next_values['position'] == pytest.approx([-0.3, 0.3, 0.0, 0.0])
    assert next_values['kp'] == pytest.approx([0.6] * 4)
    assert next_values['kd'] == pytest.approx([0.08] * 4)


def test_backend_watchdog_latches_and_requires_explicit_reset():
    guard = BackendGuard(Limits())
    assert not guard.enabled(0)
    guard.receive(cmd(), 1)
    assert guard.enabled(1.1)
    assert not guard.enabled(1.151)
    guard.receive(cmd(), 1.16)
    assert not guard.enabled(1.16)
    disabled = cmd(enable=False, kp=[0.0] * 4, kd=[0.0] * 4)
    guard.receive(disabled, 1.17)
    assert guard.fault
    disabled.reset_fault = True
    guard.receive(disabled, 1.18, feedback_error='hot')
    assert guard.fault
    guard.receive(disabled, 1.19)
    assert not guard.fault and not guard.enabled(1.19)
    guard.receive(cmd(), 1.20)
    assert guard.enabled(1.20)


def test_replayed_command_cannot_reset_fault():
    guard = BackendGuard(Limits())
    guard.receive(cmd(), 1, stamp_error='replayed')
    assert not guard.enabled(1)
    reset = cmd(enable=False, reset_fault=True, kp=[0.0] * 4, kd=[0.0] * 4)
    guard.receive(reset, 1.1, stamp_error='replayed')
    assert guard.fault


def test_total_pd_torque_cap_and_zero_on_fault():
    guard = BackendGuard(Limits())
    guard.receive(cmd(kp=[30.0] * 4, effort=[4.0] * 4), 1)
    assert guard.torque([-1.0] * 4, [-2.0] * 4, 1) == [10.0] * 4
    assert guard.torque([1.0] * 4, [2.0] * 4, 1) == [-10.0] * 4
    assert not Limits().command_error(cmd(effort=[10.0, -10.0, 10.0, -10.0]))
    assert guard.torque([-1.0] * 4, [-2.0] * 4, 2) == [0.0] * 4


def test_feedback_rejects_faults_and_nonfinite():
    limits = Limits()
    assert limits.feedback_error([math.nan] * 4, [0] * 4, [0] * 4)
    assert limits.feedback_error([0] * 4, [13] * 4, [0] * 4)
    assert limits.feedback_error([0] * 4, [0] * 4, [11.01] * 4)
    assert not limits.feedback_error([0] * 4, [0] * 4, [0] * 4)


def settings(**changes):
    values = {'mode': 'idle', **{f'{name}.{key}': value for name in NAMES
                               for key, value in JOINT_DEFAULTS.items()}}
    values.update(changes)
    return values


def test_idle_selection_and_sinusoid():
    config = settings(**{'Leg_2_Hip.enabled': True, 'Leg_2_Hip.kp': 2.0, 'Leg_2_Hip.kd': 0.2,
                         'Leg_2_Hip.position': 0.1})
    assert all(v == 0 for vector in targets(config, [0] * 4).values() for v in vector)
    config['mode'] = 'position'
    values = targets(config, [0] * 4)
    assert values['position'] == [0, 0.1, 0, 0]
    assert values['kp'] == [0, 2, 0, 0]
    assert values['kd'] == [0, 0.2, 0, 0]
    config['mode'] = 'sinusoidal'
    values = targets(config, [0, math.pi / 2, 0, 0])
    assert values['position'] == pytest.approx([0, 0.15, 0, 0])
    assert values['velocity'] == pytest.approx([0] * 4, abs=1e-14)
    validate_settings(config, Limits())


@pytest.mark.parametrize('changes', [
    {'mode': 'typo'}, {'Leg_1_Hip.enabled': 'true'}, {'Leg_1_Hip.kp': math.nan},
    {'Leg_1_Hip.kp': 30.1}, {'Leg_1_Hip.kd': -0.1}, {'Leg_1_Hip.position': 2.0},
    {'Leg_1_Hip.amplitude': -1.0}, {'Leg_1_Hip.amplitude': 2.0},
    {'Leg_1_Hip.frequency': 0.0}, {'Leg_1_Hip.frequency': 10.0},
    {'Leg_1_Hip.frequency': 3.0}])
def test_reject_invalid_commissioning(changes):
    with pytest.raises(ValueError):
        validate_settings(settings(**{'mode': 'sinusoidal', **changes}), Limits())


def test_idle_and_deselection_release_without_gain_ramp_down():
    previous = dict(position=[0.2] * 4, velocity=[1.0] * 4, effort=[1.0] * 4,
                    kp=[10.0] * 4, kd=[1.0] * 4)
    desired = cmd(kp=[0, 10, 10, 10], kd=[0, 1, 1, 1], effort=[0, 1, 1, 1])
    values = Limits().slew(previous, desired, 0.02)
    assert all(values[key][0] == 0 for key in ('velocity', 'effort', 'kp', 'kd'))
    assert values['kp'][1:] == [10] * 3


def test_calibration_selection():
    assert selected_indices(['all']) == [0, 1, 2, 3]
    assert selected_indices(['2', 'Leg_4_Hip']) == [1, 3]
    for bad in ([], ['0'], ['1', '1'], ['all', '2'], ['Leg_1_Knee']):
        with pytest.raises(ValueError):
            selected_indices(bad)


@pytest.mark.parametrize('sequence', ['[2.71, 5.50, 2.32, 6.22] # zero\n',
                                    '\n      - 2.71\n      - 5.50\n      - 2.32\n      - 6.22\n'])
def test_calibration_save_preserves_mapping_and_detects_external_edit(tmp_path, sequence):
    original = ('# hardware\nmotor_driver_node:\n  ros__parameters:\n'
                '    encoder_offsets: ' + sequence + '    motor_ids: [0, 3, 4, 2]\n'
                '    directions: [1.0, -1.0, -1.0, -1.0]\n')
    path = tmp_path / 'hardware.yaml'
    path.write_text(original)
    updated = save_offsets(path, original, [2.71, 7.25, 2.32, 6.22])
    data = yaml.safe_load(updated)['motor_driver_node']['ros__parameters']
    assert data['encoder_offsets'] == [2.71, 7.25, 2.32, 6.22]
    assert data['motor_ids'] == [0, 3, 4, 2]
    assert data['directions'] == [1, -1, -1, -1]
    assert updated.startswith('# hardware\n')
    assert path.with_name('hardware.yaml.bak').read_text() == original
    with pytest.raises(ValueError, match='externally'):
        save_offsets(path, original, [0] * 4)
    assert path.read_text() == updated
    assert yaml.safe_load(replace_offsets(updated, [0] * 4))['motor_driver_node']['ros__parameters']['encoder_offsets'] == [0] * 4


@pytest.fixture
def ros_context(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros'))
    monkeypatch.setenv('ROS_DOMAIN_ID', '175')
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    rclpy.init(args=[])
    yield
    rclpy.shutdown()


def test_live_updates_are_atomic_and_setup_requires_disabled(ros_context):
    node = CommissioningNode()
    try:
        def update(**values):
            return node.set_parameters_atomically([Parameter(k, value=v) for k, v in values.items()])
        assert not update(mode='position').successful
        node.state, node.state_time = 'DISABLED', time.monotonic()
        assert update(**{'mode': 'position', 'Leg_1_Hip.enabled': True}).successful
        node.state = 'ARMED'
        assert not update(**{'Leg_2_Hip.enabled': True}).successful
        assert update(**{'Leg_1_Hip.kp': 2.0}).successful
        assert not update(**{'Leg_1_Hip.kp': 3.0, 'Leg_2_Hip.kd': 9.0}).successful
        assert node.settings['Leg_1_Hip.kp'] == node.get_parameter('Leg_1_Hip.kp').value == 2.0
        assert update(mode='idle').successful
        assert not update(**{'limits.kp': 99.0}).successful
        node.state, node.state_time = 'DISABLED', time.monotonic()
        assert update(mode='sinusoidal').successful
        node.state = 'ARMED'
        node.phases = [0.4] * 4
        # The GUI submits the whole form; unchanged setup must not restart a wave.
        assert update(**{**node.settings, 'Leg_1_Hip.kp': 4.0}).successful
        assert node.phases == [0.4] * 4
    finally:
        node.destroy_node()


def test_zero_capture_requires_fresh_stationary_feedback_and_preserves_other_zeros(tmp_path, ros_context):
    path = tmp_path / 'hardware.yaml'
    config = dict(ports=['unused'] * 4, motor_ids=[0, 3, 4, 2],
                  directions=[1.0, -1.0, -1.0, -1.0], gear_ratios=[6.33] * 4,
                  encoder_offsets=[2.71, 5.5, 2.32, 6.22])
    path.write_text(yaml.safe_dump({'motor_driver_node': {'ros__parameters': config}}))
    node = CalibrationNode(path)
    try:
        node.verify_driver = lambda: None  # Exercise capture without a motor driver.
        node.count_publishers = lambda _: 1
        with pytest.raises(ValueError, match='fresh'):
            node.zero([1])
        now = time.monotonic()
        for i in range(61):
            node.samples.append((now - 0.6 + i * 0.01, [3.0, 6.0, 2.0, 7.0], [0.0] * 4))
        node.zero([1, 3])
        assert node.offsets == [2.71, 6.0, 2.32, 7.0]
        assert yaml.safe_load(path.read_text())['motor_driver_node']['ros__parameters'] == config
        node.samples[-1][2][0] = 1.3  # Rotor rad/s; exceeds 0.2 joint rad/s at 6.33:1.
        with pytest.raises(ValueError, match='moving'):
            node.zero([0, 2])
        assert node.offsets == [2.71, 6.0, 2.32, 7.0]
        node.samples[-1][2][0] = 0.0
        node.zero([0, 1, 2, 3])
        assert node.offsets == [3.0, 6.0, 2.0, 7.0]
        node.samples.clear()
        node.samples.append((now - 1, [3.0, 6.0, 2.0, 7.0], [0.0] * 4))
        with pytest.raises(ValueError, match='fresh'):
            node.zero([0])
    finally:
        node.destroy_node()


def test_broadcast_off_releases_once_then_stops_and_resume_requires_disarm(ros_context):
    node = CommissioningNode()
    seen, requests = [], []
    node.pub = SimpleNamespace(publish=seen.append)
    node.enable_client = SimpleNamespace(service_is_ready=lambda: True,
                                         call_async=lambda request: requests.append(request.data))
    try:
        def update(**values):
            return node.set_parameters_atomically([Parameter(k, value=v) for k, v in values.items()])
        node.state, node.state_time = 'DISABLED', time.monotonic()
        assert update(**{'mode': 'position', 'Leg_1_Hip.enabled': True, 'Leg_1_Hip.kp': 2.0}).successful
        node.state = 'ARMED'
        node.tick()
        assert seen[-1].kp[0] == 2.0
        assert not update(broadcast_enabled='false').successful
        assert update(broadcast_enabled=False).successful
        assert requests == [False]
        assert all(v == 0 for key in FIELDS for v in getattr(seen[-1], key))
        count = len(seen)
        for _ in range(4):
            node.tick()
        assert len(seen) == count
        assert not update(broadcast_enabled=True).successful
        node.state, node.state_time = 'DISABLED', time.monotonic() - 1.0
        assert not update(broadcast_enabled=True).successful
        node.state, node.state_time = 'FAULT: stale command', time.monotonic()
        assert update(broadcast_enabled=True, mode='idle').successful
        node.tick()
        assert len(seen) == count + 1
        assert requests == [False]  # Resume never arms the supervisor.
        assert list(seen[-1].kp) == [0.0] * 4
    finally:
        node.destroy_node()


def test_calibration_velocity_threshold_and_adjustable_capture_guards(tmp_path, ros_context):
    path = tmp_path / 'hardware.yaml'
    config = dict(ports=['unused'] * 4, motor_ids=[0, 3, 4, 2], directions=[1.0] * 4,
                  gear_ratios=[6.33] * 4, encoder_offsets=[0.0] * 4)
    path.write_text(yaml.safe_dump({'motor_driver_node': {'ros__parameters': config}}))
    node = CalibrationNode(path)
    node.verify_driver = lambda: None
    node.count_publishers = lambda _: 1
    try:
        defaults = node.capture_settings.copy()
        assert defaults['velocity_threshold'] == 0.2
        for key, value in [('velocity_threshold', float('nan')), ('position_tolerance', 0.0),
                           ('hold_time', 0.1), ('hold_time', 10.1)]:
            with pytest.raises(ValueError):
                node.set_capture_settings({**defaults, key: value})
            assert node.capture_settings == defaults
        def samples(speed, drift=0.0, duration=0.7):
            node.samples.clear()
            now = time.monotonic()
            for i in range(71):
                node.samples.append((now - duration + duration * i / 70,
                                     [3.0 + 6.33 * drift * i / 70] * 4, [6.33 * speed] * 4))
        samples(0.19)
        node.zero([0])  # Former 0.02 threshold rejected noisy velocity on a stationary pose.
        node.save()
        node.offsets[0] = 99.0
        node.dirty = True
        node.revert()
        assert node.offsets == [3.0, 0.0, 0.0, 0.0] and not node.dirty
        for speed, drift, duration in [(0.201, 0.0, 0.7), (0.0, 0.01, 0.7), (0.0, 0.0, 0.3)]:
            samples(speed, drift, duration)
            with pytest.raises(ValueError):
                node.zero([1])
            assert node.offsets[1] == 0.0
        node.set_capture_settings({**defaults, 'velocity_threshold': 0.3})
        samples(0.25)
        node.zero([1])
        assert node.offsets[1] == 3.0
        with pytest.raises(ValueError, match='Select'):
            node.zero([])
    finally:
        node.destroy_node()
