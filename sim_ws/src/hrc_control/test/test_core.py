"""Focused safety and gait contract checks, requiring no simulator or motors."""
import math
from types import SimpleNamespace

import pytest
from hrc_control.core import BackendGuard, FIELDS, Gait, Limits, NAMES


def cmd(**overrides):
    values = dict(joint_names=NAMES.copy(), position=[0.0] * 4, velocity=[0.0] * 4,
                  effort=[0.0] * 4, kp=[10.0] * 4, kd=[1.0] * 4, enable=True, reset_fault=False)
    values.update(overrides)
    return SimpleNamespace(**values)


def test_direction_reversal_preserves_phase_and_targets():
    gait = Gait(1.5, [0.12] * 4, [0, math.pi, 0, math.pi], [0.0] * 4, [1, -1, 1, 1], Limits())
    original = gait.step(0, 0)[0]
    for _ in range(25):
        gait.step(1, 0.02)
    q = gait.step(0, 0)[0]
    assert gait.step(-1, 0)[0] == q
    assert gait.step(0, 5)[0] == q
    for _ in range(25):
        gait.step(-1, 0.02)
    assert gait.step(0, 0)[0] == pytest.approx(original, abs=1e-14)


@pytest.mark.parametrize('field,value', [('position', math.nan), ('velocity', math.inf),
    ('effort', 5.01), ('kp', -1), ('kd', 2.1), ('position', 2.0)])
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
    previous = {key: [-0.3] * 4 if key == 'position' else [0.0] * 4 for key in FIELDS}
    next_values = limits.slew(previous, cmd(), 0.02)
    assert next_values['position'] == pytest.approx([-0.26] * 4)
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
    assert guard.torque([-1.0] * 4, [-2.0] * 4, 1) == [5.0] * 4
    assert guard.torque([-1.0] * 4, [-2.0] * 4, 2) == [0.0] * 4


def test_feedback_rejects_faults_and_nonfinite():
    limits = Limits()
    assert limits.feedback_error([math.nan] * 4, [0] * 4, [0] * 4)
    assert limits.feedback_error([0] * 4, [13] * 4, [0] * 4)
    assert limits.feedback_error([0] * 4, [0] * 4, [6] * 4)
    assert not limits.feedback_error([0] * 4, [0] * 4, [0] * 4)


@pytest.mark.parametrize('frequency,amplitude', [(1.5, 2.0), (10, 0.12), (math.nan, 0.1)])
def test_gait_rejects_unreachable_waveforms(frequency, amplitude):
    with pytest.raises(ValueError):
        Gait(frequency, [amplitude] * 4, [0] * 4, [0] * 4, [1] * 4, Limits())
