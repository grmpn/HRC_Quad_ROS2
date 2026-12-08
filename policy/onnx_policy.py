"""Run the no-IMU actor on motor feedback without JAX, Brax, or MuJoCo."""

import argparse
import json
import sys

import numpy as np
import onnxruntime as ort


CONTRACT = {
    'no_imu': True, 'frame_size': 13, 'history': 5,
    'history_order': 'newest_first', 'control_dt': 0.02,
    'command_limits': [0.3, 0.0, 0.0],
    'joint_order': [f'Leg_{i}_Hip' for i in range(1, 5)],
    'frame_fields': ['hip_position_rad[4]', 'hip_velocity_rad_s[4]',
                     'hip_torque_Nm[4]', 'forward_command_m_s'],
}


def check_tensor(tensor, name, width):
    """Require float32 vectors with a fixed or dynamic batch dimension."""
    if (tensor.name != name or tensor.type != 'tensor(float)' or
            len(tensor.shape) != 2 or tensor.shape[1] != width or
            isinstance(tensor.shape[0], int) and tensor.shape[0] != 1):
        raise ValueError(f'{name} must be float32 [1 or dynamic batch, {width}]')


class MotorPolicy:
    """Maintain sensor history and return four output-side hip angle targets."""

    def __init__(self, path):
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        self.session = ort.InferenceSession(str(path), sess_options=options, providers=["CPUExecutionProvider"])
        inputs = self.session.get_inputs()
        if len(inputs) != 1:
            raise ValueError('Policy must have exactly one observation input')
        outputs = {value.name: value for value in self.session.get_outputs()}
        if 'hip_targets' not in outputs:
            raise ValueError('Policy must output hip_targets in absolute joint radians')
        check_tensor(outputs['hip_targets'], 'hip_targets', 4)
        metadata = json.loads(self.session.get_modelmeta().custom_metadata_map.get('contract', '{}'))
        if not isinstance(metadata, dict):
            raise ValueError('Policy contract must be a JSON object')
        for key, expected in CONTRACT.items():
            if key in metadata and metadata[key] != expected:
                raise ValueError(f'Incompatible policy contract: {key}')
        self.contract = {**CONTRACT, **metadata}
        self.gait_task = metadata.get('gait_task', False)
        if not isinstance(self.gait_task, bool):
            raise ValueError('gait_task must be a boolean')
        if self.gait_task:
            if metadata.get('actor_clock_fields') != ['sin(2*pi*phase)', 'cos(2*pi*phase)']:
                raise ValueError('Gait policy must declare sine/cosine clock fields')
            for key in ('natural_hz', 'gait_speed_scale', 'gait_max_frequency'):
                value = metadata.get(key)
                if (type(value) not in (int, float) or not np.isfinite(value) or
                        value < 0 or key != 'gait_speed_scale' and value == 0):
                    raise ValueError(f'Invalid gait clock parameter: {key}')
        check_tensor(inputs[0], 'observation', 67 if self.gait_task else 65)
        self.reset()
        # Exercise the graph before any ROS publishers or motor commands exist.
        self([0.0] * 4, [0.0] * 4, [0.0] * 4, 0.0)
        self.reset()

    def reset(self):
        """Clear history and phase; the next measurement fills every initial frame."""
        self.history = None
        self.phase = 0.

    def __call__(self, position, velocity, torque, forward):
        """Consume one fresh sample at the checkpoint's control period."""
        arrays = [np.asarray(value, dtype=np.float32) for value in (position, velocity, torque)]
        if any(value.shape != (4,) for value in arrays):
            raise ValueError("Position, velocity, and torque must each contain four hip measurements")
        frame = np.concatenate((*arrays, np.asarray([forward], dtype=np.float32)))
        if not np.isfinite(frame).all():
            raise ValueError("Motor feedback and command must be finite")
        if abs(forward) > self.contract["command_limits"][0]:
            raise ValueError("Forward command exceeds the trained range")
        if self.history is None:
            self.history = np.tile(frame, (self.contract["history"], 1))
        else:
            self.history[1:] = self.history[:-1].copy()
            self.history[0] = frame
        observation = self.history.reshape(-1)
        if self.gait_task:
            observation = np.r_[observation, np.sin(2 * np.pi * self.phase),
                                np.cos(2 * np.pi * self.phase)].astype(np.float32)
        result = self.session.run(["hip_targets"], {"observation": observation[None]})[0]
        if result.shape != (1, 4) or result.dtype != np.float32 or not np.isfinite(result).all():
            raise ValueError('Policy returned invalid hip_targets')
        if self.gait_task:
            frequency = min(self.contract['natural_hz'] * (1 + self.contract['gait_speed_scale']
                            * abs(forward) / self.contract['command_limits'][0]),
                            self.contract['gait_max_frequency'])
            self.phase = (self.phase + frequency * self.contract['control_dt']) % 1 if abs(forward) > .01 else 0.
        return result[0]


def main():
    """Read JSON lines containing position, velocity, torque, forward, and optional reset."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model")
    args = parser.parse_args()
    policy = MotorPolicy(args.model)
    for line in sys.stdin:
        sample = json.loads(line)
        if sample.pop("reset", False):
            policy.reset()
        targets = policy(**sample)
        print(json.dumps({"hip_targets_rad": targets.tolist()}), flush=True)


if __name__ == "__main__":
    main()
