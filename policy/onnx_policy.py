"""Run the no-IMU actor on motor feedback without JAX, Brax, or MuJoCo."""

import argparse
import json
import sys

import numpy as np
import onnxruntime as ort


class MotorPolicy:
    """Maintain sensor history and return four output-side hip angle targets."""

    def __init__(self, path):
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        self.session = ort.InferenceSession(str(path), sess_options=options, providers=["CPUExecutionProvider"])
        self.contract = json.loads(self.session.get_modelmeta().custom_metadata_map["contract"])
        if not self.contract["no_imu"] or self.contract["frame_size"] != 13:
            raise ValueError("MotorPolicy requires a no-IMU forward/backward actor")
        self.history = None

    def reset(self):
        """Clear history; the next measurement fills every initial frame."""
        self.history = None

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
        return self.session.run(["hip_targets"], {"observation": self.history.reshape(1, -1)})[0][0]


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
