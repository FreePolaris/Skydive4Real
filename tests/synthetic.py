"""Synthetic camera rig for projection and browser tests. No station data."""
import numpy as np


CALIBRATION = {
    "date": "2000-01-01",
    "recording": "mock-session",
    "tcp_offset": [0, 0, .129, 0, 0, 0],
    "front": {
        "serial": "mock-front",
        # Face the table along +Y, with the optical Y axis pointing down.
        "matrix": np.array([[1, 0, 0, -.15], [0, 0, 1, -1.25],
                            [0, -1, 0, .45], [0, 0, 0, 1.]]),
    },
    "wrist": {"serial": "mock-wrist", "matrix": np.eye(4)},
}
