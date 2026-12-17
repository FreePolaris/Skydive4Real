"""Convert the console's tool increments to smooth target positions, in simulation only."""
import numpy as np
from core.devices import HANDS, validate_step


def trajectory(kin, data, action, step, travel):
    validate_step(action, step)
    start = data.ctrl.copy()
    end = start.copy()
    if action in HANDS:
        end[6:] = travel if action == "open" else 0
        frames = 10
    else:
        current = data.qpos[:6].copy()
        goal = kin.step(current, 1 - float(data.qpos[6:8].mean()/travel), action, step)
        end[:6] = goal["q"]
        start[:6] = current
        frames = max(5, int(np.ceil(np.max(abs(end-start))/.022)))
    # Each control interval lasts 10 simulation steps (20 ms). Settle contacts
    # before reporting a result, especially when a released object is falling.
    for i in range(1, frames*2+1):
        t = i/(2*frames)
        yield start + (end-start)*(t*t*(3-2*t))
    for _ in range(36 if action == "open" else 18):
        yield end
