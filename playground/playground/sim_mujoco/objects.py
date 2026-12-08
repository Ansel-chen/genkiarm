"""Helpers for the single-object layout used by the simulation episodes."""
from pathlib import Path

import mujoco
import numpy as np

OBJECTS = {
    'ball': {'body': 'ball', 'pos': (0.040, 0.170, 0.021)},
    'usb': {'body': 'usb', 'pos': (0.130, 0.220, 0.005)},
    'tape': {'body': 'tape', 'pos': (0.075, 0.240, 0.010)},
}
PARK = (5.0, 5.0, -1.0)


def reset_one_object(model, data, active):
    """Put only ``active`` on the A4; park the other free bodies far away."""
    for name, item in OBJECTS.items():
        body = model.body(item['body'])
        joint = body.jntadr[0]
        qadr = model.jnt_qposadr[joint]
        dadr = model.jnt_dofadr[joint]
        pos = item['pos'] if name == active else PARK
        data.qpos[qadr:qadr + 3] = pos
        data.qpos[qadr + 3:qadr + 7] = (1.0, 0.0, 0.0, 0.0)
        data.qvel[dadr:dadr + 6] = 0.0
    mujoco.mj_forward(model, data)


def scene_path():
    return Path(__file__).with_name('genkiarm_scene.xml')
