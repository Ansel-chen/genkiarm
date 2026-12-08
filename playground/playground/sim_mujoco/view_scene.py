"""Open the GenkiArm MuJoCo scene in the interactive 3D viewer."""
import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import mujoco
import mujoco.viewer
import numpy as np

from objects import reset_one_object

HOME = np.deg2rad([50.86, 6.30, 59.10, 68.34, -15.13, 0.0])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--object', choices=('ball', 'usb', 'tape'), default='ball')
    args = parser.parse_args()
    model = mujoco.MjModel.from_xml_path(str(Path(__file__).with_name('genkiarm_scene.xml')))
    data = mujoco.MjData(model)
    reset_one_object(model, data, args.object)
    data.qpos[:5] = HOME[:5]
    data.qpos[5] = data.qpos[6] = 0.015
    data.ctrl[:5] = HOME[:5]
    data.ctrl[5] = data.ctrl[6] = 0.015
    mujoco.mj_forward(model, data)
    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running():
            mujoco.mj_step(model, data)
            viewer.sync()
            time.sleep(model.opt.timestep)


if __name__ == '__main__':
    main()
