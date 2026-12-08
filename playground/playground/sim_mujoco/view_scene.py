"""Open the GenkiArm MuJoCo scene in the interactive 3D viewer."""
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

HOME = np.deg2rad([50.86, 6.30, 59.10, 68.34, -15.13, 0.0])


def main():
    model = mujoco.MjModel.from_xml_path(str(Path(__file__).with_name('genkiarm_scene.xml')))
    data = mujoco.MjData(model)
    data.qpos[:5] = HOME[:5]
    data.qpos[5] = 0.03
    data.ctrl[:5] = HOME[:5]
    data.ctrl[5] = 0.03
    mujoco.mj_forward(model, data)
    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running():
            mujoco.mj_step(model, data)
            viewer.sync()
            time.sleep(model.opt.timestep)


if __name__ == '__main__':
    main()
