"""Render the GenkiArm A4 pick-and-place MuJoCo scene."""
import argparse
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))

import mujoco
import numpy as np
from PIL import Image

from objects import reset_one_object

HOME = np.deg2rad([50.86, 6.30, 59.10, 68.34, -15.13, 0.0])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--camera', default='front')
    parser.add_argument('--object', choices=('ball', 'usb', 'tape'), default='ball')
    parser.add_argument('--out', default='sim_mujoco/renders/front.png')
    parser.add_argument('--width', type=int, default=640)
    parser.add_argument('--height', type=int, default=480)
    args = parser.parse_args()
    model = mujoco.MjModel.from_xml_path(str(Path(__file__).with_name('genkiarm_scene.xml')))
    data = mujoco.MjData(model)
    reset_one_object(model, data, args.object)
    data.qpos[:5] = HOME[:5]
    data.qpos[5] = data.qpos[6] = 0.015
    data.ctrl[:5] = HOME[:5]
    data.ctrl[5] = data.ctrl[6] = 0.015
    mujoco.mj_forward(model, data)
    for _ in range(600):
        mujoco.mj_step(model, data)
    renderer = mujoco.Renderer(model, args.height, args.width)
    renderer.update_scene(data, camera=args.camera)
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(renderer.render()).save(out)
    print(out)


if __name__ == '__main__':
    main()
