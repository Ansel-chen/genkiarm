"""Render the GenkiArm A4 pick-and-place MuJoCo scene."""
import argparse
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image

HOME = np.deg2rad([10.36, 3.47, 53.77, 64.52, -11.48, 0.0])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--camera', default='front')
    parser.add_argument('--out', default='sim_mujoco/renders/front.png')
    parser.add_argument('--width', type=int, default=640)
    parser.add_argument('--height', type=int, default=480)
    args = parser.parse_args()
    model = mujoco.MjModel.from_xml_path(str(Path(__file__).with_name('genkiarm_scene.xml')))
    data = mujoco.MjData(model)
    data.qpos[:5] = HOME[:5]
    data.qpos[5] = 0.03
    data.ctrl[:5] = HOME[:5]
    data.ctrl[5] = 0.03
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
