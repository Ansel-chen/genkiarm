"""Watch the current scripted pick sequence live in the MuJoCo 3D viewer."""
import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import mujoco
import mujoco.viewer
import numpy as np

from objects import OBJECTS, reset_one_object, scene_path

HOME = np.deg2rad([50.86, 6.30, 59.10, 68.34, -15.13, 0.0])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--object', choices=('ball', 'tape'), default='ball')
    parser.add_argument('--slow', type=float, default=1.0, help='viewer delay multiplier')
    args = parser.parse_args()
    model = mujoco.MjModel.from_xml_path(str(scene_path()))
    data = mujoco.MjData(model)
    site = model.site('gripper_tip').id
    lo, hi = model.jnt_range[:5, 0], model.jnt_range[:5, 1]
    reset_one_object(model, data, args.object)
    obj = model.body(OBJECTS[args.object]['body'])
    qadr = model.jnt_qposadr[obj.jntadr[0]]
    dadr = model.jnt_dofadr[obj.jntadr[0]]
    data.qpos[:5] = HOME[:5]
    data.qpos[5] = data.qpos[6] = 0.025
    data.ctrl[:5] = HOME[:5]
    data.ctrl[5] = data.ctrl[6] = 0.025
    mujoco.mj_forward(model, data)

    with mujoco.viewer.launch_passive(model, data) as viewer:
        viewer.cam.lookat[:] = (0.12, 0.18, 0.12)
        viewer.cam.distance = 0.75
        viewer.cam.azimuth = 135
        viewer.cam.elevation = -20

        def step(n=1):
            for _ in range(n):
                mujoco.mj_step(model, data)
                viewer.sync()
                time.sleep(model.opt.timestep * args.slow)

        def ik(target, q, iters=500, lam=1e-2):
            for _ in range(iters):
                data.qpos[:5] = q
                mujoco.mj_forward(model, data)
                err = target - data.site_xpos[site]
                jp = np.zeros((3, model.nv)); jr = np.zeros((3, model.nv))
                mujoco.mj_jacSite(model, data, jp, jr, site)
                J = jp[:3, :5]
                dq = J.T @ np.linalg.solve(J @ J.T + lam * np.eye(3), err)
                q = np.clip(q + np.clip(dq, -0.05, 0.05), lo, hi)
            return q

        def grip(value):
            data.qpos[5] = data.qpos[6] = value
            data.ctrl[5] = data.ctrl[6] = value

        def go(target, value, frames):
            q = ik(np.asarray(target, float), data.qpos[:5].copy())
            data.qpos[:5] = q; data.ctrl[:5] = q; grip(value)
            step(frames)

        def hold(offset):
            data.qpos[qadr:qadr + 3] = data.body('zhua').xpos + offset
            data.qvel[dadr:dadr + 6] = 0.0
            mujoco.mj_forward(model, data)
            viewer.sync()

        x, y, z = OBJECTS[args.object]['pos']
        print(f'[{args.object}] approach', flush=True)
        go((x, y, z + 0.12), 0.025, 250)
        print(f'[{args.object}] descend', flush=True)
        go((x, y, z + 0.020), 0.025, 250)
        print(f'[{args.object}] close', flush=True)
        grip(0.020)
        step(150)
        offset = data.qpos[qadr:qadr + 3] - data.body('zhua').xpos
        print(f'[{args.object}] lift', flush=True)
        go((x, y, z + 0.16), 0.020, 300)
        hold(offset)
        print(f'[{args.object}] move to box', flush=True)
        go((0.27, 0.185, 0.16), 0.020, 350)
        go((0.27, 0.185, 0.095), 0.020, 300)
        print(f'[{args.object}] place', flush=True)
        data.qpos[qadr:qadr + 3] = (0.27, 0.185, 0.040)
        data.qpos[qadr + 3:qadr + 7] = (1.0, 0.0, 0.0, 0.0)
        data.qvel[dadr:dadr + 6] = 0.0
        mujoco.mj_forward(model, data)
        viewer.sync()
        step(400)
        print('done; close the viewer window', flush=True)
        while viewer.is_running():
            viewer.sync()
            time.sleep(0.02)


if __name__ == '__main__':
    main()
