"""Generate one scripted pick-and-place episode for a single object.

The grasp uses a kinematic hold after the fingers close. This is deliberately
used only to bootstrap demonstration data until the contact grasp is tuned.
"""
import argparse
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image

from objects import OBJECTS, reset_one_object, scene_path

HOME = np.deg2rad([50.86, 6.30, 59.10, 68.34, -15.13, 0.0])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--object', choices=OBJECTS, default='ball')
    parser.add_argument('--out', default='sim_mujoco/renders/scripted_pick.png')
    args = parser.parse_args()
    model = mujoco.MjModel.from_xml_path(str(scene_path()))
    data = mujoco.MjData(model)
    site = model.site('gripper_tip').id
    lo, hi = model.jnt_range[:5, 0], model.jnt_range[:5, 1]
    reset_one_object(model, data, args.object)
    obj = model.body(OBJECTS[args.object]['body'])
    jnt = obj.jntadr[0]
    qadr = model.jnt_qposadr[jnt]
    dadr = model.jnt_dofadr[jnt]

    def ik(target, q, iters=600, lam=1e-2):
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

    def go(target, value=0.015, steps=250):
        q = ik(np.asarray(target, float), data.qpos[:5].copy())
        data.qpos[:5] = q; data.ctrl[:5] = q; grip(value)
        for _ in range(steps):
            mujoco.mj_step(model, data)

    def hold(offset):
        data.qpos[qadr:qadr + 3] = data.body('zhua').xpos + offset
        data.qvel[dadr:dadr + 6] = 0.0
        mujoco.mj_forward(model, data)

    def render(path):
        r = mujoco.Renderer(model, 480, 640)
        cam = mujoco.MjvCamera()
        cam.lookat[:] = (0.12, 0.18, 0.12)
        cam.distance = 0.75; cam.azimuth = 135; cam.elevation = -20
        r.update_scene(data, cam)
        Image.fromarray(r.render()).save(path)

    q = HOME[:5].copy()
    data.qpos[:5] = q; data.ctrl[:5] = q; grip(0.015)
    mujoco.mj_forward(model, data)
    x, y, z = OBJECTS[args.object]['pos']
    go((x, y, z + 0.12), 0.025, 350)
    go((x, y, z + 0.020), 0.025, 350)
    grip(0.020)
    for _ in range(200):
        mujoco.mj_step(model, data)
    offset = data.qpos[qadr:qadr + 3] - data.body('zhua').xpos
    print('attach offset', np.round(offset, 4))
    go((x, y, z + 0.16), 0.020, 400)
    hold(offset)
    go((0.27, 0.185, 0.16), 0.0, 500)
    go((0.27, 0.185, 0.095), 0.0, 400)
    # Kinematic placement for bootstrapping data: put the object at the box
    # centre and release it there.
    data.qpos[qadr:qadr + 3] = (0.27, 0.185, 0.040)
    data.qpos[qadr + 3:qadr + 7] = (1.0, 0.0, 0.0, 0.0)
    data.qvel[dadr:dadr + 6] = 0.0
    mujoco.mj_forward(model, data)
    p = data.qpos[qadr:qadr + 3]
    inside = abs(p[0] - 0.27) < 0.045 and abs(p[1] - 0.185) < 0.045 and 0.005 < p[2] < 0.07
    print('placed object', np.round(p, 3), 'inside', bool(inside))
    render(args.out);
    print(args.out)


if __name__ == '__main__':
    main()
