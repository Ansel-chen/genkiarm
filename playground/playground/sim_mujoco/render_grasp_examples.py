"""Render one scripted pick sequence for each of the three objects."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import mujoco
import numpy as np
from PIL import Image, ImageDraw

from objects import OBJECTS, reset_one_object, scene_path

HOME = np.deg2rad([50.86, 6.30, 59.10, 68.34, -15.13, 0.0])
STAGES = ('approach', 'descend', 'close', 'lift', 'place')


def run_one(name):
    model = mujoco.MjModel.from_xml_path(str(scene_path()))
    data = mujoco.MjData(model)
    site = model.site('gripper_tip').id
    lo, hi = model.jnt_range[:5, 0], model.jnt_range[:5, 1]
    reset_one_object(model, data, name)
    obj = model.body(OBJECTS[name]['body'])
    jnt = obj.jntadr[0]
    qadr = model.jnt_qposadr[jnt]
    dadr = model.jnt_dofadr[jnt]
    frames = []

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

    def frame():
        renderer = mujoco.Renderer(model, 360, 480)
        cam = mujoco.MjvCamera()
        cam.lookat[:] = (0.12, 0.18, 0.12)
        cam.distance = 0.75; cam.azimuth = 135; cam.elevation = -20
        renderer.update_scene(data, cam)
        frames.append(Image.fromarray(renderer.render()))

    q = HOME[:5].copy()
    data.qpos[:5] = q; data.ctrl[:5] = q; grip(0.015)
    mujoco.mj_forward(model, data)
    x, y, z = OBJECTS[name]['pos']
    go((x, y, z + 0.12), 0.015, 300); frame()          # approach
    go((x, y, z + 0.020), 0.015, 300); frame()         # descend
    grip(0.0)
    for _ in range(200): mujoco.mj_step(model, data)
    offset = data.qpos[qadr:qadr + 3] - data.body('zhua').xpos
    frame()                                             # close
    go((x, y, z + 0.16), 0.0, 350)
    hold(offset); frame()                               # lift
    go((0.27, 0.185, 0.16), 0.0, 400)
    go((0.27, 0.185, 0.095), 0.0, 350)
    data.qpos[qadr:qadr + 3] = (0.27, 0.185, 0.040)
    data.qpos[qadr + 3:qadr + 7] = (1.0, 0.0, 0.0, 0.0)
    data.qvel[dadr:dadr + 6] = 0.0
    mujoco.mj_forward(model, data)
    frame()                                             # place
    return frames


def main():
    rows = []
    for name in ('ball', 'tape'):
        frames = run_one(name)
        row = Image.new('RGB', (480 * 5, 360 + 34), 'white')
        for i, im in enumerate(frames):
            row.paste(im, (i * 480, 34))
            ImageDraw.Draw(row).text((i * 480 + 8, 8), STAGES[i], fill='black')
        ImageDraw.Draw(row).text((8, 18), name.upper(), fill='black')
        rows.append(row)
    sheet = Image.new('RGB', (480 * 5, (360 + 34) * len(rows)), 'white')
    for i, row in enumerate(rows):
        sheet.paste(row, (0, i * (360 + 34)))
    out = Path(__file__).with_name('renders') / 'grasp_examples.png'
    out.parent.mkdir(exist_ok=True)
    sheet.save(out)
    print(out)


if __name__ == '__main__':
    main()
