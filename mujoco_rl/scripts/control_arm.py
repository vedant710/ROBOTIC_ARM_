import mujoco
from mjviser import Viewer
import numpy as np


model = mujoco.MjModel.from_xml_path("mujoco_rl/models/arm.xml")
data = mujoco.MjData(model)
goal = np.array([0.5, 0.4, 0.3, 0.5, 0.3, 0.4, 0.2])
time = 3.0


def step(model, data):
    mujoco.mj_step1(model, data)

    # smoothing target
    s = min(data.time / time, 1.0)
    q_des = goal * (10*s**3 - 15*s**4 + 6*s**5)
    v_des = goal * (30*s**2 - 60*s**3 + 30*s**4) / time

    # controller: correct position and speed errors
    acc = 100 * (q_des - data.qpos) + 20 * (v_des - data.qvel)
    torque = np.zeros(model.nv)
    mujoco.mj_mulM(model, data, torque, acc)   # mass x acceleration
    data.ctrl[:] = torque + data.qfrc_bias     # + gravity

    mujoco.mj_step2(model, data)

Viewer(model, data, step_fn = step).run()
