import mujoco
import gymnasium as gym 
import numpy as np

class ReachEnv(gym.Env):
    def __init__(self):
        self.model = mujoco.MjModel.from_xml_path("mujoco_rl/models/arm.xml")
        self.data = mujoco.MjData(self.model)

        self.action_space = gym.spaces.Box(-1, 1, shape=(7,), dtype=np.float32)
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, shape=(30,), dtype=np.float32)

    def _obs(self):
        tip = self.data.site("ee_site").xpos
        return np.concatenate([self.data.qpos, self.data.qvel,
                               self.q_des, tip, self.target,
                               self.target - tip]).astype(np.float32)

    def step(self, action):
        low = self.model.jnt_range[:, 0]
        high = self.model.jnt_range[:, 1]
        self.q_des = np.clip(self.q_des + 0.05 * action, low, high)

        for _ in range(25):
            mujoco.mj_step1(self.model, self.data)
            acc = 100 * (self.q_des - self.data.qpos) - 20 * self.data.qvel
            torque = np.zeros(self.model.nv)
            mujoco.mj_mulM(self.model, self.data, torque, acc)
            self.data.ctrl[:] = torque + self.data.qfrc_bias
            mujoco.mj_step2(self.model, self.data)

        self.steps += 1

        tip = self.data.site("ee_site").xpos
        dist = np.linalg.norm(tip - self.target)

        reward = -dist
        reward -= 0.01 * np.square(action).sum()
        if dist < 0.05:
            reward += 1.0

        return self._obs(), float(reward), False, self.steps >= 200, {"dist": dist}

    def _random_pose(self):
        temp = mujoco.MjData(self.model)
        while True:
            q = self.np_random.uniform(-1.2, 1.2, 7)
            temp.qpos[:] = q
            mujoco.mj_forward(self.model, temp)
            tip = temp.site("ee_site").xpos.copy()
            if tip[2] > 0.2:
                return q, tip

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        mujoco.mj_resetData(self.model, self.data)
        self.steps = 0

        #random start
        start_q, _ = self._random_pose()
        self.data.qpos[:] = start_q
        self.q_des = start_q.copy()

        #random target 
        _, self.target = self._random_pose()
        self.data.mocap_pos[0] = self.target

        mujoco.mj_forward(self.model, self.data)
        return self._obs(), {}

    