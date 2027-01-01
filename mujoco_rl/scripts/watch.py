import time
import viser
from mjviser import ViserMujocoScene
from stable_baselines3 import PPO
from mujoco_rl.envs.arm_env import ReachEnv

env = ReachEnv()
policy = PPO.load("mujoco_rl/checkpoints/reach_ppo")

server = viser.ViserServer()
scene = ViserMujocoScene(server, env.model, num_envs=1)

obs, _ = env.reset()
while True:
    action, _ = policy.predict(obs, deterministic=True)
    obs, reward, terminated, truncated, info = env.step(action)
    scene.update_from_mjdata(env.data)
    time.sleep(0.05)   # play at real speed
    if truncated:
        print("final distance (m):", round(float(info["dist"]), 3))
        obs, _ = env.reset()