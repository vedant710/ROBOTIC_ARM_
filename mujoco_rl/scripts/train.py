import sys
from stable_baselines3 import PPO
from stable_baselines3.common.env_checker import check_env
from stable_baselines3.common.env_util import make_vec_env
from mujoco_rl.envs.arm_env import ReachEnv

# steps from the command line, otherwise 500,000
steps = int(sys.argv[1]) if len(sys.argv) > 1 else 500_000

check_env(ReachEnv())
env = make_vec_env(ReachEnv, n_envs=8)   # 8 arms collecting experience

model = PPO("MlpPolicy", env, verbose=1)
model.learn(total_timesteps=steps)
model.save("mujoco_rl/checkpoints/reach_ppo")
print("saved")