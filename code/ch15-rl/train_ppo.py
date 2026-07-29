"""Train a PPO obstacle-avoidance policy — companion code for Chapter 15.

Trains PPO ("MlpPolicy") from stable-baselines3 on the ObstacleAvoidanceEnv and
saves the policy to obstacle_avoidance_ppo.zip. The default total_timesteps is
kept modest so the script finishes on a laptop for demonstration; a policy that
actually transfers needs millions of steps, hence the reliance on simulation.

Run:  python3 train_ppo.py [--timesteps 200000] [--model obstacle_avoidance_ppo]
Deps: gymnasium, stable-baselines3, numpy  (see ../requirements.txt)
"""

import argparse

from stable_baselines3 import PPO

from obstacle_env import ObstacleAvoidanceEnv


def main() -> None:
    parser = argparse.ArgumentParser(description="Train PPO for obstacle avoidance.")
    # A demonstration budget: real transfer-capable training needs millions.
    parser.add_argument("--timesteps", type=int, default=200_000)
    parser.add_argument("--model", default="obstacle_avoidance_ppo")
    args = parser.parse_args()

    env = ObstacleAvoidanceEnv()
    model = PPO("MlpPolicy", env, verbose=1, seed=0)
    model.learn(total_timesteps=args.timesteps)  # millions of steps for real use
    model.save(args.model)
    print(f"saved policy to {args.model}.zip")


if __name__ == "__main__":
    main()
