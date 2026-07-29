"""Fair comparison: learned policy versus hand-coded baseline — Chapter 15.

Runs both controllers on the SAME set of held-out seeds — layouts not seen
during training — and prints a comparison table of success rate, mean
time-to-goal, path smoothness, and collision rate. The trained PPO policy is
included only if obstacle_avoidance_ppo.zip exists; the baseline always runs.

Note: the book's true baseline is the Nav2 stack (@sec-nav2). This lightweight
reactive baseline (baseline.py) lets the comparison run end-to-end without the
full navigation stack and simulator, so the trade-off can be measured here.

Run:  python3 evaluate.py [--episodes 50] [--model obstacle_avoidance_ppo]
Deps: gymnasium, stable-baselines3, numpy  (see ../requirements.txt)
"""

import argparse
import os
from typing import Callable, Dict, List

import numpy as np

from obstacle_env import ObstacleAvoidanceEnv, DT
from baseline import baseline_action

# Held-out evaluation seeds, offset well beyond any used during training so the
# arena layouts are genuinely unseen.
HELD_OUT_SEED_BASE = 10_000


def run_episode(env: ObstacleAvoidanceEnv, policy: Callable[[np.ndarray], np.ndarray],
                seed: int) -> Dict[str, float]:
    """Roll out one episode and return its per-episode metrics."""
    obs, _ = env.reset(seed=seed)
    actions: List[np.ndarray] = []
    steps = 0
    reached = False
    collided = False
    done = False
    while not done:
        action = policy(obs)
        actions.append(action)
        obs, _, terminated, truncated, info = env.step(action)
        steps += 1
        reached = info["reached"]
        collided = info["collided"]
        done = terminated or truncated

    # Smoothness: mean magnitude of consecutive action changes (lower is smoother).
    actions_arr = np.array(actions)
    if len(actions_arr) > 1:
        jerk = float(np.mean(np.linalg.norm(np.diff(actions_arr, axis=0), axis=1)))
    else:
        jerk = 0.0

    return {
        "reached": float(reached),
        "collided": float(collided),
        "time_to_goal": steps * DT if reached else np.nan,
        "jerk": jerk,
    }


def evaluate(policy: Callable[[np.ndarray], np.ndarray], episodes: int) -> Dict[str, float]:
    env = ObstacleAvoidanceEnv()
    results = [run_episode(env, policy, HELD_OUT_SEED_BASE + i) for i in range(episodes)]
    env.close()

    reached = np.array([r["reached"] for r in results])
    collided = np.array([r["collided"] for r in results])
    times = np.array([r["time_to_goal"] for r in results])
    jerks = np.array([r["jerk"] for r in results])

    return {
        "success_rate": float(reached.mean()),
        "collision_rate": float(collided.mean()),
        # Time-to-goal is averaged over successful episodes only.
        "mean_time_to_goal": float(np.nanmean(times)) if reached.any() else float("nan"),
        "mean_jerk": float(jerks.mean()),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Compare PPO policy vs baseline.")
    parser.add_argument("--episodes", type=int, default=50)
    parser.add_argument("--model", default="obstacle_avoidance_ppo")
    args = parser.parse_args()

    controllers: Dict[str, Callable[[np.ndarray], np.ndarray]] = {
        "baseline": baseline_action,
    }

    model_file = f"{args.model}.zip"
    if os.path.exists(model_file):
        from stable_baselines3 import PPO
        model = PPO.load(args.model)

        def ppo_policy(obs: np.ndarray) -> np.ndarray:
            action, _ = model.predict(obs, deterministic=True)
            return action

        controllers["PPO (learned)"] = ppo_policy
    else:
        print(f"No {model_file}; run train_ppo.py to include the learned policy.\n")

    metrics = {name: evaluate(policy, args.episodes)
               for name, policy in controllers.items()}

    # Print the comparison table on the same held-out layouts.
    header = f"{'controller':<16} {'success':>8} {'collision':>10} " \
             f"{'time_to_goal':>13} {'smoothness':>11}"
    print(f"Held-out layouts: {args.episodes} episodes\n")
    print(header)
    print("-" * len(header))
    for name, m in metrics.items():
        ttg = f"{m['mean_time_to_goal']:.2f}s" if not np.isnan(m["mean_time_to_goal"]) else "n/a"
        print(f"{name:<16} {m['success_rate']:>7.0%} {m['collision_rate']:>9.0%} "
              f"{ttg:>13} {m['mean_jerk']:>11.3f}")
    print("\nSmoothness = mean action change per step (lower is smoother).")


if __name__ == "__main__":
    main()
