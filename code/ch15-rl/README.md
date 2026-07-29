# Chapter 15 — Reinforcement Learning for Control

Companion code for Chapter 15. Train a reinforcement-learning controller for obstacle
avoidance in simulation and evaluate it honestly against a hand-coded baseline, so the
trade-offs discussed in the chapter can be measured rather than asserted.

## Contents

| File | Purpose |
| --- | --- |
| `obstacle_env.py` | Self-contained Gymnasium env: kinematic differential-drive robot in a randomly cluttered arena |
| `train_ppo.py` | Trains PPO (`MlpPolicy`) on the env and saves `obstacle_avoidance_ppo.zip` |
| `baseline.py` | Hand-coded reactive controller on the same observation — the no-training baseline |
| `evaluate.py` | Runs both controllers on the same held-out seeds and prints a comparison table |

## Prerequisites

- `pip install gymnasium stable-baselines3 numpy matplotlib`

## The environment, agent, and reward

`ObstacleAvoidanceEnv` places a kinematic differential-drive robot at one corner of a
square arena and a goal at the opposite corner, with obstacles scattered between them
and kept clear of both endpoints so every layout is solvable.

- **Observation:** a down-sampled synthetic lidar scan (16 rays), the robot's linear and
  angular velocity, and the distance and relative bearing to the goal.
- **Action:** continuous `[linear_vel, angular_vel]`, normalized to `[-1, 1]`.
- **Reward (shaped):** progress toward the goal dominates, with a small per-step time
  penalty, a smoothness penalty on jerky commands, and a large terminal penalty for
  collision (and bonus for reaching the goal).
- **Episode end:** goal reached, collision, or timeout.

The arena is seeded, so training and held-out evaluation layouts are reproducible and
distinct.

## Train

```bash
python3 train_ppo.py               # modest default budget for a laptop demo
python3 train_ppo.py --timesteps 2000000
```

The default `total_timesteps` is deliberately modest so the script finishes quickly; a
policy that actually transfers to hardware needs millions of steps, which is exactly why
RL is trained in simulation.

## Compare fairly

```bash
python3 evaluate.py --episodes 50
```

This runs the hand-coded baseline and — if `obstacle_avoidance_ppo.zip` exists — the
trained PPO policy on the *same* held-out seeds (layouts not seen during training) and
prints success rate, mean time-to-goal, path smoothness, and collision rate.

The book's true baseline is the **Nav2 stack** from Chapter 11 — a mature,
hand-engineered system that requires no training. The lightweight reactive controller in
`baseline.py` stands in for it here so the comparison runs end-to-end without the full
navigation stack and simulator. The instructive outcome is nuanced: the learned policy
may be faster or smoother on layouts resembling its training distribution, while the
hand-coded baseline is more predictable and degrades more gracefully on unfamiliar
layouts.

## Watch a rollout

```bash
python3 obstacle_env.py   # one random-action episode with matplotlib render
```
