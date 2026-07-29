"""Obstacle-avoidance Gymnasium environment — companion code for Chapter 15.

A lightweight, self-contained 2D world in which a kinematic differential-drive
robot must reach a goal in a randomly cluttered arena without colliding. The
observation is a down-sampled synthetic lidar scan plus the robot's velocity and
the relative bearing to the goal; the action is a continuous linear and angular
velocity. The reward is the shaped function from the chapter: progress toward the
goal, a small time penalty, a smoothness penalty, and a dominant collision
penalty. Episodes end on reaching the goal, colliding, or timing out. The arena
layout is seeded, so held-out evaluation layouts are reproducible and distinct
from those seen in training.

Run:  imported by train_ppo.py, baseline.py, evaluate.py
      python3 obstacle_env.py   # random-action demo with matplotlib render
Deps: gymnasium, numpy, matplotlib  (see ../requirements.txt)
"""

from typing import Optional

import numpy as np
import gymnasium as gym
from gymnasium import spaces

ARENA_SIZE = 10.0          # square arena side length (m)
N_OBSTACLES = 8
OBSTACLE_RADIUS = 0.6
ROBOT_RADIUS = 0.3
GOAL_RADIUS = 0.5          # distance at which the goal counts as reached
N_LIDAR_RAYS = 16          # down-sampled scan returned in the observation
LIDAR_RANGE = 5.0          # maximum ray length (m)
MAX_LINEAR_VEL = 1.0       # m/s
MAX_ANGULAR_VEL = 2.0      # rad/s
DT = 0.1                   # control period (s)
MAX_STEPS = 300


class ObstacleAvoidanceEnv(gym.Env):
    """Kinematic differential-drive robot navigating a cluttered arena to a goal."""

    metadata = {"render_modes": ["human"], "render_fps": 10}

    def __init__(self, render_mode: Optional[str] = None) -> None:
        super().__init__()
        self.render_mode = render_mode

        # Action: [linear_vel, angular_vel], normalized to [-1, 1] and scaled.
        self.action_space = spaces.Box(
            low=np.array([-1.0, -1.0], dtype=np.float32),
            high=np.array([1.0, 1.0], dtype=np.float32),
        )
        # Observation: N lidar ranges (normalized), linear + angular vel, and the
        # goal's distance and relative bearing (sin, cos of the bearing angle).
        obs_dim = N_LIDAR_RAYS + 2 + 3
        self.observation_space = spaces.Box(
            low=-1.0, high=1.0, shape=(obs_dim,), dtype=np.float32
        )

        self.obstacles = np.zeros((N_OBSTACLES, 2))
        self.robot = np.zeros(2)
        self.heading = 0.0
        self.lin_vel = 0.0
        self.ang_vel = 0.0
        self.goal = np.zeros(2)
        self.prev_dist = 0.0
        self.prev_action = np.zeros(2)
        self.steps = 0

        self._fig = None
        self._ax = None

    def reset(self, *, seed: Optional[int] = None, options=None):
        super().reset(seed=seed)
        rng = self.np_random

        # Start bottom-left, goal top-right; obstacles scattered in between and
        # kept clear of both endpoints so the layout is always solvable.
        self.robot = np.array([1.0, 1.0])
        self.goal = np.array([ARENA_SIZE - 1.0, ARENA_SIZE - 1.0])
        self.heading = rng.uniform(-np.pi, np.pi)
        self.lin_vel = 0.0
        self.ang_vel = 0.0
        self.prev_action = np.zeros(2)
        self.steps = 0

        obstacles = []
        while len(obstacles) < N_OBSTACLES:
            candidate = rng.uniform(1.5, ARENA_SIZE - 1.5, size=2)
            if np.linalg.norm(candidate - self.robot) < 1.5:
                continue
            if np.linalg.norm(candidate - self.goal) < 1.5:
                continue
            obstacles.append(candidate)
        self.obstacles = np.array(obstacles)

        self.prev_dist = np.linalg.norm(self.goal - self.robot)
        return self._get_obs(), {}

    def _lidar_scan(self) -> np.ndarray:
        """Cast N rays around the robot and return the nearest obstacle/wall hit."""
        angles = self.heading + np.linspace(-np.pi, np.pi, N_LIDAR_RAYS,
                                            endpoint=False)
        ranges = np.full(N_LIDAR_RAYS, LIDAR_RANGE)
        step = 0.1
        for i, ang in enumerate(angles):
            direction = np.array([np.cos(ang), np.sin(ang)])
            for r in np.arange(step, LIDAR_RANGE, step):
                point = self.robot + r * direction
                if np.any(point < 0.0) or np.any(point > ARENA_SIZE):
                    ranges[i] = r
                    break
                if np.any(np.linalg.norm(self.obstacles - point, axis=1)
                          < OBSTACLE_RADIUS):
                    ranges[i] = r
                    break
        return ranges

    def _get_obs(self) -> np.ndarray:
        ranges = self._lidar_scan() / LIDAR_RANGE  # -> [0, 1]

        to_goal = self.goal - self.robot
        dist = np.linalg.norm(to_goal)
        bearing = np.arctan2(to_goal[1], to_goal[0]) - self.heading

        obs = np.concatenate([
            ranges * 2.0 - 1.0,                       # lidar in [-1, 1]
            [self.lin_vel / MAX_LINEAR_VEL],
            [self.ang_vel / MAX_ANGULAR_VEL],
            [np.clip(dist / (ARENA_SIZE * 1.5), 0, 1) * 2.0 - 1.0],
            [np.sin(bearing)],
            [np.cos(bearing)],
        ])
        return obs.astype(np.float32)

    def _min_obstacle_clearance(self) -> float:
        """Distance from the robot surface to the nearest obstacle or wall."""
        obstacle_gap = (np.min(np.linalg.norm(self.obstacles - self.robot, axis=1))
                        - OBSTACLE_RADIUS - ROBOT_RADIUS)
        wall_gap = min(self.robot.min(), ARENA_SIZE - self.robot.max()) - ROBOT_RADIUS
        return min(obstacle_gap, wall_gap)

    def step(self, action: np.ndarray):
        action = np.clip(action, -1.0, 1.0)
        self.lin_vel = float(action[0]) * MAX_LINEAR_VEL
        self.ang_vel = float(action[1]) * MAX_ANGULAR_VEL

        # Kinematic differential-drive integration.
        self.heading = (self.heading + self.ang_vel * DT + np.pi) % (2 * np.pi) - np.pi
        self.robot = self.robot + self.lin_vel * DT * np.array(
            [np.cos(self.heading), np.sin(self.heading)]
        )
        self.steps += 1

        dist = np.linalg.norm(self.goal - self.robot)
        clearance = self._min_obstacle_clearance()

        collided = clearance < 0.0
        reached = dist < GOAL_RADIUS
        timed_out = self.steps >= MAX_STEPS

        # Shaped reward: progress dominates, with small penalties for time and
        # jerky commands, and a large terminal penalty/bonus for collision/goal.
        progress = self.prev_dist - dist
        smoothness = np.linalg.norm(action - self.prev_action)
        reward = 2.0 * progress - 0.01 - 0.05 * smoothness
        if collided:
            reward -= 10.0
        if reached:
            reward += 10.0

        self.prev_dist = dist
        self.prev_action = action

        terminated = bool(collided or reached)
        truncated = bool(timed_out and not terminated)
        info = {"collided": collided, "reached": reached, "clearance": clearance}

        if self.render_mode == "human":
            self.render()

        return self._get_obs(), float(reward), terminated, truncated, info

    def render(self):
        import matplotlib.pyplot as plt

        if self._fig is None:
            self._fig, self._ax = plt.subplots(figsize=(6, 6))
            plt.ion()
            plt.show()
        ax = self._ax
        ax.clear()
        ax.set_xlim(0, ARENA_SIZE)
        ax.set_ylim(0, ARENA_SIZE)
        ax.set_aspect("equal")
        for ox, oy in self.obstacles:
            ax.add_patch(plt.Circle((ox, oy), OBSTACLE_RADIUS, color="0.4"))
        ax.add_patch(plt.Circle(tuple(self.goal), GOAL_RADIUS, color="g", alpha=0.4))
        ax.add_patch(plt.Circle(tuple(self.robot), ROBOT_RADIUS, color="b"))
        ax.plot([self.robot[0], self.robot[0] + 0.5 * np.cos(self.heading)],
                [self.robot[1], self.robot[1] + 0.5 * np.sin(self.heading)], "b-")
        ax.set_title("Obstacle-avoidance arena")
        self._fig.canvas.draw()
        self._fig.canvas.flush_events()

    def close(self):
        if self._fig is not None:
            import matplotlib.pyplot as plt
            plt.close(self._fig)
            self._fig = None


def _demo() -> None:
    """Run one episode with random actions and render it."""
    env = ObstacleAvoidanceEnv(render_mode="human")
    obs, _ = env.reset(seed=0)
    done = False
    while not done:
        obs, reward, terminated, truncated, info = env.step(env.action_space.sample())
        done = terminated or truncated
    print("episode finished:", info)
    env.close()


if __name__ == "__main__":
    _demo()
