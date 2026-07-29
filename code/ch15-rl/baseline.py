"""Hand-coded reactive obstacle-avoidance baseline — Chapter 15.

A no-training controller that acts on the same observation as the learned policy:
it reads the down-sampled lidar scan and relative goal bearing, steers toward the
goal when the way is clear, and turns away from the nearest obstacle when a ray
reports something close. This is the "program it if you can" baseline the learned
policy must beat to justify its training cost. The book's true baseline is the
Nav2 stack (@sec-nav2); this lightweight reactive controller lets the comparison
run without the full navigation stack and simulator.

Run:  imported by evaluate.py
Deps: numpy  (see ../requirements.txt)
"""

import numpy as np

from obstacle_env import N_LIDAR_RAYS

AVOID_THRESHOLD = 0.35  # normalized lidar range below which we treat a ray as blocked


def baseline_action(obs: np.ndarray) -> np.ndarray:
    """Map an observation to [linear_vel, angular_vel] in [-1, 1]."""
    # Unpack the observation layout defined in ObstacleAvoidanceEnv._get_obs.
    lidar = (obs[:N_LIDAR_RAYS] + 1.0) / 2.0  # back to [0, 1]
    bearing = np.arctan2(obs[-2], obs[-1])    # sin, cos -> angle to goal

    ray_angles = np.linspace(-np.pi, np.pi, N_LIDAR_RAYS, endpoint=False)
    nearest = lidar.min()

    if nearest < AVOID_THRESHOLD:
        # Obstacle close: steer away from the most-blocked direction and slow down.
        blocked_angle = ray_angles[np.argmin(lidar)]
        angular = -np.sign(blocked_angle) if blocked_angle != 0 else 1.0
        linear = 0.3
    else:
        # Clear ahead: head toward the goal, turning in proportion to the bearing.
        angular = np.clip(bearing / np.pi, -1.0, 1.0)
        linear = 1.0 - 0.5 * min(abs(bearing) / np.pi, 1.0)

    return np.array([linear, float(np.clip(angular, -1.0, 1.0))], dtype=np.float32)
