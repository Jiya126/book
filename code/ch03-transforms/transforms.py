"""Frame transforms in 2D — companion code for Chapter 3, "The Math You Actually Need".

Transforms a point between sensor, robot, and world frames using homogeneous
transformation matrices, visualizes the three frames with matplotlib, and
demonstrates that transform composition does not commute.

Run:  python transforms.py
Deps: numpy, matplotlib  (see ../requirements.txt)
"""

import numpy as np
import matplotlib.pyplot as plt


def transform_2d(theta, tx, ty):
    """Build a 3x3 homogeneous 2D transform: rotation by theta, then translation."""
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, -s, tx],
                     [s,  c, ty],
                     [0,  0,  1]])


def invert(T):
    """Closed-form inverse of a homogeneous transform (transpose the rotation)."""
    R = T[:2, :2]
    t = T[:2, 2]
    Ti = np.eye(3)
    Ti[:2, :2] = R.T
    Ti[:2, 2] = -R.T @ t
    return Ti


def draw_frame(ax, T, name, length=0.5):
    """Draw a frame as x (red) and y (green) axis arrows from a transform."""
    origin = T[:2, 2]
    x_axis = T[:2, 0] * length
    y_axis = T[:2, 1] * length
    ax.quiver(*origin, *x_axis, color="r", angles="xy",
              scale_units="xy", scale=1, width=0.006)
    ax.quiver(*origin, *y_axis, color="g", angles="xy",
              scale_units="xy", scale=1, width=0.006)
    ax.text(origin[0], origin[1] - 0.15, name, fontsize=9, ha="center")


def main():
    # Sensor mounted 0.2 m ahead of robot centre, rotated 90 degrees.
    T_robot_sensor = transform_2d(np.pi / 2, 0.2, 0.0)
    # Robot located at (1, 2) in the world, facing 45 degrees.
    T_world_robot = transform_2d(np.pi / 4, 1.0, 2.0)

    # A point detected 3 m in front of the sensor, in the sensor frame.
    p_sensor = np.array([3.0, 0.0, 1.0])  # trailing 1 => homogeneous coordinate

    p_robot = T_robot_sensor @ p_sensor
    T_world_sensor = T_world_robot @ T_robot_sensor
    p_world = T_world_sensor @ p_sensor

    print("point in sensor frame:", p_sensor[:2])
    print("point in robot frame: ", np.round(p_robot[:2], 3))
    print("point in world frame: ", np.round(p_world[:2], 3))

    # Order matters: composing the other way is a different (invalid) chain.
    wrong = T_robot_sensor @ T_world_robot
    print("\ncorrect T_world_sensor translation:", np.round(T_world_sensor[:2, 2], 3))
    print("reversed-order    translation:", np.round(wrong[:2, 2], 3),
          "(different — composition does not commute)")

    # Round-trip check: world -> sensor should recover the original point.
    recovered = invert(T_world_sensor) @ p_world
    assert np.allclose(recovered, p_sensor), "inverse transform failed"

    fig, ax = plt.subplots(figsize=(6, 6))
    draw_frame(ax, np.eye(3), "world")
    draw_frame(ax, T_world_robot, "robot")
    draw_frame(ax, T_world_sensor, "sensor")
    ax.plot(p_world[0], p_world[1], "ko", markersize=8)
    ax.text(p_world[0] + 0.1, p_world[1], "detected point", fontsize=9)
    ax.set_aspect("equal")
    ax.grid(True, alpha=0.3)
    ax.set_title("The same point, expressed in three frames")
    ax.set_xlabel("world x [m]")
    ax.set_ylabel("world y [m]")
    plt.tight_layout()
    plt.savefig("frames.png", dpi=120)
    print("\nsaved figure to frames.png")


if __name__ == "__main__":
    main()
