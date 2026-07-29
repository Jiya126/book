# Chapter 13 — Behavior Trees and Planning

Companion code for Chapter 13. A complete "fetch" behavior expressed as a `py_trees`
behavior tree and ticked at a fixed rate from an rclpy node.

## Contents

| File | Purpose |
| --- | --- |
| `fetch_bt.py` | Builds and ticks the fetch tree: a top-level fallback of the main fetch sequence and a recovery fallback |

The tree is:

```
Fallback
├── Sequence: Search -> Detect -> Navigate -> PickUp -> Return
└── Fallback: WiderSearch -> ReturnToBase
```

Every leaf is non-blocking and returns `RUNNING` until its work finishes: `Search`
rotates and scans until a detection appears (`SUCCESS`) or its time budget expires
(`FAILURE`), `Detect` is a condition on the blackboard detection flag, and `Navigate`,
`PickUp`, and `Return` follow the same `RUNNING`-until-done pattern. Shared detection
state lives on a `py_trees` blackboard written by the node's `/detections` subscription.
All robot side effects sit behind the small `RobotHooks` adapter; the spin and Nav2
`NavigateToPose` calls are real, while the gripper pick is a clearly marked stub to wire
up to a real gripper action.

## Prerequisites

- ROS 2 (current LTS) with `navigation2`, `nav2_bringup`, and `nav2_msgs`.
- `vision_msgs` for the `Detection2DArray` detection interface.
- The Chapter 10 map and Chapter 11 Nav2 bringup (same stack as Chapter 12).
- A detection source publishing `vision_msgs/Detection2DArray` on `/detections`.

pip dependencies:

- `py_trees` (the behavior-tree library used here).
- `py_trees_ros` (optional) if you extend this to publish the tree for the
  `py-trees-tree-viewer` / `rqt_py_trees` visualizers.

Install with `pip install py_trees` (and `pip install py_trees_ros` if desired), or via
apt: `sudo apt install ros-<distro>-py-trees ros-<distro>-py-trees-ros`. The Nav2 and
message packages come from `sudo apt install ros-<distro>-navigation2 ros-<distro>-nav2-bringup ros-<distro>-vision-msgs`.

## Run the behavior

Bring up the simulation, localization, and Nav2 servers as in the Chapter 11 and
Chapter 12 READMEs, start a detection source on `/detections`, then:

```bash
python3 fetch_bt.py --ros-args -p use_sim_time:=true
```

## Compared to the Chapter 12 FSM

The Chapter 12 patrol-and-react FSM had to add explicit transitions for its recovery and
carry an extra `RESUME` state to remember the interrupted activity. Here the recovery
logic is a single self-contained branch of the top-level fallback, and because the tree
is re-ticked from the root every cycle, a failure in the main sequence pre-empts to
recovery automatically — no hand-wired transitions. `Navigate` is a reusable subtree that
appears verbatim in both the main branch and (as `ReturnToBase`) the recovery branch,
the modularity the FSM was missing.
