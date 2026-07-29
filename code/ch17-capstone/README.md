# Chapter 17 — Capstone: A Complete Intelligent Robot

Companion code for the capstone. An intelligent assistant robot that accepts a typed or
spoken multi-step task, plans it with a language model, and executes it under a safety
guardrail — integrating perception, localization, navigation, behaviour-tree execution,
and language planning from across the book. The full loop runs in mock mode with no
hardware.

## Contents

| File | Purpose |
| --- | --- |
| `assistant_robot.py` | Integration orchestrator: world model + planner + guardrail + skills + a behaviour-tree-style sequential executor, running a multi-step task end to end |
| `capstone.launch.py` | Brings the stack up in loop order with the exact bringup commands for each layer |

## How it composes across chapters

The capstone reuses the Chapter 16 pipeline (`../ch16-llm/`) and layers it on the sensing
and navigation stack from earlier chapters:

- **Simulation** — `../ch06-sim-robot/` (world and robot)
- **Perception** — `../ch07-cv/` and `../ch08-detection/` (detections feed the world model)
- **Localization / SLAM** — `../ch10-slam/` (map and pose)
- **Navigation** — `../ch11-nav2/` (`navigate_to` sends Nav2 goals)
- **Decision-making** — `../ch13-bt/` (the sequential executor mirrors the behaviour-tree contract)
- **Language planning + guardrail** — `../ch16-llm/` (planner, guardrail, skills, world model)

`assistant_robot.py` imports the Chapter 16 modules directly and marks inline where Ch10
localization, Ch11 Nav2, and Ch08 detection hook into the real stack.

## Bring-up order (the book's five steps)

Bring each layer up and verify it before adding the next; `capstone.launch.py` documents
the exact commands and is commented in this order.

```bash
# Step 1: simulation (Chapter 6) — confirm teleoperation
ros2 launch ch06_sim_robot world.launch.py

# Step 2: localization against the Chapter 10 map — set the initial pose in RViz
ros2 launch nav2_bringup localization_launch.py \
  map:=$HOME/maps/my_world.yaml use_sim_time:=true

# Step 3: Nav2 navigation servers (Chapter 11)
ros2 launch nav2_bringup navigation_launch.py use_sim_time:=true

# Step 4: perception (Chapters 7 and 8) — detections feed the world model
python3 ../ch07-cv/perception_node.py

# Step 5: the assistant (Chapters 16 and 17)
ros2 launch capstone.launch.py mock:=false
```

## Run in mock mode (no hardware)

```bash
# Default task, full plan -> guardrail -> execute loop
python3 assistant_robot.py

# A specific task
python3 assistant_robot.py --command "check the kitchen for a cup and let me know"

# The whole assistant layer via the launch file
ros2 launch capstone.launch.py
```

Demonstrate graceful failure too: an ungrounded task (`go to the garage`) or a restricted
one (`go to the server room`) is refused with a clarifying question rather than executed.

## Evaluation

Assess the finished project against the rubric in the chapter project section
(@sec-capstone), which weights **integration** and **evaluation** most heavily. Run the
complete task many times across varied phrasings and initial positions and report task
success rate, failure modes, and safety-rejection behaviour — not a single demo.

## Dependencies

- Mock mode needs **no** extra pip packages.
- `openai` — optional; only for `--llm` planning (shared with `../ch16-llm/`).
- ROS 2 (current LTS) with `rclpy`, `navigation2`, `nav2_bringup`, and
  `nav2_simple_commander` for the real stack; installed with ROS 2 (Appendix A), not via
  pip.
