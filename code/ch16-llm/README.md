# Chapter 16 — Language and Robots: LLM & VLM Agents

Companion code for Chapter 16. A conversational robot that accepts a natural-language
command, plans with a language model, and executes a navigation-and-detection task under
a deterministic safety guardrail. The whole pipeline runs in mock mode with no API key
and no hardware.

## Architecture

The design follows the chapter's central pattern — **LLM-as-planner with a guardrail
between the model and the actuators**:

```
command (text) -> LLMPlanner -> JSON plan -> guardrail (validate + safety) -> skills
                     ^                                                          |
                     |                                world model (grounding) --+
```

The model is treated as an untrusted proposer. It returns a *plan*, never a motor
command, and no plan reaches a skill until the guardrail has confirmed that every skill
exists with correctly typed arguments, that every location and object is grounded in the
world model, and that the safety policy is satisfied.

## Contents

| File | Purpose |
| --- | --- |
| `skills.py` | Grounded skills `navigate_to`, `detect`, `say` with argument checks; `SKILL_SPECS` registry; mock and real modes |
| `world_model.py` | Publishes named locations, detected objects, and pose as JSON `std_msgs/String` on `/world_model` |
| `llm_planner.py` | Builds the prompt, calls a provider-agnostic LLM, falls back to a keyword mock planner, parses the JSON plan |
| `guardrail.py` | Validates a plan (skills, arg types, grounding, safety policy) and returns an accept/reject with a clarifying question |
| `conversational_robot.py` | Orchestrator: typed-text intake -> planner -> guardrail -> step-by-step execution with `say` feedback |

## Prerequisites

- Python 3.10+.
- Mock mode needs **no** extra dependencies.
- Real LLM planning (optional) needs `openai` and an `OPENAI_API_KEY`.
- Wiring to the real robot needs ROS 2 (current LTS) with `rclpy`, plus the Nav2 stack of
  Chapter 11 (`nav2_simple_commander`) and the detector of Chapter 8.

```bash
pip install openai   # optional, only for --llm planning
```

## Run in mock mode (no robot, no API key)

```bash
# One-shot command
python3 conversational_robot.py --command "check the kitchen for a cup and let me know"

# Interactive session
python3 conversational_robot.py

# Exercise the pieces on their own
python3 skills.py        # skill self-test
python3 guardrail.py     # accept/reject/confirm samples
python3 llm_planner.py   # mock-plan a sample command
```

Try an ungrounded command such as `go to the garage` or a restricted one such as
`go to the server room` and watch the robot refuse and ask a clarifying question rather
than act.

## Plan with a real model

```bash
export OPENAI_API_KEY=sk-...
python3 conversational_robot.py --llm --command "go to the office and look for a laptop"
```

`call_llm` in `llm_planner.py` isolates the provider; retarget it to another API without
touching the planner, guardrail, or skills.

## Wire to the real robot

Bring up the world model as a node and drive the real skill stack:

```bash
# Terminal 1: publish the world model (feed detections/pose from Ch08/Ch10 when wired)
python3 world_model.py

# Terminal 2: the Nav2 stack from Chapter 11 (see ../ch11-nav2/)
# Terminal 3: the orchestrator against real skills
python3 conversational_robot.py --no-mock
```

In `--no-mock` mode, `navigate_to` sends Nav2 goals via `nav2_simple_commander` and
`detect` reports the live detections carried in the world model. The guardrail runs
identically in both modes.

## Dependencies

- `openai` — optional; required only for `--llm` planning. Mock mode needs none.
- `rclpy` and the ROS 2 stack are installed with ROS 2 (see Appendix A), not via pip.
