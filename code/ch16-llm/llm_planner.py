#!/usr/bin/env python3
"""Chapter 16 — turn a natural-language command into a validated skill plan.

Builds a prompt that states the goal, lists the available skills with their
argument types, and includes the world context, and instructs the model to return
ONLY a JSON list of skill calls. The model is reached through a provider-agnostic
`call_llm` function; a keyword-matching MOCK planner (`mock_plan`) is the default
so the pipeline runs with no API key and no network. The model is treated as an
untrusted proposer: its output is parsed into a structured plan here and only
becomes action after passing the guardrail (`guardrail.py`).

Usage:
    python3 llm_planner.py                          # mock-plan a sample command
    OPENAI_API_KEY=... python3 llm_planner.py --llm # use a real model
"""

from __future__ import annotations

import json
import os
import sys

from skills import DETECTABLE_OBJECTS, SKILL_SPECS
from world_model import WorldModel, default_world

Plan = list[dict]

SYSTEM_PROMPT = (
    "You are the task planner for a mobile robot. You convert a user's command "
    "into a short ordered plan of skill calls. You never invent skills, "
    "locations, or objects; you use only what is provided."
)


def build_prompt(goal: str, specs: dict, world_context: dict) -> str:
    """Assemble the planner prompt from the goal, the skills, and the world."""
    lines = [
        "Convert the command into a plan the robot can execute.",
        'Return ONLY JSON of the form '
        '{"plan": [{"skill": <name>, "args": {<arg>: <value>}}, ...]}.',
        "Use only the skills listed below, and only locations and objects that "
        "appear in the world context. If the command cannot be grounded, return "
        'an empty plan: {"plan": []}.',
        "",
        "Skills:",
    ]
    for spec in specs.values():
        arglist = ", ".join(f"{a}: {t}" for a, t in spec.args.items())
        lines.append(f"- {spec.name}({arglist}) - {spec.summary}")
    lines += [
        "",
        "World context:",
        json.dumps(world_context, indent=2),
        "",
        f"Command: {goal}",
        "JSON plan:",
    ]
    return "\n".join(lines)


def call_llm(prompt: str, *, model: str = "gpt-4o-mini", temperature: float = 0.0) -> str:
    """Provider-agnostic single-shot completion.

    Uses the OpenAI client when `OPENAI_API_KEY` is set and the `openai` package
    is installed. Swap the body to target another provider without touching the
    rest of the planner. Raises if no key is configured so callers fall back to
    the mock planner.
    """
    if not os.environ.get("OPENAI_API_KEY"):
        raise RuntimeError("OPENAI_API_KEY is not set; falling back to the mock planner")
    from openai import OpenAI

    client = OpenAI()
    response = client.chat.completions.create(
        model=model,
        temperature=temperature,
        messages=[
            {"role": "system", "content": SYSTEM_PROMPT},
            {"role": "user", "content": prompt},
        ],
    )
    return response.choices[0].message.content or ""


def parse_plan(raw: str) -> Plan:
    """Extract the JSON plan from a model response, tolerating code fences."""
    text = raw.strip()
    if text.startswith("```"):
        text = text[3:]
        if text[:4].lower() == "json":
            text = text[4:]
        text = text.rsplit("```", 1)[0]
    data = json.loads(text)
    plan = data.get("plan", []) if isinstance(data, dict) else data
    if not isinstance(plan, list):
        raise ValueError("plan is not a list")
    return plan


def mock_plan(goal: str, world: WorldModel) -> Plan:
    """A deterministic keyword planner used when no model is available.

    It matches the goal text against known locations and detectable objects to
    assemble a navigate -> detect -> report plan. It intentionally does not try to
    resolve ambiguity or ground unknown entities; the guardrail handles those.
    """
    text = goal.lower()
    plan: Plan = []

    for name in world.location_names():
        if name in text or name.replace("_", " ") in text:
            plan.append({"skill": "navigate_to", "args": {"location": name}})
            break

    for obj in sorted(DETECTABLE_OBJECTS):
        if obj in text:
            plan.append({"skill": "detect", "args": {"object": obj}})
            break

    if any(phrase in text for phrase in ("let me know", "tell me", "report", "say")):
        plan.append({"skill": "say", "args": {"message": "Task complete."}})

    if not plan:
        plan.append(
            {"skill": "say", "args": {"message": "I did not understand that command."}}
        )
    return plan


class Planner:
    """Produce a structured plan from a command, via a model or the mock planner."""

    def __init__(self, *, use_llm: bool = False, model: str = "gpt-4o-mini", llm=None) -> None:
        self.use_llm = use_llm
        self.model = model
        self._llm = llm  # optional injected completion function, for testing

    def plan(self, goal: str, world: WorldModel) -> Plan:
        if not self.use_llm:
            return mock_plan(goal, world)
        prompt = build_prompt(goal, SKILL_SPECS, world.describe())
        complete = self._llm or (lambda p: call_llm(p, model=self.model))
        try:
            return parse_plan(complete(prompt))
        except Exception as exc:  # malformed output is a planning failure, not a crash
            raise ValueError(f"could not parse a plan from the model: {exc}") from exc


try:
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String

    class LLMPlannerNode(Node):
        """Subscribes to text `command`s, plans, and publishes JSON on `/plan`.

        Keeps the latest world model from `/world_model` so plans are grounded in
        the robot's current context. The model stays outside the real-time loop:
        planning happens only when a command arrives.
        """

        def __init__(self) -> None:
            super().__init__("llm_planner")
            self.declare_parameter("use_llm", False)
            self.planner = Planner(use_llm=bool(self.get_parameter("use_llm").value))
            self.world = default_world()

            self.create_subscription(String, "world_model", self.on_world, 10)
            self.create_subscription(String, "command", self.on_command, 10)
            self.plan_pub = self.create_publisher(String, "plan", 10)
            self.get_logger().info("llm_planner ready; waiting for commands")

        def on_world(self, msg: String) -> None:
            self.world = WorldModel.from_json(msg.data)

        def on_command(self, msg: String) -> None:
            try:
                plan = self.planner.plan(msg.data, self.world)
            except ValueError as exc:
                self.get_logger().warn(str(exc))
                plan = []
            self.get_logger().info(f"planned {len(plan)} step(s) for: {msg.data!r}")
            self.plan_pub.publish(String(data=json.dumps({"plan": plan})))

    def _run_node() -> None:
        rclpy.init()
        node = LLMPlannerNode()
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()
            rclpy.shutdown()

except ImportError:

    def _run_node() -> None:  # type: ignore[misc]
        raise SystemExit("rclpy is not available; run without --node for the mock demo.")


def main() -> None:
    if "--node" in sys.argv:
        _run_node()
        return
    use_llm = "--llm" in sys.argv
    world = default_world()
    command = "check the kitchen for a cup and let me know"
    planner = Planner(use_llm=use_llm)
    try:
        plan = planner.plan(command, world)
    except ValueError as exc:
        print(exc)
        plan = mock_plan(command, world)
    print(f"Command: {command}")
    print(json.dumps({"plan": plan}, indent=2))


if __name__ == "__main__":
    main()
