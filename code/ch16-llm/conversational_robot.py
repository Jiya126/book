#!/usr/bin/env python3
"""Chapter 16 — the conversational robot orchestrator.

Ties the chapter together end to end: typed-text command intake, the LLM planner
(`llm_planner.py`), the deterministic guardrail (`guardrail.py`), and the grounded
skill library (`skills.py`). Each command is planned, the plan is validated and
safety-checked, and only an accepted plan is executed step by step with spoken
progress via the `say` skill. Execution halts on any skill failure, and the robot
asks a clarifying question — rather than guessing — whenever a command is
ungrounded, unsafe, or ambiguous. Runs end to end in mock mode with no API key and
no robot.

Usage:
    python3 conversational_robot.py
    python3 conversational_robot.py --command "check the kitchen for a cup and let me know"
    python3 conversational_robot.py --llm       # use a real model for planning
    python3 conversational_robot.py --no-mock   # drive the real skill stack
"""

from __future__ import annotations

import argparse

from guardrail import validate_plan
from llm_planner import Planner
from skills import SkillLibrary
from world_model import WorldModel, default_world


def _console_confirm() -> bool:
    """Ask the operator to confirm a flagged action from the terminal."""
    try:
        return input("  > ").strip().lower() in ("y", "yes")
    except EOFError:
        return False


def _describe_step(name: str, args: dict) -> str:
    if name == "navigate_to":
        return f"Heading to the {args['location']}."
    if name == "detect":
        return f"Looking for a {args['object']}."
    return "Working on it."


class ConversationalRobot:
    """Plan, verify, and execute one command at a time with spoken feedback."""

    def __init__(
        self,
        *,
        world: WorldModel,
        mock: bool = True,
        use_llm: bool = False,
        confirm=_console_confirm,
    ) -> None:
        self.world = world
        self.skills = SkillLibrary(mock=mock, world=world)
        self.planner = Planner(use_llm=use_llm)
        self.confirm = confirm

    def handle(self, command: str) -> bool:
        """Run the full plan -> guardrail -> execute loop for one command."""
        try:
            plan = self.planner.plan(command, self.world)
        except ValueError:
            self.skills.say("I could not form a valid plan for that.")
            return False

        decision = validate_plan(plan, self.world, self.skills)
        if decision.rejected:
            # Ask for clarification instead of acting on an unsafe/ungrounded plan.
            self.skills.say(decision.question or decision.reason)
            return False

        if decision.requires_confirmation and decision.question:
            self.skills.say(decision.question)
            if not self.confirm():
                self.skills.say("Understood, I will not proceed.")
                return False

        return self._execute(plan)

    def _execute(self, plan: list[dict]) -> bool:
        for step in plan:
            name, args = step["skill"], step.get("args", {})
            if name != "say":
                self.skills.say(_describe_step(name, args))

            result = self.skills.run(name, args)
            if not result.succeeded:
                self.skills.say(f"I hit a problem and stopped: {result.detail}")
                return False

            # Surface what a detection found so the user hears the answer.
            if name == "detect":
                self.skills.say(result.detail)
        return True


def _interactive(robot: ConversationalRobot) -> None:
    print("Conversational robot ready (mock). Type a command, or 'quit' to exit.")
    while True:
        try:
            command = input("you> ").strip()
        except EOFError:
            break
        if command.lower() in ("quit", "exit"):
            break
        if command:
            robot.handle(command)


def main() -> None:
    parser = argparse.ArgumentParser(description="Chapter 16 conversational robot")
    parser.add_argument("--command", help="run a single command and exit")
    parser.add_argument("--llm", action="store_true", help="plan with a real model")
    parser.add_argument(
        "--no-mock",
        dest="mock",
        action="store_false",
        help="drive the real skill stack instead of simulating",
    )
    parser.set_defaults(mock=True)
    args = parser.parse_args()

    world = default_world()
    robot = ConversationalRobot(world=world, mock=args.mock, use_llm=args.llm)

    try:
        if args.command:
            robot.handle(args.command)
        else:
            _interactive(robot)
    except KeyboardInterrupt:
        pass
    finally:
        print("\nShutting down.")


if __name__ == "__main__":
    main()
