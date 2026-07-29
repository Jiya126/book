#!/usr/bin/env python3
"""Chapter 17 — the intelligent assistant robot (integration).

The capstone orchestrator. It reuses the Chapter 16 conversational pattern
(see code/ch16-llm/) — world model, LLM planner, deterministic guardrail, and
grounded skill library — and drives it with a behaviour-tree-style sequential
executor with recovery, turning a single typed or spoken multi-step task such as
"check the kitchen for a cup and let me know" into validated, safely executed
behaviour. Mock mode runs the entire sense-think-act loop with no hardware; the
wiring points for Chapter 10 localization, Chapter 11 Nav2, and Chapter 8
detection are marked inline.

Usage:
    python3 assistant_robot.py
    python3 assistant_robot.py --command "check the kitchen for a cup and let me know"
    python3 assistant_robot.py --llm       # plan with a real model
    python3 assistant_robot.py --no-mock   # drive the real stack
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

# Reuse the Chapter 16 building blocks rather than duplicating them.
CH16 = Path(__file__).resolve().parent.parent / "ch16-llm"
if str(CH16) not in sys.path:
    sys.path.insert(0, str(CH16))

from guardrail import validate_plan  # noqa: E402
from llm_planner import Planner  # noqa: E402
from skills import SkillLibrary, SkillResult  # noqa: E402
from world_model import WorldModel, default_world  # noqa: E402

DEFAULT_TASK = "check the kitchen for a cup and let me know"


def _console_confirm() -> bool:
    try:
        return input("  > ").strip().lower() in ("y", "yes")
    except EOFError:
        return False


class SequentialExecutor:
    """A minimal behaviour-tree-style sequence with recovery.

    Runs plan steps in order (a sequence node), halting on the first failure and
    invoking a recovery report before returning. Chapter 13 develops the full
    behaviour-tree formulation with `py_trees`; this keeps the same
    execute-and-recover contract without the dependency so the capstone loop is
    self-contained.
    """

    def __init__(self, skills: SkillLibrary, feedback) -> None:
        self.skills = skills
        self.feedback = feedback  # callable(str) used for spoken progress

    def run(self, plan: list[dict]) -> bool:
        for step in plan:
            name, args = step["skill"], step.get("args", {})
            if name != "say":
                self.feedback(self._describe(name, args))

            result = self.skills.run(name, args)
            if not result.succeeded:
                # Recovery branch: report the failure and stop the sequence.
                self.feedback(f"I could not complete that step and stopped: {result.detail}")
                return False

            if name == "detect":
                self.feedback(result.detail)
        return True

    @staticmethod
    def _describe(name: str, args: dict) -> str:
        if name == "navigate_to":
            return f"Navigating to the {args['location']}."
        if name == "detect":
            return f"Checking for a {args['object']}."
        return "Working on it."


class AssistantRobot:
    """Sense-think-act integration: world model, planner, guardrail, executor."""

    def __init__(
        self,
        *,
        world: WorldModel,
        mock: bool = True,
        use_llm: bool = False,
        confirm=_console_confirm,
    ) -> None:
        # SENSE: the world model is fed by localization (Ch10) and detection (Ch08).
        self.world = world
        # ACT: skills wrap Nav2 (Ch11), the detector (Ch08), and speech.
        self.skills = SkillLibrary(mock=mock, world=world)
        # THINK: the language planner from Chapter 16.
        self.planner = Planner(use_llm=use_llm)
        self.executor = SequentialExecutor(self.skills, self._say)
        self.confirm = confirm

    def _say(self, message: str) -> SkillResult:
        return self.skills.run("say", {"message": message})

    def run_task(self, command: str) -> bool:
        """Plan, verify against the guardrail, then execute the multi-step task."""
        # THINK: propose a plan (model stays outside the real-time loop).
        try:
            plan = self.planner.plan(command, self.world)
        except ValueError:
            self._say("I could not form a valid plan for that.")
            return False

        # VERIFY: no plan reaches an actuator without passing the guardrail.
        decision = validate_plan(plan, self.world, self.skills)
        if decision.rejected:
            self._say(decision.question or decision.reason)
            return False
        if decision.requires_confirmation and decision.question:
            self._say(decision.question)
            if not self.confirm():
                self._say("Understood, I will not proceed.")
                return False

        # ACT: the behaviour-tree executor drives the grounded skills.
        return self.executor.run(plan)


def main() -> None:
    parser = argparse.ArgumentParser(description="Chapter 17 capstone assistant robot")
    parser.add_argument("--command", default=DEFAULT_TASK, help="the task to run")
    parser.add_argument("--llm", action="store_true", help="plan with a real model")
    parser.add_argument(
        "--no-mock",
        dest="mock",
        action="store_false",
        help="drive the real stack instead of simulating",
    )
    parser.set_defaults(mock=True)
    args = parser.parse_args()

    world = default_world()
    robot = AssistantRobot(world=world, mock=args.mock, use_llm=args.llm)

    try:
        print(f"Task: {args.command}\n")
        succeeded = robot.run_task(args.command)
        print(f"\nTask {'succeeded' if succeeded else 'did not complete'}.")
    except KeyboardInterrupt:
        print("\nInterrupted.")


if __name__ == "__main__":
    main()
