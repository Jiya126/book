#!/usr/bin/env python3
"""Chapter 16 — the deterministic guardrail between the model and the actuators.

The planner (`llm_planner.py`) proposes; this module disposes. It runs
unconditionally before any skill executes and rejects a plan unless every skill
exists with correctly typed arguments, every referenced location and object is
grounded in the world model, and the plan satisfies the safety policy. The policy
refuses restricted locations outright and requires human confirmation for actions
taken while a person is detected nearby. The result is an accept/reject decision
carrying a specific reason and, where useful, a clarifying question to ask.

Usage:
    python3 guardrail.py         # validate a few sample plans in mock mode
"""

from __future__ import annotations

from dataclasses import dataclass

from skills import DETECTABLE_OBJECTS, SKILL_SPECS, SkillLibrary
from world_model import WorldModel, default_world


@dataclass
class GuardrailDecision:
    """The verdict on a plan: accepted or not, with a reason and optional question."""

    accepted: bool
    reason: str = ""
    question: str | None = None  # clarification to ask, or a confirmation prompt
    requires_confirmation: bool = False

    @property
    def rejected(self) -> bool:
        return not self.accepted


class SafetyPolicy:
    """Rules the plan must satisfy regardless of what the model proposed."""

    def check(self, plan: list[dict], world: WorldModel) -> GuardrailDecision:
        for step in plan:
            if step["skill"] == "navigate_to":
                location = step["args"]["location"]
                if world.is_restricted(location):
                    return GuardrailDecision(
                        accepted=False,
                        reason=f"{location} is a restricted location.",
                        question=(
                            f"I am not allowed to enter {location}. "
                            "Is there somewhere else I should go?"
                        ),
                    )
        # A detected person nearby does not forbid action, but it does require an
        # explicit go-ahead before the robot moves.
        if world.has_person():
            return GuardrailDecision(
                accepted=True,
                requires_confirmation=True,
                question="A person is nearby. Should I proceed? (yes/no)",
            )
        return GuardrailDecision(accepted=True)


def validate_plan(
    plan: list[dict],
    world: WorldModel,
    library: SkillLibrary | None = None,
    policy: SafetyPolicy | None = None,
) -> GuardrailDecision:
    """Check structure, skills, argument types, grounding, then safety.

    Returns the first failure encountered with a specific reason and a clarifying
    question, or an accepting decision (possibly requiring confirmation).
    """
    library = library or SkillLibrary(mock=True, world=world)
    policy = policy or SafetyPolicy()

    if not isinstance(plan, list) or not plan:
        return GuardrailDecision(
            accepted=False,
            reason="The plan is empty or malformed.",
            question="I could not form a plan for that. Could you rephrase?",
        )

    for step in plan:
        if not isinstance(step, dict) or "skill" not in step:
            return GuardrailDecision(
                accepted=False,
                reason="A plan step is malformed.",
                question="Something went wrong planning that. Could you rephrase?",
            )
        name = step["skill"]
        args = step.get("args", {})

        if name not in SKILL_SPECS:
            return GuardrailDecision(
                accepted=False,
                reason=f"Unknown skill {name!r}.",
                question="I do not have a skill for that. Could you rephrase?",
            )

        ok, reason = library.check_args(name, args)
        if not ok:
            return GuardrailDecision(
                accepted=False,
                reason=reason,
                question="I am missing a detail for that step. Could you clarify?",
            )

        # Grounding: entities must exist in the robot's actual world.
        if name == "navigate_to":
            location = args["location"]
            if location not in world.locations:
                known = ", ".join(world.location_names())
                return GuardrailDecision(
                    accepted=False,
                    reason=f"{location!r} is not a known location.",
                    question=f"I do not know where {location} is. I know: {known}. "
                    "Where should I go?",
                )
        if name == "detect":
            obj = args["object"].strip().lower()
            if obj not in DETECTABLE_OBJECTS:
                known = ", ".join(sorted(DETECTABLE_OBJECTS))
                return GuardrailDecision(
                    accepted=False,
                    reason=f"I cannot recognize {obj!r}.",
                    question=f"I can only look for: {known}. Which should I look for?",
                )

    return policy.check(plan, world)


def _demo() -> None:
    world = default_world()
    world_with_person = default_world()
    world_with_person.detected_objects = ["person"]

    samples = [
        ("grounded", world, [
            {"skill": "navigate_to", "args": {"location": "kitchen"}},
            {"skill": "detect", "args": {"object": "cup"}},
        ]),
        ("unknown location", world, [
            {"skill": "navigate_to", "args": {"location": "garage"}},
        ]),
        ("restricted", world, [
            {"skill": "navigate_to", "args": {"location": "server_room"}},
        ]),
        ("person present", world_with_person, [
            {"skill": "navigate_to", "args": {"location": "kitchen"}},
        ]),
    ]
    for label, w, plan in samples:
        decision = validate_plan(plan, w)
        verdict = "ACCEPT" if decision.accepted else "REJECT"
        if decision.requires_confirmation:
            verdict = "CONFIRM"
        print(f"[{label}] -> {verdict}: {decision.reason or decision.question}")


if __name__ == "__main__":
    _demo()
