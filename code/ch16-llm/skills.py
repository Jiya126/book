#!/usr/bin/env python3
"""Chapter 16 — a small library of grounded, safety-checked robot skills.

Defines the three skills the conversational robot can execute — `navigate_to`,
`detect`, and `say` — each with explicit argument validation. Every skill runs in
a `--mock` simulation mode so the whole planning pipeline can be exercised without
Nav2, a detector, or any hardware; the real wiring points (Nav2 from Chapter 11,
the detector from Chapter 8) are marked inline. The `SKILL_SPECS` registry
describes each skill's name and argument schema and is consumed both by the
planner prompt (`llm_planner.py`) and by the guardrail (`guardrail.py`).

Usage:
    python3 skills.py            # run a short mock self-test
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass
class SkillResult:
    """Outcome of running one skill: whether it succeeded and a short detail."""

    succeeded: bool
    detail: str = ""


@dataclass(frozen=True)
class SkillSpec:
    """Machine-readable description of a skill, shared by the planner and guardrail."""

    name: str
    summary: str
    args: dict[str, str]  # argument name -> type name, e.g. {"location": "str"}


# The single source of truth for what the robot can do. The planner lists these
# in its prompt and the guardrail validates plans against them, so nothing here
# needs to be duplicated elsewhere.
SKILL_SPECS: dict[str, SkillSpec] = {
    "navigate_to": SkillSpec(
        name="navigate_to",
        summary="Drive the robot to a named location in the map.",
        args={"location": "str"},
    ),
    "detect": SkillSpec(
        name="detect",
        summary="Report whether an object class is currently visible.",
        args={"object": "str"},
    ),
    "say": SkillSpec(
        name="say",
        summary="Speak a short message to the user.",
        args={"message": "str"},
    ),
}

# Fixed-vocabulary classes the Chapter 8 detector can recognize. The guardrail
# grounds every `detect` target against this set so the planner cannot ask for an
# object the perception stack has never heard of.
DETECTABLE_OBJECTS: frozenset[str] = frozenset(
    {"cup", "bottle", "person", "chair", "laptop", "book", "backpack"}
)


class SkillLibrary:
    """Executable skills plus their argument checks.

    Construct with `mock=True` (the default) to run everything in simulation, or
    `mock=False` to drive the real stack. When wired for real, `world` supplies
    location grounding and live detections, and `navigator` is a
    `nav2_simple_commander` BasicNavigator (see `code/ch11-nav2/`).
    """

    def __init__(self, *, mock: bool = True, world=None, navigator=None) -> None:
        self.mock = mock
        self.world = world  # WorldModel used for grounding-aware skills
        self._navigator = navigator  # Nav2 BasicNavigator when wired for real

    def check_args(self, name: str, args: dict) -> tuple[bool, str]:
        """Validate an argument dict against a skill's schema (types, presence)."""
        spec = SKILL_SPECS.get(name)
        if spec is None:
            return False, f"Unknown skill: {name!r}."
        for arg, typename in spec.args.items():
            if arg not in args:
                return False, f"{name} is missing required argument {arg!r}."
            value = args[arg]
            if typename == "str" and (not isinstance(value, str) or not value.strip()):
                return False, f"{name} argument {arg!r} must be a non-empty string."
        extra = set(args) - set(spec.args)
        if extra:
            return False, f"{name} got unexpected argument(s): {sorted(extra)}."
        return True, ""

    def run(self, name: str, args: dict) -> SkillResult:
        """Validate then execute a single skill call."""
        ok, reason = self.check_args(name, args)
        if not ok:
            return SkillResult(False, reason)
        return getattr(self, name)(**args)

    def navigate_to(self, location: str) -> SkillResult:
        if self.mock:
            return SkillResult(True, f"[mock] arrived at {location}")
        # --- Real wiring: Nav2 (Chapter 11) ---
        # Look up the goal pose from the world model and send it via
        # nav2_simple_commander's BasicNavigator; see code/ch11-nav2/go_to_goal.py.
        if self.world is None or location not in self.world.locations:
            return SkillResult(False, f"no grounded pose for {location!r}")
        from geometry_msgs.msg import PoseStamped
        from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

        loc = self.world.locations[location]
        navigator = self._navigator or BasicNavigator()
        goal = PoseStamped()
        goal.header.frame_id = "map"
        goal.header.stamp = navigator.get_clock().now().to_msg()
        goal.pose.position.x = loc.x
        goal.pose.position.y = loc.y
        goal.pose.orientation.w = 1.0
        navigator.goToPose(goal)
        while not navigator.isTaskComplete():
            pass  # a full node would surface getFeedback() here
        if navigator.getResult() == TaskResult.SUCCEEDED:
            return SkillResult(True, f"arrived at {location}")
        return SkillResult(False, f"navigation to {location} failed")

    def detect(self, object: str) -> SkillResult:  # noqa: A002 - matches skill arg name
        target = object.strip().lower()
        # In both modes detection is grounded through the world model, which the
        # perception node (Chapter 8) keeps up to date with live detections.
        detected = [o.lower() for o in getattr(self.world, "detected_objects", [])]
        present = target in detected
        verb = "sees" if present else "does not see"
        prefix = "[mock] " if self.mock else ""
        return SkillResult(True, f"{prefix}robot {verb} a {target}")

    def say(self, message: str) -> SkillResult:
        text = message.strip()
        # --- Real wiring: publish to a TTS topic or a voice node here ---
        # In mock mode a printed line stands in for spoken audio.
        print(f"ROBOT: {text}")
        return SkillResult(True, text)


def _self_test() -> None:
    """Exercise every skill in mock mode and print the results."""
    lib = SkillLibrary(mock=True)
    print("Registered skills:")
    for spec in SKILL_SPECS.values():
        args = ", ".join(f"{a}: {t}" for a, t in spec.args.items())
        print(f"  {spec.name}({args}) - {spec.summary}")
    print()
    for name, args in (
        ("say", {"message": "Hello, running a self-test."}),
        ("navigate_to", {"location": "kitchen"}),
        ("detect", {"object": "cup"}),
        ("navigate_to", {}),  # deliberately invalid to show the arg check
    ):
        result = lib.run(name, args)
        print(f"  {name}{tuple(args.values())}: {result}")


if __name__ == "__main__":
    _self_test()
