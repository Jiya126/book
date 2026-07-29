#!/usr/bin/env python3
"""Chapter 16 — the world model that grounds the language planner.

Maintains and publishes the robot's current context — the named locations in the
map, the objects currently detected, and the robot's pose — as a JSON
`std_msgs/String` on `/world_model`. This is the grounding the planner conditions
on and that the guardrail checks plans against. A couple of default named
locations are provided so the pipeline runs without a real map; when wired to the
real stack, populate `locations` from the Chapter 10 map, `pose` from
localization (Chapter 10), and `detected_objects` from the detector (Chapter 8).

The `WorldModel` dataclass is plain Python so the mock pipeline can use it with no
ROS graph running; `WorldModelNode` is the thin rclpy wrapper that publishes it.

Usage:
    python3 world_model.py
    python3 world_model.py --ros-args -p detected_objects:="['person','cup']"
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field


@dataclass
class Location:
    """A named place in the map, optionally off-limits to the robot."""

    name: str
    x: float
    y: float
    restricted: bool = False


@dataclass
class WorldModel:
    """The grounding the planner reasons over: places, detections, and pose."""

    locations: dict[str, Location]
    detected_objects: list[str] = field(default_factory=list)
    pose: tuple[float, float, float] = (0.0, 0.0, 0.0)  # x, y, yaw (radians)

    def location_names(self) -> list[str]:
        return sorted(self.locations)

    def is_restricted(self, name: str) -> bool:
        loc = self.locations.get(name)
        return bool(loc and loc.restricted)

    def has_person(self) -> bool:
        return any(obj.lower() == "person" for obj in self.detected_objects)

    def describe(self) -> dict:
        """Return the context as a plain dict for the prompt and the topic."""
        return {
            "locations": [
                {"name": loc.name, "x": loc.x, "y": loc.y, "restricted": loc.restricted}
                for loc in self.locations.values()
            ],
            "detected_objects": list(self.detected_objects),
            "pose": {"x": self.pose[0], "y": self.pose[1], "yaw": self.pose[2]},
        }

    def to_json(self) -> str:
        return json.dumps(self.describe())

    @staticmethod
    def from_json(payload: str) -> "WorldModel":
        data = json.loads(payload)
        locations = {
            entry["name"]: Location(
                entry["name"], entry["x"], entry["y"], entry.get("restricted", False)
            )
            for entry in data.get("locations", [])
        }
        pose = data.get("pose", {})
        return WorldModel(
            locations=locations,
            detected_objects=list(data.get("detected_objects", [])),
            pose=(pose.get("x", 0.0), pose.get("y", 0.0), pose.get("yaw", 0.0)),
        )


def default_world() -> WorldModel:
    """A small hand-authored world so the pipeline runs without a real map.

    `server_room` is marked restricted to exercise the safety guardrail.
    """
    locations = {
        "kitchen": Location("kitchen", 3.0, 2.0),
        "living_room": Location("living_room", 0.0, 4.0),
        "office": Location("office", -3.0, 1.0),
        "charging_dock": Location("charging_dock", 0.0, 0.0),
        "server_room": Location("server_room", 5.0, -2.0, restricted=True),
    }
    return WorldModel(locations=locations)


try:
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String

    class WorldModelNode(Node):
        """Publishes the current world model as JSON on `/world_model`."""

        def __init__(self) -> None:
            super().__init__("world_model")
            self.declare_parameter("publish_rate_hz", 1.0)
            self.declare_parameter("detected_objects", [""])
            self.declare_parameter("pose", [0.0, 0.0, 0.0])

            self.world = default_world()
            self._apply_parameters()

            self.pub = self.create_publisher(String, "world_model", 10)
            rate = self.get_parameter("publish_rate_hz").value
            self.timer = self.create_timer(1.0 / rate, self.publish_world)
            self.get_logger().info(
                f"world_model publishing on 'world_model' at {rate:.1f} Hz "
                f"({len(self.world.locations)} locations)"
            )

        def _apply_parameters(self) -> None:
            # The detector (Chapter 8) and localization (Chapter 10) would feed
            # these live; parameters let us stage scenarios for the mock demo.
            detected = self.get_parameter("detected_objects").value
            self.world.detected_objects = [d for d in detected if d]
            pose = self.get_parameter("pose").value
            self.world.pose = (float(pose[0]), float(pose[1]), float(pose[2]))

        def publish_world(self) -> None:
            self.pub.publish(String(data=self.world.to_json()))

    def main() -> None:
        rclpy.init()
        node = WorldModelNode()
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()
            rclpy.shutdown()

except ImportError:  # rclpy is unavailable; the plain WorldModel still works

    def main() -> None:  # type: ignore[misc]
        raise SystemExit(
            "rclpy is not available. Import WorldModel/default_world directly for "
            "the mock pipeline, or source a ROS 2 environment to run this node."
        )


if __name__ == "__main__":
    main()
