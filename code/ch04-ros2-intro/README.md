# Chapter 4 — Getting Started with ROS 2

Companion code for Chapter 4. Bring up a minimal two-node system — the ROS 2
demo talker and listener — and use the `ros2` command-line tools to observe the
running computation graph without modifying any code.

## Contents

| File | Purpose |
| --- | --- |
| `talker_listener.launch.py` | Starts the `demo_nodes_cpp` talker and listener together via `ExecuteProcess` |

## Prerequisites

- ROS 2 (current LTS) with the `demo_nodes_cpp` package (part of the standard
  desktop install; the talker and listener ship with it).
- `rqt_graph` for the graph visualization step (from the `rqt` tools, also part
  of the desktop install).
- No pip dependencies.

## Bring up the talker and listener

Source ROS 2 in every terminal first (each shell is independent):

```bash
source /opt/ros/<distro>/setup.bash
```

Start both nodes with one command:

```bash
ros2 launch talker_listener.launch.py
```

The talker publishes an incrementing string to `/chatter` once per second, and
the listener prints each message it receives. The two nodes discover each other
automatically through DDS — no configuration and no fixed start order.

If you prefer to start them independently (and confirm the ordering does not
matter), run each in its own sourced terminal instead:

```bash
# Terminal 1
ros2 run demo_nodes_cpp talker

# Terminal 2
ros2 run demo_nodes_cpp listener
```

## Inspect the running graph

In a third sourced terminal, examine the system without disturbing it:

```bash
ros2 node list          # expect /talker and /listener
ros2 topic list         # expect /chatter among others
ros2 topic info /chatter
ros2 topic echo /chatter
ros2 topic hz /chatter
```

Confirm that `/chatter` has one publisher and one subscriber, that `echo` shows
the same messages the listener prints, and that `hz` reports approximately 1 Hz.
Then render the graph visually:

```bash
rqt_graph
```

Each node appears as a vertex and `/chatter` as the edge connecting the talker
to the listener — the same wiring the command-line tools report, drawn as a
diagram.

As a final observation, stop the listener with `Ctrl-C` and note that the talker
continues unaffected; restart it and watch it rediscover the talker and resume
receiving messages.
