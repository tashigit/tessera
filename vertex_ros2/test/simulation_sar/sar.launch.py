#!/usr/bin/env python3
"""Container-side launch for the search and rescue simulation (the fourth
simulation, see README.md).

Runs, inside the ROS 2 container:

  * rosbridge_server (WebSocket, port 9090), so the Webots stage on the Mac
    and the viewer can read /sar/world
  * sar_world_node: victims, fire and the stand-in sensors. It also serves
    the air link, a TCP socket the drones reach their sensors through
  * per ground robot (g1, g2): a vertex_node and a sar_agent, in the
    namespace /<agent>. This is the Tessera tier
  * per drone (a1..a3, b1..b3): a sar_drone process with no ROS, which
    starts its own drone_peer, the Vertex engine linked directly

All eight are peers of one committee. drone_peer has to be built first
(cargo build in drone_peer/), which the container's entrypoint does.

Webots is optional. Without it the mission still runs. With it, open
worlds/plaza_stage.wbt on the Mac and the agents move through the building.

Settings come from the environment: SAR_SEED (1), SAR_TIME_SCALE (1.0),
SAR_SPREAD (0.0), SAR_FAULTS (JSON, {agent: fault switches}).
Launched by `docker compose run --rm --service-ports sim simsar`.
"""

import json
import os
import sys

from launch import LaunchDescription
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sar_launch_lib import fleet_actions, load_peers  # noqa: E402


def generate_launch_description():
    actions = [Node(package="rosbridge_server", executable="rosbridge_websocket",
                    name="rosbridge", parameters=[{"port": 9090}], output="screen")]
    actions += fleet_actions(
        load_peers(),
        seed=int(os.environ.get("SAR_SEED", "1")),
        time_scale=float(os.environ.get("SAR_TIME_SCALE", "1.0")),
        spread_prob=float(os.environ.get("SAR_SPREAD", "0.0")),
        faults=json.loads(os.environ.get("SAR_FAULTS", "{}")))
    return LaunchDescription(actions)
