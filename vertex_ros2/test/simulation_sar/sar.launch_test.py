#!/usr/bin/env python3
# Automated integration test for the search and rescue simulation (the
# fourth simulation, see README.md), headless: no Webots.
#
# Launches the world node and eight agents on real Vertex consensus, one
# 8-peer committee in two tiers:
#   * per ground robot (g1, g2): a vertex_node and a sar_agent, the brain on
#     the vertex_fleet API. Consensus through Tessera
#   * per drone (three of vendor A, three of vendor B): a sar_drone, the
#     brain in a plain Python process with no ROS, and the drone_peer it
#     starts, which links the Vertex engine directly. drone_peer has to be
#     built first (cargo build in drone_peer/). The container's entrypoint
#     does that
#
# The drones' digests reach /sar/digest through the world node, which relays
# them from its air link, so the test reads both tiers from one topic.
#
# The mission runs at twice real time. Seed 1 puts one victim on floor
# 2 and two on floor 3, with the fire on floor 2.
#
# Asserts:
#   * Every victim is found and carried out through the fire exit.
#   * Every agent's folded state is equal: for every event count that all
#     eight agents reported, their state digests match.
#   * The fold ends in phase `done` on every agent, with nobody unhealthy
#     or distrusted.
#
# Run in the ROS 2 container:  docker compose run --rm sim simsartest
# Prerequisite: fixtures/peers_sar.json (fixtures/gen_peers_sar.sh).

import json
import os
import signal
import sys
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sar_launch_lib import AGENTS, PEERS_PATH, fleet_actions, load_peers  # noqa: E402

# Twice real time and no faster. The drones keep apart by what they tell each
# other through consensus, and that is a second or so old in mission time
# when it is acted on. At four times real time it is four times as old, and
# the margins they keep are not sized for that.
TIME_SCALE = 2.0
MISSION_TIMEOUT = 700.0      # wall seconds; the mission takes about 280


@pytest.mark.launch_test
def generate_test_description():
    if not os.path.exists(PEERS_PATH):
        pytest.skip(f"{PEERS_PATH} missing. Run fixtures/gen_peers_sar.sh first.")
    actions = fleet_actions(load_peers(), seed=1, time_scale=TIME_SCALE)
    actions.append(launch_testing.actions.ReadyToTest())
    return launch.LaunchDescription(actions), {}


class TestSearchAndRescue(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = Node("sar_test")
        cls.world = None
        cls.digests = {a: {} for a in AGENTS}     # agent -> {event count: digest}
        cls.latest = {}                           # agent -> last digest message
        cls.node.create_subscription(String, "/sar/world", cls._on_world, 10)
        cls.node.create_subscription(String, "/sar/digest", cls._on_digest, 200)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _on_world(cls, msg):
        cls.world = json.loads(msg.data)

    @classmethod
    def _on_digest(cls, msg):
        d = json.loads(msg.data)
        cls.digests[d["agent"]][d["n"]] = d["digest"]
        cls.latest[d["agent"]] = d

    def _spin_until(self, cond, timeout):
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.2)
            if cond():
                return True
        return False

    def test_mission(self):
        done = self._spin_until(lambda: self.world is not None and self.world["all_out"],
                                MISSION_TIMEOUT)
        scene = self.world or {}
        self.assertTrue(done, "not every victim was brought out in time: "
                        f"{[(v['tid'], v['room'], v['out']) for v in scene.get('victims', [])]} "
                        f"agents {[(a['id'], a['status']) for a in scene.get('agents', [])]} "
                        f"fold {self.latest.get('g1')}")
        print(f"all victims out at t={scene['t']} s of mission time")

        # The fold should settle in `done` on every agent.
        settled = self._spin_until(
            lambda: len(self.latest) == len(AGENTS)
            and all(d["phase"] == "done" for d in self.latest.values()), 60.0)
        self.assertTrue(settled, f"phases: { {a: d['phase'] for a, d in self.latest.items()} }")
        for agent, d in self.latest.items():
            self.assertEqual(d["unhealthy"], [], f"{agent} sees unhealthy agents")
            self.assertEqual(d["distrusted"], [], f"{agent} sees distrusted agents")
            self.assertEqual(sorted(d["victims"].values()), ["out"] * 3, f"{agent}: {d['victims']}")

        # Every agent folds the same events, so equal counts mean equal state.
        common = set.intersection(*(set(self.digests[a]) for a in AGENTS))
        self.assertGreater(len(common), 50, "too few event counts seen from all agents")
        for n in sorted(common):
            seen = {self.digests[a][n] for a in AGENTS}
            self.assertEqual(len(seen), 1, f"folded states differ after event {n}: "
                             f"{ {a: self.digests[a][n] for a in AGENTS} }")
        print(f"state digests equal on all {len(AGENTS)} agents at {len(common)} event counts")


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[0, -signal.SIGINT, -signal.SIGTERM])
