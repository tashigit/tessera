#!/usr/bin/env python3
"""sar_agent: one search and rescue ground robot on real consensus, through
Tessera.

The ground robots and the drones are two tiers of one committee. This is the
ground tier: a vertex_node and this node on the vertex_fleet API, on ROS 2.
The launch runs one pair for g1 and one for g2. A drone does not come
through here. It is a sar_drone.py process that runs the Vertex engine
itself, and it is a peer of the same committee.

A thin shell around a brain from sar_brain.py, the same brain sim_local.py
runs. The brain decides. This node gives it the three things it needs from
outside:

  * the ordered log, through VertexAgent: the brain's folded state changes
    only when /vertex/event delivers a record, and its proposals go out
    through propose()
  * its sensors, from /sar/sense (the world node's stand-in sensors)
  * a clock, scaled by `time_scale` so a headless test can run a mission
    faster than real time

and publishes the agent's pose on /sar/pose. A ground robot's pose also
carries the route it wants walked, and when a robot body in Webots reports
on /sar/body, the pose is the one that body measured. The pose topic is the
data plane: the world node and the Webots stage read it. No agent reads
another agent's pose to decide anything. It also publishes its folded state
once a second on /sar/fold for the viewer, and a digest of it on /sar/digest
after every event that carried transactions, which is how the launch test
checks that the agents agree. The drones send the same over the world node's
air link, and the world node relays it to these topics.

The first agent in the roster that is still trusted sends the cells of the
team's map every two seconds. When that is this agent, it publishes them on
/sar/map.

The brain is given no floor plan. It plans on the map the drones build and
the team agrees through the log, and it learns where the exit is from the
exit mapper's records.

Parameters: agent_id (g1 or g2 in the launch), time_scale, faults_json (the
fault switches documented in sar_brain.py).
"""

import hashlib
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from std_msgs.msg import String  # noqa: E402
from vertex_fleet import VertexAgent, spin_agent  # noqa: E402

from sar_brain import make_brain  # noqa: E402
from sar_fsm import MAP_SUB, canonical_snapshot  # noqa: E402

TICK = 0.2
BODY_LOST = 5.0          # seconds a robot's body may be silent before another is taken on


class SarAgent(VertexAgent):
    def __init__(self):
        super().__init__("sar_agent", None, tick_period_sec=TICK)
        self.declare_parameter("agent_id", "a1")
        self.declare_parameter("time_scale", 1.0)
        self.declare_parameter("faults_json", "{}")
        self.me = self.get_parameter("agent_id").value
        self.scale = float(self.get_parameter("time_scale").value)
        self.brain = make_brain(self.me, json.loads(self.get_parameter("faults_json").value))
        self.state = self.brain.state
        self._sense = None
        self._body, self._body_at, self._others = None, 0.0, set()    # the body that walks for it
        self._t, self._last = 0.0, None
        self._pose_pub = self.create_publisher(String, "/sar/pose", 10)
        self._digest_pub = self.create_publisher(String, "/sar/digest", 50)
        self._fold_pub = self.create_publisher(String, "/sar/fold", 10)
        self._map_pub = self.create_publisher(String, "/sar/map", 5)
        self._next_fold = 0.0
        self._next_map = 0.0
        self.create_subscription(String, "/sar/sense", self._on_sense, 10)
        if self.brain.kind == "robot":
            # A robot body in Webots reports where it really is. From its
            # first report on, that is this agent's pose.
            self.create_subscription(String, "/sar/body", self._on_body, 10)
        self.get_logger().info(f"{self.me}: {self.brain.kind}, role {self.brain.role}, x{self.scale}")

    def _on_sense(self, msg):
        self._sense = json.loads(msg.data).get(self.me)

    def _on_body(self, msg):
        # One body walks for this robot. A second that reports under its
        # id, from a second Webots window, is ignored, or the robot would
        # take each body's progress for its own. Another body is taken on
        # only once the first has been silent for BODY_LOST seconds.
        report = json.loads(msg.data)
        if report.get("id") != self.me:
            return
        now, src = time.monotonic(), report.get("body")
        if self._body is not None and src != self._body and now - self._body_at < BODY_LOST:
            if src not in self._others:
                self._others.add(src)
                self.get_logger().warn(f"{self.me}: a second body reports for this robot; "
                                       "is the stage open in two Webots windows? Ignoring it.")
            return
        self._body, self._body_at = src, now
        self.brain.body.measured(report)

    def tick(self):
        wall = time.monotonic()
        dt = 0.0 if self._last is None else min(wall - self._last, 1.0) * self.scale
        self._last = wall
        self._t += dt
        for record in self.brain.tick(self._t, dt, self._sense):
            self.propose(record)
        self._pose_pub.publish(String(data=json.dumps(self.brain.pose())))
        if wall >= self._next_fold:
            # This agent's folded state, for the viewer. Every agent sends
            # its own, so the viewer can show that they agree.
            self._next_fold = wall + 1.0
            self._fold_pub.publish(String(data=json.dumps(
                {"agent": self.me, "n": self.events_folded, "t": round(self._t, 1),
                 "state": canonical_snapshot(self.state)})))

        st = self.state
        if wall >= self._next_map and self.me == min(
                (a for a in st.roster if a not in st.unhealthy and a not in st.distrusted),
                default=None):
            # The cells are too many to send from every agent. They all hold
            # the same ones, so the first trusted agent speaks for the team.
            self._next_map = wall + 2.0
            self._map_pub.publish(String(data=json.dumps(
                {"agent": self.me, "n": self.events_folded,
                 "nx": st.map_nx, "ny": st.map_ny,
                 "cell": self.brain.plan.sector_size / MAP_SUB,
                 "agents": st.map_agents,
                 "floors": {str(f): st.map_cells(f) for f in st.building.floors}},
                separators=(",", ":"))))

    def on_event(self, msg):
        if not msg.transactions:
            return
        # A short digest of the folded state after this event. Every agent
        # folds the same events, so equal counts must give equal digests.
        snap = canonical_snapshot(self.state)
        digest = hashlib.sha256(
            json.dumps(snap, sort_keys=True, separators=(",", ":")).encode()).hexdigest()[:16]
        self._digest_pub.publish(String(data=json.dumps({
            "agent": self.me, "n": self.events_folded, "digest": digest,
            "phase": snap["phase"],
            "victims": {v["id"]: v["status"] for v in snap["victims"]},
            "unhealthy": snap["unhealthy"], "distrusted": snap["distrusted"]})))


if __name__ == "__main__":
    spin_agent(SarAgent)
