#!/usr/bin/env python3
"""sar_world_node: the world of the simulation as a ROS node.

It runs sar_world.World: the victims, the fire, and the stand-in sensors.
It reads every agent's pose from /sar/pose and publishes

  /sar/sense   what each ground robot's sensors show, as {agent: {victims, heat}}
  /sar/world   the whole scene (agents, victims, fire), for the Webots stage
               and the viewer

The drones are not ROS nodes: they run the Vertex engine themselves
(sar_drone.py). Their sensors reach them over the air link, a TCP socket this
node listens on, one line of JSON a message. A drone sends its pose there and
gets back what its sensors show. It also sends its folded state, a digest of
it and the team map, which this node passes on to /sar/pose, /sar/fold,
/sar/digest and /sar/map, so the viewer, the Webots stage and the launch test
see both tiers alike. That is telemetry. No agent decides anything from it.

It takes no part in consensus and decides nothing for the team. Parameters:
seed, victims, spread_prob, time_scale, air_port.
"""

import json
import os
import queue
import socketserver
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import rclpy  # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from rclpy.node import Node  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from sar_world import World  # noqa: E402

TICK = 0.2


class WorldNode(Node):
    def __init__(self):
        super().__init__("sar_world")
        self.declare_parameter("seed", 1)
        self.declare_parameter("victims", 3)
        self.declare_parameter("spread_prob", 0.0)
        self.declare_parameter("time_scale", 1.0)
        self.scale = float(self.get_parameter("time_scale").value)
        self.world = World(seed=int(self.get_parameter("seed").value),
                           victims=int(self.get_parameter("victims").value),
                           spread_prob=float(self.get_parameter("spread_prob").value))
        self.declare_parameter("air_port", 48641)
        self.poses = {}
        self._last = None
        self._sense_pub = self.create_publisher(String, "/sar/sense", 10)
        self._world_pub = self.create_publisher(String, "/sar/world", 10)
        self.create_subscription(String, "/sar/pose", self._on_pose, 50)
        # Where the drone bodies flown under physics in Webots really are,
        # from the stage. With no Webots there is none, and each drone is
        # where its own motion puts it.
        self.create_subscription(String, "/sar/bodies", self._on_bodies, 10)
        # The air link. Its threads only fill a queue. Everything is handed
        # on from this node's own timer, so nothing here needs a lock.
        self._relay = {k: self.create_publisher(String, f"/sar/{k}", 50)
                       for k in ("pose", "fold", "digest", "map")}
        self._inbox = queue.Queue()
        self._drones = {}                    # agent id -> its connection
        self._serve(int(self.get_parameter("air_port").value))
        self.create_timer(0.05, self._drain)
        # A tick is a fixed step of mission time, however fast the clock runs.
        self.create_timer(TICK / self.scale, self._tick)
        rooms = [v["room"] for v in self.world.victims]
        self.get_logger().info(f"world seed {self.get_parameter('seed').value}: victims in {rooms}")

    def _on_pose(self, msg):
        pose = json.loads(msg.data)
        self.poses[pose["id"]] = pose

    def _on_bodies(self, msg):
        try:
            bodies = json.loads(msg.data)
        except ValueError:
            return
        for a, at in bodies.items():
            if isinstance(at, list) and len(at) == 3:
                self.world.bodies[a] = (float(at[0]), float(at[1]), float(at[2]), self.world.t)

    def _serve(self, port):
        node = self

        class Drone(socketserver.StreamRequestHandler):
            def handle(self):
                for line in self.rfile:
                    try:
                        msg = json.loads(line)
                    except ValueError:
                        continue
                    if isinstance(msg, dict):
                        node._inbox.put((self, msg))
                node._inbox.put((self, None))

        class Server(socketserver.ThreadingTCPServer):
            allow_reuse_address = True
            daemon_threads = True
        server = Server(("127.0.0.1", port), Drone)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.get_logger().info(f"air link for the drones on 127.0.0.1:{port}")

    def _drain(self):
        while True:
            try:
                conn, msg = self._inbox.get_nowait()
            except queue.Empty:
                return
            if msg is None:                  # that drone hung up
                self._drones = {a: c for a, c in self._drones.items() if c is not conn}
                continue
            for kind, body in msg.items():
                if kind not in self._relay or not isinstance(body, dict):
                    continue
                if kind == "pose" and isinstance(body.get("id"), str):
                    self.poses[body["id"]] = body
                    self._drones[body["id"]] = conn
                self._relay[kind].publish(String(data=json.dumps(body, separators=(",", ":"))))

    def _tick(self):
        wall = time.monotonic()
        dt = 0.0 if self._last is None else min(wall - self._last, 1.5 * TICK / self.scale) * self.scale
        self._last = wall
        if self.poses:
            before = set(self.world.crashed)
            self.world.step(dt, self.poses)
            for a in sorted(self.world.crashed - before):
                x, y, z = self.world.true[a]
                near = sorted((round(((x - o[0]) ** 2 + (y - o[1]) ** 2 + (z - o[2]) ** 2) ** 0.5, 2), b)
                              for b, o in self.world.true.items() if b != a)[:1]
                self.get_logger().warn(f"{a} crashed at ({x:.2f}, {y:.2f}, {z:.2f}), status "
                                       f"{self.poses[a].get('status')!r}, nearest agent {near}")
        senses = {a: self.world.sense(p, p["kind"], self.poses) for a, p in self.poses.items()}
        # The drones get theirs over the air link, sweeps and all. The topic
        # carries the ground robots' only.
        self._sense_pub.publish(String(data=json.dumps(
            {a: s_ for a, s_ in senses.items() if a not in self._drones})))
        for agent, conn in list(self._drones.items()):
            if agent in senses:
                try:
                    conn.wfile.write((json.dumps({"sense": senses[agent]}) + "\n").encode())
                    conn.wfile.flush()
                except OSError:
                    self._drones.pop(agent, None)
        scene = self.world.snapshot()
        # The scene shows every agent where it really is. A drone's own
        # idea of where it is goes along as (bx, by).
        agents = []
        for p in self.poses.values():
            at = self.world.true.get(p["id"])
            if at is not None and p.get("kind") == "drone":
                p = {**p, "bx": p["x"], "by": p["y"], "x": round(at[0], 3), "y": round(at[1], 3)}
                if p["id"] in self.world.crashed:
                    p["status"] = "crashed"
            agents.append(p)
        scene["agents"] = sorted(agents, key=lambda p: p["id"])
        self._world_pub.publish(String(data=json.dumps(scene)))


def main():
    rclpy.init()
    node = WorldNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
