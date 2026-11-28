#!/usr/bin/env python3
"""sar_drone: one search and rescue drone on real consensus, with no ROS.

The drones and the ground robots are two tiers of one committee. A ground
robot reaches consensus through Tessera: a vertex_node and the vertex_fleet
API, on ROS 2 (sar_agent.py). A drone does not. It runs the Vertex engine
itself, through drone_peer, a small program that links tashi-vertex directly,
and this process is the drone: it starts its drone_peer, gives it the records
to propose, and folds the ordered log it gets back. The two tiers share the
engine's protocol and the record schema. A find a drone reports reaches a
robot through consensus and by no other road.

The brain is the same one sim_local.py and sar_agent.py run. What this
process gives it:

  * the ordered log, from drone_peer's standard output
  * its sensors, from the world's air link (sar_world_node.py), a TCP socket
    that stands in for the sensors a real drone carries
  * a clock, scaled by --time-scale

It sends its pose, its folded state and a digest of it back over the air
link, which is telemetry: the world node passes them on to the viewer, the
Webots stage and the launch test. No agent reads them to decide anything.

usage: sar_drone.py --id a1 --bind 127.0.0.1:47641 --key-file <path>
                    --peer <public>@<addr> [--peer ...]
                    [--world 127.0.0.1:48641] [--time-scale 1.0] [--faults '{}']
"""

import argparse
import hashlib
import json
import os
import queue
import socket
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from sar_brain import make_brain  # noqa: E402
from sar_fsm import MAP_SUB, canonical_snapshot, decode, encode  # noqa: E402

TICK = 0.2
PEER = os.path.join(HERE, "..", "drone_peer", "target", "debug", "drone_peer")


class AirLink:
    """The socket to the world: the latest sensor reading in, telemetry out.
    It reconnects by itself, so the order the processes start in is free."""

    def __init__(self, addr, me):
        host, port = addr.rsplit(":", 1)
        self.addr, self.me = (host, int(port)), me
        self._sense = None
        self._scans, self._fans = [], []
        self._sock = None
        self._lock = threading.Lock()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while True:
            try:
                sock = socket.create_connection(self.addr, timeout=5)
                sock.settimeout(None)
                with self._lock:
                    self._sock = sock
                for line in sock.makefile("r", encoding="utf-8"):
                    msg = json.loads(line)
                    if "sense" in msg:
                        sense = msg["sense"]
                        with self._lock:
                            # A sweep or a fan of the range sensor comes
                            # once. Keep each until the brain has had it.
                            self._fans += sense.pop("fans", [])
                            if "scan" in sense:
                                self._scans = (self._scans + [sense.pop("scan")])[-4:]
                            self._sense = sense
            except (OSError, ValueError):
                pass
            with self._lock:
                self._sock = None
            time.sleep(1.0)

    def take(self):
        """The latest reading, with the oldest sweep the brain has not had
        yet and every fan since the last call."""
        with self._lock:
            if self._sense is None:
                return None
            sense = dict(self._sense)
            if self._scans:
                sense["scan"] = self._scans.pop(0)
            sense["fans"], self._fans = self._fans, []
            return sense

    def send(self, kind, body):
        with self._lock:
            if self._sock is None:
                return
            try:
                self._sock.sendall((json.dumps({kind: body}, separators=(",", ":")) + "\n").encode())
            except OSError:
                self._sock = None


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--id", required=True)
    ap.add_argument("--bind", required=True)
    ap.add_argument("--key-file", required=True)
    ap.add_argument("--peer", action="append", default=[])
    ap.add_argument("--world", default="127.0.0.1:48641")
    ap.add_argument("--time-scale", type=float, default=1.0)
    ap.add_argument("--faults", default="{}")
    ap.add_argument("--peer-bin", default=PEER)
    args = ap.parse_args()
    me = args.id

    brain = make_brain(me, json.loads(args.faults))
    assert brain.kind == "drone", f"{me} is not a drone"
    state = brain.state

    cmd = [args.peer_bin, "--id", me, "--bind", args.bind, "--key-file", args.key_file]
    for spec in args.peer:
        cmd += ["--peer", spec]
    peer = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE)
    lines = queue.Queue()

    def read():
        for line in peer.stdout:
            lines.put(line)
        lines.put(None)                        # the engine is gone
    threading.Thread(target=read, daemon=True).start()

    link = AirLink(args.world, me)
    print(f"[{me}] drone, role {brain.role}, x{args.time_scale}, on Vertex directly", flush=True)

    ready, events, t, last = False, 0, 0.0, None
    next_fold = next_map = 0.0
    while True:
        started = time.monotonic()
        # Fold whatever the log has delivered. This is the only place the
        # folded state changes.
        while True:
            try:
                line = lines.get_nowait()
            except queue.Empty:
                break
            if line is None:
                print(f"[{me}] drone_peer stopped", flush=True)
                return 1
            if line.startswith(b"T "):
                state.apply(decode(line[2:].rstrip(b"\n")))
            elif line.startswith(b"E "):
                events += 1
                if int(line[2:]) > 0:
                    # A short digest of the folded state after this event.
                    # Every agent folds the same events, so equal counts
                    # must give equal digests, on either tier.
                    snap = canonical_snapshot(state)
                    digest = hashlib.sha256(
                        json.dumps(snap, sort_keys=True, separators=(",", ":")).encode()).hexdigest()[:16]
                    link.send("digest", {
                        "agent": me, "n": events, "digest": digest, "phase": snap["phase"],
                        "victims": {v["id"]: v["status"] for v in snap["victims"]},
                        "unhealthy": snap["unhealthy"], "distrusted": snap["distrusted"]})
            elif line.startswith(b"READY"):
                ready = True
        if ready:
            # A late tick is a short one, not a long one: a drone that
            # made up the time in one step would fly a metre or two blind.
            dt = 0.0 if last is None else min(started - last, 1.5 * TICK / args.time_scale) * args.time_scale
            last = started
            t += dt
            out = b""
            for record in brain.tick(t, dt, link.take()):
                out += encode({**record, "epoch": state.epoch}) + b"\n"
            if out:
                try:
                    peer.stdin.write(out)
                    peer.stdin.flush()
                except OSError:
                    print(f"[{me}] drone_peer stopped", flush=True)
                    return 1
            link.send("pose", brain.pose())
            if started >= next_fold:
                next_fold = started + 1.0
                link.send("fold", {"agent": me, "n": events, "t": round(t, 1),
                                   "state": canonical_snapshot(state)})
            if started >= next_map and me == min(
                    (a for a in state.roster if a not in state.unhealthy and a not in state.distrusted),
                    default=None):
                # The cells are too many to send from every agent. They all
                # hold the same ones, so the first trusted agent speaks for
                # the team.
                next_map = started + 2.0
                link.send("map", {"agent": me, "n": events, "nx": state.map_nx, "ny": state.map_ny,
                                  "cell": brain.plan.sector_size / MAP_SUB, "agents": state.map_agents,
                                  "floors": {str(f): state.map_cells(f) for f in state.building.floors}})
        # A tick is a fixed step of mission time, however fast the clock
        # runs: a drone that flew four times as far between two looks at
        # its sensors would not see a wall in time.
        time.sleep(max(0.0, TICK / args.time_scale - (time.monotonic() - started)))


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        pass
