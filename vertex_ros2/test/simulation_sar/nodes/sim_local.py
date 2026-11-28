#!/usr/bin/env python3
"""sim_local: run a whole mission in one process, with a pretend ordered log.

    python3 nodes/sim_local.py --seed 1

Every agent brain here is the one that runs on real consensus: the drones'
are the ones sar_drone.py runs and the ground robots' the ones sar_agent.py
runs. What is pretended is the consensus engine: proposals go into one queue
and come back to every brain, in one order, `latency` seconds later. That is
the guarantee Vertex gives, so a mission that works here is a statement
about the rules and the brains, with no engine to wait for.

The world is the real one too (sar_world.World). It is the only thing here
that reads the floor plan, and it answers each brain's sensors directly,
with no air link and no ROS topic in between. The bodies are kinematic.

It does not test the engine, the two tiers, the network or ROS. The launch
test does that.
"""

from __future__ import annotations

import argparse
import json

from sar_brain import make_fleet
from sar_fsm import SarState, canonical_snapshot
from sar_world import World


def run(seed=1, faults=None, victims=3, spread_prob=0.0, max_t=1800.0, dt=0.2,
        latency=0.4, settle=5.0, on_tick=None):
    """Run one mission. Returns a dict with the outcome and the pieces."""
    world = World(seed=seed, victims=victims, spread_prob=spread_prob)
    fleet = make_fleet(faults)
    master = SarState()                  # what any honest peer folds
    queue, log = [], []                  # (deliver at, record), finalized records
    events = []                          # (time, text) milestones
    last = {}
    t, done_at = 0.0, None
    while t < max_t:
        while queue and queue[0][0] <= t:
            rec = queue.pop(0)[1]
            log.append(rec)
            master.apply(rec)
            for brain in fleet:
                brain.state.apply(rec)
            for v in master.victims:
                if last.get(v["id"]) != v["status"]:
                    last[v["id"]] = v["status"]
                    events.append((round(t, 1), f"{v['id']} {v['status']}"))
        poses = {b.me: b.pose() for b in fleet}
        world.step(dt, poses)
        for brain in fleet:
            sense = world.sense(poses[brain.me], brain.kind, poses)
            for rec in brain.tick(t, dt, sense):
                queue.append((t + latency, {"epoch": 0, **rec}))
        if on_tick:
            on_tick(t, world, fleet, master)
        if world.snapshot()["all_out"] and not master.rescue:
            if done_at is None:
                done_at = t
            if t - done_at >= settle:
                break
        t += dt
    # The agents' copies of the state are the property the whole design
    # rests on, so check it on every run.
    snaps = [canonical_snapshot(b.state) for b in fleet]
    return {
        "seed": seed, "t": round(t, 1), "done_at": done_at,
        "all_out": world.snapshot()["all_out"],
        "converged": all(s == snaps[0] for s in snaps) and snaps[0] == canonical_snapshot(master),
        "state": master, "world": world, "fleet": fleet, "log": log, "events": events,
    }


def summary(r):
    st = r["state"]
    return {
        "seed": r["seed"], "all_out": r["all_out"], "done_at": r["done_at"], "converged": r["converged"],
        "records": len(r["log"]),
        "victims": {v["id"]: v["status"] for v in st.victims},
        "truth": {v["tid"]: [v["room"], v["out"]] for v in r["world"].victims},
        "searched": len(st.searched), "solid": len(st.solid), "hot": sorted(st.hot),
        "open": len(st.open_sectors()), "phase": st.phase,
        "unhealthy": sorted(st.unhealthy), "distrusted": sorted(st.distrusted),
        "exit_usable": [f for f in st.building.floors if st.exit_usable(f)],
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--max-t", type=float, default=1800.0)
    ap.add_argument("--spread", type=float, default=0.0)
    args = ap.parse_args()
    r = run(seed=args.seed, max_t=args.max_t, spread_prob=args.spread)
    for t, text in r["events"]:
        print(f"{t:7.1f}s  {text}")
    print(json.dumps(summary(r), indent=1))


if __name__ == "__main__":
    main()
