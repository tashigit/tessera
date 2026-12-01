#!/usr/bin/env python3
"""Generate fixtures/sar_conformance.json, the cross-language fold contract.

The search and rescue fold will exist three times: Python in nodes/sar_fsm.py
(the reference, and what the Tessera agents run), JavaScript in
viewer/sar_fold.js (the viewer) and Rust (the vendor A drones). If they ever
disagree, they disagree silently, and agents stop agreeing on who searches
what and who fetches whom.

So this writes one file holding a scripted record log plus the canonical
state snapshot after every record. Each implementation replays it and checks
every snapshot:

    python3 nodes/test_sar_fsm.py          # Python
    node viewer/sar_fold.test.js           # JavaScript

Regenerate after any intentional fold change, and read the diff carefully. A
change here is a change to the protocol every agent implements.

    python3 fixtures/gen_sar_conformance.py
"""

import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "nodes"))

from sar_fsm import SITE, SarState, canonical_snapshot  # noqa: E402

OUT = os.path.join(HERE, "sar_conformance.json")

FLEET = [
    ("a1", "A", "drone", "exit_mapper"),
    ("a2", "A", "drone", "searcher"),
    ("a3", "A", "drone", "searcher"),
    ("b1", "B", "drone", "searcher"),
    ("b2", "B", "drone", "searcher"),
    ("b3", "B", "drone", "searcher"),
    ("g1", "G", "robot", "rescue"),
    ("g2", "G", "robot", "rescue"),
    ("ic", "", "console", "observer"),
]


def build_log():
    """A log that exercises every rule at least once, including the ones
    that are supposed to do nothing. Order matters: several records are here
    because they must be rejected at that point in the log."""
    L = []

    def rec(op, agent=None, epoch=0, **kw):
        d = {"op": op, "epoch": epoch, **kw}
        if agent is not None:
            d["agent"] = agent
        L.append(d)

    def search(agent, sector):
        rec("sector_claim", agent, sector=sector)
        rec("sector_searched", agent, sector=sector, free_frac=0.7, map_digest="00")

    # an agent acts before it has said hello: ignored
    rec("sector_claim", "a2", sector="F2-C3")

    # roster. Bad ids and kinds are ignored, and the first hello wins.
    for a, v, k, r in FLEET:
        rec("hello", a, vendor=v, kind=k, role=r)
    rec("hello", "b2", vendor="A", kind="drone", role="exit_mapper")
    rec("hello", "bad id", vendor="A", kind="drone", role="searcher")
    rec("hello", "x1", vendor="A", kind="tank", role="searcher")
    rec("hello", "x2", vendor=7, kind="drone")
    for a, *_ in FLEET:
        rec("health", a, seq=0, ok=True)

    # The survey of the outside. Nobody is given the floors. Until all four
    # sides are in there is no floor, so no sector to claim and nowhere to
    # report a victim.
    rec("sector_claim", "a2", sector="F2-C3")
    rec("victim_reported", "a2", seq=1, floor=2, sector="F2-C3", x=7.0, y=7.5, z=3.0)
    rec("map_patch", "a2", floor=2, free=[10, 3], occ=[13, 1])
    south = [[5.0, 0.0, 0.0, -1.0, 3.9, 5.4, 1.0, 3.0], [5.0, 0.0, 0.0, -1.0, 6.9, 8.4, 1.0, 6.0],
             [8.45, 0.0, 0.0, -1.0, 0.0, 2.1, 1.8, 0.0], [11.3, 0.0, 0.0, -1.0, 3.9, 5.4, 1.0, 3.05],
             [11.3, 0.0, 0.0, -1.0, 6.9, 8.4, 1.0, None]]
    goal = {"gx": 0.0, "gy": -3.0, "gz": 2.4}
    rec("track", "a2", x=7.7, y=-6.0, z=1.2, vx=0.0, vy=0.0, vz=1.0, **goal)
    rec("track", "a2", x=7.7, y=-3.0, z=2.4, vx=0.0, vy=1.0, vz=0.0, **goal)   # the latest stands
    rec("track", "g1", x=1.0, y=1.0, z=0.0, vx=0.0, vy=0.0, vz=0.0, **goal)    # a robot does not fly
    rec("track", "a3", x=1.0, y="far", z=0.0, vx=0.0, vy=0.0, vz=0.0, **goal)  # bad: dropped
    rec("track", "a3", x=1.0, y=1.0, z=0.0, vx=0.0, vy=0.0, **goal)
    rec("track", "a3", x=1.0, y=1.0, z=0.0, vx=0.0, vy=0.0, vz=0.0)            # no goal: dropped
    rec("track", "b1", x=10.7, y=-6.0, z=0.5, vx=0.0, vy=0.0, vz=0.5, gx=10.7, gy=-6.0, gz=2.4)
    rec("facade_claim", "a2", side="S")
    rec("facade_claim", "a3", side="S")            # held
    rec("facade_claim", "a2", side="E")            # one side per drone
    rec("facade_claim", "g1", side="E")            # a robot does not fly
    rec("facade_claim", "a3", side="X")            # no such side
    rec("facade_claim", "a3", side=3)
    rec("facade_claim", "a3", side="E")
    rec("facade_claim", "b1", side="N")
    rec("facade_claim", "b2", side="W")
    rec("facade", "a3", side="S", top=9.6, openings=south)          # not its side
    rec("facade", "a2", side="S", top="high", openings=south)       # bad parts: dropped whole
    rec("facade", "a2", side="S", top=9.6, openings=[[1.0, 0.0, 0.0, -1.0, "low", 2.0, 1.0, 0.0]])
    rec("facade", "a2", side="S", top=9.6, openings=[[1.0, 0.0]])
    rec("facade", "a2", side="S", top=9.6, openings=south * 7)
    rec("facade", "a2", side="S", top=9.6, openings="none")
    rec("facade", "b2", side="W", top=0.0, openings=[])             # nothing to fly along
    rec("facade", "a2", side="S", top=9.6, openings=south)
    rec("facade", "a2", side="S", top=9.6, openings=[])             # a side is reported once
    rec("facade_claim", "b3", side="S")                             # and not claimed again
    # a side flown in passes by more than one drone
    rec("facade_claim", "b2", side="E", **{"pass": 2})              # the pass under it is not held
    rec("facade_claim", "b2", side="E", **{"pass": "up"})
    rec("facade_claim", "b2", side="E", **{"pass": 1})              # a3 holds the first: taken
    rec("facade", "b2", side="E", top=8.4, openings=[], more="yes", **{"pass": 1})   # bad: dropped
    rec("facade", "b2", side="E", top=8.4, more=True, **{"pass": 1},
        openings=[[16.8, 11.8, 1.0, 0.0, 0.0, 1.2, 0.9, 0.0], [16.8, 5.0, 1.0, 0.0, 3.9, 5.4, 1.0, 3.0]])
    rec("facade_claim", "b2", side="E", **{"pass": 1})              # in already
    rec("facade_claim", "b2", side="E", **{"pass": 2.0})            # more wall above the second
    rec("facade", "b2", side="E", top=9.58, **{"pass": 2},          # in, but the first is still out
        openings=[[16.8, 5.0, 1.0, 0.0, 3.9, 5.0, 1.0, 3.0]])
    # a drone that fails gives its side back, and another takes it
    rec("health", "b1", seq=1, ok=False)
    rec("facade_claim", "b3", side="N")
    rec("health", "b1", seq=2, ok=True)
    rec("facade", "b1", side="N", top=9.6, openings=[])             # no longer its side
    rec("facade", "a3", side="E", top=9.58, more=True,              # the side is in: each opening once
        openings=[[16.8, 11.8, 1.0, 0.0, 0.0, 2.1, 0.9, 0.0]])
    rec("facade", "b3", side="N", top=9.58, openings=[])            # the last side: the floors are made
    rec("facade_claim", "b1", side="N")

    # search: a collision, two sectors at once, a robot, bad sector ids
    rec("sector_claim", "a2", sector="F2-E4")
    rec("sector_claim", "b1", sector="F2-E4")        # loses
    rec("sector_claim", "a2", sector="F2-D4")        # already holds one
    rec("sector_claim", "g1", sector="F1-A1")        # not a drone
    rec("sector_claim", "b1", sector="F2-G1")        # outside the grid
    rec("sector_claim", "b1", sector="F2-A01")       # not canonical
    rec("sector_claim", "b1", sector="F2-D4")
    rec("sector_searched", "b1", sector="F2-E4")     # not the holder
    rec("sector_searched", "a2", sector="F2-E4", free_frac=0.71, map_digest="9f3e")
    rec("sector_claim", "b2", sector="F2-E4")        # already searched
    rec("sector_solid", "b1", sector="F2-D4")
    rec("sector_claim", "b1", sector="F2-D5")
    rec("sector_release", "b1", sector="F2-D5", reason="blocked")
    rec("sector_claim", "b3", sector="F3-D2")
    rec("floor_transit", "b3", **{"from": 3, "to": 2.0, "via": "window:F2-W-S2"})
    rec("floor_transit", "b3", **{"from": 2, "to": 9})          # no such floor
    rec("floor_transit", "b3", **{"from": 2, "to": True})

    # battery lease
    rec("sector_claim", "b2", sector="F1-A1")
    rec("rtb", "b2")
    rec("sector_claim", "b2", sector="F1-B1")        # grounded
    rec("ready", "b2")
    rec("sector_claim", "b2", sector="F1-B1")

    # the door out, seen from outside: the first drone to see an exit is the
    # exit mapper. Until then there is none.
    rec("exit_portal", "a1", x=16.6, y=11.78, ox=1.0, oy=0.0)   # nobody is the mapper yet
    rec("exit_spotted", "g1", x=16.6, y=11.78, ox=1.0, oy=0.0)  # not a drone
    rec("exit_spotted", "a1", x=16.6, y=11.78, ox=1.0)          # no oy
    rec("exit_spotted", "a1", x="16.6", y=11.78, ox=1.0, oy=0.0)
    rec("exit_spotted", "a1", x=16.6, y=11.78, ox=True, oy=0.0)
    rec("exit_spotted", "a1", x=16.6, y=11.78, ox=1.0, oy=0.0)  # the first sighting: a1 maps
    rec("exit_spotted", "b1", x=16.0, y=11.0, ox=1.0, oy=0.0)   # a later one changes nothing

    # exit doors: a drone says where it saw one, and the first report for a
    # floor stands. It does not take the role from the one that saw the way out.
    door = dict(x=14.0, y=11.15, ix=0.0, iy=1.0)
    rec("exit_found", "g1", floor=2, sector="F2-E4", **door)    # not a drone
    rec("exit_found", "b2", floor=3, sector="F2-E4", **door)    # floor mismatch
    rec("exit_found", "b2", floor=2, sector="F2-G4", **door)    # outside the grid
    rec("exit_found", "b2", floor=2, sector=None, **door)
    rec("exit_found", "b2", floor="2", sector="F2-E4", **door)
    rec("exit_found", "b2", floor=2, sector="F2-E4", **{**door, "x": "14"})
    rec("exit_found", "b2", floor=2, sector="F2-E4", x=14.0, y=11.15, ix=0.0)   # no iy
    rec("exit_found", "b2", floor=2, sector="F2-E4", **{**door, "iy": True})
    rec("exit_found", "b2", floor=2.0, sector="F2-E4", **{**door, "x": 14})
    rec("exit_found", "a3", floor=2, sector="F2-D4", x=11.0, y=11.15, ix=0.0, iy=1.0)  # second report
    rec("exit_found", "b1", floor=1, sector="F1-E4", **door)
    rec("exit_found", "a1", floor=3, sector="F3-E4", **door)

    # exit route: only the mapper verifies, anyone blocks. The first
    # verification of a segment has to say which storey it is part of.
    geom_a = dict(rect=[15.3, 12.35, 16.4, 14.31], z0=0.0, z1=1.5, climbs="north")
    geom_b = dict(rect=[13.36, 12.35, 14.46, 14.31], z0=1.5, z1=3.0, climbs="south")
    rec("exit_segment", "a2", seg="SE-F1F2-a", ok=True, storey=1, of=2, **geom_a)  # not the mapper
    rec("exit_segment", "a1", seg="SE-F1F2-a", ok=True)                  # no storey
    rec("exit_segment", "a1", seg="SE-F1F2-a", ok=True, storey=9, of=2)  # no such floor
    rec("exit_segment", "a1", seg="SE-F1F2-a", ok=True, storey=1)        # no count
    rec("exit_segment", "a1", seg="SE-F1F2-a", ok=True, storey=1, of=0)
    rec("exit_segment", "a1", seg="SE-F1F2-a", ok=True, storey=1, of=9)
    rec("exit_segment", "a1", seg="SE-F1F2-a", ok=True, storey=1, of=True)
    rec("exit_segment", "a1", seg="SE-F1F2-a", ok=True, storey=1.5, of=2)
    rec("exit_segment", "a1", seg="bad seg", ok=True, storey=1, of=2)    # not an id
    rec("exit_segment", "a1", seg="s" * 33, ok=True, storey=1, of=2)     # too long
    rec("exit_segment", "a1", seg="", ok=False)
    rec("exit_segment", "a1", seg=7, ok=False)
    rec("exit_segment", "a1", seg="SE-F1F2-a", ok=True, storey=1.0, of=2.0, **geom_a)
    rec("exit_portal", "b1", x=16.6, y=11.78, ox=1.0, oy=0.0)   # not the mapper
    rec("exit_portal", "a1", x=16.6, y=11.78, ox=1.0)           # no oy
    rec("exit_portal", "a1", x=16.6, y=None, ox=1.0, oy=0.0)
    rec("exit_door", "b1", floor=1, open=True, **door)          # not the mapper
    rec("exit_door", "a1", floor=1, open=True, **door)          # no way out yet
    rec("exit_portal", "a1", x=16.0, y=11.78, ox=1, oy=0)
    rec("exit_portal", "a1", x=16.6, y=11.78, ox=1.0, oy=0.0)   # the later word stands
    rec("exit_door", "a1", floor=1, open=False)                 # shut, position kept
    rec("exit_door", "a1", floor=1, open=1)                     # not `true`: shut
    rec("exit_door", "a1", floor=1, open=True, x=14.0, y=11.15, ix="0", iy=1.0)  # open, the old position stays
    rec("exit_door", "a1", floor=2, open=True)                  # open, but nobody knows where
    rec("exit_door", "a1", floor=2, open=True, **door)          # storey 1 is not known in full
    rec("exit_segment", "a1", seg="SE-F1F2-b", ok=True, storey=1, of=2,
        rect=[13.36, 12.35, 14.46], z0=1.5, z1=3.0, climbs="south")      # verified, bad shape dropped
    rec("exit_segment", "a1", seg="SE-F1F2-b", ok=True, storey=3, of=5, **geom_b)  # its storey stands
    rec("exit_segment", "a1", seg="SE-F1F2-b", ok=True, **{**geom_b, "climbs": "southwest"})  # too long
    rec("exit_segment", "a1", seg="SE-F1F2-b", ok=True, **{**geom_b, "z0": "1.5"})
    rec("exit_segment", "a1", seg="SE-F1F2-b", ok=True, **{**geom_b, "climbs": "\U00010000" * 8})
    rec("exit_segment", "a1", seg="SE-F1F2-b", ok=True, **{**geom_b, "climbs": "\U00010000" * 9})
    rec("exit_segment", "a1", seg="SE-F1F2-b", ok=True, **geom_b)
    rec("exit_segment", "a1", seg="SE-F9F9-a", ok=True)         # never placed in a storey
    rec("exit_segment", "a1", seg="SE-F2F3-a", ok=True, storey=2, of=2,
        **{**geom_a, "z0": 3, "z1": 4.5})
    rec("exit_segment", "a1", seg="SE-F2F3-b", ok=1, storey=2, of=2)    # not `true`: blocks
    rec("exit_door", "a1", floor=3.0, open=True, **door)
    rec("exit_door", "a1", floor=9, open=True, **door)          # no such floor
    rec("exit_segment", "a1", seg="SE-F2F3-b", ok=True, storey=2, of=2,
        **{**geom_b, "z0": 4.5, "z1": 6.0})
    rec("segment_traversed", "g1", seg="SE-F1F2-a")
    rec("segment_traversed", "a2", seg="SE-F1F2-b")             # not a robot
    rec("exit_blocked", "b1", seg="SE-F2F3-b", kind="smoke")
    rec("segment_traversed", "g1", seg="SE-F2F3-b")             # blocked
    rec("exit_segment", "a1", seg="SE-F2F3-b", ok=True)         # re-verified
    rec("exit_blocked", "ic", seg="not_seen_yet-1", kind="smoke")       # any id can be blocked
    rec("exit_blocked", "b1", seg="no such seg")
    rec("exit_blocked", "b1", seg=7)
    rec("exit_blocked", "b1")

    # zones: a take is granted whole or not at all, first in the log
    rec("zone_take", "a2", zones=["S1a"])                      # not a robot
    rec("zone_take", "ic", zones=["F1"])
    rec("zone_take", "g1", zones=["S1a", "F2"])
    rec("zone_take", "g2", zones=["F1", "S1a"])                # S1 is held, so no F1 either
    rec("zone_take", "g2", zones=["F1"])
    rec("zone_take", "g1", zones=["S1a", "F3"])                # what it holds does not stop it
    rec("zone_take", "g1", zones=["F1"])                        # held by g2
    rec("zone_take", "g2", zones=["F9"])                        # no such zone
    rec("zone_take", "g2", zones=[])
    rec("zone_take", "g2", zones="S1a")
    rec("zone_take", "g2", zones=["F1", 3])
    rec("zone_take", "g2", zones=["F1"] * 9)                    # too many
    rec("zone_take", "g2")
    rec("zone_free", "g2", zones=["S1a"])                      # not the holder
    rec("zone_free", "a2", zones=["S1a"])
    rec("zone_free", "g1", zones=["F2", "lobby"])               # a bad list frees nothing
    rec("zone_free", "g1", zones={"S1a": 1})
    rec("zone_free", "g1", zones=["S1a", "F1", "S1a"])        # frees its own, F1 stays with g2
    rec("zone_take", "g2", zones=["F1", "S1a", "F1"])

    # hazards: one witness is not enough, heat 1 is not enough, a robot is
    rec("sector_claim", "a3", sector="F2-A5")
    rec("hazard", "b1", seq=1, sector="F2-A5", heat=3)
    rec("hazard", "b1", seq=2, sector="F2-A5", heat=3)
    rec("hazard", "b2", seq=1, sector="F2-A5", heat=1)
    rec("hazard", "b2", seq=2, sector="F2-A5", heat=2.0)        # second witness
    rec("sector_claim", "a3", sector="F2-A5")                   # hot
    rec("hazard", "g2", seq=1, sector="F1-C1", heat=2)
    rec("hazard", "b1", seq=3, sector="F2-A6", heat="3")

    # the map: free then a wall in it, an overlap from a second agent, a
    # robot, and patches that must be dropped whole
    rec("map_patch", "a2", floor=2, free=[4051, 6, 4231, 6], occ=[4057, 1])
    rec("map_patch", "b1", floor=2, free=[4055, 4], occ=[4053, 2.0])   # 4057 stays a wall
    rec("map_patch", "g1", floor=1, free=[0, 3])
    rec("map_patch", "b1", floor=2, free=[32399, 1], occ=[0, 1])
    rec("map_patch", "b1", floor=2, free=[32399, 2])            # runs off the grid
    rec("map_patch", "b1", floor=2, free=[10, 1, 20])           # odd length
    rec("map_patch", "b1", floor=2, free=[10, 0])               # empty run
    rec("map_patch", "b1", floor=2, free=[10, 1], occ="x")      # bad list drops the good one
    rec("map_patch", "b1", floor=2, free=None)
    rec("map_patch", "b1", floor=9, free=[10, 1])               # no such floor
    rec("map_patch", "ic", floor=1, free=[10, 1])               # a console has no sensor
    rec("map_patch", "b1", floor=2, free=[-1, 2])

    # victims: bad reports, a find, a duplicate, sightings
    rec("victim_reported", "a2", seq=1, floor=3, sector="F2-C4", x=7.0, y=10.0, z=3.0)
    rec("victim_reported", "a2", seq=True, floor=2, sector="F2-C4", x=7.0, y=10.0, z=3.0)
    rec("victim_reported", "a2", seq=1, floor=2, sector="F2-C4", x="7", y=10.0, z=3.0)
    rec("victim_reported", "a2", seq=1, floor=2, sector="F2-C4", x=7.0, y=10.0, z=3.0)
    assert L[-1]["x"] == 7.0
    rec("victim_reported", "b1", seq=4.0, floor=2, sector="F2-C4", x=8.2, y=11.6, z=3.0)  # 2.0 m
    rec("victim_reported", "b3", seq=1, floor=2, sector="F2-D4", x=9.1, y=10.0, z=3.0)    # 2.1 m
    rec("victim_reported", "b3", seq=2, floor=3, sector="F3-D2", x=9.4, y=4.2, z=6.1)
    rec("victim_reported", "a3", seq=1, floor=1, sector="F1-E3", x=13.0, y=7.0, z=0.0)
    rec("victim_seen", "a2", victim="V-a2-1")                   # same witness
    rec("victim_seen", "a3", victim="V-b3-2")
    rec("victim_seen", "a3", victim="V-nobody-1")

    # search goes on, round the solid sector, towards the victims
    search("a2", "F2-C4")
    search("a3", "F2-E5")
    search("b1", "F2-D5")

    # rescue: only the fold's pairing takes effect
    rec("rescue_go", "g1", victim="V-b3-2")          # not the fold's pick
    rec("rescue_go", "a2", victim="V-a3-1")          # not a robot
    rec("rescue_go", "g1", victim="V-a3-1")
    rec("rescue_go", "g2", victim="V-a3-1")          # taken
    rec("rescue_go", "g2", victim="V-a2-1")          # V-b3-1 is one step nearer
    rec("rescue_go", "g2", victim="V-b3-1")
    rec("rescue_out", "g1", victim="V-a3-1")         # has not arrived
    rec("victim_absent", "g1", victim="V-a3-1")      # a3 invented it
    rec("rescue_arrived", "g2", victim="V-b3-1")
    rec("victim_absent", "g2", victim="V-b3-1")      # already reached
    rec("rescue_out", "g2", victim="V-b3-1")
    rec("rescue_go", "g1", victim="V-a2-1")

    # a3 invents a second victim and is distrusted for good
    search("a3", "F1-A2")
    rec("victim_reported", "a3", seq=2, floor=1, sector="F1-B2", x=4.0, y=4.0, z=0.0)
    rec("rescue_go", "g2", victim="V-a3-2")
    rec("victim_absent", "g2", victim="V-a3-2")
    rec("health", "a3", seq=1, ok=True)
    rec("sector_claim", "a3", sector="F1-A2")
    rec("victim_reported", "a3", seq=3, floor=1, sector="F1-A1", x=1.0, y=1.0, z=0.0)

    # health and the silence lease, across vendors and tiers
    rec("health", "b1", seq=1, ok=True)
    rec("health", "b1", seq=1, ok=False)             # stale
    rec("suspect", "g2", victim_agent="b1", seen_seq=0)          # beaconed since
    rec("suspect", "g2", victim_agent="b1", seen_seq=1)
    rec("sector_claim", "b1", sector="F2-C5")        # unhealthy
    rec("health", "b1", seq=2, ok=True)
    rec("sector_claim", "b1", sector="F2-D5")        # its sector was reopened
    rec("suspect", "a3", victim_agent="a2", seen_seq=0)          # distrusted proposer
    rec("zone_take", "g1", zones=["F2", "F3"])
    rec("health", "g1", seq=1, ok=False)             # robot fails mid-rescue, its zones are freed
    rec("zone_take", "g1", zones=["F2"])             # unhealthy
    rec("rescue_go", "g2", victim="V-a2-1")          # its victim is back in the queue

    # the exit mapper dies and the role passes to the drone that can act whose
    # last track is nearest where the exit was seen: a2, not b1 and not a3,
    # which is distrusted
    rec("health", "a1", seq=1, ok=False)
    rec("exit_blocked", "b2", seg="SE-F1F2-a", kind="heat")
    rec("exit_segment", "a1", seg="SE-F1F2-a", ok=True)         # no longer the mapper
    rec("exit_portal", "a1", x=0.0, y=0.0, ox=0.0, oy=-1.0)
    rec("exit_door", "a1", floor=2, open=False)
    rec("exit_segment", "a2", seg="SE-F1F2-a", ok=True)
    rec("exit_door", "a2", floor=3, open=True, x=14.1, y=11.15, ix=0.0, iy=1.0)
    rec("exit_portal", "a2", x=16.7, y=11.78, ox=1.0, oy=0.0)

    # a confirmed find that has moved is not held against its reporter
    rec("victim_reported", "b2", seq=1, floor=1, sector="F1-D2", x=10.0, y=4.0, z=0.0)
    rec("victim_seen", "a2", victim="V-b2-1")
    rec("rescue_go", "g2", victim="V-b2-1")
    rec("victim_absent", "g2", victim="V-b2-1")

    # finish the rescues
    rec("rescue_arrived", "g2", victim="V-a2-1")
    rec("rescue_out", "g2", victim="V-a2-1")
    rec("rescue_go", "g2", victim="V-b3-2")
    rec("rescue_arrived", "g2", victim="V-b3-2")
    rec("rescue_out", "g2", victim="V-b3-2")

    # garbage: unknown ops, wrong types, a stale epoch
    rec("frobnicate", "a2")
    rec("sector_claim", "a2", sector=None)
    rec("victim_seen", "a2", victim={"id": 1})
    rec("health", "a2", seq="7", ok=True)
    rec("exit_found", "a2")
    rec("exit_found", "a2", floor=[1], sector="F1-E4", x=1.0, y=1.0, ix=0.0, iy=1.0)
    rec("exit_segment", "a2", seg=None, ok=True, storey=1, of=1)
    rec("exit_segment", "a2", seg="SE-F1F2-a", ok=True, rect="15.3", z0=0.0, z1=1.5, climbs=7)
    rec("exit_door", "a2", floor=None, open=True)
    rec("exit_portal", "a2", x=[16.6], y=11.78, ox=1.0, oy=0.0)
    rec("zone_take", "g2", zones=[["S1a"]])
    # Robots do not meet head on in the stair, and a take can ask for room ahead.
    rec("zone_free", "g1", zones=["S1a", "S1b", "S2a", "S2b", "F1", "F2", "F3"])
    rec("zone_free", "g2", zones=["S1a", "S1b", "S2a", "S2b", "F1", "F2", "F3"])
    rec("zone_take", "g1", zones=["S1a", "S1b"], dir="up", clear=["S2a"])
    rec("zone_take", "g2", zones=["S2b", "S2a"], dir="down")       # towards g1 below it: refused
    rec("zone_take", "g1", zones=["S2a", "S2b"], dir="down")       # it is going up
    rec("zone_take", "g1", zones=["S2a", "S2b"], dir="up")
    rec("zone_free", "g1", zones=["S1a"])
    rec("zone_take", "g2", zones=["S1a"], dir="up", clear=["S1b"])  # no room ahead yet
    rec("zone_take", "g2", zones=["S1a"], dir="up", clear=[])       # an empty list is no list
    rec("zone_take", "g2", zones=["S1a"], dir="sideways")
    rec("zone_take", "g2", zones=["S1a"], dir=["up"])
    rec("zone_take", "g2", zones=["S1a"], dir="up", clear="S1b")
    rec("zone_free", "g1", zones=["S1b"])
    rec("zone_take", "g2", zones=["S1a"], dir="up", clear=["S1b"])  # follows it up
    rec("zone_free", "g1", zones=["S2a", "S2b"])
    rec("zone_free", "g2", zones=["S1a"])
    rec("zone_take", "g2", zones=["S1a"], dir="down")               # the stair is empty: either way
    rec("zone_take", "g1", zones=["S1b"])                           # no way given meets every other robot
    rec("zone_free", "g2", zones=["S1a"])
    # Landings are zones too, and the hall is the first storey's alone.
    rec("zone_take", "g1", zones=["S1h", "S1a", "S1m"], dir="up")
    rec("zone_take", "g2", zones=["S2h"], dir="up")
    rec("zone_take", "g2", zones=["S1t", "S2m"], dir="up")
    rec("zone_free", "g1", zones=["S1h", "S1a", "S1m", "S1b"])
    rec("zone_free", "g2", zones=["S1t", "S2m"])
    rec("zone_free", "g2", zones=None)
    # Opposite ways share the stair only while the two walk apart.
    rec("zone_take", "g1", zones=["S2a", "S2m"], dir="up")
    rec("zone_take", "g2", zones=["S2t"], dir="down")               # above g1, coming at it: refused
    rec("zone_take", "g2", zones=["S1t", "S1b"], dir="down")        # below g1, going away
    rec("zone_take", "g1", zones=["S2b"], dir="up")                 # and g1 goes on up
    rec("zone_take", "g1", zones=["S1m"], dir="up")                 # not back towards g2
    rec("zone_take", "g2", zones=["S1m", "S1a", "S1h"], dir="down")
    rec("zone_free", "g1", zones=["S2a", "S2m", "S2b"])
    rec("zone_take", "g1", zones=["S1h"], dir="up")                 # held
    rec("zone_free", "g2", zones=["S1t", "S1b", "S1m", "S1a"])
    rec("zone_take", "g1", zones=["S1a"], dir="up")                 # g2 in the hall, below: going apart
    rec("zone_take", "g2", zones=["S1a"], dir="down")
    rec("zone_free", "g1", zones=["S1a"])
    rec("zone_free", "g2", zones=["S1h"])
    # Going the same way, the one in front has the stair, whoever asked first.
    rec("health", "g1", seq=2, ok=True)                             # g1 back, for these
    rec("zone_free", "g2", zones=["S1a"])
    rec("zone_take", "g2", zones=["S2t", "S2b", "S2m", "S2a"], dir="down")
    rec("zone_take", "g2", zones=["S1t", "S1b"], dir="down")        # all the way past the second floor
    rec("zone_take", "g1", zones=["S1t", "S1b", "S1m"], dir="up")   # up towards g2 coming down: refused
    rec("zone_take", "g1", zones=["S1t", "S1b"], dir="down")        # in front of g2: it has them
    rec("zone_free", "g2", zones=["S2t", "S2b"])
    rec("zone_take", "g1", zones=["S1m", "S1a"], dir="down")
    rec("zone_free", "g1", zones=["S1t", "S1b"])
    rec("zone_take", "g2", zones=["S1t", "S1b"], dir="down")        # follows it down
    rec("zone_free", "g2", zones=["S2m", "S2a"])
    rec("zone_free", "g1", zones=["S1m"])
    rec("zone_take", "g2", zones=["S1m"], dir="down")
    rec("zone_take", "g2", zones=["S1a"], dir="down")               # g1 is in front: refused
    rec("zone_take", "g1", zones=["S1m"], dir="down")               # behind g1: refused
    rec("zone_free", "g1", zones=["S1a"])
    rec("zone_free", "g2", zones=["S1t", "S1b", "S1m"])
    rec("zone_take", "g1", zones=["S1h", "S1a", "S1m", "S1b", "S1t", "S2a"], dir="up")
    rec("zone_take", "g2", zones=["S1t", "S2a"], dir="up")           # above g1, going up: it has them
    rec("zone_take", "g2", zones=["S1b"], dir="up")                  # but not what is behind it
    rec("zone_free", "g1", zones=["S1h", "S1a"])
    rec("zone_take", "g2", zones=["S2b"], dir="up")
    rec("zone_free", "g2", zones=["S1t", "S2a", "S2b"])
    rec("zone_free", "g1", zones=["S1m", "S1b"])
    rec("health", "g1", seq=3, ok=False)
    rec("sector_claim", "a2", epoch=3, sector="F3-A1")

    # reset: a new epoch starts empty, and the old epoch's records are ignored
    rec("reset", epoch=1)
    rec("hello", "a2", epoch=1, vendor="A", kind="drone", role="searcher")
    rec("sector_claim", "a2", epoch=1, sector="F1-A1")
    rec("sector_claim", "a2", epoch=0, sector="F1-B1")
    rec("reset", epoch=1)

    # a second mission. Until a drone has seen a floor's exit door, a victim
    # on it counts floors only and adds no priority sectors.
    rec("reset", epoch=2)

    def rec2(op, agent, **kw):
        rec(op, agent, epoch=2, **kw)

    rec2("hello", "a1", vendor="A", kind="drone", role="exit_mapper")
    rec2("hello", "b1", vendor="B", kind="drone", role="searcher")
    rec2("hello", "g1", vendor="G", kind="robot", role="rescue")
    rec2("victim_reported", "b1", seq=1, floor=3, sector="F3-A1", x=1.0, y=1.0, z=6.0)
    rec2("victim_reported", "b1", seq=2, floor=3, sector="F3-E5", x=13.5, y=13.0, z=6.0)  # a tie, so the earlier report
    rec2("exit_found", "b1", floor=3, sector="F3-E4", x=14.0, y=11.15, ix=0.0, iy=1.0)   # now the nearer one
    rec2("exit_portal", "a1", x=16.6, y=11.78, ox=1.0, oy=0.0)  # nobody has seen an exit: no mapper
    rec2("exit_spotted", "b1", x=16.6, y=11.78, ox=1.0, oy=0.0)  # b1 maps
    rec2("hello", "a3", vendor="A", kind="drone", role="searcher")
    rec2("track", "a3", x=15.0, y=12.0, z=1.2, vx=0.0, vy=0.0, vz=0.0, gx=15.0, gy=12.0, gz=1.2)
    rec2("health", "b1", seq=1, ok=False)                       # a3 is nearer the door than a1, which has no track
    rec2("health", "b1", seq=2, ok=True)                        # back, but the role stays with a3
    rec2("exit_portal", "b1", x=16.6, y=11.78, ox=1.0, oy=0.0)  # not the mapper any more
    rec2("zone_take", "g1", zones=["S1a", "F1", "F2", "F3"])

    # the stair, storey by storey. A floor is usable when the storeys below
    # it are known in full, whatever the floors below it say.
    rec2("exit_portal", "a3", x=16.6, y=11.78, ox=1.0, oy=0.0)
    rec2("exit_door", "a3", floor=3, open=True, x=14.0, y=11.15, ix=0.0, iy=1.0)
    rec2("exit_segment", "a3", seg="s1", ok=True, storey=1, of=1)
    rec2("exit_segment", "a3", seg="s2", ok=True, storey=2, of=2)       # one of two
    rec2("exit_segment", "a3", seg="t2", ok=True, storey=2, of=5)       # the count of the first id stands
    rec2("exit_segment", "a3", seg="t2", ok=False)
    rec2("exit_segment", "a3", seg="t2", ok=True)
    rec2("exit_segment", "a3", seg="s1b", ok=True, storey=1, of=1)      # more than the storey has

    # a robot that reports two victims nobody finds is distrusted, and its
    # zones are freed
    rec2("hello", "g2", vendor="G", kind="robot", role="rescue")
    rec2("zone_free", "g1", zones=["F1"])
    rec2("zone_take", "g2", zones=["F1"])
    rec2("rescue_go", "g1", victim="V-b1-2")
    rec2("rescue_arrived", "g1", victim="V-b1-2")
    rec2("rescue_out", "g1", victim="V-b1-2")
    for seq in (1, 2):
        rec2("victim_reported", "g2", seq=seq, floor=1, sector="F1-B2", x=4.0, y=4.0, z=0.0)
        rec2("rescue_go", "g1", victim=f"V-g2-{seq}")
        rec2("victim_absent", "g1", victim=f"V-g2-{seq}")
    return L


def main():
    log = build_log()
    st = SarState()
    snapshots = [canonical_snapshot(st)]          # index 0 = before any record
    for r in log:
        st.apply(r)
        snapshots.append(canonical_snapshot(st))

    doc = {
        "_comment": ("Cross-language fold contract for simulation 4. "
                     "Generated by fixtures/gen_sar_conformance.py and "
                     "replayed by nodes/test_sar_fsm.py and "
                     "viewer/sar_fold.test.js. snapshots[0] is the initial "
                     "state and snapshots[i+1] is the state after log[i]."),
        "building": {
            "floors": SITE.floors, "cols": SITE.cols, "rows": SITE.rows,
        },
        "dispatch_on": st.dispatch_on,
        "log": log,
        "snapshots": snapshots,
    }
    with open(OUT, "w") as f:
        json.dump(doc, f, indent=1, sort_keys=True)
        f.write("\n")
    print(f"wrote {OUT}: {len(log)} records, {len(snapshots)} snapshots")
    return st, snapshots


if __name__ == "__main__":
    main()
