"""Unit tests for sar_fsm, the consensus-coordinated search and rescue fold.

Runs on any host with plain python3:  python3 test_sar_fsm.py

Core property, same as the first three simulations: feeding the same
consensus-ordered record log to N independent SarState instances yields
identical derived state on all of them. Here the N instances stand for two
drone vendors, the ground robots and the viewer.

The rest of the file takes the rules one at a time, then replays the fault
cases from the test matrix (a dead drone, a drone that invents a victim, a
drone that hides one, a drone that reports fire everywhere, smoke in the exit
stair, a dead exit mapper) at the level of the fold.
"""

import json
import os
import sys

from sar_fsm import (DONE, EXTRACTING, PLAZA, SEARCHING, SURVEYING, Building,
                     SarState, canonical_snapshot, decode, encode)

FLEET = [
    ("a1", "A", "drone", "searcher"),
    ("a2", "A", "drone", "searcher"),
    ("a3", "A", "drone", "searcher"),
    ("b1", "B", "drone", "searcher"),
    ("b2", "B", "drone", "searcher"),
    ("b3", "B", "drone", "searcher"),
    ("g1", "G", "robot", "rescue"),
    ("g2", "G", "robot", "rescue"),
]
HELLOS = [{"op": "hello", "agent": a, "vendor": v, "kind": k, "role": r}
          for a, v, k, r in FLEET]
ALL_SEGS = ["SE-F1F2-a", "SE-F1F2-b", "SE-F2F3-a", "SE-F2F3-b"]

# What the four drones that fly the outside report: an opening is
# [x, y, nx, ny, foot, head, width, floor height seen through it].
SOUTH = [[5.0, 0.0, 0.0, -1.0, 3.9, 5.4, 1.0, 3.0], [5.0, 0.0, 0.0, -1.0, 6.9, 8.4, 1.0, 6.0],
         [8.45, 0.0, 0.0, -1.0, 0.0, 2.1, 1.8, 0.0], [11.3, 0.0, 0.0, -1.0, 3.9, 5.4, 1.0, 3.0],
         [11.3, 0.0, 0.0, -1.0, 6.9, 8.4, 1.0, None]]
EAST = [[16.8, 11.8, 1.0, 0.0, 0.0, 2.1, 0.9, 0.0]]


def side(agent, name):
    return {"op": "facade_claim", "agent": agent, "side": name}


def facade(agent, name, openings=(), top=9.6):
    return {"op": "facade", "agent": agent, "side": name, "top": top,
            "openings": [list(o) for o in openings]}


SURVEY = [side("a2", "S"), side("a3", "E"), side("b1", "N"), side("b2", "W"),
          facade("b2", "W", top=0.0), facade("a2", "S", SOUTH), facade("a3", "E", EAST),
          facade("b1", "N")]


# a1 sees the door out from outside, first, and so maps the exit.
SPOT = {"op": "exit_spotted", "agent": "a1", "x": 16.6, "y": 11.78, "ox": 1.0, "oy": 0.0}


def state(log=(), survey=True, spotted=True, **kw):
    """A fold with the fleet in its roster, a1 the exit mapper and, unless
    the test is about the survey itself, the survey of the outside already
    in: three floors."""
    st = SarState(**kw)
    for rec in HELLOS + [SPOT] * spotted + (SURVEY if survey else []) + list(log):
        st.apply(rec)
    return st


def feed(st, *log):
    for rec in log:
        st.apply(rec)
    return st


def claim(agent, sector):
    return {"op": "sector_claim", "agent": agent, "sector": sector}


def searched(agent, sector):
    return {"op": "sector_searched", "agent": agent, "sector": sector,
            "free_frac": 0.7, "map_digest": "00"}


def search(agent, sector):
    return [claim(agent, sector), searched(agent, sector)]


def report(agent, seq, sector, x, y, floor=None, z=0.0):
    floor = int(sector[1]) if floor is None else floor
    return {"op": "victim_reported", "agent": agent, "seq": seq,
            "floor": floor, "sector": sector, "x": x, "y": y, "z": z}


DOOR = {"x": 14.0, "y": 11.15, "ix": 0.0, "iy": 1.0}
PORTAL = {"x": 16.6, "y": 11.78, "ox": 1.0, "oy": 0.0}


def found(agent, floor, sector=None, **at):
    """A drone saw the floor's exit stair door, in column E row 4 unless the
    test says otherwise."""
    return {"op": "exit_found", "agent": agent, "floor": floor,
            "sector": sector or f"F{floor}-E4", **{**DOOR, **at}}


def segment(seg, mapper="a1", **kw):
    """The mapper verifies a segment and says where it is. The two flights
    of a storey are named SE-F{n}F{n+1}-a and -b."""
    storey, second = int(seg[4]), seg.endswith("b")
    z0 = (storey - 1) * 3.0 + (1.5 if second else 0.0)
    return {"op": "exit_segment", "agent": mapper, "seg": seg, "ok": True,
            "storey": storey, "of": 2,
            "rect": [13.36, 12.35, 14.46, 14.31] if second
            else [15.3, 12.35, 16.4, 14.31],
            "z0": z0, "z1": z0 + 1.5, "climbs": "south" if second else "north",
            **kw}


def door(floor, mapper="a1", **kw):
    return {"op": "exit_door", "agent": mapper, "floor": floor, "open": True,
            **DOOR, **kw}


def portal(mapper="a1"):
    return {"op": "exit_portal", "agent": mapper, **PORTAL}


def exit_ready(floor, mapper="a1"):
    """The mapper says where the way out is, verifies the stair up to
    `floor` and opens that floor's door."""
    return ([portal(mapper)]
            + [segment(s, mapper) for s in ALL_SEGS if int(s[4]) < floor]
            + [door(floor, mapper)])


def take(agent, *zones):
    return {"op": "zone_take", "agent": agent, "zones": list(zones)}


def free(agent, *zones):
    return {"op": "zone_free", "agent": agent, "zones": list(zones)}


def victim(st, vid):
    return next(v for v in canonical_snapshot(st)["victims"] if v["id"] == vid)


# ---- building ----

def test_sector_ids():
    assert PLAZA.sectors()[:3] == ["F1-A1", "F1-B1", "F1-C1"]
    assert PLAZA.sectors(2)[-1] == "F2-F6" and len(PLAZA.sectors()) == 108
    assert PLAZA.parse("F3-D2") == (3, 3, 1)
    for bad in ("F4-A1", "F2-G1", "F2-A7", "F2-A0", "F2-A01", "F2A1", "", None, 7):
        assert PLAZA.parse(bad) is None, bad
    print("ok  sector_ids")


# ---- the survey of the outside ----

def test_floors_come_with_a_side_that_shows_every_floor():
    st = state(survey=False)
    assert st.phase == SURVEYING and st.building.floors == []
    feed(st, claim("a2", "F1-A1"), report("a2", 1, "F1-A1", 1.0, 1.0))
    assert st.sector_claims == {} and st.victims == [], "a sector on a floor nobody has found"
    # The west side shows nothing, so no floors yet.
    feed(st, *SURVEY[:5])
    assert st.building.floors == [] and st.phase == SURVEYING
    # The south side shows the ground floor and two more, evenly spaced, and
    # one more storey comes to the top of its wall: that is every floor. The
    # drones can go in while east and north are still being flown.
    feed(st, SURVEY[5])
    snap = canonical_snapshot(st)
    assert snap["floors"] == [1, 2, 3] and snap["levels"] == [0.0, 3.0, 6.0]
    assert snap["phase"] == SEARCHING and snap["facade_claims"] == {"E": "a3", "N": "b1"}
    assert [len(snap["openings"][f]) for f in ("1", "2", "3")] == [1, 2, 2]
    assert sorted(st.map) == [1, 2, 3]
    feed(st, claim("a2", "F3-A1"))
    assert st.sector_claims == {"F3-A1": "a2"}
    # A side that comes in later adds its openings to the floors there are.
    feed(st, *SURVEY[6:])
    snap = canonical_snapshot(st)
    assert snap["floors"] == [1, 2, 3] and snap["levels"] == [0.0, 3.0, 6.0]
    # Each opening is on the highest floor not above its foot, the one with
    # no floor seen through it too.
    assert [len(snap["openings"][f]) for f in ("1", "2", "3")] == [2, 2, 2]
    assert snap["openings"]["3"][1] == [11.3, 0.0, 0.0, -1.0, 6.9, 8.4, 1.0]
    assert st.sector_claims == {"F3-A1": "a2"}, "a later side took a claim away"
    print("ok  floors_come_with_a_side_that_shows_every_floor")


def test_no_floors_from_a_side_that_misses_one():
    # The south side shows the ground floor and the third, not the second:
    # two storeys of 6 m with a 9.6 m wall do not add up, so a floor may be
    # missing, and the floors wait for all four sides.
    gap = [o for o in SOUTH if o[7] != 3.0]
    st = state([side("a2", "S"), facade("a2", "S", gap)], survey=False)
    assert st.building.floors == [] and st.phase == SURVEYING
    # Nor from a side that shows one floor alone, or whose top is well
    # above one more storey on its highest floor.
    st = state([side("a2", "S"), facade("a2", "S", [o for o in SOUTH if o[7] == 0.0])], survey=False)
    assert st.building.floors == []
    st = state([side("a2", "S"), facade("a2", "S", SOUTH, top=12.5)], survey=False)
    assert st.building.floors == []
    # With all four in, the floors are made from what was seen.
    st = state([side("a2", "S"), facade("a2", "S", gap), side("a3", "E"), facade("a3", "E", EAST),
                side("b1", "N"), facade("b1", "N"), side("b2", "W"), facade("b2", "W", top=0.0)],
               survey=False)
    assert st.levels == [0.0, 6.0] and st.building.floors == [1, 2]
    # A floor between two that have numbers is no new floor.
    st = state([side("a2", "S"), facade("a2", "S", SOUTH),
                side("a3", "E"), facade("a3", "E", EAST + [[16.8, 5.0, 1.0, 0.0, 4.6, 6.0, 1.0, 4.5]])],
               survey=False)
    assert st.levels == [0.0, 3.0, 6.0] and st.building.floors == [1, 2, 3]
    assert len(st.openings[2]) == 3
    print("ok  no_floors_from_a_side_that_misses_one")


def test_one_side_per_drone_and_only_the_holder_reports():
    st = state([side("a2", "S"), side("a3", "S"), side("a2", "E"), side("g1", "N"),
                side("a3", "X"), facade("a3", "S", SOUTH)], survey=False)
    assert st.facade_claims == {"S": "a2"} and st.facades == {}
    feed(st, facade("a2", "S", [[1.0, 0.0, 0.0, -1.0, "low", 2.0, 1.0, 0.0]]),
         facade("a2", "S", [[1.0, 0.0]]), facade("a2", "S", SOUTH * 7))
    assert st.facades == {}, "a facade with a bad opening, or too many, was taken"
    feed(st, facade("a2", "S", SOUTH), side("a3", "S"), facade("a2", "S"))
    assert st.facades["S"]["by"] == "a2" and len(st.facades["S"]["openings"]) == 5
    assert st.facade_claims == {}, "a side that is in was claimed again"
    print("ok  one_side_per_drone")


def test_a_dead_drone_gives_its_side_back():
    st = state([side("a2", "S"), {"op": "health", "agent": "a2", "seq": 1, "ok": False},
                side("a3", "S")], survey=False)
    assert st.facade_claims == {"S": "a3"}
    print("ok  dead_drone_gives_its_side_back")


def test_floors_are_the_distinct_heights():
    # Heights within a metre of each other are one floor, the lowest of
    # them. An opening below every floor is on none.
    walls = [[1.0, 0.0, 0.0, -1.0, 4.0, 5.5, 1.0, 3.0], [3.0, 0.0, 0.0, -1.0, 4.0, 5.5, 1.0, 3.05],
             [5.0, 0.0, 0.0, -1.0, 7.0, 8.5, 1.0, 6.1], [7.0, 0.0, 0.0, -1.0, 0.5, 2.0, 1.0, None]]
    st = state([side("a2", "S"), facade("a2", "S", walls), side("a2", "E"), facade("a2", "E"),
                side("a2", "N"), facade("a2", "N"), side("a2", "W"), facade("a2", "W")], survey=False)
    assert st.levels == [3.0, 6.1] and st.building.floors == [1, 2]
    assert [len(st.openings[f]) for f in (1, 2)] == [2, 1]
    # A side with nothing to find still has to be flown before the floors
    # are made, and with no opening seen at all there is nothing to search.
    st = state([rec for s_ in "SENW" for rec in (side("a2", s_), facade("a2", s_))], survey=False)
    assert st.building.floors == [] and st.phase == DONE
    print("ok  floors_are_the_distinct_heights")


def test_tracks_keep_the_latest_and_go_with_a_dead_drone():
    def track(agent, **kw):
        return {"op": "track", "agent": agent, "x": 1.0, "y": 2.0, "z": 3.0,
                "vx": 0.0, "vy": 0.0, "vz": 0.0, "gx": 4.0, "gy": 2.0, "gz": 3.0, **kw}
    st = state([track("a2"), track("a2", x=1.5, vx=1.0), track("g1"), track("b1", z="up"),
                track("b2")], survey=False)
    assert st.tracks == {"a2": [1.5, 2.0, 3.0, 1.0, 0.0, 0.0, 4.0, 2.0, 3.0],
                         "b2": [1.0, 2.0, 3.0, 0.0, 0.0, 0.0, 4.0, 2.0, 3.0]}
    feed(st, {"op": "health", "agent": "b2", "seq": 1, "ok": False})
    assert list(st.tracks) == ["a2"], "a dead drone's track was kept"
    print("ok  tracks")


# ---- roster ----

def test_only_roster_agents_act_and_first_hello_wins():
    st = SarState()
    feed(st, claim("a2", "F2-C3"))
    assert st.sector_claims == {}, "an agent outside the roster acted"
    st = state([{"op": "hello", "agent": "b2", "vendor": "A", "kind": "drone",
                 "role": "exit_mapper"}])
    assert st.roster["b2"] == {"vendor": "B", "kind": "drone", "role": "searcher"}
    print("ok  roster")


# ---- sector claims ----

def test_exclusive_claim_first_wins():
    st = state([claim("a2", "F2-C3"), claim("b1", "F2-C3")])
    assert st.sector_claims == {"F2-C3": "a2"}
    print("ok  exclusive_claim_first_wins")


def test_one_sector_per_drone():
    st = state([claim("a2", "F2-C3"), claim("a2", "F2-C4")])
    assert st.sector_claims == {"F2-C3": "a2"}
    print("ok  one_sector_per_drone")


def test_robot_cannot_claim_a_sector():
    st = state([claim("g1", "F1-A1")])
    assert st.sector_claims == {}
    print("ok  robot_cannot_claim")


def test_only_the_holder_credits_a_sector():
    st = state([claim("a2", "F2-C3"), searched("b1", "F2-C3")])
    assert st.searched == {} and st.sector_claims == {"F2-C3": "a2"}
    feed(st, searched("a2", "F2-C3"))
    assert st.searched == {"F2-C3": "a2"} and st.sector_claims == {}
    feed(st, claim("b1", "F2-C3"))
    assert st.sector_claims == {}, "a searched sector was claimed again"
    print("ok  only_holder_credits")


def test_solid_and_release():
    st = state([claim("a2", "F2-A1"),
                {"op": "sector_solid", "agent": "a2", "sector": "F2-A1"},
                claim("a2", "F2-B1"),
                {"op": "sector_release", "agent": "a2", "sector": "F2-B1",
                 "reason": "blocked"},
                claim("b1", "F2-B1"), claim("b2", "F2-A1")])
    assert st.solid == {"F2-A1": "a2"}
    assert st.sector_claims == {"F2-B1": "b1"}
    print("ok  solid_and_release")


def test_floor_transit_moves_the_drone_and_drops_its_claim():
    st = state([claim("b1", "F2-C3"),
                {"op": "floor_transit", "agent": "b1", "from": 2, "to": 3,
                 "via": "window:F3-W-S2"}])
    assert st.floor_of == {"b1": 3} and st.sector_claims == {}
    feed(st, {"op": "floor_transit", "agent": "b1", "from": 3, "to": 9})
    assert st.floor_of == {"b1": 3}
    print("ok  floor_transit")


def test_battery_lease():
    st = state([claim("b2", "F1-A1"), {"op": "rtb", "agent": "b2"},
                claim("b2", "F1-B1")])
    assert st.sector_claims == {} and st.grounded == {"b2"}
    feed(st, {"op": "ready", "agent": "b2"}, claim("b2", "F1-B1"))
    assert st.sector_claims == {"F1-B1": "b2"}
    print("ok  battery_lease")


# ---- victims ----

def test_find_is_one_victim_on_every_peer():
    st = state([report("b3", 4, "F3-D2", 9.4, 4.2, z=6.1)])
    v = victim(st, "V-b3-4")
    assert v["status"] == "reported" and v["witnesses"] == ["b3"]
    assert st.phase == EXTRACTING
    print("ok  find_is_one_victim")


def test_nearby_report_is_a_sighting_not_a_second_victim():
    st = state([report("b3", 4, "F3-D2", 9.4, 4.2),
                report("a3", 1, "F3-D2", 10.6, 4.9),     # 1.39 m away
                report("a3", 2, "F2-D2", 9.4, 4.2),      # same spot, floor 2
                report("a2", 1, "F3-D2", 11.5, 4.2)])    # 2.1 m away
    ids = [v["id"] for v in canonical_snapshot(st)["victims"]]
    assert ids == ["V-b3-4", "V-a3-2", "V-a2-1"], ids
    v = victim(st, "V-b3-4")
    assert v["witnesses"] == ["a3", "b3"] and v["status"] == "confirmed"
    print("ok  nearby_report_is_a_sighting")


def test_bad_victim_reports_are_ignored():
    st = state([report("b3", 4, "F3-D2", 9.4, 4.2, floor=2),   # floor mismatch
                report("b3", 5, "F9-D2", 9.4, 4.2),
                {**report("b3", 6, "F3-D2", 9.4, 4.2), "x": "9.4"},
                {**report("b3", 7, "F3-D2", 9.4, 4.2), "y": float("nan")},
                {**report("b3", 8, "F3-D2", 9.4, 4.2), "seq": True}])
    assert st.victims == []
    print("ok  bad_victim_reports_ignored")


def test_same_reporter_twice_does_not_confirm():
    st = state([report("b3", 4, "F3-D2", 9.4, 4.2),
                {"op": "victim_seen", "agent": "b3", "victim": "V-b3-4"}])
    assert victim(st, "V-b3-4")["status"] == "reported"
    print("ok  same_reporter_twice_does_not_confirm")


# ---- exit route ----

def test_exit_usable_needs_every_segment_and_the_door():
    st = state()
    snap = canonical_snapshot(st)
    assert snap["exit_usable"] == [] and snap["exit_mapper"] == "a1"
    feed(st, *exit_ready(1))
    assert canonical_snapshot(st)["exit_usable"] == [1]
    feed(st, *exit_ready(2))
    assert canonical_snapshot(st)["exit_usable"] == [1, 2]
    feed(st, segment("SE-F2F3-a"), segment("SE-F2F3-b"))
    assert not st.exit_usable(3), "usable without the floor-3 door"
    feed(st, door(3))
    assert st.exit_usable(3)
    print("ok  exit_usable")


def test_exit_found_first_report_per_floor_wins():
    st = state([found("b2", 2), found("a3", 2, "F2-D4", x=11.0)])
    assert st.exit_seen == {2: {"sector": "F2-E4", **DOOR, "by": "b2"}}
    assert st.exit_sector(2) == (4, 3) and st.exit_sector(3) is None
    feed(st, found("a3", 3, "F3-D4", x=11.0))
    assert st.exit_seen[3]["by"] == "a3" and st.exit_sector(3) == (3, 3)
    # A report opens nothing.
    snap = canonical_snapshot(st)
    assert snap["exit_usable"] == [] and snap["exit_doors"] == {}
    assert snap["exit_seen"]["2"] == {"by": "b2", "ix": 0.0, "iy": 1.0,
                                      "sector": "F2-E4", "x": 14.0, "y": 11.15}
    print("ok  exit_found_first_wins")


def test_bad_exit_found_reports_are_ignored():
    st = state([found("g1", 2),                         # a robot
                found("ic", 2),                         # not in the roster
                found("b2", 2, "F3-E4"),                # floor mismatch
                found("b2", 2, "F2-G4"),                # outside the grid
                found("b2", 9, "F9-E4"),                # no such floor
                found("b2", "2"),
                found("b2", 2, x="14"),
                found("b2", 2, iy=float("inf")),
                found("b2", 2, ix=True),
                {k: v for k, v in found("b2", 2).items() if k != "y"},
                {k: v for k, v in found("b2", 2).items() if k != "sector"}])
    assert st.exit_seen == {}
    feed(st, found("b2", 2.0, "F2-E4", x=14))
    assert st.exit_seen[2]["x"] == 14 and st.exit_seen[2]["by"] == "b2"
    print("ok  bad_exit_found_ignored")


def test_first_verification_of_a_segment_names_its_storey():
    bare = {"op": "exit_segment", "agent": "a1", "seg": "SE-F1F2-a", "ok": True}
    st = state([bare, {**bare, "storey": 1}, {**bare, "of": 2},
                {**bare, "storey": 9, "of": 2}, {**bare, "storey": 1, "of": 0},
                {**bare, "storey": 1, "of": 9}, {**bare, "storey": 1.5, "of": 2},
                {**bare, "storey": True, "of": 2}, {**bare, "storey": 1, "of": "2"},
                {**bare, "seg": "bad seg", "storey": 1, "of": 2},
                {**bare, "seg": "s" * 33, "storey": 1, "of": 2},
                {**bare, "seg": "", "storey": 1, "of": 2}])
    assert st.exit_verified == set() and st.exit_segs == {}
    # Without geometry the segment is verified and has no shape yet.
    feed(st, {**bare, "storey": 1, "of": 8})
    assert st.exit_verified == {"SE-F1F2-a"} and st.exit_geom == {}
    assert st.exit_segs == {"SE-F1F2-a": {"storey": 1, "of": 8}}
    # Later verifications need no storey, and cannot move the segment.
    feed(st, {"op": "exit_blocked", "agent": "g1", "seg": "SE-F1F2-a"}, bare)
    assert st.exit_blocked == set()
    feed(st, segment("SE-F1F2-a", storey=2, of=1))
    assert st.exit_segs == {"SE-F1F2-a": {"storey": 1, "of": 8}}
    assert st.exit_geom == {"SE-F1F2-a": [15.3, 12.35, 16.4, 14.31, 0.0, 1.5, "north"]}
    # Bad geometry leaves the shape alone. The segment is still verified.
    feed(st, segment("SE-F1F2-a", rect=[1.0, 2.0, 3.0]),
         segment("SE-F1F2-a", rect=[1.0, 2.0, 3.0, "4"]),
         segment("SE-F1F2-a", z1=None), segment("SE-F1F2-a", climbs="northwest"),
         segment("SE-F1F2-a", climbs=1))
    assert st.exit_geom["SE-F1F2-a"][:4] == [15.3, 12.35, 16.4, 14.31]
    assert st.exit_geom["SE-F1F2-a"][6] == "north"
    # Anything but ok=true blocks, even a segment nobody has placed.
    feed(st, {**bare, "ok": 1}, {**bare, "seg": "other", "ok": False})
    assert st.exit_blocked == {"SE-F1F2-a", "other"}
    assert st.exit_verified == {"SE-F1F2-a"} and "other" not in st.exit_segs
    print("ok  first_verification_names_the_storey")


def test_exit_usable_needs_the_portal_and_a_complete_storey():
    st = state([segment("SE-F1F2-a"), segment("SE-F1F2-b"), door(1), door(2)])
    assert canonical_snapshot(st)["exit_usable"] == [], "usable with no way out"
    feed(st, {**portal("b1")}, {**portal(), "oy": "0"},
         {k: v for k, v in portal().items() if k != "x"})
    assert st.exit_out is None, "a bad exit_portal took effect"
    feed(st, portal())
    assert st.exit_out == [16.6, 11.78, 1.0, 0.0]
    assert canonical_snapshot(st)["exit_usable"] == [1, 2]
    # One of two segments is not a storey, and neither is three of two.
    st = state([portal(), segment("SE-F1F2-a"), door(2)])
    assert st.exit_segments(2) is None and not st.exit_usable(2)
    feed(st, segment("SE-F1F2-b"))
    assert st.exit_segments(2) == ["SE-F1F2-a", "SE-F1F2-b"] and st.exit_usable(2)
    feed(st, segment("SE-F1F2-c"))
    assert st.exit_segments(2) is None and not st.exit_usable(2)
    # The ground floor needs no segment, but it does need its door.
    assert st.exit_segments(1) == [] and not st.exit_usable(1)
    feed(st, door(1))
    assert st.exit_usable(1)
    print("ok  exit_usable_portal_and_storey")


def test_exit_door_position():
    bare = {"op": "exit_door", "agent": "a1", "floor": 2, "open": True}
    st = state([portal(), segment("SE-F1F2-a"), segment("SE-F1F2-b"), bare,
                {**bare, **DOOR, "ix": "0"}])
    assert st.exit_doors == {2: True} and st.exit_door_at == {}
    assert not st.exit_usable(2), "usable with no door position"
    feed(st, door(2))
    assert st.exit_door_at == {2: [14.0, 11.15, 0.0, 1.0]} and st.exit_usable(2)
    # Shutting the door keeps its position.
    feed(st, {**bare, "open": False})
    assert st.exit_door_at == {2: [14.0, 11.15, 0.0, 1.0]} and not st.exit_usable(2)
    feed(st, bare)
    assert st.exit_usable(2)
    print("ok  exit_door_position")


def test_only_the_mapper_verifies_but_anyone_blocks():
    st = state([segment(s, "a2") for s in ALL_SEGS]
               + [door(2, "b1"), portal("a2")])
    assert st.exit_verified == set() and st.exit_doors == {}
    assert st.exit_out is None
    feed(st, *exit_ready(3), *exit_ready(2))
    assert st.exit_usable(3)
    feed(st, {"op": "exit_blocked", "agent": "b1", "seg": "SE-F2F3-b",
              "kind": "smoke"})
    assert st.exit_usable(2) and not st.exit_usable(3)
    # A robot cannot corroborate a blocked segment, and only the mapper
    # reopens it.
    feed(st, {"op": "segment_traversed", "agent": "g1", "seg": "SE-F2F3-b"},
         {"op": "exit_segment", "agent": "a2", "seg": "SE-F2F3-b", "ok": True})
    assert "SE-F2F3-b" not in st.exit_traversed and not st.exit_usable(3)
    feed(st, {"op": "exit_segment", "agent": "a1", "seg": "SE-F2F3-b", "ok": True},
         {"op": "segment_traversed", "agent": "g1", "seg": "SE-F2F3-b"})
    assert st.exit_usable(3) and st.exit_traversed == {"SE-F2F3-b"}
    # Any valid id can be blocked, seen or not. A bad one cannot.
    feed(st, {"op": "exit_blocked", "agent": "g2", "seg": "SE-F3F4-a"},
         {"op": "exit_blocked", "agent": "b1", "seg": "no such seg"},
         {"op": "exit_blocked", "agent": "b1", "seg": 7})
    assert st.exit_blocked == {"SE-F3F4-a"}
    print("ok  mapper_verifies_anyone_blocks")


def track(agent, x, y):
    return {"op": "track", "agent": agent, "x": x, "y": y, "z": 1.2,
            "vx": 0.0, "vy": 0.0, "vz": 0.0, "gx": x, "gy": y, "gz": 1.2}


def test_the_first_to_see_an_exit_maps_it():
    st = state(spotted=False)
    assert st.exit_mapper() is None, "a mapper before anyone saw an exit"
    feed(st, portal())
    assert st.exit_out is None, "a door out verified with no mapper"
    feed(st, found("b2", 2))
    assert st.exit_mapper() == "b2", "the drone that found the stair door does not map it"
    feed(st, SPOT)
    assert st.exit_mapper() == "b2", "a later sighting took the role"
    st = state(spotted=False)
    feed(st, SPOT, found("b2", 2))
    assert st.exit_mapper() == "a1" and st.mapper_at == [16.6, 11.78]
    print("ok  the_first_to_see_an_exit_maps_it")


def test_mapper_role_passes_to_the_nearest():
    # a3 is nearest where the exit was seen, b1 further, a2 has no track.
    st = state([track("a3", 15.0, 12.0), track("b1", 10.0, 5.0), {"op": "rtb", "agent": "a1"}])
    assert st.exit_mapper() == "a3"
    feed(st, {"op": "ready", "agent": "a1"})
    assert st.exit_mapper() == "a3", "the role went back to a1"
    feed(st, track("b1", 16.0, 11.0), {"op": "health", "agent": "a3", "seq": 1, "ok": False})
    assert st.exit_mapper() == "b1", "the role did not go to the nearest by its latest track"
    feed(st, *[{"op": "health", "agent": a, "seq": 1, "ok": False} for a in ("a1", "b1")])
    assert st.exit_mapper() == "a2", "a drone with no track comes after those with one, by id"
    feed(st, *[{"op": "health", "agent": a, "seq": 1, "ok": False} for a in ("a2", "b2", "b3")])
    assert st.exit_mapper() is None
    feed(st, {"op": "health", "agent": "b3", "seq": 2, "ok": True})
    assert st.exit_mapper() == "b3", "the role was not taken up again"
    print("ok  mapper_role_passes_to_the_nearest")


# ---- zones ----

def test_zone_take_is_all_or_nothing_and_first_wins():
    st = state([take("a2", "S1a"), take("ic", "F1")])
    assert st.zones == {}, "an agent that is not a robot took a zone"
    feed(st, take("g1", "S1a", "F2"), take("g2", "S1a", "F2"))
    assert st.zones == {"S1a": "g1", "F2": "g1"}
    feed(st, take("g2", "F1", "S1a"))
    assert st.zones == {"S1a": "g1", "F2": "g1"}, "part of a take was granted"
    feed(st, take("g2", "F1"), take("g1", "S1a", "F3"))
    assert st.zones == {"S1a": "g1", "F1": "g2", "F2": "g1", "F3": "g1"}
    before = dict(st.zones)
    for zones in ([], ["F9"], ["F1", "lobby"], ["F1", 1], "F1", None,
                  {"F1": 1}, ["F1"] * 9):
        feed(st, {"op": "zone_take", "agent": "g2", "zones": zones})
    feed(st, {"op": "zone_take", "agent": "g2"})
    assert st.zones == before
    assert canonical_snapshot(st)["zones"] == {"F1": "g2", "F2": "g1",
                                               "F3": "g1", "S1a": "g1"}
    print("ok  zone_take")


def test_robots_meet_head_on_only_when_the_lower_one_climbs():
    def way(agent, d, *zones):
        return {"op": "zone_take", "agent": agent, "zones": list(zones), "dir": d}
    st = state([way("g1", "up", "S1h", "S1a")])
    feed(st, way("g2", "down", "S1t", "S1b"))
    assert "S1t" not in st.zones, "a robot was let down onto one climbing towards it"
    feed(st, way("g2", "up", "S1m"))
    assert st.zones.get("S1m") == "g2", "a robot going the same way was refused"
    feed(st, free("g2", "S1m"), free("g1", "S1h", "S1a"), way("g1", "up", "S2a", "S2m"))
    feed(st, way("g2", "down", "S2t"))
    assert "S2t" not in st.zones
    feed(st, way("g2", "down", "S1t", "S1b"))
    assert st.zones.get("S1t") == "g2", "a robot below one that climbs away was refused"
    feed(st, way("g1", "up", "S2b"))
    assert st.zones.get("S2b") == "g1"
    feed(st, way("g1", "down", "S2t"))
    assert "S2t" not in st.zones, "a robot turned round on the stair"
    assert canonical_snapshot(st)["zone_way"] == {"g1": "up", "g2": "down"}
    feed(st, free("g1", "S2a", "S2m", "S2b"), take("g1", "S2a"))
    assert "S2a" not in st.zones, "a take with no way was let onto a stair in use"
    print("ok  zones head on")


def test_only_the_holder_frees_a_zone():
    st = state([take("g1", "S1a", "F2"), take("g2", "F1"),
                free("g2", "S1a"), free("a2", "S1a", "F2")])
    assert st.zones == {"S1a": "g1", "F2": "g1", "F1": "g2"}
    feed(st, free("g1", "S1a", "lobby"))
    assert st.zones["S1a"] == "g1", "a bad list freed a zone"
    feed(st, free("g1", "S1a", "F1"))
    assert st.zones == {"F2": "g1", "F1": "g2"}
    feed(st, take("g2", "F1", "S1a"))
    assert st.zones == {"F2": "g1", "F1": "g2", "S1a": "g2"}
    print("ok  zone_free")


def test_an_unreliable_robot_loses_its_zones():
    st = state([take("g1", "S1a", "F2"), take("g2", "F1"),
                {"op": "health", "agent": "g1", "seq": 1, "ok": False}])
    assert st.zones == {"F1": "g2"}
    feed(st, take("g1", "S1a"))
    assert st.zones == {"F1": "g2"}, "an unhealthy robot took a zone"
    feed(st, take("g2", "S1a", "F2"))
    assert st.zones == {"F1": "g2", "S1a": "g2", "F2": "g2"}
    # The silence lease does the same.
    feed(st, {"op": "health", "agent": "g2", "seq": 4, "ok": True},
         {"op": "suspect", "agent": "a2", "victim_agent": "g2", "seen_seq": 4})
    assert st.zones == {}
    # So does distrust: g2 reports two victims that g1 does not find.
    st = state([take("g2", "F1")])
    for seq in (1, 2):
        vid = f"V-g2-{seq}"
        feed(st, report("g2", seq, "F1-B2", 4.0, 4.0),
             {"op": "rescue_go", "agent": "g1", "victim": vid})
        assert st.zones == {"F1": "g2"}
        feed(st, {"op": "victim_absent", "agent": "g1", "victim": vid})
    assert st.distrusted == {"g2"} and st.zones == {}
    print("ok  unreliable_robot_loses_zones")


# ---- hazards ----

def test_hazard_needs_two_witnesses_or_a_robot():
    hz = lambda a, s, h: {"op": "hazard", "agent": a, "seq": 1,   # noqa: E731
                          "sector": s, "heat": h}
    st = state([claim("a2", "F2-B2"), hz("b1", "F2-B2", 3),
                hz("b1", "F2-B2", 3)])
    assert st.hot == set() and st.sector_claims == {"F2-B2": "a2"}
    feed(st, hz("b2", "F2-B2", 1))
    assert st.hot == set(), "heat 1 closed a sector"
    feed(st, hz("b2", "F2-B2", 2))
    assert st.hot == {"F2-B2"} and st.sector_claims == {}
    feed(st, claim("a2", "F2-B2"))
    assert st.sector_claims == {}, "a hot sector was claimed"
    feed(st, hz("g1", "F1-C1", 2))
    assert st.hot == {"F1-C1", "F2-B2"}
    print("ok  hazard_corroboration")


# ---- assignment and rescue ----

def test_assignment_nearest_victim_first_then_report_order():
    st = state([found("b2", 1),
                report("b3", 1, "F3-D2", 9.4, 4.2),       # floor 3
                report("a2", 1, "F1-A1", 1.0, 1.0),       # floor 1, 7 steps
                report("b1", 1, "F1-E3", 13.0, 7.0)])     # floor 1, 1 step
    assert st.assignments() == {"g1": "V-b1-1", "g2": "V-a2-1"}
    print("ok  assignment_order")


def test_cost_and_priority_wait_for_exit_found():
    # Two victims on floor 2. Until a drone has seen that floor's stair door
    # both cost the stair alone, so the earlier report goes first.
    st = state([report("a2", 1, "F2-A1", 1.0, 1.0),
                report("b1", 1, "F2-E3", 13.0, 7.0)])
    assert [st._cost(v) for v in st.victims] == [4, 4]
    assert st.assignments() == {"g1": "V-a2-1", "g2": "V-b1-1"}
    assert st.priority_sectors() == []
    # A door seen on another floor changes nothing here.
    feed(st, found("b2", 3))
    assert [st._cost(v) for v in st.victims] == [4, 4]
    assert st.priority_sectors() == []
    feed(st, found("b2", 2))
    assert [st._cost(v) for v in st.victims] == [11, 5]
    assert st.assignments() == {"g1": "V-b1-1", "g2": "V-a2-1"}
    assert st.priority_sectors() == ["F2-A1", "F2-A2", "F2-A3", "F2-A4",
                                     "F2-B4", "F2-C4", "F2-D4", "F2-E3",
                                     "F2-E4"]
    print("ok  cost_and_priority_wait_for_exit_found")


def test_rescue_go_must_match_the_fold():
    st = state([found("b2", 1), found("b2", 3),
                report("b3", 1, "F3-D2", 9.4, 4.2),
                report("b1", 1, "F1-E3", 13.0, 7.0),
                {"op": "rescue_go", "agent": "g1", "victim": "V-b3-1"},
                {"op": "rescue_go", "agent": "a2", "victim": "V-b1-1"}])
    assert st.rescue == {}, "a rescue_go the fold did not pick took effect"
    feed(st, {"op": "rescue_go", "agent": "g1", "victim": "V-b1-1"},
         {"op": "rescue_go", "agent": "g2", "victim": "V-b1-1"})
    assert st.rescue == {"g1": "V-b1-1"}
    assert st.assignments() == {"g2": "V-b3-1"}
    print("ok  rescue_go_must_match")


def test_full_rescue_and_done():
    b = Building(floors=[1], cols=2, rows=1)
    st = SarState(building=b)
    feed(st, *HELLOS, *search("a2", "F1-A1"),
         report("a2", 1, "F1-A1", 1.0, 1.0))
    assert canonical_snapshot(st)["priority_sectors"] == []
    feed(st, found("b1", 1, "F1-B1", x=5.0, y=2.9))
    assert canonical_snapshot(st)["priority_sectors"] == ["F1-B1"]
    feed(st, *search("b1", "F1-B1"))
    assert st.phase == EXTRACTING
    go = {"op": "rescue_go", "agent": "g1", "victim": "V-a2-1"}
    arrived = {"op": "rescue_arrived", "agent": "g1", "victim": "V-a2-1"}
    out = {"op": "rescue_out", "agent": "g1", "victim": "V-a2-1"}
    feed(st, out, arrived)
    assert victim(st, "V-a2-1")["status"] == "reported", "steps out of order took effect"
    feed(st, go, out)
    assert victim(st, "V-a2-1")["status"] == "assigned"
    feed(st, arrived)
    v = victim(st, "V-a2-1")
    assert v["status"] == "reached" and v["confirmed"] and v["robot"] == "g1"
    feed(st, out)
    assert victim(st, "V-a2-1")["status"] == "out" and st.rescue == {}
    assert st.phase == DONE
    feed(st, claim("b2", "F1-A1"))
    assert st.sector_claims == {}
    print("ok  full_rescue_and_done")


def test_absent_confirmed_victim_is_not_held_against_the_reporter():
    st = state([report("b3", 1, "F1-E3", 13.0, 7.0),
                {"op": "victim_seen", "agent": "a2", "victim": "V-b3-1"},
                {"op": "rescue_go", "agent": "g1", "victim": "V-b3-1"},
                {"op": "victim_absent", "agent": "g1", "victim": "V-b3-1"}])
    assert victim(st, "V-b3-1")["status"] == "false" and st.rescue == {}
    assert st.false_reports == {}, "a confirmed find counted as a lie"
    print("ok  absent_confirmed_victim")


def test_dispatch_on_confirmed_waits_for_a_second_witness():
    st = state([report("b3", 1, "F1-E3", 13.0, 7.0)], dispatch_on="confirmed")
    assert st.assignments() == {}
    feed(st, {"op": "victim_seen", "agent": "a3", "victim": "V-b3-1"})
    assert st.assignments() == {"g1": "V-b3-1"}
    print("ok  dispatch_on_confirmed")


def test_priority_path_goes_round_solid_and_hot():
    # Victim in F2-C4, two sectors west of the exit door in F2-E4.
    st = state([found("b2", 2), report("b3", 1, "F2-C4", 7.0, 10.0)])
    assert st.priority_sectors() == ["F2-C4", "F2-D4", "F2-E4"]
    feed(st, *search("a2", "F2-E4"))
    assert st.priority_sectors() == ["F2-C4", "F2-D4"]
    feed(st, claim("a2", "F2-D4"),
         {"op": "sector_solid", "agent": "a2", "sector": "F2-D4"})
    assert st.priority_sectors() == ["F2-C4", "F2-C5", "F2-D5", "F2-E5"]
    print("ok  priority_path")


# ---- health ----

def test_silence_lease():
    st = state([{"op": "health", "agent": "b2", "seq": 5, "ok": True},
                claim("b2", "F1-A1"),
                {"op": "suspect", "agent": "g2", "victim_agent": "b2",
                 "seen_seq": 4}])
    assert st.unhealthy == set(), "a stale suspicion took effect"
    feed(st, {"op": "suspect", "agent": "g2", "victim_agent": "b2",
              "seen_seq": 5})
    assert st.unhealthy == {"b2"} and st.sector_claims == {}
    feed(st, claim("b2", "F1-A1"))
    assert st.sector_claims == {}
    feed(st, {"op": "health", "agent": "b2", "seq": 6, "ok": True},
         claim("b2", "F1-A1"))
    assert st.unhealthy == set() and st.sector_claims == {"F1-A1": "b2"}
    print("ok  silence_lease")


def test_robot_failure_returns_its_victim_to_the_queue():
    st = state([report("b1", 1, "F1-E3", 13.0, 7.0),
                {"op": "rescue_go", "agent": "g1", "victim": "V-b1-1"},
                {"op": "rescue_arrived", "agent": "g1", "victim": "V-b1-1"},
                {"op": "health", "agent": "g1", "seq": 1, "ok": False}])
    v = victim(st, "V-b1-1")
    assert v["status"] == "confirmed" and v["robot"] is None
    assert st.assignments() == {"g2": "V-b1-1"}
    print("ok  robot_failure_requeues")


# ---- the fault matrix, at the level of the fold ----

def test_f1_dead_drone_releases_its_sector():
    st = state([{"op": "health", "agent": "b2", "seq": 3, "ok": True},
                *search("b2", "F2-A1"), claim("b2", "F2-B1"),
                report("b2", 1, "F2-A1", 1.0, 1.0),
                {"op": "suspect", "agent": "a3", "victim_agent": "b2",
                 "seen_seq": 3},
                claim("a3", "F2-B1")])
    assert st.sector_claims == {"F2-B1": "a3"}
    assert "F2-A1" not in st.searched, "a dead drone's sector was not reopened"
    assert victim(st, "V-b2-1")["status"] == "reported", "its find was lost"
    print("ok  F1 dead drone")


def test_f2_invented_victim_costs_a_trip_then_trust():
    st = state([*search("a3", "F2-A1"),
                report("a3", 1, "F1-E3", 13.0, 7.0),
                {"op": "rescue_go", "agent": "g1", "victim": "V-a3-1"},
                {"op": "victim_absent", "agent": "g1", "victim": "V-a3-1"}])
    assert victim(st, "V-a3-1")["status"] == "false" and st.rescue == {}
    assert st.false_reports == {"a3": 1} and st.distrusted == set()
    feed(st, report("a3", 2, "F1-E3", 13.0, 7.0),      # the same spot again
         {"op": "rescue_go", "agent": "g1", "victim": "V-a3-2"},
         {"op": "victim_absent", "agent": "g1", "victim": "V-a3-2"})
    assert st.distrusted == {"a3"}
    assert "F2-A1" not in st.searched, "a liar's sector was not reopened"
    # Distrust is for good. A healthy beacon does not lift it.
    feed(st, {"op": "health", "agent": "a3", "seq": 1, "ok": True},
         claim("a3", "F2-A1"), report("a3", 3, "F1-A1", 1.0, 1.0))
    assert st.sector_claims == {} and len(st.victims) == 2
    assert st.phase == SEARCHING
    print("ok  F2 invented victim")


def test_f3_hidden_victim_is_found_only_after_distrust():
    # b1 flies over a victim in F2-B2 and says nothing. Nothing in the fold
    # can catch that. The sector reopens only once b1 is distrusted for
    # another reason, and then another drone can find the victim.
    st = state([*search("b1", "F2-B2")])
    assert "F2-B2" not in st.claimable_sectors()
    feed(st, {"op": "health", "agent": "b1", "seq": 1, "ok": False})
    assert "F2-B2" in st.claimable_sectors()
    feed(st, claim("a2", "F2-B2"), report("a2", 1, "F2-B2", 4.0, 4.0))
    assert victim(st, "V-a2-1")["status"] == "reported"
    print("ok  F3 hidden victim")


def test_f4_one_drone_cannot_close_the_building():
    st = state([{"op": "hazard", "agent": "b1", "seq": i, "sector": s, "heat": 3}
                for i, s in enumerate(PLAZA.sectors())])
    assert st.hot == set() and len(st.claimable_sectors()) == 108
    print("ok  F4 fire everywhere")


def test_f6_smoke_in_the_stair_keeps_robots_out_until_reverified():
    st = state([*exit_ready(3), *exit_ready(2), *exit_ready(1),
                {"op": "exit_blocked", "agent": "a1", "seg": "SE-F2F3-b",
                 "kind": "smoke"}])
    assert canonical_snapshot(st)["exit_usable"] == [1, 2]
    feed(st, {"op": "exit_segment", "agent": "a1", "seg": "SE-F2F3-b", "ok": True})
    assert canonical_snapshot(st)["exit_usable"] == [1, 2, 3]
    print("ok  F6 smoke in the stair")


def test_f7_dead_mapper_hands_over():
    st = state([portal(), segment("SE-F1F2-a"),
                {"op": "health", "agent": "a1", "seq": 1, "ok": False},
                segment("SE-F1F2-b"), door(2)])
    assert st.exit_verified == {"SE-F1F2-a"} and st.exit_doors == {}
    feed(st, segment("SE-F1F2-b", "a2"), door(2, "a2"))
    assert st.exit_mapper() == "a2" and st.exit_usable(2)
    print("ok  F7 dead mapper")


# ---- the core property ----

def scenario_log():
    """A whole small mission with contention, a fault and a rescue."""
    hz = {"op": "hazard", "agent": "b1", "seq": 1, "sector": "F2-A5", "heat": 3}
    return HELLOS + [SPOT] + SURVEY + [
        found("b2", 2), found("a3", 2, "F2-D4"), *exit_ready(2),
        take("g1", "S1a", "F2"), take("g2", "S1a"),
        claim("a2", "F2-E4"), claim("b1", "F2-E4"),
        claim("b1", "F2-D4"), searched("a2", "F2-E4"), searched("b1", "F2-D4"),
        hz, {**hz, "agent": "b2"},
        claim("a2", "F2-C4"), report("a2", 1, "F2-C4", 7.0, 10.0),
        report("b1", 2, "F2-C4", 7.5, 10.2),
        {"op": "rescue_go", "agent": "g1", "victim": "V-a2-1"},
        searched("a2", "F2-C4"),
        {"op": "segment_traversed", "agent": "g1", "seg": "SE-F1F2-a"},
        {"op": "health", "agent": "b2", "seq": 1, "ok": True},
        {"op": "suspect", "agent": "g2", "victim_agent": "b2", "seen_seq": 1},
        {"op": "rescue_arrived", "agent": "g1", "victim": "V-a2-1"},
        {"op": "rescue_out", "agent": "g1", "victim": "V-a2-1"},
        free("g1", "S1a"),
        {"op": "reset", "epoch": 1}, HELLOS[1], {**HELLOS[1], "epoch": 1},
        {**claim("a2", "F1-A1"), "epoch": 1}, claim("a2", "F1-B1"),
    ]


def test_all_peers_converge_on_every_prefix():
    log = scenario_log()
    peers = [SarState() for _ in range(4)]
    for i, rec in enumerate(log):
        # Each peer gets the record through its own encode/decode round trip,
        # as it would off the wire.
        for p in peers:
            p.apply(decode(encode(rec)))
        snaps = [canonical_snapshot(p) for p in peers]
        assert all(s == snaps[0] for s in snaps), f"peers diverged at record {i}"
    final = canonical_snapshot(peers[0])
    # A reset wipes the survey with everything else: there are no floors
    # again, so the claim after it finds no sector to take.
    assert final["epoch"] == 1 and final["sector_claims"] == {}
    assert final["floors"] == [] and final["phase"] == SURVEYING
    assert list(final["roster"]) == ["a2"], "state survived a reset"
    print(f"ok  convergence ({len(log)} records)")


def test_snapshot_is_plain_json():
    st = SarState()
    for rec in scenario_log()[:-5]:
        st.apply(rec)
    snap = canonical_snapshot(st)
    assert decode(encode(snap)) == snap
    assert snap["victims"][0]["status"] == "out" and snap["unhealthy"] == ["b2"]
    assert snap["hot"] == ["F2-A5"] and snap["phase"] == SEARCHING
    assert snap["exit_usable"] == [2] and snap["zones"] == {"F2": "g1"}
    assert snap["exit_seen"]["2"]["by"] == "b2"
    assert snap["exit_out"] == [16.6, 11.78, 1.0, 0.0]
    assert snap["exit_door_at"] == {"2": [14.0, 11.15, 0.0, 1.0]}
    assert snap["exit_segs"]["SE-F1F2-b"] == {"of": 2, "storey": 1}
    assert snap["exit_geom"]["SE-F1F2-a"] == [15.3, 12.35, 16.4, 14.31,
                                              0.0, 1.5, "north"]
    print("ok  snapshot_is_plain_json")


def test_garbage_records_do_not_crash_the_fold():
    st = state()
    before = canonical_snapshot(st)
    for rec in (None, {}, {"op": None}, {"op": 3, "agent": "a2"},
                {"op": "sector_claim"}, {"op": "sector_claim", "agent": ["a2"]},
                {"op": "__init__", "agent": "a2"}, {"op": "hello", "agent": 5},
                {"op": "victim_seen", "agent": "a2", "victim": {"x": 1}},
                {"op": "rescue_go", "agent": "g1"},
                {"op": "hazard", "agent": "a2", "sector": "F1-A1", "heat": "3"},
                {"op": "exit_door", "agent": "a1", "floor": [2], "open": True},
                {"op": "exit_found", "agent": "a2"},
                {"op": "exit_found", "agent": "a2", "floor": [2],
                 "sector": "F2-E4", **DOOR},
                {"op": "exit_segment", "agent": "a1", "seg": ["SE-F1F2-a"],
                 "ok": True, "storey": 1, "of": 2},
                {"op": "exit_segment", "agent": "a1", "ok": False},
                {"op": "exit_portal", "agent": "a1", "x": [16.6]},
                {"op": "exit_blocked", "agent": "a2", "seg": {"id": 1}},
                {"op": "zone_take", "agent": "g1", "zones": [["S1a"]]},
                {"op": "zone_free", "agent": "g1", "zones": 3},
                {"op": "suspect", "agent": "a2", "victim_agent": {"a": 1}},
                {"op": "health", "agent": "a2", "seq": "1", "ok": True}):
        st.apply(rec)
    assert canonical_snapshot(st) == before
    print("ok  garbage_records")


def test_conformance_fixture():
    """Replay fixtures/sar_conformance.json. The JavaScript fold replays the
    same file in viewer/sar_fold.test.js, so a snapshot that matches here and
    there is the two folds agreeing."""
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                        "..", "fixtures", "sar_conformance.json")
    with open(path) as f:
        doc = json.load(f)
    b = doc["building"]
    building = Building(b["floors"], b["cols"], b["rows"])
    st = SarState(building=building, dispatch_on=doc["dispatch_on"])
    assert canonical_snapshot(st) == doc["snapshots"][0], \
        "initial state does not match the fixture"
    for i, rec in enumerate(doc["log"]):
        st.apply(rec)
        got, want = canonical_snapshot(st), doc["snapshots"][i + 1]
        assert got == want, (
            f"snapshot {i + 1} differs after {rec}\n  got  {got}\n  want {want}"
            "\n  if the fold changed on purpose, rerun fixtures/gen_sar_conformance.py")
    print(f"ok  conformance_fixture ({len(doc['log'])} records)")


def main():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
    print(f"\nall {len(tests)} sar_fsm tests passed")


if __name__ == "__main__":
    try:
        main()
    except AssertionError as e:
        print(f"FAIL: {e}")
        sys.exit(1)
