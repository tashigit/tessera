#!/usr/bin/env python3
"""Tests for gen_building.py and plaza_plan.py.

Run with `python3 worlds/test_gen_building.py`. Nothing here needs Webots.
The tests cover three things: the committed world and ground truth are what
the generator produces today, the geometry checks pass on the real plan, and
the same checks fail on plans I break on purpose.
"""
from __future__ import annotations

import copy
import json
import pathlib
import re
import sys
import types

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import gen_building as g  # noqa: E402
import plaza_plan  # noqa: E402


def plan_copy():
    """The plan as a namespace I can edit without touching the module."""
    return types.SimpleNamespace(
        **{k: copy.deepcopy(v) for k, v in vars(plaza_plan).items() if k.isupper()})


def fails(plan, fragment):
    try:
        g.run_checks(plan)
    except g.PlanError as e:
        assert fragment in str(e), f"failed for another reason: {e}"
        return
    raise AssertionError(f"expected a PlanError mentioning {fragment!r}")


def truth():
    return g.build_truth(plaza_plan)


def test_checks_pass_and_only_the_elevator_is_closed():
    closed = g.run_checks(plaza_plan)
    assert closed == ["F1-EL", "F2-EL", "F3-EL"], closed
    print("ok  checks pass")


def test_committed_files_match_the_generator():
    world, truth_text = g.build(plaza_plan)
    assert g.OUT_WORLD.read_text() == world, "plaza_east_wing.wbt is stale, rerun gen_building.py"
    assert g.OUT_TRUTH.read_text() == truth_text, "plaza_truth.json is stale, rerun gen_building.py"
    assert g.OUT_SITE.read_text() == g.site_text(plaza_plan), "plaza_site.json is stale, rerun gen_building.py"
    # The agents are given the outline and the staging pad, and nothing else.
    assert sorted(json.loads(g.OUT_SITE.read_text())) == ["footprint", "frame", "sector_size", "staging"]
    assert g.OUT_STAGE.read_text() == g.build_world(plaza_plan, stage=True), \
        "plaza_stage.wbt is stale, rerun gen_building.py"
    assert g.OUT_VIEWER.read_text() == g.viewer_plan_text(plaza_plan), \
        "viewer/plaza_plan.js is stale, rerun gen_building.py"
    print("ok  committed world and truth match")


def test_a_copy_of_the_plan_generates_the_same_world():
    assert g.build(plan_copy()) == g.build(plaza_plan)
    print("ok  plan copy is equivalent")


def test_narrow_door_fails():
    plan = plan_copy()
    doors = plan.PLAN[2]["openings"]
    i = next(i for i, o in enumerate(doors) if o[1] == "D-N3")
    doors[i] = doors[i][:5] + (0.7,)
    fails(plan, "F2-D-N3")
    print("ok  a 0.7 m door is rejected")


def test_wall_across_a_door_fails():
    plan = plan_copy()
    # A partition that lands in the middle of the N3 door.
    plan.PLAN[2]["walls"].append(("V", 8.65, 11.15, 13.0, plan.INT_T))
    fails(plan, "F2-D-N3")
    print("ok  a wall across a door is rejected")


def test_walled_off_room_fails():
    plan = plan_copy()
    plan.PLAN[3]["openings"] = [o for o in plan.PLAN[3]["openings"] if o[1] != "D-S4"]
    fails(plan, "F3-S4")
    print("ok  a room with no door is rejected")


def test_small_portal_fails():
    plan = plan_copy()
    plan.WINDOW_H = 1.2
    fails(plan, "portal")
    print("ok  a short portal is rejected")


def test_stair_that_misses_the_floor_fails():
    plan = plan_copy()
    plan.EXIT_STAIR["rise"] = 0.18
    fails(plan, "risers")
    print("ok  a stair that does not reach the next floor is rejected")


def test_sector_grid():
    t = truth()
    for floor in ("1", "2", "3"):
        ids = sorted(t["floors"][floor]["sectors"])
        assert len(ids) == 36, len(ids)
        assert all(re.fullmatch(rf"F{floor}-[A-F][1-6]", i) for i in ids), ids
    # A1 is the south-west corner. On floor 2 it lies inside office S1.
    a1 = t["floors"]["2"]["sectors"]["F2-A1"]
    assert a1["rect"] == [0.0, 0.0, 3.0, 3.0] and a1["free_frac"] > 0.7, a1
    print("ok  sector grid")


def test_door_graph():
    t = truth()
    for floor, data in t["floors"].items():
        for d in data["doors"]:
            a, b = d["joins"]
            # The door alcoves count as corridor, so the two openings from
            # the corridor into an alcove have the corridor on both sides.
            if "-D-AL" not in d["id"]:
                assert a != b, f"{d['id']} joins {a} to itself"
            assert {a, b} <= set(data["spaces"]) | {"outside"}, d
    f1 = {d["id"]: d["joins"] for d in t["floors"]["1"]["doors"]}
    assert f1["F1-ENTRY"] == ["outside", "F1-CLS"], f1["F1-ENTRY"]
    assert f1["F1-EXIT"] == ["F1-SE", "outside"], f1["F1-EXIT"]
    for floor in ("1", "2", "3"):
        joins = {d["id"]: d["joins"] for d in t["floors"][floor]["doors"]}
        assert joins[f"F{floor}-D-SE"] == [f"F{floor}-COR", f"F{floor}-SE"]
    print("ok  door graph")


def test_exit_stair_runs_from_ground_to_top():
    segs = truth()["exit_stair"]
    assert [s["id"] for s in segs] == ["SE-F1F2-a", "SE-F1F2-b", "SE-F2F3-a", "SE-F2F3-b"]
    assert segs[0]["from"] == "F1-SE" and segs[-1]["to"] == "F3-SE"
    for a, b in zip(segs, segs[1:]):
        assert a["to"] == b["from"] and a["z1"] == b["z0"], (a, b)
    assert segs[0]["z0"] == 0 and segs[-1]["z1"] == 2 * plaza_plan.STOREY
    print("ok  exit stair connectivity")


def test_portals_are_on_the_upper_floors_only():
    t = truth()
    count = {f: sum(1 for w in d["windows"] if not w["glazed"]) for f, d in t["floors"].items()}
    assert count == {"1": 0, "2": 2, "3": 2}, count
    print("ok  portals")


def test_occupancy_rows_cover_the_footprint():
    t = truth()
    for floor, data in t["floors"].items():
        occ = data["occupancy"]
        assert len(occ["rows"]) == occ["ny"]
        assert all(sum(row) == occ["nx"] for row in occ["rows"]), floor
    print("ok  occupancy grid")


def test_world_names_are_unique():
    for world in (g.build(plaza_plan)[0], g.build_world(plaza_plan, stage=True)):
        names = re.findall(r'^  name "([^"]+)"', world, flags=re.M)
        dupes = {n for n in names if names.count(n) > 1}
        assert not dupes, dupes
        assert world.startswith("#VRML_SIM R2025a utf8\n")
    print(f"ok  {len(names)} unique node names in the stage world")


def test_stage_fleet_matches_the_agents():
    sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent / "nodes"))
    from sar_brain import FLEET_IDS
    assert [a for a, _, _ in g.STAGE_FLEET] == FLEET_IDS
    stage = g.build_world(plaza_plan, stage=True)
    for agent in FLEET_IDS:
        assert f"DEF {agent.upper()} " in stage and f"DEF MARK_{agent.upper()} " in stage
    print("ok  the stage has a body for every agent")


def test_truth_is_plain_json():
    json.loads(g.truth_text(plaza_plan))
    print("ok  truth parses")


def main():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
    print(f"\nall {len(tests)} gen_building tests passed")


if __name__ == "__main__":
    try:
        main()
    except AssertionError as e:
        print(f"FAIL: {e}")
        sys.exit(1)
