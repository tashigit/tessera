"""Whole-mission tests: the real agent brains against a pretend ordered log.

Runs on any host with plain python3:  python3 test_sar_mission.py

Each test runs a full mission in one process with sim_local.run and checks
the outcome against the success criteria: every victim found and brought
out, ground robots never in a sector the team has not agreed is safe, no
agent ever inside a wall of a building it was given no plan of, no drone
flown into anything, never two robots in the exit stair, and every agent's
folded state equal at the end. A drone is judged by where it really is,
which the world knows and the drone does not. The fault tests switch one
agent's behaviour and check that the team's rules absorb it.

The consensus engine is pretended here, so these say nothing about the
network. The launch test runs the same brains on real Vertex.
"""

import math
import sys

from sim_local import run, summary

SEEDS = range(1, 9)


def robot_violations():
    """An on_tick hook that records every moment the rules a robot walks by
    are broken: a robot in a sector the folded state does not call done, or
    calls hot. A robot or a drone inside a wall, which a route planned on
    the agents' own map must never give. Two robots in one zone of the
    exit stair at once, or within reach of each other anywhere away from
    staging. A robot on its way before the exit was mapped."""
    bad = []

    def check(t, world, fleet, state):
        p = world.plan                      # the truth, to judge the agents by
        in_stair = []
        for a in sorted(world.crashed):
            if not any(e[1] == a and e[2] == "flew into something" for e in bad):
                bad.append((round(t, 1), a, "flew into something"))
        for b in fleet:
            if b.dead:
                continue
            # Where it really is. A drone only thinks it knows.
            x, y, z = world.true.get(b.me, (b.body.x, b.body.y, b.body.z))
            if not (0 <= x < p.width and 0 <= y < p.depth):
                continue
            floor = p.floor_at(z)
            level = abs(z - p.floor_z[floor]) <= 0.05
            se = p.spaces[floor][f"F{floor}-SE"]["rects"][0]
            core = se[0] <= x and se[1] <= y <= se[3]
            if b.kind == "drone":
                on = b.floor is not None and abs(z - p.floor_z[b.floor] - b.level - b.body.lift) < 0.05
                i, j = p.cell(x, y)
                if on and not core and p.raw[b.floor][j][i]:
                    bad.append((round(t, 1), b.me, "in a wall"))
                continue
            if core or not level:
                # The zone of the stair it is in: a flight, a half landing,
                # the landing at a floor, or the hall.
                lo, half = p.floors[0], p.storey / 2
                k = int((z + 0.05) / p.storey)
                up = z - k * p.storey
                if level:
                    in_stair.append((f"S{floor - 1}t" if floor > lo else f"S{lo}h", b.me))
                elif abs(up - half) < 0.05:
                    in_stair.append((f"S{k + lo}m", b.me))
                else:
                    in_stair.append((f"S{k + lo}{'a' if up < half else 'b'}", b.me))
            if state.exit_out is None:
                bad.append((round(t, 1), b.me, "inside before the exit was mapped"))
            if not level:
                continue                                   # on the stair
            i, j = p.cell(x, y)
            if p.raw[floor][j][i]:
                bad.append((round(t, 1), b.me, "in a wall"))
            if core:
                continue             # on the exit route, or in the exit doorway
            sector = p.sector_of(floor, x, y)
            if (sector not in state.searched and sector not in state.solid) or sector in state.hot:
                bad.append((round(t, 1), b.me, sector))
        if len({k for k, _ in in_stair}) < len(in_stair):
            bad.append((round(t, 1), in_stair, "in one zone of the exit stair together"))
        # A dead robot is left out: the one that takes over its victim has
        # to come up to where it stopped.
        robots = [b for b in fleet if b.kind == "robot" and not b.dead]
        for i, b in enumerate(robots):
            for c in robots[i + 1:]:
                gap = math.hypot(b.body.x - c.body.x, b.body.y - c.body.y)
                parked = all(r.body.near(r.home[0], r.home[1], 0.3) for r in (b, c))
                if gap < 0.9 and abs(b.body.z - c.body.z) < 1.0 and not parked:
                    bad.append((round(t, 1), [b.me, c.me], f"{gap:.2f} m apart"))
    return bad, check


def mission(seed=1, **kw):
    bad, hook = robot_violations()
    r = run(seed=seed, on_tick=hook, **kw)
    assert r["converged"], f"seed {seed}: the agents' folded states differ"
    assert not bad, f"seed {seed}: robot in unsafe space: {bad[:5]}"
    return r


def all_rescued(r):
    s = summary(r)
    real = [v for v in r["state"].victims if v["status"] != "false"]
    assert r["all_out"], f"not every victim is out: {s}"
    assert len(real) == len(r["world"].victims), f"victim count is off: {s}"
    assert all(v["status"] == "out" for v in real), s


def test_f0_every_seed_finds_and_rescues_everyone():
    times = []
    for seed in SEEDS:
        r = mission(seed)
        all_rescued(r)
        assert r["state"].phase == "done", f"seed {seed}: {summary(r)}"
        assert not r["state"].unhealthy and not r["state"].distrusted
        times.append(round(r["done_at"]))
        # The drones were given no floors. Their survey must have found
        # the ones there are, at the heights they are, and a way in to each.
        st, p = r["state"], r["world"].plan
        assert st.building.floors == p.floors, f"seed {seed}: floors {st.building.floors}"
        assert all(abs(z - p.floor_z[f]) <= 0.05 for f, z in zip(st.building.floors, st.levels)), st.levels
        assert all(st.openings.get(f) for f in p.floors), f"seed {seed}: openings {st.openings}"
        # They were given no map and are not told where they are. What they
        # built must cover most of every floor, and nearly every wall cell
        # in it must be a wall in truth, to within one cell, and all of
        # them to within three.
        nx, cells = st.map_nx, st.map_nx * st.map_ny

        def wall_near(f, i, j, reach):
            return any(p.raw[f][min(p.ny - 1, max(0, j + b))][min(p.nx - 1, max(0, i + a))]
                       for a in range(-reach, reach + 1) for b in range(-reach, reach + 1))
        for f in p.floors:
            free, occ = st.map_stat[f][:2]
            inside = sum(1 for c in range(cells)
                         if (c % nx) * 0.1 < p.width and (c // nx) * 0.1 < p.depth)
            assert free + occ > 0.6 * inside, f"seed {seed}: floor {f} map covers {free + occ} of {inside}"
            walls = [(c % nx, c // nx) for c in range(cells) if st.map[f][c] == 2]
            off = [w for w in walls if not wall_near(f, *w, 1)]
            assert len(off) <= 0.1 * len(walls), f"seed {seed}: F{f} has {len(off)} of {len(walls)} wall cells out of place"
            far = [w for w in walls if not wall_near(f, *w, 3)]
            assert not far, f"seed {seed}: no wall near F{f} cells {far[:5]}"
    print(f"ok  F0 no fault, seeds {SEEDS[0]} to {SEEDS[-1]}: all out at {times} s")


def test_f0_the_mapper_comes_home_when_it_is_over():
    # The exit mapper watches the stair for as long as anyone may need it.
    # Once every sector is searched and every victim is out it flies down
    # the well, out by the door at its foot, and back to the pad.
    r = mission(1, settle=90.0)
    all_rescued(r)
    a1 = next(b for b in r["fleet"] if b.me == "a1")
    x, y, z = r["world"].true["a1"]
    assert a1.status == "home" and math.hypot(x - a1.home[0], y - a1.home[1]) < 0.3 and z < 0.5, \
        f"the mapper is {a1.status!r} at ({x:.1f}, {y:.1f}, {z:.1f})"
    assert not r["world"].crashed
    print("ok  F0 the mapper comes home when the mission is over")


def test_f0_the_searchers_keep_watch_until_everyone_is_out():
    # The search ends long before the rescue does, and a fire does not wait
    # for the rescue. So the searchers go on flying the floors, and report
    # what they find, until the last victim is out. Then they come home.
    seen = {"watching": 0, "samples": 0, "home_early": set()}

    def hook(t, world, fleet, master):
        st = fleet[0].state
        if st.building.floors and not st.open_sectors() and st.phase == "extracting":
            seen["samples"] += 1
            seen["watching"] += sum(1 for b in fleet if b.kind == "drone" and b.status.startswith("keeping watch"))
            if seen["samples"] > 300:                # 60 s in: time for a drone at the pad to be back up
                seen["home_early"] |= {b.me for b in fleet if b.kind == "drone" and b.status == "home"}
    r = run(seed=1, on_tick=hook, settle=240.0)
    assert summary(r)["all_out"], "not every victim is out"
    assert seen["samples"] > 300, "the rescue was over as soon as the search was"
    mean = seen["watching"] / seen["samples"]
    assert mean >= 3.0, f"{mean:.1f} drones keeping watch on average while people were still inside"
    assert not seen["home_early"], f"at the pad with people still inside: {sorted(seen['home_early'])}"
    away = []
    for b in r["fleet"]:
        if b.kind == "drone":
            x, y, z = r["world"].true[b.me]
            if b.status != "home" or math.hypot(x - b.home[0], y - b.home[1]) > 0.3 or z > 0.5:
                away.append((b.me, b.status, round(x, 1), round(y, 1), round(z, 1)))
    assert not away, f"not landed on its pad when it was over: {away}"
    assert not r["world"].crashed
    print(f"ok  F0 the searchers keep watch until everyone is out: {mean:.1f} drones on watch, all home after")


def test_f0_two_victims():
    r = mission(3, victims=2)
    all_rescued(r)
    print("ok  F0 with two victims")


def test_f1_dead_drone():
    r = mission(1, faults={"b2": {"die_at": 40.0}})
    all_rescued(r)
    st = r["state"]
    assert "b2" in st.unhealthy, "the dead drone was never suspected"
    assert "b2" not in st.sector_claims.values() and "b2" not in st.searched.values()
    assert st.phase == "done", summary(r)
    print(f"ok  F1 dead drone: all out at {round(r['done_at'])} s, its sectors re-searched")


def test_f2_invented_victims():
    lies = [(30.0, 1, 2.0, 3.0), (200.0, 1, 10.0, 3.0)]
    r = mission(1, faults={"a3": {"invent": lies}})
    all_rescued(r)
    st = r["state"]
    false = [v for v in st.victims if v["status"] == "false"]
    assert len(false) == 2 and all(v["reporter"] == "a3" for v in false), summary(r)
    assert st.distrusted == {"a3"} and "a3" not in st.searched.values()
    print(f"ok  F2 invented victims: two wasted trips, a3 distrusted, all out at {round(r['done_at'])} s")


def test_f3_hidden_victim():
    # b3 is alone on floor 3 at first and says nothing about what it sees.
    # Seed 1 puts two victims there. They are found only once another drone
    # flies the same space, which happens when the other floors run out of
    # work, so the finds are late but they happen.
    quiet = mission(1, faults={"b3": {"mute": True}})
    honest = mission(1)
    all_rescued(quiet)
    assert all(v["reporter"] != "b3" for v in quiet["state"].victims)
    # What hiding costs is the time to the last find. The finish need not
    # move: the robots take turns on the stair, and that sets it.
    found = [max(t for t, e in r["events"] if e.endswith(" reported")) for r in (quiet, honest)]
    assert found[0] > found[1] + 60, f"hiding victims cost nothing: last find at {found}"
    print(f"ok  F3 hidden victims: last find at {round(found[0])} s instead of {round(found[1])} s, "
          f"all out at {round(quiet['done_at'])} s")


def test_f4_fire_everywhere():
    r = mission(1, faults={"b3": {"fire_everywhere": True}})
    all_rescued(r)
    # The liar can be the second witness for a sector the fire does touch.
    # It cannot close one the fire does not.
    invented = r["state"].hot - r["world"].danger_sectors()
    assert not invented, f"a lone liar closed sectors: {sorted(invented)}"
    assert len(r["state"].hazards) > 50, "the liar's reports never reached the log"
    print("ok  F4 fire everywhere: no sector closed on one drone's word")


def test_f7_dead_mapper():
    # In seed 1, a3 sees the door out first, about 30 s in, and so maps the
    # exit. It dies soon after. The role passes to the drone nearest where
    # the exit was seen, and that one maps the stair.
    r = mission(1, faults={"a3": {"die_at": 40.0}})
    all_rescued(r)
    st = r["state"]
    assert st.mapper_at is not None and "a3" in st.unhealthy, summary(r)
    assert st.exit_mapper() not in (None, "a3"), summary(r)
    assert st.exit_usable(3)
    print(f"ok  F7 dead mapper: {st.exit_mapper()} took the stair over, all out at {round(r['done_at'])} s")


def test_dead_robot_before_it_reaches_its_victim():
    r = mission(1, faults={"g1": {"die_at": 60.0}})
    assert "g1" in r["state"].unhealthy
    assert r["all_out"], summary(r)
    print(f"ok  dead robot: the other robot made every trip, all out at {round(r['done_at'])} s")


def test_dead_robot_while_carrying():
    # g2 dies on the stair below the top floor with a victim from it. The
    # victim lies where the robot stopped. The exit mapper sees it there,
    # reports it as a new find, and the other robot fetches it. The first
    # find is closed as moved, and that is not held against the drone that
    # reported it.
    r = mission(1, faults={"g2": {"die_carrying": (5.85, 5.95)}}, max_t=1500.0)
    assert "g2" in r["state"].unhealthy, "g2 never carried a victim down from the top floor"
    st = r["state"]
    assert r["all_out"], summary(r)
    assert not st.false_reports and not st.distrusted, summary(r)
    print(f"ok  robot dead on the stair with a victim: all out at {round(r['done_at'])} s")


def main():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
    print(f"\nall {len(tests)} mission tests passed")


if __name__ == "__main__":
    try:
        main()
    except AssertionError as e:
        print(f"FAIL: {e}")
        sys.exit(1)
