#!/usr/bin/env python3
"""gen_building: generate the Simulation 4 building world from plaza_plan.py.

Run from anywhere:

    python3 worlds/gen_building.py                  # world + ground truth
    python3 worlds/gen_building.py --probe-drone    # also plaza_probe.wbt
    python3 worlds/gen_building.py --spot-demo      # also plaza_spot_demo.wbt
    python3 worlds/gen_building.py --svg DIR        # floor plans to look at

It writes two committed files next to itself:

    plaza_east_wing.wbt   the Webots world
    plaza_truth.json      what the supervisor, scorer and viewer need to know
    plaza_site.json       what the agents are given: the outline and the staging pad
                          about the building: spaces, doors, stairs, sectors
                          and a 0.1 m occupancy grid per floor
    plaza_stage.wbt       the same building with the fleet, the victims and
                          the fire in it, moved by controllers/sar_stage.
                          Its shell is see-through so the inside shows

Agents never read the truth file. They discover the building themselves.

The world is generated so the plan, the collision geometry and the ground
truth cannot drift apart. Every run also checks the geometry (CHECKS below)
and refuses to write a building a robot could not use.

How the building is put together in Webots:

- Walls are stock `Wall` protos. A `Wall` has no openings, so I split each
  wall at its openings and put a lintel over each gap.
- Doors are framed gaps with no leaf. The stock `Door` leaf is a physics
  body on a hinge, and three floors of them cost simulation time this step
  does not need. Each door keeps a `state` in the truth file for later.
- Glazed windows are stock `Window` protos. Their glass collides. A portal
  is the same hole with wall below and above and nothing in it.
- Slabs are box tiles. No stock floor has holes, so I cut the plan into
  rectangles around the stair, elevator and light-well voids.
- The ground plane is the ground-floor surface, so there is no step at the
  entry or the exit door.
"""
from __future__ import annotations

import argparse
import json
import math
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import plaza_plan  # noqa: E402

HERE = pathlib.Path(__file__).resolve().parent
OUT_WORLD = HERE / "plaza_east_wing.wbt"
OUT_TRUTH = HERE / "plaza_truth.json"
OUT_SITE = HERE / "plaza_site.json"
OUT_PROBE = HERE / "plaza_probe.wbt"
OUT_SPOT_DEMO = HERE / "plaza_spot_demo.wbt"
OUT_STAGE = HERE / "plaza_stage.wbt"
OUT_STAGE_PROJECT = HERE / ".plaza_stage.wbproj"
OUT_VIEWER = HERE.parent / "viewer" / "plaza_plan.js"

PROTO_ROOT = "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects"
EPS = 1e-6

# Check thresholds.
ROBOT_WIDTH = 0.6  # the widest ground robot I plan for
MIN_DOOR = 0.9
MIN_PORTAL_W, MIN_PORTAL_H = 1.0, 1.5
MIN_HEADROOM = 2.0
RASTER = 0.05  # reachability grid
MARGIN = 3.0  # ground kept around the footprint in that grid
TRUTH_CELL = 0.1  # occupancy grid in the truth file

PASSABLE = ("door", "entry", "exit")


class PlanError(Exception):
    """The plan describes a building that fails a check."""


def num(v: float) -> str:
    """A float as Webots text, without float noise or a negative zero."""
    s = f"{round(v, 4):.4f}".rstrip("0").rstrip(".")
    return "0" if s in ("-0", "") else s


# ── Plan geometry ──────────────────────────────────────────────────────────

def wall_rect(wall):
    """Footprint (x0, y0, x1, y1) of a wall given by its centre line."""
    axis, c, lo, hi, t = wall
    if axis == "H":
        return (lo, c - t / 2, hi, c + t / 2)
    return (c - t / 2, lo, c + t / 2, hi)


def is_exterior(wall, plan):
    return wall[4] == plan.EXT_T


def opening_heights(kind, plan):
    """(sill, head) of an opening above its floor."""
    if kind in PASSABLE:
        return 0.0, plan.DOOR_HEAD
    return plan.WINDOW_SILL, plan.WINDOW_SILL + plan.WINDOW_H


def attach_openings(floor, plan):
    """Pair each opening with the wall it cuts. Returns {wall index: [opening]}."""
    walls = plan.PLAN[floor]["walls"]
    by_wall = {i: [] for i in range(len(walls))}
    for op in plan.PLAN[floor]["openings"]:
        kind, name, axis, c, at, width = op
        lo, hi = at - width / 2, at + width / 2
        hits = [
            i for i, w in enumerate(walls)
            if w[0] == axis and abs(w[1] - c) < EPS and w[2] - EPS <= lo and hi <= w[3] + EPS
        ]
        if len(hits) != 1:
            raise PlanError(f"F{floor}-{name}: found {len(hits)} walls on {axis} {c} to hold it")
        by_wall[hits[0]].append(op)
    for i, ops in by_wall.items():
        ops.sort(key=lambda o: o[4])
        for a, b in zip(ops, ops[1:]):
            if a[4] + a[5] / 2 > b[4] - b[5] / 2 - EPS:
                raise PlanError(f"F{floor}: openings {a[1]} and {b[1]} overlap")
    return by_wall


def wall_pieces(floor, plan):
    """Cut every wall of a floor at its openings.

    Returns a list of dicts. kind "wall" is a box from z0 to z1 above the
    floor. kind "window" is one stock Window spanning the full wall height.
    """
    walls = plan.PLAN[floor]["walls"]
    by_wall = attach_openings(floor, plan)
    top = plan.FLOORS[-1]
    pieces = []
    for i, wall in enumerate(walls):
        axis, c, lo, hi, t = wall
        if is_exterior(wall, plan):
            height = plan.STOREY + (plan.PARAPET if floor == top else 0.0)
        else:
            height = plan.CLEAR_HEIGHT

        def box(a, b, z0, z1):
            if b - a > EPS and z1 - z0 > EPS:
                pieces.append({"kind": "wall", "axis": axis, "c": c, "lo": a, "hi": b,
                               "t": t, "z0": z0, "z1": z1})

        cursor = lo
        for kind, name, _, _, at, width in by_wall[i]:
            a, b = at - width / 2, at + width / 2
            sill, head = opening_heights(kind, plan)
            box(cursor, a, 0.0, height)
            if kind == "window":
                # The stock Window brings its own wall below and above the
                # glass, up to one storey. The parapet goes on top.
                pieces.append({"kind": "window", "axis": axis, "c": c, "lo": a, "hi": b,
                               "t": t, "z0": 0.0, "z1": plan.STOREY, "name": name})
                box(a, b, plan.STOREY, height)
            else:
                box(a, b, 0.0, sill)
                box(a, b, head, height)
            cursor = b
        box(cursor, hi, 0.0, height)
    return pieces


def piece_rect(p):
    return wall_rect((p["axis"], p["c"], p["lo"], p["hi"], p["t"]))


def tile(bounds, holes):
    """Cut `bounds` minus `holes` into disjoint rectangles: the largest
    rectangle that fits first, then the largest in what is left, and so on.

    A robot's foot that lands on the joint between two slabs can catch on
    their edges, so the joints are few and short and mostly beside the
    holes, and the open floor between the shafts is one slab."""
    x0, y0, x1, y1 = bounds
    xs = sorted({x0, x1} | {v for h in holes for v in (h[0], h[2]) if x0 < v < x1})
    ys = sorted({y0, y1} | {v for h in holes for v in (h[1], h[3]) if y0 < v < y1})
    nx, ny = len(xs) - 1, len(ys) - 1

    def in_hole(cx, cy):
        return any(h[0] < cx < h[2] and h[1] < cy < h[3] for h in holes)

    free = [[not in_hole((xs[i] + xs[i + 1]) / 2, (ys[j] + ys[j + 1]) / 2) for i in range(nx)] for j in range(ny)]
    tiles = []
    while any(any(row) for row in free):
        best = None
        for j0 in range(ny):
            for i0 in range(nx):
                i1 = nx
                for j1 in range(j0, ny):
                    k = i0
                    while k < i1 and free[j1][k]:
                        k += 1
                    i1 = k
                    if i1 == i0:
                        break
                    r = (xs[i0], ys[j0], xs[i1], ys[j1 + 1])
                    key = (round(area(r), 6), -j0, -i0)
                    if best is None or key > best[0]:
                        best = (key, r, i0, j0, i1, j1 + 1)
        _, r, i0, j0, i1, j1 = best
        tiles.append(r)
        for j in range(j0, j1):
            for i in range(i0, i1):
                free[j][i] = False
    return sorted(tiles)


def area(r):
    return (r[2] - r[0]) * (r[3] - r[1])


def space_at(floor, x, y, plan):
    """Name of the space containing a point, or None for outside or void."""
    for name, _, rects in plan.PLAN[floor]["spaces"]:
        if any(r[0] <= x <= r[2] and r[1] <= y <= r[3] for r in rects):
            return name
    return None


def exit_stair_segments(plan):
    """The exit stair's flights, bottom to top."""
    st = plan.EXIT_STAIR
    x0, _, x1, _ = st["core"]
    half = st["risers_per_flight"] * st["rise"]
    segs = []
    for k in st["storeys"]:
        z = (k - 1) * plan.STOREY
        east = (x1 - st["width"], st["flight_y0"], x1, st["flight_y1"])
        west = (x0, st["flight_y0"], x0 + st["width"], st["flight_y1"])
        segs.append({"id": f"SE-F{k}F{k + 1}-a", "rect": east, "climbs": "north",
                     "z0": z, "z1": z + half, "from": f"F{k}-SE", "to": f"SE-F{k}F{k + 1}-mid"})
        segs.append({"id": f"SE-F{k}F{k + 1}-b", "rect": west, "climbs": "south",
                     "z0": z + half, "z1": z + 2 * half,
                     "from": f"SE-F{k}F{k + 1}-mid", "to": f"F{k + 1}-SE"})
    return segs


# ── Checks ─────────────────────────────────────────────────────────────────

def raster_floor(floor, plan, cell, margin, inflate=0.0):
    """Occupancy at ground-robot height. Returns (grid, nx, ny, x_origin, y_origin).

    grid[j][i] is 1 where a robot centre cannot be. Windows and portals count
    as wall here because their sills are above a ground robot.
    """
    x0, y0 = -margin, -margin
    nx = round((plan.WIDTH + 2 * margin) / cell)
    ny = round((plan.DEPTH + 2 * margin) / cell)
    grid = [bytearray(nx) for _ in range(ny)]

    def fill(r):
        ia = max(0, math.floor((r[0] - inflate - x0) / cell + EPS))
        ib = min(nx, math.ceil((r[2] + inflate - x0) / cell - EPS))
        ja = max(0, math.floor((r[1] - inflate - y0) / cell + EPS))
        jb = min(ny, math.ceil((r[3] + inflate - y0) / cell - EPS))
        for j in range(ja, jb):
            grid[j][ia:ib] = b"\x01" * (ib - ia)

    for p in wall_pieces(floor, plan):
        if p["kind"] == "window" or p["z0"] < ROBOT_WIDTH:
            fill(piece_rect(p))
    fill(plan.WEST_WING)
    fill(plan.LIGHT_WELL)
    if floor > 1:
        # Above the ground floor there is nothing to stand on outside.
        for r in ((x0, y0, plan.WIDTH + margin, 0.0), (x0, plan.DEPTH, plan.WIDTH + margin, plan.DEPTH + margin),
                  (x0, y0, 0.0, plan.DEPTH + margin), (plan.WIDTH, y0, plan.WIDTH + margin, plan.DEPTH + margin)):
            fill(r)
    return grid, nx, ny, x0, y0


def reachable(floor, plan):
    """Cells a ROBOT_WIDTH robot can reach on a floor, as a set of (i, j)."""
    grid, nx, ny, x0, y0 = raster_floor(floor, plan, RASTER, MARGIN, inflate=ROBOT_WIDTH / 2)
    if floor == 1:
        # Start on the ground outside the entry, as a robot from staging does.
        entry = next(o for o in plan.PLAN[1]["openings"] if o[0] == "entry")
        sx, sy = entry[4], entry[3] - 1.5
    else:
        c = plan.EXIT_STAIR["core"]
        sx, sy = (c[0] + c[2]) / 2, (c[1] + plan.EXIT_STAIR["flight_y0"]) / 2
    start = (int((sx - x0) / RASTER), int((sy - y0) / RASTER))
    if grid[start[1]][start[0]]:
        raise PlanError(f"F{floor}: the start point for the reachability check is blocked")
    seen, stack = {start}, [start]
    while stack:
        i, j = stack.pop()
        for a, b in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)):
            if 0 <= a < nx and 0 <= b < ny and not grid[b][a] and (a, b) not in seen:
                seen.add((a, b))
                stack.append((a, b))
    return seen, x0, y0


def check_openings(plan):
    for floor in plan.FLOORS:
        walls = plan.PLAN[floor]["walls"]
        for kind, name, axis, c, at, width in plan.PLAN[floor]["openings"]:
            sill, head = opening_heights(kind, plan)
            oid = f"F{floor}-{name}"
            # A wall that meets this one inside the opening narrows it.
            clear_lo, clear_hi = at - width / 2, at + width / 2
            for w in walls:
                if w[0] == axis:
                    continue
                reach = max(w[4], plan.EXT_T) / 2 + EPS
                if not (w[2] - reach <= c <= w[3] + reach):
                    continue
                face_lo, face_hi = w[1] - w[4] / 2, w[1] + w[4] / 2
                if face_hi > clear_lo + EPS and face_lo < clear_hi - EPS:
                    if face_lo <= at <= face_hi:
                        clear_lo = clear_hi
                    elif w[1] < at:
                        clear_lo = max(clear_lo, face_hi)
                    else:
                        clear_hi = min(clear_hi, face_lo)
            clear = clear_hi - clear_lo
            if kind in PASSABLE and clear < MIN_DOOR - EPS:
                raise PlanError(f"{oid}: clear width {clear:.2f} m is under {MIN_DOOR} m")
            if kind == "portal" and (clear < MIN_PORTAL_W - EPS or head - sill < MIN_PORTAL_H - EPS):
                raise PlanError(f"{oid}: portal {clear:.2f} by {head - sill:.2f} m is too small")


def check_walls(plan):
    for floor in plan.FLOORS:
        walls = plan.PLAN[floor]["walls"]
        for i, a in enumerate(walls):
            if a[3] - a[2] <= EPS:
                raise PlanError(f"F{floor}: wall {a} has no length")
            for b in walls[i + 1:]:
                if a[0] == b[0] and abs(a[1] - b[1]) < EPS and a[2] < b[3] - EPS and b[2] < a[3] - EPS:
                    raise PlanError(f"F{floor}: walls {a} and {b} lie on top of each other")


def check_reachability(plan):
    """Every room and corridor can be reached by a ground robot."""
    unreachable_by_design = []
    for floor in plan.FLOORS:
        seen, x0, y0 = reachable(floor, plan)
        for name, kind, rects in plan.PLAN[floor]["spaces"]:
            inside = any(
                (i, j) in seen
                for r in rects
                for i in range(int((r[0] - x0) / RASTER), int((r[2] - x0) / RASTER))
                for j in range(int((r[1] - y0) / RASTER), int((r[3] - y0) / RASTER))
            )
            if kind == "shaft":
                unreachable_by_design.append(f"F{floor}-{name}")
            elif not inside:
                raise PlanError(f"F{floor}-{name}: a {ROBOT_WIDTH} m robot cannot reach it")
    return unreachable_by_design


def check_exit_stair(plan):
    st = plan.EXIT_STAIR
    x0, y0, x1, y1 = st["core"]
    n = st["risers_per_flight"]
    if abs(2 * n * st["rise"] - plan.STOREY) > EPS:
        raise PlanError("exit stair: the risers do not add up to one storey")
    if not 0.15 <= st["rise"] <= 0.20 or st["tread"] < 0.25:
        raise PlanError("exit stair: riser or tread outside a walkable range")
    if abs((st["flight_y1"] - st["flight_y0"]) - (n - 1) * st["tread"]) > EPS:
        raise PlanError("exit stair: flight length does not match its treads")
    if 2 * st["width"] > x1 - x0 + EPS:
        raise PlanError("exit stair: two flights do not fit side by side in the core")
    for label, depth in (("floor", st["flight_y0"] - y0), ("half", y1 - st["flight_y1"])):
        if depth < st["width"] - 0.1:
            raise PlanError(f"exit stair: the {label} landing is only {depth:.2f} m deep")
    # Each flight sits under the same flight one storey up, and each landing
    # under a slab or landing one storey up.
    headroom = plan.STOREY - max(st["rise"], st["landing_thickness"], plan.STRUCTURE)
    if headroom < MIN_HEADROOM:
        raise PlanError(f"exit stair: headroom {headroom:.2f} m")
    v = plan.EXIT_STAIR_VOID
    if not (abs(v[1] - st["flight_y0"]) < EPS and v[0] <= x0 + EPS and v[2] >= x1 - EPS and v[3] >= y1 - EPS):
        raise PlanError("exit stair: the slab void does not match the flights")


def slab_bounds(plan):
    """Slabs stop at the exterior wall centre lines, so a slab edge never
    shares a face with the facade."""
    h = plan.EXT_T / 2
    return (h, h, plan.WIDTH - h, plan.DEPTH - h)


def check_slabs(plan):
    bounds = slab_bounds(plan)

    def clipped(r):
        return max(0.0, min(r[2], bounds[2]) - max(r[0], bounds[0])) * \
            max(0.0, min(r[3], bounds[3]) - max(r[1], bounds[1]))
    for label, holes in (("floor", plan.SLAB_HOLES), ("roof", plan.ROOF_HOLES)):
        for i, a in enumerate(holes):
            for b in holes[i + 1:]:
                if a[0] < b[2] and b[0] < a[2] and a[1] < b[3] and b[1] < a[3]:
                    raise PlanError(f"{label} slab: two holes overlap")
        tiles = tile(bounds, holes)
        want = area(bounds) - sum(clipped(h) for h in holes)
        if abs(sum(area(t) for t in tiles) - want) > 1e-4:
            raise PlanError(f"{label} slab: tiles do not cover the plan exactly")
        for i, a in enumerate(tiles):
            for b in tiles[i + 1:]:
                if a[0] < b[2] - EPS and b[0] < a[2] - EPS and a[1] < b[3] - EPS and b[1] < a[3] - EPS:
                    raise PlanError(f"{label} slab: two tiles overlap")


def run_checks(plan):
    """Run every check. Returns the spaces that are closed on purpose."""
    check_walls(plan)
    for floor in plan.FLOORS:
        attach_openings(floor, plan)
    check_openings(plan)
    check_exit_stair(plan)
    check_slabs(plan)
    return check_reachability(plan)


# ── Ground truth ───────────────────────────────────────────────────────────

def sector_id(floor, col, row):
    return f"F{floor}-{chr(ord('A') + col)}{row + 1}"


def build_truth(plan):
    r2 = lambda v: round(v, 4)  # noqa: E731
    rect = lambda r: [r2(v) for v in r]  # noqa: E731
    truth = {
        "source": "NBSIR 88-3800, figures 2 and 5",
        "frame": "origin at the outer south-west corner, x east, y north, z up, metres",
        "footprint": [plan.WIDTH, plan.DEPTH],
        "storey": plan.STOREY,
        "clear_height": plan.CLEAR_HEIGHT,
        "floor_z": {str(k): r2((k - 1) * plan.STOREY) for k in plan.FLOORS},
        "sector_size": plan.SECTOR,
        "staging": rect(plan.STAGING),
        "west_wing": rect(plan.WEST_WING),
        "light_well": rect(plan.LIGHT_WELL),
        "floors": {},
    }
    cols = math.ceil(plan.WIDTH / plan.SECTOR - EPS)
    rows = math.ceil(plan.DEPTH / plan.SECTOR - EPS)
    for floor in plan.FLOORS:
        spaces = {
            f"F{floor}-{name}": {"kind": kind, "rects": [rect(r) for r in rects]}
            for name, kind, rects in plan.PLAN[floor]["spaces"]
        }
        doors, windows = [], []
        for kind, name, axis, c, at, width in plan.PLAN[floor]["openings"]:
            sill, head = opening_heights(kind, plan)
            x, y = (at, c) if axis == "H" else (c, at)
            entry = {"id": f"F{floor}-{name}", "kind": kind, "axis": axis,
                     "x": r2(x), "y": r2(y), "width": r2(width), "sill": r2(sill), "head": r2(head)}
            if kind in PASSABLE:
                # The two spaces a door joins are the ones half a metre to
                # either side of it.
                d = 0.5
                sides = [(x, y - d), (x, y + d)] if axis == "H" else [(x - d, y), (x + d, y)]
                entry["joins"] = [
                    (f"F{floor}-{s}" if s else "outside")
                    for s in (space_at(floor, px, py, plan) for px, py in sides)
                ]
                entry["state"] = "open"
                doors.append(entry)
            else:
                entry["glazed"] = kind == "window"
                windows.append(entry)
        grid, nx, ny, x0, y0 = raster_floor(floor, plan, TRUTH_CELL, 0.0)
        sectors = {}
        for col in range(cols):
            for row in range(rows):
                ia, ib = round(col * plan.SECTOR / TRUTH_CELL), min(nx, round((col + 1) * plan.SECTOR / TRUTH_CELL))
                ja, jb = round(row * plan.SECTOR / TRUTH_CELL), min(ny, round((row + 1) * plan.SECTOR / TRUTH_CELL))
                free = sum(1 for j in range(ja, jb) for i in range(ia, ib) if not grid[j][i])
                sectors[sector_id(floor, col, row)] = {
                    "rect": rect((col * plan.SECTOR, row * plan.SECTOR,
                                  min(plan.WIDTH, (col + 1) * plan.SECTOR), min(plan.DEPTH, (row + 1) * plan.SECTOR))),
                    "free_frac": round(free / ((ib - ia) * (jb - ja)), 3),
                }
        # Run lengths per row, south to north, starting with a free run.
        occupancy = []
        for row_cells in grid:
            runs, current, count = [], 0, 0
            for v in row_cells:
                if v == current:
                    count += 1
                else:
                    runs.append(count)
                    current, count = v, 1
            runs.append(count)
            occupancy.append(runs)
        truth["floors"][str(floor)] = {
            "spaces": spaces, "doors": doors, "windows": windows, "sectors": sectors,
            "occupancy": {"cell": TRUTH_CELL, "nx": nx, "ny": ny, "rows": occupancy},
        }
    truth["exit_stair"] = [
        {**s, "rect": rect(s["rect"]), "z0": r2(s["z0"]), "z1": r2(s["z1"]),
         "rise": plan.EXIT_STAIR["rise"], "tread": plan.EXIT_STAIR["tread"], "width": plan.EXIT_STAIR["width"]}
        for s in exit_stair_segments(plan)
    ]
    return truth


# ── World emission ─────────────────────────────────────────────────────────

CONCRETE = "PBRAppearance { baseColor 0.62 0.61 0.58 roughness 1 metalness 0 }"
STEEL = "PBRAppearance { baseColor 0.35 0.36 0.38 roughness 0.7 metalness 0 }"
MASONRY = "PBRAppearance { baseColor 0.55 0.33 0.26 roughness 1 metalness 0 }"
# The stage world's shell: the facade and the slabs are see-through so the
# agents inside can be watched from outside.
SHELL = "PBRAppearance { baseColor 0.8 0.82 0.86 transparency 0.9 roughness 1 metalness 0 }"
PARTITION_GLASS = "PBRAppearance { baseColor 0.9 0.9 0.92 transparency 0.55 roughness 1 metalness 0 }"
SLAB_GLASS = "PBRAppearance { baseColor 0.62 0.61 0.58 transparency 0.85 roughness 1 metalness 0 }"
GROUND = "PBRAppearance { baseColor 0.32 0.33 0.32 roughness 1 metalness 0 }"
PAD = "PBRAppearance { baseColor 0.9 0.75 0.1 roughness 1 metalness 0 }"


def solid_box(name, x0, y0, z0, x1, y1, z1, appearance=CONCRETE, yaw=0.0, collide=True):
    """A static box. With yaw it turns about its own centre."""
    size = f"{num(x1 - x0)} {num(y1 - y0)} {num(z1 - z0)}"
    rot = f"  rotation 0 0 1 {num(yaw)}\n" if yaw else ""
    bound = f"  boundingObject Box {{ size {size} }}\n" if collide else ""
    return (
        f"Solid {{\n"
        f"  translation {num((x0 + x1) / 2)} {num((y0 + y1) / 2)} {num((z0 + z1) / 2)}\n{rot}"
        f"  children [\n    Shape {{\n      appearance {appearance}\n"
        f"      geometry Box {{ size {size} }}\n    }}\n  ]\n"
        f"  name \"{name}\"\n{bound}}}\n"
    )


def emit_piece(p, floor, index, plan, see_through=False):
    """One wall box or window as a stock proto. Both have their origin at the
    bottom centre and their length along local y."""
    z = (floor - 1) * plan.STOREY + p["z0"]
    mid = (p["lo"] + p["hi"]) / 2
    x, y = (mid, p["c"]) if p["axis"] == "H" else (p["c"], mid)
    rot = "  rotation 0 0 1 1.5708\n" if p["axis"] == "H" else ""
    size = f"{num(p['t'])} {num(p['hi'] - p['lo'])} {num(p['z1'] - p['z0'])}"
    head = f"  translation {num(x)} {num(y)} {num(z)}\n{rot}"
    glass = see_through
    shell = SHELL if p["t"] == plan.EXT_T else PARTITION_GLASS
    if p["kind"] == "window":
        look = f"  wallAppearance {shell}\n" if glass else ""
        return (
            f"Window {{\n{head}  name \"f{floor} {p['name'].lower()}\"\n  size {size}\n"
            f"  bottomWallHeight {num(plan.WINDOW_SILL)}\n  windowHeight {num(plan.WINDOW_H)}\n{look}}}\n"
        )
    look = f"  appearance {shell}\n" if glass else ""
    return f"Wall {{\n{head}  name \"f{floor} wall {index:03d}\"\n  size {size}\n{look}}}\n"


def emit_exit_stair(plan):
    st = plan.EXIT_STAIR
    x0, _, x1, y1 = st["core"]
    n = st["risers_per_flight"] - 1  # the landing is the last riser
    step = f"{num(st['tread'])} {num(st['width'])} {num(st['rise'])}"
    rail = (
        f"StraightStairsRail {{ run {num(n * st['tread'])} rise {num(n * st['rise'])} "
        f"appearance {STEEL} }}"
    )
    out = []
    for seg in exit_stair_segments(plan):
        r = seg["rect"]
        north = seg["climbs"] == "north"
        # The proto's origin is the centre of its first tread and it climbs
        # along local +x. Local +y, the left side, faces the stair well for
        # both flights.
        y = r[1] + st["tread"] / 2 if north else r[3] - st["tread"] / 2
        yaw = math.pi / 2 if north else -math.pi / 2
        out.append(
            f"StraightStairs {{\n"
            f"  translation {num((r[0] + r[2]) / 2)} {num(y)} {num(seg['z0'])}\n"
            f"  rotation 0 0 1 {num(yaw)}\n"
            f"  name \"{seg['id'].lower()}\"\n"
            f"  stepSize {step}\n  stepRise {num(st['rise'])}\n  nSteps {n}\n"
            f"  stepAppearance {CONCRETE}\n  stringerAppearance {STEEL}\n"
            f"  leftRail [\n    {rail}\n  ]\n  rightRail []\n"
            f"  startingStairs FALSE\n}}\n"
        )
        if north:
            out.append(solid_box(
                f"{seg['id'][:-2].lower()} half landing",
                x0, st["flight_y1"], seg["z1"] - st["landing_thickness"], x1, y1, seg["z1"]))
    return "".join(out)


def emit_central_stair(plan):
    cs = plan.CENTRAL_STAIR
    cx, cy = cs["centre"]
    n = cs["treads_per_turn"]
    rise = plan.STOREY / n
    out = [solid_box("central stair post", cx - 0.08, cy - 0.08, 0.0, cx + 0.08, cy + 0.08,
                     len(cs["storeys"]) * plan.STOREY + 1.0, STEEL)]
    half_w = math.pi * cs["radius"] / n  # tread width at mid radius
    for i in range(n * len(cs["storeys"])):
        a = 2 * math.pi * i / n
        mx, my = cx + math.cos(a) * cs["radius"] / 2, cy + math.sin(a) * cs["radius"] / 2
        z = (i + 1) * rise
        out.append(solid_box(
            f"central stair tread {i:02d}",
            mx - cs["radius"] / 2, my - half_w / 2, z - 0.05, mx + cs["radius"] / 2, my + half_w / 2, z,
            yaw=a))
    return "".join(out)


def viewpoint(position, yaw, pitch, follow=None):
    """Viewpoint text for a camera at `position`, turned `yaw` about z and
    then tipped down by `pitch`. A Webots camera looks along its +x."""
    cz, sz, cy, sy = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2), math.sin(pitch / 2)
    w, x, y, z = cz * cy, -sz * sy, cz * sy, sz * cy
    angle = 2 * math.acos(max(-1.0, min(1.0, w)))
    s = math.sqrt(max(1e-12, 1 - w * w))
    return (
        f"Viewpoint {{\n  orientation {num(x / s)} {num(y / s)} {num(z / s)} {num(angle)}\n"
        f"  position {' '.join(num(v) for v in position)}\n"
        + (f'  follow "{follow}"\n' if follow else "") + "}\n"
    )


def build_world(plan, probe_drone=False, stage=False, spot_demo=False):
    protos = [
        "objects/backgrounds/protos/TexturedBackground.proto",
        "objects/backgrounds/protos/TexturedBackgroundLight.proto",
        "objects/floors/protos/Floor.proto",
        "objects/apartment_structure/protos/Wall.proto",
        "objects/apartment_structure/protos/Window.proto",
        "objects/stairs/protos/StraightStairs.proto",
        "objects/stairs/protos/StraightStairsRail.proto",
    ]
    if probe_drone or stage:
        protos.append("robots/dji/mavic/protos/Mavic2Pro.proto")
    if stage:
        protos += ["robots/bitcraze/crazyflie/protos/Crazyflie.proto",
                   "robots/boston_dynamics/spot/protos/Spot.proto",
                   "devices/velodyne/protos/VelodyneVLP-16.proto",
                   "devices/orbbec/protos/Astra.proto"]
    slab_look = SLAB_GLASS if stage else CONCRETE
    parts = [
        "#VRML_SIM R2025a utf8\n"
        "# GENERATED by worlds/gen_building.py from worlds/plaza_plan.py. Edit those, not this.\n\n"
        + "".join(f'EXTERNPROTO "{PROTO_ROOT}/{p}"\n' for p in protos)
        + "\nWorldInfo {\n"
        '  info [\n    "Simulation 4: the seven-storey wing of the Plaza Hotel, Washington DC,"\n'
        '    "after NBSIR 88-3800. Three floors are modelled."\n  ]\n'
        '  title "Plaza Hotel east wing"\n'
        f"  basicTimeStep {16 if stage else 8}\n}}\n"
        + (viewpoint((13.2, -8.0, 2.8), math.radians(135), math.radians(21), follow="g1")
           if spot_demo else
           viewpoint((plan.WIDTH + 9, -14, 21), math.radians(128), math.radians(36)) if stage else
           viewpoint((plan.WIDTH + 14, -20, 22), math.radians(129), math.radians(26)))
        + "TexturedBackground {\n}\nTexturedBackgroundLight {\n}\n"
        # The ground plane doubles as the ground-floor surface.
        f"Floor {{\n  translation {num(plan.WIDTH / 2 - 4)} {num(plan.DEPTH / 2)} 0\n"
        "  name \"ground\"\n  size 70 70\n"
        f"  appearance {GROUND}\n}}\n"
    ]
    s = plan.STAGING
    parts.append(solid_box("staging pad", s[0], s[1], 0.0, s[2], s[3], 0.004, PAD, collide=False))
    w = plan.WEST_WING
    parts.append(solid_box("west wing", w[0], w[1], 0.0, w[2], w[3],
                           len(plan.FLOORS) * plan.STOREY, MASONRY))

    bounds = slab_bounds(plan)
    top = plan.FLOORS[-1]
    for floor in plan.FLOORS:
        parts.append(f"\n# Floor {floor}\n")
        if floor == 1:
            # The ground plane carries the robots. This skin only gives the
            # ground floor the colour of the slabs above.
            for i, t in enumerate(tile(bounds, [plan.LIGHT_WELL])):
                parts.append(solid_box(f"f1 floor {i:02d}", t[0], t[1], 0.0, t[2], t[3], 0.003, collide=False))
        else:
            z = (floor - 1) * plan.STOREY
            for i, t in enumerate(tile(bounds, plan.SLAB_HOLES)):
                parts.append(solid_box(f"f{floor} slab {i:02d}", t[0], t[1], z - plan.STRUCTURE, t[2], t[3], z,
                                       slab_look))
        for i, p in enumerate(wall_pieces(floor, plan)):
            parts.append(emit_piece(p, floor, i, plan, see_through=stage))
    parts.append("\n# Roof\n")
    z = top * plan.STOREY
    # The stage world has no roof, so the top floor can be watched from above.
    for i, t in enumerate(tile(bounds, plan.ROOF_HOLES) if not stage else []):
        parts.append(solid_box(f"roof slab {i:02d}", t[0], t[1], z - plan.STRUCTURE, t[2], t[3], z, slab_look))
    c = plan.EXIT_STAIR["core"]
    if not stage:
        parts.append(solid_box("stair penthouse", c[0] - 0.06, c[1] - 0.06, z, plan.WIDTH, plan.DEPTH, z + 2.2,
                               MASONRY))

    parts.append("\n# Exit stair\n" + emit_exit_stair(plan))
    parts.append("\n# Central winding stair\n" + emit_central_stair(plan))

    if probe_drone:
        parts.append(
            "\n# A stock Mavic under its stock keyboard controller, for flying the\n"
            "# building by hand.\n"
            f"Mavic2Pro {{\n  translation {num((s[0] + s[2]) / 2)} {num((s[1] + s[3]) / 2)} 0.1\n"
            "  rotation 0 0 1 1.5708\n  name \"probe\"\n  controller \"mavic2pro\"\n}\n"
        )
    if stage:
        parts.append(emit_stage(plan, spot_demo))
    return "".join(parts)


# The fleet on the stage: (id, proto, marker colour). Vendor A flies Mavics,
# vendor B flies Crazyflies, and the ground robots are Spots.
STAGE_FLEET = [("a1", "Mavic2Pro", "0.1 0.5 1"), ("a2", "Mavic2Pro", "0.1 0.5 1"),
               ("a3", "Mavic2Pro", "0.1 0.5 1"), ("b1", "Crazyflie", "0.2 1 0.3"),
               ("b2", "Crazyflie", "0.2 1 0.3"), ("b3", "Crazyflie", "0.2 1 0.3"),
               ("g1", "Spot", "1 0.6 0"), ("g2", "Spot", "1 0.6 0")]
STAGE_VICTIMS = 3
REST_Z = {"Mavic2Pro": 0.07, "Crazyflie": 0.02, "Spot": 0.62}


def glow(color, transparency=0.0):
    return (f"PBRAppearance {{ baseColor {color} emissiveColor {color} "
            f"transparency {num(transparency)} roughness 1 metalness 0 }}")


# The slots on the Spot model are turned a third of a turn from the body's
# axes. This turns a device back so it looks forward and stands upright. In
# a slot, up is +y and forward is -z.
SLOT = "rotation 0.57735 -0.57735 -0.57735 -2.094395"
SPOT_SENSORS = (
    f"  middleExtension [\n"
    f"    VelodyneVLP-16 {{\n      translation 0 0.05 0\n      {SLOT}\n"
    f"      name \"lidar\"\n      enablePhysics FALSE\n    }}\n  ]\n"
    f"  frontExtension [\n"
    f"    Astra {{\n      translation 0 0.03 -0.1\n      {SLOT}\n      name \"rgbd\"\n    }}\n"
    # Webots has no thermal sensor. This camera reports the tagged objects
    # in view, and the victims and the fire carry the tag.
    f"    Camera {{\n      translation 0 0.08 -0.1\n      {SLOT}\n      name \"thermal\"\n"
    f"      fieldOfView 1.0\n      width 160\n      height 120\n"
    f"      recognition Recognition {{\n        maxRange 8\n        occlusion 1\n      }}\n    }}\n  ]\n")


def emit_stage(plan, spot_demo=False):
    """The actors: the fleet, the victims and the fire. The drones have no
    controller: the supervisor at the end, sar_stage, moves them from the
    scene the world node publishes. Each ground robot walks itself with
    controllers/sar_spot."""
    s = plan.STAGING
    out = ["\n# The fleet. Each drone flies itself under controllers/sar_fly.\n"]
    for i, (agent, proto, color) in enumerate(STAGE_FLEET):
        x, y = s[0] + 0.75 + 1.5 * (i % 4), s[1] + 1.0 + 2.0 * (i // 4)
        if proto == "Spot":
            args = f'"{agent}" "demo"' if spot_demo and agent == "g1" else f'"{agent}"'
            own = (f"  controller \"sar_spot\"\n  controllerArgs [ {args} ]\n"
                   f"  supervisor TRUE\n" + SPOT_SENSORS)
        else:
            # No camera on the stage Mavics: an idle one still puts a black
            # overlay over the 3D view.
            own = "  controller \"sar_fly\"\n" + ("  cameraSlot []\n" if proto == "Mavic2Pro" else "")
        out.append(
            f"DEF {agent.upper()} {proto} {{\n  translation {num(x)} {num(y)} {num(REST_Z[proto])}\n"
            f"  rotation 0 0 1 1.5708\n  name \"{agent}\"\n" + own + "}\n"
            # A bright marker rides above each agent, so a 9 cm Crazyflie
            # can be found inside the building.
            f"DEF MARK_{agent.upper()} Solid {{\n  translation {num(x)} {num(y)} 0.6\n  children [\n"
            f"    Shape {{\n      appearance {glow(color)}\n      geometry Sphere {{ radius 0.2 }}\n    }}\n"
            f"  ]\n  name \"mark {agent}\"\n}}\n")
    out.append("\n# Victims, parked under the ground until the scene places them.\n")
    body = glow("1 0.1 0.6")
    for i in range(STAGE_VICTIMS):
        out.append(
            f"DEF VICTIM_{i + 1} Solid {{\n  translation {num(i)} 0 -20\n  children [\n"
            f"    Pose {{\n      translation 0 0 0.17\n      rotation 0 1 0 1.5708\n      children [\n"
            f"        Shape {{\n          appearance {body}\n"
            f"          geometry Capsule {{ height 1.0 radius 0.16 }}\n        }}\n      ]\n    }}\n"
            f"    Pose {{\n      translation 0.78 0 0.17\n      children [\n"
            f"        Shape {{\n          appearance {body}\n"
            f"          geometry Sphere {{ radius 0.13 }}\n        }}\n      ]\n    }}\n"
            f"  ]\n  name \"victim {i + 1}\"\n  model \"person\"\n"
            f"  recognitionColors [\n    1 0.1 0.6\n  ]\n}}\n")
    out.append("\n# Fire and smoke, one per space that can hold it, parked under the\n"
               "# ground until that space burns.\n")
    for floor in plan.FLOORS:
        z = (floor - 1) * plan.STOREY
        for name, kind, rects in plan.PLAN[floor]["spaces"]:
            if kind not in ("room", "stair_central"):
                continue
            r = rects[0]
            look = glow("0.35 0.35 0.35", 0.45) if kind == "stair_central" else glow("1 0.35 0", 0.35)
            h = plan.CLEAR_HEIGHT - 0.1 if kind == "stair_central" else 1.4
            size = f"{num(r[2] - r[0] - 0.3)} {num(r[3] - r[1] - 0.3)} {num(h)}"
            out.append(
                f"DEF FIRE_F{floor}_{name} Solid {{\n"
                f"  translation {num((r[0] + r[2]) / 2)} {num((r[1] + r[3]) / 2)} {num(z + h / 2 + 0.02 - 100)}\n"
                f"  children [\n    Shape {{\n      appearance {look}\n"
                f"      geometry Box {{ size {size} }}\n      castShadows FALSE\n    }}\n  ]\n"
                f"  name \"fire f{floor} {name.lower()}\"\n  model \"fire\"\n"
                f"  recognitionColors [\n    1 0.35 0\n  ]\n}}\n")
    out.append(
        "\n# The stage hand: reads /sar/world over rosbridge and moves everything above.\n"
        "DEF STAGE Robot {\n  name \"stage\"\n  controller \"sar_stage\"\n  supervisor TRUE\n}\n")
    return "".join(out)


def viewer_plan_text(plan):
    """The floor plans as a script the viewer loads with a <script> tag, so
    the page works when opened straight from disk."""
    r2 = lambda r: [round(v, 3) for v in r]  # noqa: E731
    floors = {}
    for floor in plan.FLOORS:
        walls, windows, sills = [], [], []
        for p in wall_pieces(floor, plan):
            if p["kind"] == "window":
                windows.append(r2(piece_rect(p)))
            elif p["z0"] == 0 and p["z1"] > 2.2:
                walls.append(r2(piece_rect(p)))
            elif p["z0"] == 0:
                sills.append(r2(piece_rect(p)))
        floors[str(floor)] = {
            "walls": walls, "windows": windows, "portals": sills,
            "spaces": {f"F{floor}-{name}": {"kind": kind, "rects": [r2(r) for r in rects]}
                       for name, kind, rects in plan.PLAN[floor]["spaces"]},
        }
    doc = {
        "width": plan.WIDTH, "depth": plan.DEPTH, "storey": plan.STOREY, "sector": plan.SECTOR,
        "staging": r2(plan.STAGING), "west_wing": r2(plan.WEST_WING), "light_well": r2(plan.LIGHT_WELL),
        "stair": [{"id": s["id"], "rect": r2(s["rect"])} for s in exit_stair_segments(plan)],
        "floors": floors,
    }
    return ("// GENERATED by worlds/gen_building.py from worlds/plaza_plan.py. Edit those, not this.\n"
            "window.PLAZA = " + json.dumps(doc, sort_keys=True, separators=(",", ":")) + ";\n")


# Cameras built into the stock bodies. Webots draws an overlay for each one
# over the 3D view, even though nothing on the stage uses them.
STAGE_CAMERAS = {"Mavic2Pro": [], "Crazyflie": ["camera"],
                 "Spot": ["left flank camera", "left head camera", "rear camera",
                          "right flank camera", "right head camera",
                          "rgbd rgb", "rgbd depth", "thermal", "lidar"]}


def write_stage_project(path):
    """Hide the stage bodies' camera overlays.

    Webots keeps overlay visibility in the world's hidden project file, not
    in the world, so this writes that file. An existing one keeps its window
    layout and only has its overlays switched off. The file is Webots' own
    editor state and is not committed.
    """
    hidden = [f"renderingDevicePerspectives: {agent}:{cam};0;1;0;0"
              for agent, proto, _ in STAGE_FLEET for cam in STAGE_CAMERAS[proto]]
    keep = []
    if path.exists():
        keep = [line for line in path.read_text().splitlines()
                if line and not line.startswith("renderingDevicePerspectives:")]
    if not keep:
        keep = ["Webots Project File version R2025a"]
    path.write_text("\n".join(keep + hidden) + "\n")


def truth_text(plan):
    return json.dumps(build_truth(plan), indent=1, sort_keys=True) + "\n"


def site_text(plan):
    """What the team is given before a mission, and all it is given: the
    outline of the target building and where the staging pad is. No floors,
    no openings, nothing of the inside."""
    t = build_truth(plan)
    site = {k: t[k] for k in ("frame", "footprint", "sector_size", "staging")}
    return json.dumps(site, indent=1, sort_keys=True) + "\n"


def build(plan=plaza_plan, probe_drone=False):
    """Check the plan and return (world text, truth text)."""
    run_checks(plan)
    return build_world(plan, probe_drone), truth_text(plan)


# ── Floor plan drawings ────────────────────────────────────────────────────

def floor_svg(floor, plan, scale=40):
    W, D = plan.WIDTH, plan.DEPTH
    px = lambda v: f"{v * scale:.1f}"  # noqa: E731
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{px(W + 1)}" height="{px(D + 1)}" '
           f'viewBox="{px(-0.5)} {px(-0.5)} {px(W + 1)} {px(D + 1)}" font-family="monospace" font-size="11">',
           f'<rect x="{px(-0.5)}" y="{px(-0.5)}" width="{px(W + 1)}" height="{px(D + 1)}" fill="#fff"/>']
    for name, kind, rects in plan.PLAN[floor]["spaces"]:
        fill = {"room": "#f4f1e8", "corridor": "#e3ecf5", "stair_exit": "#d9f0d9",
                "stair_central": "#f5dede", "shaft": "#ddd"}[kind]
        for r in rects:
            out.append(f'<rect x="{px(r[0])}" y="{px(D - r[3])}" width="{px(r[2] - r[0])}" '
                       f'height="{px(r[3] - r[1])}" fill="{fill}"/>')
        r = rects[0]
        out.append(f'<text x="{px((r[0] + r[2]) / 2)}" y="{px(D - (r[1] + r[3]) / 2)}" '
                   f'text-anchor="middle">{name}</text>')
    for p in wall_pieces(floor, plan):
        r = piece_rect(p)
        color = "#58a" if p["kind"] == "window" else ("#222" if p["z0"] == 0 and p["z1"] > 2.2 else
                                                      ("#c80" if p["z0"] == 0 else "none"))
        if color != "none":
            out.append(f'<rect x="{px(r[0])}" y="{px(D - r[3])}" width="{px(r[2] - r[0])}" '
                       f'height="{px(r[3] - r[1])}" fill="{color}"/>')
    for seg in exit_stair_segments(plan):
        if seg["id"].startswith(f"SE-F{floor}"):
            r = seg["rect"]
            out.append(f'<rect x="{px(r[0])}" y="{px(D - r[3])}" width="{px(r[2] - r[0])}" '
                       f'height="{px(r[3] - r[1])}" fill="none" stroke="#283"/>')
    out.append(f'<text x="0" y="{px(D + 0.4)}">F{floor}: black wall, blue glazed window, '
               f'orange portal (wall below the sill)</text></svg>')
    return "\n".join(out) + "\n"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--probe-drone", action="store_true",
                    help="also write plaza_probe.wbt with a hand-flown Mavic on the staging pad")
    ap.add_argument("--spot-demo", action="store_true",
                    help="also write plaza_spot_demo.wbt: one ground robot walks a fixed route "
                         "up the exit stair and back, with nothing else running")
    ap.add_argument("--svg", metavar="DIR", help="write one floor plan drawing per floor into DIR")
    args = ap.parse_args(argv)
    try:
        closed = run_checks(plaza_plan)
        world = build_world(plaza_plan)
        truth = truth_text(plaza_plan)
    except PlanError as e:
        print(f"gen_building: {e}", file=sys.stderr)
        return 1
    OUT_WORLD.write_text(world)
    OUT_TRUTH.write_text(truth)
    OUT_SITE.write_text(site_text(plaza_plan))
    print(f"wrote {OUT_SITE.name}")
    print(f"wrote {OUT_WORLD.name}: {world.count(chr(10) + 'Wall {')} wall boxes, "
          f"{world.count(chr(10) + 'Window {')} windows, {world.count(chr(10) + 'Solid {')} solids")
    print(f"wrote {OUT_TRUTH.name}")
    print(f"checks passed. closed by design: {', '.join(closed)}")
    OUT_STAGE.write_text(build_world(plaza_plan, stage=True))
    print(f"wrote {OUT_STAGE.name}")
    write_stage_project(OUT_STAGE_PROJECT)
    OUT_VIEWER.write_text(viewer_plan_text(plaza_plan))
    print(f"wrote viewer/{OUT_VIEWER.name}")
    if args.probe_drone:
        OUT_PROBE.write_text(build_world(plaza_plan, probe_drone=True))
        print(f"wrote {OUT_PROBE.name}")
    if args.spot_demo:
        OUT_SPOT_DEMO.write_text(build_world(plaza_plan, stage=True, spot_demo=True))
        write_stage_project(HERE / ".plaza_spot_demo.wbproj")
        print(f"wrote {OUT_SPOT_DEMO.name}")
    if args.svg:
        out = pathlib.Path(args.svg)
        out.mkdir(parents=True, exist_ok=True)
        for floor in plaza_plan.FLOORS:
            (out / f"plaza_F{floor}.svg").write_text(floor_svg(floor, plaza_plan))
        print(f"wrote floor plans to {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
