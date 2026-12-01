"""sar_plan: what is known of the building, and route planning in it.

Three things live here, and they must not be mixed up:

  * Plan is the truth: the whole floor plan from worlds/plaza_truth.json.
    Only the world (sar_world.py) reads it, to answer what an agent's
    sensors show. No agent brain is given it.
  * Site is what an agent knows: the outline of the target and where the
    staging pad is, which it is given from worlds/plaza_site.json, and the
    floors and the openings in
    the outside wall, which the team's survey found. Nothing of the
    interior, and not where the exit is.
  * Chart plans routes on a map of cells the agents built themselves with
    their range sensors. A cell nobody has seen is closed.

Pure Python, no ROS. Positions are metres in the building frame.
"""

from __future__ import annotations

import heapq
import json
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
TRUTH = os.path.join(HERE, "..", "worlds", "plaza_truth.json")
SITE = os.path.join(HERE, "..", "worlds", "plaza_site.json")

CELL = 0.1
RADIUS = 0.3                 # clearance from walls on the true plan, for placing the victims
CLEAR = 0.2                  # clearance a route keeps from the walls on the agents' own map
FLY_CLEAR = 0.2              # and a drone's route: it is not sure of where it is to a few centimetres
FLY_HEIGHT = 1.2             # drone cruise height above a floor
PORTAL_HEIGHT = 1.65         # middle of a window opening above its floor
RING = 3.0                   # how far out from the outline a drone flies round the building
GATE_LEAST = 0.8             # the least width and height of an opening a drone flies through
SQRT2 = math.sqrt(2.0)
_WALL_BITS = bytes([48, 48, 49] + [48] * 253)     # an occupied cell to "1", the rest to "0"
_BITS = bytes(i - 48 if i in (48, 49) else 0 for i in range(256))
_FREE_ONLY = bytes([0, 1] + [0] * 254)
NEAR_COST = 3.0              # what a route pays per cell for each band round a wall it is in
NEAR_BANDS = ((0.5, 1), (0.4, 3), (0.3, 4))   # the bands: distance from a wall, and its weight


class Plan:
    def __init__(self, path=TRUTH):
        with open(path) as f:
            t = json.load(f)
        self.truth = t
        self.width, self.depth = t["footprint"]
        self.storey = t["storey"]
        self.sector_size = t["sector_size"]
        self.floors = sorted(int(f) for f in t["floors"])
        self.floor_z = {int(f): z for f, z in t["floor_z"].items()}
        self.staging = t["staging"]
        self.raw, self.grid = {}, {}        # floor -> rows of 0/1, raw and inflated
        self.spaces, self.doors, self.portals = {}, {}, {}
        for f in self.floors:
            data = t["floors"][str(f)]
            occ = data["occupancy"]
            self.nx, self.ny = occ["nx"], occ["ny"]
            raw = []
            for runs in occ["rows"]:
                row, v = bytearray(), 0
                for n in runs:
                    row += bytes([v]) * n
                    v ^= 1
                raw.append(row)
            self.raw[f] = raw
            self.grid[f] = self._inflate(raw, round(RADIUS / CELL))
            self.spaces[f] = data["spaces"]
            self.doors[f] = {d["id"]: d for d in data["doors"]}
            self.portals[f] = [w for w in data["windows"] if not w["glazed"]]
        self.cols = math.ceil(self.width / self.sector_size - 1e-6)
        self.rows = math.ceil(self.depth / self.sector_size - 1e-6)
        self.stair = t["exit_stair"]
        self._reach, self._nearest, self._tight = {}, {}, {}

    # ---- grid helpers ----
    def _inflate(self, raw, r):
        ny, nx = len(raw), len(raw[0])
        wide = [bytearray(nx) for _ in range(ny)]
        for j in range(ny):                      # spread along x
            row, out = raw[j], wide[j]
            for i in range(nx):
                if row[i]:
                    a, b = max(0, i - r), min(nx, i + r + 1)
                    out[a:b] = b"\x01" * (b - a)
        out = [bytearray(nx) for _ in range(ny)]
        for j in range(ny):                      # then along y
            for jj in range(max(0, j - r), min(ny, j + r + 1)):
                src, dst = wide[jj], out[j]
                for i in range(nx):
                    if src[i]:
                        dst[i] = 1
        # The footprint edge is wall too.
        for j in range(ny):
            for i in range(nx):
                if i < r or j < r or i >= nx - r or j >= ny - r:
                    out[j][i] = 1
        return out

    def tight(self, floor):
        """Cells of a floor within 0.5 m of a wall, as rows of 0 and 1. A
        ground robot's route pays to cross them, which keeps it to the
        middle of a corridor."""
        if floor not in self._tight:
            self._tight[floor] = self._inflate(self.raw[floor], 5)
        return self._tight[floor]

    def cell(self, x, y):
        return (min(self.nx - 1, max(0, int(x / CELL))),
                min(self.ny - 1, max(0, int(y / CELL))))

    def centre(self, c):
        return ((c[0] + 0.5) * CELL, (c[1] + 0.5) * CELL)

    def floor_at(self, z):
        return min(self.floors[-1], max(self.floors[0], int((z + 0.3) // self.storey) + 1))

    def sector_of(self, floor, x, y):
        col = min(self.cols - 1, max(0, int(x / self.sector_size)))
        row = min(self.rows - 1, max(0, int(y / self.sector_size)))
        return f"F{floor}-{chr(65 + col)}{row + 1}"

    def sector_rect(self, sector):
        col, row = ord(sector.split("-")[1][0]) - 65, int(sector.split("-")[1][1:]) - 1
        s = self.sector_size
        return (col * s, row * s, min(self.width, (col + 1) * s), min(self.depth, (row + 1) * s))

    def space_at(self, floor, x, y):
        for name, sp in self.spaces[floor].items():
            if any(r[0] <= x <= r[2] and r[1] <= y <= r[3] for r in sp["rects"]):
                return name
        return None

    def los(self, floor, a, b, inflated=False):
        """True when the straight line a to b on a floor crosses no wall."""
        grid = (self.grid if inflated else self.raw)[floor]
        n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / (CELL / 2)))
        for k in range(n + 1):
            x, y = a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n
            if not (0 <= x < self.width and 0 <= y < self.depth):
                return False
            i, j = self.cell(x, y)
            if grid[j][i]:
                return False
        return True

    # ---- search ----
    def astar(self, floor, start, goal, allowed=None, penalty=None):
        """Shortest path between two points on a floor, as a list of (x, y),
        or None. `allowed(i, j)` can close more cells than the walls do, and
        `penalty(i, j)` can make cells costly without closing them."""
        grid = self.grid[floor]
        s, g = self.cell(*start), self.cell(*goal)
        if grid[g[1]][g[0]] or (allowed and not allowed(*g)):
            return None
        open_, came, cost = [(0.0, s)], {s: None}, {s: 0.0}
        while open_:
            _, c = heapq.heappop(open_)
            if c == g:
                break
            for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                n = (c[0] + di, c[1] + dj)
                if not (0 <= n[0] < self.nx and 0 <= n[1] < self.ny) or grid[n[1]][n[0]]:
                    continue
                if di and dj and (grid[c[1]][n[0]] or grid[n[1]][c[0]]):
                    continue                         # no cutting corners
                if allowed and not allowed(*n):
                    continue
                nc = cost[c] + (SQRT2 if di and dj else 1.0)
                if penalty:
                    nc += penalty(*n)
                if nc < cost.get(n, 1e18):
                    cost[n], came[n] = nc, c
                    h = abs(n[0] - g[0]) + abs(n[1] - g[1])
                    heapq.heappush(open_, (nc + h, n))
        if g not in came:
            return None
        cells = []
        c = g
        while c is not None:
            cells.append(c)
            c = came[c]
        cells.reverse()
        pts = [self.centre(c) for c in cells]
        if allowed is None and penalty is None:
            pts = self._shorten(floor, pts)
        return pts

    def _shorten(self, floor, pts):
        out, i = [pts[0]], 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1 and not self.los(floor, pts[i], pts[j], inflated=True):
                j -= 1
            out.append(pts[j])
            i = j
        return out

    def reachable(self, floor):
        """Cells of a floor a drone or robot can get to from the exit stair
        landing, as a set of (i, j). Cached."""
        if floor not in self._reach:
            grid = self.grid[floor]
            start = self.cell(*self.landing(floor)[:2])
            seen, stack = {start}, [start]
            while stack:
                i, j = stack.pop()
                for n in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)):
                    if (0 <= n[0] < self.nx and 0 <= n[1] < self.ny
                            and not grid[n[1]][n[0]] and n not in seen):
                        seen.add(n)
                        stack.append(n)
            self._reach[floor] = seen
        return self._reach[floor]

    def nearest_reachable(self, floor, x, y, within=None, rect=None):
        """The reachable point nearest (x, y), optionally inside `rect` and
        no further than `within`. None if there is none."""
        key = (floor, round(x, 2), round(y, 2), within, rect)
        if key not in self._nearest:
            self._nearest[key] = self._nearest_reachable(floor, x, y, within, rect)
        return self._nearest[key]

    def _nearest_reachable(self, floor, x, y, within, rect):
        best, best_d = None, 1e18
        for c in self.reachable(floor):
            px, py = self.centre(c)
            if rect and not (rect[0] <= px < rect[2] and rect[1] <= py < rect[3]):
                continue
            d = (px - x) ** 2 + (py - y) ** 2
            if d < best_d:
                best, best_d = (px, py), d
        if best is None or (within is not None and best_d > within * within):
            return None
        return best

    # ---- places every agent knows ----
    def staging_point(self, index):
        x0, y0, x1, y1 = self.staging
        return (x0 + 0.75 + 1.5 * (index % 4), y0 + 1.0 + 2.0 * (index // 4), 0.0)

    def landing(self, floor):
        """A point on the exit stair landing of a floor."""
        return (14.9, 11.8, self.floor_z[floor])

    def sector_target(self, floor, sector):
        """Where a drone hovers to search a sector: the reachable point
        nearest its centre. None for a sector with nowhere to hover."""
        r = self.sector_rect(sector)
        return self.nearest_reachable(floor, (r[0] + r[2]) / 2, (r[1] + r[3]) / 2, rect=r)

    def drone_gate(self, floor, index=0):
        """How a searcher gets on and off a floor: [(outside), (inside)] as
        3D points. The ground floor uses the entry door and the upper floors
        use the unglazed windows."""
        z = self.floor_z[floor]
        if floor == self.floors[0]:
            d = self.doors[floor][f"F{floor}-ENTRY"]
            return [(d["x"], -1.5, z + FLY_HEIGHT), (d["x"], 1.2, z + FLY_HEIGHT)]
        w = self.portals[floor][index % len(self.portals[floor])]
        return [(w["x"], -1.5, z + PORTAL_HEIGHT), (w["x"], 1.2, z + PORTAL_HEIGHT)]

    def exit_door_outside(self):
        d = self.doors[self.floors[0]][f"F{self.floors[0]}-EXIT"]
        return (d["x"] + 1.6, d["y"], 0.0)

    def stair_route(self, from_floor, to_floor):
        """Ground-robot waypoints (x, y, z, on_stair, segment finished) from
        one floor's landing to another's, by the exit stair."""
        up = to_floor > from_floor
        pts = []
        floors = range(from_floor, to_floor) if up else range(from_floor - 1, to_floor - 1, -1)
        for k in floors:                       # storey between floor k and k+1
            a = next(s for s in self.stair if s["id"] == f"SE-F{k}F{k + 1}-a")
            b = next(s for s in self.stair if s["id"] == f"SE-F{k}F{k + 1}-b")
            ax, bx = (a["rect"][0] + a["rect"][2]) / 2, (b["rect"][0] + b["rect"][2]) / 2
            y0, y1 = a["rect"][1], a["rect"][3]
            leg = [
                (ax, y0 - 0.3, a["z0"], False, None),
                (ax, y1 + 0.3, a["z1"], True, a["id"]),
                (bx, y1 + 0.3, b["z0"], False, None),
                (bx, y0 - 0.3, b["z1"], True, b["id"]),
            ]
            if not up:
                # Walk the same points backwards. A segment is finished at
                # its lower end.
                leg = [(bx, y0 - 0.3, b["z1"], False, None), (bx, y1 + 0.3, b["z0"], True, b["id"]),
                       (ax, y1 + 0.3, a["z1"], False, None), (ax, y0 - 0.3, a["z0"], True, a["id"])]
            pts += leg
        return pts


class Site:
    """What an agent knows of the building. Before the mission it is given
    the outline of the target and where the staging pad is, and that is
    all: no floors, no doors or windows, no walls, no stair. The floors and
    the openings in the outside wall are what the team's own survey found,
    read from the agent's folded state, so they appear when the survey is
    agreed and not before."""

    def __init__(self, state, path=SITE):
        with open(path) as f:
            t = json.load(f)
        # The tasking: the three things a crew is handed. The file has
        # nothing else in it.
        self.width, self.depth = t["footprint"]
        self.sector_size = t["sector_size"]
        self.staging = t["staging"]
        self.state = state
        self.cols = math.ceil(self.width / self.sector_size - 1e-6)
        self.rows = math.ceil(self.depth / self.sector_size - 1e-6)

    # ---- what the survey found ----
    @property
    def floors(self):
        return self.state.building.floors

    @property
    def floor_z(self):
        return dict(zip(self.state.building.floors, self.state.levels))

    @property
    def storey(self):
        z = self.state.levels
        return z[1] - z[0] if len(z) > 1 else 0.0

    def floor_at(self, z):
        """The floor a height is on: the highest one not above it."""
        fl, lv = self.state.building.floors, self.state.levels
        if not fl:
            return None
        under = [f for f, h in zip(fl, lv) if h <= z + 0.3]
        return under[-1] if under else fl[0]

    def gates(self, floor):
        """The openings a drone uses to get onto a floor: the widest one
        the survey found there and any nearly as wide."""
        ops = self.state.openings.get(floor) or []
        most = max((o[6] for o in ops), default=0.0)
        return [o for o in ops if o[6] >= 0.8 * most and o[6] >= GATE_LEAST and o[5] - o[4] >= GATE_LEAST]

    def drone_gate(self, floor, index=0):
        """How a drone gets on and off a floor: [(outside), (inside)] as 3D
        points either side of an opening, at the middle of its height. None
        if the survey found no opening onto the floor."""
        ops = self.gates(floor)
        if not ops:
            return None
        x, y, nx, ny, z0, z1, _ = ops[index % len(ops)]
        z = (z0 + z1) / 2
        return [(x + 1.5 * nx, y + 1.5 * ny, z), (x - 1.2 * nx, y - 1.2 * ny, z)]

    # ---- the outline ----
    def sector_of(self, floor, x, y):
        col = min(self.cols - 1, max(0, int(x / self.sector_size)))
        row = min(self.rows - 1, max(0, int(y / self.sector_size)))
        return f"F{floor}-{chr(65 + col)}{row + 1}"

    def staging_point(self, index):
        x0, y0, x1, y1 = self.staging
        return (x0 + 0.75 + 1.5 * (index % 4), y0 + 1.0 + 2.0 * (index // 4), 0.0)

    def inside(self, x, y, margin=0.0):
        return margin <= x <= self.width - margin and margin <= y <= self.depth - margin

    def side(self, name, off=0.0):
        """One side of the outline: (start, end, look), the two ends of the
        line `off` metres out from it, going counter-clockwise, and the
        level unit vector that looks at it from outside."""
        w, d = self.width, self.depth
        return {"S": ((0.0, -off), (w, -off), (0.0, 1.0)),
                "E": ((w + off, 0.0), (w + off, d), (-1.0, 0.0)),
                "N": ((w, d + off), (0.0, d + off), (0.0, -1.0)),
                "W": ((-off, d), (-off, 0.0), (1.0, 0.0))}[name]

    def side_of(self, x, y):
        """The side of the outline a point outside it is off, or None for
        one off a corner."""
        if 0.0 <= x <= self.width:
            return "S" if y <= 0.0 else "N" if y >= self.depth else None
        if 0.0 <= y <= self.depth:
            return "W" if x <= 0.0 else "E"
        return None

    def around(self, a, b, off=RING, shut=()):
        """The level points to fly from a to b outside the building: straight
        when both are off the same side of it, and otherwise out to a ring
        `off` metres from the outline, round it the shorter way and in again.
        `shut` names sides the ring cannot be flown along."""
        sa, sb = self.side_of(*a), self.side_of(*b)
        if sa is not None and sa == sb:
            return [b]
        x0, y0, x1, y1 = -off, -off, self.width + off, self.depth + off
        lx, ly = x1 - x0, y1 - y0
        around = 2 * (lx + ly)

        def snap(q):
            """The nearest point of the ring and how far round it that is,
            counter-clockwise from the south-west corner."""
            x, y = min(x1, max(x0, q[0])), min(y1, max(y0, q[1]))
            best = min((abs(y - y0), 0), (abs(x - x1), 1), (abs(y - y1), 2), (abs(x - x0), 3))[1]
            if best == 0:
                return (x, y0), x - x0
            if best == 1:
                return (x1, y), lx + y - y0
            if best == 2:
                return (x, y1), lx + ly + x1 - x
            return (x0, y), 2 * lx + ly + y1 - y
        (pa, ta), (pb, tb) = snap(a), snap(b)
        corners = [((x0, y0), 0.0, "W", "S"), ((x1, y0), lx, "S", "E"),
                   ((x1, y1), lx + ly, "E", "N"), ((x0, y1), 2 * lx + ly, "N", "W")]
        edge = lambda t: "S" if t < lx else "E" if t < lx + ly else "N" if t < 2 * lx + ly else "W"
        ways = []
        for sign in (1, -1):
            span = (tb - ta) * sign % around
            mid = sorted((((t - ta) * sign % around), c) for c, t, _, _ in corners
                         if 1e-9 < (t - ta) * sign % around < span - 1e-9)
            # How far this way runs along sides that cannot be flown: the
            # stretch from each turn to the next, by the side it is on.
            cuts = [0.0] + [m for m, _ in mid] + [span]
            bad = sum(c1 - c0 for c0, c1 in zip(cuts, cuts[1:])
                      if edge((ta + sign * (c0 + c1) / 2) % around) in shut)
            ways.append((round(bad, 3), span, [c for _, c in mid]))
        _, _, mid = min(ways)
        out = [pa] + mid + [pb, b]
        return [q for i, q in enumerate(out) if i == 0 or math.hypot(q[0] - out[i - 1][0], q[1] - out[i - 1][1]) > 1e-6]


class Chart:
    """Route planning on one floor of a map the agents built: a grid of
    cells that are unknown (0), free (1) or occupied (2), row-major from the
    south-west. A route keeps to free cells no nearer than CLEAR to an
    occupied one, and it pays to pass within half a metre of one, more the
    nearer it is, which keeps it to the middle of a door or a corridor. CLEAR is less than the
    0.3 m a planner on the true plan could keep: a wall on a map built from
    range readings can sit a cell out of place, and 0.3 m either side of
    that would shut a door 0.9 m wide. A cell nobody has seen is closed.
    `closed` is a set of cell indices to treat as wall."""

    def __init__(self, cells, nx, ny, size, closed=(), extent=None, clear=CLEAR):
        cells = bytes(cells)
        self.m, self.nx, self.ny, self.size = cells, nx, ny, size
        # Cells past `extent` (columns, rows) are outside the building.
        self.ex, self.ey = extent or (nx, ny)
        # A row of the grid as one integer, a bit per cell, so that growing
        # the walls is a few shifts a row and not a loop over every cell.
        occ = [int(cells[j * nx:(j + 1) * nx].translate(_WALL_BITS)[::-1], 2) for j in range(ny)]
        full = (1 << nx) - 1

        def grow(rows, r):
            wide = []
            for v in rows:
                w = v
                for k in range(1, r + 1):
                    w |= (v << k) | (v >> k)
                wide.append(w & full)
            out = []
            for j in range(ny):
                w = 0
                for jj in range(max(0, j - r), min(ny, j + r + 1)):
                    w |= wide[jj]
                out.append(w)
            return out
        shut = grow(occ, max(1, round(clear / size)))
        # Three bands round the walls, at 0.5, 0.4 and 0.3 m. A cell pays for
        # each one it is in, and much more for the inner ones, so a route
        # is drawn to the middle of a door and not just through it.
        bands = [(grow(occ, max(1, round(d / size))), bytes([0] * 48 + [0, w] + [0] * 206))
                 for d, w in NEAR_BANDS]
        fmt = "0%db" % nx
        ok, near = bytearray(), bytearray()
        for j in range(ny):
            row = cells[j * nx:(j + 1) * nx].translate(_FREE_ONLY)
            keep = format(~shut[j] & full, fmt)[::-1].encode().translate(_BITS)
            ok += bytes(a & b for a, b in zip(row, keep))
            # Each band's row as bytes of 0 or its weight, added a whole row
            # at a time: as one big number, since no cell's sum can carry.
            near += sum(int.from_bytes(format(b[j], fmt)[::-1].encode().translate(t), "big")
                        for b, t in bands).to_bytes(nx, "big")
        for c in closed:
            ok[c] = 0
        self.ok, self.near = ok, near

    def cell(self, x, y):
        return (min(self.ny - 1, max(0, int(y / self.size))) * self.nx
                + min(self.nx - 1, max(0, int(x / self.size))))

    def centre(self, c):
        return ((c % self.nx + 0.5) * self.size, (c // self.nx + 0.5) * self.size)

    def start(self, x, y, reach=4):
        """The open cell at (x, y), or the nearest one within `reach` cells."""
        c = self.cell(x, y)
        if self.ok[c]:
            return c
        i, j = c % self.nx, c // self.nx
        best = None
        for jj in range(max(0, j - reach), min(self.ny, j + reach + 1)):
            for ii in range(max(0, i - reach), min(self.nx, i + reach + 1)):
                k = jj * self.nx + ii
                if self.ok[k]:
                    d = (ii - i) ** 2 + (jj - j) ** 2
                    if best is None or d < best[0]:
                        best = (d, k)
        return None if best is None else best[1]

    def spread(self, x, y, allowed=None, penalty=None, stop=None):
        """Cost of the cheapest route from (x, y) to every cell it can
        reach, and the cell each was reached from: (cost, came, found).
        `allowed(cell)` can close more cells, and `penalty`, a cost per
        cell, can make some dear without closing them. With `stop(cell)`
        the search ends at the first cell it is true of, the nearest such,
        and `found` is that cell."""
        s = self.start(x, y)
        if s is None:
            return {}, {}, None
        nx, ny, ok, near = self.nx, self.ny, self.ok, self.near
        step = [(1, 1.0, 0, 0), (-1, 1.0, 0, 0), (nx, 1.0, 0, 0), (-nx, 1.0, 0, 0),
                (nx + 1, SQRT2, 1, nx), (nx - 1, SQRT2, -1, nx),
                (-nx + 1, SQRT2, 1, -nx), (-nx - 1, SQRT2, -1, -nx)]
        best = [1e18] * (nx * ny)
        best[s] = 0.0
        came, heap, found = {s: None}, [(0.0, s)], None
        pop, push = heapq.heappop, heapq.heappush
        while heap:
            d, c = pop(heap)
            if d > best[c]:
                continue
            if stop and stop(c):
                found = c
                break
            i, j = c % nx, c // nx
            if i == 0 or j == 0 or i == nx - 1 or j == ny - 1:
                continue                                 # the rim of the grid is never walked
            for dc, w, a, b in step:
                n = c + dc
                if not ok[n] or (a and not (ok[c + a] and ok[c + b])):
                    continue                             # no cutting corners
                if allowed and not allowed(n):
                    continue
                if a and allowed and not (allowed(c + a) and allowed(c + b)):
                    continue                             # nor the corner of ground that is closed
                nd = d + w + NEAR_COST * near[n]
                if penalty:
                    nd += penalty[n]
                if nd < best[n]:
                    best[n], came[n] = nd, c
                    push(heap, (nd, n))
        return {c: best[c] for c in came}, came, found

    def route(self, came, goal, straighten=True):
        """The route to `goal` from a spread, as a list of (x, y)."""
        cells = []
        c = goal
        while c is not None:
            cells.append(c)
            c = came[c]
        cells.reverse()
        if not straighten:
            return [self.centre(c) for c in cells]
        out, i = [cells[0]], 0
        while i < len(cells) - 1:
            j = len(cells) - 1
            while j > i + 1 and not self.clear(cells[i], cells[j], max(self.near[cells[i]], self.near[cells[j]])):
                j -= 1
            out.append(cells[j])
            i = j
        return [self.centre(c) for c in out]

    def clear(self, a, b, band=None):
        """True when the straight line between two cells stays on open ones,
        and, with `band`, on none nearer a wall than that: a route made
        straight keeps as far from the walls as its ends do. A body that
        flies itself drifts off its line at a corner, and a line drawn the
        least clearance off a wall leaves it no room to."""
        (ax, ay), (bx, by) = self.centre(a), self.centre(b)
        n = max(1, int(math.hypot(bx - ax, by - ay) / (self.size / 2)))
        for k in range(n + 1):
            c = self.cell(ax + (bx - ax) * k / n, ay + (by - ay) * k / n)
            if not self.ok[c] or (band is not None and self.near[c] > band):
                return False
        return True

    def sight(self, a, b):
        """True when no mapped wall stands on the straight line between two
        points."""
        n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / (self.size / 2)))
        for k in range(n + 1):
            if self.m[self.cell(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n)] == 2:
                return False
        return True

    def edge(self, c, m=None):
        """True when cell `c` borders the unknown: it has an unseen
        neighbour within reach of the walls' clearance that has an unseen
        neighbour of its own. A single unseen cell is a gap between two
        rays, not a place to go. `m` is the map to judge unseen by, when it
        is not this chart's own."""
        nx, m = self.nx, self.m if m is None else m
        ex, ey = self.ex, self.ey
        i, j = c % nx, c // nx
        for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            a, b = i + di, j + dj
            if not (0 <= a < ex and 0 <= b < ey) or m[b * nx + a]:
                continue
            for ei, ej in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                if 0 <= a + ei < ex and 0 <= b + ej < ey and m[(b + ej) * nx + a + ei] == 0:
                    return True
        return False

    def frontier(self, cells, m=None):
        """Those of `cells` that border the unknown."""
        return [c for c in cells if self.edge(c, m)]


_PLAN = None


def plan():
    """The shared plan. Loading and inflating the grids takes a moment, so
    every brain in a process uses one copy."""
    global _PLAN
    if _PLAN is None:
        _PLAN = Plan()
    return _PLAN
