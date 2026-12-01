"""sar_world: the part of the simulation that is the world, not the team.

It owns what no agent is told: where the victims lie and where the fire is.
It answers one question per agent per tick, "what do your sensors show from
where you are", and it moves a victim with the robot that carries it.

These are honest stand-ins, not physics. A drone sees a victim within
SIGHT_RANGE on its floor with a clear line. Every agent feels heat from a
burning room within HEAT_RANGE. The smoke in the central stair core is
modelled as heat 2, enough to close a sector and keep robots out.

A drone's camera also picks out the exit: an exit stair door or the door
out of the building, when it is in view, and the flights of the exit stair
around it while it is inside the stair. From outside it sees the door out
when it is in front of it and within SIGHT_RANGE. Nobody is told where any
of these are.

A drone also carries a range sensor: one level sweep of LIDAR_RAYS rays out
to LIDAR_RANGE, cast against the true walls of the floor it is on. A real
lidar sweeps many times a second. This one reports a sweep each SCAN_STEP of
travel, which gives the same map for far less work.

Outside the building the same sensor is cast against the building as a
solid: the outside walls with their doors and open windows, the slabs, the
parapet, the other wing and the ground. A drone that turns the sensor on
its side gets a fan of rays in the upright plane it points along, one fan
each FAN_STEP of travel. That is how a drone finds the openings and the
floors: nobody is told them.

The world also owns where every drone really is. A drone reports the
position it works out by dead reckoning, and the world adds to it the
drift that drone has built up: a random walk that grows with the distance
flown without a satellite fix. Outside, clear of the walls, a drone gets a
fix and the world tells it where it is. Inside it gets none, and has to
find itself on the map. In Webots a drone's body flies under physics and
trails the place its motion gives it. The stage sends where each body
really is, and a drone with a fix is told that too, height and all, so it
can say where it really is and wait for a body left behind. Everything a sensor shows is given from where the
drone really is, in the drone's own frame: ranges, and offsets from itself.
A drone that flies into something has crashed, and stays where it fell.

Pure Python, no ROS. Seeded, so a run replays exactly.
"""

from __future__ import annotations

import math
import random

from sar_plan import plan

SIGHT_RANGE = 6.0        # drone camera, clear air
ROBOT_RANGE = 8.0         # a ground robot sees another one this far off
TOUCH_RANGE = 2.0        # a robot standing by the victim
HEAT_RANGE = 4.0
SPREAD_PERIOD = 30.0
LIDAR_RANGE = 6.0
LIDAR_RAYS = 120
SCAN_STEP = 0.3          # metres a drone travels between sweeps
CELL = 0.1               # the truth grid
OUT_RAYS = 60            # rays of a level sweep taken outside the building
FAN_RANGE = 12.0         # the sensor on its side, in open air
FAN_LOW, FAN_HIGH = -45, 75   # degrees from level, a ray a degree
FAN_STEP = 0.1           # metres a drone travels between fans
FAN_MOST = 8             # most fans handed over in one reading
PARAPET = 0.6
MARCH = 0.07             # step of a ray cast through the solid building
DRIFT = 0.02             # metres of drift, each way, per root metre flown without a fix
FIX_CLEAR = 0.5          # a drone has a satellite fix this far outside the outline
FIX_NOISE = 0.01         # metres, each way, on a fix
BODY_FRESH = 1.0         # seconds a Webots body's position is good for
DRONE_RADIUS = 0.1       # a drone whose body, this far round its middle, meets a solid has crashed


class World:
    def __init__(self, seed=1, victims=3, fire_origin="F2-N1", spread_prob=0.0):
        self.plan = plan()
        self.rng = random.Random(seed)
        self.spread_prob = spread_prob
        self.t = 0.0
        self._next_spread = SPREAD_PERIOD
        # space id -> heat. The central stair core is smoke on every floor.
        self.burning = {fire_origin: 3}
        for f in self.plan.floors:
            self.burning[f"F{f}-SC"] = 2
        self.victims = self._place(victims)
        self._swept = {}                 # agent -> (floor, x, y) of its last sweep
        self._fanned = {}                # agent -> (x, y, z) of its last fan
        self.seed = seed
        self.true = {}                   # agent -> (x, y, z), where it really is
        self.drift = {}                  # drone -> [dx, dy], true position less the reckoned one
        self._reckoned = {}              # drone -> the last position it reckoned
        self._noise = {}                 # drone -> its own random stream
        self.crashed = set()
        self.bodies = {}                 # drone -> (x, y, z, t): its body in Webots, when there is one
        p = self.plan
        self.top = p.floor_z[p.floors[-1]] + p.storey       # the roof
        self.clear = p.truth["clear_height"]
        self.wing = p.truth["west_wing"]
        self.well = p.truth["light_well"]
        # The holes in the outside wall, per floor: (axis, x, y, half width,
        # foot, head) with the heights above the floor.
        self.holes, self.void = {}, {}
        for f in p.floors:
            self.holes[f] = [(d["axis"], d["x"], d["y"], d["width"] / 2, d["sill"], d["head"])
                             for d in list(p.doors[f].values()) + p.portals[f]
                             if d["kind"] in ("entry", "exit", "portal")]
            self.void[f] = [sp["rects"][0] for sp in p.spaces[f].values() if sp["kind"] == "stair_exit"]

    # ---- setup ----
    def _rects(self, space):
        return self.plan.spaces[int(space[1])][space]["rects"]

    def danger_sectors(self):
        """Sectors that overlap a burning or smoke-filled space."""
        return {s for space in self.burning for r in self._rects(space)
                for s in self._sectors_over(int(space[1]), r)}

    def _place(self, count):
        """Victims in `count` distinct rooms, never in a stair core, WC,
        closet or fan room, and never in a sector the fire already touches."""
        p, danger = self.plan, self.danger_sectors()
        rooms = sorted(
            name for f in p.floors for name, sp in p.spaces[f].items()
            if sp["kind"] == "room" and name.split("-")[1][:2] not in ("WC", "CL", "FA"))
        self.rng.shuffle(rooms)
        victims = []
        for room in rooms:
            if len(victims) == count:
                break
            floor, r = int(room[1]), self._rects(room)[0]
            for _ in range(40):
                x = self.rng.uniform(r[0] + 0.8, r[2] - 0.8)
                y = self.rng.uniform(r[1] + 0.8, r[3] - 0.8)
                if (p.cell(x, y) in p.reachable(floor)
                        and p.sector_of(floor, x, y) not in danger
                        and self._robot_can_reach(floor, x, y, danger)):
                    victims.append({
                        "tid": f"T{len(victims) + 1}", "room": room, "floor": floor,
                        "x": round(x, 2), "y": round(y, 2), "z": p.floor_z[floor],
                        "yaw": round(self.rng.uniform(-math.pi, math.pi), 2),
                        "carried_by": None, "out": False})
                    break
        return victims

    def _robot_can_reach(self, floor, x, y, danger):
        """A victim must be one a robot can get to once the fire's sectors
        are closed, or the mission has no way to end."""
        p, size = self.plan, self.plan.sector_size

        def allowed(i, j):
            cx, cy = (i + 0.5) * 0.1, (j + 0.5) * 0.1
            return p.sector_of(floor, cx, cy) not in danger
        return p.astar(floor, p.landing(floor)[:2], (x, y), allowed=allowed) is not None

    # ---- time ----
    def fix(self, x, y):
        """True where a drone has a satellite fix: outside, clear of the walls."""
        p = self.plan
        return not (-FIX_CLEAR <= x <= p.width + FIX_CLEAR and -FIX_CLEAR <= y <= p.depth + FIX_CLEAR)

    def _where(self, poses):
        """Work out where every agent really is. A ground robot is where it
        says. A drone is where it reckons plus its drift, and its drift
        grows with every metre it flies with no fix."""
        for a, p in poses.items():
            if p.get("kind") != "drone" or "ox" not in p:
                self.true[a] = (p["x"], p["y"], p["z"])
                continue
            if a in self.crashed:
                continue
            ox, oy = p["ox"], p["oy"]
            dr = self.drift.setdefault(a, [0.0, 0.0])
            last, was = self._reckoned.get(a), self.true.get(a)
            if last is not None and was is not None and not self.fix(was[0], was[1]):
                d = math.hypot(ox - last[0], oy - last[1])
                if d > 0.0:
                    rng = self._noise.setdefault(a, random.Random(f"{self.seed}-{a}"))
                    dr[0] += rng.gauss(0.0, DRIFT * math.sqrt(d))
                    dr[1] += rng.gauss(0.0, DRIFT * math.sqrt(d))
            self._reckoned[a] = (ox, oy)
            x, y, z = ox + dr[0], oy + dr[1], p["z"]
            self.true[a] = (x, y, z)
            r = DRONE_RADIUS
            if z > 0.5 and any(self.solid(x + ex, y + ey, z) for ex, ey in ((r, 0), (-r, 0), (0, r), (0, -r))):
                self.crashed.add(a)
        # Two drones in the air whose bodies touch have both crashed.
        up = sorted(a for a, p in poses.items() if p.get("kind") == "drone" and a in self.true
                    and a not in self.crashed and self.true[a][2] > 0.5)
        for i, a in enumerate(up):
            for c in up[i + 1:]:
                (ax, ay, az), (cx, cy, cz) = self.true[a], self.true[c]
                if (ax - cx) ** 2 + (ay - cy) ** 2 + (az - cz) ** 2 < 4 * DRONE_RADIUS * DRONE_RADIUS:
                    self.crashed.update((a, c))

    def step(self, dt, poses):
        """Advance the world. `poses` is {agent: pose dict} with x, y, z and
        an optional `carrying` (a victim's tid). A drone's also has ox, oy:
        the position it reckons, before any correction it has made."""
        self.t += dt
        self._where(poses)
        if self.spread_prob > 0 and self.t >= self._next_spread:
            self._next_spread += SPREAD_PERIOD
            self._spread()
        for v in self.victims:
            carrier = next((a for a, p in poses.items() if p.get("carrying") == v["tid"]), None)
            if carrier is not None and not v["out"]:
                p = poses[carrier]
                v["carried_by"] = carrier
                v["x"], v["y"], v["z"] = p["x"], p["y"], p["z"] + 0.75
                # Lying along the robot's back, head to its tail, and turning
                # with it.
                v["yaw"] = round(p.get("yaw", 0.0) + math.pi, 3)
            elif v["carried_by"] is not None:
                # Set down. Outside the building means rescued.
                v["carried_by"] = None
                v["z"] = max(0.0, v["z"] - 0.75)
                if not (0 <= v["x"] <= self.plan.width and 0 <= v["y"] <= self.plan.depth):
                    v["out"] = True

    def _spread(self):
        """Fire moves from a burning room to a room it shares a door with.
        The corridor and the stairs do not ignite."""
        for space in sorted(s for s, h in self.burning.items() if h >= 3):
            floor = int(space[1])
            for d in self.plan.doors[floor].values():
                if space in d["joins"]:
                    other = next(j for j in d["joins"] if j != space) if d["joins"][0] != d["joins"][1] else None
                    if (other and other != "outside" and other not in self.burning
                            and self.plan.spaces[floor][other]["kind"] == "room"
                            and self.rng.random() < self.spread_prob):
                        self.burning[other] = 3

    # ---- sensing ----
    def sense(self, pose, kind, poses=None):
        """What one agent's sensors show: victims in view and heat nearby,
        and for a ground robot the other ground robots close to it."""
        p = self.plan
        me = pose.get("id")
        x, y, z = self.true.get(me, (pose["x"], pose["y"], pose["z"]))
        inside = 0 <= x < p.width and 0 <= y < p.depth
        floor = p.floor_at(z)
        out = {"victims": [], "heat": []}
        # The position the agent reckoned when this was taken. Everything
        # below is given as offsets from the agent, so a reading is good
        # whenever it arrives.
        ox, oy = pose.get("ox", pose["x"]), pose.get("oy", pose["y"])
        out["at"] = [round(ox, 4), round(oy, 4)]
        if me in self.crashed:
            out["crashed"] = True
            return out
        if kind == "drone" and self.fix(x, y):
            rng = self._noise.setdefault(me, random.Random(f"{self.seed}-{me}"))
            out["fix"] = [round(x + rng.gauss(0.0, FIX_NOISE), 4), round(y + rng.gauss(0.0, FIX_NOISE), 4)]
            body = self.bodies.get(me)
            if body is not None and self.t - body[3] < BODY_FRESH:
                out["body"] = [round(body[0] + rng.gauss(0.0, FIX_NOISE), 3),
                               round(body[1] + rng.gauss(0.0, FIX_NOISE), 3), round(body[2], 3)]
        if kind == "robot":
            out["robots"] = [
                {"x": o["x"], "y": o["y"], "z": o["z"]} for a, o in sorted((poses or {}).items())
                if o.get("kind") == "robot" and a != pose.get("id") and abs(o["z"] - z) < 1.5
                and math.hypot(o["x"] - x, o["y"] - y) <= ROBOT_RANGE]
        if not inside:
            if kind == "drone":
                self._outside(me, x, y, z, x - ox, y - oy, pose.get("look"), out)
                out["exits"] = self._door_out_in_view(x, y, z)
            return out
        rng = SIGHT_RANGE if kind == "drone" else TOUCH_RANGE
        for v in self.victims:
            if v["out"] or v["carried_by"] is not None or v["floor"] != floor:
                continue
            if abs(z - v["z"]) > 2.5:
                continue
            if (math.hypot(v["x"] - x, v["y"] - y) <= rng
                    and p.los(floor, (x, y), (v["x"], v["y"]))):
                out["victims"].append({"tid": v["tid"], "dx": round(v["x"] - x, 3),
                                       "dy": round(v["y"] - y, 3), "z": v["z"]})
        heat = {}
        for space, h in self.burning.items():
            if int(space[1]) != floor:
                continue
            for r in self._rects(space):
                for sector in self._sectors_over(floor, r):
                    s = p.sector_rect(sector)
                    part = (max(r[0], s[0]), max(r[1], s[1]), min(r[2], s[2]), min(r[3], s[3]))
                    dx = max(part[0] - x, 0.0, x - part[2])
                    dy = max(part[1] - y, 0.0, y - part[3])
                    if math.hypot(dx, dy) <= HEAT_RANGE:
                        # Where the heat is: the middle of the hot part of
                        # the sector, as an offset from the agent.
                        mid = ((part[0] + part[2]) / 2 - x, (part[1] + part[3]) / 2 - y)
                        if h > heat.get(sector, (0,))[0]:
                            heat[sector] = (h, mid)
        out["heat"] = [{"dx": round(m[0], 3), "dy": round(m[1], 3), "heat": h}
                       for _, (h, m) in sorted(heat.items())]
        if kind == "drone":
            out["exits"], out["stairs"] = self._exit_in_view(floor, x, y, z)
            last = self._swept.get(me)
            if (last is None or last[0] != floor
                    or math.hypot(x - last[1], y - last[2]) >= SCAN_STEP):
                self._swept[me] = (floor, x, y)
                out["scan"] = {"floor": floor, "x": round(ox, 4), "y": round(oy, 4),
                               "r": self.sweep(floor, x, y)}
        return out

    def _door_out_in_view(self, x, y, z):
        """The door out of the building as a drone's camera shows it from
        outside, at (x, y, z): in front of the door and within SIGHT_RANGE
        of its middle."""
        p, out = self.plan, []
        f = p.floors[0]
        for d in p.doors[f].values():
            if d["kind"] != "exit" or "outside" not in d["joins"]:
                continue
            # A unit vector out through the door, away from the building.
            o = ((0.0, math.copysign(1.0, d["y"] - p.depth / 2)) if d["axis"] == "H"
                 else (math.copysign(1.0, d["x"] - p.width / 2), 0.0))
            mid = p.floor_z[f] + (d["sill"] + d["head"]) / 2
            if ((x - d["x"]) * o[0] + (y - d["y"]) * o[1] > 0.5
                    and math.dist((x, y, z), (d["x"], d["y"], mid)) <= SIGHT_RANGE):
                out.append({"kind": "out", "id": d["id"], "dx": round(d["x"] - x, 3),
                            "dy": round(d["y"] - y, 3), "ox": o[0], "oy": o[1]})
        return out

    def _exit_in_view(self, floor, x, y, z):
        """The exit as a drone's camera shows it from (x, y, z): the stair
        doors and the door out that are in view, and, from inside the
        stair, the flights within a storey of the drone."""
        p = self.plan
        cores = {n: sp["rects"][0] for n, sp in p.spaces[floor].items() if sp["kind"] == "stair_exit"}
        exits = []
        for d in p.doors[floor].values():
            core = next((j for j in d["joins"] if j in cores), None)
            if (core is None or math.hypot(d["x"] - x, d["y"] - y) > SIGHT_RANGE
                    or not p.los(floor, (x, y), (d["x"], d["y"]))):
                continue
            r = cores[core]
            cx, cy = (r[0] + r[2]) / 2, (r[1] + r[3]) / 2
            # A unit vector through the door, into the stair.
            into = ((0.0, math.copysign(1.0, cy - d["y"])) if d["axis"] == "H"
                    else (math.copysign(1.0, cx - d["x"]), 0.0))
            if "outside" in d["joins"]:
                exits.append({"kind": "out", "id": d["id"], "dx": round(d["x"] - x, 3),
                              "dy": round(d["y"] - y, 3), "ox": 0.0 - into[0], "oy": 0.0 - into[1]})
            else:
                exits.append({"kind": "door", "id": d["id"], "dx": round(d["x"] - x, 3),
                              "dy": round(d["y"] - y, 3), "ix": into[0], "iy": into[1]})
        stairs = []
        if any(r[0] <= x <= r[2] and r[1] <= y <= r[3] for r in cores.values()):
            storey = lambda s: p.floor_at(s["z0"] + 0.01)
            for s in p.stair:
                if s["z0"] <= z + 0.4 and s["z1"] >= z - 1.7:
                    r = s["rect"]
                    stairs.append({"seg": s["id"], "z0": s["z0"], "z1": s["z1"],
                                   "rect": [round(r[0] - x, 3), round(r[1] - y, 3),
                                            round(r[2] - x, 3), round(r[3] - y, 3)],
                                   "climbs": s["climbs"], "storey": storey(s),
                                   "of": sum(1 for o in p.stair if storey(o) == storey(s))})
        return exits, stairs

    # ---- the building as a solid ----
    def solid(self, x, y, z):
        """True when the point is inside something: the ground, the other
        wing, a wall, a slab or the parapet."""
        p = self.plan
        if z <= 0.0:
            return True
        w = self.wing
        if w[0] <= x < w[2] and w[1] <= y < w[3]:
            return z < self.top
        if not (0.0 <= x < p.width and 0.0 <= y < p.depth):
            return False
        lw = self.well
        if lw[0] <= x < lw[2] and lw[1] <= y < lw[3]:
            return False                         # open to the sky
        if z >= self.top:
            return z < self.top + PARAPET and (x < 0.4 or y < 0.4 or x >= p.width - 0.4
                                               or y >= p.depth - 0.4)
        f = min(p.floors[-1], int(z // p.storey) + p.floors[0])
        up = z - p.floor_z[f]
        if up > self.clear:                      # in the slab above, but for the stair well
            return not any(r[0] <= x < r[2] and r[1] <= y < r[3] for r in self.void[f])
        i, j = min(p.nx - 1, int(x / CELL)), min(p.ny - 1, int(y / CELL))
        full = bool(p.raw[f][j][i])
        if 0.45 < x < p.width - 0.45 and 0.45 < y < p.depth - 0.45:
            return full                          # not in the outside wall
        for axis, hx, hy, half, foot, head in self.holes[f]:
            if (abs(x - hx) <= half and abs(y - hy) <= 0.25) if axis == "H" else \
                    (abs(y - hy) <= half and abs(x - hx) <= 0.25):
                return not foot <= up <= head
        return full

    def cast(self, x, y, z, dx, dy, dz, reach):
        """How far a ray from (x, y, z) along the unit vector (dx, dy, dz)
        goes before it hits something: the distance, or minus `reach` if it
        hits nothing that near."""
        p, w = self.plan, self.wing
        # Nothing stands outside this box but the ground.
        x0, y0, x1, y1 = min(w[0], 0.0), min(w[1], 0.0), max(w[2], p.width), max(w[3], p.depth)
        zt = self.top + PARAPET
        a, b = 0.0, reach
        for o, d, lo, hi in ((x, dx, x0, x1), (y, dy, y0, y1), (z, dz, 0.0, zt)):
            if abs(d) < 1e-12:
                if not lo <= o <= hi:
                    a, b = 1.0, 0.0
            else:
                t0, t1 = (lo - o) / d, (hi - o) / d
                a, b = max(a, min(t0, t1)), min(b, max(t0, t1))
        if a > b:
            # It misses the box. The ground is all it can hit.
            t = -z / dz if dz < -1e-12 else reach
            return round(t, 4) if t < reach else -reach
        solid = self.solid
        t = max(0.0, a - MARCH)
        end = min(reach, b + MARCH)
        while t <= end:
            if solid(x + dx * t, y + dy * t, z + dz * t):
                lo, hi = max(0.0, t - MARCH), t
                for _ in range(6):
                    mid = (lo + hi) / 2
                    if solid(x + dx * mid, y + dy * mid, z + dz * mid):
                        hi = mid
                    else:
                        lo = mid
                return round(hi, 4)
            t += MARCH
        t = -z / dz if dz < -1e-12 else reach
        return round(t, 4) if t < reach else -reach

    def fan(self, x, y, z, lx, ly):
        """The range sensor on its side: a distance per ray in the upright
        plane along the level unit vector (lx, ly), a ray a degree from
        FAN_LOW to FAN_HIGH. Signs as for a sweep."""
        out = []
        for e in range(FAN_LOW, FAN_HIGH + 1):
            c, s_ = math.cos(math.radians(e)), math.sin(math.radians(e))
            out.append(self.cast(x, y, z, lx * c, ly * c, s_, FAN_RANGE))
        return out

    def sweep_out(self, x, y, z):
        """A level sweep taken outside, against the building as a solid."""
        return [self.cast(x, y, z, math.cos(2 * math.pi * k / OUT_RAYS),
                          math.sin(2 * math.pi * k / OUT_RAYS), 0.0, LIDAR_RANGE)
                for k in range(OUT_RAYS)]

    def _outside(self, me, x, y, z, ex, ey, look, out):
        """What a drone's range sensor shows outside the building, from
        where it really is, (x, y, z). Each reading is marked with the
        position the drone reckoned there: (ex, ey) is how far that is out."""
        last = self._swept.get(me)
        if last is None or last[0] is not None or math.hypot(x - last[1], y - last[2]) >= SCAN_STEP:
            self._swept[me] = (None, x, y)
            out["scan"] = {"floor": None, "x": round(x - ex, 4), "y": round(y - ey, 4), "z": round(z, 4),
                           "r": self.sweep_out(x, y, z)}
        if not look:
            self._fanned.pop(me, None)
            return
        at = self._fanned.get(me)
        if at is None:
            pts = [(x, y, z)]
        else:
            d = math.sqrt((x - at[0]) ** 2 + (y - at[1]) ** 2 + (z - at[2]) ** 2)
            n = min(FAN_MOST, int(d / FAN_STEP))
            pts = [(at[0] + (x - at[0]) * k * FAN_STEP / d, at[1] + (y - at[1]) * k * FAN_STEP / d,
                    at[2] + (z - at[2]) * k * FAN_STEP / d) for k in range(1, n + 1)]
        if pts:
            self._fanned[me] = pts[-1]
            out["fans"] = [{"x": round(q[0] - ex, 4), "y": round(q[1] - ey, 4), "z": round(q[2], 4),
                            "low": FAN_LOW, "r": self.fan(*q, look[0], look[1])} for q in pts]

    def sweep(self, floor, x, y):
        """One turn of the range sensor from (x, y): a distance per ray,
        counter-clockwise from east. A positive distance is a wall at that
        range. A negative one is clear air for that far, with nothing hit:
        the ray ran out of range or left the building through an opening."""
        raw, nx, ny = self.plan.raw[floor], self.plan.nx, self.plan.ny
        i0, j0 = int(x / CELL), int(y / CELL)
        out = []
        for k in range(LIDAR_RAYS):
            a = 2 * math.pi * k / LIDAR_RAYS
            dx, dy = math.cos(a), math.sin(a)
            i, j, t = i0, j0, 0.0
            si, sj = (1 if dx > 0 else -1), (1 if dy > 0 else -1)
            tx = ((i + (dx > 0)) * CELL - x) / dx if abs(dx) > 1e-12 else 1e18
            ty = ((j + (dy > 0)) * CELL - y) / dy if abs(dy) > 1e-12 else 1e18
            ddx = CELL / abs(dx) if abs(dx) > 1e-12 else 1e18
            ddy = CELL / abs(dy) if abs(dy) > 1e-12 else 1e18
            hit = bool(raw[j][i])
            while not hit:
                if tx < ty:
                    t, i, tx = tx, i + si, tx + ddx
                else:
                    t, j, ty = ty, j + sj, ty + ddy
                if t >= LIDAR_RANGE:
                    t = LIDAR_RANGE
                    break
                if not (0 <= i < nx and 0 <= j < ny):
                    break
                hit = bool(raw[j][i])
            out.append(round(t if hit else -t, 4))
        return out

    def _sectors_over(self, floor, r):
        p, out = self.plan, []
        s = p.sector_size
        for col in range(int(r[0] / s), min(p.cols, int((r[2] - 1e-6) / s) + 1)):
            for row in range(int(r[1] / s), min(p.rows, int((r[3] - 1e-6) / s) + 1)):
                out.append(f"F{floor}-{chr(65 + col)}{row + 1}")
        return out

    # ---- for the stage and the viewer ----
    def snapshot(self):
        return {
            "t": round(self.t, 2),
            "victims": [dict(v) for v in self.victims],
            "burning": dict(sorted(self.burning.items())),
            "all_out": all(v["out"] for v in self.victims),
        }
