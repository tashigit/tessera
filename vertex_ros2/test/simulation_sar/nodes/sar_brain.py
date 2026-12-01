"""sar_brain: what each agent decides, with no ROS and no consensus engine in
it.

A brain owns three things: its copy of the folded state (SarState), a body
it steers, and a list of records it wants to propose. Each tick it is given
the time and what its sensors show, and it returns the records to submit.
It never acts on its own proposal. It acts when the record comes back in
the ordered log and its folded state changes, the same rule VertexAgent
enforces.

The same brains run in three places: in one process against a pretend log
(sim_local.py, for fast whole-mission tests), and on real consensus, a ground
robot behind a VertexAgent (sar_agent.py) and a drone on the Vertex engine
itself (sar_drone.py), and from there on the Webots stage.

No brain is given the floor plan, the floors, or the doors and windows. It
is given the outline of the target building and the staging pad
(sar_plan.Site). The drones first fly round the outside and find the
openings and the floor heights with their range sensors, and the team
agrees them through the log. Everything after that is flown or walked on
the map the drones build inside and agree the same way. A cell nobody has
seen is closed. Where the exit is, an agent learns when a drone sees it.

A drone is not told where it is. It reckons its position from its own
motion, which drifts. Outside, clear of the walls, a satellite fix puts it
right. Inside it has no fix: it lays each sweep of its range sensor over
the map, its own and the team's, and moves its idea of where it is to
where the walls line up. Its body is a point with a limit on how hard it
can speed up and slow down, and it comes nearly to a stop to turn a sharp
corner. A ground robot's body follows its route at a set speed until a
real body reports in from Webots. The coordination layer does not depend
on either.

Fault switches, for the test matrix:
    die_at           seconds; the agent stops for good (no moves, no beacons)
    die_carrying     (low, high); a robot stops for good when it is carrying a
                     victim at a height between the two
    mute             never report a victim it sees
    invent           [(time, floor, x, y), ...] victims to report that do not exist
    fire_everywhere  report heat 3 in every sector, one a second
"""

from __future__ import annotations

import itertools
import math
from collections import Counter, defaultdict

from sar_fsm import FREE, MAP_SUB, OCCUPIED, SIDES, SarState, facade_key
from sar_plan import CLEAR, FLY_CLEAR, FLY_HEIGHT, RING, Chart, Site

HEALTH_PERIOD = 2.0
SILENCE_LEASE = 10.0
RETRY = 3.0
SCAN_TIME = 8.0           # one full turn at 45 degrees a second
DRONE_SPEED = 1.0
OUTSIDE_SPEED = 2.0       # round the outside of the building, in open air
SURVEY_SPEED = 1.5        # along a side with the range sensor on it, as fast as the airframe goes
SURVEY_FIRST = 2.4        # height of the first pass along a side
SURVEY_RISE = 3.3         # and how much higher each pass after it is
SURVEY_HALF = 3.0         # a pass sees the wall this far above and below it
SURVEY_BAND = SURVEY_RISE / 2 + 1.5   # a pass keeps what it sees this far above and below it
PASS_OFF = 0.3            # metres off its pass height beyond which a drone's fans are not used
END_CLEAR = 1.0           # metres a pass stops short of whatever stands against a side that cannot be flown
SURVEY_AHEAD = 2          # passes flown above the first before anyone has seen how high the walls go
AHEAD = 3.0               # a drone outside stops for anything this near in its way
FACADE_CELL = 0.1         # the grid a side of the building is surveyed on
WALL_DEPTH = 0.45         # a ray that stops within this of the outside face hit the wall
OPEN_DEPTH = 0.5          # and one that goes this far past it went through an opening
OPENING_LEAST = 0.6       # the least width and height of an opening worth reporting
TRACK_PERIOD = 0.3        # seconds between a moving drone's words on where it is and where it is going
TRACK_STILL = 1.0         # and a hovering one's
TRACK_LAG = 0.6           # seconds old a track is taken to be: it is run on that far along its velocity
APART_LOOK = 4.0          # seconds ahead two drones' courses are compared
FLOOR_MOST = 2            # searchers on one floor at a time
ROUTE_FIRST = 10.0        # how much more a sector on a robot's way to a victim counts, choosing a floor
ROUTE_MOVE = True         # a drone with no such sector on its floor goes to a floor that has them
GO_WHEN_ROUTED = True     # a robot takes a victim on only once it has a safe route to it
WAY_FROM_MAP = True       # the sectors searched first are those on a robot's likely walk, from the team map
PRIORITY_EVERY = 3.0      # seconds between a drone's looks at which sectors those are
CLIMB_PAST = True         # a robot climbing past a lower floor goes before one there with a victim not yet in the stair
EARLY_IN = True           # drones with no pass of the survey to fly go in once the floors are known
LOW_MOST = 0.8            # the lowest a drone outside goes to get out of another's way
FLOOR_ROOM = 0.4          # and the lowest above a floor, inside
CEILING_ROOM = 0.8        # metres under the next floor's level it keeps, inside: the slab and room off it
SIDE_NEAR = 1.5           # metres in plan: a drone before it this near and this close in height is in its way up or down
SIDE_STEP = 1.8           # metres it moves off to the side, outside, to let that one by
SIDE_AGAIN = 6.0          # seconds before it steps aside again
START_CLEAR = 2.0         # metres from another drone, or the point it is making for, a pass does not start or change height
LAUNCH_GAP = 1.0          # seconds between one drone leaving the pad and the next
PAD_CLEAR = 1.2           # metres round a drone on the pad that must be clear of drones in the air low down
PAD_LOOK = 3.0            # seconds ahead a drone in the air is looked at, crossing a pad
PAD_NEAR = 4.0            # metres from a pad within which a drone bound across it is about to cross it
LAND_CLEAR = 0.8          # metres round the place it comes through an opening to that must be free of other drones
GOAL_CLEAR = 1.0          # metres from another drone's place or goal that it will not fly to
LEAVE_ASIDE = 1.0         # metres to one side of an opening a drone waits to leave by it
COLUMN_APART = 1.3        # metres apart in height two drones keep when one is over the other
HEADWAY = 2.0             # seconds of its own speed a drone keeps behind one it gives way to, level with it
HEADWAY_FIRST = 1.0       # and the one that goes first, from one in its way
APART_HOLD = 1.5          # metres: this near and level, a drone holds until the other has moved away in height
APART_MISS = 1.2          # metres: nearer than this at their closest, level, and they are on course to meet
APART_NEAR = 2.0          # metres: nearer than this now and they are too close whatever their courses
APART_Z = 0.55            # metres apart in height at which two drones may pass
HOME_HIGH = 2.5           # metres: the least height a drone flies to its pad at
PAD_OWN = 0.6             # metres from its pad within which a drone is over it
TRAIL_STEP = 0.3          # metres between the points of the way a drone remembers flying
HELD_WAIT = 10.0          # and seconds held level with another, by that one
OVER_WAIT = 3.0           # seconds held over or under another before it gives up its own height
BESIDE = 1.0              # metres: this near in plan, a drone is over or under another
APART_Z_OUT = 0.9        # and outside the building
APART_FAR_Z = 1.0         # further apart in height than this and they are nothing to each other
DODGE = 0.7               # metres up or down a drone moves to let another by, on a floor
DODGE_OUT = 1.3           # and outside
DODGE_SPEED = 0.6         # m/s it moves that at
THROUGH_VZ = 0.3          # m/s up or down beyond which a drone by an opening is not going through it
LEASH = 1.0               # metres in plan its body may trail its place before the place waits for it
LEASH_Z = 0.8             # and metres in height: a body climbing at its most trails by about 0.7 m
LEASH_ABOVE = 1.0         # metres: lower than this it is taking off or landing, and the place does not wait
# What each airframe can follow, by the first letter of its name: its top
# speed, the fastest it climbs or comes down, how hard it speeds up and
# slows down, and how fast it moves off its height to let another by. The
# small one is the slower: it loses its footing in the air when it is asked
# to dive or to dash.
LAND_BELOW = 0.5          # a point this low is on the ground
LAND_SPEED = 0.25         # m/s a drone comes onto the ground at
AIRFRAME = {"a": (1.5, 1.0, 1.0, DODGE_SPEED),     # Mavic 2 PRO
            "b": (1.0, 0.7, 1.0, 0.4)}             # Crazyflie
WALL_BAND = (1.6, 1.0)    # metres outside and inside the outline where a drone is passing through the wall
IN_GAP = (0.4, 0.8)       # metres outside and inside an opening's face that count as in the gap itself, with solid over and under
TURN_SPEED = 0.3          # the speed a drone carries round a sharp corner
FACE_APART = 0.085        # metres in front of a mapped wall a hit must be to count as another face
INTO = 0.04               # how far past a measured range the wall cell is taken to be
MATCH_REACH = 0.2         # metres: a ray counts when the wall on the map is this near what it measured
MATCH_MOST = 0.06         # the most it moves on one sweep: its drift between two sweeps is far less
ANCHOR_REACH = 0.25       # metres: a ray this near the inside face of the outside wall is on it
ANCHOR_WEIGHT = 3.0       # how much more such a ray counts than one on a mapped wall
AVOID_FOR = 30.0          # seconds it keeps its routes off a place its sweep showed was too tight
KEEP_OFF = 0.22           # metres its route must stay from anything its sweep hits
FIRM_FIT = 0.85           # the part of a sweep's rays that must sit on the map for it to overrule an agreed open cell
SEEK_AFTER = 3.0          # metres flown unsure of its place before it looks for it more widely
SEEK_STEPS = 4            # cells each way it looks for its place when it has lost it
SURE_REACH = 4.0          # metres it may fly from where it was last sure of its place and still draw the map
MATCH_LEAST = 25          # rays that must find a mapped wall for a match to count
MATCH_GAIN = 0.8          # how much of the offset found it moves by
STAIRWELL_SPEED = 0.5
WATCH_STAIR = True        # the mapper keeps flying the stairwell up and down once it is mapped, not hovering at the top
WATCH_DWELL = 5.0         # seconds it stops at each floor's landing on the way, to look at the door there
ROBOT_SPEED = 1.0
ROBOT_INDOOR_SPEED = 0.6  # through doors and round corners
BAY_CLEAR = 1.6           # metres a robot waiting on a floor keeps from another's way out
THROUGH_REACH = 8.0       # metres of the other's way out it will walk along, to its own way or to a place to wait
BAY_REACH = 7.0           # metres from the stair door within which it must be clear of that way
TAKE_MOST = 8             # the most zones the fold accepts in one take
EASE = 4                  # points each way a route's corners are eased over, 0.1 m apart
STAIR_ENDS = 1.25         # metres past the ends of the flights that are still the stair: its landings
DOOR_IN = 0.3             # metres back from a stair door's middle a robot stands to see into the stair
FOLLOW_GAP = 2.5          # metres a robot walking in keeps behind one just in front of it
FOLLOW_SIDE = 1.0         # and how near its line the one in front must be to count
GATE_SIDE = 1.5           # and the next robot waits this far beside it, nearer the wall, off the way out
START_GAP = 6.0           # a robot leaves staging this many seconds after the one in front of it
GATE_BACK = 2.5           # a robot waits for the stair this far short of the last turn to the door out
DOOR_THROUGH = 1.15       # a robot goes this far past a stair door before it turns, to be clear of it
DOOR_STAND = 0.9          # a robot starts and ends a floor walk this far outside the stair door: its nose is
                          # 0.6 m ahead of its middle, and one waiting there must not reach into the doorway
ROBOT_STAIR_SPEED = 0.3
START_DELAY = 3.0         # let the roster fill before anyone picks a floor
ABSENT_AFTER = 3.0        # a robot looks this long before calling a find false
BACK_TURN = 2.0           # radians off its way beyond which a robot with no room to turn backs out first
BACK_MOST = 40            # route points, 0.1 m apart, it will back along to find room
CROSS_WAIT = 60.0         # seconds a robot with a victim waits for another to walk clear of its way out
TURN_ROOM = 0.75          # metres from a wall at which a robot can turn round where it stands
STAND_OFF = 1.2           # a robot stops this far from a victim: it is a metre long, and so is a person lying down
REACH = 1.9               # and has to be this near to say whether anyone is there
REPLAN = 3.0              # seconds between a drone's looks at where to go next
MAP_PERIOD = 1.0          # seconds between a drone's map patches
MAP_SEND_RUNS = 200       # most runs of cells in one patch, per list
MAP_RECHECK = 15.0        # how often to offer again what the team map still lacks


class Body:
    """A body that follows a list of (x, y, z, speed, tag) waypoints.

    With nothing else said it is kinematic: step() moves it along the route
    at the set speed. Once a real body has reported in through measured(),
    step() moves nothing. The pose is the one the real body measured, and a
    waypoint counts as reached when the real body says it reached it."""

    def __init__(self, x, y, z):
        self.x, self.y, self.z, self.yaw = x, y, z, math.pi / 2
        self.ax = self.ay = 0.0   # how far it has moved its idea of where it is, in all
        self.path = []
        self.seq = 0              # counts routes, so a report can name its route
        self.route = []           # the whole of the current route, as sent
        self.backs = set()        # which of its points are walked to backwards
        self.upto = None          # how many of its points it may go to for now, or None for all
        self.real = None          # the real body's last report

    @property
    def held(self):
        """True at the point it may not go past yet."""
        return self.upto is not None and len(self.route) - len(self.path) >= self.upto

    @property
    def idle(self):
        return not self.path or self.held

    def go(self, pts, upto=None):
        """Take a route. A point with "back" after its tag is one a body on
        legs walks to backwards."""
        self.path = [tuple(p[:5]) if len(p) >= 5 else (*p, None) for p in pts]
        self.backs = {i for i, p in enumerate(pts) if len(p) > 5 and p[5] == "back"}
        self.route = [[round(v, 3) for v in p[:4]] + (["back"] if i in self.backs else [])
                      for i, p in enumerate(self.path)]
        self.upto = upto
        self.seq += 1

    def stop(self):
        self.go([])

    def shift(self, dx, dy):
        """Move its idea of where it is, without moving."""
        self.x, self.y = self.x + dx, self.y + dy
        self.ax, self.ay = self.ax + dx, self.ay + dy

    def near(self, x, y, d=0.2):
        return math.hypot(self.x - x, self.y - y) <= d

    def measured(self, report):
        self.real = report

    def step(self, dt):
        """Move for dt seconds. Returns the tags of the waypoints reached."""
        reached, budget = [], dt
        if self.real is not None:
            r = self.real
            self.x, self.y, self.z, self.yaw = r["x"], r["y"], r["z"], r["yaw"]
            if r.get("seq") == self.seq:
                while self.path and len(self.route) - len(self.path) < r.get("done", 0):
                    tag = self.path.pop(0)[4]
                    if tag is not None:
                        reached.append(tag)
            return reached
        while self.path and budget > 1e-9 and not self.held:
            x, y, z, speed, tag = self.path[0]
            dx, dy, dz = x - self.x, y - self.y, z - self.z
            dist = math.sqrt(dx * dx + dy * dy + dz * dz)
            if math.hypot(dx, dy) > 0.05 and len(self.route) - len(self.path) not in self.backs:
                self.yaw = math.atan2(dy, dx)
            if dist <= speed * budget:
                self.x, self.y, self.z = x, y, z
                budget -= dist / speed if speed > 0 else budget
                self.path.pop(0)
                if tag is not None:
                    reached.append(tag)
            else:
                k = speed * budget / dist
                self.x, self.y, self.z = self.x + dx * k, self.y + dy * k, self.z + dz * k
                budget = 0.0
        return reached


class DroneBody(Body):
    """A drone's body: a point that flies its route, with a limit on how
    hard it speeds up and slows down. It slows for the end of the route and
    for a sharp corner, and holds its speed through a gentle one."""

    def __init__(self, x, y, z, frame="a"):
        super().__init__(x, y, z)
        # What this airframe can do: its route is flown no faster, and no
        # steeper, than the body in the air can follow.
        self.most, self.climb, self.accel, self.dodge = AIRFRAME.get(frame, AIRFRAME["a"])
        self.v = 0.0
        self.pause = False        # hold where it is, to let another drone by
        self.lift = 0.0           # how far above its route it is flying, for the same reason
        self.lift_to = 0.0

    def stop(self):
        super().stop()
        self.v = 0.0

    def step(self, dt):
        move = max(-self.dodge * dt, min(self.dodge * dt, self.lift_to - self.lift))
        self.z -= self.lift               # the route is flown at its own height
        self.lift += move
        try:
            if self.pause:
                self.v = 0.0
                return []
            return self._along(dt)
        finally:
            self.z += self.lift

    def _along(self, dt):
        reached, budget = [], dt
        while self.path and budget > 1e-9:
            x, y, z, speed, tag = self.path[0]
            dx, dy, dz = x - self.x, y - self.y, z - self.z
            dist = math.sqrt(dx * dx + dy * dy + dz * dz)
            speed = min(speed, self.most)
            if abs(dz) > 1e-6:
                speed = min(speed, self.climb * dist / abs(dz))    # up or down no faster than it climbs
            if dz < -1e-6 and z < LAND_BELOW:
                # Coming down to land, it slows as the ground comes up: a
                # body that drops onto its feet tips over.
                speed = min(speed, (LAND_SPEED + 0.5 * max(0.0, self.z - z - 0.3)) * dist / abs(dz))
            through = 0.0                      # the speed it may carry past this point
            if len(self.path) > 1 and dist > 1e-6:
                n = self.path[1]
                ex, ey, ez = n[0] - x, n[1] - y, n[2] - z
                far = math.sqrt(ex * ex + ey * ey + ez * ez)
                if far > 1e-6:
                    turn = (dx * ex + dy * ey + dz * ez) / (dist * far)
                    through = min(speed, n[3]) if turn > 0.94 else TURN_SPEED if turn > 0.0 else 0.0
            if math.hypot(dx, dy) > 0.05:
                self.yaw = math.atan2(dy, dx)
            through = min(through, speed)
            top = min(speed, math.sqrt(through * through + 2.0 * self.accel * dist))
            v = max(min(self.v + self.accel * budget, top), 0.05)
            if dist <= v * budget:
                self.x, self.y, self.z = x, y, z
                budget -= dist / v
                self.v = min(v, through)
                self.path.pop(0)
                if tag is not None:
                    reached.append(tag)
            else:
                k = v * budget / dist
                self.x, self.y, self.z = self.x + dx * k, self.y + dy * k, self.z + dz * k
                self.v, budget = v, 0.0
        if not self.path:
            self.v = 0.0
        return reached


class Brain:
    kind = "drone"

    def __init__(self, me, vendor, role, index, faults=None):
        self.me, self.vendor, self.role, self.index = me, vendor, role, index
        self.state = SarState()
        self.plan = Site(self.state)
        self.look = None                      # where the range sensor points when on its side
        self.faults = dict(faults or {})
        self.body = Body(*self.plan.staging_point(index))
        self.home = self.plan.staging_point(index)
        self.carrying = None
        self.dead = False
        self.status = "boot"                  # for the viewer and the logs
        self._out = []
        self._asked = {}                      # key -> time last proposed
        self._health_seq = 0
        self._next_health = 0.0
        self._seen = {}                       # agent -> (health seq, time first seen)
        self._seq = 0

    # ---- helpers ----
    def propose(self, record):
        self._out.append({"agent": self.me, **record})

    def ask(self, key, record, now, retry=RETRY):
        """Propose `record` unless it was proposed under `key` a moment ago.
        A proposal that lost or was dropped is simply asked again."""
        if now - self._asked.get(key, -1e9) >= retry:
            self._asked[key] = now
            self.propose(record)

    def _chart(self, floor, cells, closed=()):
        """A route planner over one floor of a map of cells."""
        st, p = self.state, self.plan
        size = p.sector_size / MAP_SUB
        return Chart(cells, st.map_nx, st.map_ny, size, closed,
                     clear=FLY_CLEAR if self.kind == "drone" else CLEAR,
                     extent=(math.ceil(p.width / size - 1e-6), math.ceil(p.depth / size - 1e-6)))

    def next_seq(self):
        self._seq += 1
        return self._seq

    def pose(self):
        b = self.body
        return {"id": self.me, "kind": self.kind, "vendor": self.vendor, "role": self.role,
                "x": round(b.x, 3), "y": round(b.y, 3), "z": round(b.z, 3),
                # Where it reckons it is by its own motion alone, before any
                # correction: all the world needs to know of where it went.
                **({"ox": round(b.x - b.ax, 4), "oy": round(b.y - b.ay, 4)} if self.kind == "drone" else {}),
                "yaw": round(b.yaw, 3), "carrying": None if self.dead else self.carrying,
                "status": "dead" if self.dead else self.status,
                **({"look": list(self.look)} if self.look and not self.dead else {}),
                **({"nav": {"seq": b.seq, "pts": [] if self.dead else b.route,
                            **({} if b.upto is None else {"upto": b.upto})}}
                   if self.kind == "robot" else {})}

    # ---- one tick ----
    def tick(self, now, dt, sense):
        self._out = []
        die_at, span = self.faults.get("die_at"), self.faults.get("die_carrying")
        if span is not None and self.carrying and span[0] <= self.body.z <= span[1]:
            self.dead = True
        if self.dead or (die_at is not None and now >= die_at):
            self.dead = True
            ground = self.plan.floor_z.get(getattr(self, "floor", None), 0.0) if self.kind == "drone" else 0.0
            if self.kind == "drone" and self.body.z > ground:
                # Nothing holds a dead drone up: it falls, onto the floor it was over.
                self._fall = getattr(self, "_fall", 0.0) + 9.81 * dt
                self.body.z = max(ground, self.body.z - self._fall * dt)
            return []
        st = self.state
        if self.me not in st.roster:
            self.ask("hello", {"op": "hello", "vendor": self.vendor,
                               "kind": self.kind, "role": self.role}, now, 2.0)
        elif now >= self._next_health:
            self._next_health = now + HEALTH_PERIOD
            self._health_seq += 1
            self.propose({"op": "health", "seq": self._health_seq, "ok": True})
        self._watch_silence(now)
        if (sense or {}).get("crashed"):
            self.dead = True
            self.status = "crashed"
            return []
        if self.me in st.roster and now >= START_DELAY:
            for tag in self.body.step(dt):
                self.reached(tag, now)
            self.think(now, dt, self._own_frame(sense or {}))
        return self._out

    def _own_frame(self, sense):
        """Turn a reading into this agent's own idea of where things are.
        A reading comes as offsets from the agent, marked with the position
        the agent reckoned when it was taken. A satellite fix, when there is
        one, says where that really was, and the agent moves its idea of
        where it is to match."""
        b, p = self.body, self.plan
        at, fix = sense.get("at"), sense.get("fix")
        if at is None:
            at = [b.x - b.ax, b.y - b.ay]
        if fix is not None:
            b.shift(fix[0] - at[0] - b.ax, fix[1] - at[1] - b.ay)
        x, y = at[0] + b.ax, at[1] + b.ay          # where it was then, as it sees it now
        floor = p.floor_at(b.z)
        out = dict(sense)
        out["victims"] = [{**v, "x": round(x + v["dx"], 3), "y": round(y + v["dy"], 3)}
                          for v in sense.get("victims", ())]
        out["heat"] = [] if floor is None else [
            {"sector": p.sector_of(floor, x + h["dx"], y + h["dy"]), "heat": h["heat"]}
            for h in sense.get("heat", ())]
        out["exits"] = [{**e, "floor": floor, "x": round(x + e["dx"], 3), "y": round(y + e["dy"], 3)}
                        for e in sense.get("exits", ())]
        out["stairs"] = [{**f, "rect": [round(f["rect"][0] + x, 2), round(f["rect"][1] + y, 2),
                                         round(f["rect"][2] + x, 2), round(f["rect"][3] + y, 2)]}
                         for f in sense.get("stairs", ())]
        if sense.get("scan"):
            out["scan"] = {**sense["scan"], "x": sense["scan"]["x"] + b.ax, "y": sense["scan"]["y"] + b.ay}
        out["fans"] = [{**f, "x": f["x"] + b.ax, "y": f["y"] + b.ay} for f in sense.get("fans", ())]
        return out

    def _watch_silence(self, now):
        """Suspect any agent whose beacon has not moved for the lease."""
        st = self.state
        for agent in st.roster:
            if agent == self.me or agent not in st.health_seq:
                continue
            seq = st.health_seq[agent]
            if self._seen.get(agent, (None, 0))[0] != seq:
                self._seen[agent] = (seq, now)
            elif (now - self._seen[agent][1] > SILENCE_LEASE
                  and agent not in st.unhealthy):
                self.ask(("suspect", agent, seq),
                         {"op": "suspect", "victim_agent": agent, "seen_seq": seq}, now, 5.0)

    def reached(self, tag, now):
        pass

    def think(self, now, dt, sense):
        raise NotImplementedError


class DroneBrain(Brain):
    """A searcher, or the exit mapper. A searcher of the mapper's vendor
    takes the mapper's duty over when the fold says the role is its.

    A searcher explores. It flies to the nearest edge of what is known,
    looks, and the edge moves. The sector claims of the fold keep two drones
    off the same ground: a drone goes for an edge only in a sector it holds,
    and it calls the sector searched when it has itself seen every part of
    it that can be reached."""

    kind = "drone"

    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        self.body = DroneBody(*self.home, frame=self.me[0])
        self.level = FLY_HEIGHT        # the height it flies a floor at, above it
        self._was = (self.body.x, self.body.y, self.body.z)
        self._vel = (0.0, 0.0, 0.0)
        self._next_track = 0.0
        self._moved = False
        self._up = False
        self.why = ""                  # what it is holding for, for the logs
        self._clear_at = 0.0           # when it was last on course to meet another drone
        self._over_since = None        # since when it has been held over or under another
        self._side_at = -1e9           # when it last stepped aside
        self._felt = None
        self._prio = (-1e9, [])              # where its body really is, when it is told: (x, y, z)
        self._patrol_at = {}           # sector -> when it was last there keeping watch
        self._trail = []               # the way it has flown on this floor, from where it came in
        self.floor = None              # the floor it is on, None when outside
        self.goal_floor = None
        self.mode = "search"           # "map" once it is the exit mapper
        self.hot_seen = set()          # sectors it has felt heat in itself
        self._victim_seq = {}          # world victim -> the seq it reports under
        self._fire_i = 0
        self._next_fire = 0.0
        # The map this drone has built from its own range sensor, and the
        # cells of it the team has not been sent yet.
        st = self.state
        self.map_cell = self.plan.sector_size / MAP_SUB
        # Per floor, made when a floor is first heard of: nobody knows the
        # floors until the survey is in.
        self.own_map = defaultdict(lambda: bytearray(st.map_nx * st.map_ny))
        self._unsent = defaultdict(set)
        self._kept = defaultdict(set)   # floor -> cells it drew when unsure of its place, never shared
        self._avoid = defaultdict(dict)  # floor -> cell its sweep showed its route was too near something in -> until when
        self._now = 0.0
        self._next_patch = 0.0
        self._next_recheck = MAP_RECHECK
        # What its camera has shown of the exit.
        self.doors = defaultdict(dict)                    # floor -> door id -> where
        self.flights = {}                                 # stair segment -> its shape
        self._stage = None                                # how far the exit mapping has got
        self._watch_down = True                           # which way it is flying the stairwell, keeping watch
        self._watch_at = None                             # when it stopped at a landing, keeping watch
        self._seen_at = {}                                # stair segment or door -> where it has seen it, lately
        # Exploring.
        self._goal = None              # the cell it is flying to
        self._next_plan = 0.0
        self._had = None               # the sector it held when it last looked
        self._dud = defaultdict(set)   # floor -> edges that would not clear
        # Outside the building.
        self._sv = None                # the side it is surveying, and what it has seen of it
        self._out_scan = None          # its last level sweep outside
        self._shut = set()             # sides it found it cannot fly along
        self._again = None             # how to plan its way again if something is in it
        self._retry_at = None          # when to try that again, after a way that was no better
        self._unsure = 0.0             # metres flown since it last knew where it was
        self._sat = 0.0                # the part of its last sweep's rays that sat on the map
        self.own_pts = defaultdict(dict)   # floor -> wall cell it drew -> the point it measured there
        self._thick = None             # how thick the outside wall is, measured on its way in
        self._thick_seen = []
        self._swept_at = (self.body.x, self.body.y)

    # ---- flying on and off floors ----
    def _fly(self, pts2d, z):
        return [(x, y, z, DRONE_SPEED) for x, y in pts2d]

    def _gate(self, floor):
        """How it gets on and off a floor: a point outside an opening and a
        point through it, at the middle of its height, and the place inside
        where it comes to the height it flies the floor at."""
        o = self.plan.gates(floor)
        if not o:
            return None
        x, y, nx, ny, z0, z1, _ = o[self.index % len(o)]
        z = (z0 + z1) / 2
        return ((x + 1.5 * nx, y + 1.5 * ny, z), (x - 0.7 * nx, y - 0.7 * ny, z),
                (x - 1.3 * nx, y - 1.3 * ny, self.plan.floor_z[floor] + self.level))

    def _outside_to(self, to, z):
        """Waypoints round the outside of the building to the level point
        `to`, at height z, the last of them short of `to` itself."""
        b, st, p = self.body, self.state, self.plan
        shut = self._shut | {s_ for s_, f in st.facades.items() if f["top"] <= 0.0}
        start = []
        side = p.side_of(b.x, b.y)
        if (side is not None and abs(b.z - z) > 0.3
                and p.inside(b.x, b.y, -(WALL_BAND[0] + 0.4))):
            # Just out of an opening, by the wall. The openings of the
            # floors over and under it are in line with it, and a drone
            # there is taken to be going through one, with no room to get
            # out of another's way. It flies out from the wall first and
            # changes height out there, where it gives way like anywhere.
            look = p.side(side)[2]
            gap = {"S": -b.y, "N": b.y - p.depth, "W": -b.x, "E": b.x - p.width}[side]
            out = max(0.0, RING - gap)
            start = [(b.x - look[0] * out, b.y - look[1] * out, b.z, DRONE_SPEED)]
        here = start[-1][:2] if start else (b.x, b.y)
        way = self.plan.around(here, to, shut=shut)
        return start + [(*here, z, DRONE_SPEED)] + [(x, y, z, OUTSIDE_SPEED, ("ring",)) for x, y in way[:-1]]

    def _enter(self, floor):
        out, inn, place = self._gate(floor)
        self.body.go(self._outside_to(out[:2], out[2]) + [
            (*out, DRONE_SPEED), (*inn, DRONE_SPEED), (*place, DRONE_SPEED, ("on", floor))])
        self.goal_floor = floor
        self.status = f"to F{floor}"
        self._again = lambda: self._enter(floor)

    def _in_by_exit(self):
        """Round the outside to the door out, and in through it at the
        height of the first floor, into the foot of the exit stair."""
        st, p = self.state, self.plan
        x, y, ox, oy = st.exit_out
        f0 = p.floors[0]
        z = p.floor_z[f0] + FLY_HEIGHT
        front = (x + 1.6 * ox, y + 1.6 * oy)
        self.body.go(self._outside_to(front, z) + [
            (*front, z, DRONE_SPEED), (x, y, z, STAIRWELL_SPEED),
            (x - 0.6 * ox, y - 0.6 * oy, z, STAIRWELL_SPEED, ("on", f0)),
            (x - 1.0 * ox, y - 1.0 * oy, z, STAIRWELL_SPEED, ("map", "hall"))])
        self.goal_floor = f0
        self.status = "to the door out"
        self._again = self._in_by_exit

    def _go_home(self):
        h, b = self.home, self.body
        # Across the pads high, over any drone coming down onto its own,
        # and down only over its own.
        high = max(b.z - b.lift, HOME_HIGH)
        self.body.go(self._outside_to(h[:2], high)
                     + [(h[0], h[1], high, OUTSIDE_SPEED), (h[0], h[1], 0.3, DRONE_SPEED)])
        self.status = "home"
        self._again = self._go_home

    # ---- keeping clear of the other drones ----
    def _over_pad(self, t, x, y):
        """True when a drone in the air, by its track t, is over the pad at
        (x, y), or is on its way across it in the next few seconds. Pads
        side by side are far enough apart that drones climbing off their
        own do not meet."""
        for k in range(int(PAD_LOOK / 0.5) + 1):
            if math.hypot(t[0] + t[3] * 0.5 * k - x, t[1] + t[4] * 0.5 * k - y) < PAD_CLEAR:
                return True
        # Held still close by, with the place it is bound for across the
        # pad: it is about to fly over it.
        if math.hypot(t[0] - x, t[1] - y) < PAD_NEAR:
            gx, gy = t[6] - t[0], t[7] - t[1]
            n2 = gx * gx + gy * gy
            k = 0.0 if n2 < 1e-6 else max(0.0, min(1.0, ((x - t[0]) * gx + (y - t[1]) * gy) / n2))
            if math.hypot(t[0] + gx * k - x, t[1] + gy * k - y) < PAD_CLEAR:
                return True
        return False

    def _passing_wall(self, x, y, z):
        """True at a place where a drone is on its way through an opening
        in the outside wall: it has no room there to move up or down."""
        for ops in self.state.openings.values():
            for ox, oy, nx, ny, z0, z1, w in ops:
                out = (x - ox) * nx + (y - oy) * ny
                side = abs((y - oy) * nx - (x - ox) * ny)
                if (-WALL_BAND[1] <= out <= WALL_BAND[0] and side <= w / 2 + 0.3
                        and z0 - 0.3 <= z <= z1 + 0.3):
                    return True
        return False

    def _in_gap(self, x, y, z):
        """True in the gap of an opening itself, within the wall's
        thickness: there is solid right over and under it, whatever its
        route does next."""
        for ops in self.state.openings.values():
            for ox, oy, nx, ny, z0, z1, w in ops:
                out = (x - ox) * nx + (y - oy) * ny
                side = abs((y - oy) * nx - (x - ox) * ny)
                if -IN_GAP[1] <= out <= IN_GAP[0] and side <= w / 2 + 0.3 and z0 - 0.3 <= z <= z1 + 0.3:
                    return True
        return False

    def _gap_on(self, x0, y0, x1, y1, z):
        """Where the leg from (x0, y0) to (x1, y1) at height z goes through
        an opening's face, or None if it goes through none."""
        for ops in self.state.openings.values():
            for ox, oy, nx, ny, z0, z1, w in ops:
                a = (x0 - ox) * nx + (y0 - oy) * ny
                c = (x1 - ox) * nx + (y1 - oy) * ny
                if a * c >= 0 or not z0 - 0.3 <= z <= z1 + 0.3:
                    continue
                f = a / (a - c)
                px, py = x0 + (x1 - x0) * f, y0 + (y1 - y0) * f
                if abs((py - oy) * nx - (px - ox) * ny) <= w / 2 + 0.3:
                    return (px, py)
        return None

    def _pass_z(self):
        """How far apart in height two drones have to be to pass. Outside it
        is more: there the bodies fly themselves, and one is half a metre
        across and a few tenths of a metre off its place."""
        return APART_Z if self.floor is not None else APART_Z_OUT

    def _keep_apart(self, now, dt):
        """Say where it is and where it is going, and keep clear of the
        other drones by what they have said. Two drones on course to meet
        read the same tracks and apply the same rule, so they agree
        without asking. The order between them is fixed: the one whose id
        comes first. A drone only ever gives way to one before it, so the
        first of any group always gets on. The one thing all of them wait
        for is a drone in an opening in the wall, which has no room to
        move and is soon through. The first of them flies on at
        its own height. Each of the others takes the height nearest its own
        that is clear of every drone before it: its own, or below, or above.
        With none clear it holds where it is. A drone holds, too, until it is far
        enough from the others in height to pass them, and it does not
        start through an opening in the wall while another drone is in it
        or is nearer to it and comes before it."""
        st, b = self.state, self.body
        # Where it really is. Its body flies itself and trails the place its
        # route has reached, most of all coming down. The others plan round
        # what it says, so it says where the body is, and it works out how
        # near they are from there too.
        mx, my, mz = self._felt or (b.x, b.y, b.z)
        if dt > 0:
            self._vel = ((mx - self._was[0]) / dt, (my - self._was[1]) / dt, (mz - self._was[2]) / dt)
        self._was = (mx, my, mz)
        vx, vy, vz = self._vel
        moving = abs(vx) + abs(vy) + abs(vz) > 0.05
        route_now = b.z - b.lift
        if moving != self._moved:
            self._moved = moving           # it has stopped, or set off: say so at once
            self._next_track = now
        up = b.z > 0.4
        landed = self._up and not up       # down on the pad: say that once too, so nobody waits for it
        self._up = up
        if (up and now >= self._next_track) or landed:
            self._next_track = now + (TRACK_PERIOD if moving else TRACK_STILL)
            goal = b.path[-1][:3] if b.path else (b.x, b.y, route_now)
            self.propose({"op": "track", "x": round(mx, 2), "y": round(my, 2), "z": round(mz, 2),
                          "vx": round(vx, 2), "vy": round(vy, 2), "vz": round(vz, 2),
                          "gx": round(goal[0], 2), "gy": round(goal[1], 2), "gz": round(goal[2], 2)})
        if b.z <= 0.4:
            # On the pad. The drones go up one at a time, in the order of
            # their ids, a few seconds apart, and none goes up while one in
            # the air is close by: the pad is the one place they all start
            # from, side by side.
            near = any(a != self.me and a not in st.unhealthy and 0.4 < t[2] < 5.0
                       and self._over_pad(t, b.x, b.y) for a, t in st.tracks.items())
            b.pause, b.lift_to = (now < START_DELAY + LAUNCH_GAP * self.index or near), 0.0
            self.why = "waiting to take off" if b.pause and b.path else ""
            return
        route = b.z - b.lift                       # the height its route is flown at
        # Through an opening a drone flies level. One by the wall going up
        # or down is not in an opening, whatever is over or under it, and
        # it gives way like any other.
        here = (self._passing_wall(b.x, b.y, route) and abs(vz) < THROUGH_VZ
                and not (b.path and abs(b.path[0][2] - route) > 0.3))
        # The wall it is about to go through, if the next point is in it.
        gate = land = None
        if not here and b.path and self._passing_wall(*b.path[0][:3]):
            gate = b.path[0][:2]
            # Where it comes out the other side.
            land = next((q[:3] for q in b.path if not self._passing_wall(*q[:3])), None)
        elif not here and b.path:
            # A leg that goes through an opening with no point in it, as
            # one does after backing out of the way: the opening is still
            # its gate.
            gate = self._gap_on(b.x, b.y, b.path[0][0], b.path[0][1], route)
            land = b.path[0][:3] if gate is not None else None
        hold, before, taken, why, beside = False, [], [], "", []
        crossing = None                # the nearest drone before it that it is over or under
        # Straight over its own pad and coming down onto it. The pads are a
        # metre and a half apart and more, so a drone coming down onto its
        # own cannot meet one over another: it gives way only to one over
        # its own pad. Held for every drone round the pads, they would all
        # hover there, each waiting for another.
        final = (self.status == "home" and len(b.path) <= 2
                 and math.hypot(b.x - self.home[0], b.y - self.home[1]) < PAD_OWN)
        speed = math.hypot(vx, vy)
        for a, t in sorted(st.tracks.items()):
            if a == self.me or a in st.unhealthy:
                continue
            ox, oy, oz = t[0] + t[3] * TRACK_LAG, t[1] + t[4] * TRACK_LAG, t[2] + t[5] * TRACK_LAG
            if oz <= 0.4:
                continue
            if final and math.hypot(t[0] - self.home[0], t[1] - self.home[1]) >= PAD_OWN:
                continue
            there = self._passing_wall(ox, oy, oz) and abs(t[5]) < THROUGH_VZ
            # It comes before this drone in the order. Every drone does, for one
            # that is out of the search.
            ahead = a < self.me or self.me in st.distrusted or self.me in st.unhealthy
            dz = oz - mz
            rx, ry = ox - mx, oy - my
            d = math.hypot(rx, ry)
            if math.hypot(t[0] - mx, t[1] - my) < BESIDE:
                # Right over or under it, whichever of them comes first: it
                # does not move into that drone's height while it is there.
                beside.append(t[2])
            if gate is not None and abs(oz - route) < 2.0:
                away = math.hypot(ox - gate[0], oy - gate[1])
                mine = math.hypot(mx - gate[0], my - gate[1])
                if there and away < 3.0:
                    hold, why = True, f"{a} in the opening"
                elif ahead and away < 3.5 and mine < 3.5:
                    hold, why = True, f"the opening is {a}'s first"
                elif land is not None:
                    spots = [(ox, oy, oz)] + ([(t[6], t[7], t[8])] if ahead else [])
                    if any(math.hypot(q[0] - land[0], q[1] - land[1]) < LAND_CLEAR
                           and abs(q[2] - land[2]) < APART_Z for q in spots):
                        hold, why = True, f"{a} is where it would come out"
            if ahead and math.hypot(t[0] - mx, t[1] - my) < SIDE_NEAR and abs(t[2] - mz) < COLUMN_APART:
                if crossing is None or math.hypot(t[0] - mx, t[1] - my) < math.hypot(crossing[0] - mx, crossing[1] - my):
                    crossing = (t[0], t[1])
            if ahead:
                taken += [(t[0], t[1], t[2]), (t[6], t[7], t[8])]
                # A drone hovering where one before it is bound for moves
                # out of that one's height.
                if math.hypot(t[6] - mx, t[7] - my) < 1.5 and abs(t[8] - route) < APART_FAR_Z + DODGE:
                    before.append(t[8])
            if abs(oz - route) >= APART_FAR_Z + DODGE or d > 8.0:
                continue
            rvx, rvy = t[3] - vx, t[4] - vy
            sp2 = rvx * rvx + rvy * rvy
            tca = 0.0 if sp2 < 1e-6 else min(APART_LOOK, max(0.0, -(rx * rvx + ry * rvy) / sp2))
            miss = math.hypot(rx + rvx * tca, ry + rvy * tca)
            if d >= max(APART_NEAR, speed * HEADWAY + 1.0) and miss >= APART_MISS:
                continue
            self._clear_at = now
            if there and not here:
                # A drone in the opening has no room to move. Wait for it.
                if d < APART_HOLD and abs(dz) < COLUMN_APART:
                    hold, why = True, f"{a} is coming through the wall"
            elif not ahead:
                # This drone comes first. It flies on, unless the other is
                # level with it and too close to have got out of its way.
                if d < max(1.0, speed * HEADWAY_FIRST) and abs(dz) < self._pass_z() - 0.1 and not here:
                    hold, why = True, f"{a} is too close to pass"
            else:
                before.append(oz)
                if here:
                    continue               # in the opening itself: go through and be gone
                # The faster it is going, the further back it holds: what
                # it knows of the other is a second or two old.
                if abs(dz) < self._pass_z() and d < max(2 * APART_HOLD, speed * HEADWAY + 1.0):
                    hold, why = True, f"giving way to {a}"
                climbing = abs(t[5]) > 0.1 or (b.path and abs(b.path[0][2] - route) > 0.1)
                if d < 1.0 and abs(dz) < COLUMN_APART and climbing:
                    # One over the other and one of them going up or down:
                    # keep well apart, the other may stop.
                    hold, why = True, f"under or over {a}"
        size = DODGE_OUT if self.floor is None else DODGE
        # Held one over the other with a drone that comes first, for long
        # enough that neither is going anywhere: it gives up its own height
        # as well, and moves off to the far side of that drone.
        if why.startswith(("under or over", "giving way to", "no height free")) or why.endswith("too close to pass"):
            self._over_since = self._over_since if self._over_since is not None else now
            wait = OVER_WAIT if why.startswith("under or over") else HELD_WAIT
            # By an opening too, when it is right over or under the other:
            # that one may be coming down to go through, and it waits out
            # of its way, not in it.
            if now - self._over_since > wait and (gate is None or why.startswith("under or over")):
                before.append(route)
        else:
            self._over_since = None
        # The height nearest its own that is clear of every drone that comes
        # before it: its own, then below, then above.
        fits = [c for c in (0.0, -size, size) if all(abs(route + c - oz) >= self._pass_z() for oz in before)
                and (c == 0.0 or self._room_at(route + c))]      # and not down at the ground, nor up at a ceiling
        if here or final or self._in_gap(b.x, b.y, route):
            b.lift_to = 0.0                # in an opening there is no room above or below its route, nor over its pad
        elif before:
            # Of those, one it can move to without passing through a drone
            # right over or under it.
            free = [c for c in fits if self._clear_beside(route, c, beside)]
            if free:
                b.lift_to = b.lift_to if b.lift_to in free else free[0]
            elif fits:
                b.lift_to = b.lift
            else:
                hold, why = True, "no height free"
            if gate is not None:
                # It will not go through an opening off its route's height.
                # It gets out of the others' way here, outside it, and waits.
                hold, why = True, why or "waiting to go through the opening"
        elif gate is not None:
            b.lift_to = 0.0
            if abs(b.lift) > 0.05:
                hold, why = True, why or "coming back to its height for the opening"
        elif now - self._clear_at > 2.0:
            b.lift_to = 0.0
        if not self._clear_beside(route, b.lift_to, beside):
            b.lift_to = b.lift
        if (hold and crossing is not None and self.floor is None and gate is None and not here
                and self._over_since is not None and now - self._over_since > OVER_WAIT
                and now - self._side_at > SIDE_AGAIN):
            # Outside, held over or under a drone that comes first, and
            # neither has moved: up and down are both in that one's way. It
            # moves off to the side, out from the building, and goes on from
            # there when the way is clear.
            self._side_at = now
            self._step_aside(crossing, route)
            hold, why = False, "stepping aside for a drone over or under it"
        if not hold and self._sv is not None and self.look is not None and abs(b.lift) > 0.05:
            # Flying a pass of the survey off its height, out of another's
            # way. What it would see from there is not what the pass is for:
            # from under its height it cannot look down through a window
            # onto the floor behind it. It waits until it is back.
            hold, why = True, "off the height of its pass"
        if self._felt is not None and min(mz, b.z) > LEASH_ABOVE:
            # Its body has fallen behind the place its route has reached.
            # The place waits for it, height and all, so what it says it
            # is doing is what the body does.
            if abs(b.z - mz) > LEASH_Z:
                b.lift_to = b.lift
            if not hold and (math.hypot(b.x - mx, b.y - my) > LEASH or abs(b.z - mz) > LEASH_Z):
                hold, why = True, "waiting for its body to catch up"
        b.pause = hold
        self.why = why if hold else ""
        # A point on a floor that a drone before it is at, or is making
        # for, is not a place to fly to. It picks another.
        if self.floor is not None and b.path and gate is None and not here and b.path[-1][4] is None:
            end = b.path[-1]
            near = [q for q in taken if math.hypot(q[0] - end[0], q[1] - end[1]) < GOAL_CLEAR
                    and abs(q[2] - end[2]) < APART_Z]
            if near and math.hypot(b.x - end[0], b.y - end[1]) > 0.3:
                st_, cell = self.state, self.map_cell
                reach = int(GOAL_CLEAR / cell)
                for q in near:
                    ci, cj = int(q[0] / cell), int(q[1] / cell)
                    for jj in range(max(0, cj - reach), min(st_.map_ny, cj + reach + 1)):
                        for ii in range(max(0, ci - reach), min(st_.map_nx, ci + reach + 1)):
                            self._avoid[self.floor][jj * st_.map_nx + ii] = now + 10.0
                b.stop()
                self._goal = None
                self._next_plan = 0.0

    def _room_at(self, z):
        """True when it has room to fly at height z where it is: outside,
        clear of the ground. On a floor, clear of the floor and of the
        underside of the floor above, which is a slab under the next
        floor's level."""
        if self.floor is None:
            return z >= LOW_MOST
        p = self.plan
        z0 = p.floor_z.get(self.floor)
        if z0 is None:
            return True
        return z0 + FLOOR_ROOM <= z <= z0 + (p.storey or 3.0) - CEILING_ROOM

    def _clear_beside(self, route, to, beside):
        """True when it may move to `to` above its route: that height is not
        taken by a drone right over or under it, and the way there does not
        go through one. A move that takes it further from the other is
        always allowed, and so is staying where it is."""
        b = self.body
        if abs(to - b.lift) <= 0.01:
            return True
        return not any((route + b.lift - oz) * (route + to - oz) < 0
                       or (abs(route + to - oz) < self._pass_z()
                           and abs(route + to - oz) <= abs(route + b.lift - oz)) for oz in beside)

    def _step_aside(self, other, z):
        """Move SIDE_STEP level and straight out from the side of the
        building it is by, which is open air, and then carry on with the
        route it had. Whichever way the drone at `other` is, a step in
        plan takes them off one over the other."""
        b, p = self.body, self.plan
        # Off a corner, out to the south or the north: west is the other wing.
        side = p.side_of(b.x, b.y) or ("S" if b.y < p.depth / 2 else "N")
        nx, ny = {"S": (0.0, -1.0), "N": (0.0, 1.0), "E": (1.0, 0.0), "W": (-1.0, 0.0)}[side]
        b.go([(b.x + SIDE_STEP * nx, b.y + SIDE_STEP * ny, z, DODGE_SPEED)] + list(b.path))

    def _ring_side(self):
        """The side of the building the ring leg it is flying runs along."""
        b = self.body
        x, y = b.path[0][:2]
        p, d = self.plan, RING - 0.5
        if abs(x - b.x) > abs(y - b.y):
            return "S" if y < 0.0 else "N"
        return "W" if x < 0.0 else "E"

    def _in_the_way(self):
        """True when its last level sweep outside shows something in the way
        of the leg it is flying round the building: anything the sweep hit
        that lies within half a metre of its line ahead, as far ahead as it
        needs to stop. The sweep may be a second old and taken a few metres
        back. What it hit is still where it was."""
        b, scan = self.body, self._out_scan
        if not b.path or scan is None or b.path[0][4] not in (("ring",), ("sv", "start"), ("sv", "end")):
            return False
        x, y = b.path[0][:2]
        d = math.hypot(x - b.x, y - b.y)
        if d < 0.3 or abs(scan["z"] - b.z) > 0.8:
            return False
        hx, hy = (x - b.x) / d, (y - b.y) / d
        rays = scan["r"]
        n = len(rays)
        for k, r in enumerate(rays):
            if r <= 0:
                continue
            px = scan["x"] + math.cos(2 * math.pi * k / n) * r - b.x
            py = scan["y"] + math.sin(2 * math.pi * k / n) * r - b.y
            along = px * hx + py * hy
            if 0.0 < along < min(AHEAD, d + 0.5) and abs(px * hy - py * hx) < 0.5:
                return True
        return False

    def _leave(self, then=None):
        """Fly out of the current floor's gate. `then` tags the arrival."""
        floor, b = self.floor, self.body
        out, inn, place = self._gate(floor)
        chart = self._known(floor)
        # It waits to one side of the opening, not in front of it, so a
        # drone coming in has the place in front to itself.
        ux, uy = out[1] - inn[1], inn[0] - out[0]
        n = math.hypot(ux, uy)
        goal = None
        for side in (LEAVE_ASIDE, -LEAVE_ASIDE):
            q = (place[0] + ux / n * side, place[1] + uy / n * side)
            c = chart.cell(*q)
            if chart.ok[c]:
                goal, place = c, (*q, place[2])
                break
        if goal is None:
            goal = chart.start(place[0], place[1])
        _, came, found = chart.spread(b.x, b.y, stop=lambda c: c == goal)
        back = []
        if found is None:
            # No way to the gate on the map as it stands: a wall drawn a
            # cell too thick has shut a doorway it came in by. It goes back
            # the way it flew, which it knows is open, as far as a place
            # the map does lead on from.
            z = self.plan.floor_z[floor] + self.level
            trail = self._trail
            for k in range(len(trail) - 1, -1, -4):
                _, came, found = chart.spread(trail[k][0], trail[k][1], stop=lambda c: c == goal)
                if found is not None or k < 4:
                    back = [(x, y, z, TURN_SPEED, None) for x, y in reversed(trail[k:])]
                    break
            if not back:
                self.status = "no way back to the gate yet"
                return
            if found is None:
                # All the way back to where it came onto the floor.
                self.body.go(back + [(*inn, DRONE_SPEED, ("leave",)), (*out, DRONE_SPEED, ("off", then))])
                self.status = "leaving"
                return
        self.body.go(back + self._fly(chart.route(came, goal), self.plan.floor_z[floor] + self.level)
                     + [(*place, DRONE_SPEED, ("leave",)), (*inn, DRONE_SPEED, ("leave",)),
                        (*out, DRONE_SPEED, ("off", then))])
        self.status = "leaving"

    def reached(self, tag, now):
        if tag[0] == "on":
            self.floor = tag[1]
            self._trail = [(self.body.x, self.body.y)]
        elif tag[0] == "off":
            self.floor = None
            if tag[1] == "home":
                self._go_home()
        elif tag[0] == "map":
            self._stage = tag[1]
        elif tag[0] == "sv":
            self._survey_leg(tag[1])

    # ---- what the sensors show ----
    def _report(self, now, sense):
        st = self.state
        for h in sense["heat"]:
            if h["heat"] >= 2:
                self.hot_seen.add(h["sector"])
            if st.hazards.get(h["sector"], {}).get(self.me, 0) < h["heat"]:
                self.ask(("hazard", h["sector"]),
                         {"op": "hazard", "seq": self.next_seq(), "sector": h["sector"],
                          "heat": h["heat"]}, now)
        if self.faults.get("mute"):
            return
        for v in sense["victims"]:
            floor = self.plan.floor_at(v["z"])
            self._report_victim(now, ("v", v["tid"]), floor, v["x"], v["y"], v["z"])

    def _report_victim(self, now, key, floor, x, y, z):
        known = next((k for k in self.state.victims
                      if k["floor"] == floor and k["status"] not in ("out", "false")
                      and math.hypot(k["x"] - x, k["y"] - y) <= 2.0), None)
        if known is None:
            seq = self._victim_seq.setdefault(key, self.next_seq())
            self.ask(key, {"op": "victim_reported", "seq": seq, "floor": floor,
                           "sector": self.plan.sector_of(floor, x, y),
                           "x": x, "y": y, "z": z}, now)
        elif self.me not in known["witnesses"]:
            self.ask(("seen", known["id"]), {"op": "victim_seen", "victim": known["id"]}, now)

    def _spot(self, now, sense):
        """From outside, the camera shows the door out of the building. The
        first drone to see it says so, and is the exit mapper: it verifies
        the door out at once, so the robots can make for it."""
        st = self.state
        for e in sense.get("exits", ()):
            if e["kind"] != "out":
                continue
            if st.mapper_at is None:
                self.ask("spot", {"op": "exit_spotted", "x": e["x"], "y": e["y"],
                                  "ox": e["ox"], "oy": e["oy"]}, now)
            elif st.exit_mapper() == self.me and st.exit_out is None:
                self.ask("portal", {"op": "exit_portal", "door": e["id"], "x": e["x"], "y": e["y"],
                                    "ox": e["ox"], "oy": e["oy"]}, now)

    def _report_exit(self, now, sense):
        """Say where the exit is when the camera shows it. Any drone reports
        a stair door it sees, once per floor. Only the exit mapper's word
        verifies a door, a flight or the way out."""
        st, p = self.state, self.plan
        mapper = st.exit_mapper() == self.me
        for e in sense.get("exits", ()):
            if e["kind"] == "door":
                f = e["floor"]
                self.doors[f][e["id"]] = e
                if f not in st.exit_seen:
                    self.ask(("exit", f), {"op": "exit_found", "floor": f,
                                           "sector": p.sector_of(f, e["x"], e["y"]),
                                           "x": e["x"], "y": e["y"], "ix": e["ix"], "iy": e["iy"]}, now)
                seen = self._seen_at.setdefault(("door", f), [])
                if self._unsure < 0.5:
                    seen.append((e["x"], e["y"]))
                    del seen[:-15]
                x, y = e["x"], e["y"]
                tell = st.exit_doors.get(f) is not True or f not in st.exit_door_at
                if len(seen) >= 5:
                    x = round(sorted(o[0] for o in seen)[len(seen) // 2], 3)
                    y = round(sorted(o[1] for o in seen)[len(seen) // 2], 3)
                    was = st.exit_door_at.get(f)
                    if was is not None and max(abs(x - was[0]), abs(y - was[1])) > 0.04:
                        tell = True            # it knows the door better now
                if mapper and tell:
                    self.ask(("door", f), {"op": "exit_door", "floor": f, "door": e["id"], "open": True,
                                           "x": x, "y": y, "ix": e["ix"], "iy": e["iy"]}, now)
            elif mapper and st.exit_out is None:
                self.ask("portal", {"op": "exit_portal", "door": e["id"], "x": e["x"], "y": e["y"],
                                    "ox": e["ox"], "oy": e["oy"]}, now)
        sure = self._unsure < 0.5
        for s in sense.get("stairs", ()):
            self.flights[s["seg"]] = s
            seg, rect = s["seg"], s["rect"]
            seen = self._seen_at.setdefault(seg, [])
            if sure:
                seen.append(rect)
                del seen[:-15]
            if not mapper:
                continue
            tell = seg not in st.exit_verified or seg in st.exit_blocked
            if len(seen) >= 5:
                # Where it has seen the flight, over its last sweeps that
                # sat well on the map. A robot will put its feet by this, so
                # the mapper says it again when it knows it better.
                rect = [round(sorted(o[k] for o in seen)[len(seen) // 2], 2) for k in range(4)]
                was = st.exit_geom.get(seg)
                if was is not None and max(abs(a - c) for a, c in zip(rect, was[:4])) > 0.04:
                    tell = True
            if tell:
                self.ask(("seg", seg),
                         {"op": "exit_segment", "seg": seg, "ok": True, "storey": s["storey"],
                          "of": s["of"], "rect": rect, "z0": s["z0"], "z1": s["z1"],
                          "climbs": s["climbs"], "smoke": 0.0}, now)

    def _lie(self, now):
        for i, (t, floor, x, y) in enumerate(self.faults.get("invent", ())):
            if now >= t and ("lie", i) not in self._victim_seq and floor in self.state.building.floors:
                self._victim_seq[("lie", i)] = self.next_seq()
                self.propose({"op": "victim_reported", "seq": self._victim_seq[("lie", i)],
                              "floor": floor, "sector": self.plan.sector_of(floor, x, y),
                              "x": x, "y": y, "z": self.plan.floor_z.get(floor, 0.0)})
        if self.faults.get("fire_everywhere") and now >= self._next_fire and self.state.building.floors:
            self._next_fire = now + 1.0
            sectors = self.state.building.sectors()
            self.propose({"op": "hazard", "seq": self.next_seq(),
                          "sector": sectors[self._fire_i % len(sectors)], "heat": 3})
            self._fire_i += 1

    # ---- the map ----
    def _fit(self, scan, own, team):
        """Lay one sweep over the walls on the map, its own and the team's.
        For every ray that hit something, work out how far the mapped wall
        is along that ray from where the sweep is thought to be taken. The
        differences from what the sensor measured say how far out that
        position is, by least squares over all the rays. Returns (ex, ey,
        rays that agree with it, rays that found a mapped wall), or None
        with too few rays to tell. Along a wall with nothing across it the
        rays say nothing of the way along, and that way gets no offset."""
        st, p = self.state, self.plan
        nx, ny, cell = st.map_nx, st.map_ny, self.map_cell
        rays = scan["r"]
        n = len(rays)
        x0, y0 = scan["x"], scan["y"]
        i0, j0 = int(x0 / cell), int(y0 / cell)
        if not (0 <= i0 < nx and 0 <= j0 < ny):
            return None
        pts, th = self.own_pts[scan["floor"]], self._thick
        got = []
        for k, r in enumerate(rays):
            if r <= 0:
                continue
            ang = 2 * math.pi * k / n
            dx, dy = math.cos(ang), math.sin(ang)
            if th is not None:
                # The outline it was given is the one thing it knows for
                # certain, and it measured how thick the outside wall is on
                # its way in. A ray that ends on the inside face of that
                # wall says where the drone is, whatever the map says.
                hx, hy = x0 + dx * r, y0 + dy * r
                t = None
                if dy < -0.7 and abs(hy - th) <= ANCHOR_REACH and 0.0 <= hx <= p.width:
                    t = (th - y0) / dy
                elif dy > 0.7 and abs(hy - (p.depth - th)) <= ANCHOR_REACH and 0.0 <= hx <= p.width:
                    t = (p.depth - th - y0) / dy
                elif dx < -0.7 and abs(hx - th) <= ANCHOR_REACH and 0.0 <= hy <= p.depth:
                    t = (th - x0) / dx
                elif dx > 0.7 and abs(hx - (p.width - th)) <= ANCHOR_REACH and 0.0 <= hy <= p.depth:
                    t = (p.width - th - x0) / dx
                if t is not None:
                    got.append((dx, dy, r - t, ANCHOR_WEIGHT / (0.5 + r)))
                    continue
            i, j, t, far = i0, j0, 0.0, r + MATCH_REACH
            si, sj = (1 if dx > 0 else -1), (1 if dy > 0 else -1)
            tx = ((i + (dx > 0)) * cell - x0) / dx if abs(dx) > 1e-12 else 1e18
            ty = ((j + (dy > 0)) * cell - y0) / dy if abs(dy) > 1e-12 else 1e18
            ddx = cell / abs(dx) if abs(dx) > 1e-12 else 1e18
            ddy = cell / abs(dy) if abs(dy) > 1e-12 else 1e18
            while True:
                if tx < ty:
                    t, i, tx, face = tx, i + si, tx + ddx, 0
                else:
                    t, j, ty, face = ty, j + sj, ty + ddy, 1
                if t > far or not (0 <= i < nx and 0 <= j < ny):
                    break
                c = j * nx + i
                if own[c] == OCCUPIED or team[c] == OCCUPIED:
                    q = pts.get(c)
                    if q is not None:
                        # A wall it drew itself: it kept the point it
                        # measured, which says where the face is to better
                        # than the cell does.
                        tq = (q[0] - x0) / dx if face == 0 else (q[1] - y0) / dy
                        if abs(tq - t) <= 1.5 * cell:
                            t = tq
                    if abs(r - t) <= MATCH_REACH:
                        # The walls nearest it count most: they are the
                        # ones it must not be wrong about.
                        got.append((dx, dy, r - t, 1.0 / (0.5 + r)))
                    break
        if len(got) < MATCH_LEAST:
            return None
        # Least squares for the offset e with (measured - mapped) = -e.u on
        # every ray, twice: the second time without the rays that disagree
        # with the first answer, which hit something else.
        ex = ey = 0.0
        for cut in (None, 0.08):
            use = got if cut is None else [g for g in got if abs(g[2] + ex * g[0] + ey * g[1]) <= cut]
            if len(use) < MATCH_LEAST:
                break
            sxx = sum(g[3] * g[0] * g[0] for g in use)
            sxy = sum(g[3] * g[0] * g[1] for g in use)
            syy = sum(g[3] * g[1] * g[1] for g in use)
            bx = -sum(g[3] * g[2] * g[0] for g in use)
            by = -sum(g[3] * g[2] * g[1] for g in use)
            # A ridge, so a way the rays say nothing about gets nothing.
            ridge = 0.05 * (sxx + syy)
            det = (sxx + ridge) * (syy + ridge) - sxy * sxy
            ex = ((syy + ridge) * bx - sxy * by) / det
            ey = ((sxx + ridge) * by - sxy * bx) / det
        agree = sum(1 for g in got if abs(g[2] + ex * g[0] + ey * g[1]) <= 0.05)
        return ex, ey, agree, len(got)

    def _locate(self, scan):
        """Find itself on the map from one sweep, and say whether it is
        sure. It moves its idea of where it is by the offset that lines
        the sweep up with the mapped walls, a little at a time. When too
        few rays find a wall where the map has one, it has lost its place:
        it tries the sweep a step at a time over a wider patch, and takes
        the place where most rays end on a wall. It is sure of itself when
        most of the rays that found a mapped wall agree to a few
        centimetres."""
        floor, st, b = scan["floor"], self.state, self.body
        if floor is None or floor not in st.map:
            return False
        own, team = self.own_map[floor], st.map[floor]
        nx, ny, cell = st.map_nx, st.map_ny, self.map_cell
        fit = self._fit(scan, own, team)
        self._sat = 0.0 if fit is None else fit[2] / fit[3]
        if fit is None or fit[2] < MATCH_LEAST or fit[2] < 0.5 * fit[3]:
            if self._unsure < SEEK_AFTER:
                return False               # it cannot be far out yet: the map here is thin, that is all
            rays = scan["r"]
            n = len(rays)
            ends = [(scan["x"] + math.cos(2 * math.pi * k / n) * (r + INTO),
                     scan["y"] + math.sin(2 * math.pi * k / n) * (r + INTO)) for k, r in enumerate(rays) if r > 0]
            best = None
            for u in range(-SEEK_STEPS, SEEK_STEPS + 1):
                for v in range(-SEEK_STEPS, SEEK_STEPS + 1):
                    hit = 0
                    for ex, ey in ends:
                        i, j = int((ex + u * cell) / cell), int((ey + v * cell) / cell)
                        if 0 <= i < nx and 0 <= j < ny:
                            c = j * nx + i
                            if own[c] == OCCUPIED or team[c] == OCCUPIED:
                                hit += 1
                    key = (hit, -(u * u + v * v))
                    if best is None or key > best[0]:
                        best = (key, u, v)
                    if u == 0 and v == 0:
                        here = hit
            if (best is None or best[0][0] < 2 * MATCH_LEAST or best[0][0] < 1.5 * here
                    or (best[1] == 0 and best[2] == 0)):
                return False
            moved = {**scan, "x": scan["x"] + best[1] * cell, "y": scan["y"] + best[2] * cell}
            again = self._fit(moved, own, team)
            if again is None or again[2] < MATCH_LEAST or again[2] < 0.6 * again[3]:
                return False
            # Found again, a step or more from where it thought it was.
            dx, dy = best[1] * cell + again[0], best[2] * cell + again[1]
            b.shift(dx, dy)
            scan["x"], scan["y"] = scan["x"] + dx, scan["y"] + dy
            return True
        ex, ey, agree, of = fit
        size = math.hypot(ex, ey)
        if size > MATCH_MOST:
            ex, ey = ex * MATCH_MOST / size, ey * MATCH_MOST / size
        if size >= 0.005:
            b.shift(MATCH_GAIN * ex, MATCH_GAIN * ey)
            scan["x"], scan["y"] = scan["x"] + MATCH_GAIN * ex, scan["y"] + MATCH_GAIN * ey
        return agree >= 0.6 * of and size <= 2 * MATCH_MOST

    def _measure_wall(self, scan):
        """Just inside, with a satellite fix moments old, measure how thick
        the outside wall is: how far inside the outline the rays that look
        squarely back at it stop."""
        p, rays = self.plan, scan["r"]
        n = len(rays)
        for k, r in enumerate(rays):
            if r <= 0:
                continue
            ang = 2 * math.pi * k / n
            dx, dy = math.cos(ang), math.sin(ang)
            hx, hy = scan["x"] + dx * r, scan["y"] + dy * r
            for ok, d in ((dy < -0.9, hy), (dy > 0.9, p.depth - hy), (dx < -0.9, hx), (dx > 0.9, p.width - hx)):
                if ok and 0.05 <= d <= 1.0:
                    self._thick_seen.append(d)
        if len(self._thick_seen) >= 12:
            # The middle of what it measured, to the centimetre: a rounder
            # figure would put every wall it anchors on out by the rounding.
            self._thick = round(sorted(self._thick_seen)[len(self._thick_seen) // 2], 2)

    def _route_clear(self, scan):
        """False when something stands within its body's clearance of the
        next stretch of the route it is flying on a floor: a wall on the
        map, its own or the team's, or anything this sweep hit, which is
        measured from the drone itself and so is right however far out its
        idea of where it is. A route is planned on what was known then,
        and the next sweep can show a wall where there was nothing."""
        b, st, floor = self.body, self.state, self.floor
        if floor is None or not b.path or floor not in st.map or scan["floor"] != floor:
            return True
        level = self.plan.floor_z[floor] + self.level
        own, team = self.own_map[floor], st.map[floor]
        nx, ny, cell = st.map_nx, st.map_ny, self.map_cell
        n = len(scan["r"])
        near = [(scan["x"] + math.cos(2 * math.pi * k / n) * r, scan["y"] + math.sin(2 * math.pi * k / n) * r)
                for k, r in enumerate(scan["r"]) if 0.0 < r <= 2.2]
        pts, gone = [(b.x, b.y, b.z - b.lift)] + [q[:3] for q in b.path[:5]], 0.0
        for a, c in zip(pts, pts[1:]):
            if abs(a[2] - level) > 0.05 or abs(c[2] - level) > 0.05:
                return True                    # through an opening or in the stair: not on this map
            d = math.hypot(c[0] - a[0], c[1] - a[1])
            for k in range(1, max(1, int(d / cell)) + 1):
                u = min(1.0, k * cell / d) if d > 0 else 1.0
                x, y = a[0] + (c[0] - a[0]) * u, a[1] + (c[1] - a[1]) * u
                hit = [(hx, hy) for hx, hy in near if (x - hx) ** 2 + (y - hy) ** 2 < KEEP_OFF * KEEP_OFF]
                if hit:
                    # Whatever the map says, there is something there. Keep
                    # the next route off it by a little more than this one.
                    reach = int(KEEP_OFF / cell) + 1
                    for hx, hy in hit:
                        ci, cj = int(hx / cell), int(hy / cell)
                        for jj in range(max(0, cj - reach), min(ny, cj + reach + 1)):
                            for ii in range(max(0, ci - reach), min(nx, ci + reach + 1)):
                                self._avoid[floor][jj * nx + ii] = self._now + AVOID_FOR
                    return False
                i, j = int(x / cell), int(y / cell)
                for jj in range(max(0, j - 1), min(ny, j + 2)):
                    for ii in range(max(0, i - 1), min(nx, i + 2)):
                        if own[jj * nx + ii] == OCCUPIED or team[jj * nx + ii] == OCCUPIED:
                            return False
                if gone + u * d > 1.5:
                    return True
            gone += d
        return True

    def _see(self, scan, share=True, firm=True):
        """Fold one sweep of the range sensor into this drone's own map.
        Every cell a ray crossed is free and the cell it stopped in is
        occupied. A cell once seen occupied stays so. With `share` false
        the drone is not sure enough of where it is to tell the team: it
        keeps what it draws to itself, to fly by. With `firm` false it is
        sure, but not so sure that it would call a cell the team has agreed
        is open a wall."""
        floor = scan["floor"]
        if floor is None:
            self._out_scan = scan          # taken outside: nothing to map, only to look ahead by
            return
        m = self.own_map[floor]
        unsent = self._unsent[floor] if share else self._kept[floor]
        team = self.state.map[floor]
        nx, ny, cell = self.state.map_nx, self.state.map_ny, self.map_cell
        x0, y0, rays = scan["x"], scan["y"], scan["r"]
        for k, r in enumerate(rays):
            a = 2 * math.pi * k / len(rays)
            dx, dy = math.cos(a), math.sin(a)
            t, far = 0.0, abs(r)
            while t <= far:
                i, j = int((x0 + dx * t) / cell), int((y0 + dy * t) / cell)
                if 0 <= i < nx and 0 <= j < ny and m[j * nx + i] == 0:
                    m[j * nx + i] = FREE
                    unsent.add(j * nx + i)
                t += cell / 2
            if r > 0:
                # Nearly half a cell past the measured range, so the point
                # is in the wall, and still is if this drone's idea of where
                # it is is a few centimetres out either way.
                i, j = int((x0 + dx * (r + INTO)) / cell), int((y0 + dy * (r + INTO)) / cell)
                if not (0 <= i < nx and 0 <= j < ny) or m[j * nx + i] == OCCUPIED:
                    continue
                # The team has agreed this cell is open. One sweep from a
                # position it is only fairly sure of is not enough to tell
                # the team there is a wall there. It keeps the wall to
                # itself, and flies by it.
                quiet = team[j * nx + i] == FREE and not firm
                # A hit a cell past a wall already on the map is that wall
                # again, seen from a position that is a little out. Drawing
                # it would only thicken the wall behind its face.
                a, c = int((x0 + dx * (r + INTO - cell)) / cell), int((y0 + dy * (r + INTO - cell)) / cell)
                again = (0 <= a < nx and 0 <= c < ny
                         and (m[c * nx + a] == OCCUPIED or team[c * nx + a] == OCCUPIED))
                a, c = int((x0 + dx * (r + INTO + cell)) / cell), int((y0 + dy * (r + INTO + cell)) / cell)
                if (not again and 0 <= a < nx and 0 <= c < ny
                        and (m[c * nx + a] == OCCUPIED or team[c * nx + a] == OCCUPIED)):
                    # A wall on the map just behind the hit. How far behind
                    # says which it is: a whole cell, and this is another
                    # face. Less, and it is the same face, seen from a
                    # little out of place.
                    if a != i and (c == j or abs(dx) >= abs(dy)):
                        gap = ((a if dx > 0 else a + 1) * cell - x0) / dx - r
                    else:
                        gap = ((c if dy > 0 else c + 1) * cell - y0) / dy - r
                    again = gap < FACE_APART
                if not again and team[j * nx + i] != OCCUPIED:
                    m[j * nx + i] = OCCUPIED
                    (self._kept[floor] if quiet else unsent).add(j * nx + i)
                    self.own_pts[floor][j * nx + i] = (x0 + dx * r, y0 + dy * r)

    def _share_map(self, now):
        """Propose the cells the team map does not have yet, a patch a
        period, the floor with the most to say first."""
        st = self.state
        if now >= self._next_recheck:
            # A patch can be lost on the way. Offer again whatever this
            # drone knows and the team map still does not.
            self._next_recheck = now + MAP_RECHECK
            for f, m in self.own_map.items():
                team = st.map[f]
                kept = self._kept[f]
                self._unsent[f].update(c for c in range(len(m)) if m[c] > team[c] and c not in kept)
        if now < self._next_patch or not self._unsent:
            return
        floor = max(self._unsent, key=lambda f: len(self._unsent[f]))
        if not self._unsent[floor]:
            return
        self._next_patch = now + MAP_PERIOD
        m, team, unsent = self.own_map[floor], st.map[floor], self._unsent[floor]
        lists = {FREE: [], OCCUPIED: []}
        for c in sorted(unsent):
            if m[c] <= team[c]:
                unsent.discard(c)              # the team has it from someone else
                continue
            runs = lists[m[c]]
            if runs and runs[-2] + runs[-1] == c:
                runs[-1] += 1
            elif len(runs) < 2 * MAP_SEND_RUNS:
                runs += [c, 1]
            else:
                continue                       # no room, it goes in the next patch
            unsent.discard(c)
        if lists[FREE] or lists[OCCUPIED]:
            self.propose({"op": "map_patch", "floor": floor,
                          "free": lists[FREE], "occ": lists[OCCUPIED]})

    def _known(self, floor, keep_out=True):
        """A route planner over what is known of a floor: this drone's own
        map and the team's. A searcher keeps out of the exit stair, which is
        the mapper's to fly, so the stair doors are closed to it."""
        st = self.state
        cells = bytes(map(max, self.own_map[floor], st.map[floor]))
        avoid = self._avoid[floor]
        for c in [c for c, until in avoid.items() if until < self._now]:
            del avoid[c]                   # a place it kept off for a while: the map has had time to show why
        closed = set(avoid)
        if keep_out:
            doors = list(self.doors[floor].values())
            if floor in st.exit_seen:
                doors.append(st.exit_seen[floor])
            nx, c, reach = st.map_nx, self.map_cell, 0.7
            for d in doors:
                # A patch just inside the door, wide enough to shut it.
                cx, cy = d["x"] + 0.5 * d["ix"], d["y"] + 0.5 * d["iy"]
                for j in range(int((cy - reach) / c), int((cy + reach) / c) + 1):
                    for i in range(int((cx - reach) / c), int((cx + reach) / c) + 1):
                        if (0 <= i < nx and 0 <= j < st.map_ny
                                and math.hypot((i + 0.5) * c - cx, (j + 0.5) * c - cy) <= reach):
                            closed.add(j * nx + i)
        return self._chart(floor, cells, closed)

    # ---- deciding ----
    def think(self, now, dt, sense):
        st, b = self.state, self.body
        self._now = now
        self._report(now, sense)
        self._lie(now)
        felt = sense.get("body")
        self._felt = tuple(felt) if felt else None
        if self.floor is not None and not self._passing_wall(b.x, b.y, b.z):
            # The way it has flown on this floor. Where it comes back to a
            # place it has been, the loop is dropped: what is kept is one
            # way out, not everywhere it went.
            tr = self._trail
            if not tr or math.hypot(b.x - tr[-1][0], b.y - tr[-1][1]) >= TRAIL_STEP:
                for k in range(len(tr) - 3):
                    if math.hypot(b.x - tr[k][0], b.y - tr[k][1]) < TRAIL_STEP:
                        del tr[k + 1:]
                        break
                tr.append((b.x, b.y))
        if self.me in st.distrusted or self.me in st.unhealthy:
            # Out of the search, but still in the air: it goes on giving
            # way to the others for as long as it is flying.
            self.status = "distrusted" if self.me in st.distrusted else "unhealthy"
            self._keep_apart(now, dt)
            return
        self._keep_apart(now, dt)
        if sense.get("scan"):
            scan = sense["scan"]
            # How far it has flown since it last knew where it was: by a
            # satellite fix, or by a sweep that sat well on the map. It
            # draws on the map only while that is not far, so a drone that
            # has lost its place does not put walls where there are none.
            at = (scan["x"] - b.ax, scan["y"] - b.ay)
            self._unsure += math.hypot(at[0] - self._swept_at[0], at[1] - self._swept_at[1])
            self._swept_at = at
            if sense.get("fix") is not None or self._locate(scan):
                self._unsure = 0.0
            if scan["floor"] is not None and self._thick is None and self._unsure <= 2.5:
                self._measure_wall(scan)
            # Flying the stairwell up and down, keeping watch, its sweeps
            # catch floors and treads from between two levels. It draws
            # only from a landing, where it stops level.
            watching = self.mode == "map" and self._stage == "watch" and not self.body.idle
            if not watching and (scan["floor"] is None or st.open_sectors() or not st.building.floors):
                self._see(scan, share=self._unsure <= SURE_REACH,
                          firm=sense.get("fix") is not None or self._sat >= FIRM_FIT)
            # With every sector searched the map is finished, and a drone
            # keeping watch draws nothing more on it. Each sweep it added
            # would be a few centimetres out, and hours of those thicken the
            # walls until doors close and no drone can tell where it is.
            if not self._route_clear(scan):
                self.body.stop()               # a wall has shown up in its way: plan again
                self._goal = None
                self._next_plan = 0.0
        for fan in sense.get("fans", ()):
            self._see_fan(fan)
        if self._in_the_way():
            self._stopped()
        elif self._retry_at is not None and now >= self._retry_at:
            self._retry_at = None
            if b.idle and self._again is not None and self.floor is None:
                self._again()
                if self._in_the_way():
                    b.stop()
                    self._retry_at = now + 3.0
        self._spot(now, sense)
        if not st.building.floors or self._surveying():
            self._survey(now)
            return
        self._report_exit(now, sense)
        self._share_map(now)
        if self.mode == "search" and st.exit_mapper() == self.me:
            self.mode = "map"              # the mapper is gone and the role is mine
            self._stage = None
        if self.mode == "map" and self._stage == "leave" and self.floor is None:
            return                         # out of the building and on its way to the pad
        if self.mode == "map":
            self._map(now)
        else:
            self._search(now, dt)

    # ---- the survey of the outside ----
    def _survey(self, now):
        """Find out what the building is like from outside. Claim one pass
        of a side of the outline, one height, fly along it with the range
        sensor on its side, and report the openings it saw in its band of
        the wall and the floor heights seen through them. Several drones
        fly one side at once, each at its own height. The fold makes the
        floors of the four sides' reports."""
        st, b, p = self.state, self.body, self.plan
        if self.mode == "map":
            self.status = "standing by for the survey"
            return
        sv = self._sv
        if sv is None:
            mine = next((k for k, a in st.facade_claims.items() if a == self.me), None)
            if mine is None:
                pick = self._my_side(self._passes_open())
                if pick is None:
                    self.status = "waiting for the survey"
                    return
                side, k = pick
                rec = {"op": "facade_claim", "side": side, **({"pass": k} if k else {})}
                self.ask(("side", side, k), rec, now, 1.5)
                self.status = f"claim side {side}" + (f", pass {k + 1}" if k else "")
                return
            k = int(mine[1:] or 0)
            self._sv = {"side": mine[0], "pass": k, "grid": {}, "hits": {}, "top": 0.0,
                        "h": SURVEY_FIRST + k * SURVEY_RISE, "record": None, "ends": None}
            self._survey_start()
            return
        key = facade_key(sv["side"], sv["pass"])
        if sv["side"] in st.facades or (sv["record"] is not None and key in st.facade_parts):
            if sv["record"] is None:
                b.stop()                   # the side is in without this pass: it is not needed
                self.look = None
            self._sv = None
            self.status = "waiting for the survey"
        elif key not in st.facade_claims and key not in st.facade_parts:
            b.stop()                       # its claim is gone: the fold gave it back
            self.look = None
            self._sv = None
        elif sv["record"] is not None:
            self.ask(("facade", key), sv["record"], now)

    def _surveying(self):
        """True while this drone still has the outside to fly. The floors
        come in with the first side that shows the ground floor, and the
        rest of the outside is still to be flown then. The drones flying it
        finish their passes, and take the next ones while the split has a
        pass for them. A drone with none goes in."""
        st = self.state
        if all(s_ in st.facades for s_ in SIDES):
            return False
        if self._sv is not None or self.me in st.facade_claims.values():
            return True
        if not EARLY_IN:
            return True
        if self.floor is not None or st.floor_of.get(self.me) or self.mode == "map":
            return False
        return self._my_side(self._passes_open()) is not None

    def _passes_open(self):
        """The pass of each side that is next to be claimed. A pass above
        the first is open once the one under it is held, but before anyone
        has seen wall that high only a couple of passes are flown ahead."""
        st, out = self.state, []
        high = max([f["top"] for f in st.facades.values()]
                   + [f["top"] for f in st.facade_parts.values()] + [0.0])
        for side in SIDES:
            if side in st.facades:
                continue
            for k in range(8):
                key, under = facade_key(side, k), facade_key(side, k - 1)
                if key in st.facade_claims or key in st.facade_parts:
                    continue
                part = st.facade_parts.get(under)
                if k == 0 or (part is not None and part["more"]):
                    out.append((side, k))
                elif under in st.facade_claims and (
                        k <= SURVEY_AHEAD or high > SURVEY_FIRST + (k - 1) * SURVEY_RISE + SURVEY_HALF):
                    out.append((side, k))
                break
        return out

    def _my_side(self, left):
        """The pass it flies, out of those open. Every free drone works out
        the same split, from what all of them know: where each of them is,
        how fast its airframe flies and climbs, and how far round the
        building each side is. The split is the one that has the last pass
        done soonest, so the side furthest round goes to a fast drone, not
        to whichever asked first.

        A drone's first pass is in its vendor's band: vendor A's drones fly
        the lowest pass, at the height of the first floor, where the door
        out is, and vendor B's fly the passes above it, from the second
        floor up. After its first pass a drone flies any pass. A band with
        no drone of its vendor left to fly it is open to all. A drone left
        out of the split stays where it is until a pass opens for it."""
        st, p = self.state, self.plan
        if not left:
            return None
        holds = {a: k for k, a in st.facade_claims.items()}
        free = []                          # (drone, when it is free, where it is then)
        for i, (a, _, role, cls) in enumerate(FLEET):
            if cls is not DroneBrain or a in st.unhealthy or a in st.distrusted or a in st.grounded:
                continue
            if EARLY_IN and st.floor_of.get(a) and a not in holds:
                continue                   # gone in: the outside is for the others
            if a == self.me:
                at = (self.body.x, self.body.y, self.body.z)
            elif a in st.tracks and st.tracks[a][2] > 0.4:
                at = tuple(st.tracks[a][:3])
            else:
                at = (*p.staging_point(i)[:2], 0.0)
            ready = 0.0
            if a in holds:
                if a == self.me:
                    return None
                # Flying a pass: it counts as free where and when that pass ends.
                ready, at = self._pass_left(a, holds[a], at)
            free.append((a, ready, at))
        shut = {s_ for s_, f in st.facades.items() if f["top"] <= 0.0}
        flown = ({f["by"] for f in st.facade_parts.values()} | {f["by"] for f in st.facades.values()}
                 | set(holds))
        vendor = {a: v for a, v, _, _ in FLEET}
        able = {vendor[a] for a, _, _ in free if a not in flown}
        band = lambda unit: "A" if unit[1] == 0 else "B"      # noqa: E731

        def fits(a, unit):
            return a in flown or vendor[a] == band(unit) or band(unit) not in able

        def cost(ready, at, a, unit):
            side, k = unit
            most, climb = AIRFRAME.get(a[0], AIRFRAME["a"])[:2]
            d = self._way_to(side, at[:2], shut)[0]
            s0, s1, _ = p.side(side)
            up = abs(SURVEY_FIRST + k * SURVEY_RISE - at[2])
            return ready + d / min(OUTSIDE_SPEED, most) + up / climb + math.dist(s0, s1) / min(SURVEY_SPEED, most)
        costs = {(a, u): cost(ready, at, a, u) for a, ready, at in free for u in left if fits(a, u)}
        best = [None]

        def place(i, used, pick):
            if i == len(left):
                if not pick:
                    return
                # The most passes flown at once. Then the last pass done
                # soonest. Then, of splits that are as quick, the one that
                # puts the most idle drones to work.
                score = (-len(pick), max(costs[q] for q in pick), -sum(1 for a, _ in pick if a not in holds),
                         sum(costs[q] for q in pick), tuple(a for a, _ in pick))
                if best[0] is None or score < best[0][0]:
                    best[0] = (score, list(pick))
                return
            place(i + 1, used, pick)
            for a, _, _ in free:
                if a not in used and (a, left[i]) in costs:
                    place(i + 1, used | {a}, pick + [(a, left[i])])
        place(0, frozenset(), [])
        if best[0] is None:
            return None
        return next((u for a, u in best[0][1] if a == self.me), None)

    def _pass_left(self, a, key, at):
        """How long drone a has left of the pass it holds, by its track, and
        where it will be when it is done: the far end of that side."""
        t, p = self.state.tracks.get(a), self.plan
        side, k = key[0], int(key[1:] or 0)
        most = AIRFRAME.get(a[0], AIRFRAME["a"])[0]
        s0, s1, _ = p.side(side, RING)
        h = SURVEY_FIRST + k * SURVEY_RISE
        if t is None or t[2] <= 0.4:
            far = max((s0, s1), key=lambda e: math.dist(e, at[:2]))
            return self._way_to(side, at[:2])[0] / min(OUTSIDE_SPEED, most) + math.dist(s0, s1) / min(
                SURVEY_SPEED, most), (*far, h)
        goal = (t[6], t[7])
        on = abs(t[2] - h) < 0.5 and min(math.dist(goal, s0), math.dist(goal, s1)) < 0.5 and (
            p.side_of(t[0], t[1]) == side)
        if on:
            return math.dist(t[:2], goal) / min(SURVEY_SPEED, most), (*goal, h)
        far = max((s0, s1), key=lambda e: math.dist(e, t[:2]))
        return (self._way_to(side, t[:2])[0] / min(OUTSIDE_SPEED, most)
                + math.dist(s0, s1) / min(SURVEY_SPEED, most)), (*far, h)

    def _way_to(self, side, at=None, shut=None):
        """How far it is round the building to the nearer end of a side,
        and that end and the other one, from where it is or from `at`."""
        b, p, st = self.body, self.plan, self.state
        at = (b.x, b.y) if at is None else at
        if shut is None:
            shut = self._shut | {s_ for s_, f in st.facades.items() if f["top"] <= 0.0}
        a, e, _ = p.side(side, RING)
        # A side that cannot be flown has something standing against it.
        # The ends of the sides next to it keep clear of that.
        i = SIDES.index(side)
        u = ((e[0] - a[0]) / math.dist(a, e), (e[1] - a[1]) / math.dist(a, e))
        if SIDES[i - 1] in shut:
            a = (a[0] + u[0] * END_CLEAR, a[1] + u[1] * END_CLEAR)
        if SIDES[(i + 1) % 4] in shut:
            e = (e[0] - u[0] * END_CLEAR, e[1] - u[1] * END_CLEAR)
        best = None
        for start, end in ((a, e), (e, a)):
            pts = [at] + p.around(at, start, shut=shut)
            d = sum(math.hypot(q[0] - o[0], q[1] - o[1]) for o, q in zip(pts, pts[1:]))
            if best is None or d < best[0]:
                best = (d, start, end)
        return best

    def _survey_start(self):
        """Go to one end of its side at the height of its pass. The nearer
        end, unless another drone is there or making for it. And it climbs
        or comes down to that height where it is, unless another drone is
        making for where it is: then it flies there level and changes height
        at the end."""
        sv, b, st = self._sv, self.body, self.state
        _, start, end = self._way_to(sv["side"])

        def taken(q):
            return any(math.dist(q, t[:2]) < START_CLEAR or math.dist(q, t[6:8]) < START_CLEAR
                       for a, t in st.tracks.items() if a != self.me and a not in st.unhealthy and t[2] > 0.4)
        if taken(start) and not taken(end):
            start, end = end, start
        sv["ends"] = [start, end]
        self.look = None
        tag = (*start, sv["h"], OUTSIDE_SPEED, ("sv", "start"))
        if taken((b.x, b.y)):
            z = b.z - b.lift
            b.go(self._outside_to(start, z) + [(*start, z, OUTSIDE_SPEED), tag])
        else:
            b.go(self._outside_to(start, sv["h"]) + [tag])
        self.status = f"to side {sv['side']}" + (f", pass {sv['pass'] + 1}" if sv["pass"] else "")
        self._again = self._survey_start

    def _survey_leg(self, at):
        """At one end of a pass along its side: fly the pass, go up for the
        next one, or work out what it saw."""
        sv, b, p = self._sv, self.body, self.plan
        if sv is None or sv["record"] is not None:
            return
        if at == "start":
            self.look = p.side(sv["side"])[2]
            end = sv["ends"][1]
            b.go([(*end, sv["h"], SURVEY_SPEED, ("sv", "end"))])
            self.status = f"surveying side {sv['side']} at {sv['h']:.1f} m"
            return
        # Done with its pass. Whether there is wall above its band is for
        # the pass over it, which another drone may be flying already.
        self.look = None
        sv["record"] = {"op": "facade", "side": sv["side"], "top": round(sv["top"], 2),
                        "more": sv["h"] + SURVEY_HALF < sv["top"], "openings": self._openings(),
                        **({"pass": sv["pass"]} if sv["pass"] else {})}

    def _stopped(self):
        """Something is in the way of the leg it is flying outside."""
        sv, b, p = self._sv, self.body, self.plan
        tag = b.path[0][4]
        if tag == ("sv", "end"):
            # As far along the side as it can go, at this height or any other.
            sv["ends"][1] = (b.x, b.y)
            b.stop()
            self._survey_leg("end")
            return
        side = self._ring_side()
        if sv is not None and sv["record"] is None and side == sv["side"]:
            a, e, _ = p.side(side)
            along = ((b.x - a[0]) * (e[0] - a[0]) + (b.y - a[1]) * (e[1] - a[1])) / (
                (e[0] - a[0]) ** 2 + (e[1] - a[1]) ** 2)
            b.stop()
            if 0.0 <= along <= 1.0:
                self._survey_leg("start")    # on the side already: survey from here
            else:
                # It cannot get onto the side at all. Something stands
                # against it, so it has no way in to find.
                self.look = None
                sv["record"] = {"op": "facade", "side": side, "top": 0.0, "openings": [],
                                **({"pass": sv["pass"]} if sv["pass"] else {})}
            return
        self._shut.add(side)
        b.stop()
        if self._again is not None:
            self._again()
            if self._in_the_way():
                # The new way is no better. Stay here and look again in a
                # while: it does not edge forward into what stopped it.
                b.stop()
                self._retry_at = self._now + 3.0

    def _see_fan(self, fan):
        """Fold one upright fan of the range sensor into the picture of the
        side it is surveying: a grid on the outside face, each cell wall or
        open by the ray that crossed it most squarely."""
        sv, p = self._sv, self.plan
        if sv is None or sv["record"] is not None:
            return
        a, e, look = p.side(sv["side"])
        length = math.hypot(e[0] - a[0], e[1] - a[1])
        x, y, z = fan["x"], fan["y"], fan["z"]
        if abs(z - sv["h"]) > PASS_OFF:
            return                                              # off its pass height: not what the pass sees
        off = (a[0] - x) * look[0] + (a[1] - y) * look[1]       # how far off the face it is
        along = ((x - a[0]) * (e[0] - a[0]) + (y - a[1]) * (e[1] - a[1])) / length
        if off < 0.5 or not -0.05 <= along <= length + 0.05:
            return
        ia, grid, hits = int(along / FACADE_CELL), sv["grid"], sv["hits"]
        for k, r in enumerate(fan["r"]):
            deg = fan["low"] + k
            c, s_ = math.cos(math.radians(deg)), math.sin(math.radians(deg))
            zc = z + off * s_ / c                               # where the ray crosses the face
            depth = abs(r) * c
            if zc < 0.05 or (r > 0 and depth < off - 0.3):
                continue                                        # the ground, short of the wall
            low = r > 0 and z + r * s_ < 0.08 and depth > off + 0.05     # the ground, past the face
            wall = r > 0 and depth <= off + WALL_DEPTH and not low
            if not wall and not low and depth < off + OPEN_DEPTH:
                continue                                        # ran out of range at the face
            if wall:
                sv["top"] = max(sv["top"], zc)
            if zc > sv["h"] + SURVEY_BAND or (sv["pass"] and zc < sv["h"] - SURVEY_BAND):
                continue                                        # the band of another pass
            cell = (ia, int(zc / FACADE_CELL))
            if cell not in grid or abs(deg) < grid[cell][0]:
                grid[cell] = (abs(deg), wall)
            if not wall and r > 0:
                hits.setdefault(cell, []).append(round((z + r * s_) * 20) / 20)

    def _openings(self):
        """The openings in the side it surveyed, as the fold wants them:
        each patch of open cells with wall over it that is big enough, and
        the floor height most of the rays through it came down on."""
        sv, p = self._sv, self.plan
        a, e, look = p.side(sv["side"])
        length = math.hypot(e[0] - a[0], e[1] - a[1])
        ux, uy = (e[0] - a[0]) / length, (e[1] - a[1]) / length
        top = sv["top"]
        left = {c for c, (_, wall) in sv["grid"].items() if not wall and c[1] * FACADE_CELL < top}
        out = []
        while left:
            patch, stack = set(), [left.pop()]
            while stack:
                i, j = stack.pop()
                patch.add((i, j))
                # Two columns either way: a fan can miss a column of cells.
                for n in ((i + 1, j), (i - 1, j), (i + 2, j), (i - 2, j), (i, j + 1), (i, j - 1)):
                    if n in left:
                        left.discard(n)
                        stack.append(n)
            i0, i1 = min(c[0] for c in patch), max(c[0] for c in patch)
            j0, j1 = min(c[1] for c in patch), max(c[1] for c in patch)
            wide, high = (i1 - i0 + 1) * FACADE_CELL, (j1 - j0 + 1) * FACADE_CELL
            if (wide < OPENING_LEAST or high < OPENING_LEAST or (j1 + 1) * FACADE_CELL > top - 0.3
                    or len(patch) < 0.5 * (i1 - i0 + 1) * (j1 - j0 + 1)):
                continue           # a gap between rays, or a recess open to the sky
            if ((j1 + 1) * FACADE_CELL > sv["h"] + SURVEY_BAND - 0.2
                    or (sv["pass"] and j0 * FACADE_CELL < sv["h"] - SURVEY_BAND + 0.2)):
                continue           # it runs on out of its band: the passes over and under it say what it is
            foot = j0 * FACADE_CELL
            seen = Counter(z for c in patch for z in sv["hits"].get(c, ()) if z <= foot + 0.05)
            floor = None
            if seen:
                z, n = max(seen.items(), key=lambda kv: (kv[1], -kv[0]))
                if n >= 3:
                    floor = z + 0.0
            mid = (i0 + i1 + 1) / 2 * FACADE_CELL
            out.append([round(a[0] + ux * mid, 2), round(a[1] + uy * mid, 2), 0.0 - look[0], 0.0 - look[1],
                        round(foot, 2), round((j1 + 1) * FACADE_CELL, 2), round(wide, 2), floor])
        return sorted(out, key=lambda o: o[:7])[:32]

    # ---- searcher ----
    def _candidates(self, floor):
        return [s for s in self.state.claimable_sectors(floor) if s not in self.hot_seen]

    def _pick_floor(self, work_only=False):
        """The floor with the most open work per drone already there. With
        no work left anywhere and people still to bring out, the floor to
        keep watch on: the one with the fewest drones on it."""
        st, best = self.state, None
        searchers = sorted(a for a, r in st.roster.items()
                           if r["kind"] == "drone" and r["role"] == "searcher")
        floors = [f for f in self.plan.floors if self.plan.gates(f)]     # those it can fly onto
        if not floors:
            return None
        if self.goal_floor is None and self.me in searchers:
            # First allocation: deal the searchers round the floors by id.
            return floors[searchers.index(self.me) % len(floors)]
        route = self._route_work()
        for f in floors:
            n = len(self._candidates(f))
            if not n:
                continue
            # A sector on a robot's way to a victim counts for more than
            # any other: until it is searched the robot cannot set out.
            n += ROUTE_FIRST * route.get(f, 0)
            # The drones on that floor or bound for it, by what they say of
            # themselves. There is height under a ceiling for two drones to
            # pass a third, and no more, so a floor with two searchers on
            # it is full.
            crowd = 1 + self._on_floor(f)
            if crowd > FLOOR_MOST and f != self.floor:
                continue
            score = (n / crowd, -f)
            if best is None or score > best[0]:
                best = (score, f)
        if best is not None or work_only or not self._watching():
            return best[1] if best else None
        # Nothing left to search. The fire does not wait for the rescue, so
        # the searchers go on flying the floors until everyone is out.
        watch = [(self._on_floor(f), abs(f - (self.goal_floor or f)), f) for f in floors
                 if f == self.floor or 1 + self._on_floor(f) <= FLOOR_MOST]
        return min(watch)[2] if watch else None

    def _priority(self):
        """The sectors to search first: those a robot will walk through to
        reach a waiting victim. That is the shortest walk from the floor's
        stair door to the victim through all the ground not known to be
        wall, as the team map stands, with a robot's room round it and the
        hot sectors closed. Where the map leads nowhere yet, the fold's path
        over the sector grid stands in for it."""
        st, p = self.state, self.plan
        if not WAY_FROM_MAP:
            return st.priority_sectors()
        if self._now - self._prio[0] < PRIORITY_EVERY:
            return self._prio[1]
        out = set()
        for v in st.victims:
            if v["status"] not in ("reported", "confirmed", "assigned"):
                continue
            path = st._sector_path(v)
            if path is None:
                continue                       # nobody has seen that floor's exit yet
            way = self._robot_way(v)
            out.update(s_ for s_ in (way if way is not None else path) if st._open(s_))
        self._prio = (self._now, sorted(out))
        return self._prio[1]

    def _robot_way(self, v):
        """The sectors on the shortest walk a robot could make from a
        victim's floor's stair door to the victim, through ground the team
        has seen free or not seen at all, or None."""
        st, p = self.state, self.plan
        floor = v["floor"]
        e = st.exit_seen.get(floor)
        if e is None or floor not in st.map:
            return None
        hot = {s_ for s_ in st.hot | self.hot_seen if int(s_[1:s_.index("-")]) == floor}
        size = p.sector_size / MAP_SUB
        cells = bytes(st.map[floor]).replace(b"\x00", b"\x01")
        chart = Chart(cells, st.map_nx, st.map_ny, size, clear=CLEAR,
                      extent=(math.ceil(p.width / size - 1e-6), math.ceil(p.depth / size - 1e-6)))
        nx = chart.nx
        allowed = None
        if hot:
            def allowed(c):
                return p.sector_of(floor, *chart.centre(c)) not in hot
        goal = chart.start(v["x"], v["y"], reach=12)
        if goal is None:
            return None
        _, came, found = chart.spread(e["x"] - 0.9 * e["ix"], e["y"] - 0.9 * e["iy"],
                                      allowed=allowed, stop=lambda c: c == goal)
        if found is None:
            return None
        way = {p.sector_of(floor, *chart.centre(c)) for c in self._cells_back(came, found)}
        way.add(v["sector"])
        return sorted(way)

    @staticmethod
    def _cells_back(came, c):
        out = []
        while c is not None:
            out.append(c)
            c = came[c]
        return out

    def _route_work(self):
        """Per floor, how many sectors on a robot's way to a victim nobody
        holds yet."""
        st, out = self.state, {}
        for s_ in self._priority():
            if s_ not in st.sector_claims and s_ not in self.hot_seen:
                f = int(s_[1:s_.index("-")])
                out[f] = out.get(f, 0) + 1
        return out

    def _route_elsewhere(self, floor):
        """A floor other than this one with sectors on a robot's way to a
        victim and room for one more drone, when this floor has none: the
        floor to go to. Else None."""
        st = self.state
        route = self._route_work()
        if not ROUTE_MOVE or route.get(floor):
            return None
        # The drones that could go: searchers on a floor with no such work.
        # Each drone ranks them the same way, by what the log says, so only
        # as many go as there is room for, nearest floor first.
        free = sorted((g, a) for a, g in st.floor_of.items()
                      if g and not route.get(g) and a not in st.unhealthy and a not in st.distrusted
                      and a != st.exit_mapper() and st.roster.get(a, {}).get("kind") == "drone")
        best = None
        for f, n in sorted(route.items()):
            room = FLOOR_MOST - self._on_floor(f) - (1 if self.floor == f else 0)
            if f == floor or room <= 0:
                continue
            go = sorted(free, key=lambda ga: (abs(ga[0] - f), ga[1]))[:room]
            if (floor, self.me) in go and (best is None or n > best[0]):
                best = (n, f)
        return best[1] if best else None

    def _watching(self):
        """True from the end of the search until the last victim is out."""
        st = self.state
        return bool(st.building.floors) and st.phase != "done"

    def _patrol(self, now, floor, chart, heat):
        """Fly to the part of this floor it has been away from longest. It
        reports what it finds there as it always does: heat closes a
        sector to the robots, and a person nobody saw is a new find."""
        st, b = self.state, self.body
        nx = chart.nx
        hot = self.hot_seen | st.hot
        cost, came, _ = chart.spread(b.x, b.y, penalty=heat)
        best = {}
        for c, k in cost.items():
            if chart.near[c]:
                continue                       # a place with room round it, not a doorway
            s_ = f"F{floor}-{chr(65 + (c % nx) // MAP_SUB)}{(c // nx) // MAP_SUB + 1}"
            if s_ in hot:
                continue
            x, y = chart.centre(c)
            _, col, row = st.building.parse(s_)
            size = self.plan.sector_size
            mid = math.hypot(x - (col + 0.5) * size, y - (row + 0.5) * size)
            if s_ not in best or mid < best[s_][0]:
                best[s_] = (mid, c)
        here = self.plan.sector_of(floor, b.x, b.y)
        self._patrol_at[here] = now
        if not best:
            self.status = "keeping watch"
            return
        # The one it was in longest ago, and of those never visited, a
        # different one for each drone.
        order = sorted(best)
        turn = sum(ord(ch) for ch in self.me)
        pick = min(order, key=lambda s_: (self._patrol_at.get(s_, -1.0), (order.index(s_) - turn) % len(order)))
        self._patrol_at[pick] = now
        self._head(chart, came, best[pick][1], f"keeping watch, {pick}")

    def _on_floor(self, floor):
        """How many other drones are on a floor, or making for it."""
        st, p = self.state, self.plan
        z0 = p.floor_z[floor]
        level = lambda z: z0 <= z < z0 + (p.storey or 3.0) - 0.3
        # Not the exit mapper: it keeps to the stair well, out of the floor's air.
        return sum(1 for a, t in st.tracks.items() if a != self.me and a not in st.unhealthy
                   and a != st.exit_mapper()
                   and ((p.inside(t[0], t[1]) and level(t[2])) or (p.inside(t[6], t[7]) and level(t[8]))))

    def _head(self, chart, came, goal, status):
        self.body.go(self._fly(chart.route(came, goal), self.plan.floor_z[self.floor] + self.level))
        self._goal = goal
        self.status = status

    def _search(self, now, dt):
        st, b, p = self.state, self.body, self.plan
        if self.floor is None:
            if not b.idle:
                return                     # on its way somewhere
            f = self._pick_floor()
            if f is None:
                # Nothing to do, or every floor with work on it is full.
                # The pad is the place to wait: off it, a hovering drone is
                # in somebody's way.
                if b.z > 0.5 and now >= self._next_plan:
                    self._go_home()
                self.status = "home"
                return
            if now < self._next_plan:
                return
            self._next_plan = now + REPLAN
            self._enter(f)
            self.ask(("transit", f), {"op": "floor_transit", "from": st.floor_of.get(self.me, 0),
                                      "to": f, "via": "gate"}, now)
            return
        floor = self.floor
        if st.floor_of.get(self.me) != floor:
            self.ask(("transit", floor), {"op": "floor_transit", "from": 0,
                                          "to": floor, "via": "gate"}, now)
        mine = st.my_sector(self.me)
        if mine is not None and (int(mine[1]) != floor or mine in self.hot_seen):
            b.stop()
            self.ask(("release", mine), {"op": "sector_release", "sector": mine,
                                         "reason": "heat" if mine in self.hot_seen else "moved"}, now)
            return
        if self.status == "leaving":
            if not b.idle:
                return
            self.status = "planning"           # stopped short of the gate: find the way again
        # Look again when it gets where it was going or its sector changes,
        # and every so often besides.
        fresh = (b.idle and self._goal is not None) or mine != self._had
        if not fresh and now < self._next_plan:
            return
        self._next_plan = now + (REPLAN if not b.idle else 1.5)
        self._had = mine
        chart = self._known(floor)
        heat = self._heat_penalty(floor, chart)
        if self._goal is not None and b.idle and b.near(*chart.centre(self._goal), 0.15):
            # Stood on this edge and it is an edge still: nothing more can
            # be seen from here, so it is not worth coming back to.
            self._dud[floor].add(self._goal)
        self._goal = None
        nx, dud = chart.nx, self._dud[floor]

        def sector(c):
            return f"F{floor}-{chr(65 + (c % nx) // MAP_SUB)}{(c // nx) // MAP_SUB + 1}"
        if mine is not None:
            # The nearest part of my sector I can get to and have not seen
            # myself.
            own = self.own_map[floor]
            cost, came, edge = chart.spread(
                b.x, b.y, penalty=heat,
                stop=lambda c: c not in dud and sector(c) == mine and chart.edge(c, own))
            if edge is not None:
                self._head(chart, came, edge, f"exploring {mine}")
            elif any(sector(c) == mine for c in cost):
                _, col, row = st.building.parse(mine)
                free = sum(chart.m[j * nx + col * MAP_SUB:j * nx + (col + 1) * MAP_SUB].count(FREE)
                           for j in range(row * MAP_SUB, (row + 1) * MAP_SUB))
                self.ask(("searched", mine), {"op": "sector_searched", "sector": mine,
                                              "free_frac": round(free / (MAP_SUB * MAP_SUB), 2),
                                              "map_digest": ""}, now)
            else:
                self.ask(("solid", mine), {"op": "sector_solid", "sector": mine}, now)
            return
        # No sector. Go for the nearest edge of the known map, in a sector
        # nobody else holds: the sectors between the exit door and a
        # waiting victim first.
        hot = self.hot_seen | st.hot
        first = {s_ for s_ in self._priority() if int(s_[1:s_.index("-")]) == floor} - hot
        if not first and b.idle and self._route_elsewhere(floor) is not None:
            # A robot is waiting on another floor for its way to be
            # searched, and nobody here is: that floor is the work.
            self._leave()
            return
        open_ = set(st.open_sectors(floor))
        seen = {"others": False}

        def free_edge(c, only=None):
            if c in dud or not chart.edge(c):
                return False
            s_ = sector(c)
            if s_ in hot or (only is not None and s_ not in only):
                return False
            if st.sector_claims.get(s_) is not None:
                seen["others"] = True
                return False
            return True
        edge = None
        if first:
            cost, came, edge = chart.spread(b.x, b.y, penalty=heat, stop=lambda c: free_edge(c, first))
        if edge is None:
            cost, came, edge = chart.spread(b.x, b.y, penalty=heat, stop=free_edge)
        if edge is not None:
            want = sector(edge)
            if want in open_:
                self.ask(("claim", want), {"op": "sector_claim", "sector": want}, now, 1.5)
                self.status = f"claim {want}"
            else:
                # An edge has opened in a sector already called done.
                self._head(chart, came, edge, f"looking again at {want}")
            return
        if seen["others"] or any(s_ in st.sector_claims for s_ in open_ if s_ not in self.hot_seen):
            self.status = "waiting"        # others are finishing this floor
            return
        spare = sorted(self._candidates(floor))
        if spare:
            # No edge of the map leads into what is left. Take it, and the
            # branch above calls it searched, or solid if nothing reaches it.
            self.ask(("claim", spare[0]), {"op": "sector_claim", "sector": spare[0]}, now, 1.5)
            self.status = f"claim {spare[0]}"
            return
        nxt = self._pick_floor(work_only=True)
        if not b.idle:
            return
        if nxt is not None and nxt != floor:
            self._leave()                      # work on another floor
        elif self._watching():
            self._patrol(now, floor, chart, heat)
        else:
            self._leave(then="home")

    def _heat_penalty(self, floor, chart):
        """A cost per cell that makes the sectors known to be hot dear, so a
        drone flies round them when it can and still gets out of one when
        it must."""
        hot = {s for s in self.hot_seen | self.state.hot if int(s[1]) == floor}
        if not hot:
            return None
        cost = [0.0] * len(chart.m)
        nx = chart.nx
        for s in hot:
            _, col, row = self.state.building.parse(s)
            for j in range(row * MAP_SUB, (row + 1) * MAP_SUB):
                for i in range(col * MAP_SUB, (col + 1) * MAP_SUB):
                    cost[j * nx + i] = 20.0
        return cost

    # ---- exit mapper ----
    def _well(self):
        """The open well between the flights it has seen, as (x, y)."""
        rects = sorted({tuple(s["rect"]) for s in self.flights.values()})
        if len(rects) < 2:
            return None
        west, east = rects[0], rects[-1]
        if east[0] - west[2] < 0.5:
            return None
        return ((west[2] + east[0]) / 2, (west[1] + west[3] + east[1] + east[3]) / 4)

    def _patrol_stair(self, now, well, ground):
        """Keep watch on the exit stair while the mission goes on: fly the
        open well between the flights from the top to the ground and back,
        and stop a few seconds level with each floor's landing. Every flight
        and every stair door passes in front of its camera again, so what it
        says of them stays what is there now. In the well it is clear of
        the treads the robots walk."""
        p = self.plan
        z = self.body.z - self.body.lift
        top = max(s["z1"] for s in self.flights.values()) + FLY_HEIGHT
        stops = sorted({round(p.floor_z[f] + FLY_HEIGHT, 2) for f in p.floors
                        if ground - 0.05 <= p.floor_z[f] + FLY_HEIGHT <= top + 0.05} | {round(top, 2)})
        if self._watch_at is None:
            self._watch_at = now               # at a landing: look before going on
        if now - self._watch_at < WATCH_DWELL:
            return
        ahead = [h for h in stops if (h < z - 0.05 if self._watch_down else h > z + 0.05)]
        if not ahead:
            self._watch_down = not self._watch_down
            ahead = [h for h in stops if (h < z - 0.05 if self._watch_down else h > z + 0.05)]
            if not ahead:
                return
        to = max(ahead) if self._watch_down else min(ahead)
        self.status = f"watching the exit stair, going {'down' if self._watch_down else 'up'}"
        self._watch_at = None
        self.body.go([(*well, to, STAIRWELL_SPEED)])

    def _map(self, now):
        """Go into the exit stair and map it from the ground to the top:
        every flight, every floor's stair door, and the door out of the
        building. In by the door out when that is known, the way a drone
        that saw it from outside comes. Otherwise in by a floor, to the
        stair door a drone found there."""
        st, b, p = self.state, self.body, self.plan
        # The height of its route. The body may be off it, getting out of
        # another drone's way, and that is added on top of whatever it is told.
        z = b.z - b.lift
        if st.my_sector(self.me):
            self.ask("drop", {"op": "sector_release", "sector": st.my_sector(self.me),
                              "reason": "mapper"}, now)
        if not b.idle:
            return
        if self._stage is None:
            if st.exit_out is not None:
                if self.floor is None:
                    self._in_by_exit()
                elif not st.exit_seen:
                    self._leave()
                if self.floor is None or not st.exit_seen:
                    return
            if not st.exit_seen:
                self.status = "standing by for an exit"
                return
            f = self.floor if self.floor in st.exit_seen else min(st.exit_seen)
            if f == p.floors[-1] and len(p.floors) > 1 and self.floor is None:
                # From the top landing only one flight shows, and it takes
                # two to find the well between them. A door lower down will
                # be seen soon enough.
                self.status = "standing by for an exit lower down"
                return
            if self.floor is None:
                self._enter(f)
                return
            if self.floor != f:
                self._leave()
                return
            if now < self._next_plan:
                return
            self._next_plan = now + REPLAN
            e = st.exit_seen[f]
            chart = self._known(f, keep_out=False)
            front = chart.start(e["x"] - 0.5 * e["ix"], e["y"] - 0.5 * e["iy"])
            _, came, found = chart.spread(b.x, b.y, stop=lambda c: c == front)
            if found is None:
                self.status = "no way to the exit door yet"
                return
            self.status = "to the exit stair"
            b.go(self._fly(chart.route(came, front), z)
                 + [(e["x"] + 0.9 * e["ix"], e["y"] + 0.9 * e["iy"], z, STAIRWELL_SPEED, ("map", "hall"))])
            return
        well = self._well()
        if well is None:
            self.status = "looking for the stair"
            return
        ground = p.floor_z[p.floors[0]] + FLY_HEIGHT
        if self._stage == "hall":
            self.status = "mapping the exit stair"
            b.go([(well[0], b.y, z, STAIRWELL_SPEED), (*well, z, STAIRWELL_SPEED),
                  (*well, ground, STAIRWELL_SPEED, ("map", "bottom"))])
        elif self._stage == "bottom":
            if st.exit_out is None:
                self.status = "looking for the way out"
                return
            self._stage = "climb"
        elif self._stage == "climb":
            top = max(s["z1"] for s in self.flights.values()) + FLY_HEIGHT
            if z < top - 0.05:
                self.status = "mapping the exit stair"
                b.go([(*well, min(top, z + p.storey / 2), STAIRWELL_SPEED)])
            else:
                self._stage = "watch"
        elif self._stage == "watch":
            self.status = "watching the exit stair"
            if st.phase == "done" and st.victims and st.exit_out is not None:
                # Every sector is searched and every victim is out. Nobody
                # needs the stair watched any more: down the well and out by
                # the door at its foot, and home.
                x, y, ox, oy = st.exit_out
                self.status = "leaving by the exit"
                self._stage = "leave"
                b.go([(*well, ground, STAIRWELL_SPEED),
                      (well[0], y - oy, ground, STAIRWELL_SPEED),
                      (x - ox, y - oy, ground, STAIRWELL_SPEED),
                      (x + 1.6 * ox, y + 1.6 * oy, ground, STAIRWELL_SPEED, ("off", "home"))])
            elif WATCH_STAIR:
                self._patrol_stair(now, well, ground)
        elif self.floor is not None:
            self.status = "leaving by the exit"


class RobotBrain(Brain):
    """A ground robot: takes the victim the fold pairs it with, goes in by
    the exit the mapper verified, and walks only on the map the team has
    built, in sectors the team has agreed are done and not hot.

    It sets off as soon as it has a route, and settles the stair with the
    other robot only where they would meet. It walks to a waiting point by
    the door out and asks for the stair there. The fold gives the stair to
    whoever asks first, except that of two going the same way the one in
    front has it: the other follows it a flight behind and never stops it.
    A robot going the other way waits off
    the stair only while the two would meet head on. Once the one climbing
    is above the one coming down, both go on. A robot with a victim comes
    down before one without goes up. Two robots bound for one floor take
    turns on it."""

    kind = "robot"

    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        self.phase = "idle"
        self.victim = None
        self._at_since = None
        self._next_replan = 0.0
        self._trip = None              # the run on the stair it is making, or about to
        self._ready_at = None          # when it first had a route for this trip
        self._shared = None            # on a floor another robot has: "bay" or "through"
        self._share_plan = (-1e9, None, None)
        self._set_out = (-1e9, None, False)
        self._blocked_since = None
        self._following = False        # stopped behind the other robot, outside
        self._upto_was = None

    # ---- the stair ----
    def _stair_path(self, floor, way):
        """The zones of the stair between the ground and `floor`, in the
        order a robot going `way` meets them, each with the heights it
        spans: the hall, then for every storey its first flight, its half
        landing, its second flight and the landing at its head."""
        p = self.plan
        lo, half = p.floors[0], p.storey / 2
        path = [(f"S{lo}h", p.floor_z[lo], p.floor_z[lo])]
        for k in range(lo, floor):
            z = p.floor_z[k]
            path += [(f"S{k}a", z, z + half), (f"S{k}m", z + half, z + half),
                     (f"S{k}b", z + half, z + p.storey), (f"S{k}t", z + p.storey, z + p.storey)]
        return path if way == "up" else path[::-1]

    def _begin(self, floor, way, now, alone=True):
        """Set out on the stair, to or from `floor`. False while it still
        holds a part of the stair from a run the other way. `alone` is
        False when it goes up to a floor another robot has, to wait there
        clear of that one's way out."""
        st, t = self.state, self._trip
        if (t is not None and t["way"] == way and t["floor"] == floor
                and (t["got"] > 0 or way == "down" or bool(t["floor_zone"]) == alone)):
            return True
        mine = sorted(z for z, a in st.zones.items() if a == self.me and z[0] == "S")
        self._trip = None
        if mine:
            # A record carries TAKE_MOST zones at most, and two takes can
            # hold more than that between them.
            for k in range(0, len(mine), TAKE_MOST):
                part = mine[k:k + TAKE_MOST]
                self.ask(("free", tuple(part)), {"op": "zone_free", "zones": part}, now, 1.5)
            return False
        path = self._stair_path(floor, way)
        lo = self.plan.floors[0]
        self._trip = {
            "way": way, "floor": floor, "got": 0, "path": path,
            # The landing it starts on, then a flight and the landing past
            # it at a time: a robot waits on a landing, never on a flight.
            "parts": [[path[0][0]]] + [[z[0] for z in path[i:i + 2]] for i in range(1, len(path), 2)],
            # Going up it has the floor to itself. Coming down it has it already.
            "floor_zone": [f"F{floor}"] if way == "up" and alone else [],
            "flights": self._flights(lo, floor) if way == "up" else self._flights(floor, lo)}
        return True

    def _advance(self, now):
        """Ask for as much of the stair ahead as is free. True once it
        holds the landing it starts on."""
        st, t = self.state, self._trip
        if t is None:
            return False
        parts = t["parts"]

        def need(i):
            return parts[i] + (t["floor_zone"] if i == 0 else [])

        # A robot going the same way that is in front of this one can take
        # the stair ahead of it, and this one then follows it. Stop short
        # of what it took: a zone ahead of this one, held by a robot going
        # this way. Zones behind it that a follower took are no matter.
        held = [st.zone_rank(z) for z, a in st.zones.items() if a == self.me and z[0] == "S"]
        if held:
            here = max(held) if t["way"] == "down" else min(held)
            for i in range(t["got"]):
                if any(a not in (None, self.me) and st.zone_way.get(a) == t["way"] and z[0] == "S"
                       and (st.zone_rank(z) < here if t["way"] == "down" else st.zone_rank(z) > here)
                       for z in need(i) for a in [st.zones.get(z)]):
                    t["got"] = i
                    break
        while t["got"] < len(parts) and all(st.zones.get(z) == self.me for z in need(t["got"])):
            t["got"] += 1
        if t["got"] < len(parts):
            want = []
            for i in range(t["got"], len(parts)):
                if len(want) + len(need(i)) > TAKE_MOST or not st.zone_passes(self.me, want + need(i), t["way"]):
                    break
                want += need(i)
            # Not towards a robot coming the other way. One that is walking
            # away from this one is no reason to wait.
            if want and st.zone_meets(self.me, want, t["way"]) is None:
                self.ask(("take", tuple(want)), {"op": "zone_take", "zones": want, "dir": t["way"]},
                         now, 1.5)
        return t["got"] > 0

    def _gives_way(self, floor):
        """The robot this one lets down the stair before it goes up, or
        None: one that has reached its victim. The two would meet head on,
        and the one with a victim goes first."""
        st = self.state
        for a, vid in sorted(st.rescue.items()):
            if a != self.me and a not in st.unhealthy and st._victim(vid)["status"] == "reached":
                if (CLIMB_PAST and st._victim(vid)["floor"] < floor
                        and not any(z[0] == "S" and w == a for z, w in st.zones.items())):
                    # Its victim is on a floor below this one's and it is
                    # not in the stair yet. This one climbs past that floor
                    # first: the stair is not given to that one while this
                    # one holds the flights under it, so it waits at its
                    # door the few seconds until this one is above it.
                    continue
                return a
        return None

    def _share(self, floor, v, now):
        """How to go up to a floor that another robot has, or None to wait
        for the floor. That robot comes back to the stair door by its own
        way in. This robot may follow it up if its own way soon leaves
        that one: ("through", n) when it stays clear of it from there to
        its victim, ("bay", n) to stand at point n of its way, clear of
        the other's, until the floor is its own. Returns (kind, n, the
        other robot, this robot's way) or None."""
        st, p = self.state, self.plan
        who = st.zones.get(f"F{floor}")
        if who is None or who == self.me or floor == p.floors[0]:
            return None
        at, key, plan = self._share_plan
        if now - at < 2.0 and key == (floor, who, v["id"]):
            return plan
        plan = None
        other = st.rescue.get(who)
        o = st._victim(other) if other is not None else None
        mine = self._floor_leg(v)
        if o is not None and o["floor"] == floor and mine is not None:
            out = self._leg(floor, self._door_front(floor), (o["x"], o["y"]), 1.6, STAND_OFF)
            if out is not None and len(out) > 1:
                def off(q):
                    best = 1e9
                    for a, c in zip(out, out[1:]):
                        dx, dy = c[0] - a[0], c[1] - a[1]
                        l2 = dx * dx + dy * dy
                        u = 0.0 if l2 == 0 else min(1.0, max(0.0, ((q[0] - a[0]) * dx + (q[1] - a[1]) * dy) / l2))
                        best = min(best, math.hypot(q[0] - a[0] - u * dx, q[1] - a[1] - u * dy))
                    return best
                far = [off(q) >= BAY_CLEAR for q in mine]
                run, along = 0.0, [0.0]
                for a, c in zip(mine, mine[1:]):
                    run += math.hypot(c[0] - a[0], c[1] - a[1])
                    along.append(run)
                # Near enough that it is off the other's way before that one
                # is back: a place further along is one it would be walking
                # to as the other came the other way.
                first = next((i for i, f in enumerate(far) if f and along[i] <= THROUGH_REACH), None)
                if first is not None:
                    last = len(far) - 1
                    while last > 0 and far[last - 1]:
                        last -= 1
                    if far[-1] and along[last] <= THROUGH_REACH:
                        plan = ("through", last, who, mine)
                    else:
                        plan = ("bay", first, who, mine)
                else:
                    # Its way keeps to the other's. A place to stand off to
                    # one side of it, then: the nearest to the stair door
                    # that is clear of that way and of the walls.
                    chart, allowed = self._walkable(floor)
                    door = self._door_front(floor)
                    cost, came, _ = chart.spread(door[0], door[1], allowed=allowed)
                    spot = None
                    for c, k in cost.items():
                        if chart.near[c] or (spot is not None and k >= spot[0]):
                            continue
                        q = chart.centre(c)
                        d = st.exit_door_at[floor]
                        if (q[0] - d[0]) * d[2] + (q[1] - d[1]) * d[3] > -0.6:
                            continue           # in the stair, or its doorway: that is the other's way out
                        if math.hypot(q[0] - door[0], q[1] - door[1]) <= BAY_REACH and off(q) >= BAY_CLEAR + 0.2:
                            spot = (k, c)
                    if spot is not None:
                        z = p.floor_z[floor]
                        side = [(x, y, z, ROBOT_INDOOR_SPEED) for x, y in chart.route(came, spot[1], straighten=False)]
                        # Only a place it can be standing in before the
                        # other is on its way back. To one further off it
                        # would be walking that one's way as it came. With
                        # none, it stays off the floor until the other has
                        # left it.
                        if sum(math.hypot(c[0] - a[0], c[1] - a[1]) for a, c in zip(side, side[1:])) <= THROUGH_REACH:
                            plan = ("bay", len(side) - 1, who, side)
        self._share_plan = (now, (floor, who, v["id"]), plan)
        return plan

    def _in_stair(self, floor):
        """True on the stair side of the stair door of `floor`, and near
        enough to it to be in the stair and not in a room beyond its wall."""
        b, d = self.body, self.state.exit_door_at.get(floor)
        if d is None or (b.x - d[0]) * d[2] + (b.y - d[1]) * d[3] <= 0 or math.hypot(b.x - d[0], b.y - d[1]) >= 4.5:
            return False
        # And over the ground the mapped flights and their landings cover:
        # a room beside the stair is past the line of its door too.
        geom = list(self.state.exit_geom.values())
        if not geom:
            return True
        return (min(g[0] for g in geom) - 0.4 <= b.x <= max(g[2] for g in geom) + 0.4
                and min(g[1] for g in geom) - STAIR_ENDS <= b.y <= max(g[3] for g in geom) + STAIR_ENDS)

    def _where(self):
        """How far along the stair it is: the index of the zone it is in,
        and how far into it by height. None when it is not on the stair."""
        b, p, t = self.body, self.plan, self._trip
        if t is None:
            return None
        for i, (_, z0, z1) in enumerate(t["path"]):
            if z0 == z1:
                # A landing. One at a floor's height is the stair side of
                # that floor's stair door. A half landing is nowhere else.
                floor = p.floor_at(z0)
                if abs(b.z - z0) < 0.05 and (abs(p.floor_z[floor] - z0) > 0.05 or self._in_stair(floor)):
                    return i, 0.0
            elif min(z0, z1) + 0.05 <= b.z <= max(z0, z1) - 0.05:
                return i, abs(b.z - z0)
        return None

    def _let_go(self, now):
        """Give back the zones it is clear of."""
        st, b, p, t = self.state, self.body, self.plan, self._trip
        mine = sorted(z for z, a in st.zones.items() if a == self.me)
        if not mine:
            return
        stair = [z for z in mine if z[0] == "S"]
        out = not p.inside(b.x, b.y, -3.0)
        if self.phase in ("idle", "out", "wait"):
            free, self._trip = mine, None
        elif t is None:
            # Between runs: on its floor, or out of the building.
            free = mine if out else stair
        elif t["got"] == 0:
            free = []                  # waiting for the stair, or just given it
        else:
            floor = p.floor_at(b.z)
            d = st.exit_door_at.get(floor)
            level = abs(b.z - p.floor_z[floor]) < 0.05
            if t["way"] == "down" and out:
                free, self._trip = mine, None
            elif (t["way"] == "up" and floor == t["floor"] and level and d is not None
                    and p.inside(b.x, b.y) and not self._in_stair(floor)
                    and math.hypot(b.x - d[0], b.y - d[1]) > (0.3 if self._shared and b.idle else 1.2)):
                # Out of the stair and well into the floor: the run is over.
                free, self._trip = stair, None
            else:
                # What is behind it. It is a metre long, so the zone it has
                # just left is still under its tail until it is well onto a
                # flight.
                free = []
                at = self._where()
                if at is not None:
                    i, into = at
                    names = [z[0] for z in t["path"]]
                    flight = t["path"][i][1] != t["path"][i][2]
                    free = [z for z in stair if z in names[:max(0, i - 1)]
                            or (flight and into > 0.3 and z in names[:i])]
                    if t["way"] == "down":
                        # In the stair on its way down: the floor is free
                        # for a robot that waited on it.
                        free += [z for z in mine if z[0] == "F"]
        free = sorted(set(free))
        for k in range(0, len(free), TAKE_MOST):           # TAKE_MOST zones to a record
            part = free[k:k + TAKE_MOST]
            self.ask(("free", tuple(part)), {"op": "zone_free", "zones": part}, now, 1.5)

    def _upto(self):
        """How many points of its route it may go to: as far as the foot of
        the first flight that is not yet its own, or None for all of it."""
        t = self._trip
        if t["got"] == 0:
            return t["head"]                       # to the stair door, and no further
        can = t["got"] - 1                         # flights it may walk
        if t["way"] == "down" and can < 1 and t["flights"]:
            # Going down, it waits at the floor's stair door until the first
            # flight is its own as well as the landing. A robot that stops
            # at the head of a flight has to start down it from a stand
            # with its hind feet at the edge, and that is where it slips.
            return t["head"]
        return None if can >= len(t["flights"]) else t["head"] + 2 * can + 1

    def _stair_route(self, head=(), tail=()):
        """Send the body its whole way by the stair: `head` to the stair,
        every flight, and `tail` on from it. The body is told how far along
        it may go for now, and stands at the foot of a flight that is not
        yet free."""
        t = self._trip
        t["head"] = len(head)
        self.body.go(list(head) + [pt for f in t["flights"] for pt in f["pts"]] + list(tail),
                     upto=self._upto())

    def _stair_more(self):
        """Let the body further along its route as more of the stair
        becomes its own."""
        b, t = self.body, self._trip
        if self._following:
            return
        if t is not None and "head" in t and (b.upto is not None or t["got"] < len(t["parts"])) and self._upto() != b.upto:
            b.upto = self._upto()

    def _keep_back(self, sense):
        """Outside, walking in behind the other robot, stay a few metres
        back from it: it stops where it is while the other is close in
        front, and goes on when the other has drawn ahead."""
        b = self.body
        ahead = False
        if self.phase in ("approach", "pre") and b.path:
            hx, hy = b.path[0][0] - b.x, b.path[0][1] - b.y
            n = math.hypot(hx, hy)
            out = self.state.exit_out
            for o in (sense or {}).get("robots", []):
                dx, dy = o["x"] - b.x, o["y"] - b.y
                # Only the one further from the door out gives way, so two
                # robots that each have the other in front never both stop.
                nearer = out is None or (math.hypot(o["x"] - out[0], o["y"] - out[1])
                                         < math.hypot(b.x - out[0], b.y - out[1]))
                # And only one on its line: a robot standing off to one side,
                # waiting or dead, is passed.
                if (n > 0.05 and nearer and math.hypot(dx, dy) < FOLLOW_GAP
                        and (dx * hx + dy * hy) / n > 0.3 and abs(dx * hy - dy * hx) / n < FOLLOW_SIDE):
                    ahead = True
        if ahead and not self._following:
            self._following, self._upto_was = True, b.upto
            b.upto = len(b.route) - len(b.path)
        elif self._following and not ahead:
            self._following = False
            b.upto = self._upto_was

    # ---- routes ----
    def _leg(self, floor, a, goal, within, off=0.0):
        """A walk on a floor from `a` to the point it can get to that is
        nearest to `off` metres from `goal`, and no further from it than
        `within`: a list of (x, y), or None."""
        chart, allowed = self._walkable(floor)
        at = chart.cell(goal[0], goal[1])
        cost, came, found = chart.spread(a[0], a[1], allowed=allowed,
                                         stop=(lambda c: c == at) if not off else None)
        if found is not None:
            return self._eased(chart, allowed, chart.route(came, found, straighten=False))
        best = None
        for c in cost:
            x, y = chart.centre(c)
            r = math.hypot(x - goal[0], y - goal[1])
            if r > within:
                continue
            # With a stand-off, the cheapest way to the ring round the goal,
            # at a point the goal can be seen from. A robot that stops round
            # a corner from a victim would find nobody there.
            if off and not chart.sight((x, y), goal):
                continue
            # And on the floor, not in the stair: the stair is ground it
            # may cross, not a place to stand by a victim the other side of
            # its wall. Until the victim's own room is searched there is
            # nowhere, and it waits.
            if off and self._stair_ground(floor, x, y):
                continue
            # A place to stand with room to turn round in first. It has to
            # come back the way it went, and its tail sweeps a circle of
            # TURN_ROOM as it turns. Failing that, no wall within half a
            # metre.
            key = ((not self._roomy(chart, c), bool(chart.near[c]), abs(r - off) > 0.15, cost[c])
                   if off else (r,))
            if best is None or key < best[0]:
                best = (key, c)
        return None if best is None else self._eased(chart, allowed, chart.route(came, best[1], straighten=False))

    @staticmethod
    def _roomy(chart, c):
        """True when no wall on the map is within TURN_ROOM of the cell."""
        nx, n = chart.nx, int(TURN_ROOM / chart.size) + 1
        i0, j0 = c % nx, c // nx
        most = (TURN_ROOM / chart.size) ** 2
        for j in range(max(0, j0 - n), min(chart.ny, j0 + n + 1)):
            row = j * nx
            for i in range(max(0, i0 - n), min(nx, i0 + n + 1)):
                if chart.m[row + i] == 2 and (i - i0) ** 2 + (j - j0) ** 2 <= most:
                    return False
        return True

    def _eased(self, chart, allowed, pts):
        """A route with its corners eased: each point moved to the middle of
        the points round it, where that is still ground a robot may walk.
        A route drawn on a map of cells turns by 45 degrees a cell, and on
        a map with a wall a cell out of place it wanders. A robot on legs
        that follows every turn of that at a trot loses its footing."""
        n = len(pts)
        if n < 5:
            return pts
        out = [pts[0]]
        for i in range(1, n - 1):
            a, b = max(0, i - EASE), min(n - 1, i + EASE)
            w = min(i - a, b - i)                          # the same reach either way, so the ends hold
            x = sum(q[0] for q in pts[i - w:i + w + 1]) / (2 * w + 1)
            y = sum(q[1] for q in pts[i - w:i + w + 1]) / (2 * w + 1)
            # Only onto ground with allowed ground all round it, so the
            # eased route cuts no corner of a wall or of a closed sector.
            h = chart.size / 2
            cells = {chart.cell(x + a, y + c) for a in (-h, h) for c in (-h, h)}
            out.append((x, y) if all(chart.ok[c] and allowed(c) for c in cells) else pts[i])
        out.append(pts[-1])
        return out

    def _stair_ground(self, floor, x, y):
        """True over the mapped flights and their landings."""
        geom = list(self.state.exit_geom.values())
        return bool(geom) and (min(g[0] for g in geom) - 0.1 <= x <= max(g[2] for g in geom) + 0.1
                               and min(g[1] for g in geom) - STAIR_ENDS <= y <= max(g[3] for g in geom) + STAIR_ENDS)

    def _walkable(self, floor):
        """The chart of a floor and the test for the cells a robot may
        walk on it: sectors the team has agreed are done and not hot, and
        the stair with its door."""
        st, p = self.state, self.plan
        chart = self._chart(floor, st.map[floor])
        done = {s for s in st.building.sectors(floor)
                if s not in st.hot and (s in st.searched or s in st.solid)}
        d = st.exit_door_at.get(floor)

        nx = chart.nx
        open_ = bytearray(len(chart.m))    # 1 where a robot may walk
        for sec in done:
            _, col, row = st.building.parse(sec)
            for j in range(row * MAP_SUB, (row + 1) * MAP_SUB):
                open_[j * nx + col * MAP_SUB:j * nx + (col + 1) * MAP_SUB] = b"\x01" * MAP_SUB
        if d is not None:
            # The stair and its door, whatever the sector is called: the
            # ground the mapper's flights cover with the landings at their
            # ends, and the doorway. Not the rooms beside them.
            geom = list(st.exit_geom.values())
            box = None
            if geom:
                # No wider than the flights: their sides are the stair's
                # walls, and a margin past those is the next room's floor.
                box = (min(g[0] for g in geom) - 0.1, min(g[1] for g in geom) - STAIR_ENDS,
                       max(g[2] for g in geom) + 0.1, max(g[3] for g in geom) + STAIR_ENDS)
            c0, r = chart.cell(d[0], d[1]), int(6.0 / chart.size) + 1
            for j in range(max(0, c0 // nx - r), min(chart.ny, c0 // nx + r + 1)):
                for i in range(max(0, c0 % nx - r), min(nx, c0 % nx + r + 1)):
                    x, y = chart.centre(j * nx + i)
                    along = (x - d[0]) * d[2] + (y - d[1]) * d[3]
                    if ((box is not None and along > -0.6 and box[0] <= x <= box[2] and box[1] <= y <= box[3])
                            or math.hypot(x - d[0], y - d[1]) < 1.0):
                        open_[j * nx + i] = 1
        return chart, open_.__getitem__

    def _hall(self):
        """A point in the hall just inside the door out."""
        x, y, ox, oy = self.state.exit_out
        return (x - ox, y - oy)

    def _outside_leg(self, inbound, part="all"):
        """Between staging and the door out, round the outside of the
        building. The way in and the way out keep to lanes of their own, so
        a robot going in and one coming out pass well apart. The way in has
        a gate on it, short of the last turn to the door and clear of the
        way out: a robot waits there for the stair. `part` is "to_gate",
        "from_gate" or "all"."""
        x, y, ox, oy = self.state.exit_out
        h = self.home
        if inbound:
            lane, side = h[1] + 2.7, 2.4
        else:
            lane, side = h[1] + 1.3, 4.2
        pts = [(h[0], h[1]), (h[0], lane)]
        if abs(ox) > 0.5:                  # a door in the east or the west wall
            pts += [(x + side * ox, lane), (x + side * ox, y)]
        else:                              # in the north or the south wall
            px = x + side * (1.0 if x > self.plan.width / 2 else -1.0)
            pts += [(px, lane), (px, y + side * oy), (x, y + side * oy)]
        if inbound and part != "all":
            a, c = pts[-1], pts[-2]
            run = math.hypot(c[0] - a[0], c[1] - a[1])
            # Each robot has a place of its own to wait in, side by side, so
            # either can go in first without passing the other: the one
            # whose pad is nearer the door out on the way in, the other
            # beside it nearer the wall. The way out runs further from the
            # wall than the way in, so neither stands on it.
            ids = {a: i for i, a in enumerate(FLEET_IDS)}
            mine = sorted((math.dist(self.plan.staging_point(ids.get(a, 0))[:2], (x, y)), a)
                          for a, r in self.state.roster.items() if r["kind"] == "robot").index(
                (math.dist(self.home[:2], (x, y)), self.me))
            k = min(GATE_BACK, run) / run
            gate = (a[0] + (c[0] - a[0]) * k - GATE_SIDE * mine * ox,
                    a[1] + (c[1] - a[1]) * k - GATE_SIDE * mine * oy)
            pts = (pts[:-1] + [gate]) if part == "to_gate" else [gate, a, self._hall()]
        else:
            pts.append(self._hall())
        if not inbound:
            pts.reverse()
        return [(px, py, 0.0, ROBOT_SPEED) for px, py in pts]

    def _flights(self, a, b_):
        """The flights of the exit stair from floor `a` to floor `b_`, in
        the order walked, from the shape the mapper reported: for each one
        its two waypoints and the heights it starts and ends at. A segment
        is finished at the end the robot leaves it by."""
        st = self.state
        up = b_ > a
        out = []
        for k in (range(a, b_) if up else range(a - 1, b_ - 1, -1)):
            segs = sorted((s for s, e in st.exit_segs.items() if e["storey"] == k),
                          key=lambda s: st.exit_geom[s][4])
            for seg in (segs if up else reversed(segs)):
                x0, y0, x1, y1, z0, z1, climbs = st.exit_geom[seg]
                cx = (x0 + x1) / 2
                lo, hi = (cx, y0 - 0.3), (cx, y1 + 0.3)
                if climbs != "north":
                    lo, hi = hi, lo
                if up:
                    out.append({"z0": z0, "z1": z1, "pts": [
                        (*lo, z0, ROBOT_SPEED, None), (*hi, z1, ROBOT_STAIR_SPEED, ("seg", seg))]})
                else:
                    out.append({"z0": z1, "z1": z0, "pts": [
                        (*hi, z1, ROBOT_SPEED, None), (*lo, z0, ROBOT_STAIR_SPEED, ("seg", seg))]})
        return out

    def _stairs(self, a, b_):
        """Waypoints by the exit stair from one floor's hall to another's."""
        return [pt for f in self._flights(a, b_) for pt in f["pts"]]

    def _can_set_out(self, vid, now):
        """True when this robot has a safe route to a victim, so taking it
        on commits it to nothing it cannot do yet. Until then the victim
        stays free, and if another's way is searched first, the fold pairs
        this robot with that one instead."""
        if not GO_WHEN_ROUTED:
            return True
        at, key, ok = self._set_out
        if key == vid and now - at < 2.0:
            return ok
        v = self.state._victim(vid)
        ok = self._mapped(v["floor"]) and self._floor_leg(v) is not None
        self._set_out = (now, vid, ok)
        return ok

    def _mapped(self, floor):
        """True when the exit is usable to `floor` and its shape is known."""
        st = self.state
        return (st.exit_usable(floor)
                and all(s in st.exit_geom for s in st.exit_segments(floor)))

    def _door_front(self, floor):
        """A point on the floor side of the stair door, clear of the door."""
        x, y, ix, iy = self.state.exit_door_at[floor]
        return (x - DOOR_STAND * ix, y - DOOR_STAND * iy)

    def _victim_leg(self, floor, a, v):
        """A walk from `a` to a place to stand by a victim. One lying in the
        exit stair, where a robot fell with it, is reached from the floor's
        stair doorway: the robot sees it through the door, and nowhere off
        the stair is it sure to see it from, through the stair's walls."""
        st = self.state
        d = st.exit_door_at.get(floor)
        if d is not None and self._stair_ground(floor, v["x"], v["y"]):
            return self._leg(floor, a, (d[0] - DOOR_IN * d[2], d[1] - DOOR_IN * d[3]), 0.3)
        return self._leg(floor, a, (v["x"], v["y"]), 1.6, STAND_OFF)

    def _floor_leg(self, v):
        """From the stair door of a victim's floor to the victim, or None."""
        p, floor = self.plan, v["floor"]
        leg = self._victim_leg(floor, self._door_front(floor) if floor != p.floors[0] else self._hall(), v)
        if leg is None:
            return None
        z = p.floor_z[floor]
        return ([(x, y, z, ROBOT_INDOOR_SPEED) for x, y in leg[:-1]]
                + [(*leg[-1], z, ROBOT_INDOOR_SPEED, ("phase", "at"))])

    def _home_leg(self, tag, floor=None):
        """From the hall round the outside to staging. From the ground
        floor the hall is across the stair door, so the leg starts with a
        point just through it."""
        p = self.plan
        home = [(x, y, zz, s, None) for x, y, zz, s in self._outside_leg(False)]
        home[-1] = (*home[-1][:4], ("phase", tag))
        if floor is not None and floor == p.floors[0]:
            # Straight on through the door until its whole length is clear
            # of it, and only then round towards the door out: a robot that
            # starts to turn with its tail in a doorway jams in it.
            x, y, ix, iy = self.state.exit_door_at[floor]
            home.insert(0, (x + DOOR_THROUGH * ix, y + DOOR_THROUGH * iy, p.floor_z[floor], ROBOT_INDOOR_SPEED, None))
        return home

    def _door_leg(self, floor):
        """From where it stands on a floor to its stair door, or None. It
        ends on the floor side of the door on every floor, the ground floor
        too: the hall beyond that door is part of the stair, and a robot
        stands in it only while the hall is its own."""
        b, p = self.body, self.plan
        leg = self._leg(floor, (b.x, b.y), self._door_front(floor), 0.4)
        if leg is None:
            return None
        z = p.floor_z[floor]
        out = [(x, y, z, ROBOT_INDOOR_SPEED, None) for x, y in leg]
        # Where it stands with its back to the way out and no room to turn
        # round, it backs out the way it came, as far as the first place
        # on that way with room, and turns there.
        chart = self._chart(floor, self.state.map[floor])
        k = next((i for i, q in enumerate(leg) if math.hypot(q[0] - b.x, q[1] - b.y) > 0.5), None)
        if k is not None and not self._roomy(chart, chart.cell(b.x, b.y)):
            turn = abs((math.atan2(leg[k][1] - b.y, leg[k][0] - b.x) - b.yaw + math.pi) % (2 * math.pi) - math.pi)
            room = next((i for i, q in enumerate(leg[:BACK_MOST]) if i >= 2 and self._roomy(chart, chart.cell(*q))), None)
            if turn > BACK_TURN and room is not None:
                out[:room + 1] = [(*q[:5], "back") for q in out[:room + 1]]
        return out

    def _behind(self, gate, sense, now):
        """True while a robot nearer the door is setting off, or about to:
        the two leave staging one after the other, not side by side."""
        b, st = self.body, self.state
        if self._ready_at is None:
            self._ready_at = now
        mine = math.hypot(b.x - gate[0], b.y - gate[1])
        homes = {a: self.plan.staging_point(i) for i, a in enumerate(FLEET_IDS)}
        for o in (sense or {}).get("robots", []):
            if (math.hypot(o["x"] - b.x, o["y"] - b.y) > 4.0
                    or math.hypot(o["x"] - gate[0], o["y"] - gate[1]) > mine - 0.5):
                continue
            parked = [a for a, h in homes.items() if math.hypot(o["x"] - h[0], o["y"] - h[1]) < 0.3]
            if not parked:
                return True                # on its way, just in front
            if parked[0] in st.rescue and now - self._ready_at < START_GAP:
                return True                # has a victim to go to: let it start
        return False

    def _crossed(self, pts, sense, near=1.2):
        """True when another robot is on or close to a route."""
        for o in (sense or {}).get("robots", []):
            for a, c in zip(pts, pts[1:]):
                dx, dy = c[0] - a[0], c[1] - a[1]
                l2 = dx * dx + dy * dy
                u = 0.0 if l2 == 0 else min(1.0, max(0.0, ((o["x"] - a[0]) * dx + (o["y"] - a[1]) * dy) / l2))
                if math.hypot(o["x"] - a[0] - u * dx, o["y"] - a[1] - u * dy) < near:
                    return True
        return False

    def reached(self, tag, now):
        if tag[0] == "seg":
            self.ask(("seg", tag[1], self.phase), {"op": "segment_traversed", "seg": tag[1]}, now)
        elif tag[0] == "phase":
            self.phase = tag[1]
            self._at_since = None

    # ---- deciding ----
    def think(self, now, dt, sense):
        st, b, p = self.state, self.body, self.plan
        vid = st.rescue.get(self.me)
        if self.me in st.unhealthy or self.me in st.distrusted:
            self.status = "unhealthy"
            return
        self._let_go(now)
        self._keep_back(sense)
        if self._trip is not None and self.phase in ("go", "hold", "return", "retreat"):
            # On the stair: take what is free ahead, and go on as far as it
            # reaches. Behind another robot that is a flight at a time.
            self._advance(now)
            self._stair_more()
        if vid is None:
            if self.phase == "out":
                self.phase = "idle"
            if self.phase in ("wait", "approach", "gate", "go", "hold", "at"):
                # The trip is off: the find was false, or the fold took the
                # victim back. Walk out the way it came.
                self._retreat(now)
                return
            if self.phase in ("idle", "pre", "ready"):
                want = st.assignments().get(self.me)
                if want is not None and self._can_set_out(want, now):
                    self.ask(("go", want), {"op": "rescue_go", "victim": want}, now)
                if self.phase == "idle":
                    self.status = "staging"
                    self._pre(now, sense)
                else:
                    self.status = ("at the exit, listening for victims" if self.phase == "ready"
                                   else "making for the exit")
                    if st.phase == "done" and want is None:
                        # Nobody is left inside: home to its pad, by the way out.
                        self._home_by_way_out(sense)
            return
        v = st._victim(vid)
        floor = v["floor"]
        if self.phase in ("idle", "pre", "ready"):
            self.victim, self.phase = vid, "wait"
            self._ready_at = None
        if self.phase == "wait":
            if not self._mapped(floor):
                self.status = f"waiting for the exit to be mapped, for {vid}"
                return
            self.status = f"waiting for a safe route to {vid}"
            if now < self._next_replan:
                return
            self._next_replan = now + 2.0
            if self._floor_leg(v) is None:
                return
            # It has a route, so it goes: as far as the gate by the door.
            way = self._outside_leg(True, "to_gate")
            if not b.near(self.home[0], self.home[1], 0.5):
                # It set off for the exit before it had a victim, and is
                # there or on its way.
                if b.idle and not b.near(way[-1][0], way[-1][1], 0.3):
                    b.go([way[-1]])
                self.phase = "approach"
                return
            if self._crossed(way[:3], sense) or self._behind(way[-1], sense, now):
                self.status = f"letting the other robot by, for {vid}"
                self._next_replan = now + 1.0
                return
            b.go(way[:-1] + [(*way[-1], ("phase", "gate"))])
            self.phase = "approach"
            return
        if self.phase in ("approach", "gate"):
            gate = self._outside_leg(True, "to_gate")[-1]
            self.status = f"going to the stair, for {vid}"
            if self.phase == "approach" and not b.near(gate[0], gate[1], 3.0):
                return
            # A robot with a victim comes down first. So does one that will
            # have a victim soon and would find this robot in its way.
            first = self._gives_way(floor)
            if first is not None:
                self._trip = None
                self.status = f"waiting at the stair for {first} to bring its victim down, for {vid}"
                return
            # Close to the stair: ask for it. Whoever asks first has it.
            # Another robot may have the floor. If this one's way there
            # leaves that one's way out soon enough, it follows it up and
            # keeps clear of it, and does not wait outside for the floor.
            share = self._share(floor, v, now)
            if not (self._begin(floor, "up", now, alone=share is None) and self._advance(now)):
                if self.phase == "gate":
                    self.status = f"waiting at the stair, for {vid}"
                return
            if now < self._next_replan:
                return
            self._next_replan = now + 2.0
            self._shared = None
            if not self._trip["floor_zone"]:
                if share is None:
                    self._trip = None              # the other robot's plans changed: ask again
                    return
                kind, n, _, tail = share
                self._shared = kind
                if kind == "bay":
                    tail = [q[:4] for q in tail[:n + 1]]
            else:
                tail = self._floor_leg(v)
            if tail is None:
                self.status = f"waiting at the stair for a safe route to {vid}"
                return
            self._stair_route(head=self._outside_leg(True, "from_gate"), tail=tail)
            self.phase = "go"
            return
        if self.phase in ("go", "hold"):
            self.status = f"going to {vid}"
            on_floor = (p.floor_at(b.z) == floor and abs(b.z - p.floor_z[floor]) < 0.05
                        and p.inside(b.x, b.y, 0.4))
            if self._shared:
                # On a floor another robot has. Ask for it, which is given
                # when that one is in the stair on its way down.
                if st.zones.get(f"F{floor}") == self.me:
                    self._shared = None
                else:
                    self.ask(("take", (f"F{floor}",)), {"op": "zone_take", "zones": [f"F{floor}"]}, now, 1.5)
                    if self._shared == "bay":
                        if b.idle and on_floor:
                            self.status = f"waiting on the floor for the other robot to pass, for {vid}"
                        return
            if on_floor and now >= self._next_replan:
                # The agreed map can change under a robot. Check the rest of
                # the way and stop if it is no longer safe.
                self._next_replan = now + 2.0
                leg = self._victim_leg(floor, (b.x, b.y), v)
                if leg is None:
                    b.stop()
                    self.phase = "hold"
                    self.status = f"holding, no safe route to {vid}"
                elif self.phase == "hold" or len(b.path) == 0:
                    z = p.floor_z[floor]
                    b.go([(x, y, z, ROBOT_INDOOR_SPEED) for x, y in leg[:-1]]
                         + [(*leg[-1], z, ROBOT_INDOOR_SPEED, ("phase", "at"))])
                    self.phase = "go"
            return
        if self.phase == "at":
            self.status = f"at {vid}"
            if v["status"] == "reached":
                found = sense["victims"]
                self.carrying = found[0]["tid"] if found else self.carrying
                zone = f"F{floor}"
                if st.zones.get(zone) != self.me:
                    # It came onto a floor another robot had. That one goes
                    # out first.
                    self.ask(("take", (zone,)), {"op": "zone_take", "zones": [zone]}, now, 1.5)
                    self.status = f"waiting for the way out, with {vid}"
                    return
                # A robot on its way up to this floor comes in first: it
                # cannot wait in the stair, and it will stand clear.
                coming = [a for a, w in sorted(st.zone_way.items())
                          if a != self.me and w == "up" and a in st.rescue
                          and st._victim(st.rescue[a])["floor"] == floor]
                if coming:
                    self.status = f"letting {coming[0]} onto the floor, with {vid}"
                    return
                if not self._begin(floor, "down", now):
                    self.status = f"waiting for the stair, with {vid}"
                    return
                # It sets off for the stair door at once, and asks for the
                # stair on the way. If a robot is climbing towards it, it
                # stands at the door until that one is past.
                self._advance(now)
                head = self._door_leg(floor)
                if head is None:
                    self.status = "holding, no safe way back"
                    return
                if self._crossed(head, sense, 1.0):
                    # A robot that followed it onto the floor is still on
                    # its way out. That one is walking clear of it.
                    if self._blocked_since is None:
                        self._blocked_since = now
                    if now - self._blocked_since < CROSS_WAIT:
                        self.status = f"letting the other robot by, with {vid}"
                        return
                self._blocked_since = None
                self._stair_route(head=head, tail=self._home_leg("out", floor))
                self.phase = "return"
                return
            if sense["victims"]:
                self.ask(("arrived", vid), {"op": "rescue_arrived", "victim": vid}, now)
                return
            if math.hypot(b.x - v["x"], b.y - v["y"]) > REACH:
                # Stopped short of the place, by something in the way. That
                # says nothing about whether anyone is there. Try again.
                self.phase = "go"
                self._at_since = None
                return
            if self._at_since is None:
                self._at_since = now
            if now - self._at_since >= ABSENT_AFTER:
                self.ask(("absent", vid), {"op": "victim_absent", "victim": vid}, now)
            return
        if self.phase == "return":
            waits = self._trip is not None and self._trip["got"] == 0 and b.held
            self.status = f"waiting for the stair, with {vid}" if waits else f"bringing {vid} out"
            return
        if self.phase == "out":
            self.carrying = None
            if v["status"] != "out":
                self.ask(("out", vid), {"op": "rescue_out", "victim": vid}, now)
            return

    def _home_by_way_out(self, sense):
        """From by the door out, back to its pad along the way out, the lane
        a robot coming the other way does not use: onto it at the nearest
        point, and along it. It waits while another robot is on the first
        of that way, so two by the door leave one after the other."""
        b = self.body
        way = [q[:2] for q in self._outside_leg(False)]
        best = None
        for i in range(len(way) - 1):
            (ax, ay), (cx, cy) = way[i], way[i + 1]
            dx, dy = cx - ax, cy - ay
            l2 = dx * dx + dy * dy
            u = 0.0 if l2 == 0 else min(1.0, max(0.0, ((b.x - ax) * dx + (b.y - ay) * dy) / l2))
            q = (ax + u * dx, ay + u * dy)
            d = math.hypot(b.x - q[0], b.y - q[1])
            if best is None or d < best[0]:
                best = (d, i, q)
        _, i, q = best
        pts = [q] + way[i + 1:]
        if self._crossed([(b.x, b.y)] + pts[:2], sense):
            return
        b.go([(x, y, 0.0, ROBOT_SPEED) for x, y in pts[:-1]] + [(*pts[-1], 0.0, ROBOT_SPEED, ("phase", "idle"))])
        self.phase = "retreat"
        self.status = "going home"

    def _pre(self, now, sense):
        """Once the door out is verified, and while anyone may still be
        inside, walk to its place by the door and wait there, listening for
        a victim to be found. One robot sets off after the other."""
        st, b = self.state, self.body
        if st.exit_out is None or st.phase == "done" or not b.near(self.home[0], self.home[1], 0.3):
            return
        way = self._outside_leg(True, "to_gate")
        if self._crossed(way[:3], sense) or self._behind(way[-1], sense, now):
            return
        b.go(way[:-1] + [(*way[-1], ("phase", "ready"))])
        self.phase = "pre"

    def _retreat(self, now):
        b, p = self.body, self.plan
        self.carrying = None
        if self.phase == "wait":
            self.phase = "idle"
            return
        if not p.inside(b.x, b.y):
            h = self.home
            self._trip = None
            b.go([(h[0], h[1], 0.0, ROBOT_SPEED, ("phase", "idle"))])
            self.phase = "retreat"
            return
        floor = p.floor_at(b.z)
        if abs(b.z - p.floor_z[floor]) > 0.05:
            return                         # on the stair: let it finish the flight
        if self._trip is not None and self._trip["way"] == "up":
            return                         # and walk clear of the stair before it turns
        if not b.idle:
            b.stop()
        self.status = "turning back"
        if not (self._begin(floor, "down", now) and self._advance(now)):
            return
        head = self._door_leg(floor)
        if head is None:
            self.status = "holding, no safe way back"
            return
        self._stair_route(head=head, tail=self._home_leg("idle", floor))
        self.phase = "retreat"


# The default fleet: three vendor A drones (a1 is the exit mapper), three
# vendor B drones and two ground robots.
FLEET = [("a1", "A", "searcher", DroneBrain), ("a2", "A", "searcher", DroneBrain),
         ("a3", "A", "searcher", DroneBrain), ("b1", "B", "searcher", DroneBrain),
         ("b2", "B", "searcher", DroneBrain), ("b3", "B", "searcher", DroneBrain),
         ("g1", "G", "rescue", RobotBrain), ("g2", "G", "rescue", RobotBrain)]
FLEET_IDS = [spec[0] for spec in FLEET]


def make_brain(agent_id, faults=None):
    """The brain for one agent of the default fleet."""
    i = FLEET_IDS.index(agent_id)
    me, vendor, role, cls = FLEET[i]
    return cls(me, vendor, role, i, faults)


def make_fleet(faults=None):
    faults = faults or {}
    return [make_brain(a, faults.get(a)) for a in FLEET_IDS]
