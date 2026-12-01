"""Pure replicated state machine for consensus-coordinated search and rescue,
the fourth simulation: drones from two vendors search a burning building room
by room, one drone verifies the fire exit, and ground robots bring the victims
out by it. Every decision between agents is derived from the Vertex ordered
log.

This is the reference fold. The JavaScript fold in viewer/sar_fold.js follows
it, and `canonical_snapshot` is the contract any other fold has to match.

Rules (see ../README.md):
  * Nobody is told what the building is like inside, or how many floors it
    has. The team is given its outline and nothing else. A drone claims a
    side of it with `facade_claim`, flies along that side with its range
    sensor and reports the openings it found with `facade`: where each one
    is, how big, and the height of the floor it saw through it. A side can
    be flown in passes, one height each, by several drones at once: a
    claim and a report name the pass, and a pass is claimed only once the
    one under it is held or has seen more wall above it. A side is in when
    its passes are, up to the first that saw no more wall above it, and
    its openings are theirs, with an opening that two passes both saw kept
    once. When all four sides are in, the floors are the distinct floor heights among the
    openings, lowest first, and every opening belongs to the floor it gives
    onto. Until then the phase is "surveying" and there is no floor to
    search.
  * Drones keep clear of each other by what they tell each other. A drone
    in the air says where it is, how high, how fast it is going which way
    and the point it is making for, with `track`, a few times a second. The fold keeps each drone's
    latest. Two drones on course to meet read the same tracks and apply
    the same rule to them, so they agree who goes on and who gets out of
    the way without asking.
  * Exclusive sector claims. A drone claims one 3 m search sector at a time.
    First claim in consensus order wins. A sector that is searched, solid,
    hot or already held cannot be claimed.
  * A find is shared at one log position. `victim_reported` creates the
    victim on every peer at once. A report within 2 m of a known victim on
    the same floor counts as a second sighting, not a second victim.
  * Dispatch on first report. A victim can be assigned as soon as one drone
    reports it. A second distinct witness, or the robot that arrives,
    confirms it. A robot that finds nothing submits `victim_absent`, which
    marks the victim false and, unless the find was already confirmed,
    counts against the reporter. Two false reports and the reporter is
    distrusted.
  * Assignment is computed, not negotiated. `assignments()` pairs free robots
    with waiting victims by a fixed rule. A `rescue_go` only takes effect if
    it matches that pairing at its place in the log.
  * Nobody is told where the exit is. A drone that sees the door out of
    the building from outside says so with `exit_spotted`, and one that
    sees an exit stair door inside says so with `exit_found`, once per
    floor. Nobody is the exit mapper until then. The first drone to see an
    exit, either way, takes the role. If it can no longer act, the role
    passes to the drone that can whose last track is nearest where the
    exit was seen, and stays with it. The route itself is the mapper's
    word, cheap to block: only the current exit mapper can verify a stair
    segment, a stair door or the way out of the building, and its records
    carry where they are. Any agent
    can block a segment, and it stays blocked until the mapper verifies it
    again. Sending a robot into a smoke-filled stair is the worse error.
  * The stair is shared by consensus. Every flight of the exit stair and
    every landing is a zone. In the first storey they are S1h (the hall),
    S1a (the first flight), S1m (the half landing), S1b (the second flight)
    and S1t (the landing at the top, which is the next floor's). A robot
    moves through a zone only while it holds it. `zone_take` is granted
    whole or not at all, first in consensus order, and says which way the
    robot is going. Two robots going the same way share the stair, each in
    zones of its own, and a robot frees a zone as it leaves it, so the
    second follows the first a flight behind. The one in front goes first,
    whoever asked first: a take is granted over zones a robot going the
    same way holds when that one is STAIR_PASS zones or more behind, so a
    robot waiting at the second floor's door is not held there by one
    coming down from the third that has the stair below it. Two going opposite ways
    share it only while they walk apart: a take is refused when a robot
    coming the other way holds a zone further along, where the two would
    meet head on. So a robot waiting on a floor to come down starts as
    soon as one climbing past is above it. A take may also name zones that
    must be clear of other robots. Robots never meet head on in the stair,
    and never wait on each other in a ring.
  * Hazards need corroboration. A sector turns hot on heat 2 or more from two
    distinct witnesses, or from one ground robot. A drone that invents fires
    cannot close the building alone.
  * Health and the silence lease apply to every agent, whatever its vendor
    or tier.
  * Distrust reopens work. When an agent turns unhealthy or distrusted, the
    sectors it marked searched or solid go back to the frontier. Its finds
    stay, because a false find costs a trip and a missed victim costs a life.

Consensus makes peers agree on what was said. The corroboration rules above
are what stand between that and what is true.

Agent ids are strings. The roster comes from `hello` records, so the fold
needs no agent list up front. Only an agent in the roster can act.

Records (all carry `epoch`):
    {"op":"hello","agent":"b2","vendor":"B","kind":"drone","role":"searcher"}
    {"op":"facade_claim","agent":"a2","side":"S"}
    {"op":"facade","agent":"a2","side":"S","top":9.6,
                   "openings":[[8.45,0.0,0.0,-1.0,0.0,2.1,1.8,0.0]]}
    {"op":"facade_claim","agent":"b3","side":"S","pass":1}
    {"op":"facade","agent":"b3","side":"S","pass":1,"more":true,"top":8.1,
                   "openings":[]}
    {"op":"track","agent":"a2","x":5.1,"y":-3.0,"z":2.4,"vx":1.0,"vy":0.0,"vz":0.0,
                  "gx":16.8,"gy":-3.0,"gz":2.4}
    {"op":"sector_claim","agent":"a2","sector":"F2-C3"}
    {"op":"sector_searched","agent":"a2","sector":"F2-C3","free_frac":0.71,
                            "map_digest":"9f3e"}
    {"op":"sector_solid","agent":"a2","sector":"F2-A1"}
    {"op":"sector_release","agent":"a2","sector":"F2-C3","reason":"blocked"}
    {"op":"floor_transit","agent":"b1","from":2,"to":3,"via":"window:F3-W-S2"}
    {"op":"victim_reported","agent":"b3","seq":4,"floor":3,"sector":"F3-D2",
                            "x":9.4,"y":4.2,"z":6.1}
    {"op":"victim_seen","agent":"a3","victim":"V-b3-4"}
    {"op":"exit_spotted","agent":"a3","x":16.6,"y":11.78,"ox":1.0,"oy":0.0}
    {"op":"exit_found","agent":"b2","floor":2,"sector":"F2-E4","x":14.0,"y":11.15,
                       "ix":0.0,"iy":1.0}
    {"op":"exit_segment","agent":"a1","seg":"SE-F1F2-a","ok":true,"storey":1,
                         "of":2,"rect":[15.3,12.35,16.4,14.31],"z0":0.0,
                         "z1":1.5,"climbs":"north"}
    {"op":"exit_door","agent":"a1","floor":2,"open":true,"x":14.0,"y":11.15,
                      "ix":0.0,"iy":1.0}
    {"op":"exit_portal","agent":"a1","x":16.6,"y":11.78,"ox":1.0,"oy":0.0}
    {"op":"zone_take","agent":"g1","zones":["S1a","S1b"],"dir":"up","clear":["S2a"]}
    {"op":"zone_free","agent":"g1","zones":["S1a"]}
    {"op":"exit_blocked","agent":"b1","seg":"SE-F2F3-b","kind":"smoke"}
    {"op":"hazard","agent":"b1","seq":9,"sector":"F2-B2","heat":2}
    {"op":"rescue_go","agent":"g1","victim":"V-b3-4"}
    {"op":"segment_traversed","agent":"g1","seg":"SE-F2F3-a"}
    {"op":"rescue_arrived","agent":"g1","victim":"V-b3-4"}
    {"op":"victim_absent","agent":"g1","victim":"V-b3-4"}
    {"op":"rescue_out","agent":"g1","victim":"V-b3-4"}
    {"op":"rtb","agent":"b2"}
    {"op":"ready","agent":"b2"}
    {"op":"map_patch","agent":"b2","floor":2,"free":[4051,6],"occ":[4057,1]}
    {"op":"health","agent":"a2","seq":51,"ok":true}
    {"op":"suspect","agent":"g2","victim_agent":"b2","seen_seq":51}
    {"op":"reset","epoch":1}
"""

from __future__ import annotations

import math
import os
import re
import sys

# Built on the vertex_fleet library. When run straight from the source tree on
# a host without the workspace installed, resolve the package by path.
try:
    from vertex_fleet.state import ReplicatedState, decode, encode
except ImportError:                                    # pragma: no cover
    sys.path.insert(0, os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        "..", "..", "..", "..", "vertex_fleet"))
    from vertex_fleet.state import ReplicatedState, decode, encode

__all__ = ["SarState", "Building", "PLAZA", "SITE", "canonical_snapshot", "encode",
           "decode", "SURVEYING", "SEARCHING", "EXTRACTING", "DONE"]

SURVEYING, SEARCHING, EXTRACTING, DONE = "surveying", "searching", "extracting", "done"

# Ops an agent in the roster can submit, besides hello, health and suspect.
_OPS = ("facade_claim", "facade", "track", "sector_claim", "sector_searched", "sector_solid", "sector_release",
        "floor_transit", "victim_reported", "victim_seen", "exit_spotted", "exit_found",
        "exit_segment", "exit_door", "exit_portal", "exit_blocked",
        "segment_traversed", "zone_take", "zone_free", "hazard",
        "rescue_go", "rescue_arrived", "victim_absent", "rescue_out",
        "rtb", "ready", "map_patch")

# Victim statuses.
REPORTED, CONFIRMED, ASSIGNED, REACHED, OUT, FALSE = (
    "reported", "confirmed", "assigned", "reached", "out", "false")

DEDUP_RADIUS = 2.0     # metres; a closer report on the same floor is a sighting
HOT_HEAT = 2           # heat level that closes a sector
FALSE_REPORT_LIMIT = 2
STAIR_COST = 4         # one floor of stair, in sector steps
STAIR_PASS = 3         # stair zones a robot must be ahead of another going its way to take the stair in front of it
ROUTE_UNKNOWN = 999    # sectors left on a way nobody can trace yet: more than any building has
MAP_SUB = 30           # map cells along one side of a sector, 0.1 m each
MAP_RUNS = 200         # most runs of cells one map_patch can carry, per list
UNKNOWN, FREE, OCCUPIED = 0, 1, 2
SIDES = ("S", "E", "N", "W")   # the sides of the outline, by the way each faces
OPENINGS_MOST = 32     # most openings one facade record can carry
PASSES_MOST = 8        # most passes one side is flown in
LEVEL_GAP = 1.0        # metres; floor heights further apart than this are two floors
GROUND_MOST = 1.0      # metres; a floor seen no higher than this is the ground floor
EVEN_MOST = 0.5        # metres two storeys may differ by and the floors still count as evenly spaced
SILL_MOST = 0.5        # an opening belongs to the highest floor no more than this above its foot


class Building:
    """The building as a grid of search sectors: the outline, which the
    team is given, cut into columns and rows, and the floors, which it is
    not given. The fold adds the floors when the survey of the outside is
    in. Nothing here describes the interior, and nothing says where the
    exit is.

    Sector ids are "F{floor}-{column letter}{row number}", with A1 at the
    south-west corner, so every agent names sectors the same way without a
    map.
    """

    def __init__(self, floors, cols, rows):
        self.floors = list(floors)
        self.cols, self.rows = cols, rows

    def sector_id(self, floor, col, row):
        return f"F{floor}-{chr(ord('A') + col)}{row + 1}"

    def parse(self, sector):
        """(floor, col, row) of a sector id, or None if it is not one."""
        m = _SECTOR.fullmatch(sector) if isinstance(sector, str) else None
        if m is None:
            return None
        floor, col, row = int(m[1]), ord(m[2]) - ord("A"), int(m[3]) - 1
        if (floor in self.floors and 0 <= col < self.cols
                and 0 <= row < self.rows
                and self.sector_id(floor, col, row) == sector):
            return floor, col, row
        return None

    def sectors(self, floor=None):
        """Every sector id, floor by floor, row-major from the south-west."""
        return [self.sector_id(f, c, r)
                for f in self.floors if floor in (None, f)
                for r in range(self.rows) for c in range(self.cols)]


def plaza():
    """The Plaza Hotel wing of worlds/plaza_east_wing.wbt with its floors
    already known: three floors of 6 by 6 sectors. For tests of the rules
    that come after the survey."""
    return Building(floors=[1, 2, 3], cols=6, rows=6)


def site():
    """What the team is given of the same building: its outline, 6 by 6
    sectors, and no floors."""
    return Building(floors=[], cols=6, rows=6)


PLAZA = plaza()
SITE = site()


def canonical_snapshot(st) -> dict:
    """The language-neutral view of a folded state.

    This is the cross-implementation contract. Every fold must produce an
    equal snapshot for every prefix of the same log. Everything is sorted,
    and derived values are included, so the comparison covers the rules and
    never depends on hash order.
    """
    return {
        "roster": {a: dict(sorted(r.items()))
                   for a, r in sorted(st.roster.items())},
        "floors": list(st.building.floors),
        "levels": list(st.levels),
        "facade_claims": dict(sorted(st.facade_claims.items())),
        "facades": {s: {"by": f["by"], "top": f["top"],
                        "openings": [list(o) for o in f["openings"]]}
                    for s, f in sorted(st.facades.items())},
        "facade_parts": {k: {"by": f["by"], "top": f["top"], "more": f["more"],
                             "openings": [list(o) for o in f["openings"]]}
                         for k, f in sorted(st.facade_parts.items())},
        "openings": {str(f): [list(o) for o in v]
                     for f, v in sorted(st.openings.items())},
        "tracks": {a: list(t) for a, t in sorted(st.tracks.items())},
        "sector_claims": dict(sorted(st.sector_claims.items())),
        "searched": dict(sorted(st.searched.items())),
        "solid": dict(sorted(st.solid.items())),
        "floor_of": dict(sorted(st.floor_of.items())),
        "victims": [
            {**{k: v[k] for k in ("id", "floor", "sector", "x", "y", "z",
                                  "reporter", "confirmed", "status", "robot")},
             "witnesses": sorted(v["witnesses"])}
            for v in st.victims
        ],
        "exit_verified": sorted(st.exit_verified),
        "exit_blocked": sorted(st.exit_blocked),
        "exit_traversed": sorted(st.exit_traversed),
        "exit_doors": {str(f): o for f, o in sorted(st.exit_doors.items())},
        "exit_seen": {str(f): dict(sorted(e.items()))
                      for f, e in sorted(st.exit_seen.items())},
        "exit_door_at": {str(f): list(d) for f, d in sorted(st.exit_door_at.items())},
        "exit_out": None if st.exit_out is None else list(st.exit_out),
        "exit_segs": {s: dict(sorted(e.items()))
                      for s, e in sorted(st.exit_segs.items())},
        "exit_geom": {s: list(g) for s, g in sorted(st.exit_geom.items())},
        "zones": dict(sorted(st.zones.items())),
        "zone_way": dict(sorted(st.zone_way.items())),
        "exit_usable": [f for f in st.building.floors if st.exit_usable(f)],
        "exit_mapper": st.exit_mapper(),
        "exit_spot": None if st.exit_spot is None else list(st.exit_spot),
        "exit_found_at": None if st.mapper_at is None else list(st.mapper_at),
        "hazards": {s: dict(sorted(w.items()))
                    for s, w in sorted(st.hazards.items())},
        "hot": sorted(st.hot),
        "rescue": dict(sorted(st.rescue.items())),
        "map": {str(f): {"free": s[0], "occ": s[1], "free_sum": s[2], "occ_sum": s[3]}
                for f, s in sorted(st.map_stat.items())},
        "map_by": dict(sorted(st.map_by.items())),
        "assignments": dict(sorted(st.assignments().items())),
        "priority_sectors": st.priority_sectors(),
        "false_reports": dict(sorted(st.false_reports.items())),
        "grounded": sorted(st.grounded),
        "unhealthy": sorted(st.unhealthy),
        "distrusted": sorted(st.distrusted),
        "health_seq": dict(sorted(st.health_seq.items())),
        "epoch": st.epoch,
        "phase": st.phase,
    }


class SarState(ReplicatedState):
    """Deterministic fold of the consensus-ordered record stream, identical on
    every drone, every robot and the viewer.

    Keep every branch pure and dependent only on the log. `dispatch_on` is
    "first_report" (the default) or "confirmed", and it must be the same on
    every peer.
    """

    def __init__(self, building=SITE, dispatch_on="first_report"):
        self.site = building
        self.dispatch_on = dispatch_on
        super().__init__()        # sets epoch = 0 and calls wipe()

    def wipe(self) -> None:
        self.roster: dict[str, dict] = {}        # agent -> vendor, kind, role
        # --- the survey of the outside ---
        # The floors are the fold's to add, so each state has a grid of
        # its own.
        self.building = Building(self.site.floors, self.site.cols, self.site.rows)
        self.levels: list[float] = []            # height of each floor, lowest first
        self.facade_claims: dict[str, str] = {}  # side, or side and pass -> the drone flying it
        self.facade_parts: dict[str, dict] = {}  # side and pass -> what that pass saw, until its side is in
        self.facades: dict[str, dict] = {}       # side -> who flew it, its top, its openings
        self.openings: dict[int, list] = {}      # floor -> [x, y, nx, ny, z0, z1, width] each
        self.tracks: dict[str, list] = {}        # drone -> [x, y, z, vx, vy, vz, gx, gy, gz], the latest it said
        # --- search ---
        self.sector_claims: dict[str, str] = {}  # sector -> drone, exclusive
        self.searched: dict[str, str] = {}       # sector -> who searched it
        self.solid: dict[str, str] = {}          # sector -> who called it wall
        self.floor_of: dict[str, int] = {}       # drone -> floor it is on
        # --- victims, in report order ---
        self.victims: list[dict] = []
        self.false_reports: dict[str, int] = {}  # reporter -> finds proved false
        # --- exit route ---
        self.exit_verified: set[str] = set()
        self.exit_blocked: set[str] = set()
        self.exit_traversed: set[str] = set()
        self.exit_doors: dict[int, bool] = {}    # floor -> stair door open
        self.exit_seen: dict[int, dict] = {}     # floor -> where a drone saw the stair door
        self.exit_door_at: dict[int, list] = {}  # floor -> [x, y, ix, iy], (ix, iy) pointing into the stair
        self.exit_out = None                     # [x, y, ox, oy]: the door out, (ox, oy) pointing outside
        self.exit_spot = None                    # [x, y, ox, oy]: the door out as a drone saw it from outside
        self.mapper = None                       # the exit mapper
        self.mapper_at = None                    # [x, y]: where the exit was first seen
        self.exit_segs: dict[str, dict] = {}     # segment -> its storey and how many make that storey
        self.exit_geom: dict[str, list] = {}     # segment -> [x0, y0, x1, y1, z0, z1, climbs]
        self.zones: dict[str, str] = {}          # zone -> the robot moving through it
        self.zone_way: dict[str, str | None] = {}   # robot on the stair -> "up" or "down"
        # --- hazards ---
        self.hazards: dict[str, dict[str, int]] = {}   # sector -> witness -> heat
        self.hot: set[str] = set()
        # --- rescue ---
        self.rescue: dict[str, str] = {}         # robot -> victim it holds
        # --- the map the team has built, one grid of cells per floor ---
        b = self.building
        self.map_nx, self.map_ny = b.cols * MAP_SUB, b.rows * MAP_SUB
        self.map = {}                            # floor -> cell -> state
        self.map_who = {}                        # floor -> cell -> index into map_agents, plus 1
        self.map_agents: list[str] = []          # in order of first contribution
        self.map_by: dict[str, int] = {}         # agent -> cells it was first to see
        # floor -> [free cells, occupied cells, sum of free indices, sum of occupied indices]
        self.map_stat = {}
        self._map_floors()
        # --- health ---
        self.grounded: set[str] = set()          # drones that submitted rtb
        self.unhealthy: set[str] = set()         # failed or silent
        self.distrusted: set[str] = set()        # caught lying, for good
        self.health_seq: dict[str, int] = {}
        self.phase = SEARCHING if b.floors else SURVEYING

    # ---- fold one same-epoch record (consensus order) ----
    def apply_record(self, rec: dict) -> None:
        op, agent = rec.get("op"), rec.get("agent")
        if op == "hello":
            self._hello(agent, rec)
        elif op == "health":
            self._health(agent, rec.get("seq"), rec.get("ok"))
        elif op == "suspect":
            self._suspect(agent, rec.get("victim_agent"), rec.get("seen_seq"))
        elif op == "track" and agent in self.distrusted and agent not in self.unhealthy:
            # A drone caught lying is out of the search, but it is still in
            # the air, and the others have to know where to steer round it.
            self._op_track(agent, rec)
        elif self._can_act(agent) and isinstance(op, str) and op in _OPS:
            getattr(self, "_op_" + op)(agent, rec)
        self._pass_mapper()
        self._recompute_phase()

    # ---- who may act ----
    def _known(self, agent) -> bool:
        return isinstance(agent, str) and agent in self.roster

    def _can_act(self, agent) -> bool:
        return (self._known(agent) and agent not in self.unhealthy
                and agent not in self.distrusted)

    def _kind(self, agent):
        return self.roster[agent]["kind"] if self._known(agent) else None

    def _hello(self, agent, rec) -> None:
        # First hello wins. An agent cannot change its vendor or role later.
        kind = rec.get("kind")
        if (not isinstance(agent, str) or _AGENT.fullmatch(agent) is None
                or agent in self.roster
                or kind not in ("drone", "robot", "console")):
            return
        self.roster[agent] = {"vendor": _as_str(rec.get("vendor")),
                              "kind": kind,
                              "role": _as_str(rec.get("role"))}

    # ---- the survey of the outside ----
    def _map_floors(self) -> None:
        cells = self.map_nx * self.map_ny
        for f in self.building.floors:
            if f not in self.map:
                self.map[f] = bytearray(cells)
                self.map_who[f] = bytearray(cells)
                self.map_stat[f] = [0, 0, 0, 0]

    def _op_track(self, agent, rec) -> None:
        # Where a drone is, how it is moving and the point it is making
        # for, by its own reckoning.
        t = [rec.get(k) for k in ("x", "y", "z", "vx", "vy", "vz", "gx", "gy", "gz")]
        if self._kind(agent) == "drone" and all(_is_num(v) for v in t):
            self.tracks[agent] = t

    def _op_facade_claim(self, agent, rec) -> None:
        # One pass of one side per drone, first claim in consensus order
        # wins, and a side that is in is not flown again. A pass above the
        # first waits for the one under it to be held, or to have seen more
        # wall above it.
        side, k = rec.get("side"), _pass_of(rec)
        if (self._kind(agent) == "drone" and agent not in self.grounded
                and isinstance(side, str) and side in SIDES and k is not None
                and side not in self.facades and facade_key(side, k) not in self.facade_claims
                and facade_key(side, k) not in self.facade_parts
                and agent not in self.facade_claims.values()
                and (k == 0 or facade_key(side, k - 1) in self.facade_claims
                     or self.facade_parts.get(facade_key(side, k - 1), {}).get("more") is True)):
            self.facade_claims[facade_key(side, k)] = agent

    def _op_facade(self, agent, rec) -> None:
        # Only the drone that holds a side reports it. An opening is
        # [x, y, nx, ny, z0, z1, width, floor height]: where its middle is
        # on the outside face, the unit vector pointing out of it, its foot
        # and its head, how wide it is, and the height of the floor seen
        # through it, or null if none was. A record with any bad part is
        # dropped whole.
        side, top, got = rec.get("side"), rec.get("top"), rec.get("openings")
        k, more = _pass_of(rec), rec.get("more", False)
        if (not isinstance(side, str) or k is None or not isinstance(more, bool)
                or self.facade_claims.get(facade_key(side, k)) != agent
                or not _is_num(top) or not isinstance(got, list) or len(got) > OPENINGS_MOST):
            return
        openings = []
        for o in got:
            if (not isinstance(o, list) or len(o) != 8 or not all(_is_num(v) for v in o[:7])
                    or not (o[7] is None or _is_num(o[7]))):
                return
            openings.append(list(o))
        del self.facade_claims[facade_key(side, k)]
        self.facade_parts[facade_key(side, k)] = {"by": agent, "top": top, "more": more,
                                                   "openings": openings}
        parts = []
        for j in range(PASSES_MOST):
            part = self.facade_parts.get(facade_key(side, j))
            if part is None:
                return                     # a pass under the last one is still out
            parts.append(part)
            if not part["more"]:
                break
        else:
            return
        # The side is in. An opening two passes both saw is kept once, as
        # far as either saw it: each pass sees an opening from its own
        # height, and from off square it sees less of it.
        kept = []
        for part in parts:
            for o in part["openings"]:
                kept.append(list(o))
                while True:
                    hit = next(((x, y) for x in range(len(kept)) for y in range(x + 1, len(kept))
                                if _overlap(kept[x], kept[y])), None)
                    if hit is None:
                        break
                    kept[hit[0]] = _joined(kept[hit[0]], kept[hit[1]])
                    del kept[hit[1]]
        for key in [key for key in self.facade_parts if key[0] == side]:
            del self.facade_parts[key]
        for key in [key for key in self.facade_claims if key[0] == side]:
            del self.facade_claims[key]
        self.facades[side] = {"by": parts[0]["by"], "top": max(p_["top"] for p_ in parts),
                              "openings": kept}
        self._levels()

    def _levels(self) -> None:
        """The floors, from the survey: the distinct floor heights seen
        through the openings, lowest first, and each opening on the highest
        floor that is not above its foot.

        They are made as soon as the sides in show every floor, so drones
        can go in while the rest of the outside is still being flown, or
        else once all four sides are in. The sides in show every floor when
        the lowest floor seen is the ground floor, there are two or more,
        they are evenly spaced, and one more storey on top of the highest
        comes to the top of the wall, give or take a metre: a floor missed
        between them, or above them, would break one of those. A floor
        keeps its number once it has one. A side that comes in later adds
        its openings, and a floor higher than any yet. A height between two
        floors, or under the first, is no new floor: its openings go on the
        floor under them, as any opening does."""
        if self.site.floors:
            return                         # a building given with its floors
        sides = [s for s in SIDES if s in self.facades]
        every = [o for s in sides for o in self.facades[s]["openings"]]
        heights = sorted(o[7] for o in every if o[7] is not None)
        levels = list(self.levels)
        for z in heights:
            if not levels or z - levels[-1] > LEVEL_GAP:
                levels.append(z)
        if not self.levels and len(sides) < len(SIDES) and not _whole(
                levels, max(self.facades[s]["top"] for s in sides)):
            return
        self.levels = levels
        self.building.floors = list(range(1, len(levels) + 1))
        self.openings = {f: [] for f in self.building.floors}
        for o in every:
            under = [f for f, z in zip(self.building.floors, levels) if z <= o[4] + SILL_MOST]
            if under:
                self.openings[under[-1]].append(o[:7])
        for v in self.openings.values():
            v.sort()
        self._map_floors()

    # ---- search ----
    def _op_sector_claim(self, agent, rec) -> None:
        sector = rec.get("sector")
        ok = (self.phase != DONE
              and self._kind(agent) == "drone"
              and agent not in self.grounded
              and self.building.parse(sector) is not None
              and sector not in self.searched
              and sector not in self.solid
              and sector not in self.hot
              and sector not in self.sector_claims
              and agent not in self.sector_claims.values())
        if ok:
            self.sector_claims[sector] = agent

    def _op_sector_searched(self, agent, rec) -> None:
        # Only the holder can credit a sector.
        sector = rec.get("sector")
        if isinstance(sector, str) and self.sector_claims.get(sector) == agent:
            del self.sector_claims[sector]
            self.searched[sector] = agent

    def _op_sector_solid(self, agent, rec) -> None:
        sector = rec.get("sector")
        if isinstance(sector, str) and self.sector_claims.get(sector) == agent:
            del self.sector_claims[sector]
            self.solid[sector] = agent

    def _op_sector_release(self, agent, rec) -> None:
        sector = rec.get("sector")
        if isinstance(sector, str) and self.sector_claims.get(sector) == agent:
            del self.sector_claims[sector]

    def _op_floor_transit(self, agent, rec) -> None:
        to = _as_int(rec.get("to"))
        if self._kind(agent) != "drone" or to not in self.building.floors:
            return
        self.floor_of[agent] = to
        self._release_claims(agent)     # a drone between floors holds nothing

    # ---- victims ----
    def _victim(self, vid):
        for v in self.victims:
            if v["id"] == vid:
                return v
        return None

    def _op_victim_reported(self, agent, rec) -> None:
        seq, sector = _as_int(rec.get("seq")), rec.get("sector")
        x, y, z = rec.get("x"), rec.get("y"), rec.get("z")
        where = self.building.parse(sector)
        if (seq is None or where is None
                or where[0] != _as_int(rec.get("floor"))
                or not all(_is_num(v) for v in (x, y, z))):
            return
        floor = where[0]
        for v in self.victims:
            if (v["floor"] == floor and v["status"] not in (OUT, FALSE)
                    and (v["x"] - x) * (v["x"] - x)
                    + (v["y"] - y) * (v["y"] - y)
                    <= DEDUP_RADIUS * DEDUP_RADIUS):
                self._sighting(agent, v)
                return
        vid = f"V-{agent}-{seq}"
        if self._victim(vid) is None:
            self.victims.append({
                "id": vid, "floor": floor, "sector": sector,
                "x": x, "y": y, "z": z, "reporter": agent,
                "witnesses": {agent}, "confirmed": False,
                "status": REPORTED, "robot": None})

    def _op_victim_seen(self, agent, rec) -> None:
        v = self._victim(rec.get("victim"))
        if v is not None and v["status"] not in (OUT, FALSE):
            self._sighting(agent, v)

    def _sighting(self, agent, v) -> None:
        v["witnesses"].add(agent)
        if len(v["witnesses"]) >= 2:
            self._confirm(v)

    def _confirm(self, v) -> None:
        v["confirmed"] = True
        if v["status"] == REPORTED:
            v["status"] = CONFIRMED

    # ---- exit route ----
    def exit_mapper(self):
        """The drone whose word verifies the exit route right now, or None
        while nobody has seen an exit."""
        return self.mapper

    def _found(self, agent, x, y) -> None:
        """A drone saw an exit. The first to see one is the exit mapper."""
        if self.mapper_at is None:
            self.mapper, self.mapper_at = agent, [x, y]

    def _pass_mapper(self) -> None:
        """A mapper that can no longer act, or has landed, hands the role to
        the drone that can whose last track is nearest where the exit was
        seen, nearest by squared distance, ties to the lower id. Drones with
        no track come after, by id. Every peer does this at the same place
        in the log, so every peer names the same one."""
        if self.mapper_at is None:
            return
        able = sorted(a for a, r in self.roster.items()
                      if r["kind"] == "drone" and self._can_act(a) and a not in self.grounded)
        if self.mapper in able:
            return
        x, y = self.mapper_at
        best = None
        for a in able:
            t = self.tracks.get(a)
            key = (0, (t[0] - x) ** 2 + (t[1] - y) ** 2, a) if t is not None else (1, 0, a)
            if best is None or key < best:
                best = key
        self.mapper = None if best is None else best[2]

    def _op_exit_spotted(self, agent, rec) -> None:
        # A drone saw the door out of the building from outside. The first
        # sighting stands. Only the mapper's exit_portal opens it.
        at = [rec.get("x"), rec.get("y"), rec.get("ox"), rec.get("oy")]
        if self._kind(agent) != "drone" or self.exit_spot is not None or not all(_is_num(v) for v in at):
            return
        self.exit_spot = at
        self._found(agent, at[0], at[1])

    def _op_exit_found(self, agent, rec) -> None:
        # A drone saw an exit stair door. The first report for a floor
        # stands. It only sends the mapper there: it opens nothing.
        floor, sector = _as_int(rec.get("floor")), rec.get("sector")
        where = self.building.parse(sector)
        at = [rec.get("x"), rec.get("y"), rec.get("ix"), rec.get("iy")]
        if (self._kind(agent) != "drone" or where is None or where[0] != floor
                or floor in self.exit_seen or not all(_is_num(v) for v in at)):
            return
        # (ix, iy) points through the door, into the stair.
        self.exit_seen[floor] = {"sector": sector, "x": at[0], "y": at[1],
                                 "ix": at[2], "iy": at[3], "by": agent}
        self._found(agent, at[0], at[1])

    def _op_exit_segment(self, agent, rec) -> None:
        seg = rec.get("seg")
        if (agent != self.exit_mapper() or not isinstance(seg, str)
                or _SEG.fullmatch(seg) is None):
            return
        if rec.get("ok") is not True:
            self.exit_blocked.add(seg)
            return
        if seg not in self.exit_segs:
            # The first verification says which storey the segment is part
            # of and how many segments that storey has.
            storey, of = _as_int(rec.get("storey")), _as_int(rec.get("of"))
            if storey not in self.building.floors or of is None or not 1 <= of <= 8:
                return
            self.exit_segs[seg] = {"storey": storey, "of": of}
        rect, z0, z1, climbs = rec.get("rect"), rec.get("z0"), rec.get("z1"), rec.get("climbs")
        if (isinstance(rect, list) and len(rect) == 4 and all(_is_num(v) for v in rect)
                and _is_num(z0) and _is_num(z1) and isinstance(climbs, str)
                and len(climbs) <= 8):
            self.exit_geom[seg] = [*rect, z0, z1, climbs]
        self.exit_verified.add(seg)
        self.exit_blocked.discard(seg)

    def _op_exit_door(self, agent, rec) -> None:
        floor = _as_int(rec.get("floor"))
        if agent != self.exit_mapper() or floor not in self.building.floors:
            return
        self.exit_doors[floor] = rec.get("open") is True
        at = [rec.get("x"), rec.get("y"), rec.get("ix"), rec.get("iy")]
        if all(_is_num(v) for v in at):
            self.exit_door_at[floor] = at

    def _op_exit_portal(self, agent, rec) -> None:
        # The door out of the building at the foot of the exit stair.
        at = [rec.get("x"), rec.get("y"), rec.get("ox"), rec.get("oy")]
        if agent == self.exit_mapper() and all(_is_num(v) for v in at):
            self.exit_out = at

    def _op_exit_blocked(self, agent, rec) -> None:
        # Any agent that can act may block a segment.
        seg = rec.get("seg")
        if isinstance(seg, str) and _SEG.fullmatch(seg) is not None:
            self.exit_blocked.add(seg)

    def _op_segment_traversed(self, agent, rec) -> None:
        seg = rec.get("seg")
        if (self._kind(agent) == "robot" and isinstance(seg, str) and seg in self.exit_verified
                and seg not in self.exit_blocked):
            self.exit_traversed.add(seg)

    def exit_segments(self, floor):
        """The verified segments between the ground and `floor`, sorted, or
        None while a storey on the way is not known in full."""
        out = []
        for k in self.building.floors:
            if k >= floor:
                break
            segs = sorted(s for s, e in self.exit_segs.items() if e["storey"] == k)
            if not segs or len(segs) != self.exit_segs[segs[0]]["of"]:
                return None
            out += segs
        return out

    def exit_usable(self, floor) -> bool:
        """True when a robot may go between the outside and `floor` by the
        exit stair: the way out is known, every segment on the way is
        verified and not blocked, and the floor's stair door is open."""
        if floor not in self.building.floors or self.exit_out is None:
            return False
        segs = self.exit_segments(floor)
        return (segs is not None
                and all(s in self.exit_verified and s not in self.exit_blocked
                        for s in segs)
                and self.exit_doors.get(floor) is True
                and floor in self.exit_door_at)

    def exit_sector(self, floor):
        """(col, row) of the sector a floor's stair door is in, or None
        while nobody has seen it."""
        e = self.exit_seen.get(floor)
        return None if e is None else self.building.parse(e["sector"])[1:]

    # ---- zones ----
    def _zones(self, v):
        if (not isinstance(v, list) or not 1 <= len(v) <= 8
                or not all(isinstance(z, str) for z in v)):
            return None
        fl = self.building.floors
        if not fl:
            return None                  # no floor is known yet, so no zone is
        names = ({f"F{f}" for f in fl} | {f"S{f}{h}" for f in fl[:-1] for h in "ambt"}
                 | {f"S{fl[0]}h"})
        return v if all(z in names for z in v) else None

    def zone_rank(self, z):
        """How high up the stair a zone is: 0 for the hall, then one more
        for every flight and landing above it."""
        if z[-1] == "h":
            return 0
        return 4 * (int(z[1:-1]) - self.building.floors[0]) + "ambt".index(z[-1]) + 1

    def zone_meets(self, agent, zones, way):
        """The robot that `agent` would meet head on if it took these stair
        zones going `way`, or None. Two robots going opposite ways meet
        when the one going down is above the one going up. When it is
        below, they are walking apart and both may go on. A robot that
        gave no way counts as coming from both sides."""
        mine = [self.zone_rank(z) for z in zones if z[0] == "S"]
        mine += [self.zone_rank(z) for z, a in self.zones.items() if a == agent and z[0] == "S"]
        if not mine:
            return None
        for z, a in sorted(self.zones.items()):
            if z[0] != "S" or a == agent:
                continue
            other = self.zone_way.get(a)
            if other == way and way is not None:
                continue
            r = self.zone_rank(z)
            if (way is None or other is None or (way == "up" and r > min(mine))
                    or (way == "down" and r < max(mine))):
                return a
        return None

    def zone_passes(self, agent, zones, way):
        """True when `agent`, going `way`, may have these stair zones from
        the robots that hold them: each holder goes the same way and is
        STAIR_PASS ranks or more behind `agent`, so `agent` is the one in
        front and the holder follows it out. Zones no other robot holds
        pass too."""
        held = {self.zones[z] for z in zones if self.zones.get(z, agent) != agent}
        if not held:
            return True
        if way is None or any(z[0] != "S" for z in zones if self.zones.get(z, agent) != agent):
            return False
        have = [self.zone_rank(z) for z, a in self.zones.items() if a == agent and z[0] == "S"]
        mine = [self.zone_rank(z) for z in zones if z[0] == "S"] + have
        if not mine:
            return False
        for z in zones:
            # Never one behind where it is already.
            if have and self.zones.get(z, agent) != agent and (
                    self.zone_rank(z) > max(have) if way == "down" else self.zone_rank(z) < min(have)):
                return False
        for b in sorted(held):
            if self.zone_way.get(b) != way:
                return False
            theirs = [self.zone_rank(z) for z, a in self.zones.items() if a == b and z[0] == "S"]
            if way == "down" and max(theirs) - max(mine) < STAIR_PASS:
                return False
            if way == "up" and min(mine) - min(theirs) < STAIR_PASS:
                return False
        return True

    def _op_zone_take(self, agent, rec) -> None:
        zones = self._zones(rec.get("zones"))
        clear = self._zones(rec["clear"]) if "clear" in rec else []
        way = rec.get("dir")
        if (self._kind(agent) != "robot" or zones is None or clear is None
                or not (way is None or way == "up" or way == "down")
                or any(self.zones.get(z, agent) != agent for z in clear)
                or not self.zone_passes(agent, zones, way)):
            return
        if any(z[0] == "S" for z in zones):
            # A robot on the stair keeps to the way it is going, and no
            # robot is let onto it towards one coming the other way.
            if self.zone_way.get(agent, way) != way or self.zone_meets(agent, zones, way) is not None:
                return
            self.zone_way[agent] = way
        for z in zones:
            self.zones[z] = agent

    def _op_zone_free(self, agent, rec) -> None:
        for z in self._zones(rec.get("zones")) or []:
            if self.zones.get(z) == agent:
                del self.zones[z]
        self._zone_ways()

    def _zone_ways(self) -> None:
        """A robot's way on the stair lasts as long as it holds a part of it."""
        on = {a for z, a in self.zones.items() if z[0] == "S"}
        self.zone_way = {a: w for a, w in self.zone_way.items() if a in on}

    # ---- hazards ----
    def _op_hazard(self, agent, rec) -> None:
        sector, heat = rec.get("sector"), _as_int(rec.get("heat"))
        if self.building.parse(sector) is None or heat is None:
            return
        witnesses = self.hazards.setdefault(sector, {})
        witnesses[agent] = max(heat, witnesses.get(agent, 0))
        hot = [a for a, h in witnesses.items() if h >= HOT_HEAT]
        # Two distinct witnesses, or one ground robot. The fold does not know
        # where a robot stands, so it takes a robot's word for its own sector.
        if len(hot) >= 2 or any(self._kind(a) == "robot" for a in hot):
            self.hot.add(sector)
            self.sector_claims.pop(sector, None)

    # ---- rescue ----
    def _assignable(self, v) -> bool:
        if v["robot"] is not None:
            return False
        if self.dispatch_on == "confirmed":
            return v["status"] == CONFIRMED
        return v["status"] in (REPORTED, CONFIRMED)

    def _cost(self, v) -> int:
        _, col, row = self.building.parse(v["sector"])
        at = self.exit_sector(v["floor"])
        steps = 0 if at is None else abs(col - at[0]) + abs(row - at[1])
        return (v["floor"] - self.building.floors[0]) * STAIR_COST + steps

    def assignments(self) -> dict:
        """Which free robot should take which waiting victim, as {robot:
        victim id}.

        Free robots in id order are paired with waiting victims in order of
        how few sectors on their way from the fire exit are still to be
        searched, then of distance from the fire exit (floors first, then
        sector steps from the floor's stair door once a drone has seen it),
        ties going to the earlier report. A robot takes up its pairing when
        it has a safe route, so the victim whose way is searched first is
        the one it goes for. Robots wait at the exit, so the pairing is the
        same for all of them and needs no robot positions.
        """
        robots = sorted(a for a, r in self.roster.items()
                        if r["kind"] == "robot" and self._can_act(a)
                        and a not in self.rescue)
        waiting = [(self.route_left(v), self._cost(v), i, v["id"])
                   for i, v in enumerate(self.victims) if self._assignable(v)]
        return {r: w[-1] for r, w in zip(robots, sorted(waiting))}

    def _op_rescue_go(self, agent, rec) -> None:
        vid = rec.get("victim")
        if not isinstance(vid, str) or self.assignments().get(agent) != vid:
            return
        v = self._victim(vid)
        v["status"], v["robot"] = ASSIGNED, agent
        self.rescue[agent] = vid

    def _held(self, agent, rec, status):
        """The victim `agent` holds, if the record names it and it is in
        `status`."""
        vid = rec.get("victim")
        if not isinstance(vid, str) or self.rescue.get(agent) != vid:
            return None
        v = self._victim(vid)
        return v if v["status"] == status else None

    def _op_rescue_arrived(self, agent, rec) -> None:
        v = self._held(agent, rec, ASSIGNED)
        if v is not None:
            v["status"], v["confirmed"] = REACHED, True

    def _op_victim_absent(self, agent, rec) -> None:
        v = self._held(agent, rec, ASSIGNED)
        if v is None:
            return
        v["status"], v["robot"] = FALSE, None
        del self.rescue[agent]
        if v["confirmed"]:
            # Two witnesses, or a robot that reached it, already vouched for
            # this find. It was real and has since moved, for example with a
            # robot that failed while carrying it. Nobody lied.
            return
        reporter = v["reporter"]
        self.false_reports[reporter] = self.false_reports.get(reporter, 0) + 1
        if (self.false_reports[reporter] >= FALSE_REPORT_LIMIT
                and reporter not in self.distrusted):
            self.distrusted.add(reporter)
            self._withdraw(reporter)

    def _op_rescue_out(self, agent, rec) -> None:
        v = self._held(agent, rec, REACHED)
        if v is not None:
            v["status"], v["robot"] = OUT, None
            del self.rescue[agent]

    # ---- the map ----
    def _runs(self, v):
        """A list of cell runs [start, length, start, length, ...] as pairs,
        or None if any part of it is not one."""
        if not isinstance(v, list) or len(v) % 2 or len(v) > 2 * MAP_RUNS:
            return None
        cells, out = self.map_nx * self.map_ny, []
        for k in range(0, len(v), 2):
            start, n = _as_int(v[k]), _as_int(v[k + 1])
            if start is None or n is None or start < 0 or n < 1 or start + n > cells:
                return None
            out.append((start, n))
        return out

    def _op_map_patch(self, agent, rec) -> None:
        # What an agent's range sensor showed. A cell is unknown until
        # someone sees it. Free never overwrites occupied, and occupied
        # overwrites free, so the order of two agents' patches cannot hide a
        # wall. A patch with any bad part is dropped whole.
        floor = _as_int(rec.get("floor"))
        free, occ = self._runs(rec.get("free", [])), self._runs(rec.get("occ", []))
        if (self._kind(agent) not in ("drone", "robot") or floor not in self.building.floors
                or free is None or occ is None):
            return
        m, who, stat = self.map[floor], self.map_who[floor], self.map_stat[floor]
        seen = 0
        if agent not in self.map_agents:
            self.map_agents.append(agent)
        mark = self.map_agents.index(agent) + 1
        for start, n in free:
            for c in range(start, start + n):
                if m[c] == UNKNOWN:
                    m[c], who[c] = FREE, mark
                    stat[0] += 1
                    stat[2] += c + 1
                    seen += 1
        for start, n in occ:
            for c in range(start, start + n):
                if m[c] == OCCUPIED:
                    continue
                if m[c] == FREE:
                    stat[0] -= 1
                    stat[2] -= c + 1
                else:
                    who[c] = mark
                    seen += 1
                m[c] = OCCUPIED
                stat[1] += 1
                stat[3] += c + 1
        if seen:
            self.map_by[agent] = self.map_by.get(agent, 0) + seen

    def map_cells(self, floor):
        """The floor's cells as runs [value, count, ...], row-major from the
        south-west. Value 0 is unknown. Otherwise it is 2k + 1 for a free
        cell and 2k + 2 for an occupied one, first seen by map_agents[k]."""
        m, who, out = self.map[floor], self.map_who[floor], []
        for c in range(len(m)):
            v = 0 if m[c] == UNKNOWN else 2 * (who[c] - 1) + m[c]
            if out and out[-2] == v:
                out[-1] += 1
            else:
                out += [v, 1]
        return out

    def _op_rtb(self, agent, rec) -> None:
        if self._kind(agent) == "drone":
            self.grounded.add(agent)
            self._release_claims(agent)

    def _op_ready(self, agent, rec) -> None:
        self.grounded.discard(agent)

    # ---- health, uniform across vendors and tiers ----
    def _health(self, agent, seq, ok) -> None:
        seq = _as_int(seq)
        if not self._known(agent) or seq is None:
            return
        if seq <= self.health_seq.get(agent, -1):
            return                      # stale or duplicate beacon
        self.health_seq[agent] = seq
        if ok is True:
            self.unhealthy.discard(agent)
        elif agent not in self.unhealthy:
            self.unhealthy.add(agent)
            self._withdraw(agent)

    def _suspect(self, agent, victim, seen_seq) -> None:
        # Silence lease: acts only if the suspected agent has not beaconed
        # since the proposer's observation, so a late beacon voids every
        # in-flight suspicion and duplicates are no-ops.
        seen_seq = _as_int(seen_seq)
        if (not self._can_act(agent) or not self._known(victim)
                or seen_seq is None):
            return
        if (self.health_seq.get(victim, -1) == seen_seq
                and victim not in self.unhealthy):
            self.unhealthy.add(victim)
            self._withdraw(victim)

    def _release_claims(self, agent) -> None:
        self.sector_claims = {s: a for s, a in self.sector_claims.items()
                              if a != agent}
        self.facade_claims = {s: a for s, a in self.facade_claims.items()
                              if a != agent}

    def _withdraw(self, agent) -> None:
        """Take back what an agent that can no longer be relied on holds or
        vouched for. Its finds stay."""
        self._release_claims(agent)
        self.tracks.pop(agent, None)     # nobody steers round where it said it was
        # Its searched and solid sectors go back to the frontier.
        self.searched = {s: a for s, a in self.searched.items() if a != agent}
        self.solid = {s: a for s, a in self.solid.items() if a != agent}
        # A robot's victim goes back to the queue. A victim it had already
        # reached is known to be real.
        self.zones = {z: a for z, a in self.zones.items() if a != agent}
        self._zone_ways()
        vid = self.rescue.pop(agent, None)
        if vid is not None:
            v = self._victim(vid)
            v["robot"] = None
            v["status"] = CONFIRMED if v["confirmed"] else REPORTED

    # ---- derived state (identical on every agent) ----
    def _open(self, sector) -> bool:
        return (sector not in self.searched and sector not in self.solid
                and sector not in self.hot)

    def open_sectors(self, floor=None):
        """Sectors still to be searched, claimed or not."""
        return [s for s in self.building.sectors(floor) if self._open(s)]

    def claimable_sectors(self, floor=None):
        return [s for s in self.open_sectors(floor)
                if s not in self.sector_claims]

    def priority_sectors(self):
        """Open sectors between a floor's exit door and a victim waiting on
        that floor. Drones search these first, so a find changes everyone's
        next claim and a safe route opens for the robot.

        The route is a breadth-first path over the floor's sector grid that
        avoids solid and hot sectors. Neighbours are tried east, north, west,
        south, so every peer finds the same path.
        """
        wanted = set()
        for v in self.victims:
            if v["status"] in (REPORTED, CONFIRMED, ASSIGNED):
                wanted.update(s for s in self._sector_path(v) or () if self._open(s))
        return sorted(wanted)

    def _sector_path(self, v):
        """The sectors from the exit door of a victim's floor to the
        victim, by the path priority_sectors() describes, or None when no
        drone has seen that floor's exit or no path avoids the solid and
        hot sectors."""
        b = self.building
        floor, col, row = b.parse(v["sector"])
        start, goal = self.exit_sector(floor), (col, row)
        if start is None:
            return None
        parent, queue = {start: None}, [start]
        while queue and goal not in parent:
            c, r = queue.pop(0)
            for dc, dr in ((1, 0), (0, 1), (-1, 0), (0, -1)):
                n = (c + dc, r + dr)
                if not (0 <= n[0] < b.cols and 0 <= n[1] < b.rows):
                    continue
                sid = b.sector_id(floor, *n)
                if n in parent or sid in self.solid or sid in self.hot:
                    continue
                parent[n] = (c, r)
                queue.append(n)
        if goal not in parent:
            return None
        path, step = [], goal
        while step is not None:
            path.append(b.sector_id(floor, *step))
            step = parent[step]
        return path[::-1]

    def route_left(self, v):
        """How many sectors on a victim's path from its floor's exit door
        are still to be searched. ROUTE_UNKNOWN when there is no path yet."""
        path = self._sector_path(v)
        return ROUTE_UNKNOWN if path is None else sum(1 for s in path if self._open(s))

    def my_sector(self, me):
        for s, a in self.sector_claims.items():
            if a == me:
                return s
        return None

    def _recompute_phase(self) -> None:
        if not self.building.floors and not all(s in self.facades for s in SIDES):
            self.phase = SURVEYING
        elif any(v["status"] not in (OUT, FALSE) for v in self.victims):
            self.phase = EXTRACTING
        elif self.open_sectors():
            self.phase = SEARCHING
        else:
            self.phase = DONE


# The three folds must read a record the same way, so the reading is strict
# and spelled out here. Ids are short ASCII, which also makes sorting them
# the same in every language.
_AGENT = re.compile(r"[A-Za-z0-9_]{1,32}")
_SECTOR = re.compile(r"F([0-9]{1,3})-([A-Z])([0-9]{1,3})")
_SEG = re.compile(r"[A-Za-z0-9_-]{1,32}")
_MAX_INT = 2 ** 53 - 1


def _as_int(v):
    """An integer from a JSON number, or None. 3 and 3.0 are both 3, since
    not every JSON writer keeps them apart. Booleans are not numbers."""
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        return None
    if isinstance(v, float) and not (math.isfinite(v) and v.is_integer()):
        return None
    return int(v) if abs(v) <= _MAX_INT else None


def _as_str(v) -> str:
    return v if isinstance(v, str) else ""


def facade_key(side, k):
    """The key of a claim on, or a report of, pass k of a side: the side
    alone for the first pass, and the side and the pass for the others."""
    return side if k == 0 else f"{side}{k}"


def _whole(levels, top):
    """True when floor heights `levels`, lowest first, are every floor of a
    wall `top` metres high: see SarState._levels."""
    if len(levels) < 2 or levels[0] > GROUND_MOST:
        return False
    storey = (levels[-1] - levels[0]) / (len(levels) - 1)
    return (all(abs(b - a - storey) <= EVEN_MOST for a, b in zip(levels, levels[1:]))
            and abs(levels[-1] + storey - top) <= GROUND_MOST)


def _pass_of(rec):
    k = rec.get("pass", 0)
    if _is_num(k) and float(k).is_integer() and 0 <= k < PASSES_MOST:
        return int(k)
    return None


def _overlap(a, b) -> bool:
    """True when two openings in one side are the same one seen twice:
    they cross along the face and in height."""
    dx, dy, w = a[0] - b[0], a[1] - b[1], (a[6] + b[6]) / 2
    return dx * dx + dy * dy < w * w and min(a[5], b[5]) > max(a[4], b[4])


def _joined(a, b):
    """One opening that covers two sightings of it. The floor seen through
    it is the first sighting's, or the other's if the first saw none."""
    tx, ty = abs(a[3]), abs(a[2])          # along the face
    ca, cb = a[0] * tx + a[1] * ty, b[0] * tx + b[1] * ty
    lo = min(ca - a[6] / 2, cb - b[6] / 2)
    hi = max(ca + a[6] / 2, cb + b[6] / 2)
    mid = (lo + hi) / 2
    return [a[0] * ty + mid * tx, a[1] * tx + mid * ty, a[2], a[3],
            min(a[4], b[4]), max(a[5], b[5]), hi - lo, a[7] if a[7] is not None else b[7]]


def _is_num(v) -> bool:
    return (isinstance(v, (int, float)) and not isinstance(v, bool)
            and abs(v) < 1e300 and math.isfinite(v))
