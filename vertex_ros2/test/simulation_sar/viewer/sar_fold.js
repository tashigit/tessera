"use strict";
// The search and rescue fold, in JavaScript: the viewer's copy.
//
// The reference is Python, nodes/sar_fsm.py, and the rules are explained
// there. This file follows it branch for branch so the viewer can decode
// /vertex/event itself instead of trusting a summary.
//
// Copies of a rule are how a protocol drifts, so every copy is pinned to one
// file: fixtures/sar_conformance.json, a scripted record log plus the
// canonical state snapshot after every record. sar_fold.test.js replays it
// here under Node and test_sar_fsm.py replays it in Python. Change one and
// the other goes red at the record that diverged.
//
// Keep every branch pure and dependent only on the log.

const SURVEYING = "surveying", SEARCHING = "searching", EXTRACTING = "extracting", DONE = "done";
const REPORTED = "reported", CONFIRMED = "confirmed", ASSIGNED = "assigned",
  REACHED = "reached", OUT = "out", FALSE = "false";

const DEDUP_RADIUS = 2.0;
const HOT_HEAT = 2;
const FALSE_REPORT_LIMIT = 2;
const STAIR_COST = 4;
const STAIR_PASS = 3;    // stair zones a robot must be ahead of another going its way to take the stair in front of it
const MAP_SUB = 30;      // map cells along one side of a sector, 0.1 m each
const MAP_RUNS = 200;    // most runs of cells one map_patch can carry, per list
const UNKNOWN = 0, FREE = 1, OCCUPIED = 2;
const SIDES = ["S", "E", "N", "W"];   // the sides of the outline, by the way each faces
const OPENINGS_MOST = 32;  // most openings one facade record can carry
const PASSES_MOST = 8;     // most passes one side is flown in
const LEVEL_GAP = 1.0;     // metres; floor heights further apart than this are two floors
const SILL_MOST = 0.5;     // an opening belongs to the highest floor no more than this above its foot
const GROUND_MOST = 1.0;   // metres; a floor seen no higher than this is the ground floor
const EVEN_MOST = 0.5;     // metres two storeys may differ by and the floors still count as evenly spaced
const ROUTE_UNKNOWN = 999; // sectors left on a way nobody can trace yet: more than any building has

const AGENT = /^[A-Za-z0-9_]{1,32}$/;
const SECTOR = /^F([0-9]{1,3})-([A-Z])([0-9]{1,3})$/;
const SEG = /^[A-Za-z0-9_-]{1,32}$/;

// An integer from a JSON number, or null. Booleans are not numbers.
function asInt(v) {
  return typeof v === "number" && Number.isInteger(v) &&
    Math.abs(v) <= Number.MAX_SAFE_INTEGER ? v : null;
}
function asStr(v) { return typeof v === "string" ? v : ""; }
function isNum(v) { return typeof v === "number" && Number.isFinite(v) && Math.abs(v) < 1e300; }
// The key of a claim on, or a report of, pass k of a side.
function facadeKey(side, k) { return k === 0 ? side : `${side}${k}`; }
function passOf(rec) {
  const k = rec.pass === undefined ? 0 : rec.pass;
  return isNum(k) && Number.isInteger(k) && k >= 0 && k < PASSES_MOST ? k : null;
}
// True when floor heights `levels`, lowest first, are every floor of a
// wall `top` metres high: see _levels.
function whole(levels, top) {
  if (levels.length < 2 || levels[0] > GROUND_MOST) return false;
  const storey = (levels[levels.length - 1] - levels[0]) / (levels.length - 1);
  for (let i = 1; i < levels.length; i++) if (Math.abs(levels[i] - levels[i - 1] - storey) > EVEN_MOST) return false;
  return Math.abs(levels[levels.length - 1] + storey - top) <= GROUND_MOST;
}
// One opening that covers two sightings of it. The floor seen through it
// is the first sighting's, or the other's if the first saw none.
function joined(a, b) {
  const tx = Math.abs(a[3]), ty = Math.abs(a[2]);
  const ca = a[0] * tx + a[1] * ty, cb = b[0] * tx + b[1] * ty;
  const lo = Math.min(ca - a[6] / 2, cb - b[6] / 2), hi = Math.max(ca + a[6] / 2, cb + b[6] / 2);
  const mid = (lo + hi) / 2;
  return [a[0] * ty + mid * tx, a[1] * tx + mid * ty, a[2], a[3],
          Math.min(a[4], b[4]), Math.max(a[5], b[5]), hi - lo, a[7] !== null ? a[7] : b[7]];
}
// Two openings in one side that are the same one seen twice.
function overlap(a, b) {
  const dx = a[0] - b[0], dy = a[1] - b[1], w = (a[6] + b[6]) / 2;
  return dx * dx + dy * dy < w * w && Math.min(a[5], b[5]) > Math.max(a[4], b[4]);
}
function sortedObject(map) {
  return Object.fromEntries([...map.entries()].sort((a, b) => (a[0] < b[0] ? -1 : a[0] > b[0] ? 1 : 0)));
}

// The building as a grid of search sectors: the outline, which the team is
// given, and the floors, which it is not. The fold adds the floors when the
// survey of the outside is in. Nothing here says where the exit is.
class Building {
  constructor(floors, cols, rows) {
    this.floors = floors.slice();
    this.cols = cols;
    this.rows = rows;
  }

  sectorId(floor, col, row) {
    return "F" + floor + "-" + String.fromCharCode(65 + col) + (row + 1);
  }

  // [floor, col, row] of a sector id, or null if it is not one.
  parse(sector) {
    const m = typeof sector === "string" ? SECTOR.exec(sector) : null;
    if (!m) return null;
    const floor = parseInt(m[1], 10), col = m[2].charCodeAt(0) - 65, row = parseInt(m[3], 10) - 1;
    if (this.floors.includes(floor) && col >= 0 && col < this.cols && row >= 0 && row < this.rows &&
        this.sectorId(floor, col, row) === sector) {
      return [floor, col, row];
    }
    return null;
  }

  sectors(floor) {
    const out = [];
    for (const f of this.floors) {
      if (floor !== undefined && floor !== f) continue;
      for (let r = 0; r < this.rows; r++) for (let c = 0; c < this.cols; c++) out.push(this.sectorId(f, c, r));
    }
    return out;
  }
}

// What the team is given of the Plaza wing: its outline, and no floors.
function site() { return new Building([], 6, 6); }

function plaza() {
  return new Building([1, 2, 3], 6, 6);
}

class SarFold {
  constructor(building, dispatchOn) {
    this.site = building || site();
    this.dispatchOn = dispatchOn || "first_report";
    this.epoch = 0;
    this.wipe();
  }

  wipe() {
    this.roster = new Map();         // agent -> {vendor, kind, role}
    // The survey of the outside. The floors are the fold's to add, so each
    // fold has a grid of its own.
    this.building = new Building(this.site.floors, this.site.cols, this.site.rows);
    this.levels = [];                // height of each floor, lowest first
    this.facadeClaims = new Map();   // side, or side and pass -> the drone flying it
    this.facadeParts = new Map();    // side and pass -> {by, top, more, openings}, until its side is in
    this.facades = new Map();        // side -> {by, top, openings}
    this.openings = new Map();       // floor -> [x, y, nx, ny, z0, z1, width] each
    this.tracks = new Map();         // drone -> [x, y, z, vx, vy, vz, gx, gy, gz], the latest it said
    this.sectorClaims = new Map();   // sector -> drone
    this.searched = new Map();       // sector -> who searched it
    this.solid = new Map();          // sector -> who called it wall
    this.floorOf = new Map();        // drone -> floor
    this.victims = [];               // in report order
    this.falseReports = new Map();   // reporter -> count
    this.exitVerified = new Set();
    this.exitBlocked = new Set();
    this.exitTraversed = new Set();
    this.exitDoors = new Map();      // floor -> open
    this.exitSeen = new Map();       // floor -> where a drone saw the stair door
    this.exitDoorAt = new Map();     // floor -> [x, y, ix, iy], (ix, iy) pointing into the stair
    this.exitOut = null;             // [x, y, ox, oy]: the door out, (ox, oy) pointing outside
    this.exitSpot = null;            // [x, y, ox, oy]: the door out as a drone saw it from outside
    this.mapper = null;              // the exit mapper
    this.mapperAt = null;            // [x, y]: where the exit was first seen
    this.exitSegs = new Map();       // segment -> its storey and how many make that storey
    this.exitGeom = new Map();       // segment -> [x0, y0, x1, y1, z0, z1, climbs]
    this.zones = new Map();          // zone -> the robot moving through it
    this.zoneWay = new Map();        // robot on the stair -> "up" or "down"
    this.hazards = new Map();        // sector -> Map(witness -> heat)
    this.hot = new Set();
    this.rescue = new Map();         // robot -> victim id
    // The map the team has built, one grid of cells per floor.
    const b = this.building;
    this.mapNx = b.cols * MAP_SUB;
    this.mapNy = b.rows * MAP_SUB;
    this.map = new Map();            // floor -> cell states
    this.mapWho = new Map();         // floor -> index into mapAgents, plus 1
    this.mapStat = new Map();        // floor -> [free, occupied, sum of free indices, sum of occupied indices]
    this._mapFloors();
    this.mapAgents = [];             // in order of first contribution
    this.mapBy = new Map();          // agent -> cells it was first to see
    this.grounded = new Set();
    this.unhealthy = new Set();
    this.distrusted = new Set();
    this.healthSeq = new Map();
    this.phase = b.floors.length ? SEARCHING : SURVEYING;
  }

  _mapFloors() {
    for (const f of this.building.floors) {
      if (this.map.has(f)) continue;
      this.map.set(f, new Uint8Array(this.mapNx * this.mapNy));
      this.mapWho.set(f, new Uint8Array(this.mapNx * this.mapNy));
      this.mapStat.set(f, [0, 0, 0, 0]);
    }
  }

  // The floors, from the survey: the distinct floor heights seen through
  // the openings, lowest first, and each opening on the highest floor that
  // is not above its foot. Made as soon as the sides in show every floor,
  // or else once all four are in. A floor keeps its number. A later side
  // adds its openings and any floor higher than those already made. See
  // sar_fsm.py.
  _levels() {
    if (this.site.floors.length) return;   // a building given with its floors
    const sides = SIDES.filter((s) => this.facades.has(s));
    const every = sides.flatMap((s) => this.facades.get(s).openings);
    const levels = [...this.levels];
    for (const z of every.filter((o) => o[7] !== null).map((o) => o[7]).sort((a, b) => a - b)) {
      if (!levels.length || z - levels[levels.length - 1] > LEVEL_GAP) levels.push(z);
    }
    if (!this.levels.length && sides.length < SIDES.length &&
        !whole(levels, Math.max(...sides.map((s) => this.facades.get(s).top)))) return;
    this.levels = levels;
    this.building.floors = levels.map((_, i) => i + 1);
    this.openings = new Map(this.building.floors.map((f) => [f, []]));
    for (const o of every) {
      let under = null;
      this.building.floors.forEach((f, i) => { if (levels[i] <= o[4] + SILL_MOST) under = f; });
      if (under !== null) this.openings.get(under).push(o.slice(0, 7));
    }
    const order = (a, b) => { for (let i = 0; i < 7; i++) if (a[i] !== b[i]) return a[i] - b[i]; return 0; };
    for (const v of this.openings.values()) v.sort(order);
    this._mapFloors();
  }

  // ---- the fold ----
  apply(record) {
    if (!record || typeof record !== "object" || Array.isArray(record) || !("op" in record)) return;
    if (record.op === "reset") {
      const epoch = "epoch" in record ? record.epoch : 0;
      if (Number.isInteger(epoch) && epoch > this.epoch) {
        this.wipe();
        this.epoch = epoch;
      }
      return;
    }
    if (("epoch" in record ? record.epoch : 0) !== this.epoch) return;
    this.applyRecord(record);
  }

  applyRecord(rec) {
    const op = rec.op, agent = rec.agent;
    if (op === "hello") this._hello(agent, rec);
    else if (op === "health") this._health(agent, rec.seq, rec.ok);
    else if (op === "suspect") this._suspect(agent, rec.victim_agent, rec.seen_seq);
    else if (op === "track" && this.distrusted.has(agent) && !this.unhealthy.has(agent)) {
      // A drone caught lying is out of the search, but it is still in the
      // air, and the others have to know where to steer round it.
      OPS.track.call(this, agent, rec);
    }
    else if (this._canAct(agent) && typeof op === "string" && Object.prototype.hasOwnProperty.call(OPS, op)) {
      OPS[op].call(this, agent, rec);
    }
    this._passMapper();
    this._recomputePhase();
  }

  // ---- who may act ----
  _known(agent) { return typeof agent === "string" && this.roster.has(agent); }
  _canAct(agent) { return this._known(agent) && !this.unhealthy.has(agent) && !this.distrusted.has(agent); }
  _kind(agent) { return this._known(agent) ? this.roster.get(agent).kind : null; }

  // A list of cell runs [start, length, ...] as pairs, or null if any part
  // of it is not one.
  _runs(v) {
    if (!Array.isArray(v) || v.length % 2 || v.length > 2 * MAP_RUNS) return null;
    const cells = this.mapNx * this.mapNy, out = [];
    for (let k = 0; k < v.length; k += 2) {
      const start = asInt(v[k]), n = asInt(v[k + 1]);
      if (start === null || n === null || start < 0 || n < 1 || start + n > cells) return null;
      out.push([start, n]);
    }
    return out;
  }

  _hello(agent, rec) {
    const kind = rec.kind;
    if (typeof agent !== "string" || !AGENT.test(agent) || this.roster.has(agent) ||
        !["drone", "robot", "console"].includes(kind)) return;
    this.roster.set(agent, { vendor: asStr(rec.vendor), kind, role: asStr(rec.role) });
  }

  _holds(agent) {
    for (const a of this.sectorClaims.values()) if (a === agent) return true;
    return false;
  }

  _victim(vid) {
    for (const v of this.victims) if (v.id === vid) return v;
    return null;
  }

  _sighting(agent, v) {
    v.witnesses.add(agent);
    if (v.witnesses.size >= 2) this._confirm(v);
  }

  _confirm(v) {
    v.confirmed = true;
    if (v.status === REPORTED) v.status = CONFIRMED;
  }

  // ---- exit route ----
  // The drone whose word verifies the exit route, or null while nobody has
  // seen an exit.
  exitMapper() { return this.mapper; }

  // A drone saw an exit. The first to see one is the exit mapper.
  _found(agent, x, y) {
    if (this.mapperAt === null) { this.mapper = agent; this.mapperAt = [x, y]; }
  }

  // A mapper that can no longer act, or has landed, hands the role to the
  // drone that can whose last track is nearest where the exit was seen,
  // ties to the lower id. Drones with no track come after, by id.
  _passMapper() {
    if (this.mapperAt === null) return;
    const able = [...this.roster.keys()]
      .filter((a) => this.roster.get(a).kind === "drone" && this._canAct(a) && !this.grounded.has(a)).sort();
    if (able.includes(this.mapper)) return;
    const [x, y] = this.mapperAt;
    let best = null;
    for (const a of able) {
      const t = this.tracks.get(a);
      const key = t !== undefined ? [0, (t[0] - x) ** 2 + (t[1] - y) ** 2, a] : [1, 0, a];
      if (best === null || key[0] < best[0] || (key[0] === best[0] &&
          (key[1] < best[1] || (key[1] === best[1] && key[2] < best[2])))) best = key;
    }
    this.mapper = best === null ? null : best[2];
  }

  // The verified segments between the ground and `floor`, sorted, or null
  // while a storey on the way is not known in full.
  exitSegments(floor) {
    let out = [];
    for (const k of this.building.floors) {
      if (k >= floor) break;
      const segs = [...this.exitSegs.keys()].filter((s) => this.exitSegs.get(s).storey === k).sort();
      if (!segs.length || segs.length !== this.exitSegs.get(segs[0]).of) return null;
      out = out.concat(segs);
    }
    return out;
  }

  // True when a robot may go between the outside and `floor` by the exit
  // stair: the way out is known, every segment on the way is verified and
  // not blocked, and the floor's stair door is open.
  exitUsable(floor) {
    if (!this.building.floors.includes(floor) || this.exitOut === null) return false;
    const segs = this.exitSegments(floor);
    return segs !== null &&
      segs.every((s) => this.exitVerified.has(s) && !this.exitBlocked.has(s)) &&
      this.exitDoors.get(floor) === true && this.exitDoorAt.has(floor);
  }

  // [col, row] of the sector a floor's stair door is in, or null while
  // nobody has seen it.
  exitSector(floor) {
    const e = this.exitSeen.get(floor);
    return e === undefined ? null : this.building.parse(e.sector).slice(1);
  }

  // ---- zones ----
  _zones(v) {
    if (!Array.isArray(v) || v.length < 1 || v.length > 8 || !v.every((z) => typeof z === "string")) return null;
    const fl = this.building.floors;
    if (!fl.length) return null;     // no floor is known yet, so no zone is
    const names = [...fl.map((f) => "F" + f), "S" + fl[0] + "h",
      ...fl.slice(0, -1).flatMap((f) => ["a", "m", "b", "t"].map((h) => "S" + f + h))];
    return v.every((z) => names.includes(z)) ? v : null;
  }

  // How high up the stair a zone is: 0 for the hall, then one more for
  // every flight and landing above it.
  zoneRank(z) {
    const h = z[z.length - 1];
    if (h === "h") return 0;
    return 4 * (parseInt(z.slice(1, -1), 10) - this.building.floors[0]) + "ambt".indexOf(h) + 1;
  }

  // The robot `agent` would meet head on if it took these stair zones going
  // `way`, or null. Two robots going opposite ways meet when the one going
  // down is above the one going up. A robot that gave no way counts as
  // coming from both sides.
  zoneMeets(agent, zones, way) {
    const mine = zones.filter((z) => z[0] === "S").map((z) => this.zoneRank(z));
    for (const [z, a] of this.zones) if (a === agent && z[0] === "S") mine.push(this.zoneRank(z));
    if (!mine.length) return null;
    const lo = Math.min(...mine), hi = Math.max(...mine);
    for (const z of [...this.zones.keys()].sort()) {
      const a = this.zones.get(z);
      if (z[0] !== "S" || a === agent) continue;
      const other = this.zoneWay.has(a) ? this.zoneWay.get(a) : null;
      if (other === way && way !== null) continue;
      const r = this.zoneRank(z);
      if (way === null || other === null || (way === "up" && r > lo) || (way === "down" && r < hi)) return a;
    }
    return null;
  }

  // True when `agent`, going `way`, may have these stair zones from the
  // robots that hold them: each holder goes the same way and is STAIR_PASS
  // ranks or more behind `agent`. Zones no other robot holds pass too.
  zonePasses(agent, zones, way) {
    const taken = zones.filter((z) => this.zones.has(z) && this.zones.get(z) !== agent);
    if (!taken.length) return true;
    if (way === null || taken.some((z) => z[0] !== "S")) return false;
    const have = [];
    for (const [z, a] of this.zones) if (a === agent && z[0] === "S") have.push(this.zoneRank(z));
    const mine = zones.filter((z) => z[0] === "S").map((z) => this.zoneRank(z)).concat(have);
    if (!mine.length) return false;
    // Never one behind where it is already.
    if (have.length && taken.some((z) => way === "down" ? this.zoneRank(z) > Math.max(...have)
                                                        : this.zoneRank(z) < Math.min(...have))) return false;
    for (const b of [...new Set(taken.map((z) => this.zones.get(z)))].sort()) {
      if ((this.zoneWay.has(b) ? this.zoneWay.get(b) : null) !== way) return false;
      const theirs = [];
      for (const [z, a] of this.zones) if (a === b && z[0] === "S") theirs.push(this.zoneRank(z));
      if (way === "down" && Math.max(...theirs) - Math.max(...mine) < STAIR_PASS) return false;
      if (way === "up" && Math.min(...mine) - Math.min(...theirs) < STAIR_PASS) return false;
    }
    return true;
  }

  _zoneWays() {
    const on = new Set();
    for (const [z, a] of this.zones) if (z[0] === "S") on.add(a);
    for (const a of [...this.zoneWay.keys()]) if (!on.has(a)) this.zoneWay.delete(a);
  }

  // ---- rescue ----
  _assignable(v) {
    if (v.robot !== null) return false;
    if (this.dispatchOn === "confirmed") return v.status === CONFIRMED;
    return v.status === REPORTED || v.status === CONFIRMED;
  }

  _cost(v) {
    const [, col, row] = this.building.parse(v.sector);
    const at = this.exitSector(v.floor);
    const steps = at === null ? 0 : Math.abs(col - at[0]) + Math.abs(row - at[1]);
    return (v.floor - this.building.floors[0]) * STAIR_COST + steps;
  }

  // Which free robot should take which waiting victim, as Map(robot -> id).
  assignments() {
    const robots = [...this.roster.keys()]
      .filter((a) => this.roster.get(a).kind === "robot" && this._canAct(a) && !this.rescue.has(a))
      .sort();
    const waiting = [];
    this.victims.forEach((v, i) => {
      if (this._assignable(v)) waiting.push([this.routeLeft(v), this._cost(v), i, v.id]);
    });
    waiting.sort((a, b) => a[0] - b[0] || a[1] - b[1] || a[2] - b[2]);
    const out = new Map();
    for (let i = 0; i < robots.length && i < waiting.length; i++) out.set(robots[i], waiting[i][3]);
    return out;
  }

  _held(agent, rec, status) {
    const vid = rec.victim;
    if (typeof vid !== "string" || this.rescue.get(agent) !== vid) return null;
    const v = this._victim(vid);
    return v.status === status ? v : null;
  }

  // ---- health ----
  _health(agent, seq, ok) {
    seq = asInt(seq);
    if (!this._known(agent) || seq === null) return;
    const last = this.healthSeq.has(agent) ? this.healthSeq.get(agent) : -1;
    if (seq <= last) return;
    this.healthSeq.set(agent, seq);
    if (ok === true) this.unhealthy.delete(agent);
    else if (!this.unhealthy.has(agent)) {
      this.unhealthy.add(agent);
      this._withdraw(agent);
    }
  }

  _suspect(agent, victim, seenSeq) {
    seenSeq = asInt(seenSeq);
    if (!this._canAct(agent) || !this._known(victim) || seenSeq === null) return;
    const last = this.healthSeq.has(victim) ? this.healthSeq.get(victim) : -1;
    if (last === seenSeq && !this.unhealthy.has(victim)) {
      this.unhealthy.add(victim);
      this._withdraw(victim);
    }
  }

  _releaseClaims(agent) {
    for (const [s, a] of [...this.sectorClaims]) if (a === agent) this.sectorClaims.delete(s);
    for (const [s, a] of [...this.facadeClaims]) if (a === agent) this.facadeClaims.delete(s);
  }

  _withdraw(agent) {
    this._releaseClaims(agent);
    this.tracks.delete(agent);
    for (const [s, a] of [...this.searched]) if (a === agent) this.searched.delete(s);
    for (const [s, a] of [...this.solid]) if (a === agent) this.solid.delete(s);
    for (const [z, a] of [...this.zones]) if (a === agent) this.zones.delete(z);
    this._zoneWays();
    if (this.rescue.has(agent)) {
      const v = this._victim(this.rescue.get(agent));
      this.rescue.delete(agent);
      v.robot = null;
      v.status = v.confirmed ? CONFIRMED : REPORTED;
    }
  }

  // ---- derived state ----
  _open(sector) { return !this.searched.has(sector) && !this.solid.has(sector) && !this.hot.has(sector); }
  openSectors(floor) { return this.building.sectors(floor).filter((s) => this._open(s)); }
  claimableSectors(floor) { return this.openSectors(floor).filter((s) => !this.sectorClaims.has(s)); }

  prioritySectors() {
    const wanted = new Set();
    for (const v of this.victims) {
      if (![REPORTED, CONFIRMED, ASSIGNED].includes(v.status)) continue;
      for (const sid of this._sectorPath(v) || []) if (this._open(sid)) wanted.add(sid);
    }
    return [...wanted].sort();
  }

  // The sectors from the exit door of a victim's floor to the victim, or
  // null when no drone has seen that floor's exit or no path avoids the
  // solid and hot sectors.
  _sectorPath(v) {
    const b = this.building;
    const [floor, col, row] = b.parse(v.sector);
    const start = this.exitSector(floor);
    if (start === null) return null;
    const key = (c, r) => c + "," + r;
    const goal = key(col, row);
    const parent = new Map([[key(start[0], start[1]), null]]);
    const queue = [start];
    while (queue.length && !parent.has(goal)) {
      const [c, r] = queue.shift();
      for (const [dc, dr] of [[1, 0], [0, 1], [-1, 0], [0, -1]]) {
        const nc = c + dc, nr = r + dr;
        if (nc < 0 || nc >= b.cols || nr < 0 || nr >= b.rows) continue;
        const sid = b.sectorId(floor, nc, nr);
        if (parent.has(key(nc, nr)) || this.solid.has(sid) || this.hot.has(sid)) continue;
        parent.set(key(nc, nr), [c, r]);
        queue.push([nc, nr]);
      }
    }
    if (!parent.has(goal)) return null;
    const path = [];
    let step = [col, row];
    while (step !== null) {
      path.push(b.sectorId(floor, step[0], step[1]));
      step = parent.get(key(step[0], step[1]));
    }
    return path.reverse();
  }

  // How many sectors on a victim's way from its floor's exit door are
  // still to be searched, ROUTE_UNKNOWN when there is no way yet.
  routeLeft(v) {
    const path = this._sectorPath(v);
    return path === null ? ROUTE_UNKNOWN : path.filter((s) => this._open(s)).length;
  }

  _recomputePhase() {
    if (!this.building.floors.length && !SIDES.every((s) => this.facades.has(s))) this.phase = SURVEYING;
    else if (this.victims.some((v) => v.status !== OUT && v.status !== FALSE)) this.phase = EXTRACTING;
    else if (this.openSectors().length) this.phase = SEARCHING;
    else this.phase = DONE;
  }

  // The language-neutral view, equal to canonical_snapshot in sar_fsm.py.
  snapshot() {
    const hazards = new Map();
    for (const [s, w] of this.hazards) hazards.set(s, sortedObject(w));
    // Floors are numbers in the fold and strings in the snapshot.
    const byFloor = (map, view) => {
      const out = new Map();
      for (const [f, v] of map) out.set(String(f), view(v));
      return sortedObject(out);
    };
    const copied = (map, view) => {
      const out = new Map();
      for (const [k, v] of map) out.set(k, view(v));
      return sortedObject(out);
    };
    return {
      roster: sortedObject(this.roster),
      floors: this.building.floors.slice(),
      levels: this.levels.slice(),
      facade_claims: sortedObject(this.facadeClaims),
      facades: copied(this.facades, (f) => ({ by: f.by, top: f.top, openings: f.openings.map((o) => o.slice()) })),
      facade_parts: copied(this.facadeParts, (f) => ({ by: f.by, top: f.top, more: f.more,
                                                        openings: f.openings.map((o) => o.slice()) })),
      openings: byFloor(this.openings, (v) => v.map((o) => o.slice())),
      tracks: copied(this.tracks, (t) => t.slice()),
      sector_claims: sortedObject(this.sectorClaims),
      searched: sortedObject(this.searched),
      solid: sortedObject(this.solid),
      floor_of: sortedObject(this.floorOf),
      victims: this.victims.map((v) => ({
        id: v.id, floor: v.floor, sector: v.sector, x: v.x, y: v.y, z: v.z, reporter: v.reporter,
        confirmed: v.confirmed, status: v.status, robot: v.robot, witnesses: [...v.witnesses].sort(),
      })),
      exit_verified: [...this.exitVerified].sort(),
      exit_blocked: [...this.exitBlocked].sort(),
      exit_traversed: [...this.exitTraversed].sort(),
      exit_doors: byFloor(this.exitDoors, (o) => o),
      exit_seen: byFloor(this.exitSeen, (e) => ({ ...e })),
      exit_door_at: byFloor(this.exitDoorAt, (d) => d.slice()),
      exit_out: this.exitOut === null ? null : this.exitOut.slice(),
      exit_segs: copied(this.exitSegs, (e) => ({ ...e })),
      exit_geom: copied(this.exitGeom, (g) => g.slice()),
      zones: sortedObject(this.zones),
      zone_way: sortedObject(this.zoneWay),
      exit_usable: this.building.floors.filter((f) => this.exitUsable(f)),
      exit_mapper: this.exitMapper(),
      exit_spot: this.exitSpot === null ? null : this.exitSpot.slice(),
      exit_found_at: this.mapperAt === null ? null : this.mapperAt.slice(),
      hazards: sortedObject(hazards),
      hot: [...this.hot].sort(),
      rescue: sortedObject(this.rescue),
      map: Object.fromEntries(this.building.floors.map((f) => {
        const s = this.mapStat.get(f);
        return [String(f), { free: s[0], occ: s[1], free_sum: s[2], occ_sum: s[3] }];
      })),
      map_by: sortedObject(this.mapBy),
      assignments: sortedObject(this.assignments()),
      priority_sectors: this.prioritySectors(),
      false_reports: sortedObject(this.falseReports),
      grounded: [...this.grounded].sort(),
      unhealthy: [...this.unhealthy].sort(),
      distrusted: [...this.distrusted].sort(),
      health_seq: sortedObject(this.healthSeq),
      epoch: this.epoch,
      phase: this.phase,
    };
  }
}

// Ops an agent in the roster can submit, besides hello, health and suspect.
// Each runs with `this` bound to the fold.
const OPS = {
  // Where a drone is, how it is moving and the point it is making for.
  track(agent, rec) {
    const t = ["x", "y", "z", "vx", "vy", "vz", "gx", "gy", "gz"].map((k) => rec[k]);
    if (this._kind(agent) === "drone" && t.every(isNum)) this.tracks.set(agent, t);
  },
  // One pass of one side per drone, first claim in consensus order wins,
  // and a side that is in is not flown again. A pass above the first waits
  // for the one under it to be held, or to have seen more wall above it.
  facade_claim(agent, rec) {
    const side = rec.side, k = passOf(rec);
    if (this._kind(agent) === "drone" && !this.grounded.has(agent) && typeof side === "string" &&
        SIDES.includes(side) && k !== null && !this.facades.has(side) &&
        !this.facadeClaims.has(facadeKey(side, k)) && !this.facadeParts.has(facadeKey(side, k)) &&
        ![...this.facadeClaims.values()].includes(agent) &&
        (k === 0 || this.facadeClaims.has(facadeKey(side, k - 1)) ||
         (this.facadeParts.has(facadeKey(side, k - 1)) && this.facadeParts.get(facadeKey(side, k - 1)).more === true))) {
      this.facadeClaims.set(facadeKey(side, k), agent);
    }
  },
  // Only the drone that holds a side reports it. A record with any bad part
  // is dropped whole.
  facade(agent, rec) {
    const side = rec.side, top = rec.top, got = rec.openings;
    const k = passOf(rec), more = rec.more === undefined ? false : rec.more;
    if (typeof side !== "string" || k === null || typeof more !== "boolean" ||
        this.facadeClaims.get(facadeKey(side, k)) !== agent || !isNum(top) ||
        !Array.isArray(got) || got.length > OPENINGS_MOST) return;
    const openings = [];
    for (const o of got) {
      if (!Array.isArray(o) || o.length !== 8 || !o.slice(0, 7).every(isNum) ||
          !(o[7] === null || isNum(o[7]))) return;
      openings.push(o.slice());
    }
    this.facadeClaims.delete(facadeKey(side, k));
    this.facadeParts.set(facadeKey(side, k), { by: agent, top, more, openings });
    const parts = [];
    let done = false;
    for (let j = 0; j < PASSES_MOST; j++) {
      const part = this.facadeParts.get(facadeKey(side, j));
      if (part === undefined) return;      // a pass under the last one is still out
      parts.push(part);
      if (!part.more) { done = true; break; }
    }
    if (!done) return;
    // The side is in. An opening two passes both saw is kept once, as far
    // as either saw it: each pass sees an opening from its own height, and
    // from off square it sees less of it.
    const kept = [];
    for (const part of parts) {
      for (const o of part.openings) {
        kept.push(o.slice());
        for (;;) {
          let hit = null;
          for (let x = 0; x < kept.length && !hit; x++)
            for (let y = x + 1; y < kept.length && !hit; y++) if (overlap(kept[x], kept[y])) hit = [x, y];
          if (!hit) break;
          kept[hit[0]] = joined(kept[hit[0]], kept[hit[1]]);
          kept.splice(hit[1], 1);
        }
      }
    }
    for (const key of [...this.facadeParts.keys()]) if (key[0] === side) this.facadeParts.delete(key);
    for (const key of [...this.facadeClaims.keys()]) if (key[0] === side) this.facadeClaims.delete(key);
    this.facades.set(side, { by: parts[0].by, top: Math.max(...parts.map((p) => p.top)),
                             openings: kept });
    this._levels();
  },
  sector_claim(agent, rec) {
    const sector = rec.sector;
    if (this.phase !== DONE && this._kind(agent) === "drone" && !this.grounded.has(agent) &&
        this.building.parse(sector) !== null && this._open(sector) &&
        !this.sectorClaims.has(sector) && !this._holds(agent)) {
      this.sectorClaims.set(sector, agent);
    }
  },
  sector_searched(agent, rec) {
    if (this.sectorClaims.get(rec.sector) === agent) {
      this.sectorClaims.delete(rec.sector);
      this.searched.set(rec.sector, agent);
    }
  },
  sector_solid(agent, rec) {
    if (this.sectorClaims.get(rec.sector) === agent) {
      this.sectorClaims.delete(rec.sector);
      this.solid.set(rec.sector, agent);
    }
  },
  sector_release(agent, rec) {
    if (this.sectorClaims.get(rec.sector) === agent) this.sectorClaims.delete(rec.sector);
  },
  floor_transit(agent, rec) {
    const to = asInt(rec.to);
    if (this._kind(agent) !== "drone" || !this.building.floors.includes(to)) return;
    this.floorOf.set(agent, to);
    this._releaseClaims(agent);
  },
  victim_reported(agent, rec) {
    const seq = asInt(rec.seq), sector = rec.sector, x = rec.x, y = rec.y, z = rec.z;
    const where = this.building.parse(sector);
    if (seq === null || where === null || where[0] !== asInt(rec.floor) ||
        !isNum(x) || !isNum(y) || !isNum(z)) return;
    const floor = where[0];
    for (const v of this.victims) {
      if (v.floor === floor && v.status !== OUT && v.status !== FALSE &&
          (v.x - x) * (v.x - x) + (v.y - y) * (v.y - y) <= DEDUP_RADIUS * DEDUP_RADIUS) {
        this._sighting(agent, v);
        return;
      }
    }
    const vid = "V-" + agent + "-" + seq;
    if (this._victim(vid) === null) {
      this.victims.push({ id: vid, floor, sector, x, y, z, reporter: agent, witnesses: new Set([agent]),
        confirmed: false, status: REPORTED, robot: null });
    }
  },
  victim_seen(agent, rec) {
    const v = this._victim(rec.victim);
    if (v !== null && v.status !== OUT && v.status !== FALSE) this._sighting(agent, v);
  },
  // A drone saw an exit stair door. The first report for a floor stands. It
  // only sends the mapper there: it opens nothing.
  exit_found(agent, rec) {
    const floor = asInt(rec.floor), sector = rec.sector;
    const where = this.building.parse(sector);
    const at = [rec.x, rec.y, rec.ix, rec.iy];
    if (this._kind(agent) !== "drone" || where === null || where[0] !== floor ||
        this.exitSeen.has(floor) || !at.every(isNum)) return;
    // (ix, iy) points through the door, into the stair.
    this.exitSeen.set(floor, { sector, x: at[0], y: at[1], ix: at[2], iy: at[3], by: agent });
    this._found(agent, at[0], at[1]);
  },
  // A drone saw the door out from outside. The first sighting stands.
  exit_spotted(agent, rec) {
    const at = [rec.x, rec.y, rec.ox, rec.oy];
    if (this._kind(agent) !== "drone" || this.exitSpot !== null || !at.every(isNum)) return;
    this.exitSpot = at;
    this._found(agent, at[0], at[1]);
  },
  exit_segment(agent, rec) {
    const seg = rec.seg;
    if (agent !== this.exitMapper() || typeof seg !== "string" || !SEG.test(seg)) return;
    if (rec.ok !== true) {
      this.exitBlocked.add(seg);
      return;
    }
    if (!this.exitSegs.has(seg)) {
      // The first verification says which storey the segment is part of and
      // how many segments that storey has.
      const storey = asInt(rec.storey), of = asInt(rec.of);
      if (!this.building.floors.includes(storey) || of === null || of < 1 || of > 8) return;
      this.exitSegs.set(seg, { storey, of });
    }
    const rect = rec.rect, z0 = rec.z0, z1 = rec.z1, climbs = rec.climbs;
    // The length of `climbs` is counted in code points, as Python's len does.
    if (Array.isArray(rect) && rect.length === 4 && rect.every(isNum) && isNum(z0) && isNum(z1) &&
        typeof climbs === "string" && [...climbs].length <= 8) {
      this.exitGeom.set(seg, [...rect, z0, z1, climbs]);
    }
    this.exitVerified.add(seg);
    this.exitBlocked.delete(seg);
  },
  exit_door(agent, rec) {
    const floor = asInt(rec.floor);
    if (agent !== this.exitMapper() || !this.building.floors.includes(floor)) return;
    this.exitDoors.set(floor, rec.open === true);
    const at = [rec.x, rec.y, rec.ix, rec.iy];
    if (at.every(isNum)) this.exitDoorAt.set(floor, at);
  },
  // The door out of the building at the foot of the exit stair.
  exit_portal(agent, rec) {
    const at = [rec.x, rec.y, rec.ox, rec.oy];
    if (agent === this.exitMapper() && at.every(isNum)) this.exitOut = at;
  },
  // Any agent that can act may block a segment.
  exit_blocked(agent, rec) {
    const seg = rec.seg;
    if (typeof seg === "string" && SEG.test(seg)) this.exitBlocked.add(seg);
  },
  segment_traversed(agent, rec) {
    const seg = rec.seg;
    if (this._kind(agent) === "robot" && this.exitVerified.has(seg) && !this.exitBlocked.has(seg)) {
      this.exitTraversed.add(seg);
    }
  },
  // A take names every zone a trip needs and is granted whole or not at all.
  zone_take(agent, rec) {
    const zones = this._zones(rec.zones);
    const clear = Object.prototype.hasOwnProperty.call(rec, "clear") ? this._zones(rec.clear) : [];
    const way = rec.dir === undefined ? null : rec.dir;
    if (this._kind(agent) !== "robot" || zones === null || clear === null ||
        !(way === null || way === "up" || way === "down") ||
        clear.some((z) => this.zones.has(z) && this.zones.get(z) !== agent) ||
        !this.zonePasses(agent, zones, way)) return;
    if (zones.some((z) => z[0] === "S")) {
      // A robot on the stair keeps to the way it is going, and no robot is
      // let onto it towards one coming the other way.
      if ((this.zoneWay.has(agent) ? this.zoneWay.get(agent) : way) !== way ||
          this.zoneMeets(agent, zones, way) !== null) return;
      this.zoneWay.set(agent, way);
    }
    for (const z of zones) this.zones.set(z, agent);
  },
  zone_free(agent, rec) {
    for (const z of this._zones(rec.zones) || []) {
      if (this.zones.get(z) === agent) this.zones.delete(z);
    }
    this._zoneWays();
  },
  hazard(agent, rec) {
    const sector = rec.sector, heat = asInt(rec.heat);
    if (this.building.parse(sector) === null || heat === null) return;
    if (!this.hazards.has(sector)) this.hazards.set(sector, new Map());
    const witnesses = this.hazards.get(sector);
    witnesses.set(agent, Math.max(heat, witnesses.has(agent) ? witnesses.get(agent) : 0));
    const hot = [...witnesses.entries()].filter(([, h]) => h >= HOT_HEAT).map(([a]) => a);
    if (hot.length >= 2 || hot.some((a) => this._kind(a) === "robot")) {
      this.hot.add(sector);
      this.sectorClaims.delete(sector);
    }
  },
  rescue_go(agent, rec) {
    const vid = rec.victim;
    if (typeof vid !== "string" || this.assignments().get(agent) !== vid) return;
    const v = this._victim(vid);
    v.status = ASSIGNED;
    v.robot = agent;
    this.rescue.set(agent, vid);
  },
  rescue_arrived(agent, rec) {
    const v = this._held(agent, rec, ASSIGNED);
    if (v !== null) {
      v.status = REACHED;
      v.confirmed = true;
    }
  },
  victim_absent(agent, rec) {
    const v = this._held(agent, rec, ASSIGNED);
    if (v === null) return;
    v.status = FALSE;
    v.robot = null;
    this.rescue.delete(agent);
    if (v.confirmed) return;       // a confirmed find was real and has moved
    const reporter = v.reporter;
    const count = (this.falseReports.get(reporter) || 0) + 1;
    this.falseReports.set(reporter, count);
    if (count >= FALSE_REPORT_LIMIT && !this.distrusted.has(reporter)) {
      this.distrusted.add(reporter);
      this._withdraw(reporter);
    }
  },
  rescue_out(agent, rec) {
    const v = this._held(agent, rec, REACHED);
    if (v !== null) {
      v.status = OUT;
      v.robot = null;
      this.rescue.delete(agent);
    }
  },
  rtb(agent) {
    if (this._kind(agent) === "drone") {
      this.grounded.add(agent);
      this._releaseClaims(agent);
    }
  },
  ready(agent) { this.grounded.delete(agent); },
  // What an agent's range sensor showed. Free never overwrites occupied, and
  // occupied overwrites free. A patch with any bad part is dropped whole.
  map_patch(agent, rec) {
    const floor = asInt(rec.floor);
    const free = this._runs("free" in rec ? rec.free : []);
    const occ = this._runs("occ" in rec ? rec.occ : []);
    const kind = this._kind(agent);
    if ((kind !== "drone" && kind !== "robot") || !this.building.floors.includes(floor) ||
        free === null || occ === null) return;
    const m = this.map.get(floor), who = this.mapWho.get(floor), stat = this.mapStat.get(floor);
    let seen = 0;
    if (!this.mapAgents.includes(agent)) this.mapAgents.push(agent);
    const mark = this.mapAgents.indexOf(agent) + 1;
    for (const [start, n] of free) {
      for (let c = start; c < start + n; c++) {
        if (m[c] === UNKNOWN) { m[c] = FREE; who[c] = mark; stat[0]++; stat[2] += c + 1; seen++; }
      }
    }
    for (const [start, n] of occ) {
      for (let c = start; c < start + n; c++) {
        if (m[c] === OCCUPIED) continue;
        if (m[c] === FREE) { stat[0]--; stat[2] -= c + 1; } else { who[c] = mark; seen++; }
        m[c] = OCCUPIED; stat[1]++; stat[3] += c + 1;
      }
    }
    if (seen) this.mapBy.set(agent, (this.mapBy.get(agent) || 0) + seen);
  },
};

if (typeof module !== "undefined" && module.exports) {
  module.exports = { SarFold, Building, plaza, site, SURVEYING, SEARCHING, EXTRACTING, DONE };
}
