"use strict";
// Pin the JavaScript fold to the same contract the Python fold obeys.
//
//   node sar_fold.test.js
//
// Both replay fixtures/sar_conformance.json and check the canonical snapshot
// after every record. A divergence fails at the record that caused it.

const fs = require("fs");
const path = require("path");
const { SarFold, Building, plaza, site } = require("./sar_fold.js");

// The fixture is written with sorted keys, so compare canonically, not by raw
// JSON text. Identical state must not fail on key order alone.
function canon(v) {
  if (Array.isArray(v)) return "[" + v.map(canon).join(",") + "]";
  if (v && typeof v === "object") {
    return "{" + Object.keys(v).sort().map((k) => JSON.stringify(k) + ":" + canon(v[k])).join(",") + "}";
  }
  return JSON.stringify(v);
}

let failures = 0;
function ok(name) { console.log("ok  " + name); }
function fail(name, detail) { failures++; console.log("FAIL " + name + "\n  " + detail); }

const FIXTURE = path.join(__dirname, "..", "fixtures", "sar_conformance.json");
if (!fs.existsSync(FIXTURE)) {
  console.error(`missing ${FIXTURE}. Run: python3 fixtures/gen_sar_conformance.py`);
  process.exit(2);
}
const doc = JSON.parse(fs.readFileSync(FIXTURE, "utf8"));
const b = doc.building;

// ---- the contract ----
(function conformance() {
  const fold = new SarFold(new Building(b.floors, b.cols, b.rows), doc.dispatch_on);
  if (canon(fold.snapshot()) !== canon(doc.snapshots[0])) {
    return fail("conformance/initial", `got  ${canon(fold.snapshot())}\n  want ${canon(doc.snapshots[0])}`);
  }
  for (let i = 0; i < doc.log.length; i++) {
    fold.apply(doc.log[i]);
    const got = canon(fold.snapshot()), want = canon(doc.snapshots[i + 1]);
    if (got !== want) {
      return fail("conformance",
        `snapshot ${i + 1} differs after ${JSON.stringify(doc.log[i])}\n  got  ${got}\n  want ${want}`);
    }
  }
  ok(`conformance (${doc.log.length} records, snapshot checked after each)`);
})();

// ---- the building every agent assumes ----
(function building() {
  const p = plaza(), given = site();
  const same = canon([given.floors, given.cols, given.rows]) === canon([b.floors, b.cols, b.rows]);
  if (!same) return fail("building", "site() differs from the fixture's building");
  if (given.floors.length) return fail("building", "the team is given the floors");
  if ("exitSector" in p || "exitSegments" in p || "segments" in p) {
    return fail("building", "the building says where the exit is");
  }
  const ids = p.sectors();
  if (ids.length !== 108 || ids[0] !== "F1-A1" || ids[107] !== "F3-F6") return fail("building", "sector ids");
  for (const bad of ["F4-A1", "F2-G1", "F2-A7", "F2-A0", "F2-A01", "F2A1", "", null, 7]) {
    if (p.parse(bad) !== null) return fail("building", `parsed ${JSON.stringify(bad)}`);
  }
  ok("building");
})();

// ---- records that are not records ----
(function garbage() {
  const fold = new SarFold(plaza());
  fold.apply({ op: "hello", agent: "a2", vendor: "A", kind: "drone", role: "searcher" });
  const before = canon(fold.snapshot());
  for (const rec of [null, undefined, 3, "x", [], {}, { op: null }, { op: "toString", agent: "a2" },
    { op: "constructor", agent: "a2" }, { op: "sector_claim", agent: ["a2"] },
    { op: "hello", agent: "__proto__", kind: "tank" }, { op: "victim_seen", agent: "a2", victim: { x: 1 } },
    { op: "exit_found", agent: "a2", floor: 2, sector: "F2-E4", x: 14, y: 11.15, ix: 0, iy: Infinity },
    { op: "exit_found", agent: "a2", floor: 2, sector: ["F2-E4"], x: 14, y: 11.15, ix: 0, iy: 1 },
    { op: "exit_segment", agent: "a2", seg: ["s1"], ok: true, storey: 1, of: 1 },
    { op: "exit_blocked", agent: "a2", seg: "s1\n" }, { op: "exit_blocked", agent: "a2", seg: { id: "s1" } },
    { op: "segment_traversed", agent: "a2", seg: ["s1"] },
    { op: "exit_door", agent: "a2", floor: "2", open: true }, { op: "exit_portal", agent: "a2", x: NaN },
    { op: "zone_take", agent: "a2", zones: { length: 1, 0: "S1a" } },
    { op: "zone_free", agent: "a2", zones: ["__proto__"] }]) {
    fold.apply(rec);
  }
  if (canon(fold.snapshot()) !== before) return fail("garbage", "a malformed record changed the state");
  ok("garbage records");
})();

// ---- the exit, as far as the snapshot does not show it ----
(function exitRoute() {
  const fold = new SarFold(plaza());
  const say = (op, agent, rest) => fold.apply({ op, agent, ...rest });
  say("hello", "a1", { vendor: "A", kind: "drone", role: "exit_mapper" });
  say("hello", "g1", { vendor: "G", kind: "robot", role: "rescue" });
  if (fold.exitSector(2) !== null || fold.exitUsable(1)) return fail("exit", "an exit before anyone saw one");
  say("exit_found", "a1", { floor: 2, sector: "F2-E4", x: 14.0, y: 11.15, ix: 0.0, iy: 1.0 });
  if (canon(fold.exitSector(2)) !== "[4,3]") return fail("exit", "exitSector after exit_found");
  if (fold.exitSegments(1).length !== 0 || fold.exitSegments(2) !== null) {
    return fail("exit", "exitSegments with no segment known");
  }
  say("exit_portal", "a1", { x: 16.6, y: 11.78, ox: 1.0, oy: 0.0 });
  say("exit_door", "a1", { floor: 2, open: true, x: 14.0, y: 11.15, ix: 0.0, iy: 1.0 });
  say("exit_segment", "a1", { seg: "SE-F1F2-b", ok: true, storey: 1, of: 2 });
  if (fold.exitUsable(2)) return fail("exit", "usable with one segment of two");
  say("exit_segment", "a1", { seg: "SE-F1F2-a", ok: true, storey: 1, of: 2 });
  if (canon(fold.exitSegments(2)) !== canon(["SE-F1F2-a", "SE-F1F2-b"]) || !fold.exitUsable(2)) {
    return fail("exit", "not usable with the storey known in full");
  }
  if (fold.exitUsable(1) || fold.exitUsable(3) || fold.exitUsable("2")) return fail("exit", "usable floors");
  ok("exit route");
})();

if (failures) {
  console.log(`\n${failures} failed`);
  process.exit(1);
}
console.log("\nall sar_fold tests passed");
