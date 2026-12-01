# Simulation 4: multi-agency search and rescue (`plaza_east_wing`)

Status: **v0.1 (first working version)**. This is the fourth application-level simulation on
the `vertex_ros2` ↔ Vertex stack, after route exploration
(`../simulation/README.md`), arena exploration (`../simulation_arena/README.md`)
and the air/ground fleet (`../simulation_airground/README.md`).

The scenario is an indoor search and rescue: drones from two vendors search a
burning multi-storey building, one drone verifies the fire exit, and ground
robots bring the victims out by that exit. Webots has no fire model, so the
fire will be a supervisor that owns it as state.

In this version a full mission runs end to end on real Vertex consensus:
eight agents, one 8-peer committee, three victims found and carried out
through the fire exit. Webots shows it in the building, and a 2D viewer
shows what the team has agreed. Section 8 has the commands.

The committee has two tiers. The two ground robots reach consensus through
Tessera: a `vertex_node` each, and an agent on the `vertex_fleet` API. The
six drones do not use Tessera or ROS. Each one runs `drone_peer`, a small
Rust program that links the `tashi-vertex` crate directly. All eight are
peers of one committee, and a find a drone reports reaches a robot only
through consensus.

No agent is given the floor plan, the number of floors, the doors, the
windows, the stair or the exit. The team is given the outline of the target
building and the staging pad, and nothing else. Five drones first fly round
the outside and find the openings and the floor heights with their range
sensors. Then they go in and map the building, the team agrees that map
through the ordered log, and every route inside is planned on it. A drone
is not told where it is either. Inside it finds its own position by laying
what its range sensor shows over the agreed map.

Be clear about what is real here and what is a stand-in:

- **Real:** the consensus on both tiers, the coordination protocol and its
  fold, every agent's decisions, the building geometry, the survey of the
  outside, the map the team builds of the inside, each drone's estimate of
  its own position on that map, and the route planning. In Webots the two
  ground robots walk on their own legs, the exit stair included.
- **Stand-in:** inside the building a drone's body in Webots is placed where
  the world model has it, not flown. Outside it flies under physics on its
  own propellers (section 7e). The sensing the agents decide on
  comes from a world node and not from Webots devices, and that includes
  the range sensor and the camera that recognises the exit. A ground
  robot's body reads the shape of the stair under its feet from the
  building's truth file. Webots is the stage the mission is shown on.
  Section 9 lists all of this.

---

## 1. The building

The building is the seven-storey wing of the Plaza Hotel, Washington DC, as
drawn in NBSIR 88-3800, *Project Plan for Full Scale Smoke Movement and Smoke
Control Tests* (John H. Klote, National Bureau of Standards, June 1988). NBS
used this wing for full-scale fire tests, with the fire on the second floor
and a pressurized stairwell as the protected way out. That is the layout a
search-and-rescue scenario needs: offices on both sides of a corridor, a
central stair next to the fire, and a separate stair that stays clear.

I model three floors. The ground floor follows figure 2 of the report and
floors 2 and 3 follow the figure 5 typical layout. The other wing is a closed
block with no interior.

| | |
|---|---|
| Footprint | 16.80 m east-west by 15.75 m north-south |
| Floors | 3, plus a flat roof with a parapet and a stair penthouse |
| Storey | 3.00 m: 2.62 m clear plus 0.38 m of floor |
| Exterior walls | 0.40 m |
| Partitions | 0.12 m |
| Doors | 0.9 m wide, 2.1 m high, open. Entry 1.8 m |
| Windows | 1.0 m wide, sill 0.9 m, 1.5 m high |
| Exit stair | Dog-leg, two flights of 8 risers per storey, riser 0.1875 m, tread 0.28 m, 1.10 m wide |
| Search sectors | 3 m grid, 6 by 6 per floor, `F{floor}-{col}{row}` with `A1` at the south-west |

Frame: the origin is the outer south-west corner of the wing, x east, y
north, z up, metres. The ground-floor surface is z = 0.

### Spaces

Every space has a ground-truth ID, `F{floor}-{name}`. Agents never see these.
They are for the supervisor, the scorer and the viewer.

| Name | Space |
|---|---|
| `N1` to `N4` | Offices on the north side |
| `S1` to `S4` | Offices on the south side (floors 2 and 3) |
| `CLS`, `CLW` | Classroom and its west part (ground floor) |
| `COR` | Corridor, with its door alcoves and the passage to the exit stair |
| `SE` | Exit stair landing. Flights are `SE-F1F2-a`, `SE-F1F2-b`, `SE-F2F3-a`, `SE-F2F3-b` |
| `SC` | Central winding stair |
| `EL` | Elevator shaft, closed |
| `WC1`, `WC2`, `CL3`, `FAN` | WCs, a closet and the fan room |

Ways in and out: `F1-ENTRY` on the south facade, `F1-EXIT` at the foot of the
exit stair on the east facade, and two unglazed windows on the south facade
of each upper floor (`W-S2`, `W-S4`) for drones.

## 2. Files

| File | |
|---|---|
| `worlds/plaza_plan.py` | The building as data: walls, openings, spaces, stairs |
| `worlds/gen_building.py` | Checks the plan and writes the two files below |
| `worlds/plaza_east_wing.wbt` | The Webots world. Generated and committed |
| `worlds/plaza_site.json` | What the agents are given: the outline of the building, the size of a search sector and the staging pad. Nothing else. Generated and committed |
| `worlds/plaza_truth.json` | Ground truth: spaces, door graph, stair segments, sectors with their free fraction, and a 0.1 m occupancy grid per floor. Generated and committed |
| `worlds/plaza_stage.wbt` | The same building with the fleet, the victims and the fire in it, and a see-through shell. Generated and committed |
| `viewer/plaza_plan.js` | The floor plans for the 2D viewer. Generated and committed |
| `worlds/test_gen_building.py` | Tests. No Webots needed |

To change the building, edit `plaza_plan.py` and regenerate. Do not edit the
world by hand.

```bash
python3 vertex_ros2/test/simulation_sar/worlds/gen_building.py
python3 vertex_ros2/test/simulation_sar/worlds/test_gen_building.py
```

The generator refuses to write a building that fails a check:

- Every door is at least 0.9 m clear, and no wall lands inside one.
- Every portal is at least 1.0 m by 1.5 m.
- A 0.6 m wide robot can reach every room and corridor: from outside the
  entry on the ground floor, and from the exit stair landing on floors 2
  and 3.
- The exit stair's risers add up to one storey, its flights and landings fit
  the core, and it has at least 2.0 m of headroom.
- The slab tiles cover each floor exactly, around the stair, elevator and
  light-well voids.

## 3. Opening it in Webots

Webots R2025a, native on the Mac.

```bash
/Applications/Webots.app/Contents/MacOS/webots \
  vertex_ros2/test/simulation_sar/worlds/plaza_east_wing.wbt
```

To fly through the building by hand, generate a second world with a stock
Mavic 2 PRO on the staging pad under its stock keyboard controller:

```bash
python3 vertex_ros2/test/simulation_sar/worlds/gen_building.py --probe-drone
/Applications/Webots.app/Contents/MacOS/webots \
  vertex_ros2/test/simulation_sar/worlds/plaza_probe.wbt
```

`plaza_probe.wbt` is not committed. `--svg DIR` writes a drawing of each
floor plan.

## 4. How it is built

| Element | Construction |
|---|---|
| Walls | Stock `Wall` protos, split at each opening, with a lintel over each gap |
| Doors | Framed gaps with no leaf |
| Glazed windows | Stock `Window` protos. The glass collides |
| Portals | The same hole with wall below and above and nothing in it |
| Slabs and roof | Box tiles cut around the voids, the largest that fits first, so the open floor between the shafts is one tile. The stock Spot's foot is a cylinder, and one that lands on the joint between two tiles catches on their edges |
| Exit stair | Stock `StraightStairs` flights with a rail on the well side, and box half landings |
| Central stair | Box treads turned about a post, one turn per storey |
| Ground floor | The ground plane, so the entry and the exit have no step |

## 5. Assumptions and limitations

The report states one length, the floor-to-ceiling height of 8 ft 7 in
(2.62 m). Everything else is my reading of the plans or my choice.

- **Plan dimensions** are scaled off the figure 5 scan with its scale bar and
  snapped to 0.05 m. Read them as plus or minus 0.15 m.
- **Floor depth** (0.38 m) is assumed, and with it the 3.00 m storey.
- **North** is assumed. No plan has a north arrow, so I take the top of the
  page as north.
- **The exit stair** is assumed to be the pressurized one. The report says
  "the stairwell" without naming it. The corner stair is the only one drawn
  from basement to top floor.
- **Doors** are drawn on the plans as gaps, with no leaf or swing. Positions
  are the gaps I could read and every width is set to 0.9 m.
- **Windows** are one per bay on the long facades, placed by eye.
- **Stair geometry** inside both stair cores is mine. The plans show only
  that the corner stair is a dog-leg and the central one winds.
- **The ground floor** reuses the upper floors' outline, service band and
  east light well, with the classroom on the south side. Figure 2 differs
  from that in small ways.
- **Floors 2 and 3** use the typical layout. Figures 3 and 4 show an exhaust
  fan room in place of the first north office on those floors.
- **Added for the simulation:** the exit door at the foot of the corner
  stair and the unglazed windows. The south entry sits where figure 2 draws
  the entrance steps.
- **No furniture, no door leaves, no fire.** Rooms are empty.

The scans of the report are not in this repository.

## 6. The coordination fold

Every agent folds the same consensus-ordered log through the same pure
rules, so decisions such as who searches a sector and which robot fetches a
victim are computed, never negotiated. `nodes/sar_fsm.py` is the reference
fold and its docstring states the rules and lists the records.

| File | |
|---|---|
| `nodes/sar_fsm.py` | The reference fold, on `vertex_fleet.ReplicatedState` |
| `nodes/test_sar_fsm.py` | 50 tests: the rules, the fault cases at fold level, and the fixture replay |
| `viewer/sar_fold.js` | The same fold in JavaScript, for the viewer. It follows the Python fold branch for branch |
| `viewer/sar_fold.test.js` | Replays the fixture under Node |
| `fixtures/gen_sar_conformance.py` | Writes the fixture from the Python fold |
| `fixtures/sar_conformance.json` | A scripted log and the canonical snapshot after every record. It pins both folds |

```bash
python3 vertex_ros2/test/simulation_sar/nodes/test_sar_fsm.py
node vertex_ros2/test/simulation_sar/viewer/sar_fold.test.js
```

After an intentional change to the fold, regenerate the fixture and read
the diff, because it is a change to the protocol:

```bash
python3 vertex_ros2/test/simulation_sar/fixtures/gen_sar_conformance.py
```

What the fold decides:

- **The survey.** Nobody is given the floors. A side of the outline is
  flown in passes, one height each. A drone claims one pass of one side
  with `facade_claim`, first claim in log order wins, and reports it with
  `facade`: the top of the wall it saw, whether there is more wall above
  its band, and every opening it found, each with its place, its foot and
  head, its width and the floor height seen through it. A pass above the
  first can be claimed once the one under it is held or has seen more
  wall above it, so several drones fly one side at once. A side is in when
  its passes are, up to the first that saw no more wall above it. An
  opening two passes both saw is kept once, as far as either saw it. The
  floors are the distinct floor heights among the openings, lowest first,
  and each opening belongs to the highest floor that is not above its foot.
  They are made as soon as the sides in show every floor, so drones can go
  in while the rest of the outside is still being flown: the lowest floor
  seen is the ground floor, there are two or more, they are evenly spaced
  (within 0.5 m), and one more storey on top of the highest comes to the
  top of the wall, give or take a metre. A floor missed between the others
  or above them would break one of those, and then the floors wait for all
  four sides. A floor keeps its number once it has one. A side that comes
  in later adds its openings, and any floor higher than those already made.
  A height between two floors, or under the first, is no new floor. Until
  there are floors the phase is `surveying`, there is no sector to claim and
  no floor to report a victim on. A drone that fails gives its pass back.
- **Tracks.** A drone in the air says where it is, how high, how fast it
  is going which way and the point it is making for, with `track`, about
  three times a second while it moves and once a second while it hovers.
  The fold keeps each drone's latest. That is all the drones know of each
  other, and they keep apart by it (section 7d).
- **Sector claims.** One 3 m sector per drone, first claim in log order
  wins, and only the holder can mark it searched or solid. A sector that is
  searched, solid, hot or already held cannot be claimed.
- **Finds.** A report creates the victim on every peer at one log position.
  A report within 2 m of a known victim on the same floor is a second
  sighting.
- **Dispatch.** A victim can be assigned on its first report. `assignments()`
  pairs free robots, in id order, with waiting victims: first those with
  the fewest sectors still to search on the path from their floor's stair
  door (`route_left`), then the nearest to the fire exit, floors first, then
  sector steps from the floor's stair door once a drone has seen it. A
  `rescue_go` takes effect only if it matches that pairing. A robot sends
  it only once it has a safe route to the victim, so the victim whose way
  is searched first is the one a free robot takes.
- **Finding the exit.** Nobody is told where the exit is. A drone that sees
  the door out of the building from outside says so with `exit_spotted`,
  and one that sees an exit stair door inside says so with `exit_found`.
  The first sighting of the door out stands, and so does the first report
  of each floor's stair door. Neither opens anything.
- **Who maps the exit.** Nobody is the exit mapper until a drone has seen
  an exit. The first drone to see one, by either record, takes the role.
  If it can no longer act or has landed, the role passes to the drone
  that can whose last track is nearest where the exit was seen, ties to
  the lower id, and drones with no track after those with one. The role
  stays with whoever has it, even when the first one comes back.
- **Exit route.** Only the current exit mapper's word verifies the route,
  and its records carry where things are. `exit_segment` verifies one flight
  and gives its storey, how many segments that storey has, and its shape.
  `exit_door` gives a floor's stair door and its position. `exit_portal`
  gives the door out of the building. Any agent can block a segment until
  the mapper verifies it again.
- **When the exit is usable.** `exit_usable(floor)` is true when the door
  out is known, every segment of every storey below that floor is verified
  and not blocked, and the floor's stair door is open and placed. A storey
  counts only when all of its segments are known.
- **Zones.** Every flight of the exit stair and every landing is a zone.
  In the first storey they are `S1h` (the hall), `S1a` (the first flight),
  `S1m` (the half landing), `S1b` (the second flight) and `S1t` (the landing
  at its head, which is the second floor's). Each floor is a zone too, `F1`
  to `F3`. A robot moves through a stair zone only while it holds it.
  `zone_take` is granted whole or not at all, first in log order, and
  `zone_free` gives zones back.
- **Robots never meet head on in the stair.** A take on the stair says
  which way the robot is going, `up` or `down`. Two robots going the same
  way share the stair, each in zones of its own, so the second follows the
  first a flight behind. The one in front goes first, whoever asked first:
  a take is granted over zones that a robot going the same way holds when
  that one is three zones or more behind (`STAIR_PASS`). A robot at the
  second floor's door does not wait for one coming down from the third
  that has the stair below it. That one stops short of what it lost and
  follows. Two going opposite ways share it only while they
  walk apart: a take is refused when a robot coming the other way holds a
  zone further along. A robot waiting on a floor to come down starts as
  soon as one climbing past is above it. A take may also name zones that
  must be clear of other robots.
- **A floor is the right of way to its stair door.** The robot that holds
  a floor's zone walks it freely and comes back to the door first. It gives
  the zone up when it is in the stair on its way down.
- **Hazards.** A sector turns hot on heat 2 or more from two distinct
  witnesses, or from one ground robot.
- **The map.** `map_patch` carries the cells an agent's range sensor showed
  on one floor, as runs of free and occupied cells. The fold merges them
  into one map of 0.1 m cells per floor. Free never overwrites occupied. A
  patch with any bad part is dropped whole. Section 7a has the rest.
- **Trust.** Two finds proved false and the reporter is distrusted for good.
  An agent that turns unhealthy or distrusted gives back its claim and its
  zones, and the sectors it marked searched or solid return to the frontier.
  A victim a robot held goes back to the queue. Its finds stay.
- **Priority.** Open sectors between a floor's exit door and a waiting
  victim are searched first, once a drone has seen that door. The fold's
  path is over the sector grid, with no walls in it. A drone uses the team
  map where it can (section 7, step 8).

The records, by what they are for:

| Records | |
|---|---|
| `hello`, `health`, `suspect` | The roster, the health beacon and the silence lease |
| `facade_claim`, `facade` | The survey of the outside: a side of the outline, and what was found on it |
| `track` | A drone's position, height, velocity and the point it is making for |
| `sector_claim`, `sector_searched`, `sector_solid`, `sector_release`, `floor_transit` | The search |
| `victim_reported`, `victim_seen` | Finds |
| `exit_spotted` | A drone saw the door out of the building from outside |
| `exit_found` | A drone saw an exit stair door |
| `exit_segment`, `exit_door`, `exit_portal` | The exit mapper's word on the route |
| `exit_blocked`, `segment_traversed` | Any agent blocks a segment. A robot says it walked one |
| `zone_take`, `zone_free` | A robot's hold on the exit stair and the floors |
| `hazard` | Heat in a sector |
| `rescue_go`, `rescue_arrived`, `victim_absent`, `rescue_out` | A robot's trip |
| `rtb`, `ready` | A drone grounds itself and comes back |
| `map_patch` | Cells for the team's map |
| `reset` | Wipes the state and starts a new epoch |

The docstring of `nodes/sar_fsm.py` has an example of each.

Limits of the fold as it stands:

- **A floor nobody can see into from outside is not found.** The floors
  come from floor heights seen through openings. A storey with only glazed
  windows would be missed.
- **The outline is a rectangle.** The four sides are the four sides of the
  footprint the team is given.

- **Assignment ignores robot positions.** The log carries no poses, so the
  pairing ranks victims by how much of their way is still to search and by
  distance from the fire exit, and takes robots in id order.
- **A robot's hazard report is taken at its word.** The rule is "the robot
  standing in the sector", but the fold does not know where a robot stands.
- **A zone is a name in the fold, not a place.** The fold records who holds
  it. Keeping out of a zone it does not hold is the robot's own doing.
- **The exit route is the mapper's word.** The fold checks that the record
  is well formed and comes from the current mapper. It cannot check the
  shape or the position it is given.
- **A drone that hides a victim is not caught.** The sector reopens only if
  that drone is later distrusted or goes silent.
- **The Rust fold is not written.** `drone_peer` passes records through and
  folds nothing. Every agent, on either tier, folds in Python.

## 7. The agents and the world

```
 Webots (native, optional)              Docker
 ┌──────────────────────────┐          ┌─────────────────────────────────────────────────────┐
 │ plaza_stage.wbt          │          │ rosbridge :9090                                     │
 │ sar_stage (supervisor) ◄─┼/sar/world─ sar_world_node   victims, fire, stand-in sensors    │
 │  places the drones, the ─┼/sar/bodies►  ▲ /sar/pose   │ /sar/sense      ▲ air link (TCP)  │
 │  victims and the fire    │          │   │             ▼                 ▼                 │
 │ sar_spot x2 ─────────────┼/sar/body─► sar_agent x2   g1 g2             sar_drone x6       │
 │  walks each Spot         │          │   │ propose     ▲ ordered log     a1 a2 a3 b1 b2 b3 │
 └──────────────────────────┘          │   ▼             │                 │ stdin   ▲ stdout│
                                       │ vertex_node x2 ─┘                 ▼         │       │
 viewer/sar_viewer.html ◄─ /sar/world, │   ▲                               drone_peer x6     │
   /sar/fold, /sar/digest, /sar/map    │   └───── one Vertex committee, 8 peers (UDP) ─────┘ │
                                       └─────────────────────────────────────────────────────┘
                                         ground tier: Tessera, ROS 2     air tier: no ROS
```

| File | |
|---|---|
| `nodes/sar_brain.py` | What each agent decides: searcher drone, exit mapper, ground robot. No ROS in it |
| `nodes/sar_plan.py` | What is known of the building, in three parts. `Plan` is the truth from `plaza_truth.json`, and only the world reads it. `Site` is what a brain knows: the outline and the staging pad, which it is given, and the floors and openings, which it reads from its folded state once the survey is agreed. `Chart` plans routes on the map the team built |
| `nodes/sar_world.py` | The world: victims, fire, where every drone really is, and what each agent's sensors show from there |
| `nodes/sim_local.py` | A whole mission in one process on a pretend ordered log |
| `nodes/test_sar_mission.py` | Mission tests on `sim_local`: eight seeds and the fault cases |
| `nodes/sar_agent.py` | One ground robot on real consensus through Tessera: a brain behind `VertexAgent` |
| `nodes/sar_drone.py` | One drone on real consensus, a plain Python process with no ROS. It starts its `drone_peer`, gives it the records to propose and folds the ordered log it gets back |
| `drone_peer/` | A small Rust binary, one per drone, that links the `tashi-vertex` crate directly. It decides nothing: records in on standard input, the ordered log out on standard output |
| `nodes/sar_world_node.py` | The world as a ROS node. It also serves the air link, a TCP socket for the drones, and relays what they send to the ROS topics |
| `sar.launch.py`, `sar_launch_lib.py` | The container-side launch: the world node and the eight agents, in two tiers of one committee |
| `sar.launch_test.py` | The headless integration test on real Vertex |
| `controllers/sar_stage/sar_stage.py` | The Webots supervisor that places the drones, the victims and the fire, sends where each drone body really is, and logs drones that come close |
| `controllers/sar_spot/sar_spot.py` | One ground robot's body in Webots: a Spot that walks the route its brain sends and reports where it is |
| `controllers/sar_fly/sar_fly.py` | One drone's body in Webots: it flies under physics to where its brain wants it, by the speed of its four propellers |
| `viewer/sar_viewer.html` | The live 2D viewer |

**The fleet.** Six drones and two ground robots, eight peers in one
committee (f = 2).

| Id | Vendor | Role | Reaches consensus through | Body on the stage |
|---|---|---|---|---|
| `a1`, `a2`, `a3` | A | Searcher. The first to see an exit maps it | `drone_peer` | DJI Mavic 2 PRO |
| `b1`, `b2`, `b3` | B | Searcher | `drone_peer` | Bitcraze Crazyflie |
| `g1`, `g2` | G | Rescue | Tessera (`vertex_node`) | Boston Dynamics Spot |

**The two tiers.** A ground robot is a `vertex_node` and a `sar_agent` on
ROS 2. A drone is a `sar_drone` process and the `drone_peer` it starts.
`drone_peer` pins the same `tashi-vertex` version as `vertex_core`, because
both tiers must link one engine protocol version to form a committee. The
tiers share that protocol and the record schema. Every agent is a peer of
every other, whichever tier it is in, and the brain and the fold are the
same Python code on both.

**The two planes.** Decisions travel only through consensus. Everything
else is the data plane. A ground robot publishes its pose on `/sar/pose`
and reads its sensors from `/sar/sense`. A drone does the same over the air
link, a TCP socket on the world node that carries one line of JSON a
message: its pose goes up and what its sensors show comes back.

The pose a drone sends is the position it reckons by its own motion. The
world keeps where the drone really is and answers its sensors from there.
In Webots the stage also sends where each drone body really is on
`/sar/bodies`, and a drone with a satellite fix is told that with its
sensors (section 7d).

A drone also sends its folded state, a digest of it and the team map up
the air link. The world node relays them to `/sar/pose`, `/sar/fold`,
`/sar/digest` and `/sar/map`, so the viewer, the Webots stage and the
launch test see both tiers alike. That is telemetry. No agent reads another
agent's pose, state or map from it to decide anything.

**What an agent knows.** A brain is given two things: the outline of the
target building and where the staging pad is. It is given no floors, no
doors or windows, no walls, no rooms, no stair and no exit. The floors and
the openings come from the survey (section 7b). It flies or walks on the
map the drones build (section 7a), and a cell nobody has seen is closed to
it. A drone is not given its own position either (section 7c).

**How a mission goes.**

1. Every agent says `hello` and starts its health beacon.
2. All six drones survey the outside. Each claims one pass of one side of
   the outline, a height, flies round to it, and flies along it with its
   range sensor turned on its side. Its first pass is in its vendor's
   band: vendor A's three Mavics fly the lowest pass, at the height of the
   first floor, and look for the exit, and vendor B's three Crazyflies
   climb to the second floor and fly the passes from there up. After that
   a drone takes whichever pass is open. It reports the openings it found
   and the floor heights it saw through them. The side against the other
   wing cannot be flown and is reported as such. As soon as the sides in
   show every floor (section 6), every agent has the same floors and the
   openings found so far. On this building that is the south side, about
   50 s in. The drones flying the rest of the outside finish their passes
   and take the next ones while there are passes for them. The others go in
   at once.
3. The searchers deal themselves round the floors by id, two to a floor
   at most. Each flies round the outside to the widest opening on its
   floor and goes in through it, one at a time. From the moment they take
   off they keep apart by the tracks they send each other (section 7d).
4. Searching is exploring. A searcher looks for the nearest edge of the
   known map in a sector nobody holds, claims that sector, and waits for
   the claim to come back in the log. Then it flies to the nearest part of
   its sector it has not seen itself, looks, and the edge moves.
5. When it has itself seen every part of the sector it can reach, it
   reports the sector searched. A sector it cannot get into at all is
   reported solid. Searchers keep out of the exit stair, which is the
   mapper's to fly.
6. The drone flying the lowest pass of the east side sees the door out
   of the building at the foot of the exit stair, about 30 s in, and
   proposes `exit_spotted`. Being first, it is the exit mapper, and it
   verifies the door out with `exit_portal` at once. It finishes its part
   of the survey. When the floors are in it flies round to the door out
   and in through it, at the height of the first floor, into the foot of
   the stair. If nobody sees the door out, the first drone to see an exit
   stair door inside (`exit_found`) is the mapper. It flies to that door
   on the map and goes into the stair, waiting for a door below the top
   floor: from the top landing only one flight shows, and it takes two to
   find the well between them.
7. The mapper maps the stair from the ground to the top: each flight, each
   floor's stair door with its position, and the door out of the building.
   It says a flight or a door again when it has seen it enough times from
   inside the stair to place it better. Then it keeps watch on the stair:
   it flies the open well between the flights from the top to the ground
   and back, clear of the treads the robots walk, and stops 5 s level with
   each floor's landing. Every flight and stair door passes in front of its
   camera again, so what it says of them stays current. When every sector is searched and every victim is
   out, it flies down the well, out by the door at the foot of the stair,
   and back to the pad.
8. A drone that sees a victim reports it at once. Searchers turn to the
   sectors a robot will walk through to reach it: the shortest walk on the
   team map from the floor's stair door to the victim, through ground seen
   free or not seen at all, with a robot's room round it and the hot
   sectors closed. Until the map leads there, the fold's path stands in for
   it. A floor with such sectors counts for ten times its other work when a
   drone picks a floor, and a drone on a floor with none goes to one that
   has them, if there is room there. Only as many go as there is room for,
   the drones on the nearest floors first, by id, so every drone reckons
   the same ones.
9. The moment the door out is verified, both robots walk round the
   outside to their places by it, short of the door and clear of the way
   out, side by side, so either can go in first. They wait there,
   listening for victims. A robot takes up the victim the fold pairs it
   with only when the exit is mapped to that victim's floor and a route
   exists on the team map through sectors that are done (searched or solid)
   and not hot. It goes in at once. No robot goes inside before that. A robot walking in just behind the other
   keeps 2.5 m back from it, and passes one standing off to the side. A robot
   coming back from the ground floor waits at the stair door there, not in
   the hall, which is part of the stair. When the mission is over, a robot
   by the door goes home along the way out, not back along the way in, and
   the second waits until the first is clear of it. A victim that lies in
   the exit stair, where a robot fell with it, is reached from the floor's
   stair doorway.
10. Near the gate it asks for the stair and the victim's floor. Whoever
   asks first has it, except that of two going the same way the one in
   front always goes first, and the other follows it, whoever asked first. A robot that would meet one coming the other way waits
   off the stair, at the gate or at its floor's stair door, until that one
   is past. A robot with a victim comes down before one without goes up,
   unless the one going up is bound for a higher floor and the one with a
   victim is not in the stair yet: then the one going up climbs past that
   floor first, and the other waits at its stair door until it is above.
11. Two robots bound for the same floor share it. The second follows the
   first up without the floor's zone and keeps clear of the first one's way
   back to the stair door: it walks on to its own victim if its way leaves
   that one soon enough, and otherwise stands in a bay to one side until
   the first is in the stair. The first lets it onto the floor before
   setting off for the door. The second waits for the floor's zone before
   it comes back itself.
12. On a floor it walks a route with its corners eased, so its legs are not
   asked to turn 45 degrees a step. It stands to pick a victim up at a
   place with half a metre clear all round, where it has room to turn and
   come back. Going down, it waits at the floor's stair door until the
   landing and the first flight are both its own, so it does not have to
   stop at the head of a flight.
13. It climbs on stair waypoints built from the flight shapes the mapper
   reported, frees each flight and landing as it leaves it, and walks the
   floor at 0.6 m/s. It gets its whole route at once, with a mark for how
   far it may go, and stands at the foot of a flight that is not yet its
   own. It carries the victim down and out, and sets it down at staging.
14. Agents that feel heat report it. Two witnesses close a sector. The fire
    is in office `F2-N1`, and the central stair core is full of smoke on
    every floor.

**Faults.** `nodes/sar_brain.py` has four switches, set per agent through
`SAR_FAULTS`: `die_at` (seconds), `mute` (never report a victim), `invent`
(report victims that do not exist) and `fire_everywhere`. A drone that
dies falls onto the ground or the floor it was over.

## 7a. The map the drones build

The drones are given no map to draw on. Each one carries a range sensor,
and what it sees becomes the team's map through the ordered log. That map
is what every agent navigates by.

- **The sensor is a stand-in.** `sar_world.py` casts one level sweep of 120
  rays out to 6 m against the true walls of the floor the drone is on, once
  for every 0.4 m the drone travels. Nothing reads a Webots lidar for this.
- **Each drone keeps its own map** of 0.1 m cells per floor: unknown, open
  or wall. A 3 m sector is 30 cells on a side (`MAP_SUB` in `sar_fsm.py`).
  Once a second the drone proposes cells the team does not have yet as a
  `map_patch` record, at most 200 runs of open cells and 200 of wall cells
  a patch.
- **The fold merges the patches** into one map that every agent holds
  alike. Open never overwrites wall, and wall overwrites open, so the order
  of two drones' patches cannot hide a wall. The snapshot carries the cell
  counts per floor and per agent, so the agreement check covers the map.
- **Routes are planned on it** (`Chart` in `sar_plan.py`). A cell nobody
  has seen is closed. A route keeps 0.2 m (`CLEAR`) from a mapped wall and
  pays to pass within half a metre of one, which keeps it to the middle of
  a door or a corridor.
- **A drone plans on its own map and the team's together**, so it can act
  on what it has just seen. It explores by flying to the edge of what is
  known.
- **A drone draws only when it is sure of where it is.** A drone that has
  flown more than 4 m since a satellite fix or a sweep that sat well on the
  map keeps what it sees to itself. It still flies by it. A hit one cell
  behind a wall already on the map, or less than a cell in front of one, is
  that wall again and is not drawn, so a small error in position does not
  thicken the walls and close a door.
- **Open space the team has agreed stays open** unless a drone is very
  sure. A hit on a cell the team map calls open is shared only when the
  sweep sat on the map with 85% of its rays, or the drone has a satellite
  fix. Otherwise the drone keeps that wall to itself and flies by it.
- **A ground robot plans on the team's map only**, and only in sectors the
  team has agreed are searched or solid and not hot, plus the exit stair
  and its door. The robots have no range sensor in the mission and add
  nothing to the map.
- **The viewer's 3D tab** draws that map and nothing else: a tile for open
  space and a column for a wall, coloured by the vendor that saw it first.
  It reads the cells from `/sar/map`. The first trusted agent in the roster
  sends them every two seconds, and when that is a drone the world node
  relays them from the air link.

Limits:

- **The map is as good as the drones' positions.** Across the eight test
  seeds a drone is on average 2 to 3 cm from where it thinks it is, and at
  worst about 23 cm for a moment. Fewer than one wall cell in a hundred is
  more than a cell from a true wall. The mission tests allow one in ten,
  and none more than three cells out. The stair the mapper reports is
  within 7 cm of the true one.
- **A ground robot's position is still the simulator's.** It walks by the
  team's map with a position it does not have to work out.
- **The map is a level slice per floor**, drawn with walls at one height. It
  does not record door heads, window sills or the stair treads. The shape
  of the exit stair comes from the mapper's records, not from the map.
- **A wall is placed to within about 0.1 m.** A ray that grazes a corner can
  mark the cell next to it, and the 0.2 m clearance allows for it.
- **A wall cell never clears.** An obstacle that is later moved stays on the
  map.

## 7b. The survey of the outside

Nobody tells the team how many floors the building has or where it can be
entered. The drones find out before anyone goes in.

- **The sensor.** Outside, the world casts the range sensor against the
  building as a solid: the outside walls with their doors and open windows,
  the slabs, the parapet, the other wing and the ground. Turned on its
  side, the sensor gives a fan of rays in an upright plane, one ray a
  degree from 45 below level to 75 above, out to 12 m, one fan every 0.1 m
  flown. Glass stops a ray, so a glazed window reads as wall.
- **The flight.** A side is flown 3 m out, in passes 3.3 m apart from
  2.4 m up, until a pass has covered the top of the wall. For this
  building that is three passes, at 2.4, 5.7 and 9.0 m. Each pass is a
  claim of its own, flown at the drone's top speed: 1.5 m/s for the
  Mavic and 1.0 m/s for the Crazyflie. Before anyone has seen how high
  the walls go, two passes above the first are flown at once. Higher
  ones wait for a pass under them to see wall above it.
- **Who flies what.** Every free drone works out the same split of the
  open passes from what all of them know: where each drone is, or where
  a busy one will be when its pass is done, how fast each airframe flies
  and climbs, and how far round the building each side is. The split is
  the one that flies the most passes at once and, of those, has the last
  pass done soonest. So the side furthest round goes to a fast drone, and
  a drone about to finish next to an open pass keeps it. A drone's first
  pass is in its vendor's band: the lowest pass for vendor A, the passes
  above it for vendor B. A band with no drone of its vendor left to start
  in it is open to all. A drone left out of the split waits where it is
  until a pass opens for it. The drones leave the pad a second apart,
  and a drone waits on its pad only while another is over it or about to
  cross it.
- **The picture.** The drone keeps a grid of 0.1 m cells on the outside
  face, within its band: 3.15 m over and under its height. A cell is wall
  where a ray stopped at the face and open where a ray went half a metre
  or more past it. A patch of open cells with wall over it, at least 0.6 m
  each way, is an opening. A recess open to the sky is not one, and
  neither is a patch that runs on out of the band: the bands overlap by
  2.7 m, so every window is whole in one of them. The floor seen through an opening is the height most of the
  rays through it came down on.
- **What stops it.** A drone looks ahead with a level sweep and stops for
  anything within 2 m in its way. On its own side it surveys as far as it
  can get. A side it cannot get onto at all, here the one against the
  other wing, it reports with no openings, and the passes along the sides
  next to it stop a metre short of what stands there. A way round the building that
  is blocked it remembers, and it goes round the other way.
- **Getting in.** A drone enters a floor through the widest opening the
  survey found there, or one nearly as wide, at the middle of its height.
  On the ground floor that is the entry door, 1.8 m wide, and not the exit
  door, 0.9 m. On the upper floors it is the two open windows.

In the eight test seeds the survey finds the three floors at 0.0, 3.0 and
6.0 m, both doors and all four open windows, with each opening placed to
within 0.1 m.

## 7c. Where a drone is

A drone is not told its position. The world knows it, and uses it only to
answer the drone's sensors and to judge whether it has flown into
something.

- **Dead reckoning.** The drone reckons its position from its own motion.
  The world adds a drift to that: a random walk of 2 cm, each way, per root
  metre flown without a satellite fix. After 100 m that is about 0.2 m.
- **Outside.** More than half a metre clear of the walls the drone has a
  satellite fix, good to a centimetre, and takes it.
- **Inside.** There is no fix. For every sweep of its range sensor the
  drone works out, ray by ray, how far the wall on the map is from where
  it thinks it is, its own map and the team's together. The differences
  from what it measured give the offset, by least squares over the rays,
  and it moves its idea of where it is by that. This is what the agreed
  map does for a drone: the walls the team has agreed tell it where it is.
- **The outline as an anchor.** The outline is the one thing the drone
  knows for certain. On its way in it measures how thick the outside wall
  is. After that a ray that ends on the inside face of the outside wall
  fixes the drone in that direction whatever the map says.
- **Losing its place.** When too few rays agree, the drone is not sure
  where it is. It stops telling the team what it sees. If that lasts for
  3 m it tries the sweep over a wider patch, a cell at a time, and takes
  the place where most rays end on a wall, if one place stands out.
- **Not hitting things.** A drone has a body 0.1 m in radius. If that
  body meets anything solid, or another drone's body, the drone has
  crashed and stays where it fell. Its routes keep 0.2 m from mapped walls. Each sweep also checks
  the next 1.5 m of its route against what the sweep itself hit, which is
  measured from the drone and so is right however far out its position is.
  If something is within 0.22 m of the route it stops and plans again.
- **Flight.** A drone speeds up and slows down by at most 2 m/s2. It slows
  for the end of a route and nearly stops to turn a sharp corner.

Limits:

- **The walls here sit on the map's own grid.** The building's truth is a
  0.1 m grid and so is the map, so a wall drawn in the right cell is drawn
  exactly. A real building does not line up with the grid, and the
  position estimate would be a few centimetres worse for it.
- **Heading and height are taken as known.** The drone is assumed to hold
  its heading by compass and its height by a downward range sensor.

## 7d. How the drones keep apart

The drones have no lanes and no heights of their own. Nobody knows the
building well enough to give them any. They keep apart as they go, by what
each one says of itself through the ordered log: where it is, how high,
how fast it is going which way, and where it is making for.

- **It says where its body is.** In Webots a drone's body flies under
  physics and trails the place its route has reached, most of all coming
  down. Outside, where it has a satellite fix, a drone knows where its
  body really is, and its track says that, not where it means to be. It
  measures how near the others are from there too. Inside, the body is
  placed where the route has it, so the two are the same.
- **Its route waits for its body.** When its body trails its place by more
  than 1 m in plan or 0.8 m in height, the place holds until the body
  catches up, and a move off its height for another drone stops where the
  body is. What a drone says it is doing is what its body does.

- **One rule, the same on every drone.** Two drones are on course to meet
  when they are within 2 m of each other, or their courses bring them
  within 1.2 m in the next 4 s, and they are less than a metre apart in
  height. Both read the same tracks, so both know it, and both know which
  of them comes first: the one whose id sorts first.
- **The first flies on.** A drone only ever gives way to one before it, so
  the first of any group always gets on, and nobody waits in a ring. A
  drone that gives way holds further back the faster it is going: two
  seconds of its own speed, and never less than 3 m, while it is level
  with the other.
- **The other changes height.** It takes the height nearest its own that
  is clear of every drone before it by 0.55 m (0.9 m outside, where the
  bodies fly themselves and wander a little): its own, or 0.7 m below it,
  or 0.7 m above it (1.3 m outside). Of those it takes one it can reach
  without passing through a drone right over or under it, and inside, one
  that keeps 0.4 m off the floor and 0.8 m under the next floor's level.
  It holds where it is until it is that far from them, then flies on under
  or over. When nothing has been near for 2 s it comes back to its own
  height.
- **Outside, it steps aside.** Two drones one over the other, one going
  down and the other up, have no clear height between them: every height
  the second could take is in the first one's way. Outside, after 3 s held
  like that, the one that gives way moves 1.8 m level, straight out from
  the side of the building it is by, and goes on with its route from
  there. Off a corner it moves out to the south or the north, never west,
  where the other wing stands.
- **A pass starts clear.** A drone starts a pass at the end of its side
  that no other drone is at or making for, and if another drone is making
  for where it is, it flies to that end level and changes height there. A
  drone flying a pass that moves off its height to let another by stops
  along the side until it is back, and keeps nothing its sensor saw more
  than 0.3 m off that height: from under it, it cannot look down through a
  window onto the floor behind, and the floor height it reported would be
  wrong.
- **Destinations count.** A drone will not fly to a point within a metre
  of where a drone before it is, or is making for. It picks another. A
  drone hovering where one before it is bound for moves out of that one's
  height.
- **One at a time through the wall.** In a door or a window there is no
  room to be above or below. A drone waits outside an opening while
  another is in it, while one that comes before it is as near to it, or
  while a drone is at the place it would come out. It goes through at the
  height of its route, never while it is off it. A drone that is leaving
  waits a metre to one side of the opening, so one coming in has the place
  in front to itself.
- **Up and down away from the wall.** The windows of one floor are often
  right over those of the next, and a drone by the wall in line with them
  could be taken to be in one, with no room to move. So a drone just out of
  an opening that is bound for another height flies straight out to 3 m
  from the wall first and changes height there, where it gives way like
  anywhere else. And a drone by an opening that is going up or down at
  more than 0.3 m/s, or whose next point is at another height, is not in
  the opening, whatever its height: going through is always level.
- **No dodging in the gap.** A drone within the wall's thickness of an
  opening, from 0.4 m out from its face to 0.8 m in, never moves up or down
  to get out of another's way, whatever its route does next: there is
  solid right over and under it. And a leg that goes through an opening
  with no point in it, as one does after backing out of another's way, is
  still a way through that opening. The drone comes back to its route's
  height outside and waits there before it goes on.
- **Off the pad in turn.** The drones leave the staging pad in the order
  of their ids, a second apart, and none goes up while a drone in the air
  low down is within 1.2 m of its pad, will cross it in the next 3 s, or
  is within 4 m and bound across it. A drone that has landed says so, so
  the others stop waiting for it.
- **Two searchers a floor.** Under a ceiling there is height for two
  drones to pass a third and no more. A drone does not go to a floor that
  already has two searchers on it or bound for it, by their tracks. It
  waits on the staging pad.
- **Room off the walls.** A route is drawn on the team's map and made
  straight where it can be, but a straight stretch keeps as far from the
  walls as its ends do: in the middle of a corridor, half a metre or more.
  A body that flies itself drifts off its line at a corner, and a line
  drawn the least clearance off a wall leaves it no room to.
- **What it costs.** A drone's word is about a second old when another
  acts on it: the time to reach consensus and the time between two tracks.
  The margins above are sized for that.

A drone whose body comes within 0.2 m of another's has crashed, and so has
the other. The mission tests fail on it. In the eight test seeds no two
drones touch.

`sim_local.run(lag=True)` gives each drone a body that trails its place
the way a Webots body does: it closes on it in about a second, climbs at
1 m/s and comes down at 0.4 m/s. In Webots the stage logs every time two
drone bodies come within their propeller spans of each other plus 0.3 m,
and less than 0.6 m apart in height, as `NEAR`, or `TOUCH` when they
overlap.

Limits:

- **The order is by id.** It takes no account of who is carrying what or
  who is in a hurry.
- **A drone that says nothing is not avoided.** A drone that has died
  falls, and is dropped from the tracks when the team suspects it. Until
  then the others steer round where it last said it was. No drone senses
  another directly.
- **Rotor wash is not modelled.** Two drones pass 0.55 m apart in height.

## 7e. How a drone's body flies in Webots

Outside the building each drone body flies under Webots physics. Nothing
places it. `controllers/sar_fly` reads the body's position, attitude and
turn rates and sets the speed of its four propellers, and the thrust holds
it up.

- **Two airframes.** The DJI Mavic 2 PRO and the Bitcraze Crazyflie, each
  with the motor mixer of the controller Webots ships for it. The gains
  are found for this world's 16 ms step, which is coarser than those
  controllers were written for and has no air damping.
- **One position loop on top.** From where the body is to where its brain
  wants it: a speed to fly at, no more than 2.5 m/s, and from that a tilt.
  The speed it asks of itself changes by at most 3 m/s2. Height is a rate
  of climb, at most 1.5 m/s.
- **What made it fly.** The Mavic needed four times the rate damping. The
  Crazyflie needed its lift and its tilt to change smoothly: its motors
  take time to change speed, and while all four race to a new lift it has
  nothing left to steer with. Both go straight up before they move
  across.
- **How well.** In a trial arena both follow a route at 1 m/s to within a
  few centimetres on a straight leg and overshoot a sharp corner by 0.3 to
  0.6 m. At 2 m/s the Mavic averages about 0.7 m behind its place.
- **Inside it is still placed.** Within 1.6 m of the outline and in the
  building the stage puts each body where the world model has it, with
  its propellers turning at hover speed. A doorway is 0.9 m wide and the
  routes keep 0.2 m from the walls. The controller does not yet hold a
  body to that, and the world model's own drone is a 0.1 m point, smaller
  than either airframe.
- **Put back.** A body more than 1.5 m from its place for 3 s is put back
  there and the stage says so in its log. That stands in for a drone that
  has fallen or been left behind.

What the mission decides on is still the world model's drone, not the body
in Webots: the sensors are answered from the model's position, and so are
the crash checks. The body follows it. The stage sends where each body
really is on `/sar/bodies`, and the world node tells a drone with a
satellite fix where its body is, so it can say so and wait for it
(section 7d).

`SAR_STAGE_PLACE=1` in the environment of Webots places every drone body
all the time, as before they flew.

## 8. Running

### 8.1 Tests

```bash
# The fold, the brains and the building. No ROS. The mission tests run
# seventeen whole missions and take several minutes.
python3 vertex_ros2/test/simulation_sar/nodes/test_sar_fsm.py
python3 vertex_ros2/test/simulation_sar/nodes/test_sar_mission.py
python3 vertex_ros2/test/simulation_sar/worlds/test_gen_building.py
node vertex_ros2/test/simulation_sar/viewer/sar_fold.test.js

# The Python tests above plus the mission on real Vertex, in the container.
docker compose run --rm sim simsartest

# Only the mission on real Vertex.
docker compose run --rm sim simsarlaunch
```

The mission tests run whole missions in one process on a pretend ordered
log: eight seeds with no fault, and the fault cases. On every tick they
check the agents against the true plan and their true positions, which no
agent has:

- No drone has flown into anything, another drone included.
- No drone flying a floor and no robot walking one is ever inside a wall.
- A robot on a floor is only in a sector the fold calls searched or solid,
  and not hot.
- Two robots are never in the exit stair together.
- No robot is inside the building before the mapper has reported the door
  out.

They also check that every victim is brought out and that every agent's
folded state is equal at the end. The eight-seed test checks the survey
and the map as well: the floors are the true ones at the true heights,
every floor has an opening to enter by, the map covers more than 60% of
every floor, and at least nine wall cells in ten are within one cell of a
true wall.

The launch test runs the mission on real Vertex at twice real time,
with both tiers in one committee. It checks that every victim is carried
out, that the fold ends in phase `done` on all eight agents with nobody
unhealthy or distrusted, and that all eight report the same state digest at
every event count they share. `simsartest` builds `drone_peer` with cargo
before it starts, and so do `simsar` and `simtest`.

To watch a mission's milestones without ROS:

```bash
python3 vertex_ros2/test/simulation_sar/nodes/sim_local.py --seed 3
```

### 8.2 Live

Start the container side. It builds `drone_peer`, then serves rosbridge on
port 9090 and runs the world node, six drones on Vertex directly
(`sar_drone` and its `drone_peer`) and two ground robots on Tessera
(`vertex_node` and `sar_agent`).

```bash
docker compose run --rm --service-ports sim simsar
```

Then open either view, or both. The mission starts when the container side
is up and does not wait for them.

```bash
# 2D: what the team has agreed, floor by floor
open vertex_ros2/test/simulation_sar/viewer/sar_viewer.html

# 3D: the building in Webots R2025a. Launch from a terminal so the
# controller runs under the python3 that has websocket-client.
pip install websocket-client
python3 vertex_ros2/test/simulation_sar/worlds/gen_building.py
/Applications/Webots.app/Contents/MacOS/webots \
  vertex_ros2/test/simulation_sar/worlds/plaza_stage.wbt
```

Run `gen_building.py` once before the first Webots launch. Besides the
worlds, it writes Webots' project file for the stage so the stock bodies'
camera overlays stay hidden. Without it a black camera overlay covers the
3D view, and you can hide it from the Overlays menu.

Settings, passed with `-e` to `docker compose run`:

| Variable | Default | |
|---|---|---|
| `SAR_SEED` | `1` | Where the victims are |
| `SAR_TIME_SCALE` | `1.0` | Mission seconds per real second |
| `SAR_SPREAD` | `0.0` | Chance, every 30 s, that fire crosses a door into the next room |
| `SAR_FAULTS` | `{}` | For example `{"b2": {"die_at": 40}}` |

In `sim_local`, seeds 1 to 8 take between seven and twelve minutes of
mission time, and seed 1 takes about eight and a half. The first 80 s or
so of every mission is the survey. To restart a mission, stop the
container side and start it again.

### 8.3 What you should see

- **In Webots:** all six drones leave the staging pad and fly round the
  building. The three Mavics fly low, along the first floor, and the three
  Crazyflies climb to the second floor and fly the higher passes. The one sent to the west side
  stops at the other wing and hovers. After about 80 s they fly round to
  the south side. Two go in by the entry door and three by the upper
  windows. The Mavic that saw the door out on the east side flies round
  to it, goes in at the foot of the stair, climbs the well to the top and
  stays there until the mission is over.
  Then it comes down the well, leaves by the fire exit and lands on the pad. Each agent carries a coloured ball: blue for
  vendor A, green for vendor B, orange for a robot. Victims are pink.
- **The robots in Webots:** a Spot that faces more than about 35 degrees
  away from where it is going turns where it stands before it walks, and
  it turns to face a stair door before it steps through: it is longer
  than a door is wide. Its body keeps along the route, hips over the part
  it has walked and shoulders over the part ahead, so it does not start
  round a corner with its tail still in a doorway. It stands 0.9 m back
  from a stair door, clear of the doorway, and stops at a victim where it
  has 0.75 m to turn round in when the room has such a place. Where it
  has not, and its back is to the way out, it walks backwards along its
  way to the first place with room and turns there. In the stair
  it is 1.15 m from nose to rear knees, which is the depth of a hall and
  more than a landing's. So it turns where its tail swings over a flight
  or into the doorway, never towards a wall, and it walks along a hall
  nose first. It starts up a flight from a square stand with its feet
  drawn in. Both Spots walk round to the east door as soon as a drone has
  seen it, about half a minute in, and wait beside each other short of it.
  A Spot goes in once the exit is mapped to its victim's floor. It
  climbs the stair on its own legs facing up it, and comes back down
  backwards and out, carrying a victim to the pad. A second Spot going the
  same way follows the first, a flight behind, and neither stops for the
  other: coming down, the one nearer the door out goes first. One that would meet another
  head on waits off the stair until that one is past.
- **After the search:** the searchers do not go home when the last sector
  is searched. A fire does not wait for the rescue, so they go on flying
  the floors, each to the part of its floor it has been away from longest,
  and report heat or a person as they always do, until the last victim is
  out. Then they fly out and land. They draw nothing more on the finished
  map while they keep watch, and a drone that finds the map shows it no
  way out flies back the way it came.
- **In the viewer:** sectors turn from dark to light as they are searched,
  a dashed outline marks a claim in its holder's colour, red is a sector
  closed by heat, and a pink outline marks the sectors the team searches
  first after a find. The header shows whether all agents' states agree.
  The agent table shows what each agent is doing, for example "standing by
  for an exit" or "waiting for the exit to be mapped", and which floors the
  exit is usable to.

## 9. What this version does not do

- **The mission's drone is a point with limits.** It follows its planned
  path at up to 2 m/s outside, 1 m/s inside and 0.5 m/s in the stair well,
  and no faster than its airframe can follow: the Mavic 1.5 m/s, 1 m/s2
  and 1 m/s up or down, the Crazyflie 1 m/s, 1 m/s2 and 0.7 m/s up or down.
  Asked for more, the body in Webots overshoots or loses its lift in a
  dive. Both come onto the ground at 0.25 m/s. Outside the building two
  drones pass no nearer than 0.9 m apart in height, since the bodies there
  fly themselves, and a drone does not move into the height of one right
  over or under it. It has a body 0.1 m in
  radius and crashes if that meets anything. There is no wind and no
  rotor wash. The body in Webots flies under physics outside the building
  and follows that point. Inside the building it is placed (section 7e).
  The mission tells the stage each drone's place about five times a
  second, in uneven bursts, so the stage does not jump a placed body to
  each telling: it runs it on at the speed its place has been moving, by
  the mission's own clock, eases it onto that, and lets it wait rather
  than step back when it has run a little past.
  The bodies shown, a Mavic 2 PRO and a Crazyflie, are larger than the
  point the mission flies.
- **The ground robots walk only in Webots.** There each Spot walks under
  physics on its own legs, the exit stair included by default.
  `SPOT_CARRY_STAIR=1` carries the body through the stair instead. With no
  Webots running, a robot is kinematic too: 1 m/s outside, 0.6 m/s indoors,
  0.3 m/s on the stair.
- **The robot body is told the stair's shape.** The Spot controller reads
  the floors, the treads and the half landings under its feet from
  `worlds/plaza_truth.json`. That stands in for the body's own perception
  of the ground. Its position also comes from the simulator. The robot's
  brain is told none of this: it has the floors from the survey and the
  stair from the mapper.
- **Sensing is a stand-in.** The world node tells a drone it sees a victim
  within 6 m with a clear line, and tells any agent about heat within 4 m,
  each as an offset from the agent. The range sensor is cast by the world
  node: against the true floor plan inside, and against the building as a
  solid outside. No decision in the
  mission reads a Webots camera or lidar. The Spot's lidar and depth camera
  only keep its own body clear of obstacles.
- **The exit is recognised by a stand-in camera.** The world node tells a
  drone about an exit stair door or the door out within 6 m with a clear
  line, and about the flights around it while it is inside the stair, with
  their shape. Nothing recognises a door or a stair from an image.
- **The robots' stair route assumes this building's stair.** The route
  builder (`RobotBrain._stairs`) takes each flight to run north or south,
  as the flights here do. It would not fit a stair that runs east or west.
- **A robot that dies in the stair still blocks it in Webots.** The fold
  frees its zone when it turns unhealthy, so the other robot may go. Its
  body is still on the stair.
- **Both drone vendors run the same code.** Vendor A and vendor B differ in
  their ids and their bodies on the stage. Both use the same `drone_peer`,
  the same Python brain and the same Python fold. The Rust fold is not
  written.
- **No 3D map.** The team's map is a level slice per floor (section 7a).
- **Fire spread is off by default**, and a spreading fire can reach a
  victim before a robot does. Smoke in the exit stair, a radio split and
  the crash-fault comparison are not modelled.
- **A robot that dies while carrying a victim** leaves it where the robot
  stopped. The team recovers only if a drone sees the victim there. On the
  exit stair the mapper, flying the well up and down, does. The first
  find is then closed as moved, which is not held against its reporter.
- **The viewer shows each agent's own summary** of its folded state. It
  does not fold `/vertex/event` itself yet, though `viewer/sar_fold.js` can.
