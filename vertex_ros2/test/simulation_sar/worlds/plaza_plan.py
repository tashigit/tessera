"""plaza_plan: the building description that gen_building.py turns into a world.

The building is the seven-storey wing of the Plaza Hotel, Washington DC, as
drawn in NBSIR 88-3800, "Project Plan for Full Scale Smoke Movement and Smoke
Control Tests" (J. H. Klote, National Bureau of Standards, June 1988). I model
three floors of it. The ground floor follows figure 2 and floors 2 and 3
follow the figure 5 typical layout.

Everything here is data. Units are metres. The origin is the outer south-west
corner of the wing, x runs east, y runs north, z runs up, and the ground floor
surface is z = 0.

Where the numbers come from:

- Plan dimensions are scaled off the figure 5 scan with its 0 to 20 ft scale
  bar (about 10.45 px per ft at 150 dpi) and snapped to 0.05 m. The report
  states no plan dimensions, so read them as plus or minus 0.15 m.
- CLEAR_HEIGHT is the one length the report states: "The floor to ceiling
  height in the Plaza Hotel is 8 feet 7 inches" (page 8).

What the source does not settle, so I chose:

- North. No plan carries a north arrow. I take the top of the page as north.
- STRUCTURE, the floor depth between a ceiling and the floor above.
- The exit stair. The report pressurizes "the stairwell" without naming it. I
  take the corner stair, the only one drawn from basement to top floor.
- Doors. The plans draw them as gaps with no leaf or swing. Positions are the
  gaps I could read. Widths are set to 0.9 m.
- Windows. One per bay on the long facades, read by eye, 1.0 m wide.
- The stair geometry inside both stair cores.
- The ground floor keeps the upper floors' light well on the east side and
  their service band. Figure 2 differs there in small ways I did not trace.
- The exit door at the foot of the corner stair and the portals (unglazed
  windows the drones fly through) are additions for the simulation. The south
  entry sits where figure 2 draws the entrance steps.
"""

# ── Vertical dimensions ────────────────────────────────────────────────────
CLEAR_HEIGHT = 2.62  # floor to ceiling, from the report
STRUCTURE = 0.38  # ceiling to the floor above, assumed
STOREY = CLEAR_HEIGHT + STRUCTURE  # 3.00
FLOORS = (1, 2, 3)
PARAPET = 0.6

# ── Plan extents ───────────────────────────────────────────────────────────
WIDTH = 16.80  # east-west, outer faces
DEPTH = 15.75  # north-south, outer faces
EXT_T = 0.40  # exterior masonry
INT_T = 0.12  # partitions

DOOR_W, DOOR_HEAD = 0.9, 2.1
WINDOW_W, WINDOW_SILL, WINDOW_H = 1.0, 0.9, 1.5

# The other wing: a closed block against the west wall. Its footprint is from
# the figure 5 outline. I give it the same height as the modelled floors.
WEST_WING = (-11.10, 0.0, 0.0, 21.55)  # x0, y0, x1, y1

# ── Walls ──────────────────────────────────────────────────────────────────
# ("H", y, x0, x1, thickness) runs east-west along y.
# ("V", x, y0, y1, thickness) runs north-south along x.
# Coordinates are centre lines. Exterior walls are the ones EXT_T thick.

EXTERIOR = [
    ("V", 0.20, 0.0, DEPTH, EXT_T),  # west, shared with the other wing
    ("H", 0.20, 0.0, WIDTH, EXT_T),  # south
    ("V", 16.60, 0.0, 7.10, EXT_T),  # east, south of the light well
    ("H", 6.90, 14.45, WIDTH, EXT_T),  # light well, south side
    ("V", 14.65, 6.70, 9.15, EXT_T),  # light well, west side
    ("H", 8.95, 14.45, WIDTH, EXT_T),  # light well, north side
    ("V", 16.60, 8.75, DEPTH, EXT_T),  # east, north of the light well
    ("H", 15.55, 0.0, WIDTH, EXT_T),  # north
]

# The part of the plan every floor shares: north offices, the service band
# (stair, closets, WCs) and the corridor's north side.
NORTH_AND_BAND = [
    ("V", 3.80, 11.15, 15.35, INT_T),  # N1 | N2
    ("V", 7.00, 11.15, 15.35, INT_T),  # N2 | N3
    ("V", 10.10, 11.15, 15.35, INT_T),  # N3 | N4
    ("V", 13.30, 8.95, 15.35, INT_T),  # N4 and closet | exit stair and passage
    ("H", 11.15, 0.40, 16.40, INT_T),  # offices | service band
    ("V", 2.55, 6.90, 11.15, INT_T),  # central stair and elevator, east side
    ("H", 9.10, 0.40, 2.55, INT_T),  # central stair | elevator
    ("V", 4.45, 8.95, 11.15, INT_T),  # closet block 1
    ("H", 8.95, 3.80, 4.45, INT_T),
    ("V", 3.80, 8.95, 11.15, INT_T),
    ("V", 5.50, 8.95, 11.15, INT_T),  # WC (men)
    ("V", 8.05, 8.95, 11.15, INT_T),
    ("H", 8.95, 5.50, 8.05, INT_T),
    ("V", 9.25, 8.95, 11.15, INT_T),  # closet block 2
    ("V", 10.30, 8.95, 11.15, INT_T),
    ("H", 8.95, 9.25, 10.30, INT_T),
    ("V", 11.45, 8.95, 11.15, INT_T),  # closet 3
    ("H", 8.95, 11.45, 13.30, INT_T),
    ("V", 14.65, 9.15, 11.15, INT_T),  # passage | east WC
    ("H", 6.90, 0.40, 14.45, INT_T),  # corridor, south side
]

TYPICAL_SOUTH = [
    ("V", 3.80, 0.40, 4.80, INT_T),  # S1 | S2
    ("V", 7.00, 0.40, 4.80, INT_T),  # S2 | S3
    ("V", 9.85, 0.40, 4.80, INT_T),  # S3 | S4
    ("V", 13.45, 0.40, 6.90, INT_T),  # S4 | fan room
    ("H", 4.80, 3.80, 13.45, INT_T),  # offices | door alcoves
    ("V", 5.95, 4.80, 6.90, INT_T),  # alcove B, west side
    ("V", 9.00, 4.80, 6.90, INT_T),  # alcove B, east side
    ("V", 11.40, 4.80, 6.90, INT_T),  # alcove C, west side
    ("V", 12.50, 4.80, 6.90, INT_T),  # alcove C, east side
]

GROUND_SOUTH = [
    ("V", 3.80, 0.40, 6.90, INT_T),  # classroom, west part | main part
    ("V", 13.45, 0.40, 6.90, INT_T),  # classroom | fan room
]

# ── Openings ───────────────────────────────────────────────────────────────
# (kind, name, axis, c, at, width). axis and c name the wall line the opening
# sits in and `at` is its centre along that line.
#   door    interior door, a framed gap up to DOOR_HEAD
#   entry   the way in, same construction as a door
#   exit    the fire exit at the foot of the exit stair
#   window  glazed. A ground robot and a drone both treat it as wall
#   portal  a window with no glazing, for drones

BAND_DOORS = [
    ("door", "D-N1", "H", 11.15, 3.15, DOOR_W),
    ("door", "D-N2", "H", 11.15, 4.98, DOOR_W),
    ("door", "D-N3", "H", 11.15, 8.65, DOOR_W),
    ("door", "D-N4", "H", 11.15, 10.85, DOOR_W),
    ("door", "D-SE", "H", 11.15, 14.00, DOOR_W),  # exit stair door
    ("door", "D-N1N2", "V", 3.80, 12.05, DOOR_W),  # connecting door
    ("door", "D-SC", "V", 2.55, 10.10, DOOR_W),  # central stair
    ("door", "D-WC1", "V", 5.50, 9.50, DOOR_W),
    ("door", "D-CL3", "V", 11.45, 9.50, DOOR_W),
    ("door", "D-WC2", "V", 14.65, 10.55, DOOR_W),
]

NORTH_WINDOWS = [
    ("window", f"W-N{i + 1}", "H", 15.55, x, WINDOW_W)
    for i, x in enumerate((2.15, 5.60, 8.60, 11.65, 14.90))
]

TYPICAL_OPENINGS = (
    BAND_DOORS
    + NORTH_WINDOWS
    + [
        ("door", "D-S1", "H", 6.90, 3.20, DOOR_W),
        ("door", "D-ALB", "H", 6.90, 7.50, 1.0),  # corridor into alcove B
        ("door", "D-ALC", "H", 6.90, 11.95, DOOR_W),  # corridor into alcove C
        ("door", "D-FAN", "H", 6.90, 13.98, DOOR_W),
        ("door", "D-S2", "H", 4.80, 6.47, DOOR_W),
        ("door", "D-S3", "H", 4.80, 8.47, DOOR_W),
        ("door", "D-S4", "H", 4.80, 11.95, DOOR_W),
        ("window", "W-S1", "H", 0.20, 1.75, WINDOW_W),
        ("portal", "W-S2", "H", 0.20, 4.95, WINDOW_W),
        ("window", "W-S3", "H", 0.20, 8.00, WINDOW_W),
        ("portal", "W-S4", "H", 0.20, 11.25, WINDOW_W),
        ("window", "W-S5", "H", 0.20, 14.60, WINDOW_W),
    ]
)

GROUND_OPENINGS = (
    BAND_DOORS
    + NORTH_WINDOWS
    + [
        ("door", "D-CLW", "H", 6.90, 3.20, DOOR_W),
        ("door", "D-CLS", "H", 6.90, 7.50, 1.6),
        ("door", "D-FAN", "H", 6.90, 13.98, DOOR_W),
        ("door", "D-CLWCLS", "V", 3.80, 4.65, DOOR_W),
        ("entry", "ENTRY", "H", 0.20, 8.45, 1.8),
        ("exit", "EXIT", "V", 16.60, 11.78, DOOR_W),
        ("window", "W-S1", "H", 0.20, 1.75, WINDOW_W),
        ("window", "W-S2", "H", 0.20, 4.95, WINDOW_W),
        ("window", "W-S4", "H", 0.20, 11.25, WINDOW_W),
        ("window", "W-S5", "H", 0.20, 14.60, WINDOW_W),
    ]
)

# ── Spaces ─────────────────────────────────────────────────────────────────
# (name, kind, [rectangles]). A rectangle is (x0, y0, x1, y1) on wall centre
# lines. The full ID is "F{floor}-{name}".
#   room, corridor   searched by drones, walked by ground robots
#   stair_exit       the protected stair
#   stair_central    the winding stair, inside the fire zone
#   shaft            closed, nobody enters

BAND_SPACES = [
    ("N1", "room", [(0.40, 11.15, 3.80, 15.35)]),
    ("N2", "room", [(3.80, 11.15, 7.00, 15.35)]),
    ("N3", "room", [(7.00, 11.15, 10.10, 15.35)]),
    ("N4", "room", [(10.10, 11.15, 13.30, 15.35)]),
    ("SE", "stair_exit", [(13.30, 11.15, 16.40, 15.35)]),
    ("SC", "stair_central", [(0.40, 9.10, 2.55, 11.15)]),
    ("EL", "shaft", [(0.40, 6.90, 2.55, 9.10)]),
    ("WC1", "room", [(5.50, 8.95, 8.05, 11.15)]),
    ("CL3", "room", [(11.45, 8.95, 13.30, 11.15)]),
    ("WC2", "room", [(14.65, 8.95, 16.40, 11.15)]),
]

CORRIDOR_BAND = [
    (2.55, 6.90, 14.45, 8.95),  # the corridor itself
    (2.55, 8.95, 3.80, 11.15),  # door alcoves on the north side
    (4.45, 8.95, 5.50, 11.15),
    (8.05, 8.95, 9.25, 11.15),
    (10.30, 8.95, 11.45, 11.15),
    (13.30, 8.95, 14.65, 11.15),  # passage to the exit stair
]

TYPICAL_SPACES = BAND_SPACES + [
    ("COR", "corridor", CORRIDOR_BAND + [
        (5.95, 4.80, 9.00, 6.90),  # alcove B
        (11.40, 4.80, 12.50, 6.90),  # alcove C
    ]),
    ("S1", "room", [(0.40, 0.40, 3.80, 6.90), (3.80, 4.80, 5.95, 6.90)]),
    ("S2", "room", [(3.80, 0.40, 7.00, 4.80)]),
    ("S3", "room", [(7.00, 0.40, 9.85, 4.80)]),
    ("S4", "room", [(9.85, 0.40, 13.45, 4.80)]),
    ("FAN", "room", [(13.45, 0.40, 16.40, 6.90)]),
]

GROUND_SPACES = BAND_SPACES + [
    ("COR", "corridor", CORRIDOR_BAND),
    ("CLW", "room", [(0.40, 0.40, 3.80, 6.90)]),
    ("CLS", "room", [(3.80, 0.40, 13.45, 6.90)]),
    ("FAN", "room", [(13.45, 0.40, 16.40, 6.90)]),
]

PLAN = {
    1: {"walls": EXTERIOR + NORTH_AND_BAND + GROUND_SOUTH,
        "openings": GROUND_OPENINGS, "spaces": GROUND_SPACES},
    2: {"walls": EXTERIOR + NORTH_AND_BAND + TYPICAL_SOUTH,
        "openings": TYPICAL_OPENINGS, "spaces": TYPICAL_SPACES},
    3: {"walls": EXTERIOR + NORTH_AND_BAND + TYPICAL_SOUTH,
        "openings": TYPICAL_OPENINGS, "spaces": TYPICAL_SPACES},
}

# ── Slab holes ─────────────────────────────────────────────────────────────
# Rectangles left out of a floor slab. The light well is open to the sky, so
# it is also left out of the roof.
LIGHT_WELL = (14.85, 7.10, WIDTH, 8.75)
EXIT_STAIR_VOID = (13.36, 12.35, 16.40, 15.35)
CENTRAL_STAIR_VOID = (0.46, 9.16, 2.49, 11.09)
ELEVATOR_VOID = (0.46, 6.96, 2.49, 9.04)
SLAB_HOLES = [LIGHT_WELL, EXIT_STAIR_VOID, CENTRAL_STAIR_VOID, ELEVATOR_VOID]
ROOF_HOLES = [LIGHT_WELL]

# ── Exit stair ─────────────────────────────────────────────────────────────
# A dog-leg in the corner core. Each storey has two flights of 8 risers. The
# lower flight (a) climbs north along the east wall to a half landing against
# the north wall. The upper flight (b) climbs back south along the west wall
# to the next floor's landing, which is the slab south of EXIT_STAIR_VOID.
EXIT_STAIR = {
    "core": (13.36, 11.21, 16.40, 15.35),  # clear inside faces
    "risers_per_flight": 8,
    "rise": STOREY / 16,  # 0.1875
    "tread": 0.28,
    "width": 1.10,
    "flight_y0": 12.35,  # south end of both flights
    "flight_y1": 14.31,  # north end, 7 treads of 0.28
    "landing_thickness": 0.15,
    "storeys": (1, 2),  # F1 to F2, F2 to F3
}

# ── Central winding stair ──────────────────────────────────────────────────
# One turn per storey around a post. It sits in the fire zone and no robot
# uses it, so it is a coarse stand-in.
CENTRAL_STAIR = {
    "centre": (1.475, 10.125),
    "radius": 0.95,
    "treads_per_turn": 16,
    "storeys": (1, 2),
}

# ── Site ───────────────────────────────────────────────────────────────────
STAGING = (5.45, -7.0, 11.45, -3.0)  # pad south of the entry
SECTOR = 3.0  # edge of a search sector
