"""sar_spot: one ground robot's body in Webots.

A Spot with three sensors added: a Velodyne VLP-16 lidar on its back, an
Orbbec Astra depth camera at the front, and a thermal camera next to it.
The agent's brain in the container decides where the robot goes and sends
it a list of waypoints. This controller walks the robot there and reports
where it really is. From then on the robot's pose in the mission is the one
measured here, not a computed one.

Walking. On the ground outside and on the floors the robot walks under
Webots physics: nothing holds the body up or moves it but its own legs. The
controller keeps a reference pose that moves along the route, picks where
each foot lands and solves the leg joints so the standing feet carry the
body to the reference. The reference is pulled back towards where the body
really is, so a slip is absorbed and not fought. If the robot falls over,
the controller says so, stands it back up where it fell and counts the
fall.

The exit stair. The robot climbs a flight facing up it and comes down
backwards, a tread a cycle, on its own legs. The core is tight for a body a
metre long: the half landing is 1.04 m deep and the hall at each floor
1.14 m. So between the flights it stands on set poses and turns a quarter
at a time, with its feet drawn in. SPOT_CARRY_STAIR=1 carries the body
through the core instead, with the legs stepping on the treads without
bearing it, and the report says when the body is carried.

The robot's position comes from the simulator, not from a map it built.

Sensing. On a floor the robot may only move to a pose where the lidar
shows nothing inside its outline, and it slides away from a wall that is
too close to a flank. The depth camera stops it for anything low in front
that the lidar looks over. On the exit stair both checks are off, because
the risers look like obstacles, and the robot keeps to the flight's centre
line. The thermal camera reports the people and the fire it sees.

Webots has no thermal sensor. The thermal camera here is a camera that
reports tagged objects in view, and victims and fire carry the tag.

Arguments: the agent id (g1 or g2), then optionally "demo" to walk a fixed
route with no container running.

Environment:
    WEBOTS_ROSBRIDGE_URL   default ws://localhost:9090
    SAR_SPOT_TRUTH         another building truth file, for a test world
    SAR_SPOT_SHOTS         a directory. If set, the first robot saves a
                           screenshot there every SAR_SPOT_SHOT_EVERY
                           seconds (default 2)
"""

import json
import math
import os
import sys
import threading
import time

from controller import Supervisor

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, "..", "..")
sys.path.insert(0, os.path.join(SIM, "nodes"))

try:
    import websocket  # websocket-client
except ImportError:  # pragma: no cover
    websocket = None

URL = os.environ.get("WEBOTS_ROSBRIDGE_URL", "ws://localhost:9090")
SHOTS = os.environ.get("SAR_SPOT_SHOTS")
SHOT_EVERY = float(os.environ.get("SAR_SPOT_SHOT_EVERY", "2"))
# This body, among any others that report under the same robot's id: two
# Webots windows open on the stage each walk a robot of their own.
BODY_ID = os.urandom(4).hex()
DEBUG = int(os.environ.get("SAR_SPOT_DEBUG", "0"))      # print the pose every this many steps

def _T(key, default):
    """A tuning number, which SPOT_<key> in the environment overrides."""
    return float(os.environ.get("SPOT_" + key, default))


# ── The leg, from the Spot model ───────────────────────────────────────────
# Body frame: x forward, y left, z up. Each leg hangs from a roll joint
# (shoulder abduction), then a pitch joint (shoulder rotation), then the
# elbow. The numbers are the joint anchors in the leg model.
HIP_X = {"front": 0.3635, "rear": -0.3084}
HIP_Y = 0.0528            # roll axis, out from the centre line
HIP_Z = 0.0118
LEG_OUT = 0.113           # the leg's plane, out from the roll axis
UPPER = (-0.1823, 0.3197)  # elbow from the pitch joint at rest: (forward, down)
FORE = (0.2250, 0.2713)   # foot from the elbow at rest
L1, L2 = math.hypot(*UPPER), math.hypot(*FORE)
A1, A2 = math.atan2(*UPPER), math.atan2(*FORE)
FOOT_R = 0.035
LIMITS = {"abduction": (-0.6, 0.5), "rotation": (-1.7, 1.7), "elbow": (-0.45, 1.6)}

LEGS = [("front left", "front", 1), ("front right", "front", -1),
        ("rear left", "rear", 1), ("rear right", "rear", -1)]

STAND = _T("STAND", 0.4701)       # body origin above the feet
STANCE_Y = _T("STANCE_Y", 0.204)  # foot, out from the centre line
STANCE_X = _T("STANCE_X", -0.0068)  # foot, ahead of its hip
LIFT = _T("LIFT", 0.05)         # foot clearance on a floor, step gait
STAIR_LIFT = _T("STAIR_LIFT", 0.0656)   # foot clearance over a stair nosing
ACCEL = _T("ACCEL", 0.5648)        # m/s2, how fast the walking speed may change
PLACE_V = _T("PLACE_V", 0.012)   # seconds: a foot lands this far out per m/s the body is off its speed
BAL_ROLL = _T("BAL_ROLL", 0.2547)  # leg length change per radian of roll, per metre from the centre line
BAL_PITCH = _T("BAL_PITCH", 0.1401)
BAL_RATE = _T("BAL_RATE", 0.0773)  # the same per radian a second
BAL_MAX = 0.05                  # metres, the most the balance may change a leg
SWAY_SPEED = _T("SWAY_SPEED", 0.25)   # m/s, the fastest the body sways
SWAY_AHEAD = _T("SWAY_AHEAD", 0.12)   # of a cycle: sway for the feet that will stand then

# Gaits. A phase gait runs every leg off one clock: a leg stands for the
# first `duty` of its cycle and swings for the rest, and `offsets` says how
# far into the cycle each leg is. In the trot the diagonal pairs swing
# together. In the walk one foot swings at a time and the body sways over
# the other three. The stair gait is the walk, slowed down.
#   period  seconds for one cycle
#   duty    the part of the cycle a foot is on the ground
#   sway    how far the body moves towards the middle of the standing feet
#   top     the fastest the gait can carry the body, m/s
_TROT = {"front left": 0.0, "rear right": 0.0, "front right": 0.5, "rear left": 0.5}
_WALK = {"rear left": 0.0, "front left": 0.25, "rear right": 0.5, "front right": 0.75}
_STEP = ["trail left", "haul", "lead left", "trail right", "haul", "lead right"]
GAITS = {
    "trot": {"period": _T("TROT_PERIOD", 0.5017), "duty": _T("TROT_DUTY", 0.5563), "offsets": _TROT,
             "sway": _T("TROT_SWAY", 0.0), "top": _T("TROT_TOP", 1.3), "slow_stride": _T("TROT_STRIDE", 0.5), "slow": _T("TROT_SLOW", 1.0), "turn_reach": _T("TROT_TURN_REACH", 0.4), "lift": _T("TROT_LIFT", 0.0755),
             "stance_x": _T("TROT_STANCE_X", -0.0471), "stance_y": _T("TROT_STANCE_Y", 0.2324),
             "bal": (_T("TROT_BAL_ROLL", 0.0152), _T("TROT_BAL_PITCH", 0.0), _T("TROT_BAL_RATE", 0.111)),
             "follow": _T("TROT_FOLLOW", 0.0727), "accel": _T("TROT_ACCEL", 0.7755),
             "turn": _T("TROT_TURN", 0.5276), "place_v": _T("TROT_PLACE_V", 0.002)},
    "walk": {"period": _T("WALK_PERIOD", 1.2), "duty": _T("WALK_DUTY", 0.8), "offsets": _WALK,
             "sway": _T("WALK_SWAY", 0.6), "top": _T("WALK_TOP", 0.2), "lift": _T("WALK_LIFT", 0.06)},
    "stair": {"period": _T("STAIR_PERIOD", 2.4), "duty": _T("STAIR_DUTY", 0.8), "offsets": _WALK,
              "sway": _T("STAIR_SWAY", 0.6), "top": _T("STAIR_TOP", 0.12), "lift": _T("STAIR_LIFT", 0.0656)},
    # The stair walk: the walk with every foot kept to the treads, one
    # tread a cycle, and the body moving all the while at the speed that
    # keeps it over them. Going down has its own timing: a foot stepping
    # down a riser has further to go.
    "climb": {"period": _T("CLIMB_PERIOD", 0.9919), "duty": _T("CLIMB_DUTY", 0.6821), "offsets": _WALK,
              "sway": _T("CLIMB_SWAY", 0.5557), "top": _T("CLIMB_TOP", 0.4975), "lift": _T("CLIMB_LIFT", 0.0671),
              "sway_speed": _T("CLIMB_SWAY_SPEED", 0.245), "sway_ahead": _T("CLIMB_SWAY_AHEAD", 0.2313),
              "pace": _T("CLIMB_PACE", 3.0092), "treads": True},
    "climb down": {"period": _T("DESCEND_PERIOD", 2.0), "duty": _T("DESCEND_DUTY", 0.7889), "offsets": _WALK,
                   "sway": _T("DESCEND_SWAY", 0.5672), "top": _T("DESCEND_TOP", 0.3199),
                   "lift": _T("DESCEND_LIFT", 0.0629), "treads": True,
                   "sway_speed": _T("DESCEND_SWAY_SPEED", 0.2938), "sway_ahead": _T("DESCEND_SWAY_AHEAD", 0.1122),
                   "pace": _T("DESCEND_PACE", 3.1476),
                   "stance_x": _T("DESCEND_STANCE_X", STANCE_X), "stance_y": _T("DESCEND_STANCE_Y", STANCE_Y)},
    # The stair trot: the same with the diagonal pairs stepping together,
    # which is twice the walk's speed for the same swing.
    "run": {"period": _T("RUN_PERIOD", 0.6), "duty": _T("RUN_DUTY", 0.6), "offsets": _TROT,
            "sway": _T("RUN_SWAY", 0.0), "top": _T("RUN_TOP", 0.45), "lift": _T("RUN_LIFT", 0.0656),
            "speed": _T("RUN_SPEED", 0.3), "pace": _T("RUN_PACE", 1.0), "ease": _T("RUN_EASE", 0.6),
            "bal": (_T("RUN_BAL_ROLL", BAL_ROLL), _T("RUN_BAL_PITCH", BAL_PITCH), _T("RUN_BAL_RATE", BAL_RATE)),
            "stance_y": _T("RUN_STANCE_Y", STANCE_Y), "stance_x": _T("RUN_STANCE_X", STANCE_X), "reach": _T("RUN_REACH", 0.14), "treads": True},
    "run down": {"period": _T("RUNDOWN_PERIOD", 0.6), "duty": _T("RUNDOWN_DUTY", 0.6), "offsets": _TROT,
                 "sway": _T("RUNDOWN_SWAY", 0.0), "top": _T("RUNDOWN_TOP", 0.45),
                 "lift": _T("RUNDOWN_LIFT", 0.0656), "treads": True,
                 "speed": _T("RUNDOWN_SPEED", 0.3), "pace": _T("RUNDOWN_PACE", 1.0), "ease": _T("RUNDOWN_EASE", 0.6),
                 "bal": (_T("RUNDOWN_BAL_ROLL", BAL_ROLL), _T("RUNDOWN_BAL_PITCH", BAL_PITCH),
                         _T("RUNDOWN_BAL_RATE", BAL_RATE)),
                 "stance_y": _T("RUNDOWN_STANCE_Y", STANCE_Y), "stance_x": _T("RUNDOWN_STANCE_X", STANCE_X), "reach": _T("RUNDOWN_REACH", 0.14)},
    # One riser at a time, one side at a time: the trailing foot of a side
    # steps up to its leading foot, the body is hauled half a stride with
    # all four feet down, and the leading foot steps on. Then the other
    # side does the same. The haul comes between the two steps so that the
    # leading foot's next tread is within its reach: going down, a rear leg
    # cannot reach a whole tread back and down from under its hip. The body
    # never moves while a foot is in the air.
    "step": {"groups": _STEP,
             "swing": _T("STEP_SWING", 0.3319), "rest": _T("STEP_REST", 0.0525),
             "lean": _T("STEP_LEAN", 1.0),
             "top": _T("STEP_TOP", 0.3102), "stride": _T("STEP_STRIDE", 0.28),
             "body": _T("STEP_BODY_X", 0.0),
             # 1 to haul the body while it leans for the next step, as one
             # movement. Going up only: going down it leaves the first step
             # off a landing too little margin.
             "flow": _T("STEP_FLOW", 1.0)},
    # The same going down, backwards. The weight sits differently on the
    # legs, so the timing and the lean are its own.
    "step down": {"groups": _STEP,
                  "swing": _T("DOWN_SWING", 0.5), "rest": _T("DOWN_REST", 0.12),
                  "lean": _T("DOWN_LEAN", 0.85),
                  "top": _T("DOWN_TOP", 0.25), "stride": _T("STEP_STRIDE", 0.28),
                  "body": _T("DOWN_BODY_X", 0.0)},
}
TURN = _T("TURN", 0.5691)          # rad/s, the fastest the body turns
POSE_NEAR = _T("POSE_NEAR", 0.04)    # metres from a pose's point that count as on it
POSE_TURN = _T("POSE_TURN", 0.06)    # radians from its heading that count as facing it
POSE_EDGE = _T("POSE_EDGE", 0.07)    # metres a foot on a set pose keeps from the end of a flight
POSE_TUCK = _T("POSE_TUCK", 0.10)    # metres the feet are drawn in towards the middle on a set pose
POSE_RATE = _T("POSE_RATE", 0.5)    # rad/s, turning on the spot
POSE_RUN = _T("POSE_RUN", 0.0)      # m/s, the floor gait's speed along a leg between two poses. 0: the precise gait all the way
POSE_RUN_NEAR = _T("POSE_RUN_NEAR", 0.35)   # metres short of the pose at which the precise gait takes over
POSE_RUN_BACK = _T("POSE_RUN_BACK", 0.0)    # 1 to take such a leg at the floor gait backwards as well
POSE_HOLD = _T("POSE_HOLD", 0.0)    # 1 to keep its heading while it steps sideways to a pose
POSE_SWING = _T("POSE_SWING", 0.2)  # radians from a pose's heading at which a robot that turns first steps onto its point
REACH = _T("REACH", 0.66)             # metres, hip to foot: no step is taken to further than this
CROUCH = _T("CROUCH", 0.14)           # metres, the most the body lowers to bring a step in reach
CROUCH_SPEED = _T("CROUCH_SPEED", 0.15)
HALT_LIMIT = _T("HALT_LIMIT", 0.6)    # seconds of standing still that count as stood, square or not
SLOPE_BODY = _T("SLOPE_BODY", 0.0)    # how far the stair walk's body follows the slope, not its feet: 0 to 1
CENTRE = _T("CENTRE", 0.5)            # per second, how hard the stair walk steers back to the middle
PACE = _T("PACE", 3.0)                # how hard the stair walk's body chases its feet
STAIR_NEAR = _T("STAIR_NEAR", 0.6)    # metres from a flight at which the stair gait takes over
LEVEL_REACH = 0.6                     # metres above or below a flight's ends at which the robot is still at its height
SIDE_STEP = _T("SIDE_STEP", 0.08)     # metres a foot moves sideways in one step on a stair
TUCK_HALT = _T("TUCK_HALT", 1.0)        # 0 for the feet to go out to their walking places before a stair gait starts
REVERSE_WAIT = _T("REVERSE_WAIT", 1.5)   # seconds stood still before setting off the other way
# A foot's swing between two heights, as parts of the swing: when it is
# travelling across, when it has finished rising, and when it starts down.
SWING_GO = (_T("SWING_GO0", 0.35), _T("SWING_GO1", 0.75))
SWING_UP = _T("SWING_UP", 0.35)
SWING_DOWN = _T("SWING_DOWN", 0.75)
LEAN_EASE = _T("LEAN_EASE", 0.05)     # metres from its mark at which a lean starts to slow
LEAN_ACCEL = _T("LEAN_ACCEL", 2.0)    # m/s2, how fast a lean picks up
LEAN_MAX = _T("LEAN_MAX", 0.14)       # metres, the furthest the body leans over its feet
LEAN_SPEED = _T("LEAN_SPEED", 0.35)   # m/s. A fast lean throws the body over.
FLOOR_GAIT = os.environ.get("SPOT_FLOOR_GAIT", "trot")
STAIR_GAIT = os.environ.get("SPOT_STAIR_GAIT", "climb")
POSE_GAIT = os.environ.get("SPOT_POSE_GAIT", "walk")
NOSENSE = int(os.environ.get("SAR_SPOT_NOSENSE", "0"))   # 1 to leave the sensors off, for gait trials
TIME_LIMIT = float(os.environ.get("SAR_SPOT_TIME", "0"))  # demo: stop and print the score after this long
SOFT = _T("SOFT", 0.0)          # 1 to solve a swinging leg against the real body
SETTLE = _T("SETTLE", 0.0761)     # seconds a landed foot takes to bear its full share
CARRY_STAIR = _T("CARRY_STAIR", 0.0)  # 1 to carry the body through the exit stair's core

# ── The body's outline, for the lidar check ────────────────────────────────
NOSE, TAIL, FLANK = 0.60, 0.46, 0.28
MARGIN = 0.04
SIDE_CLEAR = 0.14         # slide away from a wall nearer a flank than this
SELF_RANGE = 0.70         # lidar returns nearer than this are the robot itself
LOAD_RANGE = 1.15         # the same, with a person on its back
BAND = (-0.40, 0.45)      # heights kept, around the lidar's own height
DEPTH_HALF = 0.20         # and this near the line of the route
DEPTH_STOP = 0.95         # the depth camera stops it for anything this near
SENSOR_PERIOD = 12        # control steps between sensor reads
BRAKE = _T("BRAKE", 0.3)                 # m/s2, how gently a floor gait slows towards a flight
LEAD = _T("LEAD", 0.0754)                   # seconds a floor gait's joint targets are sent ahead
STAIR_LEAD = _T("STAIR_LEAD", 0.044)       # the same going up a stair
DOWN_LEAD = _T("DOWN_LEAD", 0.0058)         # and coming down one
FOLLOW = _T("FOLLOW", 0.1265)           # seconds for the reference to close on the real pose
LOST = 0.30               # metres apart at which the reference starts over
LOOK_AHEAD = _T("LOOK_AHEAD", 0.6)   # metres along the route to the point it heads for
LOOK_BACK = _T("LOOK_BACK", 0.45)    # metres back along it to the point its hips keep over
TURN_SLOW = _T("TURN_SLOW", 0.25)    # the part of its speed a floor gait keeps while it faces across its way
TURN_FIRST = _T("TURN_FIRST", 0.6)   # radians off its way beyond which a floor gait turns before it walks
TURN_DONE = _T("TURN_DONE", 0.25)    # and how near its way it has to be to walk on

LIDAR_AT = (0.027, 0.0, 0.20)     # in the body frame
CAMERA_AT = (0.356, 0.0, 0.15)


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def leg_angles(side, fx, fy, fz):
    """Joint angles (abduction, rotation, elbow) that put the foot centre at
    (fx, fy, fz), given in the body frame relative to this leg's roll axis.
    `side` is 1 for a left leg and -1 for a right one."""
    # The leg model's own frame has x to the robot's right, so a left leg's
    # plane sits at -LEG_OUT in it.
    right, down = -fy, -fz
    x0 = -side * LEG_OUT
    d2 = right * right + down * down - x0 * x0
    plane_down = math.sqrt(d2) if d2 > 1e-6 else 1e-3
    q0 = math.atan2(-down, right) - math.atan2(-plane_down, x0)
    r = clamp(math.hypot(fx, plane_down), abs(L1 - L2) + 0.02, L1 + L2 - 0.005)
    bend = math.acos(clamp((r * r - L1 * L1 - L2 * L2) / (2 * L1 * L2), -1.0, 1.0))
    upper = math.atan2(fx, plane_down) - math.atan2(L2 * math.sin(bend), L1 + L2 * math.cos(bend))
    return (clamp(wrap(q0), *LIMITS["abduction"]),
            clamp(upper - A1, *LIMITS["rotation"]),
            clamp(bend - (A2 - A1), *LIMITS["elbow"]))


def swing_point(s, a, b, lift=None):
    """Where a swinging foot is, a fraction s of the way from a to b.

    On a floor it is a plain arc. Between two heights it clears the step:
    stepping up, it is above the higher tread's nosing before it reaches
    it, and stepping down, it is out past the nosing before it drops."""
    dz = b[2] - a[2]
    if abs(dz) < 0.02:
        go = s * s * (3 - 2 * s)
        return [a[0] + (b[0] - a[0]) * go, a[1] + (b[1] - a[1]) * go,
                a[2] + (LIFT if lift is None else lift) * math.sin(math.pi * s)]
    top = max(a[2], b[2]) + (STAIR_LIFT if lift is None else lift)

    def ease(lo, hi):
        k = clamp((s - lo) / (hi - lo), 0.0, 1.0)
        return k * k * (3 - 2 * k)

    # The foot rises, crosses and comes down in one rounded movement, the
    # three overlapping. It is at its full height before it reaches the
    # nosing, which is half way across, and starts down only once past it.
    go = ease(SWING_GO[0], SWING_GO[1])
    z = a[2] + (top - a[2]) * ease(0.0, SWING_UP) + (b[2] - top) * ease(SWING_DOWN, 1.0)
    return [a[0] + (b[0] - a[0]) * go, a[1] + (b[1] - a[1]) * go, z]


class Terrain:
    """The height of the walking surface, from the building's truth file:
    the floors, the exit stair's treads and its half landings."""

    def __init__(self, truth):
        self.floors = sorted(truth["floor_z"].values())
        self.flights = truth["exit_stair"]
        xs = [v for s in self.flights for v in (s["rect"][0], s["rect"][2])]
        y0 = min(s["rect"][1] for s in self.flights)
        y1 = max(s["rect"][3] for s in self.flights)
        self.half_landing = (min(xs), y1, max(xs), y1 + 1.2)
        self.zone = (min(xs) - 0.1, y0 - 1.25, max(xs) + 0.1, y1 + 1.2)
        self.level = None     # the height of the ground the robot is on, once it knows

    def on_stair(self, x, y):
        z = self.zone
        return z[0] <= x <= z[2] and z[1] <= y <= z[3]

    def _here(self):
        """The flights at the robot's own height. One a storey up passes
        over the ground it stands on, and is not a flight it is on or near:
        under the upper flight of the first storey the ground floor is flat."""
        if self.level is None:
            return self.flights
        return [s for s in self.flights if s["z0"] - LEVEL_REACH <= self.level <= s["z1"] + LEVEL_REACH]

    def on_flight(self, x, y, margin=0.2):
        """True on a flight of the stair itself, not its landings."""
        return any(s["rect"][0] <= x <= s["rect"][2] and s["rect"][1] - margin <= y <= s["rect"][3] + margin
                   for s in self._here())

    def _flight(self, x, y):
        for s in self._here():
            r = s["rect"]
            if r[0] <= x <= r[2] and r[1] <= y <= r[3]:
                yield s

    def ground(self, x, y, near):
        """The surface height at (x, y) nearest the height `near`."""
        found = []
        for s in self._flight(x, y):
            r = s["rect"]
            along = (y - r[1]) if s["climbs"] == "north" else (r[3] - y)
            found.append(s["z0"] + (min(6, int(along / s["tread"])) + 1) * s["rise"])
        if not found:
            h = self.half_landing
            if h[0] <= x <= h[2] and h[1] <= y <= h[3]:
                found = [s["z1"] for s in self.flights if s["id"].endswith("-a")]
            else:
                found = self.floors
        return min(found, key=lambda z: abs(z - near))

    def flight_near(self, x, y, near):
        """The flight a body at (x, y, near) is on or lined up with."""
        for s in self.flights:
            r = s["rect"]
            if (r[0] - 0.1 <= x <= r[2] + 0.1 and r[1] - 1.3 <= y <= r[3] + 1.3
                    and s["z0"] - 0.6 <= near <= s["z1"] + 0.6):
                return s
        return None

    # The treads are counted on past both ends of a flight, onto the
    # floors, where a foot has no tread to keep to. Out there the places
    # are FLAT_SLOT apart, half the distance between the hips of a level
    # body, and the first is FLAT_EDGE clear of the riser or the nosing.
    FLAT_SLOT, FLAT_EDGE = 0.335, 0.16

    @staticmethod
    def slot_of(s, y):
        """Which tread of flight s the point is over, or which place on
        the floor before or after it."""
        r = s["rect"]
        along = (y - r[1]) if s["climbs"] == "north" else (r[3] - y)
        n = round((r[3] - r[1]) / s["tread"])
        w, e = Terrain.FLAT_SLOT, Terrain.FLAT_EDGE
        if along < 0:
            return -1 - max(0, math.floor((-along - e + w / 2) / w))
        if along >= n * s["tread"]:
            return n + max(0, math.floor((along - n * s["tread"] - e + w / 2) / w))
        return math.floor(along / s["tread"])

    @staticmethod
    def slot(s, x, k):
        """The middle of tread k of flight s, at x."""
        r = s["rect"]
        n = round((r[3] - r[1]) / s["tread"])
        w, e = Terrain.FLAT_SLOT, Terrain.FLAT_EDGE
        if k < 0:
            along, z = -e - (-k - 1) * w, s["z0"]
        elif k >= n:
            along, z = n * s["tread"] + e + (k - n) * w, s["z1"]
        else:
            along, z = (k + 0.5) * s["tread"], s["z0"] + (k + 1) * s["rise"]
        return [x, r[1] + along if s["climbs"] == "north" else r[3] - along, z]

    @staticmethod
    def slope(s, y):
        """The height of the line through the middles of the treads of
        flight s at y, level with the floors beyond its ends."""
        r = s["rect"]
        along = (y - r[1]) if s["climbs"] == "north" else (r[3] - y)
        return clamp(s["z0"] + (along / s["tread"] + 0.5) * s["rise"], s["z0"], s["z1"])

    def foothold(self, x, y, near, edge=None):
        """Where a foot aimed at (x, y) should land: on a stair, the middle
        of the tread. `edge` is how far a foot on a floor keeps from the
        end of a flight, FLAT_EDGE if not given."""
        for s in self._flight(x, y):
            r = s["rect"]
            north = s["climbs"] == "north"
            along = (y - r[1]) if north else (r[3] - y)
            along = (min(6, int(along / s["tread"])) + 0.5) * s["tread"]
            y = r[1] + along if north else r[3] - along
            break
        z = self.ground(x, y, near)
        for s in self.flights:
            # On a floor, keep clear of the riser at the foot of a flight
            # and of the nosing at its head: a foot there is half on.
            r = s["rect"]
            if not r[0] - 0.1 <= x <= r[2] + 0.1:
                continue
            north = s["climbs"] == "north"
            along = (y - r[1]) if north else (r[3] - y)
            top = r[3] - r[1]
            e = Terrain.FLAT_EDGE if edge is None else edge
            if -e < along < 0 and abs(z - s["z0"]) < 0.05:
                along = -e
            elif top <= along < top + e and abs(z - s["z1"]) < 0.05:
                along = top + e
            else:
                continue
            y = r[1] + along if north else r[3] - along
        return [x, y, z]


class Link:
    """The rosbridge connection: the scene in, this robot's pose out."""

    def __init__(self, me):
        self.me = me
        self.scene = None
        self.ws = None
        self._lock = threading.Lock()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while True:
            try:
                ws = websocket.create_connection(URL, timeout=5)
                ws.send(json.dumps({"op": "subscribe", "topic": "/sar/world",
                                    "type": "std_msgs/msg/String",
                                    "throttle_rate": 100, "queue_length": 1}))
                ws.send(json.dumps({"op": "advertise", "topic": "/sar/body",
                                    "type": "std_msgs/msg/String"}))
                self.ws = ws
                print(f"sar_spot {self.me}: connected to {URL}", flush=True)
                while True:
                    msg = json.loads(ws.recv())
                    if msg.get("op") == "publish":
                        self.scene = json.loads(msg["msg"]["data"])
            except Exception as e:  # rosbridge not up yet, or it went away
                if self.ws is not None:
                    print(f"sar_spot {self.me}: lost rosbridge ({e}), retrying", flush=True)
                self.ws, self.scene = None, None
                time.sleep(2.0)

    def mine(self):
        s = self.scene
        if s is None:
            return None
        return next((a for a in s.get("agents", []) if a["id"] == self.me), None)

    def send(self, body):
        ws = self.ws
        if ws is None:
            return
        try:
            with self._lock:
                ws.send(json.dumps({"op": "publish", "topic": "/sar/body",
                                    "msg": {"data": json.dumps(body)}}))
        except Exception:
            pass


class Spot:
    def __init__(self, sup, me):
        self.sup, self.me = sup, me
        self.step_ms = int(sup.getBasicTimeStep())
        self.dt = self.step_ms / 1000.0
        self.node = sup.getSelf()
        with open(os.environ.get("SAR_SPOT_TRUTH") or os.path.join(SIM, "worlds", "plaza_truth.json")) as f:
            self.terrain = Terrain(json.load(f))
        self.motors = {}
        for name, _, _ in LEGS:
            self.motors[name] = [sup.getDevice(f"{name} shoulder abduction motor"),
                                 sup.getDevice(f"{name} shoulder rotation motor"),
                                 sup.getDevice(f"{name} elbow motor")]
        period = self.step_ms * SENSOR_PERIOD
        self.lidar = self.depth = self.thermal = None
        if not NOSENSE:
            self.lidar = sup.getDevice("lidar")
            self.lidar.enable(period)
            self.lidar.enablePointCloud()
            self.depth = sup.getDevice("rgbd depth")
            self.depth.enable(period)
            self.thermal = sup.getDevice("thermal")
            self.thermal.enable(period)
            self.thermal.recognitionEnable(period)
        # Pose: x, y, the surface height under the body, yaw and pitch.
        p = self.node.getPosition()
        self.x, self.y, self.gz = p[0], p[1], 0.0
        self.yaw, self.pitch = math.pi / 2, 0.0
        self.vx = self.vy = self.w = 0.0
        # The measured pose, and the rotation that takes the body to the world.
        self.mx, self.my, self.mz, self.myaw = self.x, self.y, STAND, self.yaw
        self.rot = (1, 0, 0, 0, 1, 0, 0, 0, 1)
        self.falls = 0
        self.hold = self.wait = 0.0           # seconds held in place, then standing
        self.feet = {}
        self.gait = GAITS[FLOOR_GAIT]
        self._plant_all()
        self.clock, self.turn = 0.0, 0          # gait clock, whose turn it is
        self.cmd_dist = 0.0                     # metres the reference was told to go
        self.phase, self.rest = "idle", 0.0     # idle, lean, swing, rest or haul
        self.haul = 0.0                         # metres of haul left
        self.err = 0.0                          # heading error to the next waypoint
        self.turning = False                    # turning on the spot to face its way before it walks
        self.group = ()                         # the feet whose turn it is
        self.lean, self.lean_to = [0.0, 0.0], (0.0, 0.0)
        self.path, self.count, self.seq, self.done = [], [], -1, 0
        self.whole, self.whole_count = [], []     # the route as planned, past any point it must wait at
        self.carrying = False
        self.obstacles = []                     # lidar returns near the robot
        self.depth_block = False
        self.seen = []                          # what the thermal camera reports
        self.blocked_for = 0.0
        self.blocked = False
        self.carried = False
        self.body_x = 0.0             # the body carried this far ahead of the middle of its feet
        self.square, self.squaring = 0, False  # steps left of standing square before the stair gait
        self.halting, self.halted = False, 0.0  # stopping to hand over to the stair gait, and for how long
        self.hauling, self.gain, self.lean_v = False, 0.0, 0.0   # the body moving on in the stair gait
        self.pace = 0.0                        # m/s, the body's speed in the stair walk
        self.drop = self.drop_to = 0.0         # metres the body is crouched, and is going to
        self._n = 0
        self.reverse, self.offsets = False, GAITS["trot"]["offsets"]
        self.side = None               # how far to one side of a flight, smoothed
        self.stood = True              # standing still, so the legs may change the order they step in
        self.mvx = self.mvy = 0.0               # measured velocity, smoothed
        self.roll = self.tilt = 0.0             # measured roll, and pitch off the reference
        self.roll_rate = self.tilt_rate = 0.0
        self.score = {"n": 0, "roll2": 0.0, "tilt2": 0.0, "roll_max": 0.0, "tilt_max": 0.0,
                      "dist": 0.0, "steps": 0, "step_len": 0.0, "bob2": 0.0, "t0": None, "t1": None}

    # ---- frames ----
    def _axes(self):
        cy, sy, cp, sp = math.cos(self.yaw), math.sin(self.yaw), math.cos(self.pitch), math.sin(self.pitch)
        return (cy * cp, sy * cp, sp), (-sy, cy, 0.0), (-cy * sp, -sy * sp, cp)

    def origin(self):
        """Where the reference puts the body: on the route, plus the lean."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        lx = self.lean[0] + self.body_x
        return (self.x + c * lx - s * self.lean[1],
                self.y + s * lx + c * self.lean[1], self.gz + STAND - self.drop)

    def to_body(self, p):
        ex, ey, ez = self._axes()
        o = self.origin()
        d = (p[0] - o[0], p[1] - o[1], p[2] - o[2])
        return tuple(a[0] * d[0] + a[1] * d[1] + a[2] * d[2] for a in (ex, ey, ez))

    def _measure(self):
        p, r = self.node.getPosition(), self.node.getOrientation()
        self.mx, self.my, self.mz = p
        self.rot = tuple(r)
        self.myaw = math.atan2(r[3], r[0])
        v = self.node.getVelocity()
        k = min(1.0, self.dt / 0.06)
        self.mvx += (v[0] - self.mvx) * k
        self.mvy += (v[1] - self.mvy) * k
        roll = math.asin(clamp(r[7], -1.0, 1.0))
        tilt = math.asin(clamp(r[6], -1.0, 1.0)) - self.pitch
        self.roll_rate += ((roll - self.roll) / self.dt - self.roll_rate) * k
        self.tilt_rate += ((tilt - self.tilt) / self.dt - self.tilt_rate) * k
        self.roll, self.tilt = roll, tilt

    def seen_at(self, b):
        """A point given in the real body's frame, in the world."""
        r = self.rot
        return (self.mx + r[0] * b[0] + r[1] * b[1] + r[2] * b[2],
                self.my + r[3] * b[0] + r[4] * b[1] + r[5] * b[2],
                self.mz + r[6] * b[0] + r[7] * b[1] + r[8] * b[2])

    # ---- feet ----
    def _foothold(self, x, y):
        """Where a foot aimed at (x, y) lands. On a set pose it may stand
        nearer the end of a flight: the half landing has no room for the
        clearance the stair gaits keep."""
        return self.terrain.foothold(x, y, self.gz, POSE_EDGE if self._facing() is not None else None)

    def _nominal(self, part, side, x, y, yaw):
        """The floor point under a leg for a body at (x, y, yaw)."""
        sx = self.gait.get("stance_x", STANCE_X)
        if "speed" in self.gait:
            # The stair trot brings the body uphill over its front legs as
            # it tilts onto the flight, and not before: at the foot of it
            # the front feet have to lead the chest onto the treads.
            sx = STANCE_X + (sx - STANCE_X) * clamp(abs(self.pitch) / 0.5, 0.0, 1.0)
        fx = HIP_X[part] * math.cos(self.pitch) + sx
        if self._facing() is not None or (TUCK_HALT and (getattr(self, "halt_up", False) or getattr(self, "tucked", False))):
            # Feet drawn in under the body, to turn in less room. They stay
            # so while it stands to hand over to the gait that climbs: it
            # stood square on the pose, and feet sent out to their walking
            # places at the foot of a flight land on either side of the
            # first riser by turns and never come square. Not going down:
            # there the rear feet have to be out near the top step. And
            # they stay so in the stair gait until it sets off: held at
            # the foot of a flight that is not yet its own, it stands as
            # it is, and does not step its feet up the treads under a body
            # that is going nowhere.
            fx -= math.copysign(POSE_TUCK, fx)
        fy = side * self.gait.get("stance_y", STANCE_Y)
        c, s = math.cos(yaw), math.sin(yaw)
        return x + c * fx - s * fy, y + s * fx + c * fy

    def _plant_all(self):
        for name, part, side in LEGS:
            x, y = self._nominal(part, side, self.x, self.y, self.yaw)
            self.feet[name] = {"at": self._foothold(x, y), "swing": None}

    def _facing(self):
        """The heading the current waypoint asks for, if it is a pose: a
        point to stand on with a set heading, for turning in a tight
        place. None for an ordinary waypoint."""
        path = getattr(self, "path", None)   # asked for while the robot is still being set up
        if path and self.done < len(path):
            wp = path[self.done]
            if len(wp) > 4 and not isinstance(wp[4], str) and wp[4] is not None:
                return float(wp[4])
        return None

    def _pose_run(self):
        """True on a leg to a set pose that is long enough to take at the
        floor gait: straight ahead, already facing the way the pose asks,
        and still some way off. The precise gait does the rest."""
        if not POSE_RUN or self._facing() is None:
            return False
        wp = self.path[self.done]
        dx, dy = wp[0] - self.mx, wp[1] - self.my
        dist = math.hypot(dx, dy)
        if (dist < POSE_RUN_NEAR or abs(wrap(self._facing() - self.myaw)) > 0.25
                or abs(wp[2] - self.gz) > 0.05):
            return False
        fwd = math.cos(self.myaw) * dx + math.sin(self.myaw) * dy
        return abs(fwd) > 0.9 * dist and (fwd > 0 or bool(POSE_RUN_BACK))

    def _on_treads(self):
        """The flight the feet are on, or about to step onto: None on a
        floor with all four feet level and the stair not yet under them."""
        s = self.terrain.flight_near(self.mx, self.my, self.gz)
        if s is None:
            return None
        z = [f["at"][2] for f in self.feet.values()]
        if max(z) - min(z) > 0.05 or self.terrain.on_flight(self.mx, self.my, 0.75):
            return s
        return None

    def _tread(self, flight, name):
        """Which tread a foot is on. A foot remembers the tread it stepped
        to: its position alone is a poor guide, since the feet are moved
        in the books whenever the body slips."""
        f = self.feet[name]
        k = f.get("tread")
        if k is None or abs(Terrain.slot(flight, 0.0, k)[1] - f["at"][1]) > 0.2:
            k = f["tread"] = Terrain.slot_of(flight, f["at"][1])
        return k

    def _tread_step(self, flight, name, part, side):
        """The next foothold of a foot in the stair walk: one tread on,
        the front foot of a side from one to three treads above its rear
        foot, and sideways a little nearer the middle of the flight."""
        f = self.feet[name]
        own = self._tread(flight, name)
        mate = ("rear" if part == "front" else "front") + name[name.index(" "):]
        other = self._tread(flight, mate)
        up = (self.vy if flight["climbs"] == "north" else -self.vy) >= 0
        k = own + (1 if up else -1)
        k = clamp(k, other + 1, other + 3) if part == "front" else clamp(k, other - 3, other - 1)
        k = clamp(k, own - 1, own + 1)
        g = self.gait
        if "speed" in g:
            # The stair trot: the tread that will be under the hip half way
            # through the coming stand, which is the foot's own tread again
            # when the body has not come far enough for the next.
            ahead = (1.0 - g["duty"] / 2) * g["period"]
            _, y = self._nominal(part, side, self.x, self.y + self.vy * ahead, self.yaw)
            k = Terrain.slot_of(flight, y + math.copysign(g["reach"], self.vy))
            k = clamp(k, other + 1, other + 3) if part == "front" else clamp(k, other - 3, other - 1)
            k = clamp(k, own, own + 1) if up else clamp(k, own - 1, own)
        x, _ = self._nominal(part, side, self.x, self.y, self.yaw)
        r = flight["rect"]
        mid = (r[0] + r[2]) / 2 + (x - self.x)
        x = f["at"][0] + clamp(mid - f["at"][0], -SIDE_STEP, SIDE_STEP)
        f["tread"] = k
        return Terrain.slot(flight, x, k)

    def _keep_pace(self):
        """In the stair walk the feet set the speed: a tread a cycle. The
        body goes at that, a little faster when the feet are ahead of it
        and slower when it is ahead of them, so the two stay together."""
        g = self.gait
        v = math.hypot(self.vx, self.vy)
        flight = self._on_treads() if g.get("treads") else None
        if not flight or v < 0.01:
            self.pace = v
            self.side = None
            return
        ux, uy = self.vx / v, self.vy / v
        off = 0.0
        for name, part, side in LEGS:
            f = self.feet[name]
            at = f["swing"][2] if f["swing"] else f["at"]
            nx, ny = self._nominal(part, side, self.x, self.y, self.yaw)
            off += ((at[0] - nx) * ux + (at[1] - ny) * uy) / 4
        rate = g.get("speed", flight["tread"] / g["period"])
        want = clamp(rate * (1.0 + g.get("pace", PACE) * off / flight["tread"]), 0.0, g["top"])
        self.pace += (want - self.pace) * min(1.0, self.dt / g.get("ease", 0.25))
        # Along the flight at that pace, and across it back to the middle:
        # the body has a hand's width to each wall and nothing else
        # brings it back. The flights run north and south, so across is x.
        # How far to one side it is, over a cycle or so: the body sways
        # with every step, and steering at the sway would shake it.
        r = flight["rect"]
        off = self.mx - (r[0] + r[2]) / 2
        self.side = off if self.side is None else self.side + (off - self.side) * min(1.0, self.dt / 1.5)
        across = clamp(-CENTRE * self.side, -0.05, 0.05)
        self.vx, self.vy = across, math.copysign(self.pace, uy)

    def _stair_gait(self):
        """The stair gait for the way it is going: its own going down,
        which is also the one for backing up to the head of a flight."""
        if STAIR_GAIT + " down" in GAITS and self.done < len(self.path):
            wp = self.path[self.done]
            if wp[2] < self.gz - 0.05 or (len(wp) > 4 and wp[4] == "back"):
                return GAITS[STAIR_GAIT + " down"]
        return GAITS[STAIR_GAIT]

    def _pick_gait(self):
        """The stair gait on a flight, and when lined up at the foot or the
        head of one about to take it. The floor gait everywhere else,
        which includes turning on a landing."""
        # Where each foot stands or is about to: a foot in the air is not
        # on a tread for being lifted.
        z = [(f["swing"][2][2] if f["swing"] else f["at"][2]) for f in self.feet.values()]
        if self._facing() is not None:
            if max(z) - min(z) > 0.05:
                return self._stair_gait()      # still coming off a flight: finish that first
            if self._pose_run():
                return GAITS[FLOOR_GAIT]      # a long leg between two poses
            return GAITS[POSE_GAIT]           # a set pose: the precise gait
        # The stair gait from a body's length short of a flight: the trot
        # puts its feet where the stride takes them, and one put over the
        # top edge of a flight lands a riser lower than the gait expects.
        # Only when facing along it: a robot crossing the hall in front of
        # a flight is not about to take it.
        if self.terrain.on_flight(self.mx, self.my, STAIR_NEAR) and abs(math.cos(self.myaw)) < 0.4:
            # Nor is one walking away from it on the floor it led to: the
            # stair gait steps a tread at a time and cannot keep up there.
            leaving = False
            if self.done < len(self.path) and abs(self.path[self.done][2] - self.gz) < 0.1:
                gap = lambda y: min((max(f["rect"][1] - y, y - f["rect"][3], 0.0) for f in self.terrain.flights
                                     if f["rect"][0] - 0.1 <= self.mx <= f["rect"][2] + 0.1), default=0.0)
                leaving = gap(self.path[self.done][1]) > gap(self.my) + 0.05
            if not leaving:
                return self._stair_gait()
        if max(z) - min(z) > 0.05:
            return self._stair_gait()          # some feet are still on the treads
        if (self.terrain.on_stair(self.mx, self.my) and self.done < len(self.path)
                and abs(self.path[self.done][2] - self.gz) > 0.1 and abs(self.err) < 0.35):
            return self._stair_gait()
        return GAITS[FLOOR_GAIT]

    def _lean_over(self, name, g, ahead=(0.0, 0.0)):
        """Lean over the middle of the three feet that stay down while
        `name` steps. On a stair they are not where they stand on a floor:
        a lean by rule, away from the lifted foot, can put the weight
        outside them. `ahead` is how far the body is about to be hauled."""
        stay = [f["at"] for n, f in self.feet.items() if n != name]
        dx = sum(f[0] for f in stay) / 3 - self.x - ahead[0]
        dy = sum(f[1] for f in stay) / 3 - self.y - ahead[1]
        c, s_ = math.cos(self.yaw), math.sin(self.yaw)
        k = g["lean"]
        self.lean_to = (clamp(k * (c * dx + s_ * dy) - self.body_x, -LEAN_MAX, LEAN_MAX),
                        clamp(k * (-s_ * dx + c * dy), -LEAN_MAX, LEAN_MAX))

    def _unsquare(self):
        """The foot furthest from where it stands under a square body, or
        None if all four are near enough. Only on a floor: on a stair the
        feet keep to the treads."""
        z = [f["at"][2] for f in self.feet.values()]
        if max(z) - min(z) > 0.05:
            return None
        worst, far = None, 0.05
        for name, part, side in LEGS:
            x, y = self._nominal(part, side, self.x, self.y, self.yaw)
            f = self.feet[name]["at"]
            d = math.hypot(f[0] - x, f[1] - y)
            if d > far:
                worst, far = name, d
        return worst

    def _gait(self):
        """Step the gait on: lean, swing, rest, and the next group's turn."""
        # The lean moves at a set speed. It is the whole body moving
        # sideways over its feet, and momentum would carry a fast one over.
        # It eases off as it arrives and picks up gently, as a body does.
        dx, dy = self.lean_to[0] - self.lean[0], self.lean_to[1] - self.lean[1]
        d = math.hypot(dx, dy)
        self.lean_v = min(LEAN_SPEED * min(1.0, 0.25 + d / LEAN_EASE), self.lean_v + LEAN_ACCEL * self.dt)
        room = self.lean_v * self.dt
        if d <= room:
            self.lean, self.lean_v = list(self.lean_to), 0.0
        else:
            self.lean = [self.lean[0] + dx * room / d, self.lean[1] + dy * room / d]
        g = self.gait
        if self.hauling:
            # The haul runs while the body leans for the next step, so the
            # two are one movement and the body does not stop in between.
            v = math.hypot(self.vx, self.vy)
            self.gain += clamp(min(1.0, 0.2 + self.haul / 0.05) - self.gain, -5 * self.dt, 5 * self.dt)
            self.haul -= self.gain * (v + 0.4 * abs(self.w)) * self.dt
            if self.haul <= 0 or (v < 0.01 and abs(self.w) < 0.02):
                self.hauling, self.gain = False, 0.0
                if self.phase == "haul":
                    self.phase = "idle"
                elif self.phase == "lean" and len(self.group) == 1:
                    self._lean_over(self.group[0], g)     # exactly, now the body is there
            if self.phase == "haul":
                return
        if self.phase == "idle":
            moving = math.hypot(self.vx, self.vy) > 0.02 or abs(self.w) > 0.05
            off = 0.0
            for name, part, side in LEGS:
                x, y = self._nominal(part, side, self.x, self.y, self.yaw)
                f = self.feet[name]["at"]
                off = max(off, math.hypot(f[0] - x, f[1] - y))
            if not (moving or off > 0.06):
                self.lean_to = (0.0, 0.0)
                return
            g = self._pick_gait()
            if g is not self.gait:
                self.gait, self.turn = g, -1
                if "period" in g:
                    return
            if self.square:
                # Taking over from the trot, whose feet are wherever the
                # stride left them: stand square first, one foot at a time,
                # and each foot once.
                name = self._unsquare()
                if name and self.square > 0:
                    self.square -= 1
                    self.group, self.squaring = (name,), True
                    self._lean_over(name, g)
                    self.phase = "lean"
                    return
                self.square = 0
            self.turn = (self.turn + 1) % len(g["groups"])
            group = g["groups"][self.turn]
            self.lean_to = (0.0, 0.0)
            ahead = (0.0, 0.0)
            if group == "haul":
                self.haul = g["stride"] / 2
                v = math.hypot(self.vx, self.vy)
                if self._on_treads() and v > 0.01:
                    # Bring the body a little past the middle of its
                    # feet, where the leading foot's step will centre it.
                    ux, uy = self.vx / v, self.vy / v
                    off = 0.0
                    for name, part, side in LEGS:
                        nx, ny = self._nominal(part, side, self.x, self.y, self.yaw)
                        f = self.feet[name]["at"]
                        off += ((f[0] - nx) * ux + (f[1] - ny) * uy) / 4
                    self.haul = clamp(off + g["stride"] / 4, 0.02, g["stride"])
                if v > 0.01:
                    self.hauling = True
                    ahead = (self.vx / v * self.haul, self.vy / v * self.haul)
                if not (g.get("flow") and self.hauling):
                    self.phase = "haul" if self.hauling else "idle"
                    return
                self.turn = (self.turn + 1) % len(g["groups"])
                group = g["groups"][self.turn]
            if isinstance(group, str):
                # "lead left": the left foot of the pair on the side the
                # body is travelling towards.
                which, hand = group.split()
                fwd = math.cos(self.yaw) * self.vx + math.sin(self.yaw) * self.vy >= 0
                part = "front" if (which == "lead") == fwd else "rear"
                group = (f"{part} {hand}",)
            self.group = group
            if len(group) == 1:
                self._lean_over(group[0], g, ahead)
            self.phase = "lean"
        if self.phase == "lean":
            if self.hauling or math.dist(self.lean, self.lean_to) > 0.005:
                return
            # Lift off. Aim each foot at where its hip will be half way
            # through its next stand. In the step gait that is one stride on
            # for a leading foot, and under the hip for a trailing one,
            # which steps after the haul.
            turn = g["swing"] + g["rest"] + (0.25 if g["lean"] else 0.0)
            ahead = g["swing"] + (len(g["groups"]) * turn - g["swing"]) / 2
            bx, by, byaw = self.x + self.vx * ahead, self.y + self.vy * ahead, self.yaw + self.w * ahead
            if "stride" in g:
                v = math.hypot(self.vx, self.vy)
                lead = self.gait["groups"][self.turn].startswith("lead")
                k = g["stride"] / v if (not lead and v > 0.01) else 0.0
                bx, by, byaw = self.x + self.vx * k, self.y + self.vy * k, self.yaw
            flight = self._on_treads() if "stride" in g else None
            if self.squaring:
                flight, bx, by, byaw = None, self.x, self.y, self.yaw
            plan = []
            for name, part, side in LEGS:
                if name not in self.group:
                    continue
                x, y = self._nominal(part, side, bx, by, byaw)
                to = self._foothold(x, y)
                f = self.feet[name]
                if flight:
                    # On a stair every foot keeps to the middles of the
                    # treads. A trailing foot goes one tread on, towards
                    # the leading foot of its side. A leading foot then
                    # goes to two treads from its trailing one, which is
                    # the distance between the hips on this slope.
                    own = self._tread(flight, name)
                    mate = ("rear" if part == "front" else "front") + name[name.index(" "):]
                    other = self._tread(flight, mate)
                    if lead:
                        k = other + (2 if part == "front" else -2)
                        k = clamp(k, own - 1, own + 1)        # never two risers in a step
                    elif part == "front":
                        k = max(own - 1, other + 1)           # never onto the other foot's tread
                    else:
                        k = min(own + 1, other - 1)
                    # Sideways the feet keep to the middle of the flight,
                    # not to the body, which wanders. A flight leaves the
                    # body a hand's width from each wall. A foot comes
                    # back to the middle a little each step.
                    r = flight["rect"]
                    mid = (r[0] + r[2]) / 2 + (x - self.x)
                    x = f["at"][0] + clamp(mid - f["at"][0], -SIDE_STEP, SIDE_STEP)
                    to = Terrain.slot(flight, x, k)
                    plan.append((f, part, to, k))
                else:
                    plan.append((f, part, to, None))
            # A step the leg cannot reach is not taken as the body stands.
            # Stepping off a landing onto the first tread down, with the
            # body still level, is a whole riser below a leg at its full
            # length. The body crouches until the foothold is in reach.
            far = 0.0
            for f, part, to, k in plan:
                b = self.to_body((to[0], to[1], to[2] + FOOT_R))
                far = max(far, math.hypot(b[0] - HIP_X[part], b[2] - HIP_Z))
            if far > REACH and self.drop_to < CROUCH - 1e-6:
                self.drop_to = min(CROUCH, self.drop_to + 0.01)
                return
            if self.drop < self.drop_to - 0.002:
                return                        # still going down
            if far < REACH - 0.08:
                self.drop_to = max(0.0, self.drop_to - 0.02)
            self.squaring = False
            for f, part, to, k in plan:
                if k is None:
                    f.pop("tread", None)
                else:
                    f["tread"] = k
                if math.dist(to, f["at"]) > 0.02:
                    f["swing"] = [0.0, list(f["at"]), to]
            self.phase = "swing"
        if self.phase == "swing":
            busy = False
            for f in self.feet.values():
                if not f["swing"]:
                    continue
                f["swing"][0] += self.dt / g["swing"]
                s, a, b = f["swing"]
                if s >= 1.0:
                    f["at"], f["swing"] = b, None
                else:
                    f["at"] = swing_point(s, a, b)
                    busy = True
            if not busy:
                self.phase, self.rest = "rest", g["rest"]
        elif self.phase == "rest":
            self.rest -= self.dt
            if self.rest <= 0:
                self.phase = "idle"

    def _gait_phase(self):
        """Step a phase gait on. Each leg stands for the first `duty` of its
        cycle and swings for the rest. A swinging foot is aimed, all the
        way through its swing, at where it should stand next: under its
        hip half way through that stand, moved out a little in whichever
        direction the body is drifting, which is what catches it."""
        g = self.gait
        swinging = any(f["swing"] for f in self.feet.values())
        moving = math.hypot(self.vx, self.vy) > 0.02 or abs(self.w) > 0.05
        if moving:
            self.tucked = False
        if not swinging:
            square = False
            if not moving:
                self.stood = True
                # Square is where the feet would be put, which near a
                # flight is clear of its riser, not always under the hip.
                off = 0.0
                for name, part, side in LEGS:
                    x, y = self._nominal(part, side, self.x, self.y, self.yaw)
                    x, y, _ = self._foothold(x, y)
                    f = self.feet[name]["at"]
                    off = max(off, math.hypot(f[0] - x, f[1] - y))
                square = off < 0.05
            want = self._pick_gait()
            if "period" not in want or (want.get("treads") and want is not g):
                # The stair gait takes over from a square stand, never in
                # mid stride: its steps are counted from where the feet
                # stand. So stop, let this gait bring the feet under the
                # body, and hand over then. Turning back at the head of a
                # flight is the same handover, from one stair gait to the
                # other.
                self.halting = True
                self.halt_up = want is GAITS[STAIR_GAIT]
                self.halted += self.dt
                # Square, or as near as this gait gets it: it is not left
                # standing at the foot of a stair for want of a centimetre.
                if square or (not moving and self.halted > HALT_LIMIT):
                    self.gait, self.halting, self.halted = want, False, 0.0
                    self.tucked = bool(TUCK_HALT and getattr(self, "halt_up", False))
                    self.halt_up = False
                    self.phase, self.turn, self.square = "idle", -1, 0
                    self.clock, self.pace = 0.0, 0.0
                    return
            else:
                self.halting, self.halted = False, 0.0
                self.halt_up = False
                if square:
                    self._sway(g, None)
                    return                      # standing square: stay
                if want is not g:
                    self.gait = g = want
        # A stair gait with short stands always has a foot in the air, so
        # it would never reach the handover above. When another gait is
        # due, no new step starts: the feet in the air come down and the
        # handover follows. A floor gait keeps stepping, which is how it
        # squares its feet for the stair.
        settle = False
        if swinging and g.get("treads"):
            want = self._pick_gait()
            settle = want is not g
            self.halting = settle and ("period" not in want or bool(want.get("treads")))
        T, duty = g["period"], g["duty"]
        if g.get("slow_stride") and not self.reverse:
            # A slow trot takes slower steps, not shorter ones: the cycle
            # stretches to keep the stride, up to the slowest it trots at.
            # Backing up keeps the quick short steps, which is how it
            # feels its way to the head of a flight.
            v = math.hypot(self.vx, self.vy) + g["turn_reach"] * abs(self.w)
            T = clamp(g["slow_stride"] / max(v, 1e-3), T, g["slow"])
        if not swinging and (self.stood or self.clock < 0.06):
            # Going backwards the legs take their turns in the mirrored
            # order, so the foot that swings is always the safe one. The
            # order changes only from a stand or as a cycle starts: turning
            # on the spot the speed wanders about zero, and an order that
            # flipped with it would give one foot's turn to another every
            # cycle and leave that foot behind.
            self.reverse = math.cos(self.yaw) * self.vx + math.sin(self.yaw) * self.vy < -0.01
        self.stood = False
        offsets = g["offsets"]
        if self.reverse:
            offsets = {n: offsets[("rear" if n.startswith("front") else "front") + n[n.index(" "):]]
                       for n in offsets}
        self.offsets = offsets
        before = self.clock
        self.clock = (self.clock + self.dt / T) % 1.0
        stand = duty * T
        for name, part, side in LEGS:
            f = self.feet[name]
            ph0 = (before + offsets[name]) % 1.0
            ph = (self.clock + offsets[name]) % 1.0
            if f["swing"] is None:
                if ph0 < duty <= ph and not settle:
                    f["swing"] = [0.0, list(f["at"]), list(f["at"])]
                    flight = self._on_treads() if g.get("treads") else None
                    if flight:
                        # On a stair the foot is told its tread as it
                        # lifts, and keeps to it.
                        f["swing"][2] = self._tread_step(flight, name, part, side)
                        f["swing"].append("tread")
                    else:
                        f.pop("tread", None)
                else:
                    continue
            sw = f["swing"]
            s = (ph - duty) / (1.0 - duty) if ph >= duty else 1.0
            left = (1.0 - s) * (1.0 - duty) * T
            if s < 0.8 and len(sw) == 3:
                # Where the hip will be half way through the coming stand.
                ahead = left + stand / 2
                bx, by = self.x + self.vx * ahead, self.y + self.vy * ahead
                byaw = self.yaw + self.w * ahead
                x, y = self._nominal(part, side, bx, by, byaw)
                pv = g.get("place_v", PLACE_V)
                x += pv * (self.mvx - self.vx)
                y += pv * (self.mvy - self.vy)
                sw[2] = self._foothold(x, y)
            if s >= 1.0:
                self.score["steps"] += 1
                self.score["step_len"] += math.hypot(sw[2][0] - sw[1][0], sw[2][1] - sw[1][1])
                f["at"], f["swing"] = list(sw[2]), None
            else:
                sw[0] = s
                f["at"] = swing_point(s, sw[1], sw[2], g["lift"])
        self._sway(g, self.clock)

    def _sway(self, g, clock):
        """Move the body towards the middle of the feet that will be
        standing a moment from now."""
        to = (0.0, 0.0)
        if clock is not None and g["sway"] > 0:
            pts = []
            for name, part, side in LEGS:
                ph = (clock + g.get("sway_ahead", SWAY_AHEAD) + self.offsets[name]) % 1.0
                if ph < g["duty"]:
                    f = self.feet[name]
                    at = f["swing"][2] if f["swing"] else f["at"]
                    nx, ny = self._nominal(part, side, self.x, self.y, self.yaw)
                    pts.append((at[0] - nx, at[1] - ny, part, side))
            if 0 < len(pts) < 4:
                # The middle of the standing feet, from the middle of all four.
                c, s_ = math.cos(self.yaw), math.sin(self.yaw)
                mx = sum(HIP_X[p[2]] for p in pts) / len(pts) - (HIP_X["front"] + HIP_X["rear"]) / 2
                my = sum(p[3] * g.get("stance_y", STANCE_Y) for p in pts) / len(pts)
                ox = sum(p[0] for p in pts) / len(pts)
                oy = sum(p[1] for p in pts) / len(pts)
                mx += c * ox + s_ * oy
                my += -s_ * ox + c * oy
                to = (g["sway"] * mx, g["sway"] * my)
        dx, dy = to[0] - self.lean[0], to[1] - self.lean[1]
        d, room = math.hypot(dx, dy), g.get("sway_speed", SWAY_SPEED) * self.dt
        if d <= room:
            self.lean = [to[0], to[1]]
        else:
            self.lean = [self.lean[0] + dx * room / d, self.lean[1] + dy * room / d]

    def _settle_body(self):
        """Carry the body at a set height over its feet, and pitch it to the
        slope they stand on."""
        z = {n: (f["swing"][2][2] if f["swing"] else f["at"][2]) for n, f in self.feet.items()}
        front = (z["front left"] + z["front right"]) / 2
        rear = (z["rear left"] + z["rear right"]) / 2
        flight = self._on_treads() if (SLOPE_BODY and self.gait.get("treads")) else None
        if flight:
            # In the stair walk the body follows the slope of the flight
            # under its hips, not its feet: the feet go up a riser at a
            # time, and a body that followed them would jerk with each.
            c, s_ = math.cos(self.yaw), math.sin(self.yaw)
            reach = math.cos(self.pitch)
            b = min(1.0, SLOPE_BODY)
            front += b * (self.terrain.slope(flight, self.y + s_ * HIP_X["front"] * reach) - front)
            rear += b * (self.terrain.slope(flight, self.y + s_ * HIP_X["rear"] * reach) - rear)
        k = min(1.0, self.dt / 0.18)
        self.gz += ((front + rear) / 2 - self.gz) * k
        self.terrain.level = self.gz
        base = HIP_X["front"] - HIP_X["rear"]
        self.pitch += (math.atan2(front - rear, base) - self.pitch) * k

    def _pose_legs(self):
        """Solve each leg for its foot. A standing leg is solved against the
        reference body, which is what holds the body level and on its path.
        A swinging leg is solved against the body as it really is, sagged
        and tilted, so the foot meets the ground where the ground is and
        does not kick the body on landing. A foot that has just landed
        passes from the one to the other over a moment."""
        for name, part, side in LEGS:
            foot = self.feet[name]
            f = foot["at"]
            soft = foot.get("soft", 0.0)
            if foot["swing"] and SOFT:
                soft = 1.0
            elif soft > 0.0:
                soft = max(0.0, soft - self.dt / SETTLE)
            foot["soft"] = soft
            b = self.to_body((f[0], f[1], f[2] + FOOT_R))
            if soft > 0.0 and self.hold <= 0:
                r = self.rot
                d = (f[0] - self.mx, f[1] - self.my, f[2] + FOOT_R - self.mz)
                real = (r[0] * d[0] + r[3] * d[1] + r[6] * d[2],
                        r[1] * d[0] + r[4] * d[1] + r[7] * d[2],
                        r[2] * d[0] + r[5] * d[1] + r[8] * d[2])
                b = tuple(u + (v - u) * soft for u, v in zip(b, real))
            if not foot["swing"] and self.hold <= 0:
                # Balance: shorten the legs under whichever corner of the
                # body is too high and lengthen those under the low one.
                # The fast trot has its own gains.
                kr, kp, kd = self.gait.get("bal", (BAL_ROLL, BAL_PITCH, BAL_RATE))
                up = ((kr * self.roll + kd * self.roll_rate) * b[1]
                      + (kp * self.tilt + kd * self.tilt_rate) * b[0])
                b = (b[0], b[1], b[2] + clamp(up, -BAL_MAX, BAL_MAX))
            q = leg_angles(side, b[0] - HIP_X[part], b[1] - side * HIP_Y, b[2] - HIP_Z)
            # The joints close on their targets with a lag of about a tenth
            # of a second, which is half of a fast trot's swing. Each target
            # is sent that far ahead of itself.
            lead = 0.0
            if self.hold <= 0 and not self.carried:
                lead = LEAD
                if "stride" in self.gait or self.gait.get("treads"):
                    down = any(self.gait is g for k, g in GAITS.items() if k.endswith(" down"))
                    lead = DOWN_LEAD if down else STAIR_LEAD
            was = foot.get("q", q)
            foot["q"] = q
            for motor, angle, before, lim in zip(self.motors[name], q, was, LIMITS.values()):
                ahead = clamp(lead * (angle - before) / self.dt, -0.35, 0.35)
                motor.setPosition(clamp(angle + ahead, *lim))

    def _place(self):
        ex, ey, ez = self._axes()
        # Axis and angle of the rotation whose columns are ex, ey, ez.
        tr = ex[0] + ey[1] + ez[2]
        angle = math.acos(clamp((tr - 1) / 2, -1.0, 1.0))
        ax = (ey[2] - ez[1], ez[0] - ex[2], ex[1] - ey[0])
        n = math.sqrt(sum(a * a for a in ax))
        axis = [a / n for a in ax] if n > 1e-9 else [0.0, 0.0, 1.0]
        self.node.getField("translation").setSFVec3f(list(self.origin()))
        self.node.getField("rotation").setSFRotation(axis + [angle])
        self.node.resetPhysics()

    # ---- sensors ----
    def _read_sensors(self):
        if self.lidar is None:
            return
        t = self.terrain
        own = LOAD_RANGE if self.carrying else SELF_RANGE
        pts = []
        if not t.on_stair(self.mx, self.my):
            for layer in range(self.lidar.getNumberOfLayers()):
                cloud = self.lidar.getLayerPointCloud(layer)
                for i in range(0, len(cloud), 5):
                    p = cloud[i]
                    r2 = p.x * p.x + p.y * p.y
                    if not (own * own < r2 < 6.25) or not BAND[0] < p.z < BAND[1]:
                        continue
                    w = self.seen_at((LIDAR_AT[0] + p.x, LIDAR_AT[1] + p.y, LIDAR_AT[2] + p.z))
                    if not t.on_stair(w[0], w[1]):
                        pts.append((w[0], w[1]))
        self.obstacles = pts
        # Depth camera: anything standing in the strip the body is about to
        # walk through, from ankle height up. The strip follows the route:
        # a wall the route turns away from, a step before it, is not in it.
        self.depth_block = False
        lane, run = [(self.mx, self.my)], 0.0
        for q in self.path[self.done:]:
            run += math.hypot(q[0] - lane[-1][0], q[1] - lane[-1][1])
            lane.append((q[0], q[1]))
            if run > DEPTH_STOP + NOSE:
                break
        if len(lane) == 1:
            lane.append((self.mx + DEPTH_STOP * math.cos(self.myaw), self.my + DEPTH_STOP * math.sin(self.myaw)))
        if not t.on_stair(self.mx, self.my):
            d = self.depth.getRangeImage()
            if d:
                wd, ht = self.depth.getWidth(), self.depth.getHeight()
                tan_h = math.tan(self.depth.getFov() / 2)
                tan_v = tan_h * ht / wd
                hits = 0
                for v in range(ht // 3, ht, 12):
                    for u in range(wd // 4, 3 * wd // 4, 12):
                        r = d[v * wd + u]
                        if not (0.0 < r < DEPTH_STOP):
                            continue
                        left = -r * tan_h * (2 * u / wd - 1)
                        up = -r * tan_v * (2 * v / ht - 1)
                        w = self.seen_at((CAMERA_AT[0] + r, left, CAMERA_AT[2] + up))
                        if (0.12 < w[2] - t.ground(w[0], w[1], self.gz) < 1.0
                                and self._in_lane(lane, w[0], w[1])):
                            hits += 1
                self.depth_block = hits >= 4
        seen = []
        for o in self.thermal.getRecognitionObjects():
            p = o.getPosition()
            w = self.seen_at((CAMERA_AT[0] + p[0], p[1], CAMERA_AT[2] + p[2]))
            seen.append({"what": o.getModel(), "x": round(w[0], 2), "y": round(w[1], 2),
                         "z": round(w[2], 2), "range": round(math.hypot(p[0], p[1]), 2)})
        self.seen = seen

    @staticmethod
    def _in_lane(lane, x, y):
        """True if (x, y) is in the middle of the route ahead. Something
        that only brushes the body's flank, such as a door jamb, is left to
        the lidar, which eases the robot away from it."""
        for a, b in zip(lane, lane[1:]):
            dx, dy = b[0] - a[0], b[1] - a[1]
            l2 = dx * dx + dy * dy
            u = 0.0 if l2 == 0 else min(1.0, max(0.0, ((x - a[0]) * dx + (y - a[1]) * dy) / l2))
            if math.hypot(x - a[0] - u * dx, y - a[1] - u * dy) < DEPTH_HALF:
                return True
        return False

    def _hits(self, x, y, yaw):
        """True if a lidar return lies inside the body's outline at this pose."""
        c, s = math.cos(yaw), math.sin(yaw)
        for px, py in self.obstacles:
            dx, dy = px - x, py - y
            fwd, left = c * dx + s * dy, -s * dx + c * dy
            if -TAIL - MARGIN < fwd < NOSE + MARGIN and abs(left) < FLANK + MARGIN:
                return True
        return False

    def _crowd(self, x, y, yaw):
        """How many lidar returns lie inside the body's outline at this
        pose, and the unit direction away from them."""
        c, s = math.cos(yaw), math.sin(yaw)
        n, ax, ay = 0, 0.0, 0.0
        for px, py in self.obstacles:
            dx, dy = px - x, py - y
            fwd, left = c * dx + s * dy, -s * dx + c * dy
            if -TAIL - MARGIN < fwd < NOSE + MARGIN and abs(left) < FLANK + MARGIN:
                n, ax, ay = n + 1, ax - dx, ay - dy
        d = math.hypot(ax, ay)
        return n, ((ax * (1 / d), ay * (1 / d)) if d > 1e-6 else (0.0, 0.0))

    def _side_push(self):
        """A sideways speed away from whichever flank has a wall too near."""
        c, s = math.cos(self.myaw), math.sin(self.myaw)
        near = {1: 9.0, -1: 9.0}
        for px, py in self.obstacles:
            dx, dy = px - self.mx, py - self.my
            fwd, left = c * dx + s * dy, -s * dx + c * dy
            if -TAIL < fwd < NOSE:
                side = 1 if left > 0 else -1
                near[side] = min(near[side], abs(left) - FLANK)
        push = 0.0
        if near[1] < SIDE_CLEAR:
            push -= 0.25
        if near[-1] < SIDE_CLEAR:
            push += 0.25
        return -s * push, c * push

    # ---- moving ----
    def _steer(self):
        """Pick this step's velocity and turn rate towards the next waypoint."""
        self.vx = self.vy = self.w = 0.0
        if self.wait > 0:
            self.wait -= self.dt
            return
        if self.done >= len(self.path):
            self.blocked_for, self.blocked = 0.0, False
            return
        x, y, z, speed = self.path[self.done][:4]
        back = len(self.path[self.done]) > 4 and self.path[self.done][4] == "back"
        dx, dy = x - self.mx, y - self.my
        dist = math.hypot(dx, dy)
        last = self.done == len(self.path) - 1
        stair = self.terrain.on_stair(self.mx, self.my)
        face = self._facing()
        if face is not None:
            # A pose: creep onto the point and turn to the heading, both
            # held closely. The body may travel sideways or backwards.
            turn = wrap(face - self.myaw)
            # Where the body would be without the lean of the gait: the
            # walk shifts its weight a few centimetres with every step,
            # and a pose measured on the swaying body is never reached.
            c, s_ = math.cos(self.myaw), math.sin(self.myaw)
            lx = self.lean[0] + self.body_x
            dx += c * lx - s_ * self.lean[1]
            dy += s_ * lx + c * self.lean[1]
            dist = math.hypot(dx, dy)
            if (dist < POSE_NEAR and abs(turn) < POSE_TURN and abs(z - self.gz) < 0.5
                    and math.hypot(self.mvx, self.mvy) < 0.12):   # and standing on it, not passing over
                self.done += 1
                return
            self.err = 0.0
            v = min(speed, GAITS[POSE_GAIT]["top"], 1.5 * dist) if dist > 0.015 else 0.0
            run = self._pose_run()
            if run:
                # Down to the precise gait's speed by the time it takes over.
                v = min(POSE_RUN, GAITS[POSE_GAIT]["top"] + 1.5 * (dist - POSE_RUN_NEAR))
            self.vx, self.vy = (v * dx / dist, v * dy / dist) if v else (0.0, 0.0)
            # Turn only once it is on the point, so the pivot stays put.
            self.w = clamp(1.5 * turn, -POSE_RATE, POSE_RATE) if dist < 2 * POSE_NEAR else 0.0
            if POSE_HOLD and dist >= 2 * POSE_NEAR and abs(turn) < 0.6:
                # On the way there it keeps a heading it already has: a
                # body stepping sideways drifts round otherwise.
                self.w = clamp(1.5 * turn, -0.3, 0.3)
            if run:
                self.w = clamp(2.0 * turn, -0.4, 0.4)      # hold the heading along the leg
            elif len(self.path[self.done]) > 5 and self.path[self.done][5] == "turn":
                # A pose that is turned to first, where the robot stands,
                # and stepped onto after: beside a wall the nose has to be
                # round before the body can go nearer.
                self.w = clamp(1.5 * turn, -POSE_RATE, POSE_RATE)
                if abs(turn) > POSE_SWING:
                    self.vx = self.vy = 0.0
            self.blocked_for, self.blocked = 0.0, False
            return
        if dist < (0.07 if stair else 0.15) and abs(z - self.gz) < 0.5:
            self.done += 1
            if self.done < len(self.path):
                nxt = self.path[self.done]
                if (len(nxt) > 4 and nxt[4] == "back") != back:
                    # About to go the other way: stop and stand first. The
                    # trot does not survive being thrown into reverse.
                    self.wait = REVERSE_WAIT
            return
        # Head for a point a little way along the route, not the next
        # waypoint: the route is a chain of 0.1 m cells, and steering at
        # each one in turn would swing the body left and right.
        hx, hy = x, y
        for wp in self.path[self.done:]:
            if abs(wp[2] - z) > 0.01 or (len(wp) > 4 and wp[4] is not None):
                break
            hx, hy = wp[0], wp[1]
            if math.hypot(hx - self.mx, hy - self.my) >= LOOK_AHEAD:
                break
        far = math.hypot(hx - self.mx, hy - self.my)
        # The body lies along the route: its hips over the part it has
        # walked and its shoulders over the part ahead. A body that points
        # at the way ahead from its middle starts round a corner with its
        # hips still in the doorway before it, and jams there.
        tx, ty, left = self.mx, self.my, LOOK_BACK
        for wp in reversed(self.path[max(0, self.done - 12):self.done]):
            if left <= 0 or abs(wp[2] - z) > 0.01:
                break
            d = math.hypot(wp[0] - tx, wp[1] - ty)
            k = min(1.0, left / d) if d > 1e-6 else 1.0
            tx, ty, left = tx + k * (wp[0] - tx), ty + k * (wp[1] - ty), left - d
            if len(wp) > 4 and wp[4] is not None:
                break                                    # a pose it stood on: no further back than that
        want = (math.atan2(hy - ty, hx - tx) + (math.pi if back else 0.0)
                if far > 0.15 else self.myaw)
        flight = self._on_treads() if self.gait.get("treads") else None
        if flight:
            # On a flight the robot faces up it, whichever way it is going.
            # The bearing of the waypoint swings wide as the robot nears it
            # a few centimetres to one side, and a body that followed it
            # would turn across the treads.
            want = N if flight["climbs"] == "north" else S
        err = self.err = wrap(want - self.myaw)
        # No faster than the gait in use can go, nor the one about to be.
        speed = min(speed, self.gait["top"], self._pick_gait()["top"])
        if "treads" not in self.gait and "stride" not in self.gait:
            # Coming up to a flight the floor gait slows in time to stop at
            # its foot: the stair gait starts from a stand, and a trot that
            # brakes only once it is there is on the first riser by then.
            for i in range(1, 16):
                if self.terrain.on_flight(self.mx, self.my, STAIR_NEAR + 0.1 * i):
                    speed = min(speed, math.sqrt(2 * BRAKE * 0.1 * i))
                    break
        if stair and abs(err) > 0.35 and not self.terrain.on_flight(self.mx, self.my):
            speed = min(speed, 0.15)          # turn on the spot before a flight
        turn = self.gait.get("turn", TURN)
        w = clamp(2.0 * err, -turn, turn)
        v = min(speed, max(0.12, 1.8 * dist)) if (last or abs(err) > 0.5) else speed
        # Walk slower the more the body has to turn. It can step sideways,
        # so it does not have to stop.
        v *= max(TURN_SLOW, math.cos(err)) if abs(err) < math.pi / 2 else TURN_SLOW
        if not back:
            # Facing away from where it is going: it turns where it stands
            # before it takes a step, and walks on when it is nearly round.
            # A body that creeps on while it comes round can be across a
            # doorway by the time it has, in a place too narrow to finish
            # the turn in.
            if abs(err) > TURN_FIRST:
                self.turning = True
            elif abs(err) < TURN_DONE:
                self.turning = False
            if self.turning:
                v = 0.0
        vx, vy = v * dx / dist, v * dy / dist
        self.dbg_steer = (round(speed, 2), round(err, 2), round(v, 2), self.gait is GAITS[FLOOR_GAIT])
        if stair:
            self.vx, self.vy, self.w = vx, vy, w
            self.blocked_for, self.blocked = 0.0, False
            return
        px, py = self._side_push()
        vx, vy = vx + px, vy + py
        c, s = math.cos(self.myaw), math.sin(self.myaw)
        if self.depth_block and c * vx + s * vy > 0:
            fwd = c * vx + s * vy
            vx, vy = vx - c * fwd, vy - s * fwd       # keep only the sideways part
        dt = self.dt
        # Try the move wanted, then the same without the turn, the turn
        # alone, and a step away from whatever is nearest. A move is taken
        # if it leaves no more lidar returns inside the body's outline than
        # there are now. That is none in open space. Against a wall it lets
        # the robot ease away, where a plain yes or no would hold it there.
        now, away = self._crowd(self.mx, self.my, self.myaw)
        options = [(vx, vy, w), (vx, vy, 0.0), (0.0, 0.0, w), (px, py, 0.0)]
        if now:
            options.insert(0, (0.12 * away[0], 0.12 * away[1], 0.0))
        self.vx = self.vy = self.w = 0.0
        ahead = 0.3                                    # seconds looked ahead
        for ovx, ovy, ow in options:
            if math.hypot(ovx, ovy) < 0.01 and abs(ow) < 0.02:
                continue
            n, _ = self._crowd(self.mx + ovx * ahead, self.my + ovy * ahead, self.myaw + ow * ahead)
            if DEBUG and self.blocked and self._n % 300 == 0:
                x2, y2, yaw2 = self.mx + ovx * ahead, self.my + ovy * ahead, self.myaw + ow * ahead
                c2, s2 = math.cos(yaw2), math.sin(yaw2)
                ins = [(round(c2 * (qx - x2) + s2 * (qy - y2), 2), round(-s2 * (qx - x2) + c2 * (qy - y2), 2))
                       for qx, qy in self.obstacles]
                ins = [q for q in ins if -TAIL - MARGIN < q[0] < NOSE + MARGIN and abs(q[1]) < FLANK + MARGIN]
                print(f"BLK {self.me} opt=({ovx:.2f},{ovy:.2f},{ow:.2f}) n={n} now={now} pts={sorted(set(ins))[:14]}", flush=True)
            if n <= now and (n < now or not now):
                self.vx, self.vy, self.w = ovx, ovy, ow
                break
        if math.hypot(self.vx, self.vy) < 0.03 and abs(self.w) < 0.05:
            self.blocked_for += dt
        else:
            self.blocked_for = 0.0
        self.blocked = self.blocked_for > 1.0
        if self.blocked_for > 1.5:
            # Stopped short of the last point of the route by something in
            # the way there, such as the person it came for. Near enough.
            end = self.path[-1]
            if math.hypot(end[0] - self.mx, end[1] - self.my) < 0.7 and abs(end[2] - self.gz) < 0.5:
                self.done = len(self.path)

    def set_down(self, x, y, z, yaw):
        """Stand the robot at a pose: at the start, and after a fall."""
        self.x, self.y, self.gz, self.yaw, self.pitch = x, y, z, yaw, 0.0
        self.vx = self.vy = self.w = 0.0
        self.phase, self.rest = "idle", 0.0
        self.lean, self.lean_to = [0.0, 0.0], (0.0, 0.0)
        self._plant_all()
        self._pose_legs()
        self._place()
        self.mx, self.my, self.myaw = x, y, yaw
        self.hold, self.wait = 0.6, 1.2

    def _follow_body(self):
        """Keep the books straight with the real body. The feet slip a
        little, so the body is never quite where the reference says. The
        difference is taken out of the reference and the feet together,
        which moves no joint: it only corrects where the controller thinks
        everything is."""
        o = self.origin()
        dx, dy, dyaw = self.mx - o[0], self.my - o[1], wrap(self.myaw - self.yaw)
        k = 1.0 if math.hypot(dx, dy) > LOST or abs(dyaw) > 0.6 else min(1.0, self.dt / self.gait.get("follow", FOLLOW))
        dx, dy, dyaw = dx * k, dy * k, dyaw * k
        c, s = math.cos(dyaw), math.sin(dyaw)

        def moved(p):
            px, py = p[0] - self.mx, p[1] - self.my
            return [self.mx + c * px - s * py + dx, self.my + s * px + c * py + dy, p[2]]

        for f in self.feet.values():
            f["at"] = moved(f["at"])
            if f["swing"]:
                f["swing"][1] = moved(f["swing"][1])
        self.x, self.y, _ = moved((self.x, self.y, 0.0))
        self.yaw = wrap(self.yaw + dyaw)

    def _fallen(self):
        if self.rot[8] > 0.7:                 # tipped less than 45 degrees
            return False
        self.falls += 1
        print(f"sar_spot {self.me}: fell at ({self.mx:.2f}, {self.my:.2f}, {self.mz:.2f}), "
              f"fall {self.falls}. Standing it back up there.", flush=True)
        x, yaw = self.mx, self.myaw
        for f in self.terrain._here():
            # On a flight it is stood up square on the treads, in the
            # middle and facing up. Stood where it lay, half off the side,
            # it has no footing to go on from.
            r = f["rect"]
            if r[0] - 0.3 <= x <= r[2] + 0.3 and r[1] <= self.my <= r[3] and f["z0"] - 0.3 <= self.mz - STAND <= f["z1"] + 0.3:
                x, yaw = (r[0] + r[2]) / 2, (N if f["climbs"] == "north" else S)
                break
        gz = self.terrain.ground(x, self.my, self.mz - 0.3)
        self.set_down(x, self.my, gz, yaw)
        return True

    def follow(self, seq, pts, upto=None):
        """Take a route. `upto` is how many of its points the robot may go
        to for now: it walks to that one, stands there, and goes on when
        the number is raised. The whole route is planned at once either
        way, so a wait changes nothing about how the stair is walked."""
        if seq == self.seq:
            self._allow(upto)
            return
        if seq != self.seq:
            if CARRY_STAIR or (os.environ.get("SAR_SPOT_ROUTE") is not None and not os.environ.get("SAR_SPOT_PLAN")):
                path, count = [list(p) for p in pts], list(range(1, len(pts) + 1))
            else:
                path, count = stair_poses(self.terrain.flights, pts)
            self.seq, self.done = seq, 0
            self.whole, self.whole_count = path, count
            self.path, self.count = [], []
            self._allow(upto)

    def _allow(self, upto):
        """Open the route as far as the last pose of point number `upto`."""
        n = len(self.whole)
        if upto is not None:
            n = 0 if upto <= 0 else next((j + 1 for j, c in enumerate(self.whole_count) if c >= upto), n)
        if n != len(self.path):
            self.path, self.count = self.whole[:n], self.whole_count[:n]

    def tick(self):
        self._n += 1
        if self.hold > 0:
            # Just set down: held while the legs come to their standing pose.
            self.hold -= self.dt
            self._pose_legs()
            self._place()
            return
        self._measure()
        # In the exit stair's core the body is carried: the controller puts
        # it on its reference every step, and the legs step on the treads
        # without bearing it. Everywhere else the legs carry it.
        carried = CARRY_STAIR and self.terrain.on_stair(self.x, self.y)
        if carried != self.carried:
            self.carried = carried
            if not carried:
                self.wait = 0.4               # take the weight before walking on
        if not carried and self._fallen():
            return
        if self._n % SENSOR_PERIOD == 1:
            self._read_sensors()
        was = (self.vx, self.vy, self.w)
        self._steer()
        if self.halting:
            self.vx = self.vy = self.w = 0.0  # stopping, to hand over to the stair gait
        # The walking speed changes no faster than a body can.
        dvx, dvy = self.vx - was[0], self.vy - was[1]
        d, room = math.hypot(dvx, dvy), self.gait.get("accel", ACCEL) * self.dt
        if d > room:
            self.vx, self.vy = was[0] + dvx * room / d, was[1] + dvy * room / d
        self.w = clamp(self.w, was[2] - 2.5 * self.dt, was[2] + 2.5 * self.dt)
        self._keep_pace()
        if not carried:
            self._follow_body()
        if "stride" not in self.gait or self.hauling:
            k = self.gain if "stride" in self.gait else 1.0
            self.x += k * self.vx * self.dt
            self.y += k * self.vy * self.dt
            self.yaw = wrap(self.yaw + k * self.w * self.dt)
            self.cmd_dist += k * math.hypot(self.vx, self.vy) * self.dt
        if "stride" not in self.gait:
            self.drop_to = 0.0                # only the stair gait crouches
        self.drop += clamp(self.drop_to - self.drop, -CROUCH_SPEED * self.dt, CROUCH_SPEED * self.dt)
        # A gait may carry the body ahead of its feet. It gets there slowly.
        want = self.gait.get("body", 0.0)
        self.body_x += clamp(want - self.body_x, -0.05 * self.dt, 0.05 * self.dt)
        if "period" in self.gait:
            self._gait_phase()
        else:
            self._gait()
        sc = self.score
        if not carried and self.done < len(self.path) and self.wait <= 0:
            t = self.sup.getTime()
            sc["t0"] = t if sc["t0"] is None else sc["t0"]
            sc["t1"] = t
            sc["n"] += 1
            sc["roll2"] += self.roll ** 2
            sc["tilt2"] += self.tilt ** 2
            sc["roll_max"] = max(sc["roll_max"], abs(self.roll))
            sc["tilt_max"] = max(sc["tilt_max"], abs(self.tilt))
            sc["bob2"] += (self.mz - self.gz - STAND) ** 2
            sc["dist"] += math.hypot(self.mvx, self.mvy) * self.dt
            z = [(f["swing"][2][2] if f["swing"] else f["at"][2]) for f in self.feet.values()]
            if max(z) - min(z) > 0.05:
                sc["stair"] = sc.get("stair", 0.0) + self.dt   # feet on more than one level
            if TIME_LIMIT and self._n % 4 == 0:
                # A trial also counts the time anything above the lower
                # legs touches the building: a hip on a door jamb, a flank
                # along a wall.
                r = self.rot
                for c in self.node.getContactPoints(True):
                    d = (c.point[0] - self.mx, c.point[1] - self.my, c.point[2] - self.mz)
                    if r[2] * d[0] + r[5] * d[1] + r[8] * d[2] > -0.25:
                        sc["scrape"] = sc.get("scrape", 0.0) + 4 * self.dt
                        if DEBUG and self._n % 12 == 0:
                            print(f"SCRAPE {self.me} at ({self.mx:.2f},{self.my:.2f},{self.gz:.1f}) yaw={math.degrees(self.myaw):.0f} "
                                  f"body=({r[0] * d[0] + r[3] * d[1] + r[6] * d[2]:.2f},{r[1] * d[0] + r[4] * d[1] + r[7] * d[2]:.2f})", flush=True)
                        break
        self._settle_body()
        self._pose_legs()
        if carried:
            self._place()

    def result(self):
        """The score of a trial, as one line for the trainer to read."""
        sc = self.score
        n = max(1, sc["n"])
        took = (sc["t1"] - sc["t0"]) if sc["t0"] is not None else 0.0
        left = 0.0
        if self.done < len(self.path):
            pts = [(self.mx, self.my)] + [(w[0], w[1]) for w in self.path[self.done:]]
            left = sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
        return {"done": self.done, "of": len(self.path), "left": round(left, 2), "falls": self.falls,
                "time": round(took, 2), "dist": round(sc["dist"], 2),
                "speed": round(sc["dist"] / took, 3) if took > 0 else 0.0,
                "roll_rms": round(math.degrees(math.sqrt(sc["roll2"] / n)), 2),
                "tilt_rms": round(math.degrees(math.sqrt(sc["tilt2"] / n)), 2),
                "roll_max": round(math.degrees(sc["roll_max"]), 1),
                "tilt_max": round(math.degrees(sc["tilt_max"]), 1),
                "bob_rms": round(math.sqrt(sc["bob2"] / n), 3),
                "steps": sc["steps"], "stair": round(sc.get("stair", 0.0), 2),
                "scrape": round(sc.get("scrape", 0.0), 2),
                "step_len": round(sc["step_len"] / max(1, sc["steps"]), 3),
                "end": [round(self.mx, 2), round(self.my, 2), round(self.mz, 2)]}

    def report(self):
        return {"id": self.me, "body": BODY_ID, "x": round(self.mx, 3), "y": round(self.my, 3),
                "z": round(self.gz, 3), "yaw": round(self.myaw, 3),
                "seq": self.seq, "done": self.count[self.done - 1] if self.done else 0, "blocked": self.blocked,
                "falls": self.falls, "carried": self.carried, "seen": self.seen,
                "height": round(self.mz - self.gz, 2), "near": len(self.obstacles),
                "crowd": self._crowd(self.mx, self.my, self.myaw)[0]}


N, W, S, E = math.pi / 2, math.pi, -math.pi / 2, 0.0

# Where the robot stands in the stair core, in metres. The core is tight:
# the half landing is 1.04 m deep and the hall at each floor 1.14 m, and the
# robot's rear knees stand out 0.63 m behind its middle and its nose 0.5 m
# ahead. So it stands on set poses and turns a quarter at a time, and never
# with its tail towards a wall: it turns where the tail swings over a flight
# or into the doorway, and it walks along the hall nose first, not sideways.
TURN_SIDE_A = _T("TURN_SIDE_A", 0.20)   # the turning point by flight a, this far towards the well
TURN_SIDE_B = _T("TURN_SIDE_B", 0.14)   # and the one by flight b
TURN_LAND_A = _T("TURN_LAND_A", 0.40)   # on the half landing by flight a: the nose is to the wall there
TURN_LAND_B = _T("TURN_LAND_B", 0.36)   # and by flight b, where the tail is
STAND_LAND_B = _T("STAND_LAND_B", 0.40)  # the stand on the landing in front of flight b
TURN_HALL_A = _T("TURN_HALL_A", 0.49)   # in the hall by flight a: the tail is to the wall there
TURN_HALL_B = _T("TURN_HALL_B", 0.55)   # and by flight b, where the tail swings over the flight or into the door
CORE_HALL_B = _T("CORE_HALL_B", 0.40)   # the stand in the hall short of the head of flight b
CORE_SLOW = _T("CORE_SLOW", 0.2)       # m/s between the poses


def stair_poses(flights, pts):
    """The route with every pass through the exit stair written out for
    legs. The planner gives four points a storey: the foot of the lower
    flight, its head, the foot of the upper flight on the half landing and
    its head. A carried body follows them as they are. A walking one
    climbs facing up the flight and comes down backwards, so it has to
    face the right way at each end, and it turns on poses that fit the
    core.

    Returns the new route and, for each of its points, how many of the
    planner's points are behind the robot once it is reached."""
    out, count = [], []
    face = None
    slow = CORE_SLOW

    def flight(p, q):
        for f in flights:
            r = f["rect"]
            if (r[0] - 0.1 <= p[0] <= r[2] + 0.1 and r[0] - 0.1 <= q[0] <= r[2] + 0.1
                    and abs(min(p[2], q[2]) - f["z0"]) < 0.3 and abs(max(p[2], q[2]) - f["z1"]) < 0.3):
                return f
        return None

    def core(f):
        k = f["id"][:-1]
        a = next(g for g in flights if g["id"] == k + "a")
        b = next(g for g in flights if g["id"] == k + "b")
        ax, bx = (a["rect"][0] + a["rect"][2]) / 2, (b["rect"][0] + b["rect"][2]) / 2
        return a, b, ax, bx, ax - TURN_SIDE_A, bx + TURN_SIDE_B, a["rect"][1], a["rect"][3]

    for i, p in enumerate(pts):
        prev = pts[i - 1] if i else None
        nxt = pts[i + 1] if i + 1 < len(pts) else None
        came = flight(prev, p) if prev is not None and abs(p[2] - prev[2]) > 1.0 else None
        goes = flight(p, nxt) if nxt is not None and abs(nxt[2] - p[2]) > 1.0 else None
        speed = p[3]
        new = None
        if came is not None:
            a, b, ax, bx, xa, xb, y0, y1 = core(came)
            up = p[2] > prev[2]
            if up and came is a:
                new, face = [(ax, y1 + TURN_LAND_A, a["z1"], speed)], N
            elif up:
                # A stand at the head of the flight, feet square, before the
                # floor gait takes it on through the door.
                new, face = [(bx, y0 - CORE_HALL_B, b["z1"], speed), (bx, y0 - CORE_HALL_B, b["z1"], slow, S)], S
            elif came is b:
                new, face = [(bx, y1 + STAND_LAND_B, b["z0"], speed, "back")], S
            else:
                ya, yb, z = y0 - TURN_HALL_A, y0 - TURN_HALL_B, a["z0"]
                new, face = [(ax, ya, z, speed, "back")], N
                after = pts[i + 2] if i + 2 < len(pts) else None
                on = (after is not None and abs(after[2] - nxt[2]) > 1.0 and flight(nxt, after) is not None
                      if nxt is not None else False)
                if nxt is not None and abs(nxt[2] - p[2]) < 1.0 and not on:
                    # Off the stair at this floor. It turns to face the way
                    # out here, and not in the doorway. Not when the next
                    # flight down follows: it goes round to that one.
                    new.append((xa, ya, z, slow, N))
                    if nxt[1] > y0 - 0.9:
                        new.append((xa, ya, z, slow, E))     # along the hall, to the fire exit
                        face = E
                    else:                                    # out by the floor's door, to the south
                        new += [(xa, ya, z, slow, W), (xb, yb, z, slow, W), (xb, yb, z, slow, S)]
                        face = S
        elif prev is not None and face is not None:
            # Straight after a flight, still in the core.
            f = None
            for g in flights:
                if abs(g["z1"] - p[2]) < 0.3 and g["id"].endswith("a") and p[1] > g["rect"][3]:
                    f = g                 # on the half landing above flight a
            if f is not None and abs(prev[2] - p[2]) < 0.3:
                a, b, ax, bx, xa, xb, y0, y1 = core(f)
                ya, yb, z = y1 + TURN_LAND_A, y1 + TURN_LAND_B, a["z1"]
                if face == N:             # going up: off flight a, round to flight b
                    new = [(xa, ya, z, slow, N), (xa, ya, z, slow, W), (xb, yb, z, slow, W),
                           (xb, yb, z, slow, S), (bx, y1 + STAND_LAND_B, z, slow, S)]
                    face = S
                else:                     # going down: off flight b, round to flight a
                    new = [(xb, yb, z, slow, S), (xb, yb, z, slow, W), (xa, ya, z, slow, W),
                           (xa, ya, z, slow, N), (ax, ya, z, slow, N)]
                    face = N
        if new is None and goes is not None:
            # In the hall at a floor, about to take a flight: stand at its
            # end, facing up it.
            a, b, ax, bx, xa, xb, y0, y1 = core(goes)
            ya, yb, z = y0 - TURN_HALL_A, y0 - TURN_HALL_B, p[2]
            if nxt[2] > p[2]:
                if face == S:
                    # Off the flight below, round to the next one up. It
                    # turns by the flight it came off, with its tail over
                    # that, and walks along the hall nose first.
                    new = [(xb, yb, z, slow, S), (xb, yb, z, slow, E), (xa, ya, z, slow, E)]
                elif prev is not None and prev[0] > (ax + bx) / 2 + 0.3 and abs(prev[1] - ya) < 0.4:
                    new = [(xa, ya, z, slow, W)]            # in by the fire exit, heading west
                else:
                    # In by the floor's door, heading north. It turns to
                    # face north where it stands, on the floor, and then
                    # steps through: the door is narrower than it is long.
                    # In the hall it turns east with its tail in the doorway.
                    new = [(xb, yb, z, slow, N, "turn"), (xb, yb, z, slow, E), (xa, ya, z, slow, E)]
                new += [(xa, ya, z, slow, N), (ax, ya, z, slow, N)]
                face = N
            else:
                if face == N:             # off the flight above, round to the next one down
                    new = [(xa, ya, z, slow, N), (xa, ya, z, slow, W), (xb, yb, z, slow, W)]
                else:                     # in by the floor's door, heading north: turn first, as above
                    new = [(xb, yb, z, slow, N, "turn"), (xb, yb, z, slow, W)]
                new += [(xb, yb, z, slow, S), (bx, y0 - CORE_HALL_B, z, slow, S)]
                face = S
        if new is None:
            new = [tuple(p[:4]) + (("back",) if len(p) > 4 and p[4] == "back" else ())]
            face = None
        out += [list(q) for q in new]
        count += [i] * (len(new) - 1) + [i + 1]
    return out, count


def demo_route():
    """Staging pad, in by the fire exit, up to the second floor and along
    the corridor. SAR_SPOT_ROUTE replaces it with a route of its own,
    written "x,y,z,speed;x,y,z,speed". A fifth field is "back" to walk
    the leg backwards, or a heading in radians to stand on the point
    facing that way. With SAR_SPOT_PLAN the route is taken as the planner
    gives it, and the stair passes are written out for legs."""
    own = os.environ.get("SAR_SPOT_ROUTE")
    if own is not None:
        return [tuple(v if v == "back" else float(v) for v in leg.split(","))
                for leg in own.split(";") if leg]
    from sar_plan import plan
    p = plan()
    home, ex = p.staging_point(6), p.exit_door_outside()
    # Out of the pad to the north first, clear of the robot parked beside it.
    lane = home[1] + 1.8
    out = [(home[0], lane, 0.0, 1.0), (ex[0] + 0.4, lane, 0.0, 1.0),
           (ex[0] + 0.4, ex[1], 0.0, 1.0), (15.6, ex[1], 0.0, 0.3)]
    up = [(x, y, z, 0.3 if on else 1.0) for x, y, z, on, _ in p.stair_route(1, 2)]
    door = p.doors[2]["F2-D-SE"]
    goal = p.nearest_reachable(2, 6.0, 10.3)
    leg = p.astar(2, (door["x"], door["y"] - 0.6), goal) or []
    there = [(door["x"], door["y"] - 0.6, 3.0, 0.3)] + [(x, y, 3.0, 1.0) for x, y in leg]
    return out + up + there


def main():
    sup = Supervisor()
    me = sys.argv[1] if len(sys.argv) > 1 else "g1"
    demo = "demo" in sys.argv[2:]
    spot = Spot(sup, me)
    link = None
    if demo:
        # SAR_SPOT_SKIP drops that many waypoints from the front of the route.
        route = demo_route()[int(os.environ.get("SAR_SPOT_SKIP", "0")):]
        # SAR_SPOT_HOLD="points,seconds" keeps it to that many points of
        # the route until that time, as a robot waiting for the stair is.
        hold = [float(v) for v in os.environ.get("SAR_SPOT_HOLD", "0,0").split(",")]
        spot.follow(0, route, int(hold[0]) if hold[1] > 0 else None)
    elif websocket is None:
        print("sar_spot: websocket-client is not installed for this python3. "
              "Run: pip install websocket-client", flush=True)
    else:
        link = Link(me)
    placed = demo
    if demo:
        sup.step(spot.step_ms)
        p = spot.node.getPosition()
        start = os.environ.get("SAR_SPOT_START")       # "x,y,z,yaw" to start elsewhere
        x, y, z, yaw = (float(v) for v in start.split(",")) if start else (p[0], p[1], 0.0, math.pi / 2)
        spot.set_down(x, y, z, yaw)
        if DEBUG:
            com, o = spot.node.getCenterOfMass(), spot.node.getPosition()
            for ms in spot.motors.values():
                for mm in ms:
                    mm.enableTorqueFeedback(int(sup.getBasicTimeStep()))
            m = spot.motors["front left"]
            print(f"INFO com-origin {[round(a - b, 3) for a, b in zip(com, o)]} "
                  f"torque {[x.getMaxTorque() for x in m]} velocity {[x.getMaxVelocity() for x in m]}", flush=True)
    next_shot, shot_n, said = 0.0, 0, -1
    while sup.step(spot.step_ms) != -1:
        mine = link.mine() if link else None
        if mine is not None:
            if not placed:
                # Take over from wherever the mission has this robot.
                spot.set_down(mine["x"], mine["y"], mine["z"], mine["yaw"])
                placed = True
            nav = mine.get("nav")
            if nav:
                spot.follow(nav["seq"], nav["pts"], nav.get("upto"))
            spot.carrying = bool(mine.get("carrying"))
        if demo and hold[1] > 0 and sup.getTime() >= hold[1]:
            spot.follow(0, route, None)
            hold[1] = 0.0
        spot.tick()
        if link and placed and spot._n % 6 == 0:
            link.send(spot.report())
        if demo and spot.done != said and spot._n % 30 == 0:
            said = spot.done
            print(f"sar_spot {me}: t={sup.getTime():.0f} waypoint {spot.done}/{len(spot.path)} "
                  f"at ({spot.mx:.2f}, {spot.my:.2f}, {spot.mz:.2f}) falls {spot.falls}", flush=True)
        if DEBUG and spot._n % DEBUG == 0:
            r = spot.rot
            print(f"DBG {me} t={sup.getTime():.2f} pos=({spot.mx:.2f},{spot.my:.2f},{spot.mz:.3f}) "
                  f"ref=({spot.x:.2f},{spot.y:.2f}) pitch={math.degrees(math.asin(clamp(r[6], -1, 1))):.1f} "
                  f"roll={math.degrees(math.atan2(r[7], r[8])):.1f} wp={spot.done} falls={spot.falls} "
                  f"cmd={spot.cmd_dist:.3f} refpitch={math.degrees(spot.pitch):.1f} "
                  f"v=({spot.vx:.2f},{spot.vy:.2f}) mv=({spot.mvx:.2f},{spot.mvy:.2f}) "
                  f"blocked={spot.blocked} steer={getattr(spot, 'dbg_steer', None)} halting={spot.halting} gait={next((k for k, v in GAITS.items() if v is spot.gait), '?')} "
                  f"wait={spot.wait:.2f} yaw={math.degrees(spot.myaw):.0f} w={spot.w:.2f}", flush=True)
            if os.environ.get("SAR_SPOT_CONTACTS"):
                r = spot.rot
                touch = []
                for c in spot.node.getContactPoints(True):
                    d = (c.point[0] - spot.mx, c.point[1] - spot.my, c.point[2] - spot.mz)
                    touch.append((round(r[0] * d[0] + r[3] * d[1] + r[6] * d[2], 2),
                                  round(r[1] * d[0] + r[4] * d[1] + r[7] * d[2], 2),
                                  round(r[2] * d[0] + r[5] * d[1] + r[8] * d[2], 2)))
                want = {n[0] + n.split()[1][0]: [round(v, 2) for v in spot.to_body(f["at"])]
                        for n, f in spot.feet.items()}
                print(f"CON phase={spot.phase} turn={spot.gait.get('groups', ['-'] * 9)[spot.turn]} lean=({spot.lean[0]:.2f},{spot.lean[1]:.2f}) "
                      f"swing={[n for n, f in spot.feet.items() if f['swing']]} "
                      f"touch={sorted(set(touch))} want={want}", flush=True)
        if SHOTS and me == "g1" and sup.getTime() >= next_shot:
            next_shot = sup.getTime() + SHOT_EVERY
            os.makedirs(SHOTS, exist_ok=True)
            sup.exportImage(os.path.join(SHOTS, f"spot_{shot_n:03d}.jpg"), 80)
            shot_n += 1
        over = TIME_LIMIT and sup.getTime() >= TIME_LIMIT
        if demo and (over or (spot.done >= len(spot.path) and hold[1] <= 0 and os.environ.get("SAR_SPOT_QUIT"))):
            print("RESULT " + json.dumps(spot.result()), flush=True)
            if os.environ.get("SAR_SPOT_RESULT"):
                with open(os.environ["SAR_SPOT_RESULT"], "w") as f:
                    json.dump(spot.result(), f)
            sup.simulationQuit(0)
            break


main()
