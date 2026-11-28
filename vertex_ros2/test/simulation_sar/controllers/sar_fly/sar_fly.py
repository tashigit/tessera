"""sar_fly: one drone's body in Webots, flown under physics.

The drone's brain (nodes/sar_brain.py, in the container) decides where the
drone should be. This controller flies the body there: it reads the body's
own position, attitude and turn rates, and sets the speed of the four
propellers. Nothing places the body. It stays up by the thrust of its
propellers and goes where it tilts.

Two airframes, each with the mixer and the gains of the controller Webots
ships for it: the DJI Mavic 2 PRO and the Bitcraze Crazyflie. On top of
that sits one position loop: from where the body is to where it should be,
a speed to fly at, and from that a tilt.

Where it should be comes from /sar/world over rosbridge, the same scene the
stage reads. For a trial with no mission it flies a route given in the
environment instead.

Environment:
    WEBOTS_ROSBRIDGE_URL   default ws://localhost:9090
    SAR_FLY_ROUTE          "x,y,z;x,y,z;..." to fly with no mission, at SAR_FLY_SPEED m/s
    SAR_FLY_SPEED          default 1.0
    SAR_FLY_RESULT         a file to write how well it kept to the route, then quit
    SAR_FLY_DEBUG          print a line every this many steps
    FLY_<NAME>             any gain below, by name
"""

import json
import random
import math
import os
import threading
import time

from controller import Robot

try:
    import websocket  # websocket-client
except ImportError:  # pragma: no cover
    websocket = None

URL = os.environ.get("WEBOTS_ROSBRIDGE_URL", "ws://localhost:9090")


def _T(name, default):
    return float(os.environ.get("FLY_" + name, default))


def clamp(v, lo, hi):
    return min(max(v, lo), hi)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# The position loop, the same for both airframes.
POS_P = _T("POS_P", 1.2)          # 1/s: speed asked for per metre it is from its place
SPEED_MOST = _T("SPEED_MOST", 2.5)   # m/s it asks for at most
YAW_P = _T("YAW_P", 1.0)
ACCEL = _T("ACCEL", 3.0)          # m/s2 the speed it asks of itself may change by
Z_RATE = _T("Z_RATE", 1.5)        # 1/s: rate of climb asked for per metre it is from its height
CLIMB_MOST = _T("CLIMB_MOST", 1.5)
SINK_MOST = _T("SINK_MOST", 1.0)     # m/s, the fastest it comes down
LAND_SINK = _T("LAND_SINK", 0.25)    # and the fastest it comes onto the ground
TOLD_APART = 0.08                    # seconds between two tellings of its place for them to give its speed
PLACE_FAST = 2.5                     # m/s, the fastest the place it follows is taken to move
OFF_GROUND = _T("OFF_GROUND", 0.4)   # metres up before it starts to move across
IDLE = _T("IDLE", 0.6)            # the part of its hover speed the propellers idle at on the ground
LAND_UNDER = _T("LAND_UNDER", 0.45)  # a place this low is the ground: propellers idle

# Mavic 2 PRO. The mixer and the attitude gains are Webots' own.
M_THRUST = _T("M_THRUST", 68.5)   # rad/s of the propellers at which it hovers
M_ROLL_P = _T("M_ROLL_P", 30.0)   # the same as for pitch: with more, it rocks itself over flying sideways
M_PITCH_P = _T("M_PITCH_P", 30.0)
M_VEL_P = _T("M_VEL_P", 0.3)     # radians of tilt per m/s of speed it lacks
M_VEL_D = _T("M_VEL_D", 0.0)
M_TILT_MOST = _T("M_TILT_MOST", 0.35)
M_Z_P = _T("M_Z_P", 6.0)          # rad/s of the propellers per m/s of climb it lacks
M_Z_I = _T("M_Z_I", 2.0)
M_UP_MOST = _T("M_UP_MOST", 8.0)  # the most it adds to or takes from the hover speed for height
M_YAW = _T("M_YAW", 2.0)
M_RATE = _T("M_RATE", 4.0)        # how hard it damps its own roll and pitch rates

# Crazyflie. The loops are those of Webots' pid_controller, with gains found
# for this world's 16 ms step and for flying a route at speed.
C_VEL_P = _T("C_VEL_P", 1.0)      # radians of tilt per m/s of speed it lacks
C_VEL_D = _T("C_VEL_D", 0.2)
C_TILT_RATE = _T("C_TILT_RATE", 1.5)    # rad/s the tilt it asks for may change by
C_LIFT_RATE = _T("C_LIFT_RATE", 20.0)   # rad/s per second the lift may change by
C_TILT_MOST = _T("C_TILT_MOST", 0.25)   # and the most it tilts: Webots' loops ask for more than a body can hold
C_ATT_P = _T("C_ATT_P", 1.5)
C_ATT_D = _T("C_ATT_D", 0.3)
C_YAW_P = _T("C_YAW_P", 1.0)
C_Z_P = _T("C_Z_P", 10.0)
C_Z_I = _T("C_Z_I", 5.0)
C_LIFT_LEAST = _T("C_LIFT_LEAST", 0.9)   # the least lift in flight, as a part of the hover speed
C_THRUST = _T("C_THRUST", 48.0)
C_SPEED_MOST = _T("C_SPEED_MOST", 2.5)


class Scene:
    """Where the brain wants this drone, from the latest /sar/world."""

    def __init__(self, me):
        self.me, self.want = me, None
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while True:
            try:
                ws = websocket.create_connection(URL, timeout=5)
                ws.send(json.dumps({"op": "subscribe", "topic": "/sar/world",
                                    "type": "std_msgs/msg/String",
                                    "throttle_rate": 50, "queue_length": 1}))
                while True:
                    msg = json.loads(ws.recv())
                    if msg.get("op") != "publish":
                        continue
                    scene = json.loads(msg["msg"]["data"])
                    for a in scene.get("agents", []):
                        if a.get("id") == self.me:
                            self.want = (a["x"], a["y"], a["z"], a.get("status") == "crashed", scene.get("t"))
            except Exception:
                time.sleep(2.0)


class Place:
    """Where the drone should be right now, from what it was last told. Its
    place is told a few times a second, unevenly. Between two tellings it
    has moved on, so the drone flies to where it will be by now."""

    def __init__(self):
        self.last, self.vel = None, (0.0, 0.0, 0.0)

    def now(self, t, told, stamp=None):
        """`told` is the latest place it was given, and `stamp` the
        mission's own time for it, if it gave one. Returns (place, speed)."""
        when = t if stamp is None else stamp
        if self.last is None:
            self.last = (t, told, when)
        elif told != self.last[1] and when - self.last[2] >= TOLD_APART:
            # Its speed is the distance between two tellings over the time
            # between them by the mission's clock, not by when they got
            # here: the link bunches them and holds them up, and a speed
            # worked out from that jumps about. Two that come one on the
            # heels of the other say nothing. And no place moves faster
            # than a drone flies.
            d = when - self.last[2]
            new = tuple((b - a) / d for a, b in zip(self.last[1], told))
            fast = math.sqrt(sum(c * c for c in new))
            if fast > PLACE_FAST:
                new = tuple(c * PLACE_FAST / fast for c in new)
            self.vel = tuple(0.5 * v + 0.5 * c for v, c in zip(self.vel, new))
            self.last = (t, told, when)
        elif t - self.last[0] > 0.6:
            self.vel = (0.0, 0.0, 0.0)
        ahead = min(0.4, t - self.last[0])
        return tuple(p + v * ahead for p, v in zip(self.last[1], self.vel)), self.vel


class Body:
    def __init__(self):
        self.robot = Robot()
        r = self.robot
        self.dt = int(r.getBasicTimeStep())
        self.me = r.getName()
        self.mavic = r.getDevice("front left propeller") is not None
        names = (("inertial unit", "gps", "gyro") if self.mavic else ("inertial_unit", "gps", "gyro"))
        self.imu, self.gps, self.gyro = (r.getDevice(n) for n in names)
        for d in (self.imu, self.gps, self.gyro):
            d.enable(self.dt)
        prop = (("front left propeller", "front right propeller", "rear left propeller", "rear right propeller")
                if self.mavic else ("m1_motor", "m2_motor", "m3_motor", "m4_motor"))
        self.props = [r.getDevice(n) for n in prop]
        for m in self.props:
            m.setPosition(float("inf"))
            m.setVelocity(0.0)
        self.last = None                 # position a step ago, for its speed
        self.zi = 0.0
        self.past = [0.0] * 5            # the Crazyflie loops' last errors
        self.yaw_hold = None
        self.ask = [0.0, 0.0]            # the speed over the ground it is asking of itself
        self.tilt, self.lift = [0.0, 0.0], 0.0

    # ---- the two airframes ----
    def _mavic(self, tilt_f, tilt_l, up, yaw_rate, roll, pitch, gyro):
        """Tilt forward and to the left in radians, a lift in rad/s of the
        propellers, a turn. Webots' mixer: pitch down goes forward."""
        roll_in = M_ROLL_P * clamp(roll + tilt_l, -1, 1) + M_RATE * gyro[0]
        pitch_in = M_PITCH_P * clamp(pitch - tilt_f, -1, 1) + M_RATE * gyro[1]
        yaw_in = M_YAW * yaw_rate
        base = M_THRUST + up
        fl = base - yaw_in + pitch_in - roll_in
        fr = base + yaw_in + pitch_in + roll_in
        rl = base + yaw_in - pitch_in - roll_in
        rr = base - yaw_in - pitch_in + roll_in
        for m, v in zip(self.props, (fl, -fr, -rl, rr)):
            m.setVelocity(clamp(v, -576, 576))

    def _crazyflie(self, vf, vl, want_vf, want_vl, alt_cmd, yaw_rate, roll, pitch, gyro, dt):
        """Webots' Crazyflie controller: a speed over the ground to a tilt,
        a tilt to the propellers."""
        # Webots' own loops, as they are. What keeps a change in what is
        # asked from kicking the propellers is that the speed asked for
        # changes smoothly (ACCEL), not these.
        ef, el = want_vf - vf, want_vl - vl
        want_pitch = clamp(C_VEL_P * ef + C_VEL_D * (ef - self.past[0]) / dt, -C_TILT_MOST, C_TILT_MOST)
        want_roll = clamp(-C_VEL_P * el - C_VEL_D * (el - self.past[1]) / dt, -C_TILT_MOST, C_TILT_MOST)
        # The tilt asked for and the lift both change smoothly. The motors
        # take time to change speed, and while all four are racing to a new
        # lift they have nothing left to steer with.
        t = C_TILT_RATE * dt
        self.tilt = [a + clamp(w - a, -t, t) for a, w in zip(self.tilt, (want_pitch, want_roll))]
        want_pitch, want_roll = self.tilt
        self.lift += clamp(alt_cmd - self.lift, -C_LIFT_RATE * dt, C_LIFT_RATE * dt)
        alt_cmd = self.lift
        ep, er = want_pitch - pitch, want_roll - roll
        roll_cmd = C_ATT_P * clamp(er, -1, 1) + C_ATT_D * (er - self.past[3]) / dt
        pitch_cmd = -C_ATT_P * clamp(ep, -1, 1) - C_ATT_D * (ep - self.past[2]) / dt
        yaw_cmd = C_YAW_P * clamp(yaw_rate - gyro[2], -1, 1)
        self.past[:4] = [ef, el, ep, er]
        m = (alt_cmd - roll_cmd + pitch_cmd + yaw_cmd, alt_cmd - roll_cmd - pitch_cmd - yaw_cmd,
             alt_cmd + roll_cmd - pitch_cmd + yaw_cmd, alt_cmd + roll_cmd + pitch_cmd - yaw_cmd)
        self.mix = (round(alt_cmd, 1), round(roll_cmd, 2), round(pitch_cmd, 2), round(want_roll, 2), round(want_pitch, 2))
        for p, v, sign in zip(self.props, m, (-1, 1, -1, 1)):
            p.setVelocity(sign * clamp(v, 0, 600))

    # ---- one step ----
    def fly(self, want, vel=(0.0, 0.0, 0.0)):
        """Fly towards the place `want` (x, y, z), which is itself moving at
        `vel`. Returns where the body is."""
        dt = self.dt / 1000.0
        x, y, z = self.gps.getValues()
        roll, pitch, yaw = self.imu.getRollPitchYaw()
        gyro = self.gyro.getValues()
        if self.last is None or any(math.isnan(v) for v in (x, y, z)):
            self.last = (x, y, z)
            return x, y, z
        vx, vy, vz = ((x - self.last[0]) / dt, (y - self.last[1]) / dt, (z - self.last[2]) / dt)
        self.last = (x, y, z)
        if self.yaw_hold is None:
            self.yaw_hold = yaw
        if self.robot.getCustomData() == "held":
            # The stage is holding this body in place (inside the building).
            # The propellers turn at their hover speed, and everything the
            # loops remember is cleared, so it flies off cleanly when it is
            # let go.
            hover = M_THRUST if self.mavic else C_THRUST
            for m, sign in zip(self.props, (1, -1, -1, 1) if self.mavic else (-1, 1, -1, 1)):
                m.setVelocity(sign * hover)
            self.zi, self.lift, self.ask, self.tilt = 0.0, hover, [0.0, 0.0], [0.0, 0.0]
            self.past = [0.0] * 5
            return x, y, z
        if want is None or (want[2] < LAND_UNDER and z < LAND_UNDER + 0.15):
            # On the ground, and meant to be. With a mission on, the
            # propellers idle, so it lifts as soon as it is asked to.
            idle = 0.0 if want is None else IDLE * (M_THRUST if self.mavic else C_THRUST)
            for m, sign in zip(self.props, (1, -1, -1, 1) if self.mavic else (-1, 1, -1, 1)):
                m.setVelocity(sign * idle)
            self.zi, self.lift = 0.0, idle
            self.ask = [0.0, 0.0]
            return x, y, z
        most = SPEED_MOST if self.mavic else C_SPEED_MOST
        wx = vel[0] + POS_P * (want[0] - x)
        wy = vel[1] + POS_P * (want[1] - y)
        n = math.hypot(wx, wy)
        if n > most:
            wx, wy = wx * most / n, wy * most / n
        if z < OFF_GROUND:
            # Still on the ground or barely off it: straight up first. A
            # body that tilts with its feet on the ground tips over.
            wx = wy = 0.0
            vx = vy = 0.0
        # The speed it asks of itself changes no faster than it can follow.
        step = ACCEL * dt
        self.ask = [a + clamp(w - a, -step, step) for a, w in zip(self.ask, (wx, wy))]
        wx, wy = self.ask
        c, s = math.cos(yaw), math.sin(yaw)
        want_f, want_l = c * wx + s * wy, -s * wx + c * wy       # in the body's own frame
        vf, vl = c * vx + s * vy, -s * vx + c * vy
        yaw_rate = clamp(YAW_P * wrap(self.yaw_hold - yaw), -1, 1)
        ez = want[2] - z
        # Height: a rate of climb for how far it is from its height, and a
        # lift for the rate it lacks. The slow term builds only when it is
        # nearly there, so a long climb does not wind it up.
        if abs(ez) < 0.4:
            self.zi = clamp(self.zi + ez * dt, -2, 2)
        # It comes down no faster than SINK_MOST, however fast its place
        # does: a body let fall has nothing to steer with, and no height
        # left to catch itself in.
        # And slower still near the ground: one that drops onto it tips over.
        sink = min(SINK_MOST, LAND_SINK + 0.5 * max(0.0, z - 0.3))
        climb = max(-sink, clamp(Z_RATE * ez, -CLIMB_MOST, CLIMB_MOST) + vel[2])
        if self.mavic:
            tilt_f = clamp(M_VEL_P * (want_f - vf), -M_TILT_MOST, M_TILT_MOST)
            tilt_l = clamp(M_VEL_P * (want_l - vl), -M_TILT_MOST, M_TILT_MOST)
            up = clamp(M_Z_P * (climb - vz), -M_UP_MOST, M_UP_MOST) + M_Z_I * self.zi
            self._mavic(tilt_f, tilt_l, up, yaw_rate - gyro[2], roll, pitch, gyro)
        else:
            # The lift never goes below a part of the hover speed: the
            # propellers steer by their differences, and at no speed there
            # are none.
            alt = max(C_LIFT_LEAST * C_THRUST, C_Z_P * (climb - vz) + C_Z_I * self.zi + C_THRUST)
            self._crazyflie(vf, vl, want_f, want_l, alt, yaw_rate, roll, pitch, gyro, dt)
        self.dbg = (f"rpy=({roll:.2f},{pitch:.2f},{yaw:.2f}) v=({vf:.2f},{vl:.2f},{vz:.2f}) "
                    f"want_v=({want_f:.2f},{want_l:.2f},{climb:.2f}) mix={getattr(self, 'mix', '')}")
        return x, y, z


def main():
    body = Body()
    r, step = body.robot, body.dt
    route = os.environ.get("SAR_FLY_ROUTE")
    debug = int(os.environ.get("SAR_FLY_DEBUG", "0"))
    if route:
        pts = [tuple(float(v) for v in p.split(",")) for p in route.split(";")]
        speed = float(os.environ.get("SAR_FLY_SPEED", "1.0"))
        # The route is given from where the body starts, so two drones in
        # one trial fly the same shape side by side.
        r.step(step)
        r.step(step)
        x0, y0, _ = body.gps.getValues()
        pts = [(x0 + p[0], y0 + p[1], p[2]) for p in pts]
        at, i, errs, n, done_at, v = list(pts[0]), 1, [], 0, None, 0.0
        # SAR_FLY_TOLD=seed: the place reaches the body as it does in a
        # mission: five times a second, each telling held up by up to 0.15 s.
        told_seed = os.environ.get("SAR_FLY_TOLD")
        rng = random.Random(int(told_seed)) if told_seed else None
        place, told, next_told, sent, stamp = Place(), tuple(pts[0]), 0.0, [], 0.0
        while r.step(step) != -1:
            dt = step / 1000.0
            vel = (0.0, 0.0, 0.0)
            if i < len(pts):
                # The place moves as the brain's does: it gains and loses
                # speed at 2 m/s2 and slows to a walk for each corner.
                d = math.dist(at, pts[i])
                v = min(speed, v + 2.0 * dt, math.sqrt(0.09 + 4.0 * d))
                if d <= v * dt:
                    at, i = list(pts[i]), i + 1
                else:
                    vel = tuple((b - a) / d * v for a, b in zip(at, pts[i]))
                    at = [a + w * dt for a, w in zip(at, vel)]
            elif done_at is None:
                done_at = r.getTime()
            if rng is not None:
                if r.getTime() >= next_told:
                    # Stamped when it was true, and held up on the way.
                    sent.append((r.getTime() + rng.uniform(0.0, 0.15), tuple(round(c, 2) for c in at), r.getTime()))
                    next_told = r.getTime() + 0.2
                while sent and sent[0][0] <= r.getTime():
                    _, told, stamp = sent.pop(0)
                x, y, z = body.fly(*place.now(r.getTime(), told, stamp))
            else:
                x, y, z = body.fly(tuple(at), vel)
            n += 1
            if r.getTime() > 3.0:
                errs.append(math.dist((x, y, z), at))
            if debug and n % debug == 0:
                print(f"FLY {body.me} t={r.getTime():.2f} at=({x:.2f},{y:.2f},{z:.2f}) "
                      f"want=({at[0]:.2f},{at[1]:.2f},{at[2]:.2f}) err={math.dist((x, y, z), at):.2f} "
                      f"{getattr(body, 'dbg', '')}", flush=True)
            if done_at is not None and r.getTime() - done_at > 3.0:
                break
        out = os.environ.get("SAR_FLY_RESULT")
        if out and errs:
            with open(f"{out}.{body.me}", "w") as f:
                json.dump({"me": body.me, "mean": round(sum(errs) / len(errs), 3), "worst": round(max(errs), 3),
                           "end": round(errs[-1], 3), "time": round(r.getTime(), 1)}, f)
        return
    scene = Scene(body.me)
    place, vel, n = Place(), (0.0, 0.0, 0.0), 0
    worst, total, count = 0.0, 0.0, 0
    while r.step(step) != -1:
        w = scene.want
        if w is not None and w[3]:
            w = None                      # the world says it has crashed: propellers off
        tgt = None
        if w is not None:
            tgt, vel = place.now(r.getTime(), w[:3], w[4])
        x, y, z = body.fly(tgt, vel)
        n += 1
        if tgt is not None:
            e = math.dist((x, y, z), tgt)
            worst, total, count = max(worst, e), total + e, count + 1
        if debug and n % debug == 0 and tgt is not None:
            print(f"FLY {body.me} t={r.getTime():.2f} at=({x:.2f},{y:.2f},{z:.2f}) "
                  f"want=({tgt[0]:.2f},{tgt[1]:.2f},{tgt[2]:.2f}) err={e:.2f} "
                  f"mean={total / count:.2f} worst={worst:.2f} {getattr(body, 'dbg', '')}", flush=True)
            worst = 0.0


main()
