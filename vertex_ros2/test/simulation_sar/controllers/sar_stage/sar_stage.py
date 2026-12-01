"""sar_stage: the Webots stage hand for the search and rescue simulation.

One supervisor moves every actor in worlds/plaza_stage.wbt: the eight agent
bodies, their markers, the victims and the fire. It reads the scene from
/sar/world over rosbridge (the world node in the container publishes it) and
places each node where the scene says it is. It sends back where each
drone body really is on /sar/bodies, since those fly themselves.

The drones' motion and all sensing but the ground robots' are computed in
the container, and Webots shows them in the real building. The drone bodies
are the stock Mavic 2 PRO and Crazyflie models with no controller of their
own. The two Spots are not moved from here: each walks itself with
controllers/sar_spot, and only its marker is placed. Nothing here takes
part in consensus.

Launch Webots from a terminal so this runs under the python3 that has
websocket-client (pip install websocket-client).

Environment:
    WEBOTS_ROSBRIDGE_URL   default ws://localhost:9090
    SAR_STAGE_SHOTS        a directory. If set, a screenshot is saved there
                           every SAR_STAGE_SHOT_EVERY seconds (default 15)
"""

import json
import math
import os
import threading
import time

from controller import Supervisor

try:
    import websocket  # websocket-client
except ImportError:  # pragma: no cover
    websocket = None

URL = os.environ.get("WEBOTS_ROSBRIDGE_URL", "ws://localhost:9090")
SHOTS = os.environ.get("SAR_STAGE_SHOTS")
SHOT_EVERY = float(os.environ.get("SAR_STAGE_SHOT_EVERY", "15"))

AGENTS = ["a1", "a2", "a3", "b1", "b2", "b3", "g1", "g2"]
REST_Z = {"a": 0.07, "b": 0.02, "g": 0.62}     # body origin above its feet
MARK_ABOVE = {"a": 0.35, "b": 0.3, "g": 0.75}
HIDDEN = -100.0
PLACE = os.environ.get("SAR_STAGE_PLACE") == "1"    # move the drone bodies by hand, as before they flew
PLACE_NEAR = 1.6          # metres outside the outline within which a drone's body is placed, not flown
with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "worlds", "plaza_site.json")) as _f:
    SITE = json.load(_f)["footprint"]
TRACE = int(os.environ.get("SAR_STAGE_TRACE", "0"))   # print each placed body every this many steps
BACK_GAP = 0.25           # metres: a body this little past its place waits for it, and does not step back
FOLLOW_AHEAD = 0.4        # seconds past its last telling a body is run on at its speed
FOLLOW_EASE = 0.15        # seconds over which the body eases onto where it should be
FOLLOW_FAST = 4.0         # m/s: a place that moved faster than this jumped
LOST_FAR = 1.5            # metres from its place at which a drone's body counts as lost
LOST_FOR = 3.0            # and seconds it has to be that far before it is put back
STEADY_FOR = 1.0          # seconds a body put back is held in its place before it flies on
CARRY_BACK = 0.4          # a carried victim lies this far back from the middle of the robot
SPAN = {"a": 0.28, "b": 0.07}   # metres from a drone's middle to its propeller tips
TOUCH_Z = 0.15            # metres apart in height within which two bodies that overlap in plan touch
NEAR_MARGIN = 0.3         # metres past touching in plan that is still a near miss
NEAR_Z = 0.6              # and metres apart in height
BODIES_EVERY = 0.1        # seconds between sending where the drone bodies are


class Scene:
    """The latest /sar/world message, kept fresh by a background thread."""

    def __init__(self):
        self.latest = None
        self.connected = False
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while True:
            try:
                ws = websocket.create_connection(URL, timeout=5)
                ws.send(json.dumps({"op": "subscribe", "topic": "/sar/world",
                                    "type": "std_msgs/msg/String",
                                    "throttle_rate": 100, "queue_length": 1}))
                self.connected = True
                print(f"sar_stage: connected to {URL}", flush=True)
                while True:
                    msg = json.loads(ws.recv())
                    if msg.get("op") == "publish":
                        self.latest = json.loads(msg["msg"]["data"])
            except Exception as e:  # rosbridge not up yet, or it went away
                if self.connected:
                    print(f"sar_stage: lost rosbridge ({e}), retrying", flush=True)
                self.connected = False
                time.sleep(2.0)


class Bodies:
    """Sends where every drone body really is on /sar/bodies, for the world
    node to tell each drone. Its own connection, so a send from the step
    loop never waits on the scene's."""

    def __init__(self):
        self.ws = None
        self.next_try = 0.0

    def send(self, at):
        if self.ws is None:
            if time.monotonic() < self.next_try:
                return
            try:
                self.ws = websocket.create_connection(URL, timeout=1)
                self.ws.send(json.dumps({"op": "advertise", "topic": "/sar/bodies",
                                         "type": "std_msgs/msg/String"}))
            except Exception:
                self.ws, self.next_try = None, time.monotonic() + 2.0
                return
        try:
            self.ws.send(json.dumps({"op": "publish", "topic": "/sar/bodies",
                                     "msg": {"data": json.dumps(at, separators=(",", ":"))}}))
        except Exception:
            self.ws, self.next_try = None, time.monotonic() + 2.0


def main():
    sup = Supervisor()
    step = int(sup.getBasicTimeStep())
    if websocket is None:
        print("sar_stage: websocket-client is not installed for this python3. "
              "Run: pip install websocket-client", flush=True)
        while sup.step(step) != -1:
            pass
        return
    scene = Scene()

    bodies = {a: sup.getFromDef(a.upper()) for a in AGENTS}
    marks = {a: sup.getFromDef("MARK_" + a.upper()) for a in AGENTS}
    victims = []
    while sup.getFromDef(f"VICTIM_{len(victims) + 1}") is not None:
        victims.append(sup.getFromDef(f"VICTIM_{len(victims) + 1}"))
    # Fire nodes are parked 100 m under their place.
    fires = {}
    root = sup.getRoot().getField("children")
    for i in range(root.getCount()):
        node = root.getMFNode(i)
        name = node.getDef()
        if name.startswith("FIRE_"):
            space = name[5:].replace("_", "-", 1)          # FIRE_F2_N1 -> F2-N1
            pos = node.getField("translation").getSFVec3f()
            fires[space] = (node, [pos[0], pos[1], pos[2] - HIDDEN], False)
    shown = {a: None for a in AGENTS}       # smoothed pose per agent
    follow = {}                             # agent -> its last told place, when, and how fast it has been moving
    moving = {}                             # agent -> the way its shown body was last moving
    lost = {a: 0.0 for a in AGENTS}         # seconds a drone's body has been far from its place
    resets = {a: 0 for a in AGENTS}
    steady = {}                             # drone -> the time it is held in its place until, after being put back
    held = {}                               # drones whose bodies are being placed
    waiting_said, next_shot, shot_n = False, 0.0, 0
    near_said = {}                          # pair of drones -> when it was last said they were close
    sender, next_send = Bodies(), 0.0

    while sup.step(step) != -1:
        s = scene.latest
        if s is None:
            if not waiting_said and sup.getTime() > 3.0:
                print("sar_stage: waiting for /sar/world. Start the container side: "
                      "docker compose run --rm --service-ports sim simsar", flush=True)
                waiting_said = True
            continue
        for p in s.get("agents", []):
            a = p["id"]
            if a not in bodies or bodies[a] is None:
                continue
            target = [p["x"], p["y"], p["z"], p["yaw"]]
            cur = shown[a] or target
            # Where it is now. Its place is told about five times a second,
            # and the link bunches the tellings: a jump of 0.4 m, then
            # nothing. Eased straight towards each telling, a body stops,
            # lurches and stops again. So it runs on at the speed its place
            # has been moving, by the mission's own clock, and eases onto
            # that.
            now = sup.getTime()
            f = follow.setdefault(a, {"at": target[:3], "stamp": s.get("t", now), "got": now, "v": (0.0, 0.0, 0.0)})
            stamp = s.get("t", now)
            if target[:3] != f["at"] and stamp - f["stamp"] >= 0.08:
                d = stamp - f["stamp"]
                new = [(b - c) / d for b, c in zip(target[:3], f["at"])]
                fast = math.sqrt(sum(c * c for c in new))
                if fast > FOLLOW_FAST:                      # a jump, not a flight: no speed to run on at
                    new = [0.0, 0.0, 0.0]
                f["v"] = tuple(0.5 * v + 0.5 * c for v, c in zip(f["v"], new))
                f["at"], f["stamp"], f["got"] = target[:3], stamp, now
            elif target[:3] != f["at"]:
                f["at"], f["got"] = target[:3], now
            elif now - f["got"] > 0.6:
                f["v"] = (0.0, 0.0, 0.0)                    # it has stopped
            ahead = min(FOLLOW_AHEAD, now - f["got"])
            want = [c + v * ahead for c, v in zip(f["at"], f["v"])] + [target[3]]
            if math.dist(want[:3], cur[:3]) > 2.0:
                cur = list(want)                             # put back, or a long jump: go straight there
            k = min(1.0, (step / 1000.0) / FOLLOW_EASE)
            dyaw = math.atan2(math.sin(want[3] - cur[3]), math.cos(want[3] - cur[3]))
            was = moving.get(a, (0.0, 0.0))
            gap = (want[0] - cur[0], want[1] - cur[1])
            if (math.hypot(*was) > 0.05 and gap[0] * was[0] + gap[1] * was[1] < 0 and math.hypot(*gap) < BACK_GAP):
                # A little past where it should be, after running on as its
                # place stopped or turned. It waits there for its place to
                # catch up rather than stepping back.
                k_xy = 0.0
            else:
                k_xy = k
            new = [cur[0] + gap[0] * k_xy, cur[1] + gap[1] * k_xy,
                   cur[2] + (want[2] - cur[2]) * k, cur[3] + dyaw * min(1.0, 2 * k)]
            dt_ = step / 1000.0
            v_now = ((new[0] - cur[0]) / dt_, (new[1] - cur[1]) / dt_)
            moving[a] = v_now if math.hypot(*v_now) > 0.05 else (was if k_xy == 0.0 else (0.0, 0.0))
            cur = new
            shown[a] = cur
            z = cur[2] + REST_Z[a[0]]
            if a[0] != "g":
                # A drone flies itself (controllers/sar_fly): nothing here
                # moves it. The marker rides over where the body really is.
                at = bodies[a].getPosition()
                off = math.dist(at, (target[0], target[1], target[2] + REST_Z[a[0]]))
                lost[a] = lost[a] + step / 1000.0 if off > LOST_FAR and p.get("status") != "crashed" else 0.0
                inside = (-PLACE_NEAR <= target[0] <= SITE[0] + PLACE_NEAR
                          and -PLACE_NEAR <= target[1] <= SITE[1] + PLACE_NEAR)
                # A body just put back is held in its place for a moment,
                # as one inside is: its controller clears what its loops
                # remember of the tumble, and it flies on from a hover.
                inside = inside or sup.getTime() < steady.get(a, 0.0)
                if inside:
                    # In the building and in its doors and windows the
                    # bodies are still placed, not flown: the flight
                    # controller does not yet hold a body to the few
                    # centimetres a doorway leaves it. Its propellers turn
                    # all the same.
                    bodies[a].getField("translation").setSFVec3f([cur[0], cur[1], z])
                    if TRACE and int(sup.getTime() / (step / 1000.0)) % TRACE == 0:
                        print(f"PLACED {a} t={sup.getTime():.3f} at=({cur[0]:.3f},{cur[1]:.3f},{cur[2]:.3f})", flush=True)
                    bodies[a].getField("rotation").setSFRotation([0, 0, 1, math.pi / 2])
                    bodies[a].resetPhysics()
                    lost[a] = 0.0
                    marks[a].getField("translation").setSFVec3f([cur[0], cur[1], z + MARK_ABOVE[a[0]]])
                    if held.get(a) is not True:
                        held[a] = True
                        bodies[a].getField("customData").setSFString("held")   # tell its controller
                    continue
                if held.get(a):
                    held[a] = False
                    bodies[a].getField("customData").setSFString("")
                if PLACE or lost[a] > LOST_FOR:
                    # The stand-in for a body that has fallen out of the
                    # air or been left far behind: put it back where the
                    # mission has it. Counted, and said out loud.
                    if not PLACE:
                        resets[a] += 1
                        print(f"sar_stage: {a} was {off:.1f} m from its place for {LOST_FOR:.0f} s. "
                              f"Put back, time {resets[a]}.", flush=True)
                    bodies[a].getField("translation").setSFVec3f([target[0], target[1], target[2] + REST_Z[a[0]]])
                    bodies[a].getField("rotation").setSFRotation([0, 0, 1, math.pi / 2])
                    bodies[a].resetPhysics()
                    lost[a] = 0.0
                    steady[a] = sup.getTime() + STEADY_FOR
                    at = bodies[a].getPosition()
                marks[a].getField("translation").setSFVec3f([at[0], at[1], at[2] + MARK_ABOVE[a[0]]])
                continue
            marks[a].getField("translation").setSFVec3f([cur[0], cur[1], z + MARK_ABOVE[a[0]]])
        # Two drone bodies that touch, or nearly do, said out loud with
        # where each one's mission place was, at most once a second a pair.
        now = sup.getTime()
        told = {p["id"]: p for p in s.get("agents", [])}
        air = [(a, bodies[a].getPosition()) for a in AGENTS if a[0] != "g" and bodies[a] is not None]
        air = [(a, at) for a, at in air if at[2] > 0.4]
        for i, (a, pa) in enumerate(air):
            for c, pc in air[i + 1:]:
                dh, dz = math.hypot(pa[0] - pc[0], pa[1] - pc[1]), abs(pa[2] - pc[2])
                if dh < SPAN[a[0]] + SPAN[c[0]] + NEAR_MARGIN and dz < NEAR_Z and now - near_said.get((a, c), -9) > 1.0:
                    near_said[(a, c)] = now
                    ta, tc = told.get(a, {}), told.get(c, {})
                    word = "TOUCH" if dh < SPAN[a[0]] + SPAN[c[0]] and dz < TOUCH_Z else "NEAR"
                    print(f"sar_stage: {word} {a} {c} t={s.get('t', 0):.1f} plan {dh:.2f} height {dz:.2f} "
                          f"bodies ({pa[0]:.2f},{pa[1]:.2f},{pa[2]:.2f}) ({pc[0]:.2f},{pc[1]:.2f},{pc[2]:.2f}) "
                          f"places ({ta.get('x', 0):.2f},{ta.get('y', 0):.2f},{ta.get('z', 0):.2f}) "
                          f"({tc.get('x', 0):.2f},{tc.get('y', 0):.2f},{tc.get('z', 0):.2f}) "
                          f"{ta.get('status')}/{tc.get('status')}", flush=True)
        if now >= next_send:
            next_send = now + BODIES_EVERY
            sender.send({a: [round(at[0], 3), round(at[1], 3), round(at[2] - REST_Z[a[0]], 3)]
                         for a in AGENTS if a[0] != "g" and bodies[a] is not None
                         for at in (bodies[a].getPosition(),)})
        for node, v in zip(victims, s.get("victims", [])):
            yaw = v.get("yaw", 0.0)
            # A carried victim rides behind the robot's cameras, so the robot
            # does not take its own load for something in its way.
            back = CARRY_BACK if v.get("carried_by") else 0.0
            node.getField("translation").setSFVec3f(
                [v["x"] + back * math.cos(yaw), v["y"] + back * math.sin(yaw), v["z"]])
            node.getField("rotation").setSFRotation([0, 0, 1, yaw])
        burning = s.get("burning", {})
        for space, (node, place, on) in fires.items():
            want = space in burning
            if want != on:
                z = place[2] if want else place[2] + HIDDEN
                node.getField("translation").setSFVec3f([place[0], place[1], z])
                fires[space] = (node, place, want)
        if SHOTS and sup.getTime() >= next_shot:
            next_shot = sup.getTime() + SHOT_EVERY
            os.makedirs(SHOTS, exist_ok=True)
            sup.exportImage(os.path.join(SHOTS, f"stage_{shot_n:03d}.jpg"), 85)
            shot_n += 1


main()
