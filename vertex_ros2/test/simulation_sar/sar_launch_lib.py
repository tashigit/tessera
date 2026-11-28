"""Launch actions shared by sar.launch.py and the launch tests: the world
node and the eight agents, in two tiers of one committee.

  ground robots   vertex_node + sar_agent: consensus through Tessera, on ROS 2
  drones          sar_drone, which runs drone_peer: the Vertex engine linked
                  directly, with no ROS and no Tessera

Every agent is a peer of every other, whichever tier it is in."""

import json
import os
import tempfile

from launch.actions import ExecuteProcess
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))
PEERS_PATH = os.path.join(HERE, "fixtures", "peers_sar.json")
AGENT = os.path.join(HERE, "nodes", "sar_agent.py")
DRONE = os.path.join(HERE, "nodes", "sar_drone.py")
WORLD = os.path.join(HERE, "nodes", "sar_world_node.py")
DRONE_PEER = os.path.join(HERE, "drone_peer", "target", "debug", "drone_peer")
AIR_PORT = 48641

AGENTS = ["a1", "a2", "a3", "b1", "b2", "b3", "g1", "g2"]
ROBOTS = [a for a in AGENTS if a.startswith("g")]      # the Tessera tier


def load_peers():
    with open(PEERS_PATH) as f:
        peers = json.load(f)
    assert len(peers) >= len(AGENTS), "need 8 peers. Run fixtures/gen_peers_sar.sh"
    return peers[:len(AGENTS)]


def _secret_key_file(secret, tmpdir, name):
    # A key file, not the base58 parameter: a declared parameter is readable
    # by any DDS participant, and the file form keeps only a path there.
    path = os.path.join(tmpdir, f"{name}.key")
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, "w") as f:
        f.write(secret)
    return path


def fleet_actions(peers, seed=1, time_scale=1.0, faults=None, victims=3, spread_prob=0.0):
    faults = faults or {}
    keydir = tempfile.mkdtemp(prefix="vertex_sar_keys_")
    actions = [Node(
        executable=WORLD, name="sar_world",
        parameters=[{"seed": seed, "victims": victims, "spread_prob": float(spread_prob),
                     "time_scale": float(time_scale), "air_port": AIR_PORT}],
        output="screen")]
    for i, (agent, me) in enumerate(zip(AGENTS, peers)):
        ns = f"/{agent}"
        specs = [f"{p['public']}@{p['addr']}" for j, p in enumerate(peers) if j != i]
        if agent not in ROBOTS:
            cmd = ["python3", "-u", DRONE, "--id", agent, "--bind", me["addr"],
                   "--key-file", _secret_key_file(me["secret"], keydir, agent),
                   "--world", f"127.0.0.1:{AIR_PORT}", "--time-scale", str(float(time_scale)),
                   "--faults", json.dumps(faults.get(agent, {})), "--peer-bin", DRONE_PEER]
            for spec in specs:
                cmd += ["--peer", spec]
            actions.append(ExecuteProcess(cmd=cmd, name=f"sar_drone_{agent}", output="screen"))
            continue
        actions.append(Node(
            package="vertex_ros2", executable="vertex_node", name=f"vertex_{agent}",
            remappings=[(f"/vertex/{t}", f"{ns}/vertex/{t}")
                        for t in ("tx", "event", "sync_point", "status", "transition")]
                      + [("/vertex/lifecycle/state", f"{ns}/vertex/lifecycle/state")],
            parameters=[{
                "vertex.bind_address": me["addr"],
                "vertex.secret_key_path": _secret_key_file(me["secret"], keydir, agent),
                "vertex.peers": specs,
                "options.heartbeat_us": 50000,
            }],
            output="screen"))
        actions.append(Node(
            executable=AGENT, name="sar_agent", namespace=ns,
            parameters=[{"agent_id": agent, "time_scale": float(time_scale),
                         "faults_json": json.dumps(faults.get(agent, {}))}],
            output="screen"))
    return actions
