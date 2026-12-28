"""Run inside a sourced ROS 2 workspace, on an isolated DDS domain."""
import json
from pathlib import Path
from rclpy.qos import QoSProfile, DurabilityPolicy
import math
import os
import subprocess
import tempfile
import time

if int(os.environ.get("ROS_DOMAIN_ID", "0")) != 91:
    raise SystemExit("Use isolated ROS_DOMAIN_ID=91, never a vehicle network")

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger, SetBool
from nav_msgs.msg import OccupancyGrid, Odometry
from tf2_msgs.msg import TFMessage

rclpy.init()
node = rclpy.create_node("senad_smoke")
scan = node.create_publisher(LaserScan, "scan", 5)
seed = node.create_publisher(PoseWithCovarianceStamped, "initialpose", 5)
states, frames, maps, odoms = [], set(), [], []
quality_maps, reports = [], []


def receive_status(msg):
    report = json.loads(msg.data)
    reports.append(report)
    states.append(report["state"])


subscriptions = [
    node.create_subscription(OccupancyGrid, "senad/map_conflicts", quality_maps.append,
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
    node.create_subscription(String, "senad/status", receive_status, 50),
    node.create_subscription(TFMessage, "tf", lambda m: frames.update(t.child_frame_id for t in m.transforms), 50),
    node.create_subscription(OccupancyGrid, "map", maps.append, 5),
    node.create_subscription(Odometry, "senad/odom", odoms.append, 5),
]


def wait(condition, timeout=6):
    end = time.monotonic() + timeout
    while not condition():
        if time.monotonic() > end:
            raise RuntimeError((states[-5:], frames, len(maps), len(odoms)))
        rclpy.spin_once(node, timeout_sec=.03)


def service(name, value=None):
    kind = Trigger if value is None else SetBool
    client = node.create_client(kind, "senad/" + name)
    assert client.wait_for_service(timeout_sec=4)
    future = client.call_async(kind.Request() if value is None else kind.Request(data=value))
    wait(future.done)
    result = future.result()
    node.destroy_client(client)
    return result


def feed(count):
    for _ in range(count):
        m = LaserScan()
        m.header.frame_id = "laser"
        m.header.stamp = node.get_clock().now().to_msg()
        m.angle_increment = math.pi / 180
        m.range_min, m.range_max = .1, 12.
        m.ranges = [3.5 + .4*math.sin(3*i*m.angle_increment) + .25*math.cos(7*i*m.angle_increment) for i in range(360)]
        scan.publish(m)
        end = time.monotonic() + .1
        wait(lambda: time.monotonic() > end)


def click():
    m = PoseWithCovarianceStamped()
    m.header.frame_id = "map"
    m.pose.pose.orientation.w = 1.
    m.pose.pose.position.x = .1
    seed.publish(m)
    wait(lambda: "UNVERIFIED" in states or "HARD_LOCAL" in states)


with tempfile.TemporaryDirectory() as root:
    ref = ""
    for mode in ["mapping", "resume", "localize"]:
        mapping = mode == "mapping"
        states.clear()
        proc = subprocess.Popen(["senad_node", "--ros-args", "-p", "save_root:="+root] +
                                ([] if mapping else ["-p", "resume_dir:="+str(Path(ref).parent)] if mode == "resume" else ["-p", "map_yaml:="+ref]))
        try:
            wait(lambda: scan.get_subscription_count() and seed.get_subscription_count())
            if mapping:
                feed(8)
                wait(lambda: "MAPPING" in states and len(frames) >= 2 and maps and odoms)
                snap = service("save")
                assert snap.success, snap.message
                ref = snap.message + "/map.yaml"
                # Synthetic mask with a known top-left cell and no map edits.
                image = Path(snap.message, "map.pgm").read_bytes()
                header, pixels = image.split(b"255\n", 1)
                Path(snap.message, "quality.pgm").write_bytes(
                    header + b"255\n" + bytes([0]) + bytes([254])*(len(pixels)-1))
                with open(ref, "a") as out:
                    out.write("conflict_image: quality.pgm\n")
            elif mode == "resume":
                feed(3)
                assert "VERIFY_RESUME" in states and "MAPPING" not in states
                assert not service("save").success
                feed(7)
                wait(lambda: "MAPPING" in states)
                again = service("save")
                assert again.success
                assert Path(again.message,"map.pgm").read_bytes() == image
            else:
                click()
                feed(16)
                wait(lambda: "TRACKING" in states)
                wait(lambda: bool(quality_maps))
                mask = quality_maps[-1]
                assert mask.data[-mask.info.width] == 100 and mask.data.count(100) == 1
                assert any(r["state"] == "TRACKING" and r["overlap_cells"] > 0 for r in reports)
                assert not service("save").success
                assert service("hard_next", True).success
                states.clear()
                click()
                feed(5)
                wait(lambda: "HARD_LOCAL" in states)
                assert all(r["conflict_cells"] == -1 for r in reports if r["state"] == "HARD_LOCAL")
                wait(lambda: "STALE" in states)
                assert service("global").success
                feed(24)
                wait(lambda: "TRACKING" in states)
            print("PASS", sorted(set(states)), frames, flush=True)
        finally:
            proc.terminate()
            proc.wait(timeout=5)
            wait(lambda: scan.get_subscription_count() == 0)
node.destroy_node()
rclpy.shutdown()
