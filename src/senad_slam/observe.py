"""Read-only on-device endurance monitor. Emits one JSON record per minute."""
import argparse
from collections import Counter
import json
import math
import os
import time

import rclpy
from std_msgs.msg import String

parser = argparse.ArgumentParser()
parser.add_argument("--pid", type=int, required=True, help="PID of senad_node")
parser.add_argument("--hours", type=float, default=168.)
args = parser.parse_args()
rclpy.init()
node = rclpy.create_node("senad_endurance")
states = Counter()
durations = []


def receive(msg):
    data = json.loads(msg.data)
    states[data["state"]] += 1
    if data["state"] not in {"WAITING_FOR_POSE", "STALE", "UNVERIFIED"}:
        durations.append(data["frontend_ms"])


def process():
    with open(f"/proc/{args.pid}/stat", encoding="utf-8") as stream:
        fields = stream.read().rsplit(")", 1)[1].split()
    cpu = (int(fields[11]) + int(fields[12])) / os.sysconf("SC_CLK_TCK")
    rss = int(fields[21]) * os.sysconf("SC_PAGE_SIZE") / 1048576
    return fields[19], cpu, rss


subscription = node.create_subscription(String, "senad/status", receive, 100)
identity, baseline, _ = process()
start = mark = time.monotonic()
try:
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=.5)
        now = time.monotonic()
        finished = now - start >= args.hours * 3600
        if now - mark < 60 and not finished:
            continue
        pid_start, cpu, rss = process()
        if pid_start != identity:
            raise SystemExit("PID changed")
        durations.sort()
        print(json.dumps(dict(
            unix=time.time(), seconds=now-start, states=dict(states), rss_mib=rss,
            cpu_cores=(cpu-baseline)/(now-mark),
            frontend_p95_ms=durations[math.ceil(.95*len(durations))-1] if durations else None,
            missing_status=not states,
        )), flush=True)
        baseline, mark = cpu, now
        states.clear()
        durations.clear()
        if finished:
            break
finally:
    node.destroy_node()
    rclpy.shutdown()
