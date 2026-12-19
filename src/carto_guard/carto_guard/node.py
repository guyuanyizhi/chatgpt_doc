"""ROS 2 adapter. One bounded search worker, all state transitions on executor."""

from collections import deque
from concurrent.futures import ThreadPoolExecutor
import json
import math
import time

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, OccupancyGrid
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformException

from .core import transform as transform_point
from .core import (
    Grid,
    Guard,
    RecoveryInterlock,
    close,
    Audit,
    RollingGrid,
    combined_state,
    HARD_STATES,
    valid_result,
)


def planar(t):
    q = t.rotation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return np.array([t.translation.x, t.translation.y, yaw])


def stamp(msg):
    return Time.from_msg(msg.header.stamp).nanoseconds


class Monitor(Node):
    def __init__(self):
        super().__init__("carto_guard")
        self.grid = Grid.load(self.declare_parameter("map_yaml", "").value)
        self.tracking = self.declare_parameter("tracking_frame", "imu_link").value
        self.frame = self.declare_parameter("map_frame", "map").value
        self.auto = self.declare_parameter("auto_reset", False).value
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)
        self.guard = Guard()
        self.frontend = "UNAVAILABLE"
        self.frontend_time = -1e9
        self.create_subscription(
            String, "localization/frontend_state", self.on_frontend, 1
        )
        self.audit_job = None
        self.audit = Audit()
        self.next_audit = 0.0
        self.odom_frame = self.declare_parameter("odom_frame", "odom").value
        self.rolling = RollingGrid()
        self.local_grid = self.create_publisher(
            OccupancyGrid, "localization/short_term_map", 1
        )
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.future = self.still_since = None
        self.scans = deque(maxlen=100)
        self.last_scan = self.last_odom = -1
        self.interlock = RecoveryInterlock()
        self.odom_time = self.next_search = -1e9
        self.started = time.monotonic()
        self.epoch = 0
        self.status = self.create_publisher(String, "localization/status", 5)
        self.details = self.create_publisher(String, "localization/diagnostics", 5)
        self.candidate = self.create_publisher(
            PoseWithCovarianceStamped, "localization/candidate", 1
        )
        self.reset = self.create_publisher(PoseWithCovarianceStamped, "initialpose", 1)
        self.create_subscription(LaserScan, "scan", self.scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, "odom", self.odom, qos_profile_sensor_data)
        self.create_subscription(
            PoseWithCovarianceStamped, "initialpose", self.manual, 1
        )
        self.timer = self.create_timer(
            0.1, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME)
        )

    def invalidate(self):
        self.epoch += 1
        self.guard.cancel()

    def on_frontend(self, msg):
        if msg.data in HARD_STATES and self.frontend not in HARD_STATES:
            for job in (self.audit_job, self.future):
                if job is not None:
                    job.cancel()
            self.guard = Guard()
        self.frontend, self.frontend_time = msg.data, time.monotonic()
        if msg.data != "TRACKING":
            self.interlock.interrupt()
            self.audit = Audit()
        if msg.data != "LOST":
            self.invalidate()

    def manual(self, msg):
        if msg.header.frame_id == self.frame:
            self.invalidate()
            self.guard = Guard()
            self.audit = Audit()
            self.interlock.interrupt()
            self.frontend_time = -1e9
            self.next_search = time.monotonic() + 10
            self.scans.clear()
            self.rolling = RollingGrid()

    def scan(self, msg):
        ns = stamp(msg)
        if ns > self.last_scan and msg.header.frame_id and self.fresh(ns):
            self.last_scan = ns
            self.scans.append(msg)

    def fresh(self, ns):
        return (
            ns > 0 and -0.05 <= (self.get_clock().now().nanoseconds - ns) * 1e-9 <= 0.6
        )

    def odom(self, msg):
        ns, now = stamp(msg), time.monotonic()
        pose = msg.pose.pose
        q = pose.orientation
        position = np.array(
            [
                pose.position.x,
                pose.position.y,
                math.atan2(
                    2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)
                ),
            ]
        )
        v = msg.twist.twist
        if (
            ns <= self.last_odom
            or not np.isfinite(position).all()
            or not 0.99 < q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z < 1.01
            or not self.fresh(ns)
            or not (
                math.hypot(v.linear.x, v.linear.y) < 0.025 and abs(v.angular.z) < 0.03
            )
        ):
            self.still_since = None
            self.invalidate()
        elif (
            self.still_since is None
            or now - self.odom_time > 0.4
            or not close(self.odom_anchor, position, 0.035, 0.045)
        ):
            self.odom_anchor = position
            self.invalidate()
            self.still_since = now
        if self.fresh(ns):
            self.last_odom = max(ns, self.last_odom)
        self.odom_time = now

    def stationary(self, now):
        return (
            self.still_since is not None
            and now - self.still_since >= 1.0
            and now - self.odom_time < 0.4
            and self.fresh(self.last_odom)
        )

    def observe(self, msg):
        t = Time.from_msg(msg.header.stamp)
        laser = self.buf.lookup_transform(
            self.tracking, msg.header.frame_id, t
        ).transform
        r = np.asarray(msg.ranges)
        keep = np.flatnonzero(
            np.isfinite(r)
            & (r > max(msg.range_min, 0.15))
            & (r < min(12.0, msg.range_max))
        )
        if len(keep) < 1:
            return None
        keep = keep[np.linspace(0, len(keep) - 1, min(240, len(keep)), dtype=int)]
        angles = msg.angle_min + msg.angle_increment * keep
        # Project a rigidly mounted scanner, including upside-down mounting.
        q = laser.rotation
        matrix = np.array(
            [
                [1 - 2 * (q.y * q.y + q.z * q.z), 2 * (q.x * q.y - q.z * q.w)],
                [2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.x * q.x + q.z * q.z)],
            ]
        )
        points = np.column_stack((np.cos(angles), np.sin(angles))) * r[keep, None]
        points = points @ matrix.T + planar(laser)[:2]
        if not np.isfinite(points).all() or np.linalg.norm(points, axis=1).max() > 15:
            return None
        origin = planar(laser)[:2]
        # Local perception only needs the odom transform, even if map TF is absent.
        try:
            odom = planar(
                self.buf.lookup_transform(self.odom_frame, self.tracking, t).transform
            )
            if np.isfinite(odom).all() and (
                self.rolling.stamp is None or stamp(msg) * 1e-9 > self.rolling.stamp
            ):
                self.publish_local(
                    msg, transform_point(origin, odom), transform_point(points, odom)
                )
        except TransformException:
            pass
        if len(keep) < 60:
            return None
        if self.frontend in HARD_STATES:
            return points, None, None, origin
        pose = planar(self.buf.lookup_transform(self.frame, self.tracking, t).transform)
        if not np.isfinite(pose).all():
            return None
        return points, self.grid.score(points, pose, origin), pose, origin

    def publish_local(self, msg, origin, hits):
        grid = self.rolling
        grid.update(stamp(msg) * 1e-9, origin, hits)
        if not self.local_grid.get_subscription_count():
            return
        out = OccupancyGrid()
        out.header.frame_id = self.odom_frame
        out.header.stamp = msg.header.stamp
        out.info.width = out.info.height = grid.size
        out.info.resolution = grid.r
        out.info.origin.orientation.w = 1.0
        out.info.origin.position.x, out.info.origin.position.y = map(
            float, grid.corner * grid.r
        )
        out.data = grid.data.ravel().tolist()
        self.local_grid.publish(out)

    def tracking_audit(self, now, points, pose, origin):
        if self.audit_job is not None and self.audit_job.done():
            job, self.audit_job = self.audit_job, None
            if self.audit_owner is self.audit and now - self.audit_start <= 2.0:
                try:
                    result = job.result()
                except Exception as error:
                    self.get_logger().error(str(error))
                    result = None
                self.audit.check(now, self.audit_pose, result)
        if (
            self.audit_job is None
            and now >= self.next_audit
            and self.audit.refresh_due(now)
        ):
            self.audit_owner = self.audit
            self.audit_start = now
            self.audit_pose = pose.copy()
            self.audit_job = self.pool.submit(self.grid.search, points, origin)
            self.next_audit = now + 1.5
        return self.audit.status(now)

    def report(self, state, **data):
        if state != "TRACKING":
            self.interlock.interrupt()
        self.status.publish(String(data=state))
        data.update(
            status=state,
            confirmations=self.guard.count,
            auto_reset=self.auto,
            armed=self.interlock.armed,
            healthy_frames=self.interlock.healthy,
        )
        self.details.publish(String(data=json.dumps(data, allow_nan=False)))

    def tick(self):
        now = time.monotonic()
        if now - self.started <= 0.8 and self.interlock.last_valid is None:
            self.report("INITIALIZING")
        if now - self.started > 0.8 and self.interlock.expired(now):
            self.invalidate()
            self.guard = Guard()
            self.audit = Audit()
            self.report("SENSOR_ERROR", reason="scan_or_tf_timeout")
        # A new scan often arrives before its TF. Keep newer scans queued
        # while selecting the newest frame for which both transforms exist.
        for msg in reversed(self.scans):
            if not self.fresh(stamp(msg)):
                continue
            try:
                observation = self.observe(msg)
                break
            except TransformException:
                continue
        else:
            return
        while self.scans and stamp(self.scans[0]) <= stamp(msg):
            self.scans.popleft()
        if observation is None:
            self.invalidate()
            self.guard = Guard()
            self.audit = Audit()
            self.report("DEGRADED", reason="invalid_scan")
            return
        points, score, current_pose, origin = observation
        if score is None:
            state = combined_state(self.frontend, None, now - self.frontend_time)
            self.invalidate()
            self.interlock.observe(now, state)
            self.report(state, frontend=self.frontend, global_matching=False)
            return
        scan_state = self.guard.update(score)
        state = combined_state(self.frontend, scan_state, now - self.frontend_time)
        if state == "TRACKING":
            state = self.tracking_audit(now, points, current_pose, origin)
        else:
            self.audit = Audit()
        self.interlock.observe(now, state)
        data = dict(
            score=score,
            stationary=self.stationary(now),
            frontend=self.frontend,
            scan_state=scan_state,
        )
        if state != "LOST" or not data["stationary"]:
            self.invalidate()
            self.report(state, **data)
            return
        if self.future is not None and self.future.done():
            job, self.future = self.future, None
            try:
                result = job.result()
            except Exception as error:
                self.get_logger().error(str(error))
                result = None
            if (
                self.job_epoch != self.epoch
                or time.monotonic() - self.submitted > 4.0
                or not valid_result(result)
            ):
                result = None
            if result is not None:
                pose, quality, margin = result
                data.update(candidate_score=quality, margin=margin)
                if not self.grid.score(points, pose, origin) >= 0.65:
                    result = None
            if result is not None and quality >= 0.68 and margin < 0.12:
                self.guard.cancel()
                self.report("AMBIGUOUS", **data)
                return
            if self.guard.verify(result):
                message = PoseWithCovarianceStamped()
                message.header.frame_id = self.frame
                message.header.stamp = msg.header.stamp
                p = message.pose.pose
                p.position.x, p.position.y = float(pose[0]), float(pose[1])
                p.orientation.z, p.orientation.w = math.sin(pose[2] / 2), math.cos(
                    pose[2] / 2
                )
                message.pose.covariance[0] = message.pose.covariance[7] = 0.04
                message.pose.covariance[35] = 0.03
                self.candidate.publish(message)
                # One subscription is this monitor itself. Require one other
                # listener to avoid driving two localization nodes at once.
                # Recheck freshness after scoring. Never reset from a delayed scan.
                if (
                    self.fresh(stamp(msg))
                    and combined_state(
                        self.frontend, scan_state, time.monotonic() - self.frontend_time
                    )
                    == "LOST"
                    and self.interlock.allow(
                        self.auto,
                        self.stationary(time.monotonic()),
                        self.reset.get_subscription_count() - 1,
                    )
                ):
                    self.interlock.armed = False
                    self.reset.publish(message)
                    self.manual(message)
                    self.report("VERIFYING", reset_sent=True, **data)
                    return
                self.report("VERIFYING", reset_sent=False, **data)
                return
        if self.future is None and now >= self.next_search:
            self.job_epoch = self.epoch
            self.submitted = now
            self.future = self.pool.submit(self.grid.search, points, origin)
            self.next_search = now + 1.0
        self.report(
            (
                "VERIFYING"
                if self.guard.count
                else "RELOCALIZING" if self.future else "LOST"
            ),
            **data
        )


def main():
    rclpy.init()
    node = Monitor()
    try:
        rclpy.spin(node)
    finally:
        node.pool.shutdown(wait=True)
        node.destroy_node()
        rclpy.try_shutdown()
