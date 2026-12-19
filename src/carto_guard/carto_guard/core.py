"""Independent SE(2) scan verifier. Row zero is the south side of the map."""

from pathlib import Path
import math
import numpy as np
import yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt, maximum_filter, map_coordinates
from scipy.signal import fftconvolve


def transform(points, pose):
    x, y, theta = pose
    c, s = math.cos(theta), math.sin(theta)
    return points @ np.array([[c, s], [-s, c]]) + [x, y]


def close(a, b, distance=0.15, angle=0.10):
    return (
        np.linalg.norm(a[:2] - b[:2]) < distance
        and abs(math.atan2(math.sin(a[2] - b[2]), math.cos(a[2] - b[2]))) < angle
    )


def traversed(start, ends, clearance=0.0):
    """Return ray ids and all cells entered before each endpoint (cell units)."""
    delta = ends - start
    length = np.linalg.norm(delta, axis=1)
    stop = 1.0 - clearance / np.maximum(length, 1e-12)
    ids = [np.flatnonzero(stop > 0)]
    cells = [np.tile(np.floor(start).astype(int), (len(ids[0]), 1))]
    # Cross every vertical and horizontal grid boundary. A diagonal corner
    # may occur twice, which is harmless for Boolean reductions and clears.
    for axis in (0, 1):
        v = delta[:, axis]
        direction = np.sign(v)
        first = np.floor(start[axis]) + (direction > 0)
        count = int(np.ceil(np.max(np.abs(v)))) + 1
        crossings = first[:, None] + direction[:, None] * np.arange(count)
        t = (crossings - start[axis]) / np.where(v == 0, 1, v)[:, None]
        i, j = np.nonzero((v[:, None] != 0) & (t >= 0) & (t < stop[:, None]))
        ids.append(i)
        cells.append(np.floor(start + (t[i, j, None] + 1e-10) * delta[i]).astype(int))
    return np.concatenate(ids), np.concatenate(cells)


class RollingGrid:
    """Short-lived observations in odom. Never referenced by Grid.search."""

    def __init__(self, size=320, resolution=0.1, ttl=5.0):
        self.size, self.r, self.ttl = size, resolution, ttl
        self.data = np.full((size, size), -1, dtype=np.int8)
        self.seen = np.full((size, size), -np.inf)
        self.corner = None
        self.stamp = None

    def update(self, now, origin, hits):
        corner = np.floor(origin / self.r).astype(int) - self.size // 2
        if self.corner is not None:
            shift = self.corner - corner
            if now <= self.stamp or np.any(np.abs(shift) > self.size // 4):
                self.seen.fill(-np.inf)
            elif shift.any():
                self.data = np.roll(self.data, shift[::-1], axis=(0, 1))
                self.seen = np.roll(self.seen, shift[::-1], axis=(0, 1))
                for axis, n in enumerate(shift[::-1]):
                    if n:
                        band = slice(0, n) if n > 0 else slice(n, None)
                        self.seen.swapaxes(0, axis)[band] = -np.inf
        self.corner, self.stamp = corner, now
        self.data[now - self.seen > self.ttl] = -1
        ends = hits / self.r - corner
        if not len(ends):
            return
        _, free = traversed(origin / self.r - corner, ends)
        for cells, value in ((free, 0), (np.floor(ends).astype(int), 100)):
            x, y = cells[((cells >= 0) & (cells < self.size)).all(axis=1)].T
            self.data[y, x] = value
            self.seen[y, x] = now


def valid_result(result):
    return (
        result is not None
        and np.isfinite(result[0]).all()
        and np.isfinite(result[1:]).all()
    )


class Audit:
    """A high local score alone cannot establish a unique location."""

    def __init__(self):
        self.until = -np.inf
        self.state = "VERIFYING"

    def refresh_due(self, now):
        # Refresh before expiry, leaving time for the single search worker.
        return self.state != "TRACKING" or now >= self.until - 3.0

    def check(self, now, expected, result):
        self.until = now + 3.0
        if not valid_result(result) or result[1] < 0.60:
            self.state = "VERIFYING"
        elif result[2] < 0.12 or not close(result[0], expected, 0.45, 0.24):
            self.state = "AMBIGUOUS"
        else:
            self.state = "TRACKING"
            self.until = now + 15.0

    def status(self, now):
        return self.state if now <= self.until else "VERIFYING"


def select_seeds(candidates):
    """Keep the top 24 and reserve eight refinement slots for distinct peaks."""
    ranked = sorted(candidates, key=lambda item: -item[0])
    if len(ranked) <= 32:
        return ranked
    selected = ranked[:24]
    backups = []
    for candidate in ranked[24:]:
        x, y, yaw = candidate[1]
        for _, (px, py, angle) in selected:
            if (x - px) ** 2 + (y - py) ** 2 < 0.45**2 and abs(
                math.remainder(yaw - angle, 2 * math.pi)
            ) < 0.24:
                backups.append(candidate)
                break
        else:
            selected.append(candidate)
            if len(selected) == 32:
                break
    return selected + backups[: 32 - len(selected)]


class Grid:
    @classmethod
    def load(cls, filename):
        path = Path(filename)
        if path.suffix not in (".yaml", ".yml"):
            path = (
                path.with_suffix(".yaml")
                if path.suffix == ".pgm"
                else Path(filename + ".yaml")
            )
        cfg = yaml.safe_load(path.read_text())
        x, y, yaw = cfg["origin"]
        if not np.isfinite([x, y, yaw]).all() or abs(yaw) > 1e-6:
            raise ValueError("Expected an axis-aligned finite map origin")
        with Image.open(path.parent / cfg["image"]) as image:
            if image.width * image.height > 16000000:
                raise ValueError("Map exceeds 16M cells")
            pixels = np.flipud(np.asarray(image.convert("L"), dtype=np.float32)) / 255
        p = pixels if int(cfg.get("negate", 0)) else 1 - pixels
        lo, hi = cfg.get("free_thresh", 0.196), cfg.get("occupied_thresh", 0.65)
        if not 0 <= lo < hi <= 1:
            raise ValueError("Invalid occupancy thresholds")
        return cls(p > hi, p < lo, cfg["resolution"], [x, y])

    def __init__(self, occupied, free, resolution, origin):
        if not 0.01 <= resolution <= 0.25 or not occupied.any() or not free.any():
            raise ValueError("Invalid grid or resolution")
        self.r, self.origin = resolution, np.array(origin)
        self.free, self.occ = free, occupied
        self.known = free | occupied
        d = distance_transform_edt(~occupied).astype(np.float32) * resolution
        self.field = np.exp(-0.5 * (d / max(0.085, resolution)) ** 2)
        # Max pool obstacles before computing the coarse likelihood field.
        k = max(1, math.ceil(0.20 / resolution))
        h, w = occupied.shape
        padded = np.pad(occupied, ((0, -h % k), (0, -w % k)))
        mask = padded.reshape(padded.shape[0] // k, k, -1, k).any(axis=(1, 3))
        self.step = k * resolution
        self.coarse = np.exp(-0.5 * (distance_transform_edt(~mask) / 1.1) ** 2).astype(
            "f"
        )

    def sample(self, layer, points, order=0):
        uv = (points - self.origin) / self.r - 0.5
        return map_coordinates(
            layer, [uv[..., 1], uv[..., 0]], order=order, mode="constant", cval=0
        )

    def wall_conflict(self, ids, cells, start, ends):
        # traversed() groups crossings by axis. Select the nearest occupied
        # cell on each ray before counting evidence, including diagonal ties.
        required = max(6, math.ceil(len(ends) / 20))
        if len(ids) < required:
            return False
        d2 = np.sum((cells + 0.5 - start) ** 2, axis=1)
        order = np.lexsort((d2, ids))
        rays, index = np.unique(ids[order], return_index=True)
        first = cells[order[index]]
        deep = np.linalg.norm(ends[rays] - first - 0.5, axis=1) * self.r >= 0.30
        if deep.sum() < required:
            return False
        unique, counts = np.unique(first[deep], axis=0, return_counts=True)
        if len(unique) < 3:
            return False
        continuous = np.zeros(len(unique), dtype=bool)
        height, width = self.occ.shape
        for dx, dy in ((1, 0), (0, 1), (1, 1), (1, -1)):
            n = math.ceil(0.4 / (self.r * math.hypot(dx, dy)))
            offset = np.arange(-n, n + 1)
            x = unique[:, 0, None] + offset * dx
            y = unique[:, 1, None] + offset * dy
            valid = ((x >= 0) & (x < width) & (y >= 0) & (y < height)).all(axis=1)
            continuous[valid] |= self.occ[y[valid], x[valid]].all(axis=1)
        return continuous.sum() >= 3 and counts[continuous].sum() >= required

    def score(self, points, pose, laser=(0.0, 0.0)):
        hits = transform(points, pose)
        if not self.sample(self.free, pose[None, :2])[0]:
            return 0.0
        support = self.sample(self.field, hits, 1)
        # Penalize rays crossing known walls. Unknown/outside endpoints give
        # no evidence, and no individual return can dominate the mean.
        start = (transform(np.asarray(laser), pose) - self.origin) / self.r
        ends = (hits - self.origin) / self.r
        ids, cells = traversed(start, ends, 1.5)
        x, y = cells.T
        inside = (x >= 0) & (x < self.occ.shape[1]) & (y >= 0) & (y < self.occ.shape[0])
        blocked = ~inside
        blocked[inside] = self.occ[y[inside], x[inside]]
        conflict = np.zeros(len(hits), bool)
        conflict[ids[blocked]] = True
        if conflict.mean() > 0.20:
            return 0.0
        if conflict.sum() >= max(6, math.ceil(len(hits) / 20)):
            occupied = blocked & inside
            if self.wall_conflict(ids[occupied], cells[occupied], start, ends):
                return 0.0
        known = self.sample(self.known, hits)
        return float(np.mean(support * known * np.where(conflict, 0.25, 1.0)))

    def refine(self, points, pose):
        for d, a in ((self.step, 0.045), (0.08, 0.018), (0.03, 0.007)):
            offsets = np.mgrid[-1:2, -1:2, -1:2].reshape(3, -1).T
            poses = pose + offsets * [d, d, a]
            hits = np.stack([transform(points, p) for p in poses])
            values = self.sample(self.field, hits, 1).mean(axis=1)
            values[~self.sample(self.free, poses[:, :2])] = -1
            pose = poses[values.argmax()]
        return pose

    def search(self, points, laser=(0.0, 0.0)):
        # Full 360-degree FFT correlation on a coarse grid. Retain separated
        # peaks across the map, including competitors at the same orientation.
        radius = math.ceil(np.linalg.norm(points, axis=1).max() / self.step)
        candidates = []
        for angle in np.arange(-math.pi, math.pi, math.pi / 36):
            offsets = np.rint(transform(points, [0, 0, angle]) / self.step).astype(int)
            kernel = np.zeros((2 * radius + 1,) * 2, dtype="f")
            np.add.at(kernel, (radius + offsets[:, 1], radius + offsets[:, 0]), 1)
            scores = fftconvolve(self.coarse, kernel[::-1, ::-1], mode="same")
            peaks = np.flatnonzero(
                (scores == maximum_filter(scores, size=5))
                & (scores > 0.28 * len(points))
            )
            if len(peaks):
                for i in peaks[np.argsort(scores.flat[peaks])[-5:]]:
                    y, x = divmod(int(i), scores.shape[1])
                    xy = self.origin + (np.array([x, y]) + 0.5) * self.step
                    candidates.append((float(scores.flat[i]), np.r_[xy, angle]))
        best = []
        for _, seed in select_seeds(candidates):
            pose = self.refine(points, seed)
            best.append((self.score(points, pose, laser), pose))
        if not best:
            return None
        best.sort(key=lambda item: -item[0])
        score, pose = best[0]
        other = max((s for s, p in best if not close(p, pose, 0.45, 0.24)), default=0.0)
        return pose, score, score - other


HARD_STATES = ("HARD_LOCAL", "HARD_INITIALIZING", "HARD_DEGRADED")


def combined_state(frontend, scan_state, age):
    """Only agreement on loss is eligible for automatic recovery."""
    if not 0 <= age <= 0.65:
        return "SENSOR_ERROR"
    if frontend in HARD_STATES:
        return frontend
    if frontend in ("AMBIGUOUS", "VERIFYING", "INITIALIZING", "LOCAL_TRACKING"):
        return frontend
    if frontend == "LOST":
        return "LOST" if scan_state == "LOST" else "DEGRADED"
    if frontend == "TRACKING":
        return "TRACKING" if scan_state == "TRACKING" else "DEGRADED"
    return "SENSOR_ERROR"


class Guard:
    def __init__(self):
        self.status = "INITIALIZING"
        self.good = self.bad = 0
        self.cancel()

    def cancel(self):
        self.anchor = None
        self.count = 0

    def update(self, score):
        self.good = self.good + 1 if score >= 0.60 else 0
        self.bad = self.bad + 1 if score < 0.38 else 0
        if self.bad < 6 and self.status == "LOST":
            self.cancel()
            self.status = "VERIFYING"
        if self.good >= 3:
            self.status = "TRACKING"
            self.cancel()
        elif self.bad >= 6:
            self.status = "LOST"
        elif score < 0.60:
            self.status = "DEGRADED"
            if score >= 0.38:
                self.cancel()
        return self.status

    def verify(self, result):
        if (
            self.bad < 6
            or not valid_result(result)
            or not (result[1] >= 0.68 and result[2] >= 0.12)
        ):
            self.cancel()
            return False
        pose = result[0]
        if self.anchor is None or not close(self.anchor, pose):
            self.anchor, self.count = pose, 1
        else:
            self.count += 1
        return self.count >= 3


class RecoveryInterlock:
    """One automatic attempt until ten healthy observations re-arm it."""

    def __init__(self):
        self.armed = True
        self.last_valid = None

        self.healthy = 0

    def interrupt(self):
        self.healthy = 0

    def observe(self, now, state):
        if self.expired(now):
            self.interrupt()
        self.last_valid = now
        self.healthy = self.healthy + 1 if state == "TRACKING" else 0
        if self.healthy >= 10:
            self.armed = True

    def expired(self, now):
        return self.last_valid is None or now - self.last_valid > 0.8

    def allow(self, enabled, stationary, subscribers):
        return enabled and stationary and self.armed and subscribers == 1
