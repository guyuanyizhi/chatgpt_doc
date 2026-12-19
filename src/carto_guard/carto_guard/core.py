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

    def score(self, points, pose):
        hits = transform(points, pose)
        if not self.sample(self.free, pose[None, :2])[0]:
            return 0.0
        support = self.sample(self.field, hits, 1)
        # Penalize rays crossing known walls. Unknown/outside endpoints give
        # no evidence, and no individual return can dominate the mean.
        fractions = np.linspace(0.12, 0.90, 15)[:, None, None]
        rays = pose[:2] + fractions * (hits - pose[:2])
        conflict = self.sample(self.occ, rays).any(axis=0)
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

    def search(self, points):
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
        for _, seed in sorted(candidates, key=lambda item: -item[0])[:32]:
            pose = self.refine(points, seed)
            best.append((self.score(points, pose), pose))
        if not best:
            return None
        best.sort(key=lambda item: -item[0])
        score, pose = best[0]
        other = max((s for s, p in best if not close(p, pose, 0.45, 0.24)), default=0.0)
        return pose, score, score - other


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
            or result is None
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

    def observe(self, now, good):
        self.last_valid = now
        if good >= 10:
            self.armed = True

    def expired(self, now):
        return self.last_valid is None or now - self.last_valid > 0.8

    def allow(self, enabled, stationary, subscribers):
        return enabled and stationary and self.armed and subscribers == 1
