"""Run from package root with PYTHONPATH=. python3 test/benchmark.py"""

from test_guard import Grid, room, scan, close, np
import time

a = room()
grid = Grid(a, ~a, 0.05, [0, 0])
rng = np.random.default_rng(2026)
times = []
counts = dict(correct=0, rejected=0, wrong=0)
while len(times) < 40:
    p = rng.uniform([0.8, 0.8, -np.pi], [9.2, 7.2, np.pi])
    x, y = (p[:2] / 0.05).astype(int)
    if a[y - 6 : y + 7, x - 6 : x + 7].any():
        continue
    pts = scan(a, p, len(times))
    pts[::10] *= 0.65
    start = time.monotonic()
    result = grid.search(pts)
    times.append(time.monotonic() - start)
    if result is None or result[1] < 0.68 or result[2] < 0.12:
        counts["rejected"] += 1
    elif close(p, result[0], 0.15, 0.10):
        counts["correct"] += 1
    else:
        counts["wrong"] += 1
print(counts, "median and p95 seconds", np.percentile(times, [50, 95]))
assert counts["wrong"] == 0 and counts["correct"] >= 30
