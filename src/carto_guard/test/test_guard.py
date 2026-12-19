import numpy as np
from carto_guard.core import Grid, Guard, close, transform


def room():
    a = np.zeros((160, 200), bool)
    a[5:155, [5, 194]] = True
    a[[5, 154], 5:195] = True
    a[45:95, 35:48] = True
    a[95:130, 140:170] = True
    a[20:45, 100:115] = True
    a[120:155, 70:83] = True
    return a


def scan(a, pose, seed=0):
    angles = np.linspace(-np.pi, np.pi, 180, endpoint=False)
    rays = np.stack((np.cos(angles), np.sin(angles)), axis=1)
    samples = rays[:, None, :] * np.arange(0.1, 12, 0.02)[None, :, None]
    ij = np.floor(transform(samples, pose) / 0.05).astype(int)
    hit = a[ij[..., 1].clip(0, 159), ij[..., 0].clip(0, 199)]
    assert hit.any(axis=1).all()
    return samples[np.arange(len(rays)), hit.argmax(axis=1)] + np.random.default_rng(
        seed
    ).normal(0, 0.01, rays.shape)


def test_recovery():
    a = room()
    grid = Grid(a, ~a, 0.05, [-3.0, -2.0])
    pose = np.array([4.2, 3.55, 1.13])
    target = pose - [3, 2, 0]
    guard = Guard()
    for _ in range(6):
        guard.update(0.12)
    assert guard.status == "LOST"
    for i in range(3):
        pts = scan(a, pose, i)
        pts[::10] *= 0.65
        result = grid.search(pts)
        print(result)
        assert close(target, result[0], 0.10, 0.05)
        assert guard.verify(result) == (i == 2)
    for _ in range(3):
        guard.update(grid.score(pts, target))
    assert guard.status == "TRACKING"


def test_twin():
    a = room()
    twin = np.hstack((a, a))
    grid = Grid(twin, ~twin, 0.05, [0, 0])
    result = grid.search(scan(a, [4.2, 3.55, 1.13]))
    print(result)
    assert result[1] > 0.68 and result[2] < 0.12


def test_gates():
    g = Guard()
    for i in range(6):
        g.update(0.1)
    p = np.zeros(3)
    for i in range(12):
        assert not g.verify((p, 0.9, 0.05))
        assert not g.verify((p, 0.55, 0.3))
    assert not g.verify((p, 0.9, 0.2))
    assert not g.verify((p, 0.9, 0.2))
    assert not g.verify((p + 1, 0.9, 0.2))
    g.cancel()
    assert not g.verify((p + 1, 0.9, 0.2))


def test_interlock():
    from carto_guard.core import RecoveryInterlock

    lock = RecoveryInterlock()
    assert lock.expired(0.0)
    lock.observe(1.0, "LOST")
    assert not lock.expired(1.3) and lock.expired(1.9)
    assert not lock.allow(False, True, 1)
    assert not lock.allow(True, False, 1)
    assert not lock.allow(True, True, 2)
    assert not lock.allow(True, True, 0)
    lock.armed = False
    for i in range(9):
        lock.observe(2.0 + i * 0.1, "TRACKING")
    assert not lock.allow(True, True, 1)
    lock.observe(2.9, "TRACKING")
    assert lock.allow(True, True, 1)


def test_load(tmp_path):
    import pytest
    from PIL import Image

    a = room()
    pixels = np.where(a, 0, 254).astype("uint8")
    pixels[20, 30] = 205
    Image.fromarray(np.flipud(pixels)).save(tmp_path / "site.pgm")
    path = tmp_path / "site.yaml"
    config = """image: site.pgm
resolution: 0.05
origin: [-2, 3, 0]
occupied_thresh: 0.65
free_thresh: 0.196
negate: 0
"""
    path.write_text(config)
    grid = Grid.load(str(tmp_path / "site"))
    assert np.array_equal(a, grid.occ)
    assert not grid.known[20, 30]
    assert grid.sample(grid.occ, np.array([[-2 + 35.5 * 0.05, 3 + 45.5 * 0.05]]))[0]
    path.write_text(config.replace("3, 0]", "3, 0.1]"))
    with pytest.raises(ValueError):
        Grid.load(str(path))


def test_loss_hysteresis():
    g = Guard()
    for _ in range(3):
        g.update(0.8)
    assert g.status == "TRACKING"
    for _ in range(5):
        assert g.update(0.1) == "DEGRADED"
    assert g.update(0.1) == "LOST"
    assert g.update(0.85) == "VERIFYING"
    assert g.update(0.85) == "VERIFYING"
    assert g.update(0.85) == "TRACKING"


def test_audit_high_score_wrong_room():
    from carto_guard.core import Audit

    a = room()
    twin = np.hstack((a, a))
    grid = Grid(twin, ~twin, 0.05, [0, 0])
    pose = np.array([4.2, 3.55, 1.13])
    wrong = pose + [10, 0, 0]
    audit = Audit()
    assert audit.status(0) == "VERIFYING"
    for i in range(3):
        pts = scan(a, pose, i)
        assert grid.score(pts, wrong) > 0.90
        audit.check(i, wrong, grid.search(pts))
        assert audit.status(i) == "AMBIGUOUS"
    audit.check(4, pose, (pose, 0.9, 0.25))
    assert audit.status(4) == "TRACKING"
    assert not audit.refresh_due(15)
    assert audit.refresh_due(16)
    assert audit.status(18) == "TRACKING"
    assert audit.status(20) == "VERIFYING"
    audit.check(21, wrong, (pose, 0.9, 0.25))
    assert audit.status(21) == "AMBIGUOUS"


def test_crossing_and_offset():
    occ = np.zeros((100, 240), bool)
    occ[:, 210] = True
    p = np.array([0.525, 2.525, 0])
    points = np.column_stack((np.full(120, 10.0), np.linspace(-1.0, 1.0, 120)))
    assert Grid(occ.copy(), ~occ, 0.05, [0, 0]).score(points, p) > 0.99
    for x in (105, 110):
        b = occ.copy()
        b[:, x] = True
        grid = Grid(b, ~b, 0.05, [0, 0])
        assert grid.score(points, p) == 0.0
        assert grid.score(points, p, [5.4, 0]) > 0.99


def test_rolling_grid_without_global_pose():
    from carto_guard.core import RollingGrid

    grid = RollingGrid(80, 0.1, 5.0)
    origin = np.array([0.0, 0.0])
    grid.update(1.0, origin, np.array([[1.05, 0.05], [0.05, 1.05]]))
    assert grid.data[40, 50] == 100 and grid.data[50, 40] == 100
    # Robot advances, new unobstructed ray clears the removed obstacle.
    grid.update(2.0, np.array([0.21, 0.0]), np.array([[2.05, 0.05]]))
    assert grid.data[40, 48] == 0 and grid.data[40, 58] == 100
    assert grid.data[50, 38] == 100
    grid.update(6.5, np.array([0.21, 0.0]), np.empty((0, 2)))
    assert grid.data[50, 38] == -1 and grid.data[40, 58] == 100
    grid.update(7.0, np.array([20.0, 0.0]), np.empty((0, 2)))
    assert (grid.data == -1).all()


def test_local_only_is_not_a_global_fix_or_reset_request():
    from carto_guard.core import combined_state

    for scan in ("LOST", "TRACKING", "DEGRADED"):
        assert combined_state("LOCAL_TRACKING", scan, 0.05) == "LOCAL_TRACKING"
        assert combined_state("AMBIGUOUS", scan, 0.05) == "AMBIGUOUS"
        assert combined_state("TRACKING", scan, 0.9) == "SENSOR_ERROR"
    assert combined_state("LOST", "TRACKING", 0.0) == "DEGRADED"
    assert combined_state("TRACKING", "LOST", 0.0) == "DEGRADED"
    assert combined_state("LOST", "LOST", 0.1) == "LOST"
    assert combined_state("TRACKING", "TRACKING", 0.2) == "TRACKING"


def test_rearm_requires_uninterrupted_joint_tracking():
    from carto_guard.core import RecoveryInterlock

    lock = RecoveryInterlock()
    lock.armed = False
    for i in range(9):
        lock.observe(i * 0.1, "TRACKING")
    lock.observe(0.9, "AMBIGUOUS")
    lock.observe(1.0, "TRACKING")
    assert not lock.armed and lock.healthy == 1
    lock.observe(2.0, "TRACKING")
    assert lock.healthy == 1
    lock.interrupt()
    assert not lock.armed and lock.healthy == 0


def test_reject_nonfinite_search_results():
    from carto_guard.core import Audit, Guard

    pose = np.zeros(3)
    guard = Guard()
    audit = Audit()
    for _ in range(6):
        guard.update(0.0)
    for bad in [(pose, np.nan, 0.4), (pose, 0.9, np.inf), (pose + np.nan, 0.9, 0.3)]:
        audit.check(1, pose, bad)
        assert audit.status(1) == "VERIFYING"
        assert not guard.verify(bad) and guard.count == 0


def test_quarter_turn_twins_cannot_trigger_reset():
    from carto_guard.core import Audit

    a = room()
    for turn in (-1, 1):
        twin = np.zeros((200, 360), bool)
        twin[:160, :200] = a
        twin[:, 200:] = np.rot90(a, turn)
        grid = Grid(twin, ~twin, 0.05, [0, 0])
        guard, audit = Guard(), Audit()
        for _ in range(6):
            guard.update(0.1)
        for seed in range(4):
            pose = np.array([4.2, 3.55, 1.13])
            result = grid.search(scan(a, pose, seed))
            assert result[1] > 0.68 and result[2] < 0.12
            audit.check(seed, pose, result)
            assert audit.status(seed) == "AMBIGUOUS"
            assert not guard.verify(result) and guard.count == 0


def test_competing_aisle_survives_refinement_budget():
    from carto_guard.core import select_seeds

    # Headings on either side of the wrap describe the same peak.
    cluster = [(100 - i, (0.01 * i, 0, (-1) ** i * 3.13)) for i in range(40)]
    rivals = [(58, (10, 0, 3.13)), (57, (0, 0, 1.57))]
    seeds = select_seeds(cluster + rivals)
    assert len(seeds) == 32 and seeds[:24] == cluster[:24]
    assert all(rival in seeds for rival in rivals)
    assert select_seeds(cluster) == cluster[:32]


def test_sparse_wall_crossing_and_moved_cargo():
    pose = np.array([5.025, 5.025, 0.0])
    # 90 returns on the left and 10 on the right. All endpoints match.
    points = np.vstack(
        (
            np.column_stack((np.full(90, -4.0), np.linspace(-2, 2, 90))),
            np.column_stack((np.full(10, 4.0), np.linspace(-0.4, 0.4, 10))),
        )
    )
    occ = np.zeros((200, 200), bool)
    occ[:, [20, 180]] = True
    occ[96:105, 140] = True
    assert Grid(occ, ~occ, 0.05, [0, 0]).score(points, pose) > 0.8
    occ[:, 140] = True
    grid = Grid(occ, ~occ, 0.05, [0, 0])
    assert grid.score(points, pose) == 0.0
    points[90:, 0] = 2.0
    assert grid.score(points, pose) > 0.99


def test_diagonal_wall_requires_spatially_distinct_evidence():
    occ = np.eye(100, dtype=bool)
    grid = Grid(occ, ~occ, 0.05, [0, 0])
    start = np.array([10.5, 90.5])
    ids = np.arange(6)
    cells = np.repeat(np.arange(48, 54)[:, None], 2, axis=1)
    ends = np.tile([90.5, 10.5], (120, 1))
    assert grid.wall_conflict(ids, cells, start, ends)
    assert not grid.wall_conflict(ids, cells * 0 + 50, start, ends)
    assert not grid.wall_conflict(ids, cells, start, np.vstack([ends, ends[0]]))
    ends[:6] = cells + 0.5 + [2, -2]
    assert not grid.wall_conflict(ids, cells, start, ends)


def test_hard_mode_never_requests_recovery():
    from carto_guard.core import HARD_STATES, combined_state, RecoveryInterlock

    lock = RecoveryInterlock()
    lock.armed = False
    for state in HARD_STATES:
        for i in range(12):
            assert combined_state(state, "LOST", 0.1) == state
            lock.observe(i * 0.1, combined_state(state, None, 0.1))
        assert not lock.armed and lock.healthy == 0
        assert combined_state(state, None, 0.7) == "SENSOR_ERROR"
    assert combined_state("TRACKING", "TRACKING", 0.1) == "TRACKING"
