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
    lock.observe(1.0, 0)
    assert not lock.expired(1.3) and lock.expired(1.9)
    assert not lock.allow(False, True, 1)
    assert not lock.allow(True, False, 1)
    assert not lock.allow(True, True, 2)
    assert not lock.allow(True, True, 0)
    lock.armed = False
    lock.observe(2.0, 9)
    assert not lock.allow(True, True, 1)
    lock.observe(2.1, 10)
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
