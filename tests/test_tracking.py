import numpy as np

from perception.tracking import (
    KalmanFilter3D, Tracker, triangulate_measurements,
)
from sim.sensors import Camera, Detection


def test_kf_tracks_constant_velocity():
    dt = 0.05
    kf = KalmanFilter3D(pos=np.zeros(3), dt=dt, process_std=0.5, meas_std=0.01)
    vel = np.array([1.0, -0.5, 0.2])
    pos = np.zeros(3)
    rng = np.random.default_rng(0)
    for _ in range(60):
        pos = pos + vel * dt
        kf.predict()
        kf.update(pos + rng.normal(scale=0.01, size=3))
    np.testing.assert_allclose(kf.pos, pos, atol=0.05)
    np.testing.assert_allclose(kf.vel, vel, atol=0.15)


def test_kf_predict_pos_extrapolates():
    kf = KalmanFilter3D(pos=np.array([0.0, 0.0, 0.0]), dt=0.1)
    kf.x[3:] = np.array([2.0, 0.0, 0.0])
    np.testing.assert_allclose(kf.predict_pos(0.5), [1.0, 0.0, 0.0], atol=1e-9)


def _cam(name, pos, look):
    return Camera.from_config(dict(name=name, pos=pos, look_at=look, fx=600, fy=600,
                                   width=1280, height=720, pixel_noise=0.0,
                                   max_range=10.0, miss_prob=0.0))


def test_triangulation_recovers_target():
    cams = {c.name: c for c in [
        _cam("A", [0.0, 0.0, 2.0], [2.0, 2.0, 1.0]),
        _cam("B", [4.0, 0.0, 2.0], [2.0, 2.0, 1.0]),
    ]}
    target = np.array([2.0, 2.0, 1.0])
    dets = {name: [Detection(name, c.project(target))] for name, c in cams.items()}
    pts = triangulate_measurements(dets, cams)
    assert len(pts) == 1
    np.testing.assert_allclose(pts[0], target, atol=1e-4)


def test_tracker_confirms_single_target():
    dt = 0.05
    tracker = Tracker(dt, gate=0.5)
    pos = np.array([1.0, 1.0, 1.0])
    vel = np.array([0.3, 0.0, 0.0])
    last = None
    for _ in range(5):
        pos = pos + vel * dt
        last = tracker.step([pos.copy()])
    assert len(last) == 1
    assert last[0].confirmed
    np.testing.assert_allclose(last[0].pos, pos, atol=0.1)
