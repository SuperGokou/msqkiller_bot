import numpy as np

from perception.fusion import fuse_point
from rl.baseline_greedy import GreedyController
from sim.sensors import Camera, Emitter, Radar


def make_radar(noise_free=True):
    cfg = dict(name="R", pos=[0.0, 0.0, 0.5], look_at=[3.0, 0.0, 1.0], fov=1.0, max_range=10.0)
    if noise_free:
        cfg.update(range_noise=0.0, ang_noise=0.0, vel_noise=0.0, miss_prob=0.0)
    return Radar.from_config(cfg)


def make_camera():
    return Camera.from_config(dict(name="C", pos=[0.0, 3.0, 2.0], look_at=[2.0, 0.0, 1.0],
                                   fx=700, fy=700, width=1280, height=720,
                                   pixel_noise=0.0, max_range=10.0, miss_prob=0.0))


def test_radar_measures_range_and_doppler():
    radar = make_radar()
    rng = np.random.default_rng(0)
    target = np.array([3.0, 0.0, 1.0])
    vel = np.array([-1.0, 0.0, 0.0])              # approaching the radar
    det = radar.observe(target, vel, rng)
    assert det is not None
    np.testing.assert_allclose(det.rng, np.linalg.norm(target - radar.pos), atol=1e-6)
    np.testing.assert_allclose(det.point, target, atol=1e-6)
    assert det.range_rate < 0                      # approaching -> negative radial velocity


def test_radar_out_of_coverage_returns_none():
    radar = make_radar()
    rng = np.random.default_rng(0)
    behind = np.array([-2.0, 0.0, 0.5])           # opposite the boresight
    assert radar.observe(behind, np.zeros(3), rng) is None


def test_fuse_camera_plus_radar_is_precise():
    cam, radar = make_camera(), make_radar()
    rng = np.random.default_rng(0)
    target = np.array([2.0, 0.0, 1.0])
    pix = cam.project(target)
    ray = cam.backproject_ray(pix)
    det = radar.observe(target, np.zeros(3), rng)
    fused = fuse_point([ray], [det])
    assert fused is not None
    np.testing.assert_allclose(fused, target, atol=1e-3)


def test_single_camera_no_radar_is_underdetermined():
    cam = make_camera()
    ray = cam.backproject_ray(cam.project(np.array([2.0, 0.0, 1.0])))
    assert fuse_point([ray], []) is None           # one bearing, no range -> no 3D fix


def _stub_track(tid, pos):
    class T:
        track_id = tid
    t = T(); t.pos = np.asarray(pos, dtype=float); return t


def test_nearest_laser_engages():
    cams = [make_camera()]
    emitters = [
        Emitter(name="L_near", pos=np.array([1.0, 0.0, 1.0]), slew_rate=7.0,
                beam_half_angle=0.02, dwell_time=0.1, max_range=10.0),
        Emitter(name="L_far", pos=np.array([8.0, 0.0, 1.0]), slew_rate=7.0,
                beam_half_angle=0.02, dwell_time=0.1, max_range=10.0),
    ]
    ctrl = GreedyController(cams, [make_radar()], emitters, dt=0.02)
    target = _stub_track(0, [1.3, 0.0, 1.0])       # right next to L_near
    pairs = list(ctrl._nearest_assignment([target]))
    assert len(pairs) == 1
    assigned_emitter = pairs[0][1]
    assert assigned_emitter.name == "L_near"
