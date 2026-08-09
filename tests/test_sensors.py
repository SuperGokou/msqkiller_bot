import numpy as np

from sim.sensors import Camera, Emitter


def make_camera():
    return Camera.from_config(dict(
        name="cam", pos=[0.0, 0.0, 1.0], look_at=[0.0, 2.0, 1.0],
        fx=600, fy=600, width=1280, height=720, pixel_noise=0.0,
        max_range=8.0, miss_prob=0.0))


def test_projection_in_front_is_centered():
    cam = make_camera()
    pix = cam.project(np.array([0.0, 2.0, 1.0]))
    assert pix is not None
    np.testing.assert_allclose(pix, [cam.cx, cam.cy], atol=1e-6)


def test_projection_behind_returns_none():
    cam = make_camera()
    assert cam.project(np.array([0.0, -2.0, 1.0])) is None


def test_projection_out_of_range_returns_none():
    cam = make_camera()
    assert cam.project(np.array([0.0, 100.0, 1.0])) is None


def test_backproject_ray_points_at_target():
    cam = make_camera()
    target = np.array([0.3, 2.0, 1.2])
    pix = cam.project(target)
    origin, direction = cam.backproject_ray(pix)
    true_dir = (target - origin) / np.linalg.norm(target - origin)
    assert np.dot(direction, true_dir) > 0.999


def test_emitter_slew_is_rate_limited():
    e = Emitter(name="e", pos=np.zeros(3), slew_rate=1.0,
                beam_half_angle=0.02, dwell_time=0.1)
    e.slew_toward(az_cmd=3.0, el_cmd=0.0, dt=0.1)  # max step = 0.1 rad
    assert abs(e.az) <= 0.1 + 1e-9


def test_emitter_scores_hit_after_dwell():
    e = Emitter(name="e", pos=np.zeros(3), slew_rate=10.0,
                beam_half_angle=0.05, dwell_time=0.1)
    target = np.array([1.0, 0.0, 0.0])
    e.az, e.el = 0.0, 0.0  # already aimed at +X = target direction
    hits = [e.update_fire(target, fire=True, dt=0.05) for _ in range(3)]
    assert hits == [False, True, False]  # dwell reached at 0.10s, resets after
