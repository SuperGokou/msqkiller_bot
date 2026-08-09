import numpy as np

from sim import geometry as geo


def test_az_el_roundtrip():
    for az, el in [(0.0, 0.0), (1.2, -0.3), (-2.0, 0.7)]:
        d = geo.az_el_to_dir(az, el)
        np.testing.assert_allclose(np.linalg.norm(d), 1.0, atol=1e-9)
        az2, el2 = geo.dir_to_az_el(d)
        assert abs(geo.wrap_angle(az - az2)) < 1e-9
        assert abs(el - el2) < 1e-9


def test_look_at_points_forward():
    eye = np.array([0.0, 0.0, 1.0])
    target = np.array([0.0, 2.0, 1.0])
    R = geo.look_at_rotation(eye, target)
    p_cam = R @ (target - eye)
    # target straight ahead -> on optical axis, positive depth
    assert p_cam[2] > 0
    np.testing.assert_allclose(p_cam[:2], [0.0, 0.0], atol=1e-9)


def test_triangulate_recovers_point():
    p = np.array([2.0, 1.5, 1.0])
    o1 = np.array([0.0, 0.0, 0.0])
    o2 = np.array([3.0, 0.0, 0.0])
    d1, d2 = geo.normalize(p - o1), geo.normalize(p - o2)
    est = geo.triangulate_rays(np.stack([o1, o2]), np.stack([d1, d2]))
    np.testing.assert_allclose(est, p, atol=1e-6)


def test_angle_between():
    assert abs(geo.angle_between([1, 0, 0], [0, 1, 0]) - np.pi / 2) < 1e-9
    assert geo.angle_between([1, 0, 0], [1, 0, 0]) < 1e-9
