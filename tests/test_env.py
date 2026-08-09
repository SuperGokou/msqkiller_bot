import numpy as np

from sim import geometry as geo
from sim.env import DataLinkEnv


def base_config():
    return dict(
        world=dict(bounds=[4.0, 4.0, 2.5], dt=0.02, max_steps=200),
        insects=[dict(species="mosquito", count=2)],
        cameras=[
            dict(name="A", pos=[0.2, 0.2, 2.3], look_at=[2.0, 2.0, 1.0],
                 fx=600, fy=600, width=1280, height=720, pixel_noise=1.0,
                 max_range=8.0, miss_prob=0.0),
            dict(name="B", pos=[3.8, 0.2, 2.3], look_at=[2.0, 2.0, 1.0],
                 fx=600, fy=600, width=1280, height=720, pixel_noise=1.0,
                 max_range=8.0, miss_prob=0.0),
        ],
        radars=[dict(name="R1", pos=[0.2, 2.0, 0.4], look_at=[2.5, 2.0, 1.2],
                     fov=0.9, max_range=8.0, miss_prob=0.0)],
        emitters=[dict(name="C", pos=[2.0, 3.8, 2.3], slew_rate=6.28,
                       beam_half_angle=0.02, dwell_time=0.06, max_range=8.0)],
    )


def test_reset_returns_obs_and_truth():
    env = DataLinkEnv(base_config(), seed=1)
    obs, info = env.reset(seed=1)
    assert set(obs.keys()) == {"cameras", "radars"}
    assert set(obs["cameras"].keys()) == {"A", "B"}
    assert set(obs["radars"].keys()) == {"R1"}
    assert len(info["insects"]) == 2
    assert env.live_count == 2


def test_step_advances_time():
    env = DataLinkEnv(base_config(), seed=1)
    env.reset(seed=1)
    obs, r, term, trunc, info = env.step({})
    assert info["step"] == 1
    assert info["time"] > 0


def test_emitter_kills_aligned_target():
    env = DataLinkEnv(base_config(), seed=2)
    _, info = env.reset(seed=2)
    e = env.emitters[0]
    target = info["insects"][0]["pos"]
    az, el = geo.dir_to_az_el(target - e.pos)
    e.az, e.el = az, el  # pre-aim directly at a live insect
    killed = False
    for _ in range(5):  # dwell_time 0.06s, dt 0.02s -> 3 ticks
        # keep re-aiming at the (moving) same insect using ground truth for the test
        live = [i for i in info["insects"] if i["alive"]]
        if not live:
            killed = True
            break
        tp = live[0]["pos"]
        az, el = geo.dir_to_az_el(tp - e.pos)
        _, r, _, _, info = env.step({"C": dict(az=az, el=el, fire=True, target_pos=tp)})
        if info["kills_this_step"]:
            killed = True
            break
    assert killed


def test_full_greedy_episode_runs():
    from sim.demo import run_episode
    m = run_episode(base_config(), seed=3, max_steps=200)
    assert m["n_targets"] == 2
    assert 0 <= m["kills"] <= 2
    assert m["steps"] > 0
