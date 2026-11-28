"""P1.3, CTL-1, CTL-2, T-25 (AC-1 on the Python side): the plain loop with a one-sample delay."""
from sim.closed_loop import run_closed_loop
from sim.plants.cartpole import NO_NOISE, CartPoleConfig


def test_60_s_balance_with_pushes_and_one_sample_delay():
    r = run_closed_loop(60.0, seed=1, delay_steps=1)
    assert r.ok                                          # CTL-2: within 0.2 rad, inside the track
    assert r.peak_theta < 0.0505                         # roadmap reference: about 0.05 rad (the start angle)
    assert r.peak_x < 0.08                               # roadmap reference: about 0.07 m
    assert r.peak_force < 20.0 and r.saturated_steps == 0


def test_several_seeds_all_balance():
    for seed in (2, 3, 4):
        assert run_closed_loop(20.0, seed=seed).ok


def test_the_loop_is_deterministic():
    a = run_closed_loop(5.0, seed=9, record=True)
    b = run_closed_loop(5.0, seed=9, record=True)
    c = run_closed_loop(5.0, seed=10, record=True)
    assert a.log == b.log and a.log != c.log


def test_the_ideal_sensor_loop_settles_to_the_origin():
    r = run_closed_loop(20.0, seed=1, push_n=0.0, config=CartPoleConfig(noise=NO_NOISE, theta0=0.05), record=True)
    t, theta, x, force = r.log[-1]
    assert abs(theta) < 2e-4 and abs(x) < 2e-3


def test_a_moderate_delay_is_tolerated_and_a_huge_one_is_not():
    assert run_closed_loop(10.0, seed=1, delay_steps=20).ok          # 20 ms
    assert not run_closed_loop(10.0, seed=1, delay_steps=150).ok     # 150 ms: far beyond the margin (E3 finds the real one)


def test_without_control_the_pole_falls():
    r = run_closed_loop(3.0, seed=1, config=CartPoleConfig(), delay_steps=10**6)   # the force never arrives
    assert not r.ok
