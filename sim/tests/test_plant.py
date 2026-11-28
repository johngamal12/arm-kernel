"""PLN-1, PLN-2, SYN-7, T-23: plant model, seeded noise, quantisation, saturation."""
import math

from sim import can_codec as cc
from sim.plants.base import Plant
from sim.plants.cartpole import NO_NOISE, CartPole, CartPoleConfig, SensorNoise


def _rate(theta0, t1, t2):
    """Growth rate of the free-falling pole between t1 and t2 seconds, no control, ideal sensors."""
    p = CartPole(CartPoleConfig(noise=NO_NOISE, theta0=theta0))
    p.reset(1)
    n1, n2, th = int(round(t1 * 1000)), int(round(t2 * 1000)), {}
    for k in range(1, n2 + 1):
        p.step(1e-3, 0.0)
        if k in (n1, n2):
            th[k] = p.true_state().theta
    return math.log(th[n2] / th[n1]) / (t2 - t1)


def test_free_fall_grows_at_the_unstable_pole():
    # small start so the motion stays linear; window late enough for the stable mode (-3.977/s) to have died out
    assert abs(_rate(0.001, 0.8, 1.2) - 3.971) < 0.02


def test_free_fall_from_0_01_rad():
    # the roadmap's 0.01 rad start: nonlinearity costs about 1%, so the tolerance is wider
    assert abs(_rate(0.01, 0.6, 0.75) - 3.971) < 0.12


def test_it_implements_the_adapter_interface():
    p = CartPole()
    assert isinstance(p, Plant)
    for name in ("reset", "step", "state"):
        assert callable(getattr(p, name))


def _bytes_for(seed, steps=200):
    p = CartPole(CartPoleConfig(theta0=0.02))
    p.reset(seed)
    out = bytearray()
    for k in range(steps):
        out += cc.encode_0x100(p.state())
        p.step(1e-3, 0.5 * math.sin(k / 20))
    return bytes(out)


def test_same_seed_same_bytes():
    assert _bytes_for(7) == _bytes_for(7)
    assert _bytes_for(7) != _bytes_for(8)


def test_reset_restores_the_run():
    p = CartPole()
    p.reset(3)
    first = [p.state()] + [(p.step(1e-3, 1.0), p.state())[1] for _ in range(50)]
    p.reset(3)
    second = [p.state()] + [(p.step(1e-3, 1.0), p.state())[1] for _ in range(50)]
    assert first == second


def test_noise_off_means_exact_up_to_quantisation():
    p = CartPole(CartPoleConfig(noise=NO_NOISE, theta0=0.0123456))
    p.reset(0)
    assert abs(p.state().theta - 0.0123456) <= cc.SCALE_THETA / 2 + 1e-12


def test_measurement_is_on_the_can_grid():
    p = CartPole()
    p.reset(5)
    for _ in range(100):
        p.step(1e-3, 0.3)
        s = p.state()
        for v, scale in ((s.theta, cc.SCALE_THETA), (s.theta_dot, cc.SCALE_THETA_DOT), (s.x, cc.SCALE_X), (s.x_dot, cc.SCALE_X_DOT)):
            assert abs(v / scale - round(v / scale)) < 1e-6


def test_noise_has_roughly_the_configured_size():
    sigma = SensorNoise(theta=5e-3, theta_dot=0.0, x=0.0, x_dot=0.0)
    p = CartPole(CartPoleConfig(noise=sigma, theta0=0.0))
    p.reset(11)
    vals = []
    for _ in range(2000):
        vals.append(p.state().theta)
        p.step(1e-3, 0.0)                      # the pole barely moves in 2 s from rest at 0 rad
    mean = sum(vals) / len(vals)
    std = math.sqrt(sum((v - mean) ** 2 for v in vals) / len(vals))
    assert 0.8 * 5e-3 < std < 1.2 * 5e-3


def test_state_does_not_change_between_steps():
    p = CartPole()
    p.reset(2)
    p.step(1e-3, 0.0)
    assert p.state() == p.state()


def test_force_saturates_at_the_limit():
    p = CartPole(CartPoleConfig(noise=NO_NOISE))
    p.reset(0)
    p.step(1e-3, 100.0)
    assert p.last_force == 20.0 and p.saturation_count == 1
    p.step(1e-3, -100.0)
    assert p.last_force == -20.0 and p.saturation_count == 2
    p.step(1e-3, 5.0)
    assert p.last_force == 5.0 and p.saturation_count == 2


def test_non_finite_command_is_rejected():
    p = CartPole()
    for bad in (float("nan"), float("inf")):
        try:
            p.step(1e-3, bad)
        except ValueError:
            continue
        raise AssertionError("a non-finite command must raise")


def test_rk4_substeps_converge():
    # one 1 ms RK4 step against ten 0.1 ms steps: the difference must be tiny
    cfg_a = CartPoleConfig(noise=NO_NOISE, theta0=0.1, max_internal_dt=1e-3)
    cfg_b = CartPoleConfig(noise=NO_NOISE, theta0=0.1, max_internal_dt=1e-4)
    a, b = CartPole(cfg_a), CartPole(cfg_b)
    a.reset(0), b.reset(0)
    for _ in range(300):
        a.step(1e-3, 2.0)
        b.step(1e-3, 2.0)
    assert max(abs(x - y) for x, y in zip(a.true_state().as_tuple(), b.true_state().as_tuple())) < 1e-6


def test_positive_force_moves_the_cart_right_and_tips_the_pole_left():
    p = CartPole(CartPoleConfig(noise=NO_NOISE, theta0=0.0))
    p.reset(0)
    for _ in range(50):
        p.step(1e-3, 5.0)
    s = p.true_state()
    assert s.x > 0 and s.x_dot > 0 and s.theta < 0     # pushing the cart out from under the pole tips it back


def test_disturbance_acts_without_saturation():
    p = CartPole(CartPoleConfig(noise=NO_NOISE, theta0=0.0))
    p.reset(0)
    p.set_disturbance(50.0)
    p.step(1e-3, 0.0)
    assert p.saturation_count == 0 and p.true_state().x_dot > 0


def test_peaks_and_limits_are_tracked():
    p = CartPole(CartPoleConfig(noise=NO_NOISE, theta0=0.05))
    p.reset(0)
    assert p.within_limits
    for _ in range(600):                               # falls over with no control
        p.step(1e-3, 0.0)
    assert p.peak_theta > 0.2 and not p.within_limits
