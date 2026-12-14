"""The CoppeliaSim plant adapter against a stand-in for CoppeliaSim's API (sim/tests/fake_coppelia.py): scene layout, signs, force and
friction bookkeeping, lock-step, and a whole bridge run. The real program is checked by tools/coppelia_check.py."""
import math

import pytest

from sim import bridge
from sim.plants.base import Plant
from sim.plants.cartpole import NO_NOISE, CartPole, CartPoleConfig
from sim.plants.coppelia import CoppeliaCartPole
from sim.pyecu import PythonEcu
from tools.lqr_design import Params
from sim.tests.fake_coppelia import FakeSim

CFG = CartPoleConfig(noise=NO_NOISE)


def test_it_implements_the_adapter_interface():
    p = CoppeliaCartPole(CFG, sim=FakeSim())
    assert isinstance(p, Plant)


def test_scene_is_built_in_lock_step_mode():
    sim = FakeSim()
    p = CoppeliaCartPole(CFG, sim=sim)
    aliases = sorted(o["alias"] for o in sim.objs.values())
    assert aliases == ["Floor", "rt_cart", "rt_hinge", "rt_pole", "rt_rail", "rt_slider"]
    assert sim.stepping and sim.state == sim.simulation_advancing
    p.reset(5)                                         # a second reset replaces the scene instead of adding to it
    assert sorted(o["alias"] for o in sim.objs.values()) == aliases


def test_initial_state_and_signs():
    sim = FakeSim()
    p = CoppeliaCartPole(CFG, sim=sim)
    assert sim.x_sign == pytest.approx(1.0) and sim.th_sign == pytest.approx(1.0)     # +x and "leans towards +x"
    assert p.true_state().theta == pytest.approx(CFG.theta0)
    assert p.true_state().x == 0.0


def _run_both(cfg):
    sim = FakeSim()
    c, ref = CoppeliaCartPole(cfg, sim=sim), CartPole(cfg)
    c.reset(1); ref.reset(1)
    for k in range(400):
        u = 3.0 * math.sin(k * 0.01) + (25.0 if k == 100 else 0.0)        # includes one saturated command
        if k == 200:
            c.set_disturbance(3.0); ref.set_disturbance(3.0)
        c.step(1e-3, u); ref.step(1e-3, u)
    return sim, c, ref, [abs(x - y) for x, y in zip(c.true_state().as_tuple(), ref.true_state().as_tuple())]


def test_same_trajectory_as_the_python_plant_without_friction():
    # no friction: the force bookkeeping (actuator, saturation, push) is exact, to rounding
    sim, c, ref, err = _run_both(CartPoleConfig(noise=NO_NOISE, params=Params(cart_friction=0.0)))
    assert max(err) < 1e-9
    assert c.saturation_count == ref.saturation_count == 1
    assert sim.step_calls == 400 and sim.add_force_calls == 400        # one force per simulation step: addForce acts for one step only


def test_friction_is_applied_as_a_force_with_one_step_of_lag():
    # the friction force uses the velocity at the start of each 1 ms step (CoppeliaSim has no friction on a free joint): a small, known error
    _, _, _, err = _run_both(CFG)
    assert max(err) < 5e-4


def test_a_positive_force_pushes_the_cart_towards_plus_x():
    p = CoppeliaCartPole(CFG, sim=FakeSim())
    for _ in range(100):
        p.step(1e-3, 10.0)
    assert p.true_state().x > 0 and p.true_state().x_dot > 0
    assert p.true_state().theta_dot < 0          # accelerating the cart to +x rotates the pole back towards -x


def test_a_longer_plant_step_is_several_simulation_steps():
    sim = FakeSim()
    p = CoppeliaCartPole(CFG, sim=sim)
    p.step(5e-3, 1.0)
    assert sim.step_calls == 5 and sim.add_force_calls == 5


def test_settings_an_older_coppeliasim_rejects_are_reported_not_fatal():
    sim = FakeSim(reject={"setArrayParam", "setBoolParam"})
    p = CoppeliaCartPole(CFG, sim=sim)
    assert any("gravity" in m for m in p.setup_log) and any("realtime" in m for m in p.setup_log)
    p.step(1e-3, 0.0)


def test_whole_bridge_run_with_the_coppelia_plant():
    sim = FakeSim()
    plant = CoppeliaCartPole(CartPoleConfig(), sim=sim)
    res = bridge.Bridge(PythonEcu(), bridge.BridgeConfig(seconds=1.0), plant=plant).run()
    assert res.summary["ctl2_pass"] and res.summary["checksum_errors"] == 0 and res.summary["actuator_frames"] >= 990
    assert sim.step_calls == 1000


def test_close_stops_the_simulation():
    sim = FakeSim()
    p = CoppeliaCartPole(CFG, sim=sim)
    p.close()
    assert sim.state == sim.simulation_stopped
