"""The show profile (sim/show.py): the target and the pushes are what the file says, a show run still passes CTL-2 and is repeatable, the normal runs are
untouched by it, and the CoppeliaSim marker follows the target without ever stopping a run."""
import pytest

from sim import bridge
from sim.plants.cartpole import CartPoleConfig
from sim.plants.coppelia import CoppeliaCartPole
from sim.pyecu import PythonEcu
from sim.show import CYCLE_S, MOVES, PUSHES, ShowProfile
from sim.tests.fake_coppelia import FakeSim

P = ShowProfile()


def test_the_target_starts_and_ends_at_zero_and_is_continuous():
    assert P.reference(0) == (0.0, 0.0)
    assert P.reference(int(CYCLE_S * 1e6) - 1)[0] == pytest.approx(0.0, abs=1e-9)      # so the cycle can repeat without a jump
    prev = P.reference(0)[0]
    for k in range(1, int(CYCLE_S * 1000) + 1):
        x = P.reference(k * 1000)[0]
        assert abs(x - prev) < 2e-3, f"the target jumps at {k} ms"                      # 2 mm per ms is 2 m/s: far above the peak speed
        prev = x


def test_the_target_speed_is_the_derivative_of_the_target():
    for t_s in (8.3, 9.0, 20.0, 41.5, 54.2):
        x1, _ = P.reference(int((t_s - 0.001) * 1e6))
        x2, _ = P.reference(int((t_s + 0.001) * 1e6))
        assert P.reference(int(t_s * 1e6))[1] == pytest.approx((x2 - x1) / 0.002, rel=0.02, abs=1e-4)


def test_the_target_stays_inside_the_track_with_room_for_the_overshoot():
    assert max(abs(m[1]) for m in MOVES) <= 0.7
    assert max(abs(P.reference(k * 10_000)[0]) for k in range(6000)) <= 0.7


def test_pushes_are_in_their_windows_and_never_during_a_move_or_its_settling():
    for at, force, length in PUSHES:
        assert P.push(int((at + length / 2) * 1e6)) == force
        for start, _, ramp in MOVES:
            assert not (start - 1.0 <= at <= start + ramp + 2.0), f"push at {at} s is too close to the move at {start} s"
    assert P.push(int(0.5e6)) == 0.0


def test_the_profile_repeats_every_cycle():
    for t_s in (3.1, 8.7, 21.0, 49.0):
        assert P.reference(int(t_s * 1e6)) == P.reference(int((t_s + CYCLE_S) * 1e6))
        assert P.push(int(t_s * 1e6)) == P.push(int((t_s + CYCLE_S) * 1e6))


def run(seconds, show, **kw):
    return bridge.Bridge(PythonEcu(), bridge.BridgeConfig(seconds=seconds, show=show, **kw)).run()


def test_a_show_run_moves_the_cart_and_passes_ctl2():
    r = run(30.0, True)
    s = r.summary
    assert s["ctl2_pass"], s
    assert s["peak_x_m"] > 0.4 and s["peak_theta_rad"] > 0.09          # something happens: the cart travels and the pole leans
    assert s["peak_x_m"] < 0.9 and s["peak_theta_rad"] < 0.16          # and CTL-2 (0.2 rad, 1 m) keeps a margin
    assert s["show"]["profile"] == "show" and s["show"]["pushes"] == len(PUSHES)
    assert len(r.show_rows) == s["steps"]
    assert s["checksum_errors"] == 0 and s["alive_errors"] == 0


def test_the_whole_profile_passes_ctl2_with_a_margin():
    s = run(60.0, True).summary
    assert s["ctl2_pass"] and s["peak_theta_rad"] < 0.16 and s["peak_x_m"] < 0.9 and s["peak_force_N"] < 19.0


def test_a_show_run_is_repeatable(tmp_path):
    a = run(12.0, True).write(tmp_path / "a")
    b = run(12.0, True).write(tmp_path / "b")
    assert a == b and "show.csv" in a


def test_a_normal_run_has_no_show_output_and_the_normal_push(tmp_path):
    r = run(5.0, False)
    assert "show" not in r.summary and r.show_rows == []
    h = r.write(tmp_path)
    assert "show.csv" not in h and not (tmp_path / "show.csv").exists()
    assert r.summary["peak_x_m"] < 0.1                                 # the 3 N tap and nothing else, as before


def test_the_sensor_reports_the_position_relative_to_the_target():
    r = run(12.0, True)
    row = r.show_rows[int(11.0 * 1000)]
    assert float(row[2]) == pytest.approx(0.5, abs=1e-6)               # the target after the first move is +0.5 m
    # the cart follows it: after 11 s it is close to 0.5 m (the 0.4 mm quantisation and the sensor noise are far below this)
    x = float(r.plant_rows[int(11.0 * 1000)][3])
    assert abs(x - 0.5) < 0.1


# ---- the CoppeliaSim marker -----------------------------------------------------------------------------
def test_the_marker_is_made_only_when_asked_and_follows_the_target():
    sim = FakeSim()
    plant = CoppeliaCartPole(CartPoleConfig(), sim=sim, marker=True)
    res = bridge.Bridge(PythonEcu(), bridge.BridgeConfig(seconds=11.0, show=True), plant=plant).run()
    assert res.summary["ctl2_pass"]
    marker = [o for o in sim.objs.values() if o["alias"] == "rt_target"]
    assert len(marker) == 1 and marker[0]["static"] and not marker[0]["respondable"]
    assert marker[0]["pos"][0] == pytest.approx(0.5, abs=0.02)         # drawn at the target, at most 10 ms late
    plain = FakeSim()
    CoppeliaCartPole(CartPoleConfig(), sim=plain)
    assert not [o for o in plain.objs.values() if o["alias"] == "rt_target"]


def test_the_marker_is_removed_with_the_rest_of_the_scene_on_the_next_reset():
    sim = FakeSim()
    plant = CoppeliaCartPole(CartPoleConfig(), sim=sim, marker=True)
    plant.reset(1)
    assert len([o for o in sim.objs.values() if o["alias"] == "rt_target"]) == 1


def test_a_marker_the_program_refuses_to_move_does_not_stop_the_run():
    class Refusing(FakeSim):
        def setObjectPosition(self, h, rel, pos):
            if self.state == self.simulation_advancing:
                raise Exception("not allowed while running")
            super().setObjectPosition(h, rel, pos)

    sim = Refusing()
    plant = CoppeliaCartPole(CartPoleConfig(), sim=sim, marker=True)
    res = bridge.Bridge(PythonEcu(), bridge.BridgeConfig(seconds=11.0, show=True), plant=plant).run()
    assert res.summary["ctl2_pass"]
    assert any("target marker move" in m for m in plant.setup_log)


def test_a_marker_that_cannot_be_made_is_reported_and_the_run_goes_on():
    class NoCylinder(FakeSim):
        def createPrimitiveShape(self, kind, sizes, options):
            if kind == self.primitiveshape_cylinder and sizes[0] < 0.03 and sizes[2] > 0.3:
                raise Exception("no such shape")
            return super().createPrimitiveShape(kind, sizes, options)

    sim = NoCylinder()
    plant = CoppeliaCartPole(CartPoleConfig(), sim=sim, marker=True)
    assert any("target marker" in m for m in plant.setup_log)
    res = bridge.Bridge(PythonEcu(), bridge.BridgeConfig(seconds=2.0, show=True), plant=plant).run()
    assert res.summary["ctl2_pass"]
