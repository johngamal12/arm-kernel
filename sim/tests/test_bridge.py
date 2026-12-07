"""SYN-1 to SYN-5, OBS-4, T-17, T-18, T-19: the lock-step bridge, driven by the Python stand-in ECU (no Renode needed)."""
import json
import pathlib
import tempfile

from sim import can_codec as cc
from sim.bridge import Bridge, BridgeConfig, BridgeSyncError, check_delays, main
from sim.closed_loop import run_closed_loop
from sim.pyecu import PythonEcu
from tools.can_rta import default_message_set, rta


def _run(seconds=5.0, ecu=None, **kw):
    return Bridge(ecu or PythonEcu(), BridgeConfig(seconds=seconds, **kw)).run()


def _raises(fn, exc):
    try:
        fn()
    except exc as e:
        return e
    return None


def test_balances_and_matches_the_python_reference():
    r = _run(20.0)
    ref = run_closed_loop(20.0, seed=1, delay_steps=1)
    s = r.summary
    assert s["ctl2_pass"] and s["peak_theta_rad"] < 0.0505 and s["peak_x_m"] < 0.08
    assert abs(s["peak_x_m"] - ref.peak_x) < 0.002            # same loop, same noise stream, same one-sample delay
    assert abs(s["peak_force_N"] - ref.peak_force) < 0.05


def test_one_sensor_frame_and_one_actuator_frame_per_millisecond():
    r = _run(5.0)
    to_ecu = [row for row in r.bridge_rows if row[3] == "0x100" and row[4] == "bridge->ecu"]
    to_bridge = [row for row in r.bridge_rows if row[3] == "0x200" and row[4] == "ecu->bridge"]
    assert len(to_ecu) == 5000 and len(to_bridge) >= 4998
    assert r.summary["checksum_errors"] == 0 and r.summary["alive_errors"] == 0


def test_the_ecu_is_only_written_at_sub_step_boundaries():
    r = _run(2.0)
    for step, t_plant, t_renode, cid, direction, delay, wait in r.bridge_rows:
        if direction == "bridge->ecu":
            assert t_renode % 250 == 0 and 0 <= wait < 250


def test_delay_is_bus_delay_plus_lock_step_quantisation():
    for sub in (100, 250, 500, 1000):
        r = _run(1.0, substep_us=sub)
        assert check_delays(r) == [], sub
        for step, t_sample, bus_s, inject_wait, ecu_us, bus_a, total in r.delay_rows:
            assert bus_s == 135
            assert 0 <= inject_wait < sub and ecu_us == sub
            assert total == bus_s + inject_wait + ecu_us + bus_a
            if sub <= 250:
                assert bus_a == 95                                     # idle bus: just the frame time
            else:
                # with big sub-steps the actuator frame is queued at the same instant as the next sensor frame,
                # and the lower ID (0x100) wins: the actuator frame waits one frame time
                assert bus_a in (95, 95 + 135)


def test_with_background_load_every_frame_stays_under_its_bound():
    r = _run(10.0, background=True)
    bound = rta(default_message_set())
    worst = {}
    for t_submit, t_start, t_end, cid, dlc, data, source in r.trace_rows:
        cid = int(cid, 16)
        worst[cid] = max(worst.get(cid, 0), t_end - t_submit)
    assert set(worst) >= {0x100, 0x200, 0x300, 0x400, 0x500, 0x600}
    for cid, latency in worst.items():
        assert latency <= bound[cid], (hex(cid), latency, bound[cid])
    assert r.summary["ctl2_pass"] and check_delays(r) == []
    limit = bound[0x100] + 250 + 250 + bound[0x200]                    # bus bounds + one sub-step per direction
    assert r.summary["sense_to_actuation_us"]["max"] <= limit
    assert r.summary["ecu"]["rx_ignored"] > 0 and r.summary["ecu"]["rx_frames"] == r.summary["steps"]


def test_two_runs_with_the_same_seed_are_byte_identical():
    with tempfile.TemporaryDirectory() as d:
        a = _run(4.0, background=True).write(pathlib.Path(d) / "a")
        b = _run(4.0, background=True).write(pathlib.Path(d) / "b")
        c = _run(4.0, background=True, seed=2).write(pathlib.Path(d) / "c")
    assert a == b
    assert a["plant.csv"] != c["plant.csv"]                            # another seed: other noise


def test_a_wrong_frame_counter_is_caught():
    class Lying(PythonEcu):
        def tx_count(self):
            return super().tx_count() + 1
    assert _raises(lambda: _run(1.0, ecu=Lying()), BridgeSyncError)
    assert _raises(lambda: _run(1.0, ecu=Lying(), counter_every=4), BridgeSyncError)


def test_a_frame_the_bridge_never_read_is_caught():
    class Leaky(PythonEcu):
        def drain(self):
            return super().drain()[:0]                                 # frames exist but are never delivered
    assert _raises(lambda: _run(1.0, ecu=Leaky()), BridgeSyncError)


def test_a_silent_ecu_fails_fast_with_a_hint():
    class Silent(PythonEcu):
        def run_for_us(self, n):
            self._inbox.clear()
            self.t_us += n
    e = _raises(lambda: _run(5.0, ecu=Silent()), RuntimeError)
    assert e is not None and "ECU_REF_LOOP" in str(e)


def test_config_is_validated():
    assert _raises(lambda: BridgeConfig(substep_us=300), ValueError)
    assert _raises(lambda: BridgeConfig(apply_at="middle"), ValueError)


def _first_force_step(r):
    return next(int(row[0]) for row in r.plant_rows if float(row[4]) != 0.0)


def test_apply_at_end_acts_one_step_earlier_than_apply_at_start():
    start, end = _run(3.0, apply_at="start"), _run(3.0, apply_at="end")
    assert start.summary["ctl2_pass"] and end.summary["ctl2_pass"]
    assert _first_force_step(start) == _first_force_step(end) + 1


def test_fault_frames_are_recorded_and_do_not_disturb_the_delay_matching():
    class Faulty(PythonEcu):
        def run_for_us(self, n):
            super().run_for_us(n)
            if self.t_us == 100_000:
                self._outbox.append((self.t_us - 5, cc.ID_FAULT, False, cc.encode_0x700(cc.FAULT_STALE_SAMPLE, 1, 1, self.t_us)))
                self._tx += 1
    r = _run(1.0, ecu=Faulty())
    assert r.summary["fault_frames"] == 1 and r.faults[0][1].code == cc.FAULT_STALE_SAMPLE
    assert check_delays(r) == [] and r.summary["unmatched_actuator_frames"] == 0


def test_the_cli_writes_the_files_and_repeat_compares_them():
    with tempfile.TemporaryDirectory() as d:
        assert main(["--ecu", "python", "--seconds", "3", "--repeat", "2", "--out", d]) == 0
        for run in ("run1", "run2"):
            for name in ("bridge.csv", "delay.csv", "plant.csv", "can_trace.csv", "summary.json"):
                assert (pathlib.Path(d) / run / name).exists()
        s = json.loads((pathlib.Path(d) / "run1" / "summary.json").read_text())
        assert s["ctl2_pass"] is True and s["substep_us"] == 250
