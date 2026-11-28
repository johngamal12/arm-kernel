"""BUS-1, BUS-2, BUS-3, T-21 (AC-4): the bus model against the analytic response-time bound (roadmap section 5.5)."""
from sim import can_codec as cc
from sim.bus import Bus, Frame, LoadGenerator, LoadSpec
from tools import can_rta as rta_mod
from tools.can_rta import Message, default_message_set, frame_time_us, periodic_releases, rta, run_bus, simulate, utilisation

MSGS = default_message_set()


def _raises(fn, exc=ValueError):
    try:
        fn()
    except exc:
        return True
    return False


# ---------------------------------------------------------------- analysis
def test_frame_times():
    assert frame_time_us(8) == 135 and frame_time_us(4) == 95            # BUS-1, roadmap section 5.5
    assert frame_time_us(8, bit_time_us=2) == 270                        # 500 kbit/s


def test_bounds_match_the_roadmap():
    b = rta(MSGS)
    assert b[0x100] == 270 and b[0x200] == 365 and b[0x700] == 905


def test_bus_load_is_28_1_percent():
    assert round(utilisation(MSGS) * 100, 1) == 28.1


def test_blocking_and_interference_add_up():
    b = rta(MSGS)
    assert b[0x100] == 135 + 135                       # one lower-priority frame in flight, then itself
    assert b[0x200] == 135 + 135 + 95                  # plus one 0x100


def test_rta_flags_overload():
    overload = [Message(0x100, 200, 8), Message(0x200, 200, 8)]    # 2 x 135 us every 200 us
    assert rta(overload)[0x200] is None


def test_critical_instant_reaches_the_bound_minus_one_microsecond():
    b = rta(MSGS)
    assert rta_mod.critical_instant(MSGS, 0x100) == 269              # roadmap: 269 and 364 us
    assert rta_mod.critical_instant(MSGS, 0x200) == 364
    for m in MSGS:
        assert rta_mod.critical_instant(MSGS, m.can_id) <= b[m.can_id]


def test_simulated_worst_case_never_exceeds_the_bound():
    b = rta(MSGS)
    for seed in range(40):
        worst = simulate(MSGS, 200_000, seed=seed)
        for can_id, latency in worst.items():
            assert latency <= b[can_id], (seed, hex(can_id), latency, b[can_id])


def test_bound_holds_with_release_jitter():
    jittery = [Message(m.can_id, m.period_us, m.dlc, jitter_us=300, event=m.event) for m in MSGS]
    b = rta(jittery)
    for seed in range(30):
        for can_id, latency in simulate(jittery, 200_000, seed=seed).items():
            assert latency <= b[can_id], (seed, hex(can_id))


# ---------------------------------------------------------------- online bus
def _feed_in_windows(releases, window_us, horizon_us):
    """Drive the online bus the way the bridge does: queue what is released in the next window, then advance."""
    bus, rel, i = Bus(), sorted(releases), 0
    for t in range(0, horizon_us + 10_000, window_us):
        while i < len(rel) and rel[i][0] < t + window_us:
            tt, cid, dlc = rel[i]
            bus.submit(Frame(cid, bytes(dlc)), tt, "bridge")
            i += 1
        bus.deliver_due(t + window_us, "ecu")
    return bus


def _as_tuples(log):
    return [(r.frame.can_id, r.t_submit, r.t_start, r.t_end) for r in log]


def test_online_bus_equals_the_offline_simulation():
    for seed in range(10):
        rel = periodic_releases(MSGS, 120_000, seed=seed)
        offline = run_bus(rel)
        bus = Bus()
        for t, cid, dlc in rel:                                          # everything queued up front
            bus.submit(Frame(cid, bytes(dlc)), t, "bridge")
        bus.deliver_due(10**9)
        assert _as_tuples(bus.log) == offline


def test_online_bus_equals_the_offline_simulation_in_lock_step_windows():
    for window in (250, 100, 1000):                                      # sub-step sizes, and one plant step
        for seed in range(5):
            rel = periodic_releases(MSGS, 120_000, seed=seed)
            assert _as_tuples(_feed_in_windows(rel, window, 120_000).log) == run_bus(rel), (window, seed)


def test_online_latency_stays_under_the_bound():
    b = rta(MSGS)
    rel = periodic_releases(MSGS, 400_000, seed=1)
    for r in _feed_in_windows(rel, 250, 400_000).log:
        assert r.latency_us <= b[r.frame.can_id]


def test_lowest_id_wins_and_frames_do_not_preempt():
    bus = Bus()
    bus.submit(Frame(0x600, bytes(8)), 0, "bridge")                      # starts at once, 135 us
    bus.submit(Frame(0x100, bytes(8)), 10, "bridge")                     # higher priority but must wait
    bus.submit(Frame(0x300, bytes(8)), 20, "bridge")
    bus.deliver_due(10_000)
    order = [(r.frame.can_id, r.t_start, r.t_end) for r in bus.log]
    assert order == [(0x600, 0, 135), (0x100, 135, 270), (0x300, 270, 405)]


def test_equal_ids_go_in_submission_order():
    bus = Bus()
    for k in range(3):
        bus.submit(Frame(0x200, bytes([k])), 0, "ecu")
    bus.deliver_due(10_000)
    assert [r.frame.data[0] for r in bus.log] == [0, 1, 2]


def test_idle_bus_starts_at_the_submit_time():
    bus = Bus()
    bus.submit(Frame(0x100, bytes(8)), 5_000, "bridge")
    rec = bus.deliver_due(10_000)[0]
    assert rec.t_start == 5_000 and rec.t_end == 5_135 and rec.latency_us == 135


def test_deliver_due_returns_only_finished_frames_and_only_once():
    bus = Bus()
    bus.submit(Frame(0x100, bytes(8)), 0, "bridge")
    assert bus.deliver_due(134, "ecu") == []                             # last bit not yet on the wire
    assert [r.t_end for r in bus.deliver_due(135, "ecu")] == [135]
    assert bus.deliver_due(10_000, "ecu") == []                          # not handed out twice


def test_direction_is_respected():
    bus = Bus()
    bus.submit(Frame(0x100, bytes(8)), 0, "bridge")
    bus.submit(Frame(0x200, bytes(4)), 0, "ecu")
    to_ecu = bus.deliver_due(10_000, "ecu")
    to_bridge = bus.deliver_due(10_000, "bridge")
    assert [r.frame.can_id for r in to_ecu] == [0x100]
    assert [r.frame.can_id for r in to_bridge] == [0x200]


def test_a_frame_queued_at_the_advance_time_still_arbitrates():
    bus = Bus()
    bus.submit(Frame(0x500, bytes(8)), 0, "bridge")
    bus.deliver_due(1_000, "ecu")                                        # bus idle again from 135 us
    bus.submit(Frame(0x600, bytes(8)), 1_000, "bridge")
    bus.deliver_due(1_000, "ecu")                                        # same instant: nothing committed yet
    bus.submit(Frame(0x100, bytes(8)), 1_000, "bridge")                  # same instant, higher priority
    bus.deliver_due(10_000, "ecu")
    assert [r.frame.can_id for r in bus.log] == [0x500, 0x100, 0x600]


def test_queueing_in_the_past_is_rejected():
    bus = Bus()
    bus.deliver_due(1_000, "ecu")
    assert _raises(lambda: bus.submit(Frame(0x100, bytes(8)), 999, "bridge"))
    bus.submit(Frame(0x100, bytes(8)), 1_000, "bridge")                  # exactly the horizon is fine


def test_bad_arguments():
    assert _raises(lambda: Frame(0x800, bytes(8)))
    assert _raises(lambda: Frame(0x100, bytes(9)))
    assert _raises(lambda: Bus().submit(Frame(0x100), 0, "plant"))
    assert _raises(lambda: Bus().deliver_due(0, "plant"))


def test_newest_actuator_is_the_latest_finished_0x200():
    bus = Bus()
    for k, t in enumerate((0, 1_000, 2_000)):
        bus.submit(Frame(cc.ID_ACTUATOR, cc.encode_0x200(float(k), k)), t, "ecu")
    assert bus.newest_actuator(50) is None                               # first frame is still on the wire
    assert bus.newest_actuator(1_500).frame.data == cc.encode_0x200(1.0, 1)
    assert bus.newest_actuator(10_000).frame.data == cc.encode_0x200(2.0, 2)


def test_newest_ignores_other_ids():
    bus = Bus()
    bus.submit(Frame(0x100, bytes(8)), 0, "bridge")
    assert bus.newest_actuator(10_000) is None


def test_busy_fraction():
    bus = Bus()
    bus.submit(Frame(0x100, bytes(8)), 0, "bridge")
    bus.submit(Frame(0x200, bytes(4)), 0, "ecu")
    bus.deliver_due(10_000)
    assert abs(bus.busy_fraction(0, 1_000) - 0.230) < 1e-9


# ---------------------------------------------------------------- background load
def _load_specs():
    return [LoadSpec(m.can_id, m.period_us, m.dlc, jitter_us=200) for m in MSGS if 0x300 <= m.can_id <= 0x600]


def test_load_generator_is_deterministic_and_seeded():
    def run(seed):
        bus, gen = Bus(), LoadGenerator(_load_specs(), seed)
        for t in range(1_000, 100_001, 1_000):
            gen.release_until(bus, t)
            bus.deliver_due(t)
        return _as_tuples(bus.log)
    assert run(1) == run(1)
    assert run(1) != run(2)


def test_load_generator_sends_each_frame_once_at_the_right_rate():
    bus, gen = Bus(), LoadGenerator([LoadSpec(0x300, 5_000, 8)], seed=0)
    for t in range(1_000, 100_001, 1_000):
        gen.release_until(bus, t)
        gen.release_until(bus, t)                                        # asking twice must not duplicate
        bus.deliver_due(t)
    assert len(bus.log) == 20                                            # 100 ms / 5 ms
    assert [r.t_submit for r in bus.log] == list(range(0, 100_000, 5_000))


def test_background_load_alone_adds_about_five_percent():
    bus, gen = Bus(), LoadGenerator([LoadSpec(m.can_id, m.period_us, m.dlc) for m in MSGS if 0x300 <= m.can_id <= 0x600])
    for t in range(1_000, 400_001, 1_000):
        gen.release_until(bus, t)
        bus.deliver_due(t)
    assert abs(bus.busy_fraction(0, 400_000) - 0.0506) < 0.003
