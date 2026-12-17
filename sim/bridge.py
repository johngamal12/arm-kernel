"""The lock-step bridge (SYN-1 to SYN-5, OBS-4, P1.9 to P1.12): the only source of time.

Per plant step (1 ms): sample the plant, queue the 0x100 frame on the bus model, then advance the ECU in sub-steps
(default 250 us). Frames are written into the ECU only while it is paused (SYN-3); the frames it sent in a sub-step are
read after it, checked against the firmware's frame counter, and queued on the bus model at the end of the sub-step.
The force from the newest actuator frame that has finished on the bus is applied to the plant.

    py -m sim.bridge --ecu python                              dry run with the Python stand-in ECU, no Renode
    py -m sim.bridge --ecu renode --renode C:\\renode\\renode.exe --seconds 5 --out build\\bridge1
    py -m sim.bridge --ecu renode --renode ... --seconds 60 --repeat 2     P1.10 and P1.11 (AC-5)

apply = "start" (default): the force that has arrived by the START of a plant step is applied for that step, so a force
computed from the sample at t_k acts from t_(k+1): the one-sample delay of the Python reference loop. Causal.
apply = "end": the roadmap's pseudo-loop (before = t_plant + 1000): a force that arrives inside the step is applied to
the whole step, which acts on the plant up to 1 ms before the frame existed. Less delay, not causal; for comparison only.

Every time is an integer number of microseconds of EMULATED time (NFR-2). Nothing in the output files depends on the
host clock, so two runs with the same seed give byte-identical files (AC-5).
"""
import argparse
import csv
import hashlib
import json
import sys
import time
from collections import deque
from dataclasses import dataclass, field, replace
from pathlib import Path

from sim import can_codec as cc
from sim.bus import Bus, Frame, LoadGenerator, LoadSpec
from sim.plants.cartpole import CartPole, CartPoleConfig
from sim.show import ShowProfile
from tools.can_rta import default_message_set

PUSH_N, PUSH_PERIOD_S, PUSH_LEN_S = 3.0, 3.0, 0.02       # same disturbance as sim/closed_loop.py
FAIL_FAST_STEPS = 20                                     # no actuator frame after 20 ms: the firmware is not answering


class BridgeSyncError(RuntimeError):
    """The frames the bridge read do not match the firmware's frame counter (SYN-3)."""


@dataclass(frozen=True)
class BridgeConfig:
    seconds: float = 60.0
    seed: int = 1
    plant_step_us: int = 1000
    substep_us: int = 250                  # P1.6 on this machine: 100 us costs 5.66 ms per sub-step, over the 3 ms budget
    apply_at: str = "start"
    push_n: float = PUSH_N
    push_period_s: float = PUSH_PERIOD_S
    push_len_s: float = PUSH_LEN_S
    background: bool = False               # add the roadmap's background frames (0x300 to 0x600) from the bridge
    warmup_samples: int = 0                # the first N samples are not held to the ECU answer limit (start-up lag of a kernel run)
    max_ecu_us: int = 0                    # 0: the ECU must answer within one sub-step; a kernel run may need more (its tick is 100 us)
    counter_every: int = 1                 # compare the frame counter every N sub-steps (cumulative, so nothing is missed)
    show: bool = False                     # scripted pushes and a moving cart target (sim/show.py); replaces the periodic tap
    plant: CartPoleConfig = field(default_factory=CartPoleConfig)

    def __post_init__(self):
        if self.plant_step_us % self.substep_us:
            raise ValueError("the sub-step must divide the plant step")
        if self.apply_at not in ("start", "end"):
            raise ValueError("apply_at must be 'start' or 'end'")


@dataclass
class BridgeResult:
    cfg: BridgeConfig
    summary: dict
    bridge_rows: list
    delay_rows: list
    plant_rows: list
    trace_rows: list
    faults: list
    wall_s: float = 0.0
    show_rows: list = field(default_factory=list)      # only in show runs: (step, t_us, x_ref m, push N)

    FILES = ("bridge.csv", "delay.csv", "plant.csv", "can_trace.csv", "summary.json")

    def write(self, out_dir):
        out = Path(out_dir)
        out.mkdir(parents=True, exist_ok=True)
        tables = {
            "bridge.csv": (("step", "t_plant_us", "t_renode_us", "can_id", "direction", "delay_us", "wait_us"), self.bridge_rows),
            "delay.csv": (("sample_step", "t_sample_us", "bus_sensor_us", "inject_wait_us", "ecu_us", "bus_actuator_us", "total_us"), self.delay_rows),
            "plant.csv": (("step", "t_us", "theta_rad", "x_m", "force_applied_N"), self.plant_rows),
            "can_trace.csv": (("t_submit_us", "t_start_us", "t_end_us", "can_id", "dlc", "data_hex", "source"), self.trace_rows),
        }
        for name, (header, rows) in tables.items():
            with open(out / name, "w", encoding="utf-8", newline="\n") as f:
                w = csv.writer(f, lineterminator="\n")
                w.writerow(header)
                w.writerows(rows)
        if self.show_rows:
            with open(out / "show.csv", "w", encoding="utf-8", newline="\n") as f:
                w = csv.writer(f, lineterminator="\n")
                w.writerow(("step", "t_us", "x_ref_m", "push_N"))
                w.writerows(self.show_rows)
        (out / "summary.json").write_text(json.dumps(self.summary, indent=2, sort_keys=True) + "\n", encoding="utf-8", newline="\n")
        names = self.FILES + (("show.csv",) if self.show_rows else ())
        return {n: hashlib.sha256((out / n).read_bytes()).hexdigest() for n in names}


def _f(v):
    return f"{v:.9f}"


class Bridge:
    def __init__(self, ecu, cfg=BridgeConfig(), plant=None):
        self.ecu, self.cfg = ecu, cfg
        self.plant = plant or CartPole(cfg.plant)

    def run(self, progress=None):
        cfg, ecu, plant = self.cfg, self.ecu, self.plant
        step_us, sub_us = cfg.plant_step_us, cfg.substep_us
        n_steps, n_sub = round(cfg.seconds * 1e6 / step_us), step_us // sub_us
        plant.reset(cfg.seed)
        bus, checker = Bus(), cc.ActuatorChecker()
        gen = None
        if cfg.background:
            gen = LoadGenerator([LoadSpec(m.can_id, m.period_us, m.dlc) for m in default_message_set() if 0x300 <= m.can_id <= 0x600], cfg.seed)
        bridge_rows, delay_rows, plant_rows, faults, show_rows = [], [], [], [], []
        profile = ShowProfile() if cfg.show else None
        pending = deque()                 # sensor frames handed to the ECU, waiting for their actuator frame
        st = {"u": 0.0, "t_renode": 0, "drained": 0, "no_new_force": 0, "unmatched": 0, "sub": 0}
        period = round(cfg.push_period_s * 1e6 / step_us)
        plen = round(cfg.push_len_s * 1e6 / step_us)
        peak_f, t0 = 0.0, time.perf_counter()

        def collect(k, t_us):
            """Actuator and fault frames that have finished on the bus by t_us: update the force, log, match delays."""
            got_force = False
            for rec in bus.deliver_due(t_us, "bridge"):
                cid = rec.frame.can_id
                bridge_rows.append((k, k * step_us, st["t_renode"], f"{cid:#05x}", "ecu->bridge", rec.latency_us, st["wait"].pop(rec.t_submit, 0)))
                if cid == cc.ID_ACTUATOR:
                    act = checker.accept(rec.frame.data)
                    if act is None:
                        continue
                    st["u"], got_force = act.force_n, True
                    if pending:
                        t_sample, bus_sensor, inject_wait, t_inject = pending.popleft()
                        ecu_us, total = rec.t_submit - t_inject, rec.t_end - t_sample
                        assert total == bus_sensor + inject_wait + ecu_us + rec.latency_us
                        delay_rows.append((t_sample // step_us, t_sample, bus_sensor, inject_wait, ecu_us, rec.latency_us, total))
                    else:
                        st["unmatched"] += 1
                elif cid == cc.ID_FAULT:
                    faults.append((rec.t_end, cc.decode_0x700(rec.frame.data)))
            if not got_force:
                st["no_new_force"] += 1

        st["wait"] = {}
        for k in range(n_steps):
            t_plant = k * step_us
            if cfg.apply_at == "start":
                collect(k, t_plant)
            sensed = plant.state()
            if profile:
                x_ref, v_ref = profile.reference(t_plant)
                push = profile.push(t_plant)
                plant.set_disturbance(push)
                if hasattr(plant, "set_target"):
                    plant.set_target(x_ref)                                    # a marker in the CoppeliaSim scene, nothing else
                sensed = replace(sensed, x=cc.quantise(sensed.x - x_ref, cc.SCALE_X), x_dot=cc.quantise(sensed.x_dot - v_ref, cc.SCALE_X_DOT))
                show_rows.append((k, t_plant, _f(x_ref), _f(push)))
            else:
                plant.set_disturbance(cfg.push_n if (cfg.push_n and k >= period and k % period < plen) else 0.0)
            bus.submit(Frame(cc.ID_PLANT_STATE, cc.encode_0x100(sensed)), t_plant, "bridge")
            if gen:
                gen.release_until(bus, t_plant + step_us)
            for _ in range(n_sub):
                for rec in bus.deliver_due(st["t_renode"], "ecu"):                    # the ECU is paused: write now (SYN-3)
                    ecu.inject(rec.frame.can_id, rec.frame.data, rec.frame.ext)
                    wait = st["t_renode"] - rec.t_end
                    bridge_rows.append((k, t_plant, st["t_renode"], f"{rec.frame.can_id:#05x}", "bridge->ecu", rec.latency_us, wait))
                    if rec.frame.can_id == cc.ID_PLANT_STATE:
                        pending.append((rec.t_submit, rec.latency_us, wait, st["t_renode"]))
                ecu.run_for_us(sub_us)
                st["t_renode"] += sub_us
                frames = ecu.drain()
                st["drained"] += len(frames)
                st["sub"] += 1
                if st["sub"] % cfg.counter_every == 0 and ecu.tx_count() != st["drained"]:
                    raise BridgeSyncError(f"step {k}: the ECU says it sent {ecu.tx_count()} frames, the bridge has read {st['drained']}")
                for t_us, can_id, ext, data in frames:
                    st["wait"][st["t_renode"]] = max(0, st["t_renode"] - t_us) if t_us >= 0 else 0
                    bus.submit(Frame(can_id, bytes(data), ext), st["t_renode"], "ecu")
            if cfg.apply_at == "end":
                collect(k, t_plant + step_us)
            if k + 1 == FAIL_FAST_STEPS and checker.frames == 0:
                raise RuntimeError(f"no 0x200 frame from the ECU after {FAIL_FAST_STEPS} ms. Is the M7 built with ECU_REF_LOOP "
                                   f"(py tools\\apply_ecu_ref.py), FDCAN started and RX FIFO 0 configured?")
            peak_f = max(peak_f, abs(st["u"]))
            ts = plant.true_state()
            plant_rows.append((k, t_plant, _f(ts.theta), _f(ts.x), _f(st["u"])))
            plant.step(step_us * 1e-6, st["u"])
            if progress and (k + 1) % 1000 == 0:
                progress(k + 1, n_steps)

        if ecu.tx_count() != st["drained"]:
            raise BridgeSyncError(f"end of run: the ECU says it sent {ecu.tx_count()} frames, the bridge has read {st['drained']}")
        bus.deliver_due(st["t_renode"] + 10_000, "bridge")           # let the last frames finish for the trace
        audit = ecu.audit(st["t_renode"])
        delays = [r[6] for r in delay_rows]
        summary = {
            "ctl2_pass": bool(plant.within_limits),
            "peak_theta_rad": round(plant.peak_theta, 6),
            "peak_x_m": round(plant.peak_x, 6),
            "peak_force_N": round(peak_f, 6),
            "steps": n_steps,
            "emulated_s": n_steps * step_us / 1e6,
            "substep_us": sub_us,
            "apply_at": cfg.apply_at,
            "seed": cfg.seed,
            "actuator_frames": checker.frames,
            "checksum_errors": checker.checksum_errors,
            "alive_errors": checker.alive_errors,
            "length_errors": checker.length_errors,
            "steps_without_new_force": st["no_new_force"],
            "unmatched_actuator_frames": st["unmatched"],
            "fault_frames": len(faults),
            "sense_to_actuation_us": {"min": min(delays), "max": max(delays), "mean": round(sum(delays) / len(delays), 3)} if delays else None,
            "frames_from_ecu": st["drained"],
            "clock_audit": None if audit is None else {"ok": bool(audit[0]), "detail": audit[1]},
            "ecu": ecu.diagnostics(),
        }
        if profile:
            summary["show"] = profile.describe()
        trace = [(r.t_submit, r.t_start, r.t_end, f"{r.frame.can_id:#05x}", len(r.frame.data), r.frame.data.hex(), r.source) for r in bus.log]
        return BridgeResult(cfg, summary, bridge_rows, delay_rows, plant_rows, trace, faults, time.perf_counter() - t0, show_rows)


def check_delays(result):
    """P1.12 / SYN-4: the sensing-to-actuation delay = modelled bus delay + lock-step quantisation, at most one sub-step
    per direction. Returns a list of problems (empty = pass)."""
    sub = result.cfg.substep_us
    problems = []
    for n, (step, t_sample, bus_sensor, inject_wait, ecu_us, bus_act, total) in enumerate(result.delay_rows):
        if not 0 <= inject_wait < sub:
            problems.append(f"sample {step}: waited {inject_wait} us to be handed to the ECU (limit {sub})")
        limit = result.cfg.max_ecu_us or sub
        if n >= result.cfg.warmup_samples and not 0 <= ecu_us <= limit:
            problems.append(f"sample {step}: the ECU took {ecu_us} us to answer (limit {limit})")
        if total != bus_sensor + inject_wait + ecu_us + bus_act:
            problems.append(f"sample {step}: delay components do not add up")
        if len(problems) >= 5:
            break
    return problems


def _progress(done, total):
    if done % 10_000 == 0 or done == total:
        print(f"  {done}/{total} plant steps", flush=True)


def build_plant(args, cfg):
    """The Python cart-pole (default) or the same cart-pole simulated by a running CoppeliaSim (ZeroMQ remote API, lock-step)."""
    if args.plant == "python":
        return None                                  # Bridge builds its own CartPole
    from sim.plants.coppelia import CoppeliaCartPole
    return CoppeliaCartPole(cfg.plant, host=args.coppelia_host, port=args.coppelia_port, marker=args.show)


def build_ecu(args):
    if args.ecu == "python":
        from sim.pyecu import PythonEcu
        return PythonEcu()
    from sim.renode_ecu import RenodeEcu
    from sim.renode_ecu import KERNEL_FLAG_INJECT, KERNEL_FLAG_MPU
    flags = (KERNEL_FLAG_MPU if args.mpu else 0) | (KERNEL_FLAG_INJECT if args.inject_faults else 0)
    return RenodeEcu(args.renode, args.nm, lockstep=not args.no_lockstep, kernel=args.kernel, flags=flags)


def check_kernel(diag, args):
    """Phase 4/5: what the kernel's own counters must say at the end of a kernel run. Returns (problems, one-line summary)."""
    if args.kernel is None or not diag:
        return [], None
    d = {k: diag.get(k) for k in ("k_miss_total", "k_aborted_total", "k_dropped_total", "port_mm_count", "k_loadB_seq", "k_canary_free",
                                  "k_canary_stack", "k_srp_errors", "k_ctrl_jobs", "k_loadA_jobs", "k_loadB_jobs", "k_tlm_jobs")}
    problems = []
    if d["k_miss_total"] != 0:
        problems.append(f"{d['k_miss_total']} deadline misses")
    if d["k_dropped_total"] != 0:
        problems.append(f"{d['k_dropped_total']} jobs dropped")
    if d["k_srp_errors"]:
        problems.append(f"{d['k_srp_errors']} SRP errors")
    faults = d["port_mm_count"] or 0
    seq = d["k_loadB_seq"] or 0
    attempts = len(range(50, seq + 1, 250)) if args.inject_faults else 0
    if args.inject_faults:
        if attempts < 3 and args.seconds >= 1.2:
            problems.append(f"only {attempts} illegal accesses were attempted")
        if args.mpu:
            if faults != attempts:
                problems.append(f"{faults} MemManage faults for {attempts} illegal accesses")
            if (d["k_canary_free"], d["k_canary_stack"]) != (0xC0FFEE01, 0xC0FFEE02):
                problems.append("a canary was overwritten: an illegal write got through the MPU")
            if not faults - 1 <= (d["k_aborted_total"] or 0) <= faults:
                problems.append(f"the kernel aborted {d['k_aborted_total']} jobs for {faults} faults")
        else:
            if faults or (d["k_canary_free"], d["k_canary_stack"]) == (0xC0FFEE01, 0xC0FFEE02):
                problems.append("negative control: without the MPU the illegal writes must succeed (canaries overwritten, no fault)")
    elif d["k_aborted_total"]:
        problems.append(f"{d['k_aborted_total']} jobs aborted")
    line = (f"kernel: ctrl jobs {d['k_ctrl_jobs']}, misses {d['k_miss_total']}, aborted {d['k_aborted_total']}, dropped {d['k_dropped_total']}"
            + (f", illegal accesses {attempts}, MemManage faults {faults}, canaries {'intact' if (d['k_canary_free'], d['k_canary_stack']) == (0xC0FFEE01, 0xC0FFEE02) else 'OVERWRITTEN'}" if args.inject_faults else ""))
    return problems, line


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ecu", choices=("python", "renode"), default="python")
    ap.add_argument("--renode", help="path to renode.exe (default: PATH or $RENODE)")
    ap.add_argument("--nm", help="path to arm-none-eabi-nm")
    ap.add_argument("--seconds", type=float, default=5.0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--substep", type=int, default=250, help="sub-step in us (default 250, P1.6)")
    ap.add_argument("--apply", choices=("start", "end"), default="start")
    ap.add_argument("--push", type=float, default=PUSH_N, help="push amplitude in N (0 = none)")
    ap.add_argument("--show", action="store_true", help="scripted pushes both ways and a cart target that moves along the rail (sim/show.py); replaces the periodic tap")
    ap.add_argument("--background", action="store_true", help="add the background CAN frames")
    ap.add_argument("--counter-every", type=int, default=1, help="check the frame counter every N sub-steps")
    ap.add_argument("--no-lockstep", action="store_true", help="step Renode with 'emulation RunFor' per sub-step (slow: ratio 90 to 140) instead of the gateway's lock-step ticks")
    ap.add_argument("--plant", choices=("python", "coppelia"), default="python", help="physics: the Python model or a running CoppeliaSim")
    ap.add_argument("--coppelia-host", default="localhost")
    ap.add_argument("--coppelia-port", type=int, default=23000, help="ZeroMQ remote API port of CoppeliaSim (default 23000)")
    ap.add_argument("--kernel", type=int, default=None, metavar="DEMO", help="run the kernel variant of the firmware (3 = control loop under the kernel, Phase 4)")
    ap.add_argument("--mpu", action="store_true", help="kernel run with memory protection: the load tasks run unprivileged (Phase 5)")
    ap.add_argument("--inject-faults", action="store_true", help="kernel run: load B writes outside its memory once a second (with --mpu each write must fault, without it succeed)")
    ap.add_argument("--warmup-samples", type=int, default=0, help="the first N samples may exceed the ECU answer limit (kernel start-up)")
    ap.add_argument("--max-ecu-us", type=int, default=0, help="allowed ECU answer time in us (default: one sub-step)")
    ap.add_argument("--out", default="build/bridge", help="output folder (with --repeat: one sub-folder per run)")
    ap.add_argument("--repeat", type=int, default=1, help="run N times with the same seed and compare the files (AC-5)")
    a = ap.parse_args(argv)
    cfg = BridgeConfig(seconds=a.seconds, seed=a.seed, substep_us=a.substep, apply_at=a.apply, push_n=a.push, max_ecu_us=a.max_ecu_us, warmup_samples=a.warmup_samples,
                       background=a.background, counter_every=a.counter_every, show=a.show)
    hashes, ok = [], True
    for i in range(a.repeat):
        out = Path(a.out) / f"run{i + 1}" if a.repeat > 1 else Path(a.out)
        print(f"run {i + 1}/{a.repeat}: {a.seconds:g} s emulated, seed {a.seed}, sub-step {a.substep} us, ecu = {a.ecu}, plant = {a.plant}", flush=True)
        ecu = build_ecu(a)
        plant = build_plant(a, cfg)
        try:
            res = Bridge(ecu, cfg, plant=plant).run(progress=_progress)
        finally:
            ecu.close()
            if plant is not None:
                plant.close()
        problems = check_delays(res)
        hashes.append(res.write(out))
        s = res.summary
        print(f"  CTL-2 {'PASS' if s['ctl2_pass'] else 'FAIL'}: max |theta| {s['peak_theta_rad']:.4f} rad, max |x| {s['peak_x_m']:.3f} m, max force {s['peak_force_N']:.2f} N")
        print(f"  actuator frames {s['actuator_frames']}, checksum errors {s['checksum_errors']}, alive errors {s['alive_errors']}, "
              f"steps without a new force {s['steps_without_new_force']}")
        print(f"  sense-to-actuation delay (us): {s['sense_to_actuation_us']}   [{'PASS' if not problems else 'FAIL'}: bus delay + at most one sub-step per direction]")
        for p in problems:
            print("   ", p)
        kproblems, kline = check_kernel(s["ecu"], a)
        if kline:
            print(f"  {kline}   [{'PASS' if not kproblems else 'FAIL'}]")
            for p in kproblems:
                print("   ", p)
        if s["clock_audit"]:
            print(f"  clock audit {'PASS' if s['clock_audit']['ok'] else 'FAIL'}: {s['clock_audit']['detail']}")
        if s["ecu"]:
            print("  ecu counters:", s["ecu"])
        print(f"  wall clock {res.wall_s:.1f} s for {s['emulated_s']:g} s emulated (ratio {res.wall_s / s['emulated_s']:.1f}); files in {out}")
        ok &= not kproblems
        ok &= s["ctl2_pass"] and not problems and (s["clock_audit"] is None or s["clock_audit"]["ok"]) \
            and s["checksum_errors"] == 0 and s["alive_errors"] == 0
    if a.repeat > 1:
        same = all(h == hashes[0] for h in hashes)
        print("DETERMINISM:", "PASS, all files byte-identical" if same else "FAIL")
        for name in BridgeResult.FILES:
            print(f"  {name:14s} " + " ".join(h[name][:12] for h in hashes))
        ok &= same
    print("BRIDGE:", "ALL CHECKS PASSED" if ok else "FAILED")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
