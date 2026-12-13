#!/usr/bin/env python3
"""Lock-step proof: the emulation runs free and is paused at every tick by the gateway, so no emulation RunFor round trip is needed.
    python tools/sync_selftest.py [--renode PATH] [--nm PATH] [--period-us 100]
Checks: ticks arrive every period exactly; the firmware's 0x200 frames come out with the right counters and 100 ms spacing; a frame
injected at tick N reaches the firmware; two runs give identical logs; and it reports how fast the lock-step loop runs."""
import argparse, sys, time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from renode_link import Renode, CanGatewayClient, free_port            # noqa: E402
import phase0_check as p0                                                # noqa: E402
from can_gateway_selftest import setup_text, symbols, ROOT               # noqa: E402


def one_run(renode, syms, period_us, seconds, inject_at_us):
    gw_port = free_port()
    log = []
    with Renode(renode, ROOT, setup_text(gw_port)) as rn:
        can = CanGatewayClient(gw_port)
        can.sync_start(period_us)
        rn.cmd("start")
        t0 = time.perf_counter()
        ticks = int(seconds * 1e6 / period_us)
        injected = False
        for _ in range(ticks):
            t, frames = can.sync_tick()
            log.append((t, tuple(frames)))
            if not injected and t >= inject_at_us:
                can.sync_go([(0x100, bytes([9, 8, 7, 6, 5, 4, 3, 2]), False)])
                injected = True
            else:
                can.sync_go()
        t, frames = can.sync_tick()
        log.append((t, tuple(frames)))
        can.sync_stop()
        wall = time.perf_counter() - t0
        rn.cmd("pause")
        rx = (rn.read_u32(syms["g_rx_count"]), rn.read_u32(syms["g_rx_id"]))
        can.close()
    return log, rx, wall


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--renode")
    ap.add_argument("--nm")
    ap.add_argument("--period-us", type=int, default=100)
    a = ap.parse_args()
    renode = p0.find_tool(a.renode, "RENODE", ["renode", "renode.exe"], "Pass --renode.")
    nm = p0.find_tool(a.nm, "ARM_NM", ["arm-none-eabi-nm", "arm-none-eabi-nm.exe"], "Pass --nm.")
    syms = symbols(nm)
    seconds = 0.5
    runs = [one_run(renode, syms, a.period_us, seconds, 250_000) for _ in range(2)]
    log, rx, wall = runs[0]
    ok = True
    def check(name, cond, detail):
        nonlocal ok
        ok &= bool(cond)
        print(f"{'PASS' if cond else 'FAIL'}  {name}: {detail}")
    times = [t for t, _ in log]
    steps = {times[i + 1] - times[i] for i in range(len(times) - 1)}
    check("tick spacing", steps == {a.period_us}, f"{len(times)} ticks, spacing(s) in us: {sorted(steps)}")
    frames = [f for _, fs in log for f in fs]
    counters = [int.from_bytes(f[3][:4], "big") for f in frames]
    gaps = [(frames[i + 1][0] - frames[i][0]) / 1000 for i in range(len(frames) - 1)]
    check("firmware -> Python", len(frames) >= 4 and counters[:4] == [0, 1, 2, 3] and all(abs(g - 100) <= 1 for g in gaps),
          f"{len(frames)} frames, counters {counters[:5]}, gaps ms {gaps[:4]}")
    check("Python -> firmware", rx == (1, 0x100), f"g_rx_count {rx[0]}, g_rx_id {rx[1]:#x}")
    check("deterministic", runs[0][0] == runs[1][0] and runs[0][1] == runs[1][1], "two runs gave identical tick/frame logs")
    rate = len(times) / wall
    check("speed", True, f"{rate:.0f} ticks/s at {a.period_us} us = {seconds / wall:.2f} emulated s per wall s; a 60 s run takes about {60 * wall / seconds / 60:.1f} min")
    print("LOCK-STEP: " + ("ALL CHECKS PASSED" if ok else "FAILED"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
