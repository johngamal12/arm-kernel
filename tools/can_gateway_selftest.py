#!/usr/bin/env python3
"""Proves the CAN link without Linux: firmware -> gateway -> Python and Python -> gateway -> firmware, in virtual time.
Needs the firmware with the CAN probe from P1.7 (HAL_FDCAN_Start, a 0x200 frame every 100 ms, RX FIFO 0 read into g_rx_*).
    python tools/can_gateway_selftest.py [--renode PATH] [--nm PATH]
Checks: (1) 3+ frames with id 0x200 and counters 0,1,2 spaced 100 ms +/- 1 ms of virtual time; (2) an injected 0x100 frame reaches the
firmware's RX FIFO with the right id and data; (3) two complete runs give identical frame timestamps (the lock-step is deterministic)."""
import argparse, subprocess, sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from renode_link import Renode, CanGatewayClient, free_port          # noqa: E402
import phase0_check as p0                                              # noqa: E402

ROOT = p0.ROOT


def setup_text(gw_port):
    return f"""$repl=@platform/stm32h747_amp.repl
$m7_elf=@CM7/build/DualCor_Test_CM7.elf
$m4_elf=@CM4/build/DualCor_Test_CM4.elf
include @platform/ecu.resc
include @platform/CanGateway.cs
machine CreateCanGateway "canGw" {gw_port}
canGw Attach sysbus.fdcan1
"""


def symbols(nm):
    out = subprocess.run([nm, str(p0.M7_ELF)], capture_output=True, text=True, check=True).stdout
    want = {"g_ticks", "g_can_tx_count", "g_rx_count", "g_rx_id", "g_rx_data"}
    syms = {p[2]: int(p[0], 16) for p in (l.split() for l in out.splitlines()) if len(p) == 3 and p[2] in want}
    missing = want - set(syms)
    if missing:
        p0.die(f"symbols {sorted(missing)} not found: apply the P1.7 CAN probe to the M7 main.c first.")
    return syms


def one_run(renode, syms):
    gw_port = free_port()
    with Renode(renode, ROOT, setup_text(gw_port)) as rn:
        can = CanGatewayClient(gw_port)
        frames = []
        for _ in range(35):                                   # 0.35 s in 10 ms steps
            rn.run_for("0.01")
            frames += can.drain()
        tx_count = rn.read_u32(syms["g_can_tx_count"])
        can.inject(0x100, bytes([1, 2, 3, 4, 5, 6, 7, 8]))
        rn.run_for("0.005")
        rx = (rn.read_u32(syms["g_rx_count"]), rn.read_u32(syms["g_rx_id"]),
              b"".join(rn.read_u32(syms["g_rx_data"] + 4 * k).to_bytes(4, "little") for k in range(2)))
        can.close()
    return frames, tx_count, rx


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--renode")
    ap.add_argument("--nm")
    a = ap.parse_args()
    renode = p0.find_tool(a.renode, "RENODE", ["renode", "renode.exe"], "Pass --renode.")
    nm = p0.find_tool(a.nm, "ARM_NM", ["arm-none-eabi-nm", "arm-none-eabi-nm.exe"], "Pass --nm.")
    syms = symbols(nm)
    runs = [one_run(renode, syms) for _ in range(2)]
    frames, tx_count, rx = runs[0]
    ok = True
    def check(name, cond, detail):
        nonlocal ok
        ok &= bool(cond)
        print(f"{'PASS' if cond else 'FAIL'}  {name}: {detail}")
    ids = [f[1] for f in frames]
    counters = [int.from_bytes(f[3][:4], "big") for f in frames]
    check("firmware -> Python", len(frames) >= 3 and set(ids) == {0x200} and counters[:3] == [0, 1, 2],
          f"{len(frames)} frames, ids {sorted(set(hex(i) for i in ids))}, counters {counters[:5]}")
    gaps = [(frames[i + 1][0] - frames[i][0]) / 1000 for i in range(len(frames) - 1)]
    check("virtual-time spacing 100 ms", gaps and all(abs(g - 100) <= 1 for g in gaps), f"gaps in ms: {gaps}")
    check("g_can_tx_count matches", tx_count == len(frames), f"firmware counted {tx_count}, gateway saw {len(frames)}")
    n, rid, data = rx
    check("Python -> firmware", n == 1 and rid == 0x100 and data == bytes([1, 2, 3, 4, 5, 6, 7, 8]),
          f"g_rx_count {n}, g_rx_id {rid:#x}, g_rx_data {data.hex()}")
    check("deterministic", [f[0] for f in runs[0][0]] == [f[0] for f in runs[1][0]] and runs[0][2] == runs[1][2],
          "two complete runs gave identical timestamps and receive results")
    print("CAN LINK: " + ("ALL CHECKS PASSED" if ok else "FAILED"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
