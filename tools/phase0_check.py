#!/usr/bin/env python3
"""Phase 0 checks without bash, Robot Framework or Cygwin: works on Windows, Linux and macOS.

Run from anywhere:  python tools/phase0_check.py [--renode PATH] [--nm PATH] [--ratio] [--write-evidence]

What it does (the same three checks as platform/phase0.robot):
  1. both cores boot: the M4 prints "M4 Core Booted!" and "SRAM3 Sync: PASS" on USART2
  2. SysTick rate: ticks in a 0.1 s window = TICKS_PER_S / 10 (+/- 1)
  3. DWT rate: cycles per tick within 1% of CLOCK_MHZ * 1e6 / TICKS_PER_S
It finds g_ticks / g_cyc with arm-none-eabi-nm, so nothing is hard-coded.
--ratio measures the wall-clock cost of one emulated second from Renode's own 'Machine started' / 'Machine paused' log times (start-up excluded).
--write-evidence writes docs/evidence/phase0.md (versions, numbers, verdict).
"""
import argparse, datetime, os, re, shutil, subprocess, sys, tempfile, time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
M7_ELF = ROOT / "CM7" / "build" / "DualCor_Test_CM7.elf"
TICKS_PER_S = 10000      # SysTick_Config(SystemCoreClock / 10000)
CLOCK_MHZ = 64           # SYSCLK = HSI (the 129 MHz PLL is never selected)
RUN_TIMEOUT = 300


def die(msg, code=2):
    print("ERROR: " + msg, file=sys.stderr)
    sys.exit(code)


def find_tool(explicit, env_name, names, hint):
    if explicit:
        p = shutil.which(explicit) or (explicit if Path(explicit).exists() else None)
        if p:
            return p
        die(f"{explicit} not found. {hint}")
    if os.environ.get(env_name):
        p = shutil.which(os.environ[env_name]) or (os.environ[env_name] if Path(os.environ[env_name]).exists() else None)
        if p:
            return p
    for n in names:
        p = shutil.which(n)
        if p:
            return p
    die(f"none of {names} found on PATH. {hint}")


def symbol_addresses(nm, elf):
    if not elf.exists():
        die(f"{elf} does not exist. Build first (cmake --preset Debug; cmake --build --preset Debug) or copy your ELFs there.")
    out = subprocess.run([nm, str(elf)], capture_output=True, text=True, check=True).stdout
    syms = {}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 3 and parts[2] in ("g_ticks", "g_cyc"):
            syms[parts[2]] = int(parts[0], 16)
    for name in ("g_ticks", "g_cyc"):
        if name not in syms:
            die(f"symbol {name} not found in {elf.name}. Is the clock probe (P0.5) still in the M7 main.c / stm32h7xx_it.c?")
    return syms


def renode_path(p):
    """A path as Renode wants it: forward slashes, no spaces."""
    s = Path(p).as_posix()
    if " " in s:
        die(f"'{s}' contains a space; Renode's script parser cannot take it. Keep the repository in a folder without spaces, e.g. C:\\work\\arm-kernel.")
    return s


def run_renode(renode, script_text, name):
    """Write a .resc under build/, run Renode headless from the repo root, return stdout lines."""
    build = ROOT / "build"
    build.mkdir(exist_ok=True)
    resc = build / name
    resc.write_text(script_text, encoding="utf-8")
    env = dict(os.environ, DOTNET_SYSTEM_GLOBALIZATION_INVARIANT="1")
    t0 = time.perf_counter()
    try:
        p = subprocess.run([renode, "--disable-gui", "--plain", "--console", "-e", f"include @{resc.relative_to(ROOT).as_posix()}"],
                           cwd=ROOT, stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=RUN_TIMEOUT, env=env)
    except subprocess.TimeoutExpired:
        die(f"Renode did not finish within {RUN_TIMEOUT} s.")
    wall = time.perf_counter() - t0
    text = (p.stdout or "") + (p.stderr or "")
    if "There was an error executing command" in text or "Could not" in text and "Error" in text:
        print(text)
        die("Renode reported a script error (see above).")
    return [l.rstrip("\r") for l in text.splitlines()], wall


def monitor_values(lines):
    """Values printed by `sysbus ReadDoubleWord`: whole lines that are exactly 0x + 8 hex digits, in order.
    (Renode's logger runs on another thread and can interleave a log line into an echo, so we do not rely on echo markers.)"""
    return [int(m.group(1), 16) for l in lines for m in [re.fullmatch(r"\s*0x([0-9A-Fa-f]{8})\s*", l)] if m]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--renode", help="path to renode / renode.exe (default: PATH or $RENODE)")
    ap.add_argument("--nm", help="path to arm-none-eabi-nm (default: PATH)")
    ap.add_argument("--ratio", action="store_true", help="also measure the wall-clock cost of one emulated second")
    ap.add_argument("--write-evidence", action="store_true", help="write docs/evidence/phase0.md")
    a = ap.parse_args()

    renode = find_tool(a.renode, "RENODE", ["renode", "renode.exe"], "Install Renode 1.17.0 (portable zip) and pass --renode C:\\path\\renode.exe or add it to PATH.")
    nm = find_tool(a.nm, "ARM_NM", ["arm-none-eabi-nm", "arm-none-eabi-nm.exe"], "Install the Arm GNU Toolchain 13.2 and add its bin folder to PATH, or pass --nm.")
    syms = symbol_addresses(nm, M7_ELF)
    t_addr, c_addr = f"0x{syms['g_ticks']:08x}", f"0x{syms['g_cyc']:08x}"
    print(f"g_ticks at {t_addr}, g_cyc at {c_addr}")

    uart = ROOT / "build" / "usart2.txt"
    if uart.exists():
        uart.unlink()
    script = f"""include @platform/ecu.resc
sysbus.usart2 CreateFileBackend @{renode_path(uart)} true
emulation RunFor "0.1"
sysbus ReadDoubleWord {t_addr}
sysbus ReadDoubleWord {c_addr}
emulation RunFor "0.1"
sysbus ReadDoubleWord {t_addr}
sysbus ReadDoubleWord {c_addr}
quit
"""
    for attempt in range(1, 4):
        if uart.exists():
            uart.unlink()
        lines, wall = run_renode(renode, script, "phase0_check.resc")
        vals = monitor_values(lines)
        if len(vals) == 4:
            break
        print(f"  attempt {attempt}: expected 4 register values, got {len(vals)} (log output interleaved); the emulation is deterministic, so retrying")
    else:
        die("could not read the four register values from Renode's output:\n" + "\n".join(lines[-25:]))
    t1, c1, t2, c2 = vals
    uart_text = uart.read_text(errors="replace") if uart.exists() else ""

    results = []
    def check(name, ok, detail):
        results.append((name, ok, detail))
        print(f"{'PASS' if ok else 'FAIL'}  {name}: {detail}")

    check("both cores boot", "M4 Core Booted!" in uart_text and "SRAM3 Sync: PASS" in uart_text,
          "USART2 shows 'M4 Core Booted!' and 'SRAM3 Sync: PASS'" if "SRAM3 Sync: PASS" in uart_text else f"USART2 text was {uart_text!r}")
    expected = TICKS_PER_S // 10
    delta = t2 - t1
    check("SysTick rate", abs(delta - expected) <= 1, f"{t1} ticks at 0.1 s, {t2} at 0.2 s, window delta {delta} (expected {expected} +/- 1)")
    per_tick = (c2 - c1) / delta if delta else float("nan")
    exp_cyc = CLOCK_MHZ * 1e6 / TICKS_PER_S
    check("DWT rate", abs(per_tick - exp_cyc) <= exp_cyc * 0.01, f"{per_tick:.0f} DWT counts per tick (expected {exp_cyc:.0f} +/- 1%)")

    ratio = None
    if a.ratio:
        secs = 3
        lines, _ = run_renode(renode, f'include @platform/ecu.resc\nemulation RunFor "{secs}"\nquit\n', "phase0_ratio.resc")
        stamps = {}
        for l in lines:
            m = re.search(r"\[(\d\d):(\d\d):(\d\d\.\d+)\].*Machine (started|paused)", l)
            if m:
                stamps[m.group(4)] = int(m.group(1)) * 3600 + int(m.group(2)) * 60 + float(m.group(3))
        if "started" not in stamps or "paused" not in stamps:
            die("could not find the 'Machine started' / 'Machine paused' log lines to time the run.")
        run = stamps["paused"] - stamps["started"]
        if run < 0:
            run += 86400
        ratio = run / secs
        print(f"  {secs} s emulated took {run:.2f} s of wall clock (start-up excluded; the first seconds include JIT warm-up)")
        check("wall-clock ratio (NFR-3 <= 30)", ratio <= 30, f"{ratio:.2f} s of wall clock per emulated second")

    ok = all(r[1] for r in results)
    if a.write_evidence:
        def ver(cmd):
            try:
                return subprocess.run(cmd, capture_output=True, text=True, timeout=60).stdout.strip().splitlines()[0]
            except Exception as e:
                return f"unavailable ({e})"
        gcc = shutil.which("arm-none-eabi-gcc")
        doc = ROOT / "docs" / "evidence"
        doc.mkdir(parents=True, exist_ok=True)
        rows = "\n".join(f"| {n} | {'PASS' if k else 'FAIL'} | {d} |" for n, k, d in results)
        (doc / "phase0.md").write_text(f"""# Phase 0 evidence

Generated by `tools/phase0_check.py --write-evidence` on {datetime.date.today().isoformat()}.

| Check | Result | Detail |
|---|---|---|
{rows}

## Facts this relies on
- SYSCLK is HSI (64 MHz): `SystemClock_Config()` builds the PLL but selects `RCC_SYSCLKSOURCE_HSI`; the PLL is never used.
- SysTick is programmed to 10 kHz (`SysTick_Config(SystemCoreClock / 10000)`); the Renode RCC model drives it from the firmware's clock.
- The DWT keeps the stock 250 MHz unless overridden; `platform/stm32h747_amp.repl` sets `dwt: frequency: 64000000` (Renode 1.17.0 cannot wire the DWT to the RCC).
- `PerformanceInMips 64` on both cores: one instruction per 64 MHz cycle.

## Versions (NFR-1)
- Renode: {ver([renode, '--version'])}
- Compiler: {ver([gcc, '--version']) if gcc else 'arm-none-eabi-gcc not on PATH'}
- Python: {sys.version.split()[0]} on {sys.platform}

## Symbols
- `g_ticks` {t_addr}, `g_cyc` {c_addr}
""", encoding="utf-8")
        print("wrote docs/evidence/phase0.md")
    print("PHASE 0: " + ("ALL CHECKS PASSED" if ok else "FAILED"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
