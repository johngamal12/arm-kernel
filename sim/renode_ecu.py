"""The real ECU link: the M7 firmware in headless Renode, driven through tools/renode_link.py (monitor socket for
time stepping and register reads, TCP gateway for CAN). Same interface as sim/pyecu.py.

NOT run in the sandbox where this was written (no Renode there): the calls are the ones tools/rt_timing.py and
tools/can_gateway_selftest.py already use, but treat the first real run as the test."""
import subprocess
from pathlib import Path

from tools import phase0_check as p0
from tools.renode_link import CanGatewayClient, Renode, free_port

ROOT = Path(__file__).resolve().parent.parent
M7_ELF = ROOT / "CM7" / "build" / "DualCor_Test_CM7.elf"
TICK_US = 100          # SysTick_Config(SystemCoreClock / 10000): one g_ticks per 100 us of emulated time


def setup_text(gw_port):
    # same as tools/can_gateway_selftest.py
    return f"""$repl=@platform/stm32h747_amp.repl
$m7_elf=@CM7/build/DualCor_Test_CM7.elf
$m4_elf=@CM4/build/DualCor_Test_CM4.elf
include @platform/ecu.resc
include @platform/CanGateway.cs
machine CreateCanGateway "canGw" {gw_port}
canGw Attach sysbus.fdcan1
"""


def symbol_addresses(nm, elf, names):
    out = subprocess.run([nm, str(elf)], capture_output=True, text=True, check=True).stdout
    found = {}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 3 and parts[2] in names:
            found[parts[2]] = int(parts[0], 16)
    return found


class RenodeEcu:
    REQUIRED = ("g_can_tx_count", "g_ticks")
    OPTIONAL = ("g_ref_rx_frames", "g_ref_rx_ignored", "g_ref_tx_errors")

    def __init__(self, renode_exe=None, nm_exe=None, elf=M7_ELF, log_name="bridge_renode.log"):
        renode = p0.find_tool(renode_exe, "RENODE", ["renode", "renode.exe"], "Pass --renode C:\\renode\\renode.exe.")
        nm = p0.find_tool(nm_exe, "ARM_NM", ["arm-none-eabi-nm", "arm-none-eabi-nm.exe"], "Pass --nm or put the Arm toolchain on PATH.")
        syms = symbol_addresses(nm, elf, set(self.REQUIRED + self.OPTIONAL))
        missing = [n for n in self.REQUIRED if n not in syms]
        if missing:
            p0.die(f"symbols {missing} not found in {Path(elf).name}: build the M7 with the P1.7 CAN probe (and apply tools/apply_ecu_ref.py).")
        self._syms = syms
        gw_port = free_port()
        self.rn = Renode(renode, ROOT, setup_text(gw_port), log_name=log_name)
        self.can = CanGatewayClient(gw_port)

    def run_for_us(self, n):
        self.rn.cmd(f'emulation RunFor "{n / 1e6:.6f}"')          # fixed-point: "1e-05" would not parse

    def tx_count(self):
        return self.rn.read_u32(self._syms["g_can_tx_count"])

    def inject(self, can_id, data, ext=False):
        self.can.inject(can_id, data, ext)

    def drain(self):
        return self.can.drain()

    def audit(self, t_us):
        """Does the firmware's SysTick agree with the bridge's clock? One g_ticks per 100 us."""
        ticks, expected = self.rn.read_u32(self._syms["g_ticks"]), t_us // TICK_US
        ok = abs(ticks - expected) <= 3
        return ok, f"g_ticks {ticks}, expected about {expected} for {t_us} us of bridge time"

    def diagnostics(self):
        return {n[2:]: self.rn.read_u32(self._syms[n]) for n in self.OPTIONAL if n in self._syms}

    def close(self):
        try:
            self.can.close()
        finally:
            self.rn.close()
