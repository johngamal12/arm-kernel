"""The real ECU link: the M7 firmware in headless Renode, driven through tools/renode_link.py. Same interface as sim/pyecu.py.

Two ways to advance time:
  lockstep=True (default)  the gateway pauses Renode every `tick_us` of virtual time (platform/CanGateway.cs, SYNC mode), Renode
                           runs freely in between. One round trip per tick, no `emulation RunFor` through the monitor.
  lockstep=False           the old way: `emulation RunFor` per sub-step through the monitor socket. Measured on the Phase 1 runs:
                           19 to 46 ms of wall clock per call whatever the step, ratio 92 to 137 s per emulated second.
Frames are exchanged only while the emulation is paused in both modes (SYN-3), so the logs of the two modes are identical."""
import subprocess
from pathlib import Path

from tools import phase0_check as p0
from tools.renode_link import CanGatewayClient, Renode, free_port

ROOT = Path(__file__).resolve().parent.parent
M7_ELF = ROOT / "CM7" / "build" / "DualCor_Test_CM7.elf"
TICK_US = 100          # SysTick_Config(SystemCoreClock / 10000): one g_ticks per 100 us of emulated time


SELECT_ADDR, SELECT_MAGIC = 0x24000000, 0xD3A00000       # kernel/port/m7/kport.h
KERNEL_FLAG_MPU, KERNEL_FLAG_INJECT = 0x200, 0x400       # kernel/port/m7/kport.h: unprivileged tasks + MPU; load B misbehaves
KERNEL_DEMO_CONTROL = 3                                  # the control loop under the kernel (Phase 4)


def setup_text(gw_port, selector=None):
    # same as tools/can_gateway_selftest.py; `selector` picks a kernel variant (kport.h): the word is written after the ELFs are loaded
    sel = f"sysbus WriteDoubleWord 0x{SELECT_ADDR:08x} 0x{selector:08x}\n" if selector is not None else ""
    return f"""$repl=@platform/stm32h747_amp.repl
$m7_elf=@CM7/build/DualCor_Test_CM7.elf
$m4_elf=@CM4/build/DualCor_Test_CM4.elf
include @platform/ecu.resc
{sel}include @platform/CanGateway.cs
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
    OPTIONAL = ("g_ref_rx_frames", "g_ref_rx_ignored", "g_ref_tx_errors",
                "g_port_status", "g_port_switches", "g_k_ctrl_jobs", "g_k_srp_errors", "g_k_loadA_jobs", "g_k_loadB_jobs", "g_k_tlm_jobs",
                "g_k_miss_total", "g_k_aborted_total", "g_k_dropped_total", "g_k_isr_filtered",
                "g_port_mm_count", "g_port_mm_task", "g_port_mm_addr", "g_k_loadB_seq", "g_k_canary_free", "g_k_canary_stack")

    def __init__(self, renode_exe=None, nm_exe=None, elf=M7_ELF, log_name="bridge_renode.log", lockstep=True, kernel=None, flags=0):
        renode = p0.find_tool(renode_exe, "RENODE", ["renode", "renode.exe"], "Pass --renode C:\\renode\\renode.exe.")
        nm = p0.find_tool(nm_exe, "ARM_NM", ["arm-none-eabi-nm", "arm-none-eabi-nm.exe"], "Pass --nm or put the Arm toolchain on PATH.")
        syms = symbol_addresses(nm, elf, set(self.REQUIRED + self.OPTIONAL))
        missing = [n for n in self.REQUIRED if n not in syms]
        if missing:
            p0.die(f"symbols {missing} not found in {Path(elf).name}: build the M7 with the P1.7 CAN probe (and apply tools/apply_ecu_ref.py).")
        self._syms = syms
        gw_port = free_port()
        self.rn = Renode(renode, ROOT, setup_text(gw_port, None if kernel is None else SELECT_MAGIC | kernel | flags), log_name=log_name)
        self.can = CanGatewayClient(gw_port)
        self.lockstep = lockstep
        self._period = None            # lock-step tick in us, fixed by the first run_for_us call
        self._pending = []             # frames to hand to the firmware at the next tick
        self._frames = []              # frames the firmware sent during the last tick
        self._sent = 0

    def run_for_us(self, n):
        if not self.lockstep:
            self.rn.cmd(f'emulation RunFor "{n / 1e6:.6f}"')      # fixed-point: "1e-05" would not parse
            return
        if self._period is None:                                  # first call: the machine is still paused at t = 0
            for can_id, data, ext in self._pending:               # plain INJ works before the lock-step session starts
                self.can.inject(can_id, data, ext)
            self._pending = []
            self._period = n
            self.can.sync_start(n)
            self.rn.cmd("start")
        elif n != self._period:
            raise ValueError(f"lock-step tick is {self._period} us; run_for_us({n}) differs. Use one sub-step for the whole run.")
        else:
            self.can.sync_go(self._pending)                       # inject at this tick, then let Renode run to the next one
            self._pending = []
        _, self._frames = self.can.sync_tick()
        self._sent += len(self._frames)

    def tx_count(self):
        if self.lockstep:                                         # the gateway delivers every frame with its tick: the count is exact
            return self._sent
        return self.rn.read_u32(self._syms["g_can_tx_count"])

    def inject(self, can_id, data, ext=False):
        if self.lockstep:
            self._pending.append((can_id, data, ext))
        else:
            self.can.inject(can_id, data, ext)

    def drain(self):
        if self.lockstep:
            out, self._frames = self._frames, []
            return out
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
