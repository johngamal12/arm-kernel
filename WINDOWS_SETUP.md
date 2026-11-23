# Working on Windows only (no VM, no shared folder)

Why this works: your CubeMX project already builds on Windows, Renode ships a Windows build, and the one Linux-only piece (Renode's SocketCAN bridge, `vcan0`) is replaced by a TCP gateway in this kit.

Tested: everything here passes against your ELFs with Renode 1.17.0 on Linux (Phase 0 six runs in a row, the CAN link twice with identical results). I have not run it on Windows, so if anything fails there, paste me the whole output.

## One-time setup (PowerShell)
Put the repository in a folder with no spaces, for example `C:\work\arm-kernel`, and not in a VirtualBox shared folder.

1. Git, Python 3, CMake, Ninja: `winget install Git.Git Python.Python.3.12 Kitware.CMake Ninja-build.Ninja` (or the installers). Open a new PowerShell afterwards.
2. Arm GNU Toolchain 13.2.Rel1 (`arm-none-eabi`), with its `bin` folder on PATH. Check: `arm-none-eabi-gcc --version` ends in 13.2.1.
3. Renode 1.17.0, the Windows portable zip from Renode's GitHub release page. Unzip to `C:\renode`. Check: `C:\renode\renode.exe --version` prints `Renode v1.17.0`. If it asks for .NET, install the .NET 8 runtime.
4. Clone your repository into `C:\work`. If an old `build` folder from the Ubuntu VM is in it, delete the cache first: `Remove-Item -Recurse -Force build, CM7\build, CM4\build`.
5. Unzip this kit over the repository (it adds `tools\`, `platform\` files and `p1_7_can_probe.patch`).

## Phase 0, every time
    cd C:\work\arm-kernel
    python tools\run_all.py phase0 --renode C:\renode\renode.exe --ratio --write-evidence

It builds (`cmake --preset Debug`, `cmake --build --preset Debug`), finds `g_ticks` and `g_cyc` with `arm-none-eabi-nm`, boots both cores headless, checks boot, SysTick (1000 +/- 1 per 0.1 s) and DWT (6400 per tick), measures the wall-clock cost of one emulated second, and writes `docs\evidence\phase0.md`. Add `--skip-build` to test the ELFs you already have. Expected: `PHASE 0: ALL CHECKS PASSED`. Then commit and tag `phase0`.

## If Phase 0 fails
- `contains a space`: move the repository to a path without spaces (Renode's script parser cannot take them).
- `cmake not found` or `Ninja`: step 1 again, new PowerShell.
- `renode ... not found`: pass `--renode C:\renode\renode.exe`.
- Anything else: send me the whole output.

## The CAN link without Linux (P1.7), tested
`platform\CanGateway.cs` is a small Renode peripheral that talks to the CAN controller directly and to Python over a plain TCP socket on 127.0.0.1. `tools\renode_link.py` is the Python side: it starts Renode, steps time through the monitor socket, reads registers and talks to the gateway. Nothing in it is Linux-specific.

1. Apply the firmware part once (this is the P1.7/P1.8 work: start the FDCAN controller, send a 0x200 frame every 100 ms, read received frames from RX FIFO 0): `git apply p1_7_can_probe.patch` (it only touches `CM7/Core/Src/main.c` and `fdcan.c`).
2. Run: `python tools\run_all.py can --renode C:\renode\renode.exe`
   Expected: `CAN LINK: ALL CHECKS PASSED` with five checks (firmware to Python, 100 ms spacing in virtual time, frame counter, Python to firmware, deterministic).

Gateway protocol, one request per line: `INJ <id_hex> <ext 0|1> <data_hex>` replies `OK`; `DRAIN` replies `N <count>` followed by `F <t_us> <id_hex> <ext> <data_hex>` lines, where `t_us` is the virtual time of the frame. A frame injected while Renode is paused arrives deterministically, which is what the lock-step bridge needs (better than vcan, where the bridge thread writes at host time).

What I measured (Linux, Renode 1.17.0, your ELFs plus the patch): frames at exactly 100.0 ms spacing, counters 0, 1, 2, the injected 0x100 frame arrives with id and data intact, and two complete runs give identical timestamps. Not yet run on Windows. Things that could differ there: a Windows Firewall prompt for Renode (allow private networks), and an antivirus slowing the first run.

Limits:
- The gateway attaches to the controller directly (`canGw Attach sysbus.fdcan1`), not through a `CANHub`: Renode's hub did not deliver frames that come from outside while time is paused, which is exactly when a lock-step bridge injects. If a second controller must see the same frames, attach it as well.
- Wireshark: have the bridge write a pcap itself (link type 227, SocketCAN) from the drained frames. I have not written that part yet.

## What changes in the roadmap
| Roadmap says | On Windows |
|---|---|
| `tools/run_all.sh phase0` (bash) | `python tools\run_all.py phase0 ...` |
| `renode-test` + Robot Framework | not needed now. Renode's README says Robot needs Cygwin on Windows; keep `platform/phase0.robot` for a Linux CI later (SRS OBS-6) |
| `time`, `grep`, `awk`, `< /dev/null` | done inside the scripts |
| paths in `.resc` | forward slashes, relative to the repo root (already so) |
| `vcan0`, `candump` (P1.7) | `CanGateway.cs` + `renode_link.py` |

## If you decide to stay in the VM after all
    grep -rn cdrom /etc/apt/
    sudo sed -i '/cdrom/d' /etc/apt/sources.list
    sudo apt update && sudo apt install -y cmake ninja-build
Clone the repo into `~/` inside the VM and delete any `build` folders built on Windows before the first Linux build.
