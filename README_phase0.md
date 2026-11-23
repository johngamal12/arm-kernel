# Phase 0 fix (tested against your repo at commit 325ac33, Renode 1.17.0, Arm GCC 13.2.1)

Result on your firmware: `renode-test platform/phase0.robot` -> 3 tests OK
  Both Cores Boot And Share SRAM3 | SysTick Runs At The Programmed Rate | DWT Counts At The Core Clock

## Apply
1. Copy platform/* and tools/run_all.sh into your repo (replace the old files). Delete platform/clocks.repl.
2. From the repo root:  export RENODE_TEST=$HOME/renode_1.17.0-portable/renode-test   (your path)
                         tools/run_all.sh phase0
   Interactive with terminal windows:  renode platform/ecu_gui.resc     (run it from the repo root)
3. Git hygiene:
     git rm --cached renode_amp.log.1 "someusefulrenode commands"
     echo '*.log*' >> .gitignore
     touch m7/.gitkeep m4/.gitkeep kernel/.gitkeep ipc/.gitkeep sim/.gitkeep tests/host/.gitkeep config/.gitkeep docs/evidence/.gitkeep   # git does not store empty folders
     git add -A && git commit -m "P0.6-P0.10: clock alignment, phase0 test, run_all (NFR-1, OBS-6)" && git tag phase0

## What was wrong and what changed
- The committed .resc loaded `@clocks.repl` instead of `$repl`, so no machine was built; `# start` was commented out. clocks.repl itself was not valid Renode syntax (entities are written `name:` with no `sysbus.` prefix) and Renode 1.17.0's RCC has no `dwt` parameter, so the DWT cannot be wired to the RCC at all.
- SystemClock_Config() sets SYSCLKSource = HSI: the 129 MHz PLL is configured but never selected, so the core runs at 64 MHz with or without that call. Bypassing it loses nothing. The emulated clock is 64 MHz.
- The DWT keeps the stock 250 MHz unless overridden: `dwt: frequency: 64000000` at the end of stm32h747_amp.repl (tested: counts per 100 us tick = 6400).
- PerformanceInMips is now 64 (one instruction = one cycle of the 64 MHz clock); M4 SysTick frequency set to 64 MHz as well.
- phase0.robot: tolerance instead of exact equality (999 vs 1000 depends on start-up time), two windows so start-up cancels, addresses passed in from `nm`, relative paths, and a test that both cores boot.
