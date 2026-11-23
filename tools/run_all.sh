#!/usr/bin/env bash
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
cd "$ROOT"
RENODE_TEST=${RENODE_TEST:-renode-test}

phase0() {
  echo "== build both cores"
  cmake --preset Debug > /dev/null
  cmake --build --preset Debug
  echo "== symbol addresses (they move whenever the code changes)"
  local nm=arm-none-eabi-nm elf=CM7/build/DualCor_Test_CM7.elf
  local ticks cyc
  ticks=0x$($nm "$elf" | awk '$3=="g_ticks"{print $1}')
  cyc=0x$($nm "$elf" | awk '$3=="g_cyc"{print $1}')
  echo "g_ticks=$ticks g_cyc=$cyc"
  echo "== renode-test phase0"
  "$RENODE_TEST" --variable TICKS_ADDR:"$ticks" --variable CYC_ADDR:"$cyc" platform/phase0.robot
}

case "${1:-phase0}" in
  phase0) phase0 ;;
  *) echo "unknown phase '$1' (known: phase0)"; exit 2 ;;
esac
