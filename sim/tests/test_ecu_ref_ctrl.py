"""CTL-1, P1.8: the C controller (CM7/Core/Src/ecu_ref_ctrl.c) compiled on the host and compared with the Python codec.
Skipped when no host C compiler (gcc, cc or clang) is on PATH."""
import os
import pathlib
import random
import re
import shutil
import subprocess
import tempfile

import pytest

from sim import can_codec as cc
from tools.lqr_design import design, header_text

ROOT = pathlib.Path(__file__).resolve().parent.parent.parent
SRC = ROOT / "CM7" / "Core" / "Src" / "ecu_ref_ctrl.c"
INC = ROOT / "CM7" / "Core" / "Inc"
HARNESS = r"""
#include <stdio.h>
#include <stdint.h>
#include "ecu_ref_ctrl.h"
int main(void) {
  char line[64]; unsigned b[8], alive;
  while (fgets(line, sizeof line, stdin)) {
    uint8_t in[8], out[4];
    if (sscanf(line, "%2x%2x%2x%2x%2x%2x%2x%2x %u", &b[0], &b[1], &b[2], &b[3], &b[4], &b[5], &b[6], &b[7], &alive) != 9) return 2;
    for (int i = 0; i < 8; i++) in[i] = (uint8_t)b[i];
    ecu_ref_compute(in, (uint8_t)alive, out);
    printf("%02x%02x%02x%02x\n", out[0], out[1], out[2], out[3]);
  }
  return 0;
}
"""


def _build(tmp):
    cc_exe = shutil.which("gcc") or shutil.which("cc") or shutil.which("clang")
    if not cc_exe:
        pytest.skip("no host C compiler on PATH (gcc, cc or clang)")
    if not SRC.exists():
        pytest.skip("CM7/Core/Src/ecu_ref_ctrl.c is not in this checkout")
    inc = pathlib.Path(tmp) / "inc"
    inc.mkdir()
    (inc / "ctrl_gains.h").write_text(header_text(design()), encoding="utf-8")      # always the freshly designed gains
    (pathlib.Path(tmp) / "harness.c").write_text(HARNESS)
    exe = str(pathlib.Path(tmp) / ("ecu_ctrl.exe" if os.name == "nt" else "ecu_ctrl"))
    r = subprocess.run([cc_exe, "-std=c11", "-O1", "-Wall", "-Wextra", f"-I{INC}", f"-I{inc}", "-o", exe,
                        str(pathlib.Path(tmp) / "harness.c"), str(SRC)], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    return exe


def _frame_hex(words):
    return "".join(f"{(w & 0xFFFF) & 0xFF:02x}{(w & 0xFFFF) >> 8:02x}" for w in words)


def test_the_c_controller_matches_the_python_codec():
    K = [float(v) for v in design().K]
    rng = random.Random(1)
    cases = [([rng.choice([0, 1, -1, 32767, -32768, rng.randint(-32768, 32767), rng.randint(-500, 500)]) for _ in range(4)], rng.randrange(256))
             for _ in range(2000)]
    with tempfile.TemporaryDirectory() as tmp:
        exe = _build(tmp)
        out = subprocess.run([exe], input="".join(f"{_frame_hex(w)} {a}\n" for w, a in cases),
                             capture_output=True, text=True, check=True).stdout.split()
    assert len(out) == len(cases)
    for (words, alive), got_hex in zip(cases, out):
        state = cc.decode_0x100(b"".join(int(w).to_bytes(2, "little", signed=True) for w in words))
        force = max(-20.0, min(20.0, -sum(k * s for k, s in zip(K, state))))
        want, got = cc.encode_0x200(force, alive), bytes.fromhex(got_hex)
        f_want = int.from_bytes(want[:2], "little", signed=True)
        f_got = int.from_bytes(got[:2], "little", signed=True)
        assert abs(f_want - f_got) <= 1, (words, f_want, f_got)         # float against double: at most 1 mN apart
        assert got[2] == alive and cc.decode_0x200(got).checksum_ok


def test_the_force_is_clamped_and_signed_like_the_law():
    with tempfile.TemporaryDirectory() as tmp:
        exe = _build(tmp)
        lines = ["" .join([_frame_hex([3000, 0, 0, 0]), " 0\n"]),     # theta = +0.3 rad -> large positive force -> clamp
                 "" .join([_frame_hex([-3000, 0, 0, 0]), " 1\n"]),
                 "" .join([_frame_hex([10, 0, 0, 0]), " 2\n"])]        # theta = +1e-3 rad -> small positive force
        out = subprocess.run([exe], input="".join(lines), capture_output=True, text=True, check=True).stdout.split()
    forces = [cc.decode_0x200(bytes.fromhex(o)).force_n for o in out]
    assert forces[0] == 20.0 and forces[1] == -20.0 and 0.0 < forces[2] < 0.2


def test_the_header_in_the_project_holds_the_current_gains():
    path = INC / "ctrl_gains.h"
    if not path.exists():
        pytest.skip("run: py tools\\lqr_design.py --emit-header")
    text = path.read_text(encoding="utf-8")
    m = re.search(r"CTRL_K\[4\] = \{([^}]*)\}", text)
    have = [float(v.strip().rstrip("f")) for v in m.group(1).split(",")]
    for h, w in zip(have, design().K):
        assert abs(h - w) < 1e-5 * max(1.0, abs(w))
