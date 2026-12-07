#!/usr/bin/env python3
"""Wire the Phase 1 reference controller into the M7 project (P1.8). Safe to run twice.

    py tools\\apply_ecu_ref.py --check     show the diff, change nothing
    py tools\\apply_ecu_ref.py             apply

Edits only places CubeMX never regenerates:
  CM7/CMakeLists.txt        adds Core/Src/ecu_ref.c and ecu_ref_ctrl.c, and a CMake option ECU_REF_LOOP (default ON)
  CM7/Core/Src/main.c       inside USER CODE blocks: the include, ecu_ref_init(), and in the main loop
                            "#ifdef ECU_REF_LOOP ecu_ref_poll(); #else <your existing CAN probe loop> #endif"
With -DECU_REF_LOOP=OFF the P1.7 CAN probe is built exactly as before.
"""
import argparse
import difflib
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
MAIN_C = ROOT / "CM7" / "Core" / "Src" / "main.c"
CMAKE = ROOT / "CM7" / "CMakeLists.txt"
MARK = "ECU_REF_LOOP"


class PatchError(Exception):
    pass


def _read(path):
    raw = path.read_bytes().decode("utf-8")
    nl = "\r\n" if "\r\n" in raw else "\n"
    return raw.replace("\r\n", "\n"), nl


def patch_main(text):
    if MARK in text:
        return text, False
    out = text

    marker = "/* USER CODE BEGIN Includes */\n"
    if out.count(marker) != 1:
        raise PatchError("main.c: '/* USER CODE BEGIN Includes */' not found exactly once")
    out = out.replace(marker, marker + '#include "ecu_ref.h"\n', 1)

    end2 = "/* USER CODE END 2 */"
    if out.count(end2) != 1:
        raise PatchError("main.c: '/* USER CODE END 2 */' not found exactly once")
    k = out.index(end2)
    k = out.rfind("\n", 0, k) + 1                       # start of the line that holds the marker
    out = out[:k] + f"#ifdef {MARK}\n  ecu_ref_init();\n#endif\n" + out[k:]

    begin_while = "/* USER CODE BEGIN WHILE */"
    end_while = "/* USER CODE END WHILE */"
    if out.count(begin_while) != 1 or out.count(end_while) != 1:
        raise PatchError("main.c: the USER CODE BEGIN/END WHILE markers are not there exactly once")
    i = out.index(begin_while)
    m = re.compile(r"while\s*\(\s*1\s*\)\s*\{[ \t]*\n").search(out, i)
    if not m or m.start() > out.index(end_while):
        raise PatchError("main.c: no 'while (1) {' between the WHILE markers")
    head, rest = out[:m.end()], out[m.end():]
    j = rest.index(end_while)
    line_start = rest.rfind("\n", 0, j) + 1            # start of the line that holds the END WHILE marker
    body, tail = rest[:line_start], rest[line_start:]
    out = head + f"#ifdef {MARK}\n    ecu_ref_poll();\n#else\n" + body + "#endif\n" + tail
    return out, True


def patch_cmake(text):
    if MARK in text:
        return text, False
    out = text
    anchor = "# Add user sources here"
    if out.count(anchor) != 1:
        raise PatchError("CM7/CMakeLists.txt: '# Add user sources here' not found exactly once")
    out = re.sub(r"^([ \t]*)# Add user sources here[ \t]*$",
                 lambda m: f"{m.group(1)}# Add user sources here\n{m.group(1)}Core/Src/ecu_ref.c\n{m.group(1)}Core/Src/ecu_ref_ctrl.c",
                 out, count=1, flags=re.M)
    anchor2 = "# Enable CMake support for ASM and C languages"
    if out.count(anchor2) != 1:
        raise PatchError("CM7/CMakeLists.txt: '# Enable CMake support for ASM and C languages' not found exactly once")
    block = (f'# Phase 1: plain-loop reference controller (P1.8). Configure with -D{MARK}=OFF to build the P1.7 CAN probe instead.\n'
             f'option({MARK} "Phase 1 reference controller instead of the CAN probe" ON)\n'
             f'if({MARK})\n'
             f'    target_compile_definitions(${{CMAKE_PROJECT_NAME}} PRIVATE {MARK})\n'
             f'endif()\n\n')
    out = out.replace(anchor2, block + anchor2, 1)
    return out, True


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--check", action="store_true", help="print the diff and change nothing")
    a = ap.parse_args(argv)
    plans = []
    try:
        for path, fn in ((MAIN_C, patch_main), (CMAKE, patch_cmake)):
            if not path.exists():
                raise PatchError(f"{path.relative_to(ROOT)} does not exist")
            old, nl = _read(path)
            new, changed = fn(old)
            plans.append((path, old, new, nl, changed))
    except PatchError as e:
        print("ERROR:", e, "\nNothing was changed. Send me the file and I will adapt the script.", file=sys.stderr)
        return 2
    if not any(p[4] for p in plans):
        print("already applied: nothing to do")
        return 0
    for path, old, new, nl, changed in plans:
        if changed:
            sys.stdout.writelines(difflib.unified_diff(old.splitlines(True), new.splitlines(True),
                                                       f"a/{path.relative_to(ROOT).as_posix()}", f"b/{path.relative_to(ROOT).as_posix()}"))
    if a.check:
        return 0
    for path, old, new, nl, changed in plans:
        if changed:
            path.write_bytes(new.replace("\n", nl).encode("utf-8"))
            print("patched", path.relative_to(ROOT))
    print("done. Rebuild both cores:  cmake --preset Debug   then   cmake --build --preset Debug")
    return 0


if __name__ == "__main__":
    sys.exit(main())
