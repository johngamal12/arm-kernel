#!/usr/bin/env python3
"""Collect the evidence of the project into one folder and one zip, with a hash list, so that someone else can check the numbers.

    py tools\\run_all.py all --seconds 20                      the runs this reads (build\\phase4, build\\phase5, build\\phase5_nompu)
    py tools\\make_evidence_pack.py                            writes build\\evidence_pack\\ and build\\evidence_pack.zip
    py tools\\make_evidence_pack.py --video build\\demo.mp4     also includes the rendered demo video

Nothing is recomputed: the files are copied as they are, the hashes are taken after copying, and the comparison table in the pack's README.md
is computed from the copied files. Run it again after new runs; the folder is rebuilt from scratch."""
import argparse
import hashlib
import json
import platform
import shutil
import subprocess
import sys
import zipfile
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
RUN_FILES = ("summary.json", "delay.csv", "bridge.csv", "plant.csv", "can_trace.csv", "show.csv")
CONTROL_FILES = ("bridge.csv", "delay.csv", "plant.csv", "can_trace.csv", "show.csv")      # what the control loop produces; the MPU runs must not change them
# runs of one group have the same input, so their control files must be identical; the show profile has another input than the normal one
GROUPS = (("normal profile (3 N tap every 3 s)",
           (("phase4/run1", "phase 4, run 1"), ("phase4/run2", "phase 4, run 2"), ("phase5/run1", "phase 5 (MPU on, faults injected), run 1"),
            ("phase5/run2", "phase 5 (MPU on, faults injected), run 2"), ("phase5_nompu", "phase 5 negative control (MPU off, same faults)"))),
          ("show profile (shoves and a travelling cart target)",
           (("show/base", "show, no faults"), ("show/mpu/run1", "show, MPU on, faults injected, run 1"), ("show/mpu/run2", "show, MPU on, faults injected, run 2"),
            ("show/nompu", "show negative control (MPU off, same faults)"))))
RUNS = tuple(r for _, g in GROUPS for r in g)
DOCS = ("README.md", "docs/coppelia.md", "docs/demo_runbook.md")


def sha(path):
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def git(*args):
    try:
        r = subprocess.run(["git", *args], cwd=ROOT, capture_output=True, text=True, timeout=20)
        return r.stdout.strip() if r.returncode == 0 else ""
    except (OSError, subprocess.SubprocessError):
        return ""


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--build", default=str(ROOT / "build"), help="folder that holds phase4, phase5, phase5_nompu (default: build)")
    ap.add_argument("--video", help="demo video to include (default: build/demo.mp4 if it exists)")
    ap.add_argument("--out", default=str(ROOT / "build" / "evidence_pack"), help="folder to write (a .zip with the same name is written next to it)")
    a = ap.parse_args()
    build, out = Path(a.build), Path(a.out)
    video = Path(a.video) if a.video else build / "demo.mp4"

    found = [(rel, title) for rel, title in RUNS if (build / rel / "summary.json").is_file()]
    if not found:
        sys.exit(f"no run folders under {build}: run  py tools\\run_all.py all --seconds 20  first")

    if out.exists():
        shutil.rmtree(out)
    out.mkdir(parents=True)

    copied = []
    for rel, _ in found:
        for name in RUN_FILES:
            src = build / rel / name
            if src.is_file():
                dst = out / "runs" / rel / name
                dst.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(src, dst)
                copied.append(dst)
    for src in sorted((ROOT / "docs" / "evidence").glob("*.md")):
        dst = out / "docs" / "evidence" / src.name
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)
        copied.append(dst)
    for rel in DOCS:
        src = ROOT / rel
        if src.is_file():
            dst = out / rel
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(src, dst)
            copied.append(dst)
    have_video = video.is_file()
    if have_video:
        dst = out / "video" / "demo.mp4"
        dst.parent.mkdir(parents=True)
        shutil.copy2(video, dst)
        copied.append(dst)

    # what was run, and on what
    commit, dirty = git("rev-parse", "HEAD"), bool(git("status", "--porcelain"))
    prov = {"made_utc": datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M:%S"), "git_commit": commit or "unknown", "git_tree_has_uncommitted_changes": dirty,
            "git_tag": git("describe", "--tags", "--always") or "unknown", "python": sys.version.split()[0], "platform": platform.platform()}
    (out / "provenance.json").write_text(json.dumps(prov, indent=2) + "\n")

    # comparison tables, computed from the copied files
    digests = {rel: {n: sha(out / "runs" / rel / n) for n in CONTROL_FILES if (out / "runs" / rel / n).is_file()} for rel, _ in found}
    sums = {rel: json.loads((out / "runs" / rel / "summary.json").read_text()) for rel, _ in found}
    rows = ["| Run | emulated s | CTL-2 | deadline misses | MemManage faults | aborted jobs | delay min / mean / max (us) |", "|---|---|---|---|---|---|---|"]
    for rel, title in found:
        s, e = sums[rel], sums[rel].get("ecu", {})
        d = s.get("sense_to_actuation_us", {})
        rows.append(f"| {title} | {s.get('emulated_s', '?')} | {'pass' if s.get('ctl2_pass') else 'FAIL'} | {e.get('k_miss_total', 'n/a')} | "
                    f"{e.get('port_mm_count', 'n/a')} | {e.get('k_aborted_total', 'n/a')} | {d.get('min', '?')} / {d.get('mean', '?')} / {d.get('max', '?')} |")
    compare, identical_all = [], {}
    for gtitle, members in GROUPS:
        grp = [(rel, title) for rel, title in members if rel in digests]
        if not grp:
            continue
        names = [n for n in CONTROL_FILES if any(n in digests[rel] for rel, _ in grp)]
        table = ["| Control file | " + " | ".join(title for _, title in grp) + " |", "|---|" + "---|" * len(grp)]
        for n in names:
            table.append(f"| {n} | " + " | ".join(digests[rel].get(n, "-")[:12] for rel, _ in grp) + " |")
        ident = {n: all(digests[rel].get(n) == digests[grp[0][0]].get(n) for rel, _ in grp) for n in names}
        identical_all.update({f"{gtitle}: {n}": ok for n, ok in ident.items()})
        verdict = ("Identical across all runs listed: " + ", ".join(n for n, ok in ident.items() if ok) if any(ident.values()) else "No file is identical across these runs")
        if not all(ident.values()):
            verdict += ". NOT identical: " + ", ".join(n for n, ok in ident.items() if not ok) + " (check that the runs have the same --seconds)"
        compare.append(f"### {gtitle}\n\n" + "\n".join(table) + f"\n\n{verdict}.\n")
    identical = identical_all
    comparison = "\n".join(compare)

    readme = f"""# Evidence pack

Made {prov['made_utc']} UTC from commit `{prov['git_commit'][:12]}`{' (the working tree had uncommitted changes)' if dirty else ''}, tag/describe `{prov['git_tag']}`, Python {prov['python']}, {prov['platform']}.
Everything here is a copy of what the runs wrote; nothing was recomputed or edited. The time in every file is emulated time.

## Runs

{chr(10).join(rows)}

## Do the control files change when the MPU is on and a task misbehaves?

First 12 hex digits of the SHA-256 of each file (full hashes are in `SHA256SUMS.txt`). Only runs with the same input and the same length (`--seconds`) are comparable, so the normal profile and the show profile are compared separately.

{comparison}
## What is in this folder

- `runs/<run>/`: `summary.json` (the checks and the kernel's own counters), `delay.csv` (sensor-to-actuator delay of every sample), `bridge.csv`, `plant.csv` (cart and pole every step), `can_trace.csv` (every CAN frame).
- `docs/evidence/`: one file per phase with the command, the expected output and what it proves; `README.md` there is the index.
- `docs/`, `README.md`: how to run everything, the demo runbook, the CoppeliaSim notes.
{'- `video/demo.mp4`: the rendered backup video. Made with the commands in `docs/demo_runbook.md` it is drawn from `runs/show/` (MPU on, no faults, MPU off): every curve is a column of plant.csv or show.csv of those runs, every counter comes from their summary.json.' if have_video else '- (no video was included in this pack)'}
- `provenance.json`, `SHA256SUMS.txt`.

## Check a copy of this pack

PowerShell, from this folder: `Get-FileHash -Algorithm SHA256 runs\\phase5\\run1\\plant.csv` and compare with the line in `SHA256SUMS.txt`.
Linux: `sha256sum -c SHA256SUMS.txt`.

## Limits

Emulation in Renode, not hardware; the Cortex-M7 only; fault injection is a fixed schedule of precise data-access violations. See `docs/evidence/phase5.md` and the results chapter.
"""
    (out / "README.md").write_text(readme)
    copied.append(out / "README.md")
    copied.append(out / "provenance.json")

    lines = [f"{sha(p)}  {p.relative_to(out).as_posix()}" for p in sorted(copied)]
    (out / "SHA256SUMS.txt").write_text("\n".join(lines) + "\n")

    zpath = out.with_suffix(".zip")
    if zpath.exists():
        zpath.unlink()
    with zipfile.ZipFile(zpath, "w", zipfile.ZIP_DEFLATED) as z:
        for p in sorted(out.rglob("*")):
            if p.is_file():
                z.write(p, Path(out.name) / p.relative_to(out))
    print(f"evidence pack: {len(lines)} files in {out}")
    print(f"zip: {zpath} ({zpath.stat().st_size / 1e6:.1f} MB)")
    for n, ok in identical.items():
        print(f"  {n}: {'identical' if ok else 'DIFFERENT'}")


if __name__ == "__main__":
    main()
