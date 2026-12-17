#!/usr/bin/env python3
"""Turn the screen recording of a slow CoppeliaSim run into a clip that plays at the speed of the simulation, with a clock of emulated time on it.

CoppeliaSim and Renode advance in lock-step, so 60 s of emulated time takes about 14 minutes of wall clock (the bridge prints the exact ratio at the end:
"wall clock 828 s for 60 s emulated (ratio 13.8)"). Recorded as it happens, the cart crawls. Played at ratio times the speed, it moves like the real thing.

    py tools\\speed_up_recording.py raw.mp4 --ratio 13.8 --out build\\demo_live.mp4
    py tools\\speed_up_recording.py raw.mp4 --ratio 13.8 --start 12 --seconds 60 --out build\\demo_live.mp4     (cut the first 12 s of the recording, keep 60 s of emulated time)
    py tools\\speed_up_recording.py raw.mp4 --ratio 13.8 --start 12 --crop 1150:1000:0:40 --out build\\demo_live.mp4   (whole screen recorded: keep only the CoppeliaSim window)

--start is in seconds of the RECORDING: the moment the simulation starts running (CoppeliaSim's clock leaves 00:00:00). The clock on the video counts
emulated seconds from there, so it is only as good as that cut and the ratio. Use the ratio of THIS run, not the one in the runbook.
Needs ffmpeg (winget install Gyan.FFmpeg). The sound is dropped. The result is 1280 pixels wide at most and 30 frames per second."""
import argparse
import os
import shutil
import subprocess
import sys

FONTS = ("C:/Windows/Fonts/consola.ttf", "C:/Windows/Fonts/arial.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf",
         "/usr/share/fonts/dejavu/DejaVuSansMono.ttf", "/System/Library/Fonts/Menlo.ttc", "/Library/Fonts/Arial.ttf")


def build_filter(ratio, clock, font=None, width=1280, crop=None):
    """The ffmpeg video filter: speed up, 30 fps, optionally cut out the CoppeliaSim window (crop = "w:h:x:y"), at most `width` wide, and the clock of emulated time."""
    if ratio < 1:
        raise ValueError("the ratio is wall clock seconds per emulated second: 1 or more")
    chain = [f"setpts=PTS/{ratio:.6f}", "fps=30"]
    if crop:
        if len(crop.split(":")) != 4 or not all(v.isdigit() for v in crop.split(":")):
            raise ValueError("--crop is width:height:x:y in pixels, for example 1920:1080:0:0")
        chain.append(f"crop={crop}")
    chain.append(f"scale='min({width},iw)':-2")
    if clock:
        font = font or next((f for f in FONTS if os.path.isfile(f)), None)
        if font:
            esc = font.replace("\\", "/").replace(":", "\\:")
            chain.append(f"drawtext=fontfile='{esc}':text='emulated time  %{{pts\\:hms}}':x=24:y=24:fontsize=28:fontcolor=white:"
                         f"box=1:boxcolor=black@0.6:boxborderw=10")
        else:
            print("no font found for the clock: the video is made without it (pass --font FILE.ttf)", file=sys.stderr)
    return ",".join(chain)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("recording", help="the screen recording of the whole run (mp4, mkv, mov ...)")
    ap.add_argument("--ratio", type=float, required=True, help="wall clock seconds per emulated second, as the bridge printed it (about 13.8)")
    ap.add_argument("--out", default="demo_live.mp4")
    ap.add_argument("--start", type=float, default=0.0, help="seconds of the recording to cut off at the start (until the simulation runs)")
    ap.add_argument("--seconds", type=float, help="emulated seconds to keep (default: to the end of the recording)")
    ap.add_argument("--crop", metavar="W:H:X:Y", help="keep only this part of the picture (pixels): the CoppeliaSim window, when the whole screen was recorded")
    ap.add_argument("--no-clock", action="store_true", help="no clock of emulated time on the video")
    ap.add_argument("--font", help="a .ttf file for the clock (default: one that is installed)")
    ap.add_argument("--dry-run", action="store_true", help="print the ffmpeg command and stop")
    a = ap.parse_args(argv)
    if not shutil.which("ffmpeg"):
        sys.exit("ffmpeg not found (winget install Gyan.FFmpeg)")
    if not os.path.isfile(a.recording):
        sys.exit(f"{a.recording}: no such file")
    cmd = ["ffmpeg", "-y", "-loglevel", "error", "-stats"]
    if a.start:
        cmd += ["-ss", f"{a.start:.3f}"]
    cmd += ["-i", a.recording]
    if a.seconds:
        cmd += ["-t", f"{a.seconds:.3f}"]                                 # an output option: the output runs in emulated time
    cmd += ["-an", "-vf", build_filter(a.ratio, not a.no_clock, a.font, crop=a.crop), "-c:v", "libx264", "-crf", "20", "-pix_fmt", "yuv420p", a.out]
    if a.dry_run:
        print(subprocess.list2cmdline(cmd))
        return 0
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    subprocess.run(cmd, check=True)
    probe = shutil.which("ffprobe")
    if probe:
        d = subprocess.run([probe, "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", a.out], capture_output=True, text=True).stdout.strip()
        if d:
            print(f"wrote {a.out}: {float(d):.1f} s of video = emulated time at the speed of the simulation")
    return 0


if __name__ == "__main__":
    sys.exit(main())
