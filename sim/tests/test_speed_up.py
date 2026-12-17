"""tools/speed_up_recording.py: the filter, the cut points, and (where ffmpeg exists) a real run on a generated clip."""
import shutil
import subprocess
import sys

import pytest

from tools import speed_up_recording as su


def test_the_filter_divides_the_timestamps_by_the_ratio():
    f = su.build_filter(13.8, clock=False)
    assert f.startswith("setpts=PTS/13.800000") and "fps=30" in f and "drawtext" not in f


def test_a_ratio_below_one_is_refused():
    with pytest.raises(ValueError):
        su.build_filter(0.5, clock=False)


def test_the_clock_names_emulated_time(tmp_path):
    font = tmp_path / "f.ttf"
    font.write_bytes(b"x")
    f = su.build_filter(10, clock=True, font=str(font))
    assert "drawtext" in f and "emulated time" in f and "%{pts" in f


def test_a_windows_font_path_is_escaped_for_the_filter(tmp_path):
    f = su.build_filter(10, clock=True, font="C:\\Windows\\Fonts\\consola.ttf")
    assert "fontfile='C\\:/Windows/Fonts/consola.ttf'" in f


def test_dry_run_prints_the_cut_and_the_length(tmp_path, capsys):
    raw = tmp_path / "r.mp4"
    raw.write_bytes(b"x")
    shutil_which = shutil.which("ffmpeg")
    if not shutil_which:
        pytest.skip("ffmpeg not installed")
    assert su.main([str(raw), "--ratio", "13.8", "--start", "12", "--seconds", "60", "--no-clock", "--dry-run", "--out", str(tmp_path / "o.mp4")]) == 0
    out = capsys.readouterr().out
    assert "-ss 12.000" in out and "-t 60.000" in out and "setpts=PTS/13.8" in out


@pytest.mark.skipif(not shutil.which("ffmpeg") or not shutil.which("ffprobe"), reason="ffmpeg not installed")
def test_a_real_clip_comes_out_at_the_emulated_length(tmp_path):
    raw = tmp_path / "raw.mp4"
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "lavfi", "-i", "testsrc=duration=12:size=640x360:rate=25", str(raw)], check=True)
    out = tmp_path / "o.mp4"
    assert su.main([str(raw), "--ratio", "4", "--start", "2", "--seconds", "2", "--no-clock", "--out", str(out)]) == 0
    d = float(subprocess.run(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", str(out)], capture_output=True, text=True).stdout)
    assert d == pytest.approx(2.0, abs=0.15)


def test_crop_goes_into_the_filter_and_is_checked():
    assert "crop=1150:1000:0:40" in su.build_filter(10, clock=False, crop="1150:1000:0:40")
    for bad in ("1150:1000", "a:b:c:d", "1150:1000:0:-4"):
        with pytest.raises(ValueError):
            su.build_filter(10, clock=False, crop=bad)
