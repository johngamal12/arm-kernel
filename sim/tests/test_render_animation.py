"""tools/render_animation.py turns a plant.csv into a GIF (skipped when matplotlib is not installed)."""
import math

import pytest

pytest.importorskip("matplotlib")
pytest.importorskip("PIL")

from tools import render_animation


def test_renders_a_gif(tmp_path):
    csv = tmp_path / "plant.csv"
    rows = ["step,t_us,theta_rad,x_m,force_applied_N"]
    for k in range(600):
        rows.append(f"{k},{k * 1000},{0.05 * math.exp(-k / 150) * math.cos(k / 40):.9f},{0.02 * math.sin(k / 100):.9f},{math.sin(k / 30):.3f}")
    csv.write_text("\n".join(rows) + "\n")
    out = tmp_path / "out.gif"
    assert render_animation.main([str(csv), "--out", str(out), "--seconds", "0.5", "--fps", "10"]) == 0
    assert out.stat().st_size > 1000 and out.read_bytes()[:3] == b"GIF"
