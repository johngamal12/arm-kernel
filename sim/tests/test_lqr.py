"""PLN-1, CTL-1, T-25: model, linearisation, LQR gains and the generated header (roadmap section 5.3)."""
import re

import numpy as np

from tools import lqr_design as ld

ROADMAP_K = (-77.6502, -18.5724, -9.92332, -12.1465)
ROADMAP_POLES = (-3.977, -0.091, 0.0, 3.971)


def test_open_loop_poles_match_the_roadmap():
    poles = ld.design().open_loop_poles
    for got, want in zip(poles, ROADMAP_POLES):
        assert abs(got - want) < 6e-4, (got, want)


def test_gains_match_the_roadmap():
    for got, want in zip(ld.design().K, ROADMAP_K):
        assert abs(got - want) < 5e-4 * max(1.0, abs(want)), (got, want)


def test_gain_signs_follow_the_convention():
    # theta > 0 leans towards +x, so the force must be positive for positive theta: K[0] < 0
    K = ld.design().K
    assert K[0] < 0 and K[1] < 0


def test_linearisation_matches_the_nonlinear_model():
    p = ld.Params()
    A, B = ld.linearise(p)
    eps, base = 1e-6, (0.0, 0.0, 0.0, 0.0)
    for j in range(4):
        s = list(base)
        s[j] = eps
        plus = ld.derivatives(tuple(s), 0.0, p)
        s[j] = -eps
        minus = ld.derivatives(tuple(s), 0.0, p)
        col = [(a - b) / (2 * eps) for a, b in zip(plus, minus)]
        assert np.allclose(col, A[:, j], atol=1e-5), (j, col, A[:, j])
    plus, minus = ld.derivatives(base, eps, p), ld.derivatives(base, -eps, p)
    assert np.allclose([(a - b) / (2 * eps) for a, b in zip(plus, minus)], B[:, 0], atol=1e-5)


def test_discretisation_is_exact_for_a_double_integrator():
    A = np.array([[0.0, 1.0], [0.0, 0.0]])
    B = np.array([[0.0], [1.0]])
    Ad, Bd = ld.discretise(A, B, 0.1)
    assert np.allclose(Ad, [[1, 0.1], [0, 1]]) and np.allclose(Bd, [[0.005], [0.1]])


def test_step_response_matches_the_roadmap():
    r = ld.step_response(ld.design(), theta0=0.1)
    assert abs(r["settle_s"] - 1.06) < 0.05          # |theta| stays within 0.01 rad after about 1.06 s
    assert abs(r["peak_force_N"] - 7.8) < 0.2
    assert abs(r["peak_cart_m"] - 0.15) < 0.01
    assert abs(r["final"][0]) < 0.01


def test_energy_of_the_nonlinear_model_is_conserved_without_friction_or_force():
    p = ld.Params(cart_friction=0.0)
    s = (0.5, 0.0, 0.0, 0.0)

    def energy(s):
        th, thd, _, xd = s
        m, l, M, I = p.pole_mass, p.pole_com, p.cart_mass, p.pole_inertia
        kin = 0.5 * M * xd ** 2 + 0.5 * m * ((xd + l * thd * np.cos(th)) ** 2 + (l * thd * np.sin(th)) ** 2) + 0.5 * I * thd ** 2
        return kin + m * ld.G * l * np.cos(th)
    e0 = energy(s)
    for _ in range(1000):
        s = ld.rk4_step(s, 0.0, 1e-3, p)
    assert abs(energy(s) - e0) < 1e-6


def test_header_holds_the_four_gains():
    d = ld.design()
    text = ld.header_text(d)
    m = re.search(r"CTRL_K\[4\] = \{([^}]*)\}", text)
    values = [float(v.strip().rstrip("f")) for v in m.group(1).split(",")]
    assert len(values) == 4
    for got, want in zip(values, ROADMAP_K):
        assert abs(got - want) < 5e-4 * max(1.0, abs(want))
    assert "#define CTRL_DT_S 0.001f" in text and "#define CTRL_FORCE_LIMIT_N 20.0f" in text
    assert "#ifndef CTRL_GAINS_H" in text and text.rstrip().endswith("#endif /* CTRL_GAINS_H */")


def test_header_is_reproducible():
    # no timestamps: regenerating must not change the file (a clean git diff)
    assert ld.header_text(ld.design()) == ld.header_text(ld.design())


def test_emit_header_writes_the_file():
    import tempfile, pathlib
    out = pathlib.Path(tempfile.mkdtemp()) / "inc" / "ctrl_gains.h"
    assert ld.main(["--emit-header", "--out", str(out)]) == 0
    assert out.read_text(encoding="utf-8") == ld.header_text(ld.design())
