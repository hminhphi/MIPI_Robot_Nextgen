"""Exact kinematics of the MIPI v3 leg (4-bar) and the fits used in mipi_robot_v3.urdf.

Plane of the leg = base X-Z (X toward the knees, Z up), origin on the hip (servo) axis. Lengths in mm.
  q      hip angle: thigh below the horizontal, knee K = Lc (cos q, -sin q)
  P      body pin of the upper link (fixed)
  T      shin pin of the upper link, Lt behind the knee on the shin
  W      wheel axle, Lk beyond the knee on the shin (on the line T-K)

  K = Lc (cos q, -sin q)
  D = |P - K|,  u = (P - K) / D,  n = (u_z, -u_x)
  a = (Lt^2 - Lr^2 + D^2) / (2 D),  h = sqrt(Lt^2 - a^2)
  T = K + a u + h n                        (this branch over the whole working range)
  W = K + (Lk / Lt) (K - T)

URDF joint values (R leg; the L leg has all three negated), with phi(v) = atan2(-v_z, v_x):
  hip   = q - Q0
  inner = [phi(W - K) - q] - [phi(W0 - K0) - Q0]
  pin   = phi(T - P) - phi(T0 - P)

    python meshes/cad/leg_fourbar.py        prints the working range, the fits and their errors
"""
import math

LC, LK, LT, LR = 70.0, 70.0, 20.0, 74.5
P = (26.07, 28.67)
Q0 = 0.359317                  # URDF zero pose (hip angle)
D_RANGE = (40.0, 120.0)        # wheel axle below the hip axis, mm (user, 2026-11-28)


def phi(vx, vz):
    return math.atan2(-vz, vx)


def points(q):
    """K, T, W for hip angle q (rad)."""
    K = (LC * math.cos(q), -LC * math.sin(q))
    dx, dz = P[0] - K[0], P[1] - K[1]
    D = math.hypot(dx, dz)
    ux, uz = dx / D, dz / D
    a = (LT ** 2 - LR ** 2 + D ** 2) / (2.0 * D)
    h = math.sqrt(LT ** 2 - a ** 2)
    T = (K[0] + a * ux + h * uz, K[1] + a * uz - h * ux)
    W = (K[0] + LK / LT * (K[0] - T[0]), K[1] + LK / LT * (K[1] - T[1]))
    return K, T, W


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def joints(q):
    """URDF joint values (hip, inner, pin) of the R leg for hip angle q."""
    K, T, W = points(q)
    K0, T0, W0 = points(Q0)
    inner = (phi(W[0] - K[0], W[1] - K[1]) - q) - (phi(W0[0] - K0[0], W0[1] - K0[1]) - Q0)
    pin = phi(T[0] - P[0], T[1] - P[1]) - phi(T0[0] - P[0], T0[1] - P[1])
    return q - Q0, wrap(inner), wrap(pin)


def wheel_depth(q):
    """Distance from the hip axis to the wheel axle (mm)."""
    W = points(q)[2]
    return math.hypot(W[0], W[1])


def q_for_depth(d, lo=0.2, hi=1.15):
    """Hip angle that puts the wheel axle d mm from the hip axis (bisection; d grows with q here)."""
    for _ in range(60):
        m = 0.5 * (lo + hi)
        if wheel_depth(m) < d:
            lo = m
        else:
            hi = m
    return 0.5 * (lo + hi)


Q_RANGE = (q_for_depth(D_RANGE[0]), q_for_depth(D_RANGE[1]))


def polyfit(xs, ys, deg, through_zero=False):
    """Least-squares polynomial (lowest power first), without numpy."""
    p0 = 1 if through_zero else 0
    n = deg + 1 - p0
    A = [[sum(x ** (i + j + 2 * p0) for x in xs) for j in range(n)] for i in range(n)]
    b = [sum(y * x ** (i + p0) for x, y in zip(xs, ys)) for i in range(n)]
    for i in range(n):                                    # Gauss-Jordan
        piv = max(range(i, n), key=lambda r: abs(A[r][i]))
        A[i], A[piv], b[i], b[piv] = A[piv], A[i], b[piv], b[i]
        for r in range(n):
            if r != i:
                f = A[r][i] / A[i][i]
                A[r] = [x - f * y for x, y in zip(A[r], A[i])]
                b[r] -= f * b[i]
    c = [b[i] / A[i][i] for i in range(n)]
    return ([0.0] if through_zero else []) + c


def peval(c, x):
    return sum(ci * x ** i for i, ci in enumerate(c))


def minimax_slope(xs, ys):
    """Slope k of y = k x (through zero, so the zero pose stays exact) with the smallest worst error."""
    best = None
    lo, hi = -5.0, 5.0
    for _ in range(4):
        for i in range(2001):
            k = lo + (hi - lo) * i / 2000.0
            e = max(abs(y - k * x) for x, y in zip(xs, ys))
            if best is None or e < best[0]:
                best = (e, k)
        lo, hi = best[1] - (hi - lo) / 100.0, best[1] + (hi - lo) / 100.0
    return best[1], best[0]


if __name__ == "__main__":
    qs = [Q_RANGE[0] + (Q_RANGE[1] - Q_RANGE[0]) * i / 400.0 for i in range(401)]
    J = [joints(q) for q in qs]
    hip = [j[0] for j in J]
    print("working range: wheel %.0f .. %.0f mm below the hip  ->  hip angle %.4f .. %.4f rad (%.2f .. %.2f deg)"
          % (D_RANGE[0], D_RANGE[1], Q_RANGE[0], Q_RANGE[1], math.degrees(Q_RANGE[0]), math.degrees(Q_RANGE[1])))
    print("URDF hip joint limits (R): %.4f .. %.4f  (L: %.4f .. %.4f)" % (hip[0], hip[-1], -hip[-1], -hip[0]))
    xs = [points(q)[2][0] for q in qs]
    print("wheel axle stays within X %.2f .. %.2f mm of the hip axis (an almost straight vertical path)" % (min(xs), max(xs)))
    for idx, name in ((1, "inner"), (2, "pin")):
        ys = [j[idx] for j in J]
        k, e = minimax_slope(hip, ys)
        print("%-5s range %.4f .. %.4f rad | URDF mimic multiplier %.6f (worst %.4f rad)" % (name, min(ys), max(ys), k, e))
        for deg in (3, 5):
            c = polyfit(hip, ys, deg, through_zero=True)
            err = max(abs(peval(c, x) - y) for x, y in zip(hip, ys))
            print("      poly deg %d through 0: %s   worst %.2e rad" % (deg, " ".join("%+.6f" % v for v in c[1:]), err))
    ds = [wheel_depth(q) for q in qs]
    c = polyfit(ds, qs, 5)
    print("hip angle from wheel depth d (mm), q = sum c_i d^i: %s   worst %.2e rad" % (" ".join("%+.6e" % v for v in c),
          max(abs(peval(c, d) - q) for d, q in zip(ds, qs))))
    c = polyfit(qs, ds, 5)
    print("wheel depth from hip angle q (rad), d = sum c_i q^i: %s   worst %.3f mm" % (" ".join("%+.5f" % v for v in c),
          max(abs(peval(c, q) - d) for q, d in zip(qs, ds))))
    for d in (40, 50, 60, 70, 80, 90, 100, 110, 120):
        q = q_for_depth(d)
        h, i, p = joints(q)
        print("   d %3d mm: q %.4f rad (%.2f deg) -> hip %+.4f inner %+.4f pin %+.4f" % (d, q, math.degrees(q), h, i, p))
