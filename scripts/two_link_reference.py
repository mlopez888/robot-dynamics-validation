"""Independent two-link reference from COM Jacobians and Lagrange's equation.

Coordinates follow docs/two-link-model.md. This module does not import or call
the C++ library. It builds kinetic energy from COM velocities and computes the
velocity terms through numerical mass-matrix derivatives (Christoffel symbols),
not the C++ implementation's expanded force formulas.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Params:
    m1: float = 1.0
    m2: float = 1.0
    l1: float = 1.0
    l2: float = 1.0
    r1: float = 0.5
    r2: float = 0.5
    i1: float = 1.0 / 12.0
    i2: float = 1.0 / 12.0
    g: float = 9.81
    b1: float = 0.0
    b2: float = 0.0


def geometry(p, q1, q2):
    """Return COM coordinates and their two-column position Jacobians."""
    a = q1 + q2
    x1, y1 = p.r1 * math.sin(q1), -p.r1 * math.cos(q1)
    x2 = p.l1 * math.sin(q1) + p.r2 * math.sin(a)
    y2 = -p.l1 * math.cos(q1) - p.r2 * math.cos(a)
    j1 = ((p.r1 * math.cos(q1), p.r1 * math.sin(q1)), (0.0, 0.0))
    j2 = ((p.l1 * math.cos(q1) + p.r2 * math.cos(a),
           p.l1 * math.sin(q1) + p.r2 * math.sin(a)),
          (p.r2 * math.cos(a), p.r2 * math.sin(a)))
    return ((x1, y1), (x2, y2)), (j1, j2)


def mass_matrix(p, q1, q2):
    _, (j1, j2) = geometry(p, q1, q2)
    # Rotational velocities are q1_dot and q1_dot+q2_dot.
    axes = ((1.0, 0.0), (1.0, 1.0))
    out = []
    for a in range(2):
        row = []
        for b in range(2):
            dot = lambda x, y: sum(u * v for u, v in zip(x, y))
            row.append(p.m1 * dot(j1[a], j1[b]) + p.m2 * dot(j2[a], j2[b])
                       + p.i1 * axes[0][a] * axes[0][b]
                       + p.i2 * axes[1][a] * axes[1][b])
        out.append(tuple(row))
    return tuple(out)


def energy(p, state):
    q1, q2, w1, w2 = state
    positions, _ = geometry(p, q1, q2)
    matrix = mass_matrix(p, q1, q2)
    kinetic = 0.5 * sum((w1, w2)[i] * matrix[i][j] * (w1, w2)[j]
                        for i in range(2) for j in range(2))
    potential = p.g * (p.m1 * positions[0][1] + p.m2 * positions[1][1])
    return kinetic + potential


def derivative(p, state):
    q = state[:2]
    w = state[2:]
    m = mass_matrix(p, *q)
    # Central differences differentiate the independently constructed kinetic
    # metric. The 1e-5 rad increment balances truncation and roundoff here.
    eps = 1e-5
    dm = []
    for k in range(2):
        plus, minus = list(q), list(q)
        plus[k] += eps
        minus[k] -= eps
        mp, mm = mass_matrix(p, *plus), mass_matrix(p, *minus)
        dm.append(tuple(tuple((mp[i][j] - mm[i][j]) / (2 * eps)
                              for j in range(2)) for i in range(2)))
    _, jac = geometry(p, *q)
    gravity = [p.g * (p.m1 * jac[0][i][1] + p.m2 * jac[1][i][1])
               for i in range(2)]
    damping = (p.b1 * w[0], p.b2 * w[1])
    velocity = []
    for i in range(2):
        velocity.append(sum(0.5 * (dm[k][i][j] + dm[j][i][k] - dm[i][j][k])
                            * w[j] * w[k] for j in range(2) for k in range(2)))
    rhs = [-gravity[i] - damping[i] - velocity[i] for i in range(2)]
    det = m[0][0] * m[1][1] - m[0][1] * m[1][0]
    return (w[0], w[1],
            (rhs[0] * m[1][1] - rhs[1] * m[0][1]) / det,
            (m[0][0] * rhs[1] - m[1][0] * rhs[0]) / det)


def rk4_step(p, state, h):
    add = lambda s, k, t: tuple(x + t * y for x, y in zip(s, k))
    a = derivative(p, state)
    b = derivative(p, add(state, a, h / 2))
    c = derivative(p, add(state, b, h / 2))
    d = derivative(p, add(state, c, h))
    return tuple(state[i] + h * (a[i] + 2*b[i] + 2*c[i] + d[i]) / 6
                 for i in range(4))


def trajectory(p, initial, duration, steps):
    h = duration / steps
    state = tuple(initial)
    yield state
    for _ in range(steps):
        state = rk4_step(p, state, h)
        yield state
