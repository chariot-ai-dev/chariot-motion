"""generate: the chair's optimal-control problem, stage by stage, as C (CasADi writes it). Runs on a PC; what it writes is kept in the repository.

  generate.py           writes stages.c and stages.h beside itself
  generate.py --check   says whether they are what this file writes, with this version of CasADi

THE CHAIR: x y heading v w, driven by a (m/s2) and turn (rad/s2), dt a stage: a unicycle, held to a car's moves by |w| <= |v| / radius. v has its sign: back is under 0.
THE WISH: near the candidate (r = its place, heading and speed at that time), with little push and little turn.
THE LIMITS, as rows g in the order of solver.cc: [a, turn,] v, w, dir v/radius - w, dir v/radius + w, the four corners' distance along a half-plane each (front left, front
right, rear left, rear right), for three persons the distance to two discs on the chair (front, rear), squared, in parts of what is asked.
Everything that is a number of the chair comes in by the row, from chair/numbers.hh; only the weights stand here."""
import sys
from pathlib import Path

import casadi as ca

VERSION = "3.8.2"                      # of CasADi: another one may write other C
LATERAL, ALONG, HEADING, SPEED, PUSH, TURN, LAST = 2.0, 0.5, 0.5, 1.0, 0.25, 0.15, 3.0
ROW = ["xr", "yr", "hr", "vr", "dir", "sharp", "dt", "front", "rear", "half", "disc_front", "disc_rear"]
PLANES, PERSONS = 4, 3


def rhs(x, u):
    return ca.vertcat(x[3] * ca.cos(x[2]), x[3] * ca.sin(x[2]), x[4], u[0], u[1])


def step(x, u, dt):
    k1 = rhs(x, u)
    k2 = rhs(x + dt / 2 * k1, u)
    k3 = rhs(x + dt / 2 * k2, u)
    k4 = rhs(x + dt * k3, u)
    return x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)


def stage(kind):
    """(inputs and state, row, cost, limits, dynamics); FATROP wants the inputs first."""
    nu = 0 if kind == "last" else 2
    ux, row = ca.SX.sym("ux", nu + 5), ca.SX.sym("row", len(ROW) + 2 * PLANES + 3 * PERSONS)
    r, more = {n: row[i] for i, n in enumerate(ROW)}, row[len(ROW):]
    u, x = ux[:nu], ux[nu:]
    c, s, dx, dy = ca.cos(r["hr"]), ca.sin(r["hr"]), x[0] - r["xr"], x[1] - r["yr"]
    cost = (ALONG * (c * dx + s * dy) ** 2 + LATERAL * (-s * dx + c * dy) ** 2 + HEADING * (x[2] - r["hr"]) ** 2 + SPEED * (x[3] - r["vr"]) ** 2) * (LAST if kind == "last" else 1)
    if nu:
        cost += PUSH * u[0] ** 2 + TURN * u[1] ** 2
    g = [u[0], u[1]] if nu else []
    if kind != "first":                # where it is now cannot be helped
        g += [x[3], x[4], r["dir"] * x[3] * r["sharp"] - x[4], r["dir"] * x[3] * r["sharp"] + x[4]]
        c, s = ca.cos(x[2]), ca.sin(x[2])
        for i, (a, b) in enumerate([("front", 1), ("front", -1), ("rear", 1), ("rear", -1)]):
            a, b = r[a], b * r["half"]
            g.append(more[2 * i] * (x[0] + a * c - b * s) + more[2 * i + 1] * (x[1] + a * s + b * c))
        for i in range(PERSONS):
            px, py, part = (more[2 * PLANES + 3 * i + k] for k in range(3))
            g += [((x[0] + r[d] * c - px) ** 2 + (x[1] + r[d] * s - py) ** 2) * part for d in ("disc_front", "disc_rear")]
    return ux, row, cost, ca.vertcat(*g), step(x, u, r["dt"]) if nu else ca.SX.zeros(0, 1)


def write(folder):
    cg = ca.CodeGenerator("stages.c", dict(with_header=True, casadi_int="int"))
    sizes = []
    for kind in ("first", "step", "last"):
        ux, row, f, g, dyn = stage(kind)
        scale, ld, lg = ca.SX.sym("scale"), ca.SX.sym("ld", dyn.numel()), ca.SX.sym("lg", g.numel())
        H, grad = ca.hessian(scale * f + ca.dot(ld, dyn) + ca.dot(lg, g), ux)

        def augmented(v):              # one column a row of V, its value below
            return ca.vertcat(ca.jacobian(v, ux).T, v.T)
        for name, more, out in [("cost", [scale], [scale * f]), ("gradient", [scale], [scale * ca.gradient(f, ux)]), ("limits", [], [dyn, g]),
                                ("slopes", [], [augmented(dyn), augmented(g)]), ("bends", [scale, ld, lg], [ca.vertcat(H, grad.T)])]:
            cg.add(ca.Function("chair_%s_%s" % (kind, name), [ux, row] + more, [ca.densify(v) for v in out], dict(cse=True)))
        sizes.append((kind, g.numel()))
    cg.generate(str(folder) + "/")
    head = "/* WRITTEN by planner/solver/generate.py with CasADi %s. Do not edit: change that file. */\n" % VERSION
    for name in ("stages.c", "stages.h"):
        p = folder / name
        p.write_text(head + p.read_text())
    with open(folder / "stages.h", "a") as h:
        h.write("#define CHAIR_ROW %d\n#define CHAIR_PLANES %d\n#define CHAIR_PERSONS %d\n" % (len(ROW) + 2 * PLANES + 3 * PERSONS, PLANES, PERSONS))
        h.write("".join("#define CHAIR_LIMITS_%s %d\n" % (k.upper(), n) for k, n in sizes) + '#define CHAIR_CASADI "%s"\n' % VERSION)


if __name__ == "__main__":
    here = Path(__file__).resolve().parent
    if ca.__version__ != VERSION:
        sys.exit("CasADi %s is here, %s is asked for" % (ca.__version__, VERSION))
    if "--check" in sys.argv:
        import tempfile
        with tempfile.TemporaryDirectory() as t:
            write(Path(t))
            old = [n for n in ("stages.c", "stages.h") if (Path(t) / n).read_text() != (here / n).read_text()]
        sys.exit("not current: %s" % ", ".join(old) if old else print("generated code is current"))
    write(here)
