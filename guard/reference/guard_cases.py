#!/usr/bin/env python3
"""The Python last check as a judge of the C++ one: drawn cases and what it says to them, as text for guard/reference_test.cc.

    guard_cases.py <chariot-intent checkout> [N [SEED]] > guard/testdata/reference_cases.txt

Only the PC runs this. The shapes are the cells themselves, so both judge the same squares. The chair rolls by the same
assumptions (chair/numbers.hh says them; here they are written out, for this is the other side of the comparison).

A line: n_cells n_people | map x y heading | v w | before v w | asked v w | near stands | box hull strict | cells ix iy kind .. | people x y vx vy r ..
  kind 1 road, 2 thing. The chair stands at 0 0 0. box: the reference refuses for the driving box; hull: for the hull alone; strict: for the
  hull with the box's margin as the room it keeps, and "never nearer than now" when it has less. near: the box touches something before it
  moves. stands: somebody would come as near to a chair that stands."""
import math
import random
import sys
from pathlib import Path

N = int(sys.argv[2]) if len(sys.argv) > 2 else 600
r = random.Random(int(sys.argv[3]) if len(sys.argv) > 3 else 1)
sys.path.insert(0, str(Path(sys.argv[1]) / "behaviour"))
from world import guard, shapes, swept  # noqa: E402

SURE, TURN, DELAY, HOLD, DT = 1.0, 1.5, 0.12, 0.02, 0.01                                        # DELAY: and the step of who decides
BOX, HULL, MARGIN = (0.95, 0.25, 0.45), (0.848, 0.159, 0.32), 0.091
RES, FIRST, SIZE = 0.10, -7.95, 160


def outline(body):
    f, b, s = body

    def at(x, y, h):
        c, n = math.cos(h), math.sin(h)
        return [(x + p * c - q * n, y + p * n + q * c) for p, q in ((f, s), (-b, s), (-b, -s), (f, -s))]
    return at


def near(a, b, most):
    return a + max(-most, min(most, b - a))


def roll(v, w, before, asked):
    """The way of the axle's middle: what was sent before, this command for HOLD, and the stop."""
    x = y = h = t = 0.0
    poses, ends = [(x, y, h)], [0.0]
    while True:
        told = before if t < DELAY - 1e-9 else asked if t < DELAY + HOLD - 1e-9 else (0.0, 0.0)
        if t >= DELAY + HOLD - 1e-9 and v == 0.0 and w == 0.0:
            return swept.Way(poses, ends)
        v1, w1 = (near(a, 0.0 if a * b < 0 else b, m * DT) for a, b, m in ((v, told[0], SURE), (w, told[1], TURN)))
        by, turn = (v + v1) / 2 * DT, (w + w1) / 2 * DT
        x, y, h, t, v, w = x + by * math.cos(h + turn / 2), y + by * math.sin(h + turn / 2), h + turn, t + DT, v1, w1
        poses.append((x, y, h))
        ends.append(t)


def disc(x, y, rad, n=32):
    return [(x + rad * math.cos(2 * math.pi * i / n), y + rad * math.sin(2 * math.pi * i / n)) for i in range(n)]


def case():
    v = 0.0 if r.random() < 0.15 else r.uniform(-0.5, 0.0) if r.random() < 0.15 else r.uniform(0.0, 1.5)
    w = 0.0 if r.random() < 0.5 else r.uniform(-1.0, 1.0)
    clip = lambda a, m: max(-m, min(m, a))                                                       # noqa: E731
    before = clip(v + r.uniform(-0.2, 0.2), 1.5), clip(w + r.uniform(-0.2, 0.2), 1.0)
    asked = (clip(v + r.uniform(-0.1, 0.1), 1.5), clip(w + r.uniform(-0.1, 0.1), 1.0)) if r.random() < 0.7 else (r.uniform(-0.5, 1.5), r.uniform(-1.0, 1.0))
    m = r.uniform(-0.3, 0.3), r.uniform(-0.3, 0.3), r.uniform(-math.pi, math.pi)
    c, s = math.cos(m[2]), math.sin(m[2])
    drawn = []
    for _ in range(r.choice([0, 1, 1, 2])):
        o, a, kind = (r.uniform(-1.0, 3.2), r.uniform(-1.5, 1.5)), r.uniform(0, math.pi), r.choice([1, 2])
        drawn.append((kind, shapes.body(o[0], o[1], a, r.uniform(0.05, 3.0), r.uniform(0.03, 0.4))))
    cells, around = [], []
    for iy in range(SIZE):
        for ix in range(SIZE):
            mx, my = FIRST + ix * RES, FIRST + iy * RES
            x, y = m[0] + c * mx - s * my, m[1] + s * mx + c * my
            if not drawn or not -2.0 < x < 4.2 or abs(y) > 2.6:
                continue
            sq = [(m[0] + c * p - s * q, m[1] + s * p + c * q) for p, q in ((mx + 0.05, my + 0.05), (mx - 0.05, my + 0.05), (mx - 0.05, my - 0.05), (mx + 0.05, my - 0.05))]
            kind = next((k for k, body in drawn if shapes.apart(sq, body) < 0.0), 0)
            if kind:
                cells.append((ix, iy, kind))
                around.append(shapes.Shape("road" if kind == 1 else "object", sq))
    people = []
    for _ in range(r.choice([0, 0, 1, 2, 4])):
        a, u = r.uniform(-math.pi, math.pi), r.choice([0.0, r.uniform(0.3, 1.6)])
        people.append((r.uniform(-1.5, 3.5), r.uniform(-2.0, 2.0), u * math.cos(a), u * math.sin(a), r.uniform(0.2, 0.3)))
    who = [shapes.Shape("person", disc(p[0], p[1], p[4]), v=(p[2], p[3])) for p in people]
    way = roll(v, w, before, asked)
    box, hull = outline(BOX), outline(HULL)
    first = box(*way[0])
    close = any(shapes.apart(first, x.points) <= 0.0 for x in around + who)
    stands = any(shapes.apart(first, x.until(way.ends[-1]).points) <= 0.0 for x in who)
    keep = [shapes.Shape(x.kind, x.points, MARGIN, None, x.v) for x in around + who]
    says = [int(guard.refuses(way, o, a) is not None) for o, a in ((box, around + who), (hull, around + who), (hull, keep))]
    f = "%.5f"
    return " ".join([str(len(cells)), str(len(people))] + [f % x for x in (*m, v, w, *before, *asked)] + [str(int(close)), str(int(stands))] + [str(x) for x in says]
                    + ["%d %d %d" % q for q in cells] + [f % x for p in people for x in p])


for _ in range(N):
    print(case())
