"""make_scenes: what the reference in Python (chariot-workbench, cockpit/share.py) answers, as test data for share_test.

  make_scenes.py WORKBENCH OUT [--all]      --all: many more, for the long comparison; not kept in the repository

Each series is one drive from the start, as the planner keeps what it learns of people: `series NAME width n_things [x y r]...`, then for each call
  c  dt x y h v wish  n_line  n_movers      the chair's outline's middle, its heading, speed and wish
  l  x y ...                                the line
  m  x y vx vy half wheels ...              one line for each person
  o  factor who touch n_way n_people        the answer: the pace, for which mover (-1: none), too narrow after so many m (-1: nowhere)
  w  x y ...                                the way, every third point
  g  gives ...                              the belief for each mover
Inputs are rounded before the reference sees them, so both get the same."""
import math
import sys
from pathlib import Path

import numpy as np

root, out = Path(sys.argv[1]), Path(sys.argv[2])
sys.path[:0] = [str(root / "cockpit"), str(root / "crowd"), str(root / "cockpit/tests")]
import drivers  # noqa: E402
import hall  # noqa: E402
import share  # noqa: E402
import test_share as made  # noqa: E402

CALLS, FIRST = [], []
real = share.Share.plan


def noted(self, line, x, y, h, v, wish, field, movers, dt):
    r = lambda a: round(float(a), 4)
    line = [(r(a), r(b)) for a, b in line]
    movers = [(*map(r, m[:5]), *m[5:]) for m in movers]
    x, y, h, v, wish, dt = map(r, (x, y, h, v, wish, dt))
    way, pace, who = real(self, line, x, y, h, v, wish, field, movers, dt)
    people = self.people
    FIRST.append(self)                                          # with two chairs: the first one's plans only
    if self is not FIRST[0]:
        return way, pace, who
    CALLS.append(["c %r %r %r %r %r %r %d %d" % (dt, x, y, h, v, wish, len(line), len(movers)), "l " + " ".join("%g %g" % p for p in line)]
                 + ["m %r %r %r %r %r %d" % (*m[:5], bool(len(m) > 5 and m[5])) for m in movers]
                 + ["o %g %d %.3f %d %d" % (self.out[1], people.index(who) if who in people else -1, -1 if self.touch is None else self.touch, len(way), len(people)),
                    "w " + " ".join("%.3f %.3f" % p for p in way[::3]), "g " + " ".join("%.4f" % q.gives for q in people)])
    return way, pace, who


share.Share.plan = noted
text = []


def series(name, width, things, run, calls):
    CALLS.clear()
    FIRST.clear()
    run()
    text.append("series %s %g %d %s" % (name, width, len(things), " ".join("%g" % a for t in things for a in t)))
    for c in CALLS[:calls]:
        text.extend(c)


P, every = made.Person, "--all" in sys.argv
n = 400 if every else 24
MEET = {
    "nobody": (2.0, [], {}), "gives_way": (1.6, [((9, 0.0), (-1.2, 0), True)], {}), "phone": (2.6, [((9, 0.0), (-1.2, 0))], {}),
    "narrow": (1.6, [((9, 0.0), (-1.2, 0))], {}), "crosses": (4.0, [((5, -4.0), (0, 1.2))], {}), "stands": (3.0, [((4, 0.1), (0.0, 0.0))], {}),
    "pole": (2.4, [((7, 0.2), (-1.0, 0.1))], dict(things=((4.0, 0.3, 0.1),)))}
for name, (width, people, more) in MEET.items():
    k = n if name == "nobody" or every else round(1.6 * n)
    series(name, width, more.get("things", ()), lambda: made.meet(width, [P(*q) for q in people], k * made.DT, **more), calls=k)
series("another_chair", 3.0, (), lambda: made.meet(3.0, [], round(1.6 * n) * made.DT, other=made.Chair(9.0, 0.0, math.pi)), calls=round(1.6 * n))      # on wheels
for scene in ("both", "busy", "across") if not every else list(hall.SCENES):
    for density in (0.15,) if not every else (0.1, 0.2, 0.3):
        def run():
            g, h, c = np.random.default_rng(1000), hall.Hall(scene, density, 3), drivers.Chair("ours")
            for k in range(5 * (18 if not every else 200)):
                c.step(h, hall.DT, g)
                h.step(c.pose)
        series("hall_%s_%g" % (scene, density), hall.WIDE, (), run, calls=200)
out.write_text("\n".join(text) + "\n")
print(len(text), "lines,", out.stat().st_size // 1024, "KB")
