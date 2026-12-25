#!/usr/bin/env python3
"""Random pairs of bodies: how far they are apart, held against their triangles.

  random_pairs.py [-n PAIRS] [--from NUMBER] [--off MM] [kind ...]
  random_pairs.py --show NUMBER kind       prints the two bodies

The triangles are nowhere farther than --off from the bodies, so the two distances may differ by twice that.
"""
import argparse, concurrent.futures, math, os, random, subprocess, sys
import random_bodies as rb
from random_bodies import n


def moved(r, s, far):
    a, z = r.uniform(0, 2 * math.pi), r.uniform(-1, 1)
    d = math.sqrt(1 - z * z)
    turn = f"(rot {n(r.uniform(-1, 1))} {n(r.uniform(-1, 1))} 1 {n(r.uniform(0, 360))} {s})"
    return f"(move {n(far * d * math.cos(a))} {n(far * d * math.sin(a))} {n(far * z)} {turn})"


def beside(kind):
    """Two bodies near each other."""
    def pair(r):
        body = lambda: getattr(rb, r.choice(kind))(r)
        return body(), moved(r, body(), r.uniform(3, 40))
    return pair


def screw(r):
    """A pin with a thread in a hole, in the middle, beside it or a little aslant."""
    size, play = r.uniform(1, 6), 10 ** r.uniform(-2, 0)
    pitch = size * r.uniform(0.3, 0.6)
    ridge = pitch * 0.35
    pin = f"(union (cyl {n(size)} {n(6 * pitch)}) (move 0 0 {n(pitch)} (helix {n(size + 0.5 * ridge)} {n(pitch)} {n(r.uniform(1, 4))} (ngonface 4 {n(ridge)}))))"
    wide = size + 1.5 * ridge + play
    hole = f"(cut (move {n(-2 * wide)} {n(-2 * wide)} 0 (box {n(4 * wide)} {n(4 * wide)} {n(5 * pitch)})) (move 0 0 -1 (cyl {n(wide)} {n(9 * pitch + 2)})))"
    place = r.randrange(3)
    if place == 1:
        pin = f"(move {n(0.6 * play)} 0 0 {pin})"
    if place == 2:
        pin = f"(rot 1 {n(r.uniform(-1, 1))} 0 {n(math.degrees(0.3 * play / (6 * pitch)))} {pin})"
    return pin, hole


def housing(r):
    """A body in its own offset: as near all along."""
    body = r.choice([rb.swept, rb.lofted, rb.turned])(r)
    return f"(skin {n(10 ** r.uniform(-2, 0))} {body})", body


def nut(r):
    """Two threads of one pitch in each other."""
    size, turns = r.uniform(2, 8), r.uniform(1, 4)
    pitch = size * r.uniform(0.4, 0.7)
    helix = lambda wide, k: f"(helix {n(size + wide)} {n(pitch)} {n(turns)} (ngonface {k} {n(pitch * 0.2)}))"
    return helix(0, r.choice([4, 6])), f"(move 0 0 {n(pitch * r.uniform(0.4, 0.6))} {helix(pitch * r.uniform(0, 0.4), 4)})"


KINDS = {"swept": beside(["swept"]), "lofted": beside(["lofted"]), "any": beside(["swept", "lofted", "turned", "joined"]),
         "screw": screw, "housing": housing, "nut": nut}


def pair(kind, number):
    return KINDS[kind](random.Random(f"{kind} {number}"))


def run(probe, a, b, off):
    """(what it said, what is wrong)."""
    try:
        r = subprocess.run([probe, "gap", a, b, str(off)], capture_output=True, text=True, timeout=200)
    except subprocess.TimeoutExpired:
        return {}, "time"
    said = dict(line.split(" ", 1) for line in r.stdout.splitlines() if " " in line)
    if "gap_triangles" not in said:
        return said, "none: " + said.get("refused", r.stderr[-120:].strip() or "?")
    gap, right = float(said["gap"]), float(said["gap_triangles"])
    wrong = []
    if abs(gap - right) > 2.5 * off + 1e-3 + 1e-4 * gap:
        wrong.append(f"gap {gap:.6f}, triangles {right:.6f}")
    if gap > 1e-6:
        near, far = said["within_0.98"].split()[0], said["within_1.02"].split()[0]
        if near != "false" or far != "true":
            wrong.append(f"within: {near} {far}")
    return said, "; ".join(wrong)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("-n", type=int, default=50)
    p.add_argument("--from", dest="first", type=int, default=0)
    p.add_argument("--off", type=float, default=0.005)
    p.add_argument("--show", type=int)
    p.add_argument("--probe", default="target/release/occt-probe")
    p.add_argument("kinds", nargs="*")
    a = p.parse_args()
    if a.show is not None:
        print("\n".join(pair(a.kinds[0], a.show)))
        return
    jobs = [(k, i) for k in a.kinds or KINDS for i in range(a.first, a.first + a.n)]
    with concurrent.futures.ThreadPoolExecutor(int(os.environ.get("JOBS", 8))) as pool:
        said = list(pool.map(lambda job: run(a.probe, *pair(*job), a.off), jobs))
    for kind in dict.fromkeys(k for k, _ in jobs):
        of = [(i, s, w) for (k, i), (s, w) in zip(jobs, said) if k == kind]
        ms = lambda key: sorted(float(s[key].split()[-1]) for _, s, _ in of if key in s)
        slow = {key: ms(key) for key in ("gap_ms", "within_0.98")}
        print(kind, len(of), "wrong", sum(bool(w) for _, _, w in of), *(f"{k} median {v[len(v) // 2]:.1f} most {v[-1]:.0f}" for k, v in slow.items() if v))
        for i, _, w in of:
            if w:
                print("  ", i, w[:160])


if __name__ == "__main__":
    main()
