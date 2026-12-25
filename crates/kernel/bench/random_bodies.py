#!/usr/bin/env python3
"""random_bodies.py [-n COUNT] [--seed S] [--probe FILE] [-j N] [--show NUMBER] [kind ...]: random bodies held against
themselves, without a formula and without another kernel (occt-probe whole).

turned, swept, lofted, mirrored, joined (balls, cones, drums, rings and blocks fused and cut) and thin ones; those that are
joined with their mirror image or a turned copy (twice), or that are cut in the middle first (halves). The last two have a
formula, as the joined ones. Each is meshed at a random deflection. Told as faults:
volume     not that of the formula by more than 1e-4 of the body (and what the lines that measure it leave open)
formula    points on the other side of the surface than the formula says
crossing   triangles run through one another by more than 0.0001 mm
open       a side of a triangle has no other one
lacks      the box does not hold the triangles
excess     a side of the close box is more than 0.1 % of the size of the body too far out (and what the triangles are off)
points     the kernel puts a point on the other side of the surface than the triangles do
invalid    the kernel calls the body it made not valid; error: it cannot make or mesh it. (Not faults of the mesh.)"""
import argparse, collections, concurrent.futures, math, os, pathlib, random, subprocess

HERE = pathlib.Path(__file__).resolve().parent
KINDS = ("turned", "swept", "lofted", "mirrored", "joined", "thin", "twice", "halves")


def n(x):
    return f"{x:.4f}".rstrip("0").rstrip(".")


def outline(r, size):
    """A closed smooth line about (0, 0), an ellipse or a polygon."""
    kind = r.randrange(3)
    if kind == 0:
        k = r.randrange(5, 10)
        points = []
        for i in range(k):
            w, d = 2 * math.pi * (i + r.uniform(-0.2, 0.2)) / k, size * r.uniform(0.55, 1)
            points += [n(d * math.cos(w)), n(d * math.sin(w))]
        return f"(splineface {' '.join(points)})"
    if kind == 1:
        return f"(ellface {n(size * r.uniform(0.3, 1))} {n(size * r.uniform(0.3, 1))})"
    return f"(ngonface {r.randrange(3, 9)} {n(size * r.uniform(0.4, 0.8))})"


def turned(r):
    size, away = r.uniform(1, 10), r.uniform(0.5, 30)
    return f"(revolve {r.choice(['360', n(r.uniform(20, 340))])} (copymove {n(size + away)} {n(r.uniform(-20, 20))} 0 {outline(r, size)}))"


def swept(r):
    size = r.uniform(0.5, 4)
    kind = r.randrange(3)
    if kind == 0:
        return f"(arcsweep {n(size * r.uniform(2, 20))} {n(r.uniform(5, 170))} {outline(r, size)})"
    if kind == 1:
        return f"(helix {n(size * r.uniform(2, 8))} {n(size * r.uniform(2.6, 8))} {n(r.uniform(0.2, 2))} {outline(r, size)})"
    path, z = [], 0
    for _ in range(r.randrange(3, 6)):
        path += [n(r.uniform(-3, 3) * size), n(r.uniform(-3, 3) * size), n(z)]
        z += size * r.uniform(5, 12)
    return f"(pathsweep {r.randrange(2)} {' '.join(path)} {outline(r, size)})"


def lofted(r):
    size, z, heights, sections = r.uniform(1, 10), 0, [], []
    shape, k = r.randrange(2), r.randrange(3, 8)
    for _ in range(r.randrange(2, 5)):
        heights.append(n(z))
        z += size * r.uniform(0.5, 3)
        s = size * r.uniform(0.4, 1)
        section = f"(ellface {n(s)} {n(s * r.uniform(0.4, 1))})" if shape else f"(ngonface {k} {n(s)})"
        sections.append(f"(rot 0 0 1 {n(r.uniform(-25, 25))} {section})")
    return f"(loft {r.randrange(2)} {' '.join(heights)} {' '.join(sections)})"


def simple(r, size):
    a, b, c = (size * r.uniform(0.3, 1) for _ in range(3))
    s = r.choice([f"(sphere {n(a)})", f"(cyl {n(a)} {n(2 * b)})", f"(cone {n(a)} {n(b)} {n(2 * c)})", f"(box {n(a)} {n(b)} {n(c)})",
                  f"(torus {n(a + b / 3)} {n(b / 3)})", f"(ellext {n(a)} {n(b)} {n(c)})"])
    if r.random() < 0.5:
        s = f"(rot {n(r.uniform(-1, 1))} {n(r.uniform(-1, 1))} 1 {n(r.uniform(0, 180))} {s})"
    return f"(move {' '.join(n(size * r.uniform(-0.6, 0.6)) for _ in range(3))} {s})"


def joined(r):
    size = r.uniform(3, 20)
    s = simple(r, size)
    for _ in range(r.randrange(1, 4)):
        s = f"({r.choice(['fuse', 'cut', 'fuse', 'common'])} {s} {simple(r, size)})"
    return s


def mirrored(r):
    s = r.choice([turned, swept, lofted, joined])(r)
    return f"(mirrorx {s})" if r.random() < 0.6 else f"(fuse (move 0.5 0 0 {s}) (mirrorx (move 0.5 0 0 {s})))"


def ring(r, size):
    """A turned ellipse, whole or a part of it."""
    a, b = size * r.uniform(0.1, 0.4), size * r.uniform(0.1, 0.4)
    turn = r.choice([360, n(r.uniform(20, 340))])
    return f"(rot 0 0 1 {n(r.uniform(0, 360))} (ering {n(a + size * r.uniform(0.05, 1))} {n(a)} {n(b)} {turn}))"


def twice(r):
    size = r.uniform(3, 20)
    s = r.choice([ring, simple, lambda r, size: f"(cut {ring(r, size)} {simple(r, size)})", lambda r, size: f"(fuse {simple(r, size)} {simple(r, size)})"])(r, size)
    s = f"(move {' '.join(n(size * r.uniform(-0.3, 0.3)) for _ in range(3))} {s})"
    axis = r.choice(["0 0 1", "1 0 0", "0 1 0", f"{n(r.uniform(-1, 1))} {n(r.uniform(-1, 1))} 1"])
    other = r.choice([f"(mirrorx {s})", f"(rot {axis} {n(r.choice([180, 90, r.uniform(1, 180)]))} {s})"])
    return f"({r.choice(['fuse', 'fuse', 'cut', 'common'])} {s} {other})"


def halves(r):
    """A body with bores, cut in the middle, joined with its mirror image."""
    size = r.uniform(3, 20)
    s = r.choice([ring, simple])(r, size)
    for _ in range(r.randrange(3)):
        s = f"({r.choice(['fuse', 'cut'])} {s} {simple(r, size)})"
    s = f"(cut {s} (move {n(-6 * size)} {n(-3 * size)} {n(-3 * size)} (box {n(6 * size)} {n(6 * size)} {n(6 * size)})))"
    return f"(fuse {s} (mirrorx {s}))"


def thin(r):
    """Walls thinner than the deflection."""
    a, wall = r.uniform(3, 15), r.uniform(0.02, 0.5)
    h = a * r.uniform(0.3, 2)
    return r.choice([
        f"(cut (cyl {n(a)} {n(h)}) (move 0 0 -1 (cyl {n(a - wall)} {n(h + 2)})))",
        f"(cut (sphere {n(a)}) (sphere {n(a - wall)}))",
        f"(cut (cone {n(a)} {n(a / 2)} {n(h)}) (move 0 0 {n(-wall)} (cone {n(a - wall)} {n(a / 2 - wall)} {n(h)})))",
        f"(cut (cyl {n(a)} {n(h)}) (move {n(wall)} 0 {n(wall)} (cyl {n(a - 3 * wall)} {n(h)})))",
        f"(cut (torus {n(2 * a)} {n(a / 2)}) (torus {n(2 * a)} {n(a / 2 - wall)}))"])


def body(kind, seed):
    r = random.Random(f"{kind} {seed}")
    shape = globals()[kind](r)
    return shape, n(10 ** r.uniform(-2, -0.4))


def run(probe, shape, deflection):
    try:
        out = subprocess.run([probe, "whole", shape, deflection], capture_output=True, text=True, timeout=120)
    except subprocess.TimeoutExpired:
        return {}, ["hang"]
    said = dict(line.split(" ", 1) for line in out.stdout.splitlines() if " " in line)
    if "points_unlike" not in said:
        return said, ["error: " + (out.stderr.strip().splitlines() or list(said.values()) or ["?"])[-1][:100]]
    faults = [] if said.get("valid") == "1" else ["invalid"]
    if int(said["mesh_crossings"]):
        faults.append("crossing " + said["mesh_crossings"])
    if int(said["mesh_open"]) or "bare_faces" in said:
        faults.append("open " + said["mesh_open"])
    if float(said["box_plain_lacks"]) > 1e-6 or float(said["box_tight_lacks"]) > 1e-6 or float(said["box_snug_lacks"]) > 1e-6:
        faults.append(f"lacks {said['box_plain_lacks']} {said['box_tight_lacks']} {said['box_snug_lacks']}")
    if float(said["box_snug_excess"]) > 0.001 + 0.2 * float(deflection):
        faults.append(f"excess {said['box_snug_excess']}")
    if "right_volume" in said:
        right, by = map(float, said["right_volume"].split())
        if abs(float(said["volume"]) - right) > 1e-4 * right + 4 * by:
            faults.append(f"volume {said['volume']} for {right:.6g} +- {by}")
        if not said.get("points_wrong", "0 ").startswith("0 "):
            faults.append("formula " + said["points_wrong"])
    if not said["points_unlike"].startswith("0 "):
        faults.append("points " + said["points_unlike"])
    return said, faults


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("-n", type=int, default=50, help="how many of each kind")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("-j", type=int, default=os.cpu_count() or 4)
    p.add_argument("--probe", type=pathlib.Path, default=HERE.parent / "target/release/occt-probe")
    p.add_argument("--show", type=int, help="the text of this body of the kind")
    p.add_argument("kinds", nargs="*", default=KINDS)
    a = p.parse_args()
    if a.show is not None:
        print(*body(a.kinds[0], a.show), sep="\n")
        return
    cases = [(kind, a.seed + i) for kind in a.kinds for i in range(a.n)]
    with concurrent.futures.ThreadPoolExecutor(a.j) as pool:
        results = list(pool.map(lambda c: run(a.probe, *body(*c)), cases))
    count, triangles = collections.Counter(), collections.Counter()
    for (kind, seed), (said, faults) in zip(cases, results):
        triangles[kind] += int(said.get("triangles", 0))
        for f in faults:
            count[kind, f.split()[0].rstrip(":")] += 1
        if faults:
            print(kind, seed, "; ".join(faults))
    for kind in a.kinds:
        print(f"{kind}: {a.n} bodies, {triangles[kind]} triangles;", ", ".join(f"{f} {k}" for (q, f), k in sorted(count.items()) if q == kind) or "no fault")


if __name__ == "__main__":
    main()
