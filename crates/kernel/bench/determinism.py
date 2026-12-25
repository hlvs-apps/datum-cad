#!/usr/bin/env python3
"""determinism.py [--many] [--runs N] [--probe FILE]: the same source gives the same bytes. Each case runs in N processes
with one thread and in N with every core; the BREP text, the STEP text and the triangles have to be the same in all of
them (`occt-probe dump`). A handful of cases, or with --many a few of every kind of call in bench/cases, five times."""
import argparse, concurrent.futures, gzip, os, pathlib, re, subprocess, sys, tempfile
sys.dont_write_bytecode = True
import run as bench

HERE = pathlib.Path(__file__).resolve().parent
EACH_KIND, CASES = 3, 110  # with --many: at most so many of one combination of calls, and in all
HANDFUL = [  # booleans, fillets, a chamfer, unify, offsets, a sweep, a loft
    "(chamfer 1 (box 10 20 30))",
    "(unify (fuse (fillet 1 (box 10 10 10)) (move 10 0 0 (box 10 10 10))))",
    "(cut (box 10 10 10) (move 5 5 5 (cyl 3 12)))",
    "(fuse (sphere 5) (move 3 1 2 (torus 6 2)))",
    "(fillet 1 (box 10 20 30))",
    "(unify (fuse (box 10 10 10) (move 10 0 0 (box 10 10 10))))",
    "(shell 1 (box 20 20 10))",
    "(skin 1 (cyl 5 10))",
    "(arcsweep 50 90 (ngonface 6 3))",
    "(loft 1 0 10 (ngonface 4 5) (ngonface 4 3))",
]


def shape_of(arguments, scratch):
    """The shape that a case of the bench builds, as one text, or None."""
    if arguments[0] in ("body", "step", "mesh", "breptext", "tightbox"):
        return arguments[1]
    if arguments[0] == "pair":
        return f"({arguments[1]} {arguments[2]} {arguments[3]})"
    if arguments[0] in ("read", "readmesh"):
        return arguments[1].replace("{fixtures}", str(scratch))
    return None


def many(scratch):
    for f in (HERE / "fixtures").iterdir():
        if f.suffix == ".gz":
            (scratch / f.stem).write_bytes(gzip.decompress(f.read_bytes()))
        else:
            (scratch / f.name).write_bytes(f.read_bytes())
    kinds = {}
    for case in bench.load_cases():
        shape = shape_of(case.run, scratch)
        if shape:
            # A call of its own for each combination of calls; booleans of pairs also by the group they come from.
            calls = tuple(sorted(set(re.findall(r"\(([a-z0-9]+)", shape)))) or ("read",)
            kinds.setdefault(calls, []).append(shape)
    # One of each combination first, then more of them until there are enough.
    picked = [of[i] for i in range(EACH_KIND) for of in kinds.values() if i < len(of)]
    return list(dict.fromkeys(HANDFUL + picked))[:CASES]


def dump(probe, shape, threads, prefix):
    try:
        r = subprocess.run([str(probe), "dump", shape, prefix], env={**os.environ, "OCCT_THREADS": str(threads)},
                           stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, timeout=60)
    except subprocess.TimeoutExpired:
        return {"": b"timeout"}
    files = {"": r.stdout.strip().rpartition(b"\n")[2] if r.returncode == 0 else str(r.returncode).encode()}
    for end in ("brep", "step", "tri"):
        file = pathlib.Path(f"{prefix}.{end}")
        files[end] = file.read_bytes() if file.exists() else b""
    return files


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--many", action="store_true")
    parser.add_argument("--runs", type=int)
    parser.add_argument("--probe", type=pathlib.Path, help="an occt-probe that is built already")
    parser.add_argument("--keep", type=pathlib.Path, help="a directory where the files of all runs stay")
    o = parser.parse_args()
    if not o.probe:
        subprocess.run(["cargo", "build", "--release", "-q", "-p", "occt-probe"], cwd=HERE.parent, check=True)
    probe = o.probe or HERE.parent / "target" / "release" / "occt-probe"
    runs = o.runs or (5 if o.many else 3)
    differing = empty = 0
    with tempfile.TemporaryDirectory() as scratch, concurrent.futures.ThreadPoolExecutor((os.cpu_count() or 4) // 3 + 1) as pool:
        scratch = o.keep or pathlib.Path(scratch)
        scratch.mkdir(parents=True, exist_ok=True)
        shapes = many(scratch) if o.many else HANDFUL
        jobs = [[(t, pool.submit(dump, probe, shape, t, str(scratch / f"{n}-{t}-{i}"))) for t in (1, 0) for i in range(runs)]
                for n, shape in enumerate(shapes)]
        for n, (shape, of) in enumerate(zip(shapes, jobs)):
            results = [(t, job.result()) for t, job in of]
            first = results[0][1]
            empty += len(first) == 1 or not first["brep"]
            ends = [e for e in ("", "brep", "step", "tri") if any(r.get(e) != first.get(e) for _, r in results)]
            if ends:
                differing += 1
                variants = [len({r.get(ends[-1]) for t, r in results if t == which}) for which in (1, 0)]
                print(f"DIFFERS {n}: {' '.join(e or 'output' for e in ends)} ({variants[0]}/{variants[1]} variants): {shape}")
    print(f"determinism: {len(shapes)} cases, {runs} runs of each with one thread and with all, {differing} differ, {empty} without a body")
    sys.exit(1 if differing else 0)


if __name__ == "__main__":
    main()
