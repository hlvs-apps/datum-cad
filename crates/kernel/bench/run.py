#!/usr/bin/env python3
"""run.py [--accept] [-v] [kind or start of a name ...]: measures the kernel on 1241 small cases whose right answers
come from formulas and from integration along lines (occt-probe/src/truth), not from a kernel.

A case is a shape and a call, a text like (cut (box 10 10 10) (cyl 2 12)). occt-probe runs it, one process for each
case, so that a crash or an endless loop is a result like any other. The kernel measures its own bodies (volume,
validity, closed shells); 300 points near each body with a formula say whether what it calls inside is inside.

right      a valid closed solid of the right volume, or the right number, or a refusal where a refusal is right
inexact    a pair whose volume is off by less than 0.1 %
unchecked  right, but the kernel could not tell whether the body is valid
refused    the kernel said that it cannot do it; missing: that this is not ported yet
WRONG      a result without an error that is not right
crash, hang (20 s of computing), memory

expected.tsv lists the cases that are not right yet, and what they give. Better and worse than that is printed; the
exit code is 1 when something got worse. --accept writes the verdicts of this run into expected.tsv. -v prints what
the kernel said. Kinds: issues, pairs, cones, calls.

What a case in cases/*.jsonl may say about its answer:
volume, within   mm3, and how far off it may be
sheets           so many open sheets lie beside the solids; shell: a closed shell will do for a solid
box, tight       least and greatest x, y, z: the box may not be smaller; tight: nor 0.01 mm larger
mesh_within      the mesh holds the volume of the body to this part of it; else to 0.011 mm of its surface
max_planes       so many flat faces at most
value, text      a number that the call gives, with how far off it may be; a line that it prints
refuse           nothing but a refusal is right; may_refuse: that too"""
import argparse, collections, concurrent.futures, dataclasses, gzip, json, os, pathlib, resource, shutil, signal, subprocess
import sys, tempfile, time

HERE = pathlib.Path(__file__).resolve().parent
KINDS = ("issues", "cones", "calls", "pairs")
VERDICTS = {"right": 0, "inexact": 1, "unchecked": 1, "refused": 2, "missing": 2, "WRONG": 3, "crash": 4, "hang": 4, "memory": 4}
COMPUTING, WAITING, MEMORY = 20, 300, 3 * 2**30  # seconds, seconds, bytes: the limits of one case


@dataclasses.dataclass
class Case:
    kind: str
    name: str
    run: list      # the arguments of occt-probe
    right: dict    # the answer
    group: str     # a line of the summary


def load_cases():
    for kind in ("issues", "cones", "calls"):
        for line in open(HERE / "cases" / f"{kind}.jsonl"):
            if not line.startswith("#"):
                c = json.loads(line)
                yield Case(kind, c.pop("name"), c.pop("run"), c, f"{kind}: {c.pop('group')}" if "group" in c else kind)
    lines = [line.rstrip("\n").split("\t") for line in open(HERE / "cases" / "pairs.tsv") if not line.startswith("#")]
    for row in lines[1:]:
        pair = dict(zip(lines[0], row))
        numbers = {k: float(pair[k]) for k in ("volume_a", "volume_b", "depth", "shared", "error")}
        for operation in ("common", "fuse", "cut"):
            yield Case("pairs", f"{pair['name']}-{operation}", ["pair", operation, pair["a"], pair["b"]],
                       {"operation": operation, **numbers}, f"pairs: {pair['name'].split('-')[0]}")


# ---- running

@dataclasses.dataclass
class Run:
    how: str       # "ok", or a verdict that needs no judging
    why: str
    said: dict     # the lines of the kernel: name -> value
    seconds: float


def run(case, probe, scratch):
    """Runs a case in a process of its own, held to the limits."""
    file = scratch / f"{case.name}.out"
    arguments = [a.replace("{fixtures}", str(scratch)).replace("{scratch}", str(file)) for a in case.run]
    with tempfile.TemporaryFile(dir=scratch) as out, tempfile.TemporaryFile(dir=scratch) as errors:
        p = subprocess.Popen([str(probe), *arguments], stdout=out, stderr=errors, stdin=subprocess.DEVNULL)
        resource.prlimit(p.pid, resource.RLIMIT_CPU, (COMPUTING, COMPUTING + 5))
        resource.prlimit(p.pid, resource.RLIMIT_AS, (MEMORY, MEMORY))
        resource.prlimit(p.pid, resource.RLIMIT_CORE, (0, 0))
        late, end = False, time.time() + WAITING
        while (done := os.wait4(p.pid, os.WNOHANG))[0] == 0:
            if time.time() > end and not late:
                late = True
                p.kill()
            time.sleep(0.002)
        p.returncode = os.waitstatus_to_exitcode(done[1])
        out.seek(0)
        errors.seek(0)
        lines, complaint = out.read().decode(errors="replace").splitlines(), errors.read().decode(errors="replace")
    file.unlink(missing_ok=True)
    said = {}
    for line in lines:
        name, _, value = line.partition(" ")
        said.setdefault(name, value)
    how, why = "ok", ""
    if late or p.returncode in (-signal.SIGXCPU, -signal.SIGKILL):
        how, why = "hang", "came to: " + (list(said) or ["nothing"])[-1]
    elif p.returncode:
        first = next((line for line in complaint.splitlines() if line.strip()), "")
        how, why = "memory" if "memory allocation" in complaint else "crash", f"exit code {p.returncode} {first}"
    elif "refused" in said:
        why = said["refused"]
        how = "missing" if "not ported" in why or "NotImplemented" in why else "refused"
    elif said.get("end") != "ok":
        how, why = "crash", "no end"
    return Run(how, why[:160], said, done[2].ru_utime + done[2].ru_stime)


# ---- judging

def number(said, name):
    try:
        return float(said[name].split()[0])
    except (KeyError, ValueError, IndexError):
        return float("nan")


def judge(case, r):
    """The verdict of a run, and why."""
    right = case.right
    if r.how != "ok" and not ("box_plain" in r.said and "box" in right and "tight" not in right):
        refusal = r.how == "refused" and (right.get("refuse") or right.get("may_refuse"))
        return ("right", "") if refusal else (r.how, r.why)
    if right.get("refuse"):
        return "WRONG", "it should be refused"
    if case.kind == "pairs":
        return judge_pair(right, r.said)
    faults = Faults()
    if "volume" in right or right.get("body"):
        faults.body(r.said, "", right)
        if "written" in r.said:
            faults.body(r.said, "back_", right)
    if "max_planes" in right:
        kinds = dict(k.split("x") for k in r.said.get("face_types", "").split())
        if int(kinds.get("0", 0)) > right["max_planes"]:
            faults.add("flat facets instead of the curve")
    if "box" in right:
        faults.box(r.said, right)
    if "mesh_seconds" in r.said:
        faults.mesh(r.said, right.get("mesh_within"))
    for name, (value, within) in right.get("value", {}).items():
        if not abs(number(r.said, name) - value) <= within:
            faults.add(f"{number(r.said, name):.8g} for {value:.8g}")
    if "text" in right and not same_text(r.said.get("text", ""), right["text"]):
        faults.add(f"{r.said.get('text', '')} for {right['text']}")
    return faults.verdict()


def judge_pair(right, said):
    operation, shared, together = right["operation"], right["shared"], right["volume_a"] + right["volume_b"]
    volume = {"common": shared, "fuse": together - shared, "cut": right["volume_a"] - shared}[operation]
    within = 3 * right["error"] + 1e-4 + 1e-5 * together
    if operation == "common":  # What is shared may be tiny: it is held to 2 % of itself.
        within = min(within, max(3 * right["error"], 0.02 * shared, 2e-6))
    faults = Faults()
    volume_only = faults.body(said, "", {"volume": volume, "within": within})
    if operation == "fuse" and number(said, "solids") != 1 and right["depth"] > 1e-3:
        faults.add(f"{said.get('solids')} solids")
    if operation == "cut" and shared < within and said.get("faces") == said.get("faces_a"):
        faults.add("not cut")
    if volume_only and len(faults.found) == 1 and abs(number(said, "volume") - volume) < 1e-3 * abs(volume):
        return "inexact", faults.found[0]
    return faults.verdict()


class Faults:
    """What is wrong with a result, what is missing, and what the kernel could not check."""

    def __init__(self):
        self.found, self.missing, self.unchecked = [], [], []

    def add(self, fault):
        self.found.append(fault)

    def verdict(self):
        for verdict, faults in (("WRONG", self.found), ("missing", self.missing), ("unchecked", self.unchecked)):
            if faults:
                return verdict, ", ".join(faults)
        return "right", ""

    def body(self, said, prefix, right):
        """Looks at a measured body; true when its volume is wrong."""
        before = "read back: " if prefix else ""
        volume, within = right.get("volume"), right.get("within")
        solids, sheets = number(said, prefix + "solids"), right.get("sheets", 0)
        if not solids > 0 and not sheets and not right.get("shell"):
            if volume is None or volume > within:
                self.add(before + "no solid")
            return False
        measured = [number(said, prefix + n) for n in ("volume", "volume_plain")]
        off = volume is not None and not any(abs(v - volume) <= within for v in measured)
        if off:
            self.add(f"{before}volume {measured[0]:.7g} for {volume:.7g}")
        valid = said.get(prefix + "valid", "unknown")
        if valid == "0":
            self.add(before + "not valid")
        elif valid != "1":
            self.unchecked.append(f"{before}valid {valid}"[:160])
        loose = 0 if right.get("shell") else number(said, prefix + "loose")
        if number(said, prefix + "open_shells") != sheets or loose != sheets:
            self.add(before + "open")
        points = said.get(prefix + "points_wrong", "0")
        if points.split()[0] != "0":
            self.add(f"{before}{points} points on the wrong side" if points[0].isdigit() else f"{before}points {points}")
        return off

    def box(self, said, right):
        for name in ("box_plain", "box_tight") if "tight" in right else ("box_plain",):
            try:
                sides = [float(x) for x in said[name].split()]
            except (KeyError, ValueError):
                if name in said or name == "box_tight":
                    self.missing.append(name)
                continue
            # How far each side lies outside the right one.
            out = [(a - b) * (1 if i > 2 else -1) for i, (a, b) in enumerate(zip(sides, right["box"])) if b is not None]
            if min(out) < -(1e-2 if None in right["box"] else 1e-3):
                self.add(f"{name} {-min(out):.4f} mm too small")
            if name == "box_tight" and max(out) > 1e-2:
                self.add(f"{name} {max(out):.4f} mm too large")

    def mesh(self, said, part):
        volume, mesh = number(said, "volume"), number(said, "mesh_volume")
        within = 0.011 * number(said, "area") + 1e-3 if part is None else part * volume
        if not abs(mesh - volume) <= within:
            self.add(f"the mesh holds {mesh:.6g} of {volume:.6g} mm3")
        if said.get("faces_without_mesh") != "0":
            self.add(f"{said.get('faces_without_mesh')} faces without a mesh")
        if "mesh_bad_face" in said:
            self.add(f"a mesh of {said['mesh_bad_face']}")
        if number(said, "mesh_off_formula") > 0.02:
            self.add(f"mesh {number(said, 'mesh_off_formula'):.4f} mm off")


def same_text(a, b):
    """Whether two lines are the same, numbers to 0.2 %."""
    p, q = a.replace("/", ",").split(","), b.replace("/", ",").split(",")
    try:
        return len(p) == len(q) and all(abs(float(x) - float(y)) < 2e-3 * max(1, abs(float(y))) for x, y in zip(p, q))
    except ValueError:
        return a == b


# ---- the whole

def load_expected():
    rows = [line.rstrip("\n").split("\t") for line in open(HERE / "expected.tsv")]
    return {(kind, name): verdict for kind, name, verdict, _ in rows}


def accept(verdicts):
    old = {tuple(line.split("\t")[:2]): line for line in open(HERE / "expected.tsv")}
    for (kind, name), (verdict, why) in verdicts.items():
        old.pop((kind, name), None)
        if verdict != "right":
            old[kind, name] = f"{kind}\t{name}\t{verdict}\t{why[:100]}\n"
    with open(HERE / "expected.tsv", "w") as f:
        f.writelines(old[k] for k in sorted(old, key=lambda k: (KINDS.index(k[0]), k[1])))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--accept", action="store_true", help="write the verdicts into expected.tsv")
    parser.add_argument("-v", action="store_true", help="print what the kernel said")
    parser.add_argument("-j", type=int, default=os.cpu_count() or 4, help="how many cases side by side")
    parser.add_argument("--probe", type=pathlib.Path, help="an occt-probe that is built already")
    parser.add_argument("only", nargs="*", help="kinds, or starts of names")
    o = parser.parse_args()
    if not o.probe:
        subprocess.run(["cargo", "build", "--release", "-q", "-p", "occt-probe"], cwd=HERE.parent, check=True)
    probe = o.probe or HERE.parent / "target" / "release" / "occt-probe"
    cases = [c for c in load_cases() if not o.only or c.kind in o.only or c.name.startswith(tuple(o.only))]
    expected = load_expected()
    slow_first = sorted(cases, key=lambda c: -VERDICTS[expected.get((c.kind, c.name), "right")])  # what may hang
    start, runs, verdicts = time.time(), {}, {}
    with tempfile.TemporaryDirectory(prefix="kernel-bench-") as scratch:
        scratch = pathlib.Path(scratch)
        for f in (HERE / "fixtures").iterdir():
            if f.suffix == ".gz":
                (scratch / f.stem).write_bytes(gzip.decompress(f.read_bytes()))
            else:
                shutil.copy(f, scratch)
        with concurrent.futures.ThreadPoolExecutor(max(1, o.j)) as pool:
            for case, r in zip(slow_first, pool.map(lambda c: run(c, probe, scratch), slow_first)):
                runs[case.name], verdicts[case.kind, case.name] = r, judge(case, r)
    seconds = time.time() - start

    summary = collections.defaultdict(collections.Counter)
    for c in cases:
        verdict, why = verdicts[c.kind, c.name]
        summary[c.group][verdict] += 1
        if o.v:
            print(f"\n{c.kind} {c.name}: {verdict} {why}\n  occt-probe {' '.join(repr(a) if ' ' in a else a for a in c.run)}")
            print("".join(f"  {k} {v}\n" for k, v in runs[c.name].said.items()), end="")
    print(f"{'':42}" + "".join(f"{v:>10}" for v in VERDICTS))
    for group, counts in summary.items():
        print(f"{group:42}" + "".join(f"{counts[v] or '':>10}" for v in VERDICTS))
    worse = better = 0
    for (kind, name), (verdict, why) in sorted(verdicts.items()):
        was = expected.get((kind, name), "right")
        if VERDICTS[verdict] != VERDICTS[was]:
            got_worse = VERDICTS[verdict] > VERDICTS[was]
            worse, better = worse + got_worse, better + (not got_worse)
            print(f"{'WORSE' if got_worse else 'better'} {kind} {name}: {was} -> {verdict} {why}")
    slowest = sorted(runs, key=lambda n: -runs[n].seconds)[:5]
    print(f"{len(cases)} cases in {seconds:.0f} s, {worse} worse than expected, {better} better")
    print("slowest:", ", ".join(f"{n} {runs[n].seconds:.1f} s" for n in slowest))
    if o.accept:
        accept(verdicts)
    elif better and not worse:
        print("bench/run.py --accept writes the better verdicts into expected.tsv")
    sys.exit(worse > 0 and not o.accept)


if __name__ == "__main__":
    main()
