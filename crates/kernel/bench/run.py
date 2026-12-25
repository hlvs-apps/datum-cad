#!/usr/bin/env python3
"""run.py [--accept] [-v] [kind or start of a name ...]: measures the kernel on 1241 small cases whose right answers
come from formulas and from integration along lines (occt-probe/src/truth), or, for 67 of them, from another kernel.

A case is a shape and a call, a text like (cut (box 10 10 10) (cyl 2 12)). occt-probe runs it, one process for each
case, so that a crash or an endless loop is a result like any other. The kernel measures its own bodies (volume,
validity, closed shells); 300 points near each body with a formula (100 where rings are paired) say whether what it calls
inside is inside.

right      a valid closed solid of the right volume, or the right number, or a refusal where a refusal is right
unchecked  right, but the kernel could not tell whether the body is valid
inexact    a right body, but a volume of it is off: a pair by less than 0.1 %, or the plain volume or area by any amount
refused    the kernel said that it cannot do it; missing: that this is not ported yet
WRONG      a result without an error that is not right
crash, memory, hang (20 s of computing; 5 s where it is expected)

There are two volumes: the one with a tolerance is held to the right answer, the plain one (one rule of fixed points for
a face, as in OCCT) to the first, and so with the areas. OCCT's plain ones are as far off; how far each may be is written
down.

expected.tsv lists the cases that are not right yet: the verdict, what the kernel said, and the faults with their sizes
(mm, mm3, points). Better and worse than that is printed; a new fault or one that grew by a tenth is worse too. The exit
code is 1 when something got worse. --accept writes the verdicts of this run into expected.tsv. -v prints what the kernel
said. Kinds: issues, pairs, cones, calls.

What a case in cases/*.jsonl may say about its answer:
volume, within   mm3, and how far off it may be
solids           so many solids, else one; not asked where two bodies are shared or cut
sheets           so many open sheets lie beside the solids; shell: a closed shell will do for a solid
box, tight       least and greatest x, y, z: the box may not be smaller; tight: nor 0.01 mm larger
mesh_within      the mesh holds the volume of the body to this part of it; else to 0.011 mm of its surface
max_planes       so many flat faces at most
value, text      a number that the call gives, with how far off it may be; a line that it prints
refuse           nothing but a refusal is right; may_refuse: that too
formula          false: occt-probe has no formula for this shape, so no points are asked for
by               who gives the answer where neither a formula nor lines do"""
import argparse, collections, concurrent.futures, dataclasses, gzip, json, math, os, pathlib, re, resource, shutil
import signal, subprocess, sys, tempfile, time

HERE = pathlib.Path(__file__).resolve().parent
KINDS = ("issues", "cones", "calls", "pairs")
VERDICTS = {"right": 0, "unchecked": 1, "inexact": 2, "refused": 3, "missing": 3, "WRONG": 4, "crash": 5, "hang": 5, "memory": 5}
GREW = 1.1  # A fault is larger than expected from here on: the last digits differ from one C library to the next.
COMPUTING, WAITING, MEMORY = 20, 300, 3 * 2**30  # seconds, seconds, bytes: the limits of one case
STILL_HANGS = 5  # Seconds for a case that is expected to hang.
FEW_POINTS = 100  # Whether a point is inside a body with crossing lines of rings takes 14 ms, in OCCT too.


@dataclasses.dataclass
class Case:
    kind: str
    name: str
    run: list      # the arguments of occt-probe
    right: dict    # the answer
    group: str     # a line of the summary


def load_cases(all_points=True):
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
            rings = any(ring in pair["a"] + pair["b"] for ring in ("(torus", "(ring", "(ering"))
            points = [str(FEW_POINTS)] if rings and not all_points else []
            yield Case("pairs", f"{pair['name']}-{operation}", ["pair", operation, pair["a"], pair["b"], *points],
                       {"operation": operation, **numbers}, f"pairs: {pair['name'].split('-')[0]}")


# ---- running

@dataclasses.dataclass
class Run:
    how: str       # "ok", or a verdict that needs no judging
    why: str
    said: dict     # the lines of the kernel: name -> value
    seconds: float


def run(case, probe, scratch, computing=COMPUTING):
    """Runs a case in a process of its own, held to the limits."""
    file = scratch / f"{case.name}.out"
    arguments = [a.replace("{fixtures}", str(scratch)).replace("{scratch}", str(file)) for a in case.run]
    with tempfile.TemporaryFile(dir=scratch) as out, tempfile.TemporaryFile(dir=scratch) as errors:
        p = subprocess.Popen([str(probe), *arguments], stdout=out, stderr=errors, stdin=subprocess.DEVNULL)
        resource.prlimit(p.pid, resource.RLIMIT_CPU, (computing, computing + 5))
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

def judge(case, r):
    """What a run is worth."""
    right, command = case.right, case.run[0]
    if r.how != "ok":
        refusal = r.how == "refused" and (right.get("refuse") or right.get("may_refuse"))
        return Verdict("right") if refusal else Verdict(r.how, r.why)
    has_formula = command not in ("read", "readmesh") and right.get("formula", True)
    faults = Faults(r.said, has_formula)
    if right.get("refuse"):
        faults.add("not refused", "it should be refused")
        return faults.verdict()
    if case.kind == "pairs":
        return judge_pair(right, faults)
    if command in ("body", "step", "mesh", "read", "readmesh", "breptext"):
        faults.body("", right)
        if command == "step":
            faults.body("back_", right)
    if "max_planes" in right:
        kinds = dict(re.findall(r"(\d+)x(\d+)", faults.line("face_types")))
        if not kinds or int(kinds.get("0", 0)) > right["max_planes"]:
            faults.add("facets", "flat facets instead of the curve")
    if "box" in right:
        faults.box(right)
    if command in ("mesh", "readmesh"):
        faults.mesh(right.get("mesh_within"))
    for name, (value, within) in right.get("value", {}).items():
        off = abs(faults.number(name) - value)
        if not off <= within:
            faults.add(name, f"{faults.number(name):.8g} for {value:.8g}", off)
    if "text" in right and not same_text(faults.line("text"), right["text"]):
        faults.add("text", f"{r.said.get('text', '')} for {right['text']}")
    return faults.verdict()


def judge_pair(right, faults):
    operation, shared, together = right["operation"], right["shared"], right["volume_a"] + right["volume_b"]
    volume = {"common": shared, "fuse": together - shared, "cut": right["volume_a"] - shared}[operation]
    within = 3 * right["error"] + 1e-4 + 1e-5 * together
    if operation == "common":  # What is shared may be tiny: it is held to 2 % of itself.
        within = min(within, max(3 * right["error"], 0.02 * shared, 2e-6))
    faults.body("", {"volume": volume, "within": within, "solids": 1 if operation == "fuse" and right["depth"] > 1e-3 else None})
    if operation == "cut" and shared < within and faults.line("faces") == faults.line("faces_a"):
        faults.add("not cut", "not cut")
    if faults.sizes.get("volume", 1e300) < 1e-3 * abs(volume):
        faults.small.add("volume")
    return faults.verdict()


@dataclasses.dataclass
class Verdict:
    name: str            # one of VERDICTS
    why: str = ""
    faults: dict = dataclasses.field(default_factory=dict)  # what is wrong -> how much

    def is_worse_than(self, other):
        if VERDICTS[self.name] != VERDICTS[other.name]:
            return VERDICTS[self.name] > VERDICTS[other.name]
        return any(size > GREW * other.faults.get(fault, 0) for fault, size in self.faults.items())


class Faults:
    """Looks for what is wrong in the lines that the kernel said, what is missing, and what the kernel could not check."""

    def __init__(self, said, has_formula):
        self.said, self.has_formula = said, has_formula
        self.sizes, self.found, self.missing, self.unchecked = {}, [], [], []
        self.small = set()  # the faults of a body that is right

    def add(self, fault, text, size=1.0):
        self.sizes[fault] = float(f"{size:.3g}") if size < 1e300 else 1e300  # What is no number is as wrong as can be.
        self.found.append(text)

    def verdict(self):
        for verdict, texts in (("WRONG", self.found if set(self.sizes) - self.small else []), ("missing", self.missing),
                               ("inexact", self.found), ("unchecked", self.unchecked)):
            if texts:
                return Verdict(verdict, ", ".join(texts), self.sizes)
        return Verdict("right")

    def line(self, name):
        """A line that has to be there: a program that no longer says it hides what it was asked for."""
        if name not in self.said and f"no {name}" not in self.sizes:
            self.add(f"no {name}", f"{name} is not said")
        return self.said.get(name, "")

    def number(self, name):
        try:
            return float(self.line(name).split()[0])
        except (ValueError, IndexError):
            return float("nan")

    def body(self, prefix, right):
        """Looks at a measured body."""
        before = "read back: " if prefix else ""
        volume, within = right.get("volume"), right.get("within")
        if prefix + "null" in self.said:
            return self.add(before + "solid", before + "no shape")
        solids, sheets = self.number(prefix + "solids"), right.get("sheets", 0)
        if not solids > 0 and not sheets and not right.get("shell"):
            if solids != 0 or volume is None or volume > within:
                self.add(before + "solid", before + "no solid")
            return None
        measured, plain = self.number(prefix + "volume"), self.number(prefix + "volume_plain")
        if volume is not None and not abs(measured - volume) <= within:
            self.add(before + "volume", f"{before}volume {measured:.7g} for {volume:.7g}", abs(measured - volume))
        self.plain(before + "plain volume", plain, measured, within)
        if right.get("solids", 1) not in (None, solids):
            self.add(before + "solids", f"{before}{solids:.0f} solids")
        area = self.number(prefix + "area")
        self.plain(before + "plain area", self.number(prefix + "area_plain"), area)
        if solids > 0 and not area >= (1 - 1e-6) * (36 * math.pi * measured**2) ** (1 / 3):
            self.add(before + "area", f"{before}area {area:.7g} is less than a ball of this volume has")
        elif prefix and not abs(area - self.number("area")) <= 1e-4 + 1e-5 * area:
            self.add(before + "area", f"{before}area {area:.7g} for {self.number('area'):.7g}", abs(area - self.number("area")))
        valid = self.line(prefix + "valid")
        if valid == "0":
            self.add(before + "valid", before + "not valid")
        elif valid != "1":
            self.unchecked.append(f"{before}valid {valid}"[:160])
            self.sizes[before + "valid unknown"] = 1.0
            self.small.add(before + "valid unknown")
        loose = 0 if right.get("shell") else self.number(prefix + "loose")
        if self.number(prefix + "open_shells") != sheets or loose != sheets:
            self.add(before + "open", before + "open")
        if solids > 0 and self.has_formula:
            points = self.line(prefix + "points_wrong")
            wrong, _, asked = points.partition(" of ")
            if not wrong.isdigit() or asked in ("", "0"):
                self.add(before + "points", f"{before}points {points}", 1e300)
            elif wrong != "0":
                self.add(before + "points", f"{before}{points} points on the wrong side", int(wrong))

    def plain(self, name, plain, exact, within=None):
        """Holds a number of the plain integrals to that of the ones with a tolerance."""
        if not abs(plain - exact) <= (within or 1e-4 + 1e-5 * abs(exact)):
            self.add(name, f"{name} {plain:.7g} for {exact:.7g}", abs(plain - exact))
            self.small.add(name)

    def box(self, right):
        for name in ("box_plain", "box_tight") if "tight" in right else ("box_plain",):
            said = self.line(name)
            if said.startswith("unknown"):
                self.missing.append(f"{name} {said}"[:160])
                continue
            sides = numbers(said)
            if len(sides) != 6:
                self.add(f"{name} small", f"{name} is no box: {said}"[:160], 1e300)
                continue
            # How far each side lies outside the right one.
            out = [(a - b) * (1 if i > 2 else -1) for i, (a, b) in enumerate(zip(sides, right["box"])) if b is not None]
            if out and min(out) < -(1e-2 if None in right["box"] else 1e-3):
                self.add(f"{name} small", f"{name} {-min(out):.4f} mm too small", -min(out))
            if out and name == "box_tight" and max(out) > 1e-2:
                self.add(f"{name} large", f"{name} {max(out):.4f} mm too large", max(out))

    def mesh(self, part):
        volume, mesh = self.number("volume"), self.number("mesh_volume")
        within = 0.011 * self.number("area") + 1e-3 if part is None else part * volume
        if not abs(mesh - volume) <= within:
            self.add("mesh volume", f"the mesh holds {mesh:.6g} of {volume:.6g} mm3", abs(mesh - volume))
        if self.number("faces_without_mesh") != 0:
            self.add("faces without a mesh", f"{self.line('faces_without_mesh')} faces without a mesh", self.number("faces_without_mesh"))
        if self.number("mesh_crossings") != 0:
            self.add("mesh crossings", f"{self.line('mesh_crossings')} pairs of triangles cross", self.number("mesh_crossings"))
        if "mesh_bad_face" in self.said:
            self.add("mesh of a face", f"a mesh of {self.said['mesh_bad_face']}")
        for off in ("mesh_off_surface", "mesh_off_formula") if self.has_formula else ("mesh_off_surface",):
            if not self.number(off) <= 0.02:
                self.add(off.replace("_", " "), f"{off.replace('_', ' ')} {self.number(off):.4f} mm", self.number(off))


def numbers(text):
    """The numbers of a line; none when one of them is no number."""
    try:
        found = [float(x) for x in text.split()]
    except ValueError:
        return []
    return found if all(map(math.isfinite, found)) else []


def same_text(a, b):
    """Whether two lines are the same, numbers to 0.2 %."""
    p, q = a.replace("/", ",").split(","), b.replace("/", ",").split(",")
    try:
        return len(p) == len(q) and all(abs(float(x) - float(y)) < 2e-3 * max(1, abs(float(y))) for x, y in zip(p, q))
    except ValueError:
        return a == b


# ---- the whole

def load_expected(file):
    rows = [line.rstrip("\n").split("\t") for line in open(file)]
    return {(kind, name): Verdict(verdict, why, json.loads(faults)) for kind, name, verdict, why, faults in rows}


def accept(file, expected, verdicts):
    all_of_them = {**expected, **verdicts}
    with open(file, "w") as f:
        for (kind, name), v in sorted(all_of_them.items(), key=lambda row: (KINDS.index(row[0][0]), row[0][1])):
            if v.name != "right":
                f.write("\t".join((kind, name, v.name, v.why[:100].strip(), json.dumps(v.faults))) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--accept", action="store_true", help="write the verdicts into expected.tsv")
    parser.add_argument("--all-points", action="store_true", help="300 points near pairs of rings too, for three times as long")
    parser.add_argument("-v", action="store_true", help="print what the kernel said")
    parser.add_argument("-j", type=int, default=os.cpu_count() or 4, help="how many cases side by side")
    parser.add_argument("--expected", type=pathlib.Path, default=HERE / "expected.tsv", help="what the verdicts are held against")
    parser.add_argument("--probe", type=pathlib.Path, help="an occt-probe that is built already")
    parser.add_argument("only", nargs="*", help="kinds, or starts of names")
    o = parser.parse_args()
    if not o.probe:
        subprocess.run(["cargo", "build", "--release", "-q", "-p", "occt-probe"], cwd=HERE.parent, check=True)
    probe = o.probe or HERE.parent / "target" / "release" / "occt-probe"
    cases = [c for c in load_cases(o.all_points) if not o.only or c.kind in o.only or c.name.startswith(tuple(o.only))]
    if unknown := [w for w in o.only if not any(c.kind == w or c.name.startswith(w) for c in cases)]:
        parser.error(f"no case is called {', '.join(unknown)}")
    expected = load_expected(o.expected)
    was = lambda c: expected.get((c.kind, c.name), Verdict("right"))
    computing = lambda c: STILL_HANGS if was(c).name == "hang" and not o.accept else COMPUTING
    slow_first = sorted(cases, key=lambda c: -VERDICTS[was(c).name])  # what may hang
    start, runs, verdicts = time.time(), {}, {}
    with tempfile.TemporaryDirectory(prefix="kernel-bench-") as scratch:
        scratch = pathlib.Path(scratch)
        for f in (HERE / "fixtures").iterdir():
            if f.suffix == ".gz":
                (scratch / f.stem).write_bytes(gzip.decompress(f.read_bytes()))
            else:
                shutil.copy(f, scratch)
        with concurrent.futures.ThreadPoolExecutor(max(1, o.j)) as pool:
            for case, r in zip(slow_first, pool.map(lambda c: run(c, probe, scratch, computing(c)), slow_first)):
                runs[case.name], verdicts[case.kind, case.name] = r, judge(case, r)
    seconds = time.time() - start

    summary = collections.defaultdict(collections.Counter)
    changed = []
    for c in cases:
        now, before = verdicts[c.kind, c.name], was(c)
        summary[c.group][now.name] += 1
        for how, a, b in (("WORSE", now, before), ("better", before, now)):
            if a.is_worse_than(b):
                changed.append((how, f"{how} {c.kind} {c.name}: {before.name} -> {now.name} {now.why}"))
                break
        if o.v:
            print(f"\n{c.kind} {c.name}: {now.name} {now.why}\n  {runs[c.name].seconds:.2f} s  occt-probe {' '.join(repr(a) if ' ' in a else a for a in c.run)}")
            print("".join(f"  {k} {v}\n" for k, v in runs[c.name].said.items()), end="")
    print(f"{'':42}" + "".join(f"{v:>10}" for v in VERDICTS))
    for group, counts in summary.items():
        print(f"{group:42}" + "".join(f"{counts[v] or '':>10}" for v in VERDICTS))
    for _, text in sorted(changed, key=lambda c: c[0] == "WORSE"):
        print(text)
    worse = sum(how == "WORSE" for how, _ in changed)
    better = len(changed) - worse
    slowest = sorted(runs, key=lambda n: -runs[n].seconds)[:5]
    computing = sum(r.seconds for r in runs.values())
    print(f"{len(cases)} cases in {seconds:.0f} s ({computing:.0f} s of computing), {worse} worse than expected, {better} better")
    print("slowest:", ", ".join(f"{n} {runs[n].seconds:.1f} s" for n in slowest))
    if o.accept:
        accept(o.expected, expected, verdicts)
    elif better and not worse:
        print("bench/run.py --accept writes the better verdicts into expected.tsv")
    sys.exit(worse > 0 and not o.accept)


if __name__ == "__main__":
    main()
