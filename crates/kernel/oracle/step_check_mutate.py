#!/usr/bin/env python3
"""step_check_mutate.py SEED OUT_FOLDER N FILE.stp ...: files like those, but odd or broken in what they say, not in how
they are written: other units, edges and faces turned round, references to something else, numbers and lists changed."""
import pathlib, random, re, sys

seed, out, n, files = int(sys.argv[1]), pathlib.Path(sys.argv[2]), int(sys.argv[3]), sys.argv[4:]
dice = random.Random(seed)
out.mkdir(parents=True, exist_ok=True)
NUMBER = re.compile(r"(?<![#\w.'])-?\d+\.\d*(?:E[-+]?\d+)?")
INTEGER = re.compile(r"(?<![#\w.'\-])\d+(?![\w.'])")


def parse(text):
    head, data = text.split("DATA;\n", 1)
    data, tail = data.split("ENDSEC;", 1)
    records = []
    for r in data.replace("\n", "").split(";"):
        m = re.match(r"\s*#(\d+)\s*=\s*(.*)$", r)
        if m:
            records.append([int(m[1]), m[2]])
    return head + "DATA;\n", records, "ENDSEC;" + tail


def kind(r):
    m = re.match(r"\s*(\w+)", r)
    return m[1] if m else "(" + ",".join(re.findall(r"([A-Z_0-9]+)\s*\(", r)[:3])


def one(rs, pattern):
    found = [r for r in rs if re.search(pattern, r[1])]
    return dice.choice(found) if found else None


def swap(pattern, by):
    def change(rs):
        r = one(rs, pattern)
        if r:
            places = list(re.finditer(pattern, r[1]))
            m = dice.choice(places)
            r[1] = r[1][:m.start()] + (by(m[0]) if callable(by) else by) + r[1][m.end():]
        return bool(r)
    return change


def number(rs):
    r = one(rs, NUMBER.pattern)
    if not r:
        return False
    m = dice.choice(list(NUMBER.finditer(r[1])))
    v = float(m[0])
    new = dice.choice([0., -v, v * 1000, v + 1e-3, v * (1 + 1e-6), v / 3, 1e300, 1e-300, -1., 1e-8, 2 * v, v + 6.283185307179586, 1e10])
    r[1] = r[1][:m.start()] + dice.choice([f"{new:.15E}", f"{new:.3f}", "1.E400"] if dice.random() < .1 else [f"{new:.15E}"]) + r[1][m.end():]
    return True


def reference(rs):
    r = one(rs, r"#\d+")
    m = dice.choice(list(re.finditer(r"#(\d+)", r[1])))
    of = {i: t for i, t in rs}
    old = of.get(int(m[1]), "")
    same = [i for i, t in rs if kind(t) == kind(old)]
    new = dice.choice(same if same and dice.random() < .7 else [i for i, _ in rs])
    r[1] = r[1][:m.start()] + dice.choice([f"#{new}"] * 6 + ["$", "*", "#999999", "''", "1."]) + r[1][m.end():]
    return True


def list_of(rs):
    r = one(rs, r"\([^()]*,[^()]*\)")
    if not r:
        return False
    m = dice.choice(list(re.finditer(r"\(([^()]*,[^()]*)\)", r[1])))
    parts = m[1].split(",")
    what = dice.randrange(5)
    if what == 0:
        parts.pop(dice.randrange(len(parts)))
    elif what == 1:
        parts.insert(dice.randrange(len(parts)), dice.choice(parts))
    elif what == 2:
        parts.reverse()
    elif what == 3:
        dice.shuffle(parts)
    else:
        parts = []
    r[1] = r[1][:m.start(1)] + ",".join(parts) + r[1][m.end(1):]
    return True


def drop(rs):
    rs.remove(dice.choice(rs))
    return True


def order(rs):
    """The same entities in another order, with other numbers."""
    new = list(range(1, len(rs) + 1)) if dice.random() < .5 else [dice.randrange(10**8) * 7 % 2**31 + 1 for _ in rs]
    dice.shuffle(new)
    of = dict(zip((i for i, _ in rs), new))
    for r in rs:
        r[0], r[1] = of[r[0]], re.sub(r"#(\d+)", lambda m: f"#{of.get(int(m[1]), 0)}", r[1])
    dice.shuffle(rs)
    return True


def turned_edges(rs):
    """Every edge runs the other way round in its record, and so do its uses: the same body."""
    turned = {i for i, t in rs if t.startswith("EDGE_CURVE") and dice.random() < .6}
    for r in rs:
        if r[0] in turned:
            r[1] = re.sub(r"\('([^']*)',(#\d+),(#\d+),(#\d+),\.(T|F)\.\)", lambda m: f"('{m[1]}',{m[3]},{m[2]},{m[4]},.{'F' if m[5] == 'T' else 'T'}.)", r[1])
        m = re.match(r"ORIENTED_EDGE\('([^']*)',\*,\*,#(\d+),\.(T|F)\.\)", r[1])
        if m and int(m[2]) in turned:
            r[1] = f"ORIENTED_EDGE('{m[1]}',*,*,#{m[2]},.{'F' if m[3] == 'T' else 'T'}.)"
    return bool(turned)


def begins_elsewhere(rs):
    """Each loop begins with another of its edges: the same body."""
    for r in rs:
        m = re.match(r"EDGE_LOOP\('([^']*)',\((.*)\)\)$", r[1])
        if m:
            parts = m[2].split(",")
            k = dice.randrange(len(parts))
            r[1] = f"EDGE_LOOP('{m[1]}',({','.join(parts[k:] + parts[:k])}))"
    return True


def without_pcurves(rs):
    """Edges know their curve in space only: the same body."""
    basis = {i: re.match(r"(?:SURFACE_CURVE|SEAM_CURVE)\('[^']*',(#\d+)", t)[1] for i, t in rs if re.match(r"S(URFACE|EAM)_CURVE\(", t)}
    for r in rs:
        if r[1].startswith("EDGE_CURVE"):
            r[1] = re.sub(r"#(\d+)", lambda m: basis.get(int(m[1]), m[0]), r[1])
    return bool(basis)


def units(rs):
    r = one(rs, r"SI_UNIT\(\.MILLI\.,\.METRE\.\)")
    if not r:
        return False
    r[1] = r[1].replace(".MILLI.", dice.choice(["$", ".CENTI.", ".MICRO.", ".KILO.", ".DECI.", "*"]))
    return True


def inches(rs):
    r = one(rs, r"SI_UNIT\(\.MILLI\.,\.METRE\.\)")
    if not r:
        return False
    k = max(i for i, _ in rs)
    rs.append([k + 1, "(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.))"])
    rs.append([k + 2, f"LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE({dice.choice(['25.4', '304.8', '1.', '0.'])}),#{k + 1})"])
    rs.append([k + 3, "DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.)"])
    r[1] = f"(CONVERSION_BASED_UNIT('INCH',#{k + 2}) LENGTH_UNIT() NAMED_UNIT(#{k + 3}))"
    return True


def degrees(rs):
    """Angles in degrees; those of cones are turned into them, so cones without curves on the surface stay the same."""
    r = one(rs, r"SI_UNIT\(\$,\.RADIAN\.\)")
    if not r:
        return False
    k = max(i for i, _ in rs)
    rs.append([k + 1, "(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.))"])
    rs.append([k + 2, f"PLANE_ANGLE_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(0.017453292519943295),#{k + 1})"])
    rs.append([k + 3, "DIMENSIONAL_EXPONENTS(0.,0.,0.,0.,0.,0.,0.)"])
    r[1] = f"(CONVERSION_BASED_UNIT('DEGREE',#{k + 2}) NAMED_UNIT(#{k + 3}) PLANE_ANGLE_UNIT())"
    for c in rs:
        c[1] = re.sub(r"(CONICAL_SURFACE\(.*,)([-\d.E+]+)\)$", lambda m: f"{m[1]}{float(m[2]) * 57.29577951308232:.15G}.)" if "." not in f"{float(m[2]) * 57.29577951308232:.15G}" else f"{m[1]}{float(m[2]) * 57.29577951308232:.15G})", c[1])
    return True


def rounded(rs):
    """Numbers with fewer digits, as other programs write them: gaps between edges, faces and vertices."""
    k = dice.choice([3, 4, 5, 6, 7])
    for r in rs:
        if r[1].startswith(("CARTESIAN_POINT", "DIRECTION")) or "SURFACE" in r[1][:24] or r[1].startswith(("CIRCLE", "ELLIPSE")):
            r[1] = NUMBER.sub(lambda m: f"{round(float(m[0]), k):.10f}", r[1])
    return True


def shaken(rs):
    """Every point a little elsewhere."""
    far = 10 ** dice.uniform(-6, -2.5)
    for r in rs:
        if r[1].startswith("CARTESIAN_POINT") and dice.random() < .8:
            r[1] = NUMBER.sub(lambda m: f"{float(m[0]) + dice.uniform(-far, far):.12E}", r[1])
    return True


def flags(pattern, share):
    def change(rs):
        for r in rs:
            if re.match(pattern, r[1]) and dice.random() < share:
                r[1] = re.sub(r"\.([TF])\.\)$", lambda m: ".F.)" if m[1] == "T" else ".T.)", r[1])
        return True
    return change


def coarse(rs):
    r = one(rs, r"UNCERTAINTY_MEASURE_WITH_UNIT")
    if r:
        r[1] = NUMBER.sub(lambda m: dice.choice(["1.E-3", "1.E-2", "1.E-5", "0.", "1.", "-1.E-7"]), r[1], count=1)
    return bool(r)


def shuffled_loops(rs):
    """The edges of a loop in any order."""
    for r in rs:
        m = re.match(r"EDGE_LOOP\('([^']*)',\((.*)\)\)$", r[1])
        if m and dice.random() < .5:
            parts = m[2].split(",")
            dice.shuffle(parts)
            r[1] = f"EDGE_LOOP('{m[1]}',({','.join(parts)}))"
    return True


SAME = [order, turned_edges, begins_elsewhere, without_pcurves, lambda rs: without_pcurves(rs) and degrees(rs)]
ODD = [number, number, number, reference, reference, reference, list_of, list_of, drop, units, inches, degrees, *SAME,
       swap(r"\.[TF]\.", lambda t: ".F." if t == ".T." else ".T."), swap(INTEGER.pattern, lambda t: str(dice.choice([0, 1, 2, 3, 25, 26, int(t[:9]) + 1, 10**9]))),
       swap(r"FACE_OUTER_BOUND", "FACE_BOUND"), swap(r"ADVANCED_FACE", "FACE_SURFACE"), swap(r"CLOSED_SHELL", "OPEN_SHELL"),
       swap(r"MANIFOLD_SOLID_BREP", "FACETED_BREP"), swap(r"ADVANCED_BREP_SHAPE_REPRESENTATION", "SHAPE_REPRESENTATION"),
       swap(r"^(LINE|CIRCLE|ELLIPSE|PLANE|CYLINDRICAL_SURFACE|SPHERICAL_SURFACE|CONICAL_SURFACE|TOROIDAL_SURFACE|HYPERBOLA|PARABOLA)\b",
            lambda t: dice.choice(["LINE", "CIRCLE", "ELLIPSE", "PLANE", "CYLINDRICAL_SURFACE", "SPHERICAL_SURFACE", "CONICAL_SURFACE", "TOROIDAL_SURFACE"])),
       swap(r"\.(UNSPECIFIED|PIECEWISE_BEZIER_KNOTS|CURVE_3D|PCURVE_S1)\.", lambda t: dice.choice([".PCURVE_S1.", ".UNIFORM_KNOTS.", ".QUASI_UNIFORM_KNOTS.", ".PIECEWISE_BEZIER_KNOTS.", ".NONSENSE."]))]

SLOPPY = [rounded, rounded, shaken, flags("ORIENTED_EDGE", .1), flags("ADVANCED_FACE", .3), flags("FACE_BOUND|FACE_OUTER_BOUND", .2), flags("EDGE_CURVE", .1),
          coarse, shuffled_loops, SAME[3], drop]
def one_flag(rs):
    """One face or one of its loops says the wrong side, with or without the curves on the surfaces."""
    if dice.random() < .5:
        without_pcurves(rs)
    r = one(rs, r"^(ADVANCED_FACE|FACE_BOUND|FACE_OUTER_BOUND)\b")
    return bool(r) and flags("", 1.)([r])


def far_number(rs):
    r = one(rs, NUMBER.pattern)
    m = dice.choice(list(NUMBER.finditer(r[1])))
    r[1] = r[1][:m.start()] + dice.choice(["1.E400", "-1.E400", "1.E308", "-1.E200", "1.E100", "1.E30", "1.E-320", "0."]) + r[1][m.end():]
    return True


FLAG, FAR = [one_flag], [far_number]
kinds = FLAG if "--flag" in files else FAR if "--far" in files else SAME if "--same" in files else SLOPPY if "--sloppy" in files else ODD
files = [f for f in files if not f.startswith("--")]
for i in range(n):
    file = dice.choice(files)
    head, rs, tail = parse(open(file, encoding="latin-1").read())
    if not rs:
        continue
    done = []
    for _ in range(1 if dice.random() < .6 else dice.randint(2, 3)):
        k = dice.randrange(len(kinds))
        if kinds[k](rs):
            done.append(k)
    name = out / f"{seed}_{i}"
    text = head + "".join(f"#{i} = {t};\n" for i, t in rs) + tail
    name.with_suffix(".stp").write_text(text, encoding="latin-1")
    print(name.with_suffix(".stp"), file, done, flush=True)
