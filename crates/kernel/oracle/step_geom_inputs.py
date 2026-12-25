#!/usr/bin/env python3
"""step_geom_inputs.py FOLDER SEED FILES: STEP files with points, curves and surfaces of every kind for step_to_geom, many
of them odd: axes that are parallel or have no length, radii that are negative, knots that are repeated or in the wrong
order, trims by points and by angles. Prints the names of the files.

The goldens are made with 1 4 (step_to_geom) and 2 400 (step_to_geom_many)."""
import pathlib, random, sys

folder, seed, files = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
rnd = random.Random(seed)


class File:
    def __init__(self):
        self.lines, self.ids = [], {}

    def add(self, kind, text):
        n = len(self.lines) + 1
        self.lines.append(f"#{n}={text};")
        for k in kind.split():
            self.ids.setdefault(k, []).append(n)
        return n

    def ref(self, kind, odd=0.0):
        if rnd.random() < odd:
            return "$"
        k = self.ids.get(kind)
        return f"#{rnd.choice(k)}" if k else "$"


def real(lo=-10.0, hi=10.0):
    x = rnd.choice([rnd.uniform(lo, hi), float(rnd.randint(int(lo), int(hi))), rnd.uniform(lo, hi)])
    return repr(x) if "e" not in repr(x) else repr(x).replace("e", "E") if "." in repr(x) else repr(x).replace("e", ".E")


def pos(hi=10.0, odd=0.05):
    if rnd.random() < odd:
        return rnd.choice(["0.", "-1.5", "1.E-08"])
    return real(1, hi) if rnd.random() < 0.8 else real(0, 1)


def tf():
    return rnd.choice([".T.", ".F."])


def lst(items):
    return "(" + ",".join(items) + ")"


def direction(three):
    d = rnd.choice(["axis", "any", "any", "near", "odd"])
    if d == "axis":
        c = [0.0] * 3
        c[rnd.randrange(3 if three else 2)] = rnd.choice([1.0, -1.0, 2.0])
    elif d == "near":
        c = [1.0, rnd.uniform(-1e-7, 1e-7), rnd.uniform(-1e-13, 1e-13)]
        rnd.shuffle(c)
    elif d == "odd" and rnd.random() < 0.3:
        c = rnd.choice([[0.0, 0.0, 0.0], [1e-200, 0.0, 0.0], [1e101, 1.0, 0.0], [1e-9, 2e-9, 0.0]])
    else:
        c = [rnd.uniform(-1, 1) for _ in range(3)]
    return lst([repr(x).upper() if "." in repr(x) or "e" not in repr(x) else repr(x).replace("e", ".E") for x in (c if three else c[:2])])


def knots(degree, poles, few=True):
    """Multiplicities and knots for so many poles; sometimes wrong, periodic, or one knot in several pieces. OCCT reads
    beyond the end of the knots of a surface that has fewer (`few`) than multiplicities."""
    kind = rnd.random()
    if kind < 0.15:  # periodic
        inner = poles
        m0 = rnd.randint(1, degree)
        mults, left = [m0], inner - m0
        while left > 0:
            m = min(left, rnd.randint(1, degree))
            mults.append(m)
            left -= m
        mults.append(m0)
    else:
        mults, left = [degree + 1], poles - degree - 1
        while left > 0:
            m = min(left, rnd.randint(1, degree))
            mults.append(m)
            left -= m
        mults.append(degree + 1)
    ks, k = [], rnd.choice([0.0, rnd.uniform(-5, 5)])
    for _ in mults:
        ks.append(k)
        k += rnd.choice([1.0, rnd.uniform(0.01, 3)])
    if rnd.random() < 0.25:  # a knot in pieces
        i = rnd.randrange(len(mults))
        if mults[i] > 1:
            a = rnd.randint(1, mults[i] - 1)
            mults[i : i + 1] = [a, mults[i] - a]
            ks.insert(i, ks[i])
    if rnd.random() < 0.08:  # more than there may be at an end
        mults[rnd.choice([0, -1])] += rnd.randint(1, 3)
    if rnd.random() < 0.04:
        rnd.shuffle(ks)
    if rnd.random() < 0.04:
        mults[rnd.randrange(len(mults))] = rnd.choice([0, -1, 7])
    if rnd.random() < 0.03 and len(mults) > 2:
        (ks if few else mults).pop()
    return lst(map(str, mults)), lst(repr(x).replace("e", "E") if "." in repr(x) else repr(x).replace("e", ".E") for x in ks)


def make():
    f = File()
    # Points in space and in the plane, some of them again in the same place.
    for three in (True, False):
        k = "p3" if three else "p2"
        for _ in range(14):
            n = 3 if three else 2
            c = lst(real() for _ in range(n))
            f.add(k, f"CARTESIAN_POINT('',{c})")
        for _ in range(6):
            f.add("d3" if three else "d2", f"DIRECTION('',{direction(three)})")
    f.add("p1", "CARTESIAN_POINT('',(1.))")
    for d in ("3", "2"):
        for _ in range(4):
            f.add("v" + d, f"VECTOR('',{f.ref('d' + d)},{rnd.choice(['1.', pos(), pos(), '0.', '1.E-08', '-2.'])})")
    for _ in range(3):
        f.add("a1", f"AXIS1_PLACEMENT('',{f.ref('p3')},{f.ref('d3', 0.2)})")
    for _ in range(6):
        f.add("a3", f"AXIS2_PLACEMENT_3D('',{f.ref('p3')},{f.ref('d3', 0.2)},{f.ref('d3', 0.3)})")
    for _ in range(4):
        f.add("a2", f"AXIS2_PLACEMENT_2D('',{f.ref('p2')},{f.ref('d2', 0.2)})")
    f.add("a3", f"AXIS2_PLACEMENT_3D('',{f.ref('p2')},$,$)")
    for _ in range(3):
        f.add("t3", f"CARTESIAN_TRANSFORMATION_OPERATOR_3D('','','',{f.ref('d3', 0.3)},{f.ref('d3', 0.3)},{f.ref('p3')},{rnd.choice(['$', '1.', '2.', '-1.', '0.', '0.5'])},{f.ref('d3', 0.3)})")
        f.add("t2", f"CARTESIAN_TRANSFORMATION_OPERATOR_2D('','','',{f.ref('d2', 0.3)},{f.ref('d2', 0.3)},{f.ref('p2')},$)")

    f.add("su", f"SU_PARAMETERS('',{lst(real(-3, 3) for _ in range(6))[1:-1]})")

    def curves(d, rounds):
        c, p, a = "c" + d, "p" + d, "a" + d
        dist = "real"
        for _ in range(rounds):
            f.add(c + " line" + d, f"LINE('',{f.ref(p)},{f.ref('v' + d)})")
            f.add(c + " conic" + d, f"CIRCLE('',{f.ref(a)},{pos()})")
            f.add(c + " conic" + d, f"ELLIPSE('',{f.ref(a)},{pos()},{pos()})")
            f.add(c + " conic" + d, f"HYPERBOLA('',{f.ref(a)},{pos()},{pos()})")
            f.add(c + " conic" + d, f"PARABOLA('',{f.ref(a)},{pos()})")
            f.add(c, f"POLYLINE('',{lst(f.ref(p) for _ in range(rnd.choice([1, 2, 3, 5])))})")
            for _ in range(4):
                deg = rnd.choice([1, 2, 3, 3, 5])
                n = deg + rnd.choice([1, 1, 2, 3, 5])
                m, k = knots(deg, n)
                pts = [f.ref(p) for _ in range(n)]
                closed = rnd.random() < 0.3
                if closed:
                    pts[-1] = pts[0]
                closed = ".T." if closed else rnd.choice([".F.", ".F.", ".U."])
                # OCCT reads beyond the end of the knots if a uniform curve with fewer poles is made periodic.
                around = closed if n >= 2 * deg else ".F."
                pts = lst(pts)
                w = lst(rnd.choice(["1.", pos(3, 0.01)]) for _ in range(n)) if rnd.random() < 0.5 else lst(["0.7"] * n)
                cx = lambda *parts: "(BOUNDED_CURVE()B_SPLINE_CURVE(" + f"{deg},{pts},.UNSPECIFIED.,{closed},.F.)" + "".join(sorted(parts)) + f"CURVE()GEOMETRIC_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_CURVE({w})REPRESENTATION_ITEM(''))"
                f.add(c, f"B_SPLINE_CURVE_WITH_KNOTS('',{deg},{pts},.UNSPECIFIED.,{closed},.F.,{m},{k},.UNSPECIFIED.)")
                f.add(c, cx(f"B_SPLINE_CURVE_WITH_KNOTS({m},{k},.UNSPECIFIED.)"))
                kind = rnd.choice(["BEZIER_CURVE", "UNIFORM_CURVE", "QUASI_UNIFORM_CURVE"])
                f.add(c, f"{kind}('',{deg},{pts},.UNSPECIFIED.,{around},.F.)")
                kind = rnd.choice(["UNIFORM_CURVE", "QUASI_UNIFORM_CURVE"])
                text = "(BOUNDED_CURVE()B_SPLINE_CURVE(" + f"{deg},{pts},.UNSPECIFIED.,{around},.F.)CURVE()GEOMETRIC_REPRESENTATION_ITEM()"
                text += f"QUASI_UNIFORM_CURVE()RATIONAL_B_SPLINE_CURVE({w})REPRESENTATION_ITEM(''))" if kind[0] == "Q" else f"RATIONAL_B_SPLINE_CURVE({w})REPRESENTATION_ITEM('')UNIFORM_CURVE())"
                f.add(c, text)
            for _ in range(8):
                basis = rnd.choice([c, "conic" + d, "conic" + d, "line" + d])
                trims = []
                kinds = rnd.choice(["p", "p", "x", "px", "xp"])
                span = 360 if basis[:2] == "co" and rnd.random() < 0.6 else 7
                for _ in range(2):
                    t = []
                    for k in kinds:
                        t.append(f"PARAMETER_VALUE({rnd.choice(['0.', real(0, span), real(-span, span)])})" if k == "p" else f.ref("p" + d))
                    trims.append(lst(t))
                master = rnd.choice([".PARAMETER.", ".CARTESIAN.", ".UNSPECIFIED."])
                f.add(c, f"TRIMMED_CURVE('',{f.ref(basis)},{trims[0]},{trims[1]},{tf()},{master})")
            f.add(c, f"CURVE_REPLICA('',{f.ref(c)},{f.ref('t' + d)})")
            f.add(c, f"CURVE_REPLICA('',{f.ref(c)},{f.ref('t' + rnd.choice('23'))})")

    curves("2", 1)
    curves("3", 1)
    for _ in range(2):
        f.add("c3", f"OFFSET_CURVE_3D('',{f.ref('c3')},{real(-2, 2)},.F.,{f.ref('d3')})")
        f.add("c3", f"SURFACE_CURVE('',{f.ref('c3')},(),.CURVE_3D.)")
    curves("3", 1)

    def surfaces():
        for _ in range(3):
            f.add("s", f"PLANE('',{f.ref('a3')})")
            f.add("s", f"CYLINDRICAL_SURFACE('',{f.ref('a3')},{pos()})")
            f.add("s", f"CONICAL_SURFACE('',{f.ref('a3')},{pos()},{rnd.choice([real(1, 89), real(0, 1), '0.', '90.', '-20.'])})")
            f.add("s", f"SPHERICAL_SURFACE('',{f.ref('a3')},{pos()})")
            f.add("s", f"TOROIDAL_SURFACE('',{f.ref('a3')},{rnd.choice([pos(), '-4.'])},{pos()})")
            f.add("s", f"DEGENERATE_TOROIDAL_SURFACE('',{f.ref('a3')},1.,{pos()},{tf()})")
            f.add("s", f"SURFACE_OF_LINEAR_EXTRUSION('',{f.ref('c3')},{f.ref('v3')})")
            f.add("s", f"SURFACE_OF_REVOLUTION('',{f.ref('c3')},{f.ref('a1')})")
        # A circle that is turned about its own diameter.
        p, x, z = f.ref("p3"), "(1.,0.,0.)", "(0.,0.,1.)"
        dx, dz = f.add("d3", f"DIRECTION('',{x})"), f.add("d3", f"DIRECTION('',{z})")
        a = f.add("a3", f"AXIS2_PLACEMENT_3D('',{p},#{dz},#{dx})")
        b = f.add("a1", f"AXIS1_PLACEMENT('',{p},#{dx})")
        for text in (f"CIRCLE('',#{a},{pos()})", f"ELLIPSE('',#{a},3.,2.)", f"ELLIPSE('',#{a},2.,3.)"):
            c = f.add("c3", text)
            f.add("s", f"SURFACE_OF_REVOLUTION('',#{c},#{b})")
        for _ in range(3):
            du, dv = rnd.choice([1, 2, 3]), rnd.choice([1, 2, 3])
            nu, nv = du + rnd.choice([1, 2, 4]), dv + rnd.choice([1, 2, 3])
            (mu, ku), (mv, kv) = knots(du, nu, False), knots(dv, nv, False)
            pts = lst(lst(f.ref("p3") for _ in range(nv)) for _ in range(nu))
            w = lst(lst(rnd.choice(["1.", pos(3, 0.004)]) for _ in range(nv)) for _ in range(nu))
            head = f"{du},{dv},{pts},.UNSPECIFIED.,{tf()},{tf()},.F."
            f.add("s", f"B_SPLINE_SURFACE_WITH_KNOTS('',{head},{mu},{mv},{ku},{kv},.UNSPECIFIED.)")
            f.add("s", f"(BOUNDED_SURFACE()B_SPLINE_SURFACE({head})B_SPLINE_SURFACE_WITH_KNOTS({mu},{mv},{ku},{kv},.UNSPECIFIED.)GEOMETRIC_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_SURFACE({w})REPRESENTATION_ITEM('')SURFACE())")
            f.add("s", f"{rnd.choice(['BEZIER_SURFACE', 'UNIFORM_SURFACE', 'QUASI_UNIFORM_SURFACE'])}('',{head})")
            q = f"QUASI_UNIFORM_SURFACE()RATIONAL_B_SPLINE_SURFACE({w})REPRESENTATION_ITEM('')SURFACE())"
            u = f"RATIONAL_B_SPLINE_SURFACE({w})REPRESENTATION_ITEM('')SURFACE()UNIFORM_SURFACE())"
            f.add("s", f"(BOUNDED_SURFACE()B_SPLINE_SURFACE({head})GEOMETRIC_REPRESENTATION_ITEM()" + rnd.choice([q, u]))
        for _ in range(8):
            u, v = (rnd.choice([(0, 6), (0, 1), (-10, 370)]) for _ in range(2))
            f.add("s", f"RECTANGULAR_TRIMMED_SURFACE('',{f.ref('s')},{real(*u)},{real(*u)},{real(*v)},{real(*v)},{tf()},{tf()})")
        for _ in range(4):
            f.add("s", f"OFFSET_SURFACE('',{f.ref('s')},{real(-2, 2)},.F.)")
        for _ in range(2):
            f.add("s", f"SURFACE_REPLICA('',{f.ref('s')},{f.ref('t3')})")

    surfaces()
    n = len(f.lines) + 1
    f.add("s", f"SURFACE_REPLICA('',#{n},{f.ref('t3')})")
    f.add("c3", f"CURVE_REPLICA('',#{n + 1},{f.ref('t3')})")
    return "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION((''),'2;1');\nFILE_NAME('','',(''),(''),'','','');\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n" + "\n".join(f.lines) + "\nENDSEC;\nEND-ISO-10303-21;\n"


pathlib.Path(folder).mkdir(parents=True, exist_ok=True)
for i in range(files):
    name = f"{folder}/{i:05}.stp"
    pathlib.Path(name).write_text(make())
    print(name)
