#!/usr/bin/env python3
"""step_shape_inputs.py FOLDER SEED FILES [KIND ...]: whole STEP files for step_read with what OCCT does not write itself:
lengths in inches or metres, angles in degrees, bodies of planar polygons, voids, vertex loops, seams with and without
curves in the plane, wireframes, sets of curves and surfaces, faces of triangles, mapped items, trees of products, shape
aspects and relations between representations. Prints the names of the files.

A part of the files is damaged on purpose: turned edges, wrong flags, points that are off by a little."""
import math, pathlib, random, sys

folder, seed, files = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
rnd = random.Random(seed)


def maybe(p):
    return rnd.random() < p


def r(x):
    s = repr(float(x))
    if "e" in s:
        m, e = s.split("e")
        return (m if "." in m else m + ".") + "E" + e
    return s


def lst(items):
    return "(" + ",".join(str(i) for i in items) + ")"


def tf(b):
    return ".T." if b else ".F."


def add(a, b, k=1.0):
    return tuple(x + k * y for x, y in zip(a, b))


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def unit(a):
    n = math.sqrt(sum(x * x for x in a))
    return tuple(x / n for x in a)


class Frame:
    """A place in space: the bodies are described in their own axes and put here."""

    def __init__(self, scale=1.0):
        kind = rnd.choice(["none", "shift", "turn", "any"])
        self.o = (0.0, 0.0, 0.0) if kind == "none" else tuple(float(rnd.randint(-20, 20)) for _ in range(3))
        self.x, self.y = (1.0, 0.0, 0.0), (0.0, 1.0, 0.0)
        if kind == "turn":
            self.x, self.y = rnd.choice([((0.0, 1.0, 0.0), (0.0, 0.0, 1.0)), ((-1.0, 0.0, 0.0), (0.0, -1.0, 0.0)), ((0.0, 0.0, 1.0), (1.0, 0.0, 0.0))])
        elif kind == "any":
            self.x = unit(tuple(rnd.uniform(-1, 1) for _ in range(3)))
            z = unit(cross(self.x, tuple(rnd.uniform(-1, 1) for _ in range(3))))
            self.y = cross(z, self.x)
        self.z = cross(self.x, self.y)
        self.k = scale

    def d(self, v):
        return tuple(v[0] * a + v[1] * b + v[2] * c for a, b, c in zip(self.x, self.y, self.z))

    def p(self, v):
        return tuple(o + self.k * a for o, a in zip(self.o, self.d(v)))


class File:
    def __init__(self):
        self.lines = []
        self.odd = rnd.choice([0.0, 0.0, 0.05])
        self.pcurves = rnd.choice([0.0, 0.0, 1.0, 0.5])
        self.frame = Frame()
        self.context = None

    def e(self, text):
        self.lines.append(text)
        return f"#{len(self.lines)}"

    # ---- places

    def point(self, p):
        q = self.frame.p(p)
        if maybe(self.odd):
            q = add(q, tuple(rnd.uniform(-1, 1) for _ in range(3)), rnd.choice([1e-8, 1e-5, 1e-3, 0.1]))
        return self.e(f"CARTESIAN_POINT('',{lst(map(r, q))})")

    def dir(self, v):
        return self.e(f"DIRECTION('',{lst(map(r, self.frame.d(v)))})")

    def axis2(self, o, z=(0, 0, 1), x=(1, 0, 0)):
        return self.e(f"AXIS2_PLACEMENT_3D('',{self.point(o)},{self.dir(z)},{self.dir(x)})")

    def axis1(self, o, z):
        return self.e(f"AXIS1_PLACEMENT('',{self.point(o)},{self.dir(z)})")

    def point2(self, u, v):
        return self.e(f"CARTESIAN_POINT('',({r(u)},{r(v)}))")

    def dir2(self, u, v):
        return self.e(f"DIRECTION('',({r(u)},{r(v)}))")

    def operator(self):
        x, y, z = rnd.choice([((1, 0, 0), (0, 1, 0), (0, 0, 1)), ((0, 1, 0), (-1, 0, 0), (0, 0, 1)), ((1, 0, 0), (0, 1, 0), (0, 0, -1))])
        at = self.point((5, 6, 7))
        scale = rnd.choice(["$", "1.", "2.", "0.5"])
        return self.e(f"CARTESIAN_TRANSFORMATION_OPERATOR_3D('','','',{self.dir(x)},{self.dir(y)},{at},{scale},{self.dir(z)})")

    # ---- curves

    def line(self, a, b):
        v = tuple(y - x for x, y in zip(a, b))
        n = math.sqrt(sum(x * x for x in v)) or 1.0
        k = rnd.choice([1.0, 1.0, n * self.frame.k])
        return self.e(f"LINE('',{self.point(a)},{self.e(f'VECTOR({chr(39)*2},{self.dir(tuple(x / n for x in v))},{r(k)})')})")

    def circle(self, o, z, x, radius):
        return self.e(f"CIRCLE('',{self.axis2(o, z, x)},{r(radius * self.frame.k)})")

    def ellipse(self, o, z, x, a, b):
        return self.e(f"ELLIPSE('',{self.axis2(o, z, x)},{r(a * self.frame.k)},{r(b * self.frame.k)})")

    def spline(self, points, degree=3, rational=False):
        n = len(points)
        degree = min(degree, n - 1)
        inner = n - degree - 1
        mults, knots = [degree + 1] + [1] * inner + [degree + 1], [float(i) for i in range(inner + 2)]
        poles = lst(self.point(p) for p in points)
        if rational:
            w = [1.0] + [rnd.uniform(0.5, 2) for _ in range(n - 2)] + [1.0]
            return self.e(
                f"(BOUNDED_CURVE() B_SPLINE_CURVE({degree},{poles},.UNSPECIFIED.,.F.,.F.) "
                f"B_SPLINE_CURVE_WITH_KNOTS({lst(mults)},{lst(map(r, knots))},.UNSPECIFIED.) CURVE() "
                f"GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_CURVE({lst(map(r, w))}) REPRESENTATION_ITEM(''))"
            )
        return self.e(f"B_SPLINE_CURVE_WITH_KNOTS('',{degree},{poles},.UNSPECIFIED.,.F.,.F.,{lst(mults)},{lst(map(r, knots))},.UNSPECIFIED.)")

    def closed_spline(self, radius):
        """A spline of degree 2 that is closed, and the points at its knots, which are halfway between two poles."""
        n = 7
        poles = [(radius * math.cos(i * 2 * math.pi / n), radius * math.sin(i * 2 * math.pi / n), 0.0) for i in range(n)]
        middle = lambda i: tuple((a + b) / 2 for a, b in zip(poles[i % n], poles[(i + 1) % n]))
        ends = [middle(i) for i in range(n)]
        # From the middle between the last pole and the first one, round, and back.
        points = [ends[-1]] + poles + [ends[-1]]
        inner = len(points) - 3
        knots = [float(i) for i in range(inner + 2)]
        text = lst(self.point(p) for p in points)
        curve = self.e(f"B_SPLINE_CURVE_WITH_KNOTS('',2,{text},.UNSPECIFIED.,.T.,.F.,{lst([3] + [1] * inner + [3])},{lst(map(r, knots))},.UNSPECIFIED.)")
        return curve, [ends[-1]] + ends[:-1]

    def polyline(self, points):
        return self.e(f"POLYLINE('',{lst(self.point(p) for p in points)})")

    def trimmed(self, curve, a, b, sense=True, how="param", ends=None):
        """how: param, point or both."""
        t = [[f"PARAMETER_VALUE({r(x)})"] if how != "point" else [] for x in (a, b)]
        if how != "param" and ends:
            for x, p in zip(t, ends):
                x.insert(0, self.point(p))
        master = {"param": ".PARAMETER.", "point": ".CARTESIAN.", "both": rnd.choice([".CARTESIAN.", ".PARAMETER.", ".UNSPECIFIED."])}[how]
        return self.e(f"TRIMMED_CURVE('',{curve},{lst(t[0])},{lst(t[1])},{tf(sense)},{master})")

    def with_pcurves(self, curve, on):
        """on: [(surface, 2D curve)]; a surface curve, or a seam curve with twice the same surface."""
        if not on or not maybe(self.pcurves):
            return curve
        if maybe(self.odd):
            two = self.e("(GEOMETRIC_REPRESENTATION_CONTEXT(2) PARAMETRIC_REPRESENTATION_CONTEXT() REPRESENTATION_CONTEXT('',''))")
            return self.e(f"PCURVE('',{on[0][0]},{self.e(f'DEFINITIONAL_REPRESENTATION({chr(39) * 2},({on[0][1]}),{two})')})")
        return self.surface_curve(curve, on)

    def surface_curve(self, curve, on):
        two = self.e("(GEOMETRIC_REPRESENTATION_CONTEXT(2) PARAMETRIC_REPRESENTATION_CONTEXT() REPRESENTATION_CONTEXT('',''))")
        pcs = [self.e(f"PCURVE('',{s},{self.e(f'DEFINITIONAL_REPRESENTATION({chr(39)*2},({c}),{two})')})") for s, c in on]
        kind = "SEAM_CURVE" if len(on) == 2 and on[0][0] == on[1][0] else "SURFACE_CURVE"
        master = rnd.choice([".PCURVE_S1.", ".CURVE_3D.", ".CURVE_3D."])
        return self.e(f"{kind}('',{curve},{lst(pcs)},{master})")

    def line2(self, u, v, du, dv):
        n = math.hypot(du, dv)
        vec = self.e(f"VECTOR('',{self.dir2(du / n, dv / n)},{r(n)})")
        return self.e(f"LINE('',{self.point2(u, v)},{vec})")

    # ---- topology

    def vertex(self, p):
        return self.e(f"VERTEX_POINT('',{self.point(p)})")

    def edge(self, a, b, curve, sense=True):
        return self.e(f"EDGE_CURVE('',{a},{b},{curve},{tf(sense != maybe(self.odd))})")

    def oriented(self, edge, sense=True):
        return self.e(f"ORIENTED_EDGE('',*,*,{edge},{tf(sense != maybe(self.odd))})")

    def loop(self, edges):
        edges = list(edges)
        if maybe(self.odd * 2):
            rnd.shuffle(edges)
        return self.e(f"EDGE_LOOP('',{lst(edges)})")

    def bound(self, loop, outer=True, sense=True):
        kind = "FACE_OUTER_BOUND" if outer and maybe(0.7) else "FACE_BOUND"
        return self.e(f"{kind}('',{loop},{tf(sense != maybe(self.odd))})")

    def face(self, bounds, surface, sense=True):
        kind = "ADVANCED_FACE" if maybe(0.9) else "FACE_SURFACE"
        if maybe(0.03) and "PLANE(" in self.lines[int(surface[1:]) - 1]:
            surface = self.e(f"RECTANGULAR_TRIMMED_SURFACE('',{surface},-100.,100.,-100.,100.,.T.,.T.)")
        elif maybe(0.02):
            bounds = list(bounds) + [self.bound(self.e(f"VERTEX_LOOP('',{self.vertex((1, 1, 1))})"), False)]
        return self.e(f"{kind}('',{lst(bounds)},{surface},{tf(sense != maybe(self.odd))})")

    # ---- bodies: lists of faces

    def prism(self, base, height, o=(0.0, 0.0, 0.0)):
        """A straight prism over a polygon with edges and planes."""
        n = len(base)
        low = [add(o, (x, y, 0.0)) for x, y in base]
        high = [add(p, (0, 0, height)) for p in low]
        vl, vh = [self.vertex(p) for p in low], [self.vertex(p) for p in high]
        ring = lambda ps, vs: [self.edge(vs[i], vs[(i + 1) % n], self.line(ps[i], ps[(i + 1) % n])) for i in range(n)]
        el, eh = ring(low, vl), ring(high, vh)
        up = [self.edge(vl[i], vh[i], self.line(low[i], high[i])) for i in range(n)]
        faces = [
            self.face([self.bound(self.loop(self.oriented(e, False) for e in reversed(el)))], self.e(f"PLANE('',{self.axis2(low[0], (0, 0, -1))})")),
            self.face([self.bound(self.loop(self.oriented(e) for e in eh))], self.e(f"PLANE('',{self.axis2(high[0])})")),
        ]
        for i in range(n):
            j = (i + 1) % n
            t = unit(add(low[j], low[i], -1.0))
            flip = maybe(0.3)
            out = cross(t, (0, 0, 1))
            plane = self.e(f"PLANE('',{self.axis2(low[i], tuple(-x for x in out) if flip else out, t)})")
            edges = [(el[i], True), (up[j], True), (eh[i], False), (up[i], False)]
            faces.append(self.face([self.bound(self.loop(self.oriented(e, s) for e, s in edges))], plane, not flip))
        return faces

    def cylinder(self, radius, height, o=(0.0, 0.0, 0.0), halves=False, cone=0.0):
        """With a seam, or in two halves. cone: how much larger the radius is at the top."""
        top = add(o, (0, 0, height))
        rt = radius + cone
        if cone:
            angle = math.atan2(abs(cone), height)
            z = (0, 0, 1) if cone > 0 else (0, 0, -1)
            place = self.axis2(o, z)
            side = self.e(f"CONICAL_SURFACE('',{place},{r(radius * self.frame.k)},{r(angle / self.angle)})")
        else:
            side = self.e(f"CYLINDRICAL_SURFACE('',{self.axis2(o)},{r(radius * self.frame.k)})")
        caps = [self.e(f"PLANE('',{self.axis2(o, (0, 0, -1))})"), self.e(f"PLANE('',{self.axis2(top)})")]
        at = lambda c, rad, s: add(c, (s * rad, 0, 0))
        signs = [1, -1] if halves else [1]
        vl = [self.vertex(at(o, radius, s)) for s in signs]
        point = not halves and abs(rt) < 1e-12
        vh = [self.vertex(at(top, rt, s)) for s in signs]
        seams = []
        tau = 2 * math.pi / self.angle
        for i, s in enumerate(signs):
            c = self.line(at(o, radius, s), at(top, rt, s))
            if not halves and not cone:
                c = self.with_pcurves(c, [(side, self.line2(tau, 0, 0, 1)), (side, self.line2(0, 0, 0, 1))])
            seams.append(self.edge(vl[i], vh[i], c))
        circles = []
        for c, rad, vs in ((o, radius, vl), (top, rt, vh)):
            if point and c is top:
                circles.append(None)
                continue
            curve = self.circle(c, (0, 0, 1), (1, 0, 0), rad)
            circles.append([self.edge(vs[i], vs[(i + 1) % len(vs)], curve) for i in range(len(vs))])
        faces = []
        for i in range(len(signs)):
            j = (i + 1) % len(signs)
            loop = [self.oriented(circles[0][i]), self.oriented(seams[j])]
            if circles[1]:
                loop.append(self.oriented(circles[1][i], False))
            loop.append(self.oriented(seams[i], False))
            if cone >= 0:
                faces.append(self.face([self.bound(self.loop(loop))], side))
            else:
                faces.append(self.face([self.bound(self.loop(loop))], side, True))
        faces.append(self.face([self.bound(self.loop(self.oriented(e, False) for e in reversed(circles[0])))], caps[0]))
        if circles[1]:
            faces.append(self.face([self.bound(self.loop(self.oriented(e) for e in circles[1]))], caps[1]))
        return faces

    def ring_faces(self, radius, height, o=(0.0, 0.0, 0.0)):
        """A cylinder whose side has two circles as bounds and no seam, as other programs write it."""
        side = self.e(f"CYLINDRICAL_SURFACE('',{self.axis2(o)},{r(radius * self.frame.k)})")
        edges = []
        for z in (0.0, height):
            c = add(o, (0, 0, z))
            v = self.vertex(add(c, (radius, 0, 0)))
            edges.append(self.edge(v, v, self.circle(c, (0, 0, 1), (1, 0, 0), radius)))
        return [
            self.face([self.bound(self.loop([self.oriented(edges[0])])), self.bound(self.loop([self.oriented(edges[1], False)]), False)], side),
            self.face([self.bound(self.loop([self.oriented(edges[0], False)]))], self.e(f"PLANE('',{self.axis2(o, (0, 0, -1))})")),
            self.face([self.bound(self.loop([self.oriented(edges[1])]))], self.e(f"PLANE('',{self.axis2(add(o, (0, 0, height)))})")),
        ]

    def sphere(self, radius, o=(0.0, 0.0, 0.0), sense=True):
        surface = self.e(f"SPHERICAL_SURFACE('',{self.axis2(o)},{r(radius * self.frame.k)})")
        how = rnd.choice(["vertex", "vertex", "seam", "none", "halves"])
        if how == "vertex":
            loop = self.e(f"VERTEX_LOOP('',{self.vertex(add(o, (0, 0, rnd.choice([radius, -radius]))))})")
            return [self.face([self.bound(loop, sense=maybe(0.8))], surface, sense)]
        if how == "none":
            return [self.face([], surface, sense)]
        south, north = add(o, (0, 0, -radius)), add(o, (0, 0, radius))
        vs, vn = self.vertex(south), self.vertex(north)
        meridian = lambda s: self.edge(vs, vn, self.circle(o, (0, -s, 0), (0, 0, -1), radius))
        one = meridian(1)
        if how == "seam":
            return [self.face([self.bound(self.loop([self.oriented(one), self.oriented(one, False)]))], surface, sense)]
        two = meridian(-1)
        return [
            self.face([self.bound(self.loop([self.oriented(two), self.oriented(one, False)]))], surface, sense),
            self.face([self.bound(self.loop([self.oriented(one), self.oriented(two, False)]))], surface, sense),
        ]

    def torus(self, big, small, o=(0.0, 0.0, 0.0)):
        kind = "TOROIDAL_SURFACE" if maybe(0.8) else "DEGENERATE_TOROIDAL_SURFACE"
        if kind[0] == "D":
            big, small = min(big, small) * 0.5, max(big, small)
        tail = f",{tf(maybe(0.5))}" if kind[0] == "D" else ""
        surface = self.e(f"{kind}('',{self.axis2(o)},{r(big * self.frame.k)},{r(small * self.frame.k)}{tail})")
        if maybe(0.5):
            loop = self.e(f"VERTEX_LOOP('',{self.vertex(add(o, (big + small, 0, 0)))})")
            return [self.face([self.bound(loop)], surface)]
        v = self.vertex(add(o, (big + small, 0, 0)))
        around = self.edge(v, v, self.circle(o, (0, 0, 1), (1, 0, 0), big + small))
        across = self.edge(v, v, self.circle(add(o, (big, 0, 0)), (0, -1, 0), (1, 0, 0), small))
        loop = [self.oriented(around), self.oriented(across), self.oriented(around, False), self.oriented(across, False)]
        return [self.face([self.bound(self.loop(loop))], surface)]

    def cone_apex(self, radius, height, o=(0.0, 0.0, 0.0)):
        """A cone with its point: a vertex loop, or nothing at the point at all."""
        top = add(o, (0, 0, height))
        angle = math.atan2(radius, height)
        surface = self.e(f"CONICAL_SURFACE('',{self.axis2(o, (0, 0, -1))},{r(radius * self.frame.k)},{r(angle / self.angle)})")
        v = self.vertex(add(o, (radius, 0, 0)))
        round_ = self.edge(v, v, self.circle(o, (0, 0, 1), (1, 0, 0), radius))
        bounds = [self.bound(self.loop([self.oriented(round_)]))]
        if maybe(0.6):
            bounds.append(self.bound(self.e(f"VERTEX_LOOP('',{self.vertex(top)})"), False))
        return [
            self.face(bounds, surface),
            self.face([self.bound(self.loop([self.oriented(round_, False)]))], self.e(f"PLANE('',{self.axis2(o, (0, 0, -1))})")),
        ]

    def polygons(self, base, height, o=(0.0, 0.0, 0.0)):
        """A prism of poly loops."""
        n = len(base)
        low = [add(o, (x, y, 0.0)) for x, y in base]
        high = [add(p, (0, 0, height)) for p in low]
        pl, ph = [self.point(p) for p in low], [self.point(p) for p in high]
        own = maybe(0.3)
        say = lambda ps, at: lst(self.point(p) for p in at) if own else lst(ps)
        plane = lambda p, z: self.e(f"PLANE('',{self.axis2(p, z, unit(cross((0.3, 0.5, 0.8), z)))})")
        loop = lambda ps, at: self.bound(self.e(f"POLY_LOOP('',{say(ps, at)})"))
        faces = [
            self.face([loop(list(reversed(pl)), list(reversed(low)))], plane(low[0], (0, 0, -1))),
            self.face([loop(ph, high)], plane(high[0], (0, 0, 1))),
        ]
        for i in range(n):
            j = (i + 1) % n
            out = cross(unit(add(low[j], low[i], -1.0)), (0, 0, 1))
            faces.append(self.face([loop([pl[i], pl[j], ph[j], ph[i]], [low[i], low[j], high[j], high[i]])], plane(low[i], out)))
        return faces

    def patch(self, w, h, bump):
        """One face on a spline surface, with splines as edges."""
        nu, nv = 4, 4
        at = lambda i, j: (w * i / 3, h * j / 3, bump * math.sin(i) * math.cos(j))
        poles = [[at(i, j) for j in range(nv)] for i in range(nu)]
        rows = lst(lst(self.point(p) for p in row) for row in poles)
        surface = self.e(
            f"B_SPLINE_SURFACE_WITH_KNOTS('',3,3,{rows},.UNSPECIFIED.,.F.,.F.,.F.,(4,4),(4,4),(0.,1.),(0.,1.),.UNSPECIFIED.)"
        )
        v = [self.vertex(at(0, 0)), self.vertex(at(3, 0)), self.vertex(at(3, 3)), self.vertex(at(0, 3))]
        sides = [
            ([poles[i][0] for i in range(4)], (0, 0, 1, 0)),
            ([poles[3][j] for j in range(4)], (1, 0, 0, 1)),
            ([poles[3 - i][3] for i in range(4)], (1, 1, -1, 0)),
            ([poles[0][3 - j] for j in range(4)], (0, 1, 0, -1)),
        ]
        edges = [self.edge(v[i], v[(i + 1) % 4], self.with_pcurves(self.spline(ps), [(surface, self.line2(*c))])) for i, (ps, c) in enumerate(sides)]
        return [self.face([self.bound(self.loop(self.oriented(e) for e in edges))], surface)]

    def body(self, o=(0.0, 0.0, 0.0), size=None):
        s = size or rnd.uniform(2, 12)
        what = rnd.choice(["box", "prism", "cylinder", "halves", "cone", "apex", "ring", "sphere", "torus"])
        if what == "box":
            return self.prism([(0, 0), (s, 0), (s, s / 2), (0, s / 2)], s / 3, o)
        if what == "prism":
            return self.prism([(0, 0), (s, 0), (s, s), (s / 2, s / 3), (0, s)], s, o)
        if what in ("cylinder", "halves"):
            return self.cylinder(s / 2, s, o, what == "halves")
        if what == "cone":
            return self.cylinder(s / 2, s, o, maybe(0.5), rnd.choice([s / 4, -s / 4]))
        if what == "apex":
            return self.cone_apex(s / 2, s, o)
        if what == "ring":
            return self.ring_faces(s / 2, s, o)
        if what == "sphere":
            return self.sphere(s / 2, o)
        return self.torus(s, s / 4, o)

    def shell(self, faces, closed=True):
        return self.e(f"{'CLOSED' if closed != maybe(self.odd) else 'OPEN'}_SHELL('',{lst(faces)})")

    # ---- items of representations

    def solids(self):
        out = []
        for _ in range(rnd.choice([1, 1, 2])):
            if maybe(0.25):
                s = 12.0
                outer = self.shell(self.prism([(-s, -s), (s, -s), (s, s), (-s, s)], 2 * s, (0, 0, -s)))
                inner = self.shell(self.prism([(-2, -2), (2, -2), (2, 2), (-2, 2)], 4, (0, 0, -2)) if maybe(0.5) else self.sphere(3, sense=maybe(0.5)))
                void = self.e(f"ORIENTED_CLOSED_SHELL('',*,{inner},{tf(maybe(0.3))})")
                out.append(self.e(f"BREP_WITH_VOIDS('',{outer},({void}))"))
            else:
                out.append(self.e(f"MANIFOLD_SOLID_BREP('',{self.shell(self.body())})"))
        return "ADVANCED_BREP_SHAPE_REPRESENTATION", out

    def faceted(self):
        s = rnd.uniform(3, 9)
        base = rnd.choice([[(0, 0), (s, 0), (s, s), (0, s)], [(0, 0), (s, 0), (0, s)], [(0, 0), (s, 0), (s, s), (s / 2, s / 3), (0, s)]])
        outer = self.shell(self.polygons(base, s))
        # One with voids is left out: OCCT forgets them.
        body = self.e(f"{rnd.choice(['FACETED_BREP', 'MANIFOLD_SOLID_BREP'])}('',{outer})")
        return "FACETED_BREP_SHAPE_REPRESENTATION", [body]

    def surfaces(self):
        items = []
        for _ in range(rnd.choice([1, 2])):
            faces = self.patch(rnd.uniform(3, 9), rnd.uniform(3, 9), rnd.uniform(0, 3)) if maybe(0.3) else self.body()
            if maybe(0.5) and len(faces) > 1:
                faces.pop(rnd.randrange(len(faces)))
            what = rnd.choice(["shells", "shells", "sets", "faces"])
            if what == "shells":
                shells = [self.shell(faces, False)]
                if maybe(0.3):
                    shells = [self.e(f"ORIENTED_OPEN_SHELL('',*,{shells[0]},{tf(maybe(0.5))})")]
                if maybe(0.3):
                    shells.append(self.shell(self.body((30.0, 0, 0))))
                items.append(self.e(f"SHELL_BASED_SURFACE_MODEL('',{lst(shells)})"))
            elif what == "sets":
                k = rnd.randrange(len(faces) + 1)
                sets = [self.e(f"CONNECTED_FACE_SET('',{lst(fs)})") for fs in (faces[:k], faces[k:]) if fs]
                items.append(self.e(f"FACE_BASED_SURFACE_MODEL('',{lst(sets)})"))
            else:
                items += faces[:2]
        return rnd.choice(["MANIFOLD_SURFACE_SHAPE_REPRESENTATION", "SHAPE_REPRESENTATION"]), items

    def wires(self):
        sets = []
        for _ in range(rnd.choice([1, 2])):
            ps = [tuple(rnd.uniform(-9, 9) for _ in range(3)) for _ in range(rnd.randint(2, 5))]
            vs = [self.vertex(p) for p in ps]
            edges = [self.edge(vs[i], vs[i + 1], self.line(ps[i], ps[i + 1])) for i in range(len(ps) - 1)]
            if maybe(0.5):
                v = self.vertex((3, 0, 0))
                edges.append(self.edge(v, v, self.circle((0, 0, 0), (0, 0, 1), (1, 0, 0), 3)))
            if maybe(0.4):
                curve, at = self.closed_spline(4)
                i, j = rnd.randrange(len(at)), rnd.randrange(len(at))
                a = self.vertex(at[i])
                edges.append(self.edge(a, a if i == j and maybe(0.7) else self.vertex(at[j]), curve, maybe(0.8)))
            if maybe(0.3):
                at = [(0, 0, 0), (4, 0, 0), (4, 4, 0), (1, 5, 1)]
                i, j = rnd.randrange(4), rnd.randrange(4)
                a = self.vertex(at[i])
                edges.append(self.edge(a, a if i == j else self.vertex(at[j]), self.polyline(at + at[:1]), maybe(0.8)))
            if maybe(0.3):
                # A closed curve between two vertices at one place, or the wrong ones; an edge from a vertex to itself.
                curve = self.circle((0, 0, 0), (0, 0, 1), (1, 0, 0), 3)
                edges.append(self.edge(self.vertex((3, 0, 0)), self.vertex(rnd.choice([(3, 0, 0), (0, 3, 0), (3, 0, 1e-5)])), curve))
                if maybe(0.3):
                    edges.append(self.edge(vs[0], vs[0], self.line(ps[0], ps[1])))
            if maybe(0.3):
                edges.append(self.edge(vs[0], vs[-1], self.spline([ps[0], (1, 1, 1), (2, 5, 1), ps[-1]], rational=maybe(0.5)), maybe(0.7)))
            sets.append(self.e(f"CONNECTED_EDGE_SET('',{lst(edges)})"))
        return "EDGE_BASED_WIREFRAME_SHAPE_REPRESENTATION", [self.e(f"EDGE_BASED_WIREFRAME_MODEL('',{lst(sets)})")]

    def one_curve(self):
        what = rnd.choice(["line", "circle", "arc", "arc", "ellipse", "spline", "polyline", "composite", "composite"])
        s = rnd.uniform(1, 9)
        deg = 1.0 / self.angle
        if what == "line":
            how = rnd.choice(["param", "point", "both"])
            return self.trimmed(self.line((0, 0, 0), (s, 0, 0)), 0, s, True, how, [(0, 0, 0), (s, 0, 0)])
        if what == "circle":
            return self.circle((0, 0, 0), (0, 0, 1), (1, 0, 0), s)
        if what in ("arc", "ellipse"):
            a, b = rnd.uniform(0, 3), rnd.uniform(3, 6.2)
            k = 1.0 if what == "arc" else 0.5
            c = self.circle((0, 0, 0), (0, 0, 1), (1, 0, 0), s) if what == "arc" else self.ellipse((0, 0, 0), (0, 0, 1), (1, 0, 0), s, s / 2)
            at = lambda t: (s * math.cos(t), k * s * math.sin(t), 0)
            return self.trimmed(c, a * deg, b * deg, maybe(0.7), rnd.choice(["param", "point", "both"]), [at(a), at(b)])
        if what == "spline":
            return self.spline([tuple(rnd.uniform(-s, s) for _ in range(3)) for _ in range(rnd.randint(3, 7))], rational=maybe(0.4))
        if what == "polyline":
            return self.polyline([tuple(rnd.uniform(-s, s) for _ in range(3)) for _ in range(rnd.randint(2, 6))])
        return self.composite(s)

    def composite(self, s, plane=None):
        """A closed outline of lines and an arc."""
        deg = 1.0 / self.angle
        side = self.line((-s, 0, 0), (-s, -s, 0))
        parts = [
            self.trimmed(self.circle((0, 0, 0), (0, 0, 1), (1, 0, 0), s), 0, math.pi * deg, True, rnd.choice(["param", "both"]), [(s, 0, 0), (-s, 0, 0)]),
            self.polyline([(-s, 0, 0), (-s, -s, 0), (s, -s, 0)]) if maybe(0.5) else self.trimmed(side, 0, s, True, "point", [(-s, 0, 0), (-s, -s, 0)]),
            self.polyline([(s, 0, 0), (s, -s, 0)]),
        ]
        if "TRIMMED" in self.lines[int(parts[1][1:]) - 1]:
            parts.insert(2, self.polyline([(-s, -s, 0), (s, -s, 0)]))
        senses = [True] * (len(parts) - 1) + [False]
        if maybe(0.2):
            parts, senses = parts[:-1], senses[:-1]
        if maybe(0.1):
            parts[-1] = self.line((s, 0, 0), (s, -s, 0))
        if plane:
            # The side from the arc down, also in the plane itself; the two agree only without a frame.
            for i, c in enumerate(parts):
                flat = self.lines[int(c[1:]) - 1].startswith("POLYLINE")
                if flat and maybe(0.3):
                    on = [(plane, self.line2(0, 0, 0, -1))] + ([(self.e(f"PLANE('',{self.axis2((s, 0, 0), (1, 0, 0), (0, 0, 1))})"), self.line2(0, 0, 1, 0))] if maybe(0.4) else [])
                    if maybe(0.3):
                        two = self.e("(GEOMETRIC_REPRESENTATION_CONTEXT(2) PARAMETRIC_REPRESENTATION_CONTEXT() REPRESENTATION_CONTEXT('',''))")
                        rep = self.e(f"DEFINITIONAL_REPRESENTATION('',({self.e(f'TRIMMED_CURVE({chr(39) * 2},{on[0][1]},(PARAMETER_VALUE(0.)),(PARAMETER_VALUE({r(s)})),.T.,.PARAMETER.)')}),{two})")
                        parts[i] = self.e(f"PCURVE('',{on[0][0]},{rep})")
                    else:
                        parts[i] = self.surface_curve(c, on)
        segments = [
            self.e(f"COMPOSITE_CURVE_SEGMENT({rnd.choice(['.CONTINUOUS.', '.DISCONTINUOUS.'])},{tf(x != maybe(self.odd))},{c})")
            for c, x in zip(parts, senses)
        ]
        if maybe(0.15) and len(segments) > 2:
            inner = self.e(f"COMPOSITE_CURVE('',{lst(segments[1:])},.U.)")
            segments = [segments[0], self.e(f"COMPOSITE_CURVE_SEGMENT(.CONTINUOUS.,{tf(maybe(0.7))},{inner})")]
        if plane:
            kind = rnd.choice(["BOUNDARY_CURVE", "OUTER_BOUNDARY_CURVE", "COMPOSITE_CURVE_ON_SURFACE"])
            return self.e(f"{kind}('',{lst(segments)},.F.)")
        return self.e(f"COMPOSITE_CURVE('',{lst(segments)},.U.)")

    def one_surface(self):
        s = rnd.uniform(2, 8)
        deg = 1.0 / self.angle
        what = rnd.choice(["plane", "trimmed", "trimmed", "bounded", "bounded", "swept", "turned", "offset", "patches", "whole"])
        plane = self.e(f"PLANE('',{self.axis2((0, 0, 0))})")
        trim = lambda sf, u1, u2, v1, v2: self.e(f"RECTANGULAR_TRIMMED_SURFACE('',{sf},{r(u1)},{r(u2)},{r(v1)},{r(v2)},{tf(maybe(0.8))},{tf(maybe(0.8))})")
        if what == "plane":
            return plane
        if what == "bounded":
            return self.e(f"CURVE_BOUNDED_SURFACE('',{plane},({self.composite(s, plane)}),{tf(maybe(0.2))})")
        if what == "swept":
            arc = self.trimmed(self.circle((0, 0, 0), (0, 0, 1), (1, 0, 0), s), 0, 2 * deg)
            sweep = self.e(f"SURFACE_OF_LINEAR_EXTRUSION('',{arc},{self.e(f'VECTOR({chr(39)*2},{self.dir((0, 0, 1))},{r(s)})')})")
            return trim(sweep, 0, 2 * deg, 0, s) if maybe(0.7) else sweep
        if what == "turned":
            line = self.trimmed(self.line((s, 0, 0), (s, 0, s)), 0, s)
            turned = self.e(f"SURFACE_OF_REVOLUTION('',{line},{self.axis1((0, 0, 0), (0, 0, 1))})")
            return trim(turned, 0, 2 * deg, 0, s) if maybe(0.6) else turned
        cyl = self.e(f"CYLINDRICAL_SURFACE('',{self.axis2((0, 0, 0))},{r(s * self.frame.k)})")
        if what == "offset":
            off = self.e(f"OFFSET_SURFACE('',{rnd.choice([plane, cyl])},{r(rnd.uniform(-1, 1) * self.frame.k)},.F.)")
            return trim(off, 0, 1, 0, s)
        if what == "whole":
            return rnd.choice([
                lambda: self.e(f"SPHERICAL_SURFACE('',{self.axis2((0, 0, 0))},{r(s * self.frame.k)})"),
                lambda: self.e(f"TOROIDAL_SURFACE('',{self.axis2((0, 0, 0))},{r(2 * s * self.frame.k)},{r(s * self.frame.k)})"),
                lambda: cyl,
            ])()
        if what == "patches":
            sense = lambda: f"{rnd.choice(['.CONTINUOUS.', '.DISCONTINUOUS.'])},{rnd.choice(['.CONTINUOUS.', '.DISCONTINUOUS.'])},.T.,.T."
            row = lambda j: lst(self.e(f"SURFACE_PATCH({trim(plane, i * s, (i + 1) * s, j * s, (j + 1) * s)},{sense()})") for i in range(2))
            return self.e(f"RECTANGULAR_COMPOSITE_SURFACE('',{lst([row(0), row(1)])})")
        if maybe(0.5):
            return trim(plane, -s, s, 0, s)
        a = rnd.uniform(0, 3)
        return trim(cyl, a * deg, (a + rnd.uniform(1, 5)) * deg, -s, s)

    def sets(self):
        curves = maybe(0.4)
        items = []
        for _ in range(rnd.randint(1, 4)):
            what = "curve" if curves else rnd.choice(["curve", "surface", "surface", "point"])
            items.append(self.point((rnd.uniform(-5, 5), 1, 2)) if what == "point" else self.one_curve() if what == "curve" else self.one_surface())
        kind = "GEOMETRIC_CURVE_SET" if curves else "GEOMETRIC_SET"
        rep = "GEOMETRICALLY_BOUNDED_WIREFRAME_SHAPE_REPRESENTATION" if curves else "GEOMETRICALLY_BOUNDED_SURFACE_SHAPE_REPRESENTATION"
        return rnd.choice([rep, "SHAPE_REPRESENTATION"]), [self.e(f"{kind}('',{lst(items)})")] + ([rnd.choice(items)] if maybe(0.1) else [])

    def triangles(self):
        """A tent of triangles, alone or in shells and solids."""
        n, m = rnd.randint(2, 4), rnd.randint(2, 4)
        pts = [(2.0 * i, 2.0 * j, rnd.uniform(0, 1)) for j in range(m) for i in range(n)]
        list_ = self.e(f"COORDINATES_LIST('',{len(pts)},{lst(lst(map(r, self.frame.p(p))) for p in pts)})")
        named = maybe(0.4)
        index = list(range(1, len(pts) + 1))
        if named:
            rnd.shuffle(index)
        no = {p: k + 1 for k, p in enumerate(index)} if named else {p: p for p in index}
        at = lambda i, j: no[j * n + i + 1]
        normal = lambda: lst(map(r, unit((rnd.uniform(-0.2, 0.2), rnd.uniform(-0.2, 0.2), 1.0))))
        normals = rnd.choice(["()", lst([normal()]), lst(normal() for _ in pts)])
        size = str(len(index))
        pn = lst(index) if named else "()"
        strips = maybe(0.5)
        if strips:
            rows = [[at(i, j + k) for i in range(n) for k in (0, 1)] for j in range(m - 1)]
            fans = [[at(0, 0), at(1, 0), at(1, 1), at(0, 1)]] if maybe(0.3) else []
            body = f"{pn},{lst(lst(x) for x in rows)},{lst(lst(x) for x in fans)}"
        else:
            tris = [t for i in range(n - 1) for j in range(m - 1) for t in ((at(i, j), at(i + 1, j), at(i + 1, j + 1)), (at(i, j), at(i + 1, j + 1), at(i, j + 1)))]
            if maybe(0.1):
                tris.append((1, 1, 2))
            body = f"{pn},{lst(lst(t) for t in tris)}"
        what = rnd.choice(["face", "set", "shell", "solid"])
        head = "COMPLEX_TRIANGULATED" if strips else "TRIANGULATED"
        if what == "set":
            return "TESSELLATED_SHAPE_REPRESENTATION", [self.e(f"{head}_SURFACE_SET('',{list_},{size},{normals},{body})")]
        link = self.e(f"PLANE('',{self.axis2((0, 0, 0))})") if maybe(0.3) else "$"
        if maybe(0.3) and what != "face":
            link = self.body()[0]
        face = self.e(f"{head}_FACE('',{list_},{size},{normals},{link},{body})")
        if what == "face":
            return "TESSELLATED_SHAPE_REPRESENTATION", [face]
        if what == "shell":
            to = self.shell(self.body()) if maybe(0.3) else "$"
            return "TESSELLATED_SHAPE_REPRESENTATION", [self.e(f"TESSELLATED_SHELL('',({face}),{to})")]
        to = self.e(f"MANIFOLD_SOLID_BREP('',{self.shell(self.body())})") if maybe(0.3) else "$"
        return "TESSELLATED_SHAPE_REPRESENTATION", [self.e(f"TESSELLATED_SOLID('',({face}),{to})")]

    def cells(self):
        """Boxes in a row that share walls. The walls are the same faces, or stand alone, or everything is written twice and only
        the names tell that it is the same, as I-DEAS does it."""
        n = rnd.randint(2, 3)
        how = rnd.choice(["shared", "walls", "walls", "names", "names"])
        size = (rnd.uniform(3, 6), rnd.uniform(3, 6), rnd.uniform(3, 6))
        known = {}

        def same(key, make):
            if how == "names":
                return make(key)
            if key not in known:
                known[key] = make("")
            return known[key]

        at = lambda c: tuple(a * b for a, b in zip(c, size))
        vertex = lambda c: same(f"V{c}", lambda name: self.e(f"VERTEX_POINT('{name}',{self.point(at(c))})"))

        def edge(a, b):
            up = a < b
            a, b = min(a, b), max(a, b)
            made = same(f"E{a}{b}", lambda name: self.e(f"EDGE_CURVE('{name}',{vertex(a)},{vertex(b)},{self.line(at(a), at(b))},.T.)"))
            return self.oriented(made, up)

        def wall(corners):
            def make(name):
                ps = [at(c) for c in corners]
                x = unit(add(ps[1], ps[0], -1.0))
                z = unit(cross(x, add(ps[3], ps[0], -1.0)))
                loop = self.loop(edge(corners[i], corners[(i + 1) % 4]) for i in range(4))
                return self.e(f"ADVANCED_FACE('{name}',({self.bound(loop)}),{self.e(f'PLANE({chr(39) * 2},{self.axis2(ps[0], z, x)})')},.T.)")

            return same("F" + str(sorted(corners)), make)

        side = lambda x: [(x, 0, 0), (x, 1, 0), (x, 1, 1), (x, 0, 1)]
        shells, solids = [], []
        for i in range(n):
            tube = [
                [(i, 0, 0), (i, 0, 1), (i + 1, 0, 1), (i + 1, 0, 0)][::-1], [(i, 1, 0), (i + 1, 1, 0), (i + 1, 1, 1), (i, 1, 1)][::-1],
                [(i, 0, 0), (i, 1, 0), (i + 1, 1, 0), (i + 1, 0, 0)], [(i, 0, 1), (i + 1, 0, 1), (i + 1, 1, 1), (i, 1, 1)],
            ]
            faces = [wall(c) for c in tube]
            inner = [x for x in (i, i + 1) if 0 < x < n]
            for x in (i, i + 1):
                if x not in inner or how == "shared":
                    faces.append(wall(side(x)))
            shells.append(self.e(f"{'CLOSED_SHELL' if how == 'shared' else 'OPEN_SHELL'}('',{lst(faces)})"))
        if how != "shared":
            shells += [self.e(f"OPEN_SHELL('',({wall(side(x))}))") for x in range(1, n)]
        if maybe(0.3):
            shells.append(self.shell(self.body((60.0, 0, 0))))
        if how == "shared" and maybe(0.5):
            solids = [self.e(f"MANIFOLD_SOLID_BREP('',{x})") for x in shells]
        elif maybe(0.5):
            solids = [self.e(f"SHELL_BASED_SURFACE_MODEL('',{lst(shells)})")]
        else:
            solids = [self.e(f"SHELL_BASED_SURFACE_MODEL('',({x}))") for x in shells]
        return rnd.choice(["NON_MANIFOLD_SURFACE_SHAPE_REPRESENTATION", "NON_MANIFOLD_SURFACE_SHAPE_REPRESENTATION", "MANIFOLD_SURFACE_SHAPE_REPRESENTATION"]), solids

    def linked(self):
        """A body with triangles for two of its faces, which name the faces."""
        s = rnd.uniform(3, 9)
        faces = self.prism([(0, 0), (s, 0), (s, s), (0, s)], s)
        shell = self.shell(faces)
        body = self.e(f"MANIFOLD_SOLID_BREP('',{shell})")
        meshes = []
        for face, z, order in ((faces[0], 0.0, "(1,3,2),(1,4,3)"), (faces[1], s, "(1,2,3),(1,3,4)")):
            points = lst(lst(map(r, self.frame.p(p))) for p in [(0, 0, z), (s, 0, z), (s, s, z), (0, s, z)])
            list_ = self.e(f"COORDINATES_LIST('',4,{points})")
            meshes.append(self.e(f"TRIANGULATED_FACE('',{list_},4,(),{face},(),({order}))"))
        what = rnd.choice(["solid", "shell", "faces"])
        if what == "solid":
            meshes = [self.e(f"TESSELLATED_SOLID('',{lst(meshes)},{body})")]
        elif what == "shell":
            meshes = [self.e(f"TESSELLATED_SHELL('',{lst(meshes)},{shell})")]
        items = [body] + meshes
        if maybe(0.3):
            items.reverse()
        if maybe(0.3):
            return "TESSELLATED_SHAPE_REPRESENTATION", meshes
        return rnd.choice(["ADVANCED_BREP_SHAPE_REPRESENTATION", "SHAPE_REPRESENTATION"]), items

    def mapped(self):
        inner_kind, inner = rnd.choice([self.solids, self.faceted, self.surfaces, self.sets])()
        origin = self.axis2((0, 0, 0))
        rep = self.e(f"{inner_kind}('',{lst([origin] + inner)},{self.context})")
        map_ = self.e(f"REPRESENTATION_MAP({origin},{rep})")
        items = []
        for _ in range(rnd.randint(1, 3)):
            if maybe(0.3):
                target = self.operator()
            else:
                target = self.axis2((rnd.uniform(-30, 30), rnd.uniform(-30, 30), 0), *rnd.choice([((0, 0, 1), (1, 0, 0)), ((0, 1, 0), (0, 0, 1)), ((0, 0, -1), (0, 1, 0))]))
            items.append(self.e(f"MAPPED_ITEM('',{map_},{target})"))
        return "SHAPE_REPRESENTATION", items

    # ---- units

    def length_unit(self, kind):
        dims = self.e("DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.)")
        if kind in ("inch", "foot"):
            mm = self.e("(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.))")
            m = self.e(f"LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE({'25.4' if kind == 'inch' else '304.8'}),{mm})")
            return self.e(f"(CONVERSION_BASED_UNIT('{kind.upper()}',{m}) LENGTH_UNIT() NAMED_UNIT({dims}))")
        prefix = {"mm": ".MILLI.", "cm": ".CENTI.", "m": "$", "km": ".KILO."}[kind]
        return self.e(f"(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT({prefix},.METRE.))")

    def units(self):
        """A context; self.angle is what one unit of angle is in radians."""
        kind = rnd.choice(["mm", "mm", "mm", "inch", "m", "cm", "foot"])
        unit = {"mm": 1.0, "inch": 25.4, "m": 1000.0, "cm": 10.0, "foot": 304.8}[kind]
        self.frame.k *= {"m": 0.01, "foot": 0.05}.get(kind, 1.0)
        rad = self.e("(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.))")
        self.angle, angle = 1.0, rad
        if maybe(0.4):
            dims = self.e("DIMENSIONAL_EXPONENTS(0.,0.,0.,0.,0.,0.,0.)")
            m = self.e(f"PLANE_ANGLE_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(0.0174532925199433),{rad})")
            angle = self.e(f"(CONVERSION_BASED_UNIT('DEGREE',{m}) NAMED_UNIT({dims}) PLANE_ANGLE_UNIT())")
            self.angle = 0.0174532925199433
        length = self.length_unit(kind)
        solid = self.e("(NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT())")
        parts = ["GEOMETRIC_REPRESENTATION_CONTEXT(3)"]
        if maybe(0.85):
            many = rnd.choice([1, 1, 1, 2])
            un = [
                self.e(f"UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE({r(rnd.choice([1e-7, 1e-5, 1e-3, 1e-2, 0.5]) / unit)}),{length},'{rnd.choice(['distance_accuracy_value', 'CONFUSED CURVE UNCERTAINTY', ''])}','')")
                for _ in range(many)
            ]
            parts.append(f"GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT({lst(un)})")
        if maybe(0.95):
            us = [length, angle, solid]
            rnd.shuffle(us)
            if maybe(0.1):
                us.pop()
            parts.append(f"GLOBAL_UNIT_ASSIGNED_CONTEXT({lst(us)})")
        parts.append("REPRESENTATION_CONTEXT('','')")
        self.context = self.e("(" + " ".join(parts) + ")")

    # ---- products

    def product(self, name):
        app = self.e("APPLICATION_CONTEXT('mechanical design')")
        self.e(f"APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,{app})")
        context = self.e(f"PRODUCT_CONTEXT('',{app},'mechanical')")
        p = self.e(f"PRODUCT('{name}','{name}','',({context}))")
        formation = self.e(f"PRODUCT_DEFINITION_FORMATION('','',{p})")
        design = self.e(f"PRODUCT_DEFINITION_CONTEXT('part definition',{app},'design')")
        definition = self.e(f"PRODUCT_DEFINITION('design','',{formation},{design})")
        return definition

    def shape_of(self, definition, rep):
        shape = self.e(f"PRODUCT_DEFINITION_SHAPE('','',{definition})")
        self.e(f"SHAPE_DEFINITION_REPRESENTATION({shape},{rep})")
        return shape

    def content(self, kinds):
        what = {
            "solids": self.solids, "faceted": self.faceted, "surfaces": self.surfaces, "wires": self.wires, "sets": self.sets,
            "triangles": self.triangles, "mapped": self.mapped, "cells": self.cells, "linked": self.linked,
        }
        return what[rnd.choice(kinds)]()

    def rep(self, kinds, extra=()):
        kind, items = self.content(kinds)
        items = list(extra) + items
        if maybe(0.1):
            _, more = self.content(kinds)
            items += more
        return self.e(f"{kind if maybe(0.9) else 'SHAPE_REPRESENTATION'}('',{lst(items)},{self.context})")

    def relation(self, a, b, kind="SHAPE_REPRESENTATION_RELATIONSHIP"):
        return self.e(f"{kind}('','',{a},{b})")

    def single(self, kinds):
        """One product; its shape may be behind a relation."""
        definition = self.product("part")
        place = self.axis2((0, 0, 0))
        rep = self.rep(kinds, [place] if maybe(0.5) else [])
        if maybe(0.4):
            plain = self.e(f"SHAPE_REPRESENTATION('',({place}),{self.context})")
            a, b = (plain, rep) if maybe(0.6) else (rep, plain)
            kind = rnd.choice(["SHAPE_REPRESENTATION_RELATIONSHIP"] * 4 + ["MECHANICAL_DESIGN_AND_DRAUGHTING_RELATIONSHIP"])
            if maybe(0.3):
                self.with_transformation(a, b)
            else:
                self.relation(a, b, kind)
            rep = plain
        self.shape_of(definition, rep)

    def aspects(self, kinds):
        """A shape aspect with a representation of its own that shows a part of the body."""
        definition = self.product("part")
        kind, items = self.solids()
        rep = self.e(f"{kind}('',{lst(items)},{self.context})")
        shape = self.shape_of(definition, rep)
        aspect = self.e(rnd.choice([f"SHAPE_ASPECT('','',{shape},.T.)"] * 3 + [f"DATUM('','',{shape},.F.,'A')", f"DATUM_FEATURE('','',{shape},.T.)"]))
        if maybe(0.2):
            self.e(f"FLATNESS_TOLERANCE('','',$,{aspect})")
        prop = self.e(f"PROPERTY_DEFINITION('','',{aspect})")
        other = rnd.choice([rep, None]) or self.rep(kinds)
        self.e(f"SHAPE_DEFINITION_REPRESENTATION({prop},{other})")
        if maybe(0.4):
            self.relation(rep, other)

    def constructive(self, kinds):
        definition = self.product("part")
        rep = self.rep(kinds)
        items = [self.axis2((1, 2, 3)), self.point((4, 5, 6))] + ([self.e(f"PLANE('',{self.axis2((1, 0, 0))})")] if maybe(0.5) else [])
        cgr = self.e(f"CONSTRUCTIVE_GEOMETRY_REPRESENTATION('extra',{lst(items)},{self.context})")
        self.e(f"CONSTRUCTIVE_GEOMETRY_REPRESENTATION_RELATIONSHIP('','',{rep},{cgr})")
        self.shape_of(definition, rep)

    def with_transformation(self, a, b, places=None):
        if maybe(0.8) or places:
            p, q = places or (self.axis2((0, 0, 0)), self.axis2((rnd.randint(-9, 9), 5, 1), (0, 1, 0), (0, 0, 1)))
            trsf = self.e(f"ITEM_DEFINED_TRANSFORMATION('','',{p},{q})")
        else:
            trsf = self.operator()
        return self.e(f"(REPRESENTATION_RELATIONSHIP('','',{a},{b}) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION({trsf}) SHAPE_REPRESENTATION_RELATIONSHIP())")

    def assembly(self, kinds):
        """A tree of products: parts with their own units, used more than once, some on the assembly's own shape."""
        parts = []
        for i in range(rnd.randint(1, 3)):
            definition = self.product(f"part{i}")
            if i and maybe(0.3):
                self.units()
            place = self.axis2((0, 0, 0))
            rep = self.rep(kinds, [place])
            if maybe(0.3):
                plain = self.e(f"SHAPE_REPRESENTATION('',({place}),{self.context})")
                self.relation(*rnd.sample([plain, rep], 2))
                rep = plain
            self.shape_of(definition, rep)
            parts.append((definition, rep, place))
        for level in range(rnd.randint(1, 2)):
            top = self.product(f"assembly{level}")
            uses = [rnd.choice(parts) for _ in range(rnd.randint(1, 3))]
            places = [self.axis2((rnd.randint(-40, 40), rnd.randint(-40, 40), 0), *rnd.choice([((0, 0, 1), (1, 0, 0)), ((0, 1, 0), (0, 0, 1))])) for _ in uses]
            own = self.solids()[1] if maybe(0.15) else []
            origin = self.axis2((0, 0, 0))
            rep = self.e(f"SHAPE_REPRESENTATION('',{lst([origin] + places + own)},{self.context})")
            self.shape_of(top, rep)
            for k, ((part, part_rep, part_place), place) in enumerate(zip(uses, places)):
                nauo = self.e(f"NEXT_ASSEMBLY_USAGE_OCCURRENCE('{k}','','',{top},{part},$)")
                shape = self.e(f"PRODUCT_DEFINITION_SHAPE('','',{nauo})")
                if maybe(0.05):
                    continue
                turned = maybe(0.2)
                a, b = (rep, part_rep) if turned else (part_rep, rep)
                p, q = (place, part_place) if turned != maybe(0.1) else (part_place, place)
                link = self.with_transformation(a, b, (p, q)) if maybe(0.95) else self.relation(a, b)
                self.e(f"CONTEXT_DEPENDENT_SHAPE_REPRESENTATION({link},{shape})")
            parts.append((top, rep, origin))

    def loose(self, kinds):
        """No product at all."""
        self.rep(kinds)

    def text(self, preprocessor):
        name = f"FILE_NAME('x','2026-01-01T00:00:00',(''),(''),'{preprocessor}','{preprocessor}','');"
        return "\n".join(
            ["ISO-10303-21;", "HEADER;", "FILE_DESCRIPTION((''),'2;1');", name, "FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));", "ENDSEC;", "DATA;"]
            + [f"#{n}={t};" for n, t in enumerate(self.lines, 1)]
            + ["ENDSEC;", "END-ISO-10303-21;", ""]
        )


KINDS = ["solids", "faceted", "surfaces", "wires", "sets", "triangles", "mapped", "cells", "linked"]
wanted = sys.argv[4:] or KINDS
for n in range(files):
    f = File()
    f.units()
    how = rnd.choice(["single"] * 5 + ["loose", "assembly", "assembly", "aspects", "constructive"])
    getattr(f, how)(wanted)
    ideas = maybe(0.6 if any("NON_MANIFOLD" in x for x in f.lines) else 0.05)
    path = pathlib.Path(folder) / f"{seed}_{n:04}.stp"
    path.write_text(f.text("SDRC I-DEAS STEP" if ideas else "none"))
    print(path)
