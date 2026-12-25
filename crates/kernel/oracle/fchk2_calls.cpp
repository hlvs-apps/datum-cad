// More calls of BRepFilletAPI_MakeFillet and MakeChamfer, written like those of fchk_calls.cpp, on bodies of machine parts:
// blocks put together on a grid, with bores, bosses and slanted cuts; parts of a turned body; pyramids; prisms that lean and
// have hollow corners; plates with rounded outlines; crossed pipes; letters on a rod; nuts; bodies between balls and rings;
// steps of a hundredth of a millimetre and edges that are nearly flat; thin housings; springs.
//
// The volume that an answer must have comes from the edges themselves: along a straight edge between two planes, and along
// an arc between surfaces round its axis, a round or a chamfer has one section everywhere. What it takes away is the area of
// that times the way that its centre goes, which ends at the planes at both ends of the edge.
//
// Arguments: as for fchk_calls; the kind of the body is its number modulo KINDS.
#define main fchk_calls_main
#include "fchk_calls.cpp"
#undef main

#include <BRepClass_FaceClassifier.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>

static const int KINDS = 15;

// --------------------------------------------------------------------------------------------------- what an edge loses

/// A face at an edge: the direction from the edge into the face, at right angles to the edge, and the normal to the outside.
struct Flank {
  TopoDS_Face f;
  gp_Vec in, n;
};

/// An edge with one section all along.
struct Piece {
  int e = 0;
  bool round = false;  // an arc, or a whole circle
  gp_Pnt a, b;         // where it starts and ends
  gp_Vec t;            // its direction at the start
  gp_Ax1 axis;
  double radius = 0, angle = 0, length = 0;
  Flank flank[2];      // at the start
  double open = 0;     // the angle between the flanks
  bool convex = true;
  gp_Vec radial;       // from the axis to the start
  gp_Pnt at(double x) const {
    if (!round) return a.Translated(t * (length * x));
    return a.Rotated(axis, angle * x);
  }
  gp_Vec turned(const gp_Vec &v, double x) const { return round ? v.Rotated(axis, angle * x) : v; }
};

static double angleOf(const gp_Vec &a, const gp_Vec &b) { return std::atan2(a.Crossed(b).Magnitude(), a.Dot(b)); }

/// The normal to the outside at a point of a face near its edge.
static bool outside(const TopoDS_Face &f, const TopoDS_Edge &e, double u, gp_Vec &n) {
  double a, b;
  occ::handle<Geom2d_Curve> pc = BRep_Tool::CurveOnSurface(e, f, a, b);
  if (pc.IsNull()) return false;
  gp_Pnt2d q = pc->Value(u);
  gp_Pnt p;
  gp_Vec du, dv;
  BRepAdaptor_Surface(f).D1(q.X(), q.Y(), p, du, dv);
  n = du.Crossed(dv);
  if (n.Magnitude() < 1e-12 * du.Magnitude() * dv.Magnitude() || n.Magnitude() == 0) return false;
  n.Normalize();
  if (f.Orientation() == TopAbs_REVERSED) n.Reverse();
  return true;
}

/// Is the face a plane, or a surface round this axis whose lines away from the edge are straight?
static bool straightAcross(const TopoDS_Face &f, const Piece &p) {
  BRepAdaptor_Surface g(f);
  if (!p.round) return g.GetType() == GeomAbs_Plane;
  gp_Ax1 a;
  switch (g.GetType()) {
    case GeomAbs_Plane: return g.Plane().Axis().Direction().IsParallel(p.axis.Direction(), 1e-9);
    case GeomAbs_Cylinder: a = g.Cylinder().Axis(); break;
    case GeomAbs_Cone: a = g.Cone().Axis(); break;
    default: return false;
  }
  return a.Direction().IsParallel(p.axis.Direction(), 1e-9) && gp_Lin(a).Distance(p.axis.Location()) < 1e-7;
}

static bool pieceOf(const TopoDS_Shape &s, const IMap &es, const NCollection_IndexedDataMap<TopoDS_Shape, List, TopTools_ShapeMapHasher> &of, int i, Piece &p) {
  const TopoDS_Edge e = TopoDS::Edge(es(i).Oriented(TopAbs_FORWARD));
  const List &l = of.FindFromKey(es(i));
  if (BRep_Tool::Degenerated(e) || l.Extent() != 2 || l.First().IsSame(l.Last())) return false;
  BRepAdaptor_Curve c(e);
  p.e = i;
  double u0 = c.FirstParameter(), u1 = c.LastParameter();
  if (c.GetType() == GeomAbs_Line) p.length = u1 - u0;
  else if (c.GetType() == GeomAbs_Circle) {
    p.round = true, p.axis = c.Circle().Axis(), p.radius = c.Circle().Radius(), p.angle = u1 - u0, p.length = p.radius * p.angle;
  } else return false;
  gp_Vec t;
  c.D1(u0, p.a, t);
  p.b = c.Value(u1), p.t = t.Normalized();
  if (p.round) p.radial = gp_Vec(c.Circle().Location(), p.a).Normalized();
  int k = 0;
  for (const TopoDS_Shape &x : l) {
    Flank &w = p.flank[k++];
    w.f = TopoDS::Face(x);
    if (!straightAcross(w.f, p)) return false;
    // The face lies to the left of its edge, seen from outside.
    int found = 0;
    for (TopExp_Explorer y(w.f, TopAbs_EDGE); y.More(); y.Next())
      if (y.Current().IsSame(e)) {
        if (++found > 1 || !outside(w.f, TopoDS::Edge(y.Current()), u0, w.n)) return false;
        gp_Vec along = y.Current().Orientation() == TopAbs_REVERSED ? -p.t : p.t;
        w.in = w.n.Crossed(along).Normalized();
      }
    if (!found) return false;
  }
  p.open = angleOf(p.flank[0].in, p.flank[1].in);
  p.convex = p.flank[0].in.Dot(p.flank[1].n) < 0;
  // OCCT takes no edge that is nearly flat.
  return p.open > 0.02 && p.open < M_PI - 0.15;
}

/// The section of a round or a chamfer: how far it reaches in both flanks, its area, and its centre.
struct Section {
  double reach[2], area;
  gp_Vec centre;
};
static Section sectionOf(const Piece &p, bool chamfer, double a, double b) {
  Section s;
  const gp_Vec &u = p.flank[0].in, &v = p.flank[1].in;
  if (chamfer) {
    s.reach[0] = a, s.reach[1] = b;
    s.area = a * b * std::sin(p.open) / 2;
    s.centre = (u * a + v * b) / 3;
    return s;
  }
  const double h = p.open / 2, t = a / std::tan(h), far = a / std::sin(h), w = M_PI - p.open;
  s.reach[0] = s.reach[1] = t;
  const double kite = a * t, slice = a * a * w / 2;
  s.area = kite - slice;
  const double x = (kite * (t * std::cos(h) + far) / 3 - slice * (far - 4 * a * std::sin(w / 2) / (3 * w))) / s.area;
  s.centre = (u + v).Normalized() * x;
  return s;
}

/// Edges in a row without a corner between them, with a plane at each end or closed, and what a size changes there.
struct Row {
  std::vector<Piece> p;
  std::vector<gp_Pnt> path;  // points along it
  double most = 0;           // the largest size that surely fits, for a round or a chamfer with the same distances
};

struct Bench {
  const TopoDS_Shape &s;
  IMap es, fs, vs;
  NCollection_IndexedDataMap<TopoDS_Shape, List, TopTools_ShapeMapHasher> of, at;
  explicit Bench(const TopoDS_Shape &s) : s(s) {
    TopExp::MapShapes(s, TopAbs_EDGE, es), TopExp::MapShapes(s, TopAbs_FACE, fs), TopExp::MapShapes(s, TopAbs_VERTEX, vs);
    TopExp::MapShapesAndUniqueAncestors(s, TopAbs_EDGE, TopAbs_FACE, of);
    TopExp::MapShapesAndUniqueAncestors(s, TopAbs_VERTEX, TopAbs_EDGE, at);
  }
  bool smooth(int e) const {
    const List &l = of.FindFromKey(es(e));
    if (l.Extent() != 2) return true;
    gp_Vec a, b;
    double f, t;
    BRep_Tool::Range(TopoDS::Edge(es(e)), f, t);
    for (double x : {0.1, 0.5, 0.9}) {
      if (!outside(TopoDS::Face(l.First()), TopoDS::Edge(es(e)), f + (t - f) * x, a) || !outside(TopoDS::Face(l.Last()), TopoDS::Edge(es(e)), f + (t - f) * x, b)) return true;
      if (angleOf(a, b) > 0.02) return false;
    }
    return true;
  }
  TopAbs_State where(const TopoDS_Face &f, const gp_Pnt &p) const { return BRepClass_FaceClassifier(f, p, 1e-6).State(); }
  bool in(const TopoDS_Face &f, const gp_Pnt &p) const { return where(f, p) == TopAbs_IN; }
  /// The third face at an end of a row: a plane, and it is the only other one there.
  bool cap(const Piece &p, bool end, TopoDS_Face &f) const {
    TopoDS_Vertex a, b;
    TopExp::Vertices(TopoDS::Edge(es(p.e).Oriented(TopAbs_FORWARD)), a, b);
    const TopoDS_Vertex v = end ? b : a;
    const List &l = at.FindFromKey(v);
    if (l.Extent() != 3) return false;
    int others = 0;
    for (int i = 1; i <= fs.Extent(); ++i) {
      bool here = false;
      for (TopExp_Explorer x(fs(i), TopAbs_VERTEX); x.More() && !here; x.Next()) here = x.Current().IsSame(v);
      if (!here || fs(i).IsSame(p.flank[0].f) || fs(i).IsSame(p.flank[1].f)) continue;
      ++others, f = TopoDS::Face(fs(i));
    }
    return others == 1 && BRepAdaptor_Surface(f).GetType() == GeomAbs_Plane;
  }
  /// What a size takes away or adds along a row; 0 where that is not sure to fit.
  double change(const Row &r, bool chamfer, double a, double b) const {
    double all = 0;
    const Piece &first = r.p.front(), &last = r.p.back();
    const bool closed = first.a.Distance(last.b) < 1e-6;
    for (size_t i = 0; i < r.p.size(); ++i) {
      const Piece &p = r.p[i];
      const Section s = sectionOf(p, chamfer, a, b);
      double from = 0, to = 1;
      // Where the line at `off` from the edge meets the plane of a cap, as a part of the length.
      auto meets = [&](const TopoDS_Face &f, const gp_Vec &off, bool end) {
        gp_Pln q = BRepAdaptor_Surface(f).Plane();
        gp_Vec n(q.Axis().Direction());
        const double along = n.Dot(p.t);
        if (std::abs(along) < 0.25) return end ? -1e9 : 1e9;
        return gp_Vec(p.a.Translated(off), q.Location()).Dot(n) / along / p.length;
      };
      if (p.round) {
        const double out = s.centre.Dot(p.radial);
        for (int k = 0; k < 2; ++k)
          if (p.radius + p.flank[k].in.Dot(p.radial) * s.reach[k] * 1.05 < 0.02 * p.radius) return 0;
        if (p.radius + out < 0) return 0;
        if (!closed && (i == 0 || i + 1 == r.p.size())) {
          // An arc may only end at a plane that holds its axis.
          for (bool end : {false, true}) {
            if (end ? i + 1 < r.p.size() : i > 0) continue;
            TopoDS_Face f;
            if (!cap(p, end, f)) return 0;
            gp_Pln q = BRepAdaptor_Surface(f).Plane();
            if (q.Distance(p.axis.Location()) > 1e-6 || std::abs(q.Axis().Direction().Dot(p.axis.Direction())) > 1e-8) return 0;
          }
        }
        all += (p.convex ? 1 : -1) * s.area * p.angle * (p.radius + out);
      } else {
        for (bool end : {false, true}) {
          if (closed || (end ? i + 1 < r.p.size() : i > 0)) continue;
          TopoDS_Face f;
          if (!cap(p, end, f)) return 0;
          (end ? to : from) = meets(f, s.centre, end);
          // The end of the section lies in the cap, or beside it, as a whole.
          int inside = 0, nb = 0;
          for (double x : {0.02, 0.35, 0.7, 1.05})
            for (double y : {0.02, 0.35, 0.7, 1.05}) {
              if (x + y > 1.2) continue;
              gp_Vec off = p.flank[0].in * (s.reach[0] * x) + p.flank[1].in * (s.reach[1] * y);
              ++nb, inside += in(f, p.a.Translated(off + p.t * (p.length * meets(f, off, end))));
            }
          if (inside != 0 && inside != nb) return 0;
          for (int k = 0; k < 2; ++k) {
            const double x = meets(f, p.flank[k].in * (s.reach[k] * 1.05), end);
            if (std::abs(x - (end ? 1 : 0)) > 0.45) return 0;
            // The border between the flank and the cap goes on as far as the section reaches.
            if (where(f, p.a.Translated(p.flank[k].in * (s.reach[k] * 1.05) + p.t * (p.length * x))) != TopAbs_ON) return 0;
          }
        }
        if (to - from < 0.1) return 0;
        all += (p.convex ? 1 : -1) * s.area * p.length * (to - from);
      }
      // The strips on both faces have to be free.
      for (int k = 0; k < 2; ++k)
        for (int q = 0; q <= 24; ++q) {
          const double x = q / 24.;
          for (double w : {0.15, 0.4, 0.7, 1.0, 1.06}) {
            const gp_Vec off = p.turned(p.flank[k].in, p.round ? x : 0) * (s.reach[k] * w);
            double y = x;
            if (!p.round) {
              double lo = 0, hi = 1;
              TopoDS_Face f;
              if (!closed && i == 0 && cap(p, false, f)) lo = meets(f, off, false);
              if (!closed && i + 1 == r.p.size() && cap(p, true, f)) hi = meets(f, off, true);
              y = lo + (hi - lo) * (0.004 + 0.992 * x);
            } else y = 0.004 + 0.992 * x;
            if (!in(p.flank[k].f, p.at(y).Translated(off))) return 0;
          }
        }
    }
    return all;
  }
  /// All the rows of the body whose sections are the same all along.
  std::vector<Row> rows() const {
    std::vector<Row> r;
    std::vector<bool> used(es.Extent() + 1, false);
    auto next = [&](const Piece &p, bool end, Piece &q) {  // 1: a smooth one follows, 0: nothing, -1: what this cannot tell
      TopoDS_Vertex a, b;
      const TopoDS_Edge e = TopoDS::Edge(es(p.e).Oriented(TopAbs_FORWARD));
      TopExp::Vertices(e, a, b);
      const TopoDS_Vertex v = end ? b : a;
      if (a.IsSame(b)) return 0;
      gp_Vec t = p.turned(p.t, end ? 1 : 0);
      int found = 0;
      for (const TopoDS_Shape &x : at.FindFromKey(v)) {
        if (x.IsSame(e) || BRep_Tool::Degenerated(TopoDS::Edge(x))) continue;
        BRepAdaptor_Curve c(TopoDS::Edge(x));
        double m = c.FirstParameter(), w = c.LastParameter();
        const double u = c.Value(m).Distance(BRep_Tool::Pnt(v)) < c.Value(w).Distance(BRep_Tool::Pnt(v)) ? m : w;
        gp_Pnt o;
        gp_Vec d;
        c.D1(u, o, d);
        if (d.Magnitude() < 1e-12) return -1;
        if (std::sin(angleOf(d, t)) > 0.05 || smooth(es.FindIndex(x))) continue;
        if (std::sin(angleOf(d, t)) > 1e-6) return -1;
        if (!pieceOf(s, es, of, es.FindIndex(x), q)) return -1;
        const bool forward = (q.a.Distance(BRep_Tool::Pnt(v)) < 1e-6) == end;
        if (!forward) {  // turn it round
          Piece z = q;
          z.a = q.b, z.b = q.a, z.t = q.turned(q.t, 1) * -1;
          if (q.round) z.axis.Reverse(), z.radial = q.radial.Rotated(q.axis, q.angle);
          for (Flank &k : z.flank) k.in = q.turned(k.in, 1), k.n = q.turned(k.n, 1);
          q = z;
        }
        ++found;
      }
      return found > 1 ? -1 : found;
    };
    for (int i = 1; i <= es.Extent(); ++i) {
      Row w;
      Piece p;
      if (used[i] || !pieceOf(s, es, of, i, p) || smooth(i)) continue;
      used[i] = true;
      w.p = {p};
      bool good = true;
      for (bool end : {true, false})
        for (int guard = 0; guard < 200; ++guard) {
          Piece q;
          int k = next(end ? w.p.back() : w.p.front(), end, q);
          if (k < 0) good = false;
          if (k <= 0) break;
          bool again = false;
          for (const Piece &o : w.p) again = again || o.e == q.e;
          if (again) break;
          used[q.e] = true;
          // The same sides, the same angle.
          const Piece &o = end ? w.p.back() : w.p.front();
          const gp_Vec mine = end ? o.turned(o.flank[0].in, 1) : o.flank[0].in, his = end ? q.flank[0].in : q.turned(q.flank[0].in, 1);
          if (angleOf(mine, his) > 0.05) std::swap(q.flank[0], q.flank[1]);
          const gp_Vec other = end ? q.flank[0].in : q.turned(q.flank[0].in, 1);
          if (angleOf(mine, other) > 1e-6 || std::abs(q.open - o.open) > 1e-6 || q.convex != o.convex) good = false;
          w.p.insert(end ? w.p.end() : w.p.begin(), q);
        }
      if (!good) continue;
      for (const Piece &o : w.p)
        for (int q = 0; q <= 40; ++q) w.path.push_back(o.at(q / 40.));
      for (double x : {8., 6., 4., 3., 2.5, 2., 1.5, 1.2, 1., 0.8, 0.6, 0.5, 0.4, 0.3, 0.2, 0.1, 0.05}) {
        const double t = std::tan(w.p[0].open / 2);
        if (change(w, false, x * std::min(1., t), 0) != 0 && change(w, true, x, x) != 0) {
          w.most = x;
          break;
        }
      }
      if (w.most > 0) r.push_back(w);
    }
    return r;
  }
};

// --------------------------------------------------------------------------------------------------------------- bodies

/// A prism over a polygon with hollow corners. Its upright edges are rounded, and its rims with a smaller radius.
struct Tower {
  std::vector<gp_XY> p;
  double h = 0;
};

static TopoDS_Shape oneOf(const TopoDS_Shape &s) {
  ShapeUpgrade_UnifySameDomain u(s, true, true, false);
  u.Build();
  return u.Shape();
}

/// Blocks on a grid, with bores and bosses. Many faces are level with each other.
static TopoDS_Shape blocks(Pick &k, bool slanted) {
  auto g = [&](int a, int b) { return 4. * k.n(a, b); };
  TopoDS_Shape s = box(0, 0, 0, g(4, 9), g(4, 8), g(1, 4));
  for (int i = 0, n = k.n(1, 5); i < n; ++i) {
    TopoDS_Shape t;
    if (k.one(3)) t = rod(g(1, 7), g(1, 6), g(-1, 3), k.half(1, 4), g(1, 5), k.one(2) ? 0 : k.u(0, 6));
    else if (k.one(5)) t = cyl(-20, g(1, 5), g(1, 4), k.half(1, 4), 90, gp_Dir(1, 0, 0));
    else t = box(g(-1, 6), g(-1, 5), g(0, 4), g(1, 4), g(1, 5), g(1, 3));
    TopoDS_Shape r = k.one(2) ? fused(s, t) : cut(s, t);
    if (!r.IsNull() && TopExp_Explorer(r, TopAbs_FACE).More()) s = r;
  }
  if (slanted)
    for (int i = 0, n = k.n(1, 3); i < n; ++i) {
      gp_Trsf t;
      t.SetTransformation(gp_Ax3(gp_Pnt(k.u(8, 24), k.u(8, 20), k.u(4, 14)), gp_Dir(k.u(-1, 1), k.u(-1, 1), k.u(-0.2, 1))), gp_Ax3());
      TopoDS_Shape r = cut(s, BRepBuilderAPI_Transform(box(-300, -300, 0, 600, 600, 300), t, true).Shape());
      if (!r.IsNull() && TopExp_Explorer(r, TopAbs_FACE).More()) s = r;
    }
  return k.one(3) ? s : oneOf(s);
}

static TopoDS_Shape machined(Pick &k) {  // a plate with a rounded outline, pockets, bores, bosses and a stepped edge
  const double a = k.half(14, 26), b = k.half(12, 20), h = k.half(4, 10), r = k.half(2, 8);
  TopoDS_Shape s = k.one(4) ? box(-a, -b, 0, 2 * a, 2 * b, h) : rounded(0, 0, 0, a, b, r, h);
  if (k.one(2)) {
    const double q = k.half(1, 4);
    s = cut(s, rounded(0, 0, h / 2, a - q, b - q, k.one(2) ? std::max(0.5, r - q) : k.half(1, 3), h));
  }
  for (int i = 0, n = k.n(1, 4); i < n; ++i) {
    const double x = (i % 2 ? 1 : -1) * a * k.u(0.2, 0.7), y = (i / 2 ? 1 : -1) * b * k.u(0.2, 0.7), q = k.half(1, 4) * 0.7;
    switch (k.n(0, 4)) {
      case 0: s = cut(s, rod(x, y, -1, q, 40, k.u(0, 6))); break;
      case 1: s = fused(s, rod(x, y, 0.5, q, h + k.half(1, 6), k.u(0, 6))); break;
      case 2: s = cut(cut(s, rod(x, y, -1, q, 40, k.u(0, 6))), BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(x, y, h - 2), gp_Dir(0, 0, 1)), q, q + 3, 3).Shape()); break;
      case 3: s = fused(s, rounded(x, y, h / 2, 3, 2.5, k.half(1, 2), h)); break;
      default: s = cut(s, rounded(x, y, h / 3, 3.5, 2.5, 2, h));
    }
  }
  if (k.one(3)) s = cut(s, box(-a - 1, -b - 1, h - 1.5, 2 * a + 2, k.half(2, 6), 30));
  return s;
}

static TopoDS_Shape star(Pick &k, Tower &w) {
  const int n = k.n(4, 10);
  const double turn = k.u(0, 1);
  for (;;) {
    w.p.clear();
    for (int i = 0; i < n; ++i) {
      const double a = turn + 2 * M_PI * (i + k.u(-0.15, 0.15)) / n, d = k.u(7, 22);
      w.p.push_back(gp_XY(d * std::cos(a), d * std::sin(a)));
    }
    bool good = true;
    for (int i = 0; i < n; ++i) {
      gp_XY a = w.p[(i + n - 1) % n] - w.p[i], b = w.p[(i + 1) % n] - w.p[i];
      const double q = std::acos(a.Dot(b) / a.Modulus() / b.Modulus());
      good = good && q > 0.5 && q < 2.9 && b.Modulus() > 5;
    }
    if (good) break;
  }
  w.h = k.half(4, 14);
  BRepBuilderAPI_MakePolygon m;
  for (const gp_XY &q : w.p) m.Add(gp_Pnt(q.X(), q.Y(), 0));
  m.Close();
  return up(flat(m.Wire()), w.h);
}

static TopoDS_Shape turnedPart(Pick &k) {
  Turned t = turned(k);
  BRepBuilderAPI_MakePolygon w;
  const double away = k.one(2) ? 0 : k.half(2, 5);  // a hole along the axis
  for (const gp_XY &q : t.p) w.Add(gp_Pnt(q.X() + away, 0, q.Y()));
  w.Close();
  return BRepPrimAPI_MakeRevol(flat(w.Wire()), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), k.one(4) ? 2 * M_PI : k.one(4) ? M_PI : k.u(0.4, 6)).Shape();
}

static TopoDS_Shape crossed(Pick &k) {
  const double r = k.half(4, 8), q = k.one(4) ? r : k.half(2, 7) * 0.9;
  TopoDS_Shape s = cyl(0, 0, -20, r, 40);
  const double off = k.one(2) ? 0 : k.u(-2, 2), lean = k.one(2) ? 0 : k.u(-0.6, 0.6);
  TopoDS_Shape t = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(k.one(2) ? 0 : -25, off, 0), gp_Dir(1, 0, lean), gp_Dir(0, std::cos(k.u(0, 6)), 1)), q, 25).Shape();
  s = k.one(2) ? fused(s, t) : cut(s, t);
  if (k.one(2)) s = cut(s, box(-20, -1.5, 8, 40, 3, 20));     // a slot across the end
  if (k.one(2)) s = cut(s, rounded(0, 0, -30, 2, 2, 1, 60));  // a hole with flat sides
  if (k.one(2)) s = cut(s, cyl(0, 0, -30, 1.5, 60));
  return s;
}

static TopoDS_Shape lettered(Pick &k) {
  const double r = k.half(12, 25);
  TopoDS_Shape s = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, -20), gp_Dir(0, 0, 1), gp_Dir(std::cos(k.u(0, 6)), std::sin(k.u(0, 6)), 0)), r, 40).Shape();
  TopoDS_Shape l = letter(k.n(0, 4), 0, 0, 0, 30, k.half(1, 3));
  gp_Trsf t;
  const bool deep = k.one(2);
  t.SetTransformation(gp_Ax3(gp_Pnt(deep ? r - 1.5 : r / 2, 0, 0), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0)), gp_Ax3());
  l = BRepBuilderAPI_Transform(l, t, true).Shape();
  if (deep) return cut(s, l);
  return fused(s, BRepAlgoAPI_Common(l, cyl(0, 0, -20, r + 1.5, 40)).Shape());
}

static TopoDS_Shape nut(Pick &k) {
  const double w = k.half(6, 12), h = k.half(4, 9);
  const int n = k.one(3) ? 4 : 6;
  BRepBuilderAPI_MakePolygon p;
  for (int i = 0; i < n; ++i) p.Add(gp_Pnt(w * std::cos(2 * M_PI * i / n), w * std::sin(2 * M_PI * i / n), 0));
  p.Close();
  TopoDS_Shape s = up(flat(p.Wire()), h);
  const double slope = k.u(0.4, 1.2);
  TopoDS_Shape c = BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(0, 0, -1), gp_Dir(0, 0, 1), gp_Dir(1, k.u(0, 1), 0)), w * 0.92 + (h + 1) / slope, w * 0.92, h + 1).Shape();
  s = BRepAlgoAPI_Common(s, c).Shape();
  if (k.one(2)) s = cut(s, cyl(0, 0, -5, w * 0.5, 40));
  if (k.one(3)) s = fused(s, cyl(0, 0, h - 1, w * 0.45, 20));
  return s;
}

static TopoDS_Shape domes(Pick &k) {
  const double r = k.half(6, 12);
  TopoDS_Shape s;
  switch (k.n(0, 4)) {
    case 0: s = fused(cyl(0, 0, 0, r, 10), BRepPrimAPI_MakeSphere(gp_Pnt(0, 0, 10), r).Shape()); break;
    case 1: s = fused(box(-r - 4, -r - 4, -4, 2 * r + 8, 2 * r + 8, 4), BRepAlgoAPI_Common(BRepPrimAPI_MakeSphere(gp_Pnt(0, 0, 0), r).Shape(), box(-20, -20, -1, 40, 40, 40)).Shape()); break;
    case 2: s = cut(cyl(0, 0, 0, r + 2, 8), BRepPrimAPI_MakeTorus(gp_Ax2(gp_Pnt(0, 0, 8), gp_Dir(0, 0, 1)), r - 1, 2).Shape()); break;
    case 3: s = BRepAlgoAPI_Common(BRepPrimAPI_MakeSphere(gp_Pnt(0, 0, 0), r).Shape(), box(-r * 0.7, -r * 0.8, -r, 2 * r, 2 * r, 2 * r)).Shape(); break;
    default: s = cut(box(-r, -r, 0, 2 * r, 2 * r, r), BRepPrimAPI_MakeSphere(gp_Pnt(0, 0, r), r * k.u(0.5, 0.98)).Shape());
  }
  if (k.one(2)) s = cut(s, rod(k.one(2) ? 0 : 2, 0, -30, k.half(1, 3), 80, k.u(0, 6)));
  if (k.one(3)) s = cut(s, box(k.half(0, 4), -30, -30, 60, 60, 60));
  return s;
}

static TopoDS_Shape nearlyFlat(Pick &k) {  // small steps, slivers, faces that meet at a few degrees
  static const double STEPS[] = {0.01, 0.02, 0.05, 0.1, 0.3};
  static const double DEGREES[] = {0.3, 1, 2, 4, 6, 10};
  const double d = STEPS[k.n(0, 4)], a = DEGREES[k.n(0, 5)] * M_PI / 180;
  TopoDS_Shape s = box(-12, -10, 0, 24, 20, 8);
  switch (k.n(0, 5)) {
    case 0: return fused(s, box(-12 + d, -6, 6, 10, 12, 8));                                      // a step in a side
    case 1: return prism({{-12, 0, 0}, {12, 0, 0}, {12, 0, 8 - 12 * std::tan(a)}, {0, 0, 8}, {-12, 0, 8 - 12 * std::tan(a)}}, gp_Vec(0, 15, 0));  // a ridge
    case 2: return cut(s, rod(12 - 3 - d, 0, -1, 3, 20, k.u(0, 6)));                              // a thin wall beside a bore
    case 3: return fused(s, moved(box(-12, -10, 0, 24, 10, 8), 0, 0, d, 0));
    case 4: return fused(s, rod(12 - 3 + d, 0, 2, 3, 10, k.u(0, 6)));                             // a boss that sticks out a little
    default: return loft({square(0, 10), square(12, 10 + 12 * std::tan(a), k.one(2) ? 0 : a)}, true, true);
  }
}

static TopoDS_Shape thin(Pick &k) {
  TopoDS_Shape s = k.one(2) ? rounded(0, 0, 0, k.half(10, 16), k.half(8, 12), k.half(2, 6), k.half(6, 14)) : box(-12, -9, 0, 24, 18, 10);
  if (k.one(3)) s = oneOf(fused(s, cyl(0, 0, 0, 5, 18)));
  IMap fs;
  TopExp::MapShapes(s, TopAbs_FACE, fs);
  List open;
  double top = -1e9;
  int at = 1;
  for (int i = 1; i <= fs.Extent(); ++i) {
    GProp_GProps g;
    BRepGProp::SurfaceProperties(fs(i), g);
    if (g.CentreOfMass().Z() > top) top = g.CentreOfMass().Z(), at = i;
  }
  open.Append(fs(at));
  BRepOffsetAPI_MakeThickSolid m;
  m.MakeThickSolidByJoin(s, open, (k.one(4) ? 1 : -1) * k.half(1, 2), 1e-3, BRepOffset_Skin, false, false, k.one(2) ? GeomAbs_Arc : GeomAbs_Intersection);
  s = m.Shape();
  if (k.one(2)) s = cut(s, cyl(-30, 0, 5, k.half(1, 3), 60, gp_Dir(1, 0, 0)));
  if (k.one(2)) s = cut(s, box(-3, -30, 4, 6, 60, 30));
  return s;
}

static TopoDS_Shape spring(Pick &k) {
  const double r = k.half(5, 9), pitch = k.half(4, 7), turns = k.u(0.3, 1.6), w = k.half(1, 1) * 0.8;
  occ::handle<Geom_CylindricalSurface> c = new Geom_CylindricalSurface(gp_Ax3(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), r);
  occ::handle<Geom2d_TrimmedCurve> g = GCE2d_MakeSegment(gp_Pnt2d(0, 0), gp_Pnt2d(2 * M_PI * turns, pitch * turns)).Value();
  TopoDS_Edge way = BRepBuilderAPI_MakeEdge(g, c).Edge();
  BRepLib::BuildCurves3d(way);
  TopoDS_Wire q;
  if (k.one(2)) q = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(r, 0, 0), gp_Dir(0, 1, pitch / (2 * M_PI * r))), w)).Edge()).Wire();
  else {
    BRepBuilderAPI_MakePolygon p;
    p.Add(gp_Pnt(r - w, 0, -w)), p.Add(gp_Pnt(r + w, 0, -w)), p.Add(gp_Pnt(r + w, 0, w)), p.Add(gp_Pnt(r - w, 0, w));
    p.Close();
    q = p.Wire();
  }
  BRepOffsetAPI_MakePipeShell m(BRepBuilderAPI_MakeWire(way).Wire());
  m.SetMode(gp_Dir(0, 0, 1));
  m.Add(q);
  m.Build();
  m.MakeSolid();
  TopoDS_Shape s = m.Shape();
  if (k.one(2)) s = fused(s, box(r - 3, -4, -3, 6, 4.5, 6));
  return s;
}

struct Part {
  std::string name;
  TopoDS_Shape s;
  Tower tower;
  double scale = 1;
};

static Part part(int number) {
  Pick k{oracle::Rng(4410000 + number)};
  Part d;
  switch (number % KINDS) {
    case 0: d.name = "blocks", d.s = blocks(k, false); break;
    case 1: d.name = "slanted blocks", d.s = blocks(k, true); break;
    case 2: d.name = "machined", d.s = machined(k); break;
    case 3: d.name = "star", d.s = star(k, d.tower); break;
    case 4: d.name = "part of a turned body", d.s = turnedPart(k); break;
    case 5: {
      d.name = "pyramid", d.s = pyramid(k.half(6, 14), k.half(4, 16), k.n(4, 8));
      if (k.one(3)) d.s = cut(d.s, box(-30, -30, k.half(2, 5), 60, 60, 60));
      if (k.one(3)) d.s = fused(d.s, box(-15, -15, -3, 30, 30, 3));
      break;
    }
    case 6: {
      Tower w;
      star(k, w);
      std::vector<gp_Pnt> p;
      for (const gp_XY &q : w.p) p.push_back(gp_Pnt(q.X(), q.Y(), 0));
      d.name = "leaning star", d.s = prism(p, gp_Vec(k.u(-6, 6), k.u(-6, 6), w.h));
      break;
    }
    case 7: d.name = "crossed rods", d.s = crossed(k); break;
    case 8: d.name = "letter on a rod", d.s = lettered(k); break;
    case 9: d.name = "nut", d.s = nut(k); break;
    case 10: d.name = "dome", d.s = domes(k); break;
    case 11: d.name = "nearly flat", d.s = nearlyFlat(k); break;
    case 12: d.name = "thin housing", d.s = thin(k); break;
    case 13: {
      d.name = "loft with a cut";
      auto ring = [&](double z, double a) { return k.one(2) ? circle(z, a) : square(z, a, k.u(0, 1)); };
      TopoDS_Wire w0 = ring(0, 8);
      BRepOffsetAPI_ThruSections t(true, false);
      t.AddWire(w0), t.AddWire(circle(8, k.half(5, 9))), t.AddWire(circle(16, k.half(4, 10)));
      t.CheckCompatibility(true);
      t.Build();
      d.s = t.Shape();
      if (k.one(2)) d.s = cut(d.s, moved(box(-40, -40, 0, 80, 80, 40), 0, 0, k.half(9, 13), k.u(-0.2, 0.2)));
      if (k.one(2)) d.s = cut(d.s, rod(0, 0, -5, 2, 60, k.u(0, 6)));
      break;
    }
    default: d.name = "spring", d.s = spring(k);
  }
  // Elsewhere, in another size, as a mirror image, inside out.
  gp_Trsf t;
  auto by = [&] { d.s = BRepBuilderAPI_Transform(d.s, t, true).Shape(); };
  const gp_Ax1 a(gp_Pnt(k.u(-9, 9), 1, 2), gp_Dir(k.u(-1, 1), k.u(-1, 1), 1));
  switch (k.n(0, 11)) {
    case 0: t.SetRotation(a, k.u(0, 6)), d.s = d.s.Moved(TopLoc_Location(t)), d.name += ", moved"; break;
    case 1: t.SetRotation(a, k.u(0, 6)), by(), d.name += ", turned"; break;
    case 2: t.SetMirror(gp_Ax2(gp_Pnt(1, 2, 3), a.Direction())), by(), d.name += ", mirrored"; break;
    case 3: t.SetScale(gp_Pnt(1, 0, 0), d.scale = 0.1), by(), d.name += ", small"; break;
    case 4: t.SetScale(gp_Pnt(1, 0, 0), d.scale = 20), by(), d.name += ", large"; break;
    case 5: t.SetScale(gp_Pnt(3, 0, 0), -1), by(), d.name += ", through a point"; break;
    case 6: t.SetTranslation(gp_Vec(3000, -2000, 5000)), by(), d.name += ", far"; break;
    default:;
  }
  return d;
}

// ---------------------------------------------------------------------------------------------------------------- calls

static std::vector<Call> callsOf(const Part &d, const TopoDS_Shape &s, int number) {
  Pick k{oracle::Rng(5510000 + number)};
  const Bench b(s);
  static const double SIZES[] = {0.05, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.8, 1, 1.2, 1.5, 2, 2.5, 3, 4, 5, 6, 8};
  auto size = [&](int most) { return d.scale * SIZES[k.n(0, most)]; };
  std::vector<int> every, sharp;
  for (TopExp_Explorer x(s, TopAbs_EDGE); x.More(); x.Next()) every.push_back(b.es.FindIndex(x.Current()));
  for (int i = 1; i <= b.es.Extent(); ++i)
    if (!BRep_Tool::Degenerated(TopoDS::Edge(b.es(i))) && !b.smooth(i)) sharp.push_back(i);
  std::vector<Call> r;
  if (sharp.empty()) return r;
  // With a bound for its error: the plain volume is far off beside faces between splines.
  GProp_GProps whole;
  BRepGProp::VolumeProperties(s, whole, 1e-8);
  const double volume = whole.Mass();
  // All edges, as datum gives them.
  for (int i = 0; i < 4; ++i) {
    Call c;
    c.chamfer = i % 2;
    const double t = size(9);
    for (int e : i < 2 ? every : sharp) c.ops.push_back({c.chamfer ? "d" : "r", e, 0, {t}});
    r.push_back(c);
  }
  // Upright edges of a prism with a radius each, and a smaller one along the rims: a smooth line with a round of its own.
  if (!d.tower.p.empty()) {
    const Tower &w = d.tower;
    const int n = int(w.p.size());
    std::vector<int> upright(n, 0), level[2];
    IMap ps;
    const TopoDS_Shape plain = fromText(o3::text([&] {
      BRepBuilderAPI_MakePolygon m;
      for (const gp_XY &q : w.p) m.Add(gp_Pnt(q.X(), q.Y(), 0));
      m.Close();
      return up(flat(m.Wire()), w.h);
    }()));
    TopExp::MapShapes(plain, TopAbs_EDGE, ps);
    for (int i = 1; i <= ps.Extent(); ++i) {
      TopoDS_Vertex a, z;
      TopExp::Vertices(TopoDS::Edge(ps(i)), a, z);
      const gp_Pnt x = BRep_Tool::Pnt(a), y = BRep_Tool::Pnt(z);
      if (std::abs(x.Z() - y.Z()) < 1e-6) level[x.Z() > 1].push_back(i);
      else
        for (int j = 0; j < n; ++j) if (std::hypot(x.X() - w.p[j].X(), x.Y() - w.p[j].Y()) < 1e-6) upright[j] = i;
    }
    for (int turn = 0; turn < 8 && ps.Extent() == b.es.Extent(); ++turn) {
      Call c;
      const double least = turn < 4 ? 0.6 : 0.3, low = SIZES[k.n(1, 7)];
      std::vector<double> used(n, 0);
      double area = 0, length = 0;
      bool fits = true;
      for (int j = 0; j < n; ++j) area += w.p[j].Crossed(w.p[(j + 1) % n]) / 2;
      for (int j = 0; j < n; ++j) {
        const gp_XY a = w.p[(j + n - 1) % n] - w.p[j], z = w.p[(j + 1) % n] - w.p[j];
        const bool hollow = z.Crossed(a) < 0;
        const double q = std::acos(a.Dot(z) / a.Modulus() / z.Modulus()), R = std::max(low + least, SIZES[k.n(5, 13)]);
        const double t = R / std::tan(q / 2);
        used[(j + n - 1) % n] += t, used[j] += t;
        area += (hollow ? 1 : -1) * (R * t - R * R * (M_PI - q) / 2);
        length += R * (M_PI - q) - 2 * t;
        c.ops.push_back({"r", upright[j], 0, {R * d.scale}});
      }
      for (int j = 0; j < n; ++j) {
        const double l = (w.p[(j + 1) % n] - w.p[j]).Modulus();
        fits = fits && used[j] < l - 0.1, length += l;
      }
      const int sides = turn % 2 + 1;
      for (int q = 0; q < sides; ++q)
        for (int e : level[q]) c.ops.push_back({"r", e, 0, {low * d.scale}});
      if (turn % 4 > 1) std::reverse(c.ops.begin(), c.ops.end());
      fits = fits && low * sides < w.h - 0.2;
      const double rim = length * low * low * (1 - M_PI / 4) - 2 * M_PI * low * low * low * (5. / 6 - M_PI / 4);
      c.right = fits ? (area * w.h - rim * sides) * std::pow(d.scale, 3) : -1;
      c.tol = c.right * 1e-5;
      r.push_back(c);
    }
  }
  // Rows of edges whose answer is known, one or several that do not reach each other.
  const std::vector<Row> rows = b.rows();
  for (int i = 0; i < 16 && !rows.empty(); ++i) {
    Call c;
    c.chamfer = i % 2;
    double by = 0, moved = 0;
    std::vector<std::pair<int, double>> taken;
    for (int j = 0, n = i < 6 ? 1 : k.n(1, 6); j < n; ++j) {
      const int at = k.n(0, int(rows.size()) - 1);
      const Row &w = rows[at];
      const double half = std::tan(w.p[0].open / 2);
      double x = w.most * (k.one(3) ? 1 : k.u(0.1, 1)), y = x;
      if (!c.chamfer) x *= std::min(1., half);
      if (c.chamfer && k.one(2)) y = w.most * k.u(0.2, 1);
      x = std::round(x * 1000) / 1000, y = std::round(y * 1000) / 1000;
      if (x < 0.02 * d.scale || y < 0.02 * d.scale) continue;
      const Section s = sectionOf(w.p[0], c.chamfer, x, y);
      const double reach = std::max(s.reach[0], s.reach[1]);
      bool free = true;
      for (auto &[o, far] : taken) {
        free = free && o != at;
        for (const gp_Pnt &p : rows[o].path)
          for (const gp_Pnt &q : w.path) free = free && p.Distance(q) > 1.1 * (far + reach) + (w.p[0].length + rows[o].p[0].length) / 40;
      }
      const double delta = b.change(w, c.chamfer, x, y);
      if (!free || delta == 0) continue;
      taken.push_back({at, reach});
      by += delta, moved += std::abs(delta);
      const int e = w.p[k.n(0, int(w.p.size()) - 1)].e;
      if (!c.chamfer) c.ops.push_back({"r", e, 0, {x}});
      else if (x == y) c.ops.push_back({"d", e, 0, {x}});
      else {
        // The faces of the piece that is given, in the order of the row.
        for (const Piece &p : w.p)
          if (p.e == e) c.ops.push_back({"dd", e, b.fs.FindIndex(p.flank[0].f), {x, y}});
      }
    }
    if (c.ops.empty()) continue;
    c.right = volume - by, c.tol = 2e-4 * moved + 1e-7 * std::abs(volume);
    if (c.right <= 0) c.right = -1;
    r.push_back(c);
  }
  // All edges at a vertex or two, with one size or one for each.
  for (int i = 0; i < 8; ++i) {
    Call c;
    c.chamfer = i % 4 == 3;
    const double t = size(8);
    for (int j = 0, n = k.n(1, 2); j < n; ++j)
      for (const TopoDS_Shape &e : b.at(k.n(1, b.at.Extent()))) {
        const int x = b.es.FindIndex(e);
        if (std::find(sharp.begin(), sharp.end(), x) == sharp.end() || k.one(8)) continue;
        c.ops.push_back({c.chamfer ? "d" : "r", x, 0, {i % 2 ? size(8) : t}});
      }
    if (!c.ops.empty()) r.push_back(c);
  }
  // Any edges.
  for (int i = 0; i < 8; ++i) {
    Call c;
    c.chamfer = i % 2;
    for (int j = 0, n = k.n(1, i < 4 ? 1 : 6); j < n; ++j)
      c.ops.push_back({c.chamfer ? "d" : "r", sharp[k.n(0, int(sharp.size()) - 1)], 0, {size(i < 4 ? 17 : 11)}});
    r.push_back(c);
  }
  return r;
}

int main(int argc, char **argv) {
  hashes = true;
  std::vector<std::pair<int, std::vector<int>>> jobs;
  for (int a = 1; a < argc; ++a) {
    std::string s = argv[a];
    const size_t plus = s.find('+'), colon = s.find(':');
    const int first = std::atoi(s.c_str());
    std::vector<int> calls;
    if (colon != std::string::npos)
      for (std::istringstream in(s.substr(colon + 1)); std::getline(in, s, ',');) calls.push_back(std::atoi(s.c_str()));
    for (int i = 0, n = plus == std::string::npos ? 1 : std::atoi(argv[a] + plus + 1); i < n; ++i) jobs.push_back({first + i, calls});
  }
  oracle::Out out;
  out.begin("fchk2_calls");
  std::fflush(stdout);
  for (const auto &[number, some] : jobs) {
    std::string told = limited([&, number = number, some = some] {
      const Part d = part(number);
      std::string text = o3::text(d.s);
      const TopoDS_Shape s = fromText(text);
      if (!BRepCheck_Analyzer(s).IsValid()) return std::string("\"unsound\"");
      std::string cs;
      auto calls = callsOf(d, s, number);
      for (int i = 0; i < int(calls.size()); ++i) {
        const Call &c = calls[i];
        if (!some.empty() && std::find(some.begin(), some.end(), i) == some.end()) continue;
        if (!cs.empty()) cs += ",\n";
        cs += c.str();
        if (std::getenv("NOFORK")) cs += "[" + answer(text, c) + "]]";
        else cs += limited([&] { return answer(text, c); }, 20) + "]";
      }
      return "{\"n\":" + std::to_string(number) + ",\"name\":\"" + d.name + "\",\"volume\":-1,\"brep\":" + jstr(text) + ",\"calls\":[" + cs + "]}";
    }, 900);
    if (told.size() < 20 || told[1] != '{') {
      std::fprintf(stderr, "%d: %s\n", number, told.c_str());
      continue;
    }
    out.case_(told.substr(1, told.size() - 2));
    std::fflush(stdout);
  }
  out.end();
}
