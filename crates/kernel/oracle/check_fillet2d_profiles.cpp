// ChFi2d_Builder on profiles like those datum makes: plates with bores and slots, housings, ring sectors, slots whose
// ends are almost tangent, letters, faces of prisms and of booleans; moved, mirrored, scaled and reversed.
// Case: {"family", "new": made by the constructor instead of Init, "face": text, "scale", "ops": [[operation, arguments...], ...], "status": per operation, -1 where
//        OCCT throws, "crash" for a case that ends the process, "counts": [fillets, chamfers],
//        "basis": per edge of the result the place of its BasisEdge in the map of the first face, 0 for none,
//        "descendant": per edge of the first face the place of DescendantEdge in the map of the result, 0 for none,
//        "result": text}.
// Operations: 0 vertex radius: AddFillet | 1 vertex d1 d2 how: AddChamfer(E1, E2, ..), how: 1 swaps the edges, 2 turns
// them round | 2 vertex first d angle: AddChamfer(E, V, ..) | 3 fillet radius: ModifyFillet | 4 fillet: RemoveFillet |
// 6 chamfer: RemoveChamfer | 8: Init(first face, result so far).
// Arguments: number of cases (default 64), seed. Run it with MALLOC_PERTURB_=255 and
// GLIBC_TUNABLES=glibc.malloc.tcache_count=0, which together fill new memory with zeros: OCCT reads numbers that it
// never wrote (GccAna_Circ2d2TanRad's TheSame1), and zero is what the port takes for them. With the first one alone OCCT
// throws StdFail_NotDone at some almost smooth corners where there is no fillet.
// In the goldens "fault" marks cases of a kind that has a test of its own.
#include "check_fillet2d.hxx"
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <ChFi2d.hxx>
#include <ChFi2d_Builder.hxx>
#include <ElCLib.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <Geom2d_Circle.hxx>
#include <Geom2d_Line.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <Geom_Plane.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <NCollection_IndexedMap.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS.hxx>
#include <cstdlib>
#include <gp_Circ.hxx>
#include <gp_Pln.hxx>

using oracle::Rng;
using V = std::vector<double>;
using Map = NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher>;
using P = gp_Pnt2d;

static int pick(Rng &r, int n) { return (int)(r.next() % n); }
static gp_Pnt at(P p) { return gp_Pnt(p.X(), p.Y(), 0); }
static TopoDS_Edge line(P a, P b) { return BRepBuilderAPI_MakeEdge(at(a), at(b)); }
static TopoDS_Edge arc3(P a, P m, P b) { return BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(at(a), at(m), at(b)).Value()); }
/// An arc around `c` from `u1` to `u2` (radians); against the clock when u1 < u2. The seam is where `x` points.
static TopoDS_Edge arc(P c, double rad, double u1, double u2, double x) {
  gp_Dir z(0, 0, u1 < u2 ? 1 : -1);
  gp_Circ k(gp_Ax2(at(c), z, gp_Dir(std::cos(x), std::sin(x), 0)), rad);
  auto on = [&](double u) { double p = u1 < u2 ? u - x : x - u; while (p < 0) p += 2 * M_PI; while (p >= 2 * M_PI) p -= 2 * M_PI; return p; };
  double p1 = on(u1), p2 = on(u2);
  if (p2 <= p1) p2 += 2 * M_PI;
  return BRepBuilderAPI_MakeEdge(k, p1, p2);
}
static P polar(P c, double rad, double u) { return P(c.X() + rad * std::cos(u), c.Y() + rad * std::sin(u)); }
static TopoDS_Wire wire(const std::vector<TopoDS_Edge> &e) {
  BRepBuilderAPI_MakeWire w;
  for (auto &x : e) w.Add(x);
  return w.Wire();
}
static TopoDS_Wire polygon(const std::vector<P> &p) {
  std::vector<TopoDS_Edge> e;
  for (size_t i = 0; i < p.size(); i++) e.push_back(line(p[i], p[(i + 1) % p.size()]));
  return wire(e);
}
static TopoDS_Wire slot(P c, double half, double rad) {
  double x = c.X(), y = c.Y();
  return wire({line(P(x - half, y - rad), P(x + half, y - rad)), arc3(P(x + half, y - rad), P(x + half + rad, y), P(x + half, y + rad)),
               line(P(x + half, y + rad), P(x - half, y + rad)), arc3(P(x - half, y + rad), P(x - half - rad, y), P(x - half, y - rad))});
}
static TopoDS_Wire circle(P c, double rad) { return wire({BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(at(c), gp::DZ()), rad))}); }
static std::vector<P> letter_shape(Rng &r) {
  double a = 4 + pick(r, 6), b = 4 + pick(r, 6), t = 1 + pick(r, 2);
  switch (pick(r, 5)) {
    case 0: return {P(0, 0), P(a, 0), P(a, t), P(t, t), P(t, b), P(0, b)};
    case 1: return {P(0, 0), P(a, 0), P(a, b), P(a - t, b), P(a - t, t), P(t, t), P(t, b), P(0, b)};
    case 2: return {P(-t, 0), P(t, 0), P(t, b), P(a, b), P(a, b + t), P(-a, b + t), P(-a, b), P(-t, b)};
    case 3: return {P(-t, -a), P(t, -a), P(t, -t), P(b, -t), P(b, t), P(t, t), P(t, a), P(-t, a), P(-t, t), P(-b, t), P(-b, -t), P(-t, -t)};
    default: return {P(0, 0), P(a, 0), P(a, b), P(0, b)};
  }
}
static TopoDS_Face face_of(const TopoDS_Wire &w, const std::vector<TopoDS_Wire> &holes = {}) {
  BRepBuilderAPI_MakeFace f(gp_Pln(), w);
  for (auto &h : holes) f.Add(TopoDS::Wire(h.Reversed()));
  return f.Face();
}
static TopoDS_Face plate(Rng &r, int holes) {
  double a = 20 + pick(r, 20), b = 14 + pick(r, 20);
  std::vector<TopoDS_Wire> h;
  for (int i = 0; i < holes; i++) {
    P c(3 + 6 * (i % 3), 4 + 6 * (i / 3));
    int k = pick(r, 3);
    if (k == 0) h.push_back(circle(c, r.uniform(0.5, 2)));
    else if (k == 1) h.push_back(polygon({P(c.X() - 1, c.Y() - 1), P(c.X() + 1, c.Y() - 1), P(c.X() + 1.5, c.Y() + 1), P(c.X() - 1, c.Y() + 2)}));
    else h.push_back(slot(c, 1, 0.75));
  }
  return face_of(polygon({P(0, 0), P(a, 0), P(a, b), P(0, b)}), h);
}
/// Outlines of arcs whose seams lie anywhere.
static TopoDS_Face arcs(Rng &r) {
  double x = r.uniform(-3, 3), y = pick(r, 2) ? x : r.uniform(-3, 3), a = pick(r, 3) ? r.uniform(-3, 3) : pick(r, 4) * M_PI / 2;
  double w = r.uniform(0.4, 5.6), R = 5, q = 1 + pick(r, 3);
  P c(pick(r, 5) - 2., pick(r, 5) - 2.);
  switch (pick(r, 5)) {
    case 0:  // a ring sector
      return face_of(wire({arc(c, R, a, a + w, x), line(polar(c, R, a + w), polar(c, q, a + w)), arc(c, q, a + w, a, y), line(polar(c, q, a), polar(c, R, a))}));
    case 1:  // a pie
      return face_of(wire({arc(c, R, a, a + w, x), line(polar(c, R, a + w), c), line(c, polar(c, R, a))}));
    case 2: {  // a lens or a moon of two arcs
      double d = 2 * R * std::cos(0.6);
      P c2(c.X() + d, c.Y());
      return face_of(wire({arc(c, R, -0.6, 0.6, x), arc(c2, R, M_PI - 0.6, M_PI + 0.6, y)}));
    }
    case 3:  // a disc with a flat
      return face_of(wire({arc(c, R, a, a + w, x), line(polar(c, R, a + w), polar(c, R, a))}));
    default: {  // a cam: two arcs about one middle joined by steps, one arc against the clock, one with
      double m = a + 0.5 * w;
      return face_of(wire({arc(c, R, a, m, x), line(polar(c, R, m), polar(c, R + q, m)), arc(c, R + q, m, a + w, y), line(polar(c, R + q, a + w), c), line(c, polar(c, R, a))}));
    }
  }
}
/// A slot whose ends are off the tangent by a little.
static TopoDS_Face almost_slot(Rng &r) {
  static const double off[] = {0, 1e-15, 1e-13, 1e-11, 1e-9, 1e-7, 1e-5, 1e-3, 0.05};
  double e = off[pick(r, 9)] * (pick(r, 2) ? 1 : -1), w = r.uniform(2, 8), h = 1 + pick(r, 3);
  auto end = [&](P a, P b, double s) {
    P m(0.5 * (a.X() + b.X()) + s * (0.5 * a.Distance(b) * (1 + e)), 0.5 * (a.Y() + b.Y()));
    return arc3(a, m, b);
  };
  return face_of(wire({line(P(0, 0), P(w, 0)), end(P(w, 0), P(w, h), 1), line(P(w, h), P(0, h)), pick(r, 2) ? line(P(0, h), P(0, 0)) : end(P(0, h), P(0, 0), -1)}));
}
/// A letter: lines and curves of Bezier, some of them straight, with an ellipse now and then.
static TopoDS_Face glyph(Rng &r) {
  std::vector<P> p = letter_shape(r);
  std::vector<TopoDS_Edge> e;
  for (size_t i = 0; i < p.size(); i++) {
    P a = p[i], b = p[(i + 1) % p.size()];
    int k = pick(r, 4);
    gp_Vec2d t(a, b), n(-t.Y(), t.X());
    if (k == 0) {
      NCollection_Array1<gp_Pnt> q(1, 3);
      double h = pick(r, 2) ? 0.08 : 0;
      q(1) = at(a); q(2) = at(a.Translated(0.5 * t + h * n)); q(3) = at(b);
      e.push_back(BRepBuilderAPI_MakeEdge(new Geom_BezierCurve(q)));
    } else if (k == 1 && pick(r, 3) == 0) {
      double L = 0.5 * t.Magnitude();
      occ::handle<Geom_Curve> el = new Geom_Ellipse(gp_Ax2(at(a.Translated(0.5 * t)), gp::DZ(), gp_Dir(-t.X(), -t.Y(), 0)), L, 0.2 * L);
      e.push_back(BRepBuilderAPI_MakeEdge(el, at(a), at(b)));
    } else {
      e.push_back(line(a, b));
    }
  }
  return face_of(wire(e));
}
/// A random plane face of a body.
static TopoDS_Face face_of_body(Rng &r, const TopoDS_Shape &s) {
  std::vector<TopoDS_Face> all;
  for (TopExp_Explorer x(s, TopAbs_FACE); x.More(); x.Next()) {
    TopoDS_Face f = TopoDS::Face(x.Current());
    if (BRepAdaptor_Surface(f).GetType() != GeomAbs_Plane) continue;
    Map m;
    TopExp::MapShapes(f, TopAbs_VERTEX, m);
    int n = m.Extent() > 4 ? 4 : 1;
    for (int i = 0; i < n; i++) all.push_back(f);
  }
  return all.empty() ? TopoDS_Face() : all[r.next() % all.size()];
}
static TopoDS_Shape prism(Rng &r) {
  TopoDS_Face f = pick(r, 2) ? face_of(polygon(letter_shape(r))) : arcs(r);
  return BRepPrimAPI_MakePrism(f, gp_Vec(0, 0, 1 + pick(r, 4))).Shape();
}
static TopoDS_Shape body(Rng &r) {
  TopoDS_Shape s = BRepPrimAPI_MakeBox(gp_Pnt(-6, -5, 0), gp_Pnt(6, 5, 4)).Shape();
  int n = 1 + pick(r, 3);
  for (int i = 0; i < n; i++) {
    TopoDS_Shape t;
    double x = pick(r, 9) - 4, y = pick(r, 9) - 4, rad = 1 + 0.5 * pick(r, 5);
    int k = pick(r, 3);
    if (k == 0) {
      gp_Ax2 ax(gp_Pnt(x, y, -1), gp::DZ(), gp_Dir(std::cos(r.uniform(-3, 3)), std::sin(r.uniform(-3, 3)), 0));
      t = BRepPrimAPI_MakeCylinder(ax, rad, 7).Shape();
    } else if (k == 1) {
      t = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(-9, y, 2), gp::DX()), rad, 18).Shape();
    } else {
      t = BRepPrimAPI_MakeBox(gp_Pnt(x, y, 1), gp_Pnt(x + 3, y + 4 + pick(r, 4), 5 + pick(r, 2))).Shape();
    }
    int op = pick(r, 4);
    TopoDS_Shape u = op < 2 ? BRepAlgoAPI_Cut(s, t).Shape() : op < 3 ? BRepAlgoAPI_Fuse(s, t).Shape() : BRepAlgoAPI_Common(s, t).Shape();
    if (!u.IsNull() && TopExp_Explorer(u, TopAbs_FACE).More()) s = u;
  }
  return s;
}
/// Two loops that touch in one corner.
static TopoDS_Face touching(Rng &r) {
  double a = 6 + pick(r, 4);
  TopoDS_Vertex v;
  BRep_Builder B;
  B.MakeVertex(v, gp_Pnt(0, 0, 0), 1e-7);
  auto from = [&](P b) { TopoDS_Vertex w; B.MakeVertex(w, at(b), 1e-7); return w; };
  TopoDS_Vertex b = from(P(a, 0)), c = from(P(a, a)), d = from(P(0, a)), e = from(P(1, 3)), f = from(P(3, 1));
  auto l = [&](const TopoDS_Vertex &p, const TopoDS_Vertex &q) { return BRepBuilderAPI_MakeEdge(p, q).Edge(); };
  TopoDS_Wire w = wire({l(v, b), l(b, c), l(c, d), l(d, v)}), h = wire({l(v, e), l(e, f), l(f, v)});
  if (pick(r, 2)) return face_of(w, {TopoDS::Wire(h.Reversed())});
  return face_of(w, {h});
}

/// An outline whose edges have a curve on the plane only, now and then a trimmed one or a circle that runs backwards.
static TopoDS_Face on_plane(Rng &r) {
  occ::handle<Geom_Plane> plane = new Geom_Plane(gp_Pln(gp_Pnt(1, 2, 3), gp_Dir(r.uniform(-1, 1), r.uniform(-1, 1), 1)));
  std::vector<P> p = letter_shape(r);
  if (pick(r, 2)) for (P &q : p) q.SetCoord(q.X() + r.uniform(-0.3, 0.3), q.Y() + r.uniform(-0.3, 0.3));
  BRep_Builder B;
  TopoDS_Face f;
  B.MakeFace(f, plane, 1e-7);
  TopoDS_Wire w;
  B.MakeWire(w);
  std::vector<TopoDS_Vertex> v(p.size());
  for (size_t i = 0; i < p.size(); i++) B.MakeVertex(v[i], plane->Value(p[i].X(), p[i].Y()), 1e-7);
  for (size_t i = 0; i < p.size(); i++) {
    size_t j = (i + 1) % p.size();
    P a = p[i], b = p[j];
    gp_Vec2d t(a, b), n(-t.Y(), t.X());
    occ::handle<Geom2d_Curve> c;
    double first = 0, last = t.Magnitude();
    if (pick(r, 3) == 0) {
      // Through both ends with its middle off the chord by h: the longer way round when h is past it.
      double h = r.uniform(0.2, 1.5) * (pick(r, 2) ? 1 : -1);
      P m = a.Translated(0.5 * t + h * n);
      bool direct = h > 0;
      // From a to b on the side away from the middle.
      gp_Ax22d ax(m, gp_Dir2d(std::cos(r.uniform(-3, 3)), std::sin(r.uniform(-3, 3))), direct);
      gp_Circ2d k(ax, m.Distance(a));
      c = new Geom2d_Circle(k);
      first = ElCLib::Parameter(k, a);
      last = ElCLib::Parameter(k, b);
      if (last <= first) last += 2 * M_PI;
    } else {
      c = new Geom2d_Line(a, gp_Dir2d(t));
    }
    if (pick(r, 3) == 0) c = new Geom2d_TrimmedCurve(c, first, last);
    TopoDS_Edge e;
    B.MakeEdge(e);
    B.UpdateEdge(e, c, plane, TopLoc_Location(), 1e-7);
    B.Range(e, first, last);
    B.Add(e, v[i].Oriented(TopAbs_FORWARD));
    B.Add(e, v[j].Oriented(TopAbs_REVERSED));
    B.Add(w, e);
  }
  w.Closed(true);
  B.Add(f, w);
  return f;
}

static const char *NAMES[] = {"plate", "letter", "prism", "boolean", "arcs", "slot", "glyph", "touching", "plane"};
static TopoDS_Face profile(Rng &r, int family) {
  switch (family) {
    case 0: return plate(r, pick(r, 5));
    case 1: return face_of(polygon(letter_shape(r)));
    case 2: return face_of_body(r, prism(r));
    case 3: return face_of_body(r, body(r));
    case 4: return arcs(r);
    case 5: return almost_slot(r);
    case 6: return glyph(r);
    case 7: return touching(r);
    default: return on_plane(r);
  }
}
/// Moved, turned, mirrored, scaled or reversed; `scale` says by how much sizes grow.
static TopoDS_Face placed(Rng &r, TopoDS_Face f, double &scale) {
  gp_Trsf t;
  switch (pick(r, 7)) {
    case 0: t.SetRotation(gp_Ax1(gp_Pnt(1, 2, 3), gp_Dir(r.uniform(-1, 1), 1, 0.5)), r.uniform(-3, 3)); f.Move(TopLoc_Location(t)); break;
    case 1: t.SetTranslation(gp_Vec(1000 * (pick(r, 3) - 1), 250.5, 0)); f.Move(TopLoc_Location(t)); break;
    case 2: t.SetMirror(gp_Ax2(gp_Pnt(1, 0, 0), gp::DX())); f = TopoDS::Face(BRepBuilderAPI_Transform(f, t, true).Shape()); break;
    case 3: {
      static const double s[] = {1e-3, 1e-2, 0.1, 25.4, 1e3, 1e4};
      scale = s[pick(r, 6)];
      t.SetScale(gp_Pnt(0, 0, 0), scale);
      f = TopoDS::Face(BRepBuilderAPI_Transform(f, t, true).Shape());
      break;
    }
    case 4: t.SetMirror(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(r.uniform(-1, 1), r.uniform(-1, 1), 0.3))); f = TopoDS::Face(BRepBuilderAPI_Transform(f, t, true).Shape()); break;
    default: break;
  }
  if (pick(r, 5) == 0) f.Reverse();
  return f;
}
static double size(Rng &r) {
  static const double tiny[] = {1e-7, 1e-6, 1e-4, 0.001, 0.01, 20, 100};
  int k = pick(r, 12);
  if (k < 1) return tiny[pick(r, 7)];
  if (k < 7) return 0.25 * (1 + pick(r, 12));
  if (k < 8) return 0.5 * (1 + pick(r, 6)) + (pick(r, 5) - 2) * 1e-7;
  return r.uniform(0.05, 4);
}

static std::string one(int c, uint64_t seed) {
  Rng r(seed + 7919 * (uint64_t)c);
  int family = c % 9;
  double scale = 1;
  TopoDS_Face first = profile(r, family);
  if (first.IsNull()) return "";
  std::string start = text(placed(r, first, scale));
  if (start.find("nan") != std::string::npos) return "";
  std::vector<V> ops;
  int n = 1 + pick(r, 8);
  for (int i = 0; i < n; i++) {
    int k = pick(r, 24);
    double v = (double)pick(r, 16), a = scale * size(r), b = pick(r, 3) ? a : scale * size(r), u = (double)pick(r, 4);
    if (k < 14) ops.push_back({0, v, a});
    else if (k < 17) ops.push_back({1, v, a, b, (double)pick(r, 4)});
    else if (k < 19) ops.push_back({2, v, (double)pick(r, 2), a, pick(r, 2) ? M_PI / 4 : r.uniform(0.01, 3.1)});
    else if (k < 20) ops.push_back({3, u, a});
    else if (k < 21) ops.push_back({4, u});
    else if (k < 22) ops.push_back({6, u});
    else ops.push_back({8});
  }
  std::string s = std::string("{\"family\":\"") + NAMES[family] + "\",\"new\":" + (family == 8 || c % 2 ? "true" : "false") + ",\"scale\":" + oracle::num(scale) + ",\"face\":" + json_text(start) + ",\"ops\":[";
  for (size_t i = 0; i < ops.size(); i++) s += (i ? "," : "") + oracle::arr(ops[i]);

  TopoDS_Shape shape;
  BRep_Builder B;
  std::istringstream is(start);
  BRepTools::Read(shape, is, B);
  TopoDS_Face face = TopoDS::Face(shape);
  Map verts, edges, after;
  TopExp::MapShapes(face, TopAbs_VERTEX, verts);
  TopExp::MapShapes(face, TopAbs_EDGE, edges);
  bool made = family == 8 || c % 2;
  ChFi2d_Builder m = made ? ChFi2d_Builder(face) : ChFi2d_Builder();
  if (!made) m.Init(face);
  V status, basis, descendant;
  bool thrown = false;
  for (const V &o : ops) {
    try {
      int k = (int)o[0];
      TopoDS_Edge e1, e2;
      bool skip = false;
      if (k <= 2) {
        TopoDS_Vertex v = TopoDS::Vertex(verts((int)o[1] % verts.Extent() + 1));
        if (k == 0) m.AddFillet(v, o[2]);
        else {
          TopoDS_Face now = m.Result();
          ChFi2d_ConstructionError e = ChFi2d::FindConnectedEdges(now, v, e1, e2);
          if (e1.IsNull() || e2.IsNull()) skip = true;
          else if (k == 1) {
            (void)e;
            int how = (int)o[4];
            if (how & 1) std::swap(e1, e2);
            if (how & 2) { e1.Reverse(); e2.Reverse(); }
            m.AddChamfer(e1, e2, o[2], o[3]);
          } else m.AddChamfer(o[2] ? e1 : e2, v, o[3], o[4]);
        }
      } else if (k <= 4) {
        if (!m.NbFillet()) skip = true;
        else {
          TopoDS_Edge fillet = TopoDS::Edge(m.FilletEdges()((int)o[1] % m.NbFillet() + 1));
          if (k == 3) m.ModifyFillet(fillet, o[2]);
          else m.RemoveFillet(fillet);
        }
      } else if (k == 6) {
        if (!m.NbChamfer()) skip = true;
        else {
          TopoDS_Edge chamfer = TopoDS::Edge(m.ChamferEdges()((int)o[1] % m.NbChamfer() + 1));
          m.RemoveChamfer(chamfer);
        }
      } else {
        TopoDS_Face now = m.Result();
        m.Init(face, now);
      }
      status.push_back(skip ? -2. : (double)m.Status());
    } catch (Standard_Failure &) {
      status.push_back(-1.);
      thrown = true;
      break;
    }
  }
  std::string result;
  if (!thrown) {
    TopoDS_Face now = m.Result();
    result = text(now);
    TopExp::MapShapes(now, TopAbs_EDGE, after);
    for (int i = 1; i <= after.Extent(); i++) basis.push_back((double)edges.FindIndex(m.BasisEdge(TopoDS::Edge(after(i)))));
    for (int i = 1; i <= edges.Extent(); i++) {
      TopoDS_Edge e = TopoDS::Edge(edges(i));
      descendant.push_back(m.HasDescendant(e) ? (double)after.FindIndex(m.DescendantEdge(e)) : 0.);
    }
  }
  return s + "],\"status\":" + oracle::arr(status) + ",\"counts\":" + oracle::arr({(double)m.NbFillet(), (double)m.NbChamfer()}) + ",\"basis\":"
    + oracle::arr(basis) + ",\"descendant\":" + oracle::arr(descendant) + ",\"result\":" + json_text(result) + "}";
}

int main(int argc, char **argv) {
  int cases = argc > 1 ? std::atoi(argv[1]) : 64;
  uint64_t seed = argc > 2 ? std::strtoull(argv[2], nullptr, 10) : 4711;
  oracle::Out out;
  out.begin("check_fillet2d_profiles");
  for (int c = 0; c < cases; c++) {
    std::string s = apart([&] { return one(c, seed); });
    if (!s.empty()) out.case_(s);
    else std::fprintf(stderr, "no case %d (%s)\n", c, NAMES[c % 9]);
  }
  out.end();
}
