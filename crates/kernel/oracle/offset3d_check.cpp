// BRepOffset_MakeOffset on random bodies of other kinds than offset3d_bodies: plates with bores, bosses and ribs, rounded
// housings, letters, threads, bodies that touch along a line or lie in one plane with others, pieces that end on seams and
// poles, splines, mirrored, moved, tiny and huge bodies, bodies turned inside out and open shells. Written like
// offset3d_make. Arguments: the first and the last number of the bodies.
#include "offset3d_planar.hxx"

#include <BRepAdaptor_Curve.hxx>
#include <BRepBuilderAPI_GTransform.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepLib_MakeEdge.hxx>
#include <BRepOffsetAPI_MakePipeShell.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <Geom2d_Ellipse.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <GCE2d_MakeSegment.hxx>
#include <algorithm>
#include <iostream>

static TopoDS_Edge seg(const gp_Pnt &a, const gp_Pnt &b) { return BRepBuilderAPI_MakeEdge(a, b).Edge(); }
static TopoDS_Edge arc3(const gp_Pnt &a, const gp_Pnt &m, const gp_Pnt &b) { return BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(a, m, b).Value()).Edge(); }
static TopoDS_Shape drawn(const TopoDS_Wire &w, double h, double z = 0) {
  return moved(BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(w, true).Face(), gp_Vec(0, 0, h)).Shape(), 0, 0, z);
}
static TopoDS_Edge splineEdge(const std::vector<gp_Pnt> &p, bool closed) {
  occ::handle<NCollection_HArray1<gp_Pnt>> a = new NCollection_HArray1<gp_Pnt>(1, int(p.size()));
  for (size_t i = 0; i < p.size(); ++i) a->SetValue(int(i) + 1, p[i]);
  GeomAPI_Interpolate g(a, closed, 1e-6);
  g.Perform();
  return BRepBuilderAPI_MakeEdge(g.Curve()).Edge();
}
/// A rectangle with corners of the radius `r`, round (0, 0).
static TopoDS_Wire roundRect(double a, double b, double r) {
  if (r <= 0) return BRepBuilderAPI_MakePolygon(gp_Pnt(-a, -b, 0), gp_Pnt(a, -b, 0), gp_Pnt(a, b, 0), gp_Pnt(-a, b, 0), true).Wire();
  BRepBuilderAPI_MakeWire w;
  double k = r * (1 - std::sqrt(0.5));
  auto P = [](double x, double y) { return gp_Pnt(x, y, 0); };
  if (a - r > 1e-9) w.Add(seg(P(-a + r, -b), P(a - r, -b)));
  w.Add(arc3(P(a - r, -b), P(a - k, -b + k), P(a, -b + r)));
  if (b - r > 1e-9) w.Add(seg(P(a, -b + r), P(a, b - r)));
  w.Add(arc3(P(a, b - r), P(a - k, b - k), P(a - r, b)));
  if (a - r > 1e-9) w.Add(seg(P(a - r, b), P(-a + r, b)));
  w.Add(arc3(P(-a + r, b), P(-a + k, b - k), P(-a, b - r)));
  if (b - r > 1e-9) w.Add(seg(P(-a, b - r), P(-a, -b + r)));
  w.Add(arc3(P(-a, -b + r), P(-a + k, -b + k), P(-a + r, -b)));
  return w.Wire();
}
static TopoDS_Wire polygonWire(const std::vector<gp_Pnt> &p) {
  BRepBuilderAPI_MakePolygon w;
  for (auto &x : p) w.Add(x);
  w.Close();
  return w.Wire();
}
static TopoDS_Shape one(const TopoDS_Shape &s) {
  ShapeUpgrade_UnifySameDomain u(s);
  u.Build();
  return u.Shape();
}
static TopoDS_Shape raw(const TopoDS_Shape &a, const TopoDS_Shape &b) { return BRepAlgoAPI_Fuse(a, b).Shape(); }
static double half(Rng &r, double lo, double hi) { return std::round(2 * r.uniform(lo, hi)) / 2; }
static double pick(Rng &r, std::vector<double> v) { return v[r.next() % v.size()]; }

/// Edges parallel to z, or those at the greatest height.
static TopoDS_Shape softer(const TopoDS_Shape &s, double r, bool upright, bool cutOff, double z = 0) {
  std::vector<int> es;
  IMap m;
  TopExp::MapShapes(s, TopAbs_EDGE, m);
  for (int i = 1; i <= m.Extent(); ++i) {
    TopoDS_Edge e = TopoDS::Edge(m(i));
    if (BRep_Tool::Degenerated(e)) continue;
    BRepAdaptor_Curve c(e);
    gp_Pnt p;
    gp_Vec d;
    c.D1((c.FirstParameter() + c.LastParameter()) / 2, p, d);
    if (upright ? c.GetType() == GeomAbs_Line && std::abs(gp_Dir(d).Z()) > 0.999 : std::abs(p.Z() - z) < 1e-6 && std::abs(gp_Dir(d).Z()) < 1e-3) es.push_back(i);
  }
  if (es.empty()) return s;
  return cutOff ? chamfer(s, r, es) : fillet(s, r, es);
}

static TopoDS_Shape plate(Rng &r) {
  double a = half(r, 15, 30), b = half(r, 10, 20), h = half(r, 3, 8);
  TopoDS_Shape s = drawn(roundRect(a, b, pick(r, {0, 0, 2, 3, 5})), h);
  for (int i = 0, n = int(r.next() % 4); i < n; ++i) {
    double x = half(r, -a + 6, a - 6), y = half(r, -b + 5, b - 5), t = half(r, 1.5, 3);
    switch (r.next() % 6) {
    case 0: s = cut(s, cyl(x, y, -1, t, h + 2)); break;
    case 1: s = cut(cut(s, cyl(x, y, -1, t, h + 2)), cyl(x, y, h / 2, t + 1.5, h)); break;
    case 2: s = cut(cut(s, cyl(x, y, -1, t, h + 2)), BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(x, y, h - 1.5), gp_Dir(0, 0, 1)), t, t + 1.5, 1.5).Shape()); break;
    case 3: s = fuse(s, cyl(x, y, h / 2, t + 1.5, h + 5)); s = cut(s, cyl(x, y, h / 2, t, h + 9)); break;
    case 4: s = fuse(s, box(x - 1, -b, h / 2, 2, 2 * b, h / 2 + half(r, 3, 7))); break;
    default: s = cut(s, moved(drawn(roundRect(5, t, t), h + 2), x, y, -1)); break;
    }
  }
  if (r.next() % 4 == 0) s = softer(s, pick(r, {0.5, 1}), false, r.next() % 2, h);
  return s;
}
static TopoDS_Shape housing(Rng &r) {
  double a = half(r, 12, 25), b = half(r, 10, 15), h = half(r, 8, 20), R = pick(r, {2, 3, 4, 6}), t = pick(r, {1, 1.5, 2});
  TopoDS_Shape s = drawn(roundRect(a, b, R), h);
  if (r.next() % 2) s = softer(s, pick(r, {1, 1.5, 0.75}) * (R > 2 ? 1 : 0.5), false, r.next() % 3 == 0, 0);
  int how = int(r.next() % 4);
  if (how) s = cut(s, drawn(roundRect(a - t, b - t, how == 1 ? R - t : how == 2 ? 0 : R), h, t));
  if (r.next() % 2) s = cut(s, cyl(-a - 1, 0, h / 2 + 1, half(r, 1, 2.5), 2 * a + 2, gp_Dir(1, 0, 0)));
  if (how && r.next() % 2) s = one(raw(s, cyl(a - 5, b - 5, t / 2, 2, h - 3)));
  return s;
}
/// A letter: straight lines, arcs and splines, with holes.
static TopoDS_Shape letter(Rng &r) {
  double h = pick(r, {0.5, 1, 2, 3});
  auto P = [](double x, double y) { return gp_Pnt(x, y, 0); };
  TopoDS_Shape s;
  switch (r.next() % 5) {
  case 0: {  // D
    BRepBuilderAPI_MakeWire w(seg(P(0, 10), P(0, 0)), seg(P(0, 0), P(3, 0)));
    w.Add(splineEdge({P(3, 0), P(6.5, 1.5), P(8, 5), P(6.5, 8.5), P(3, 10)}, false));
    w.Add(seg(P(3, 10), P(0, 10)));
    BRepBuilderAPI_MakeWire q(seg(P(1.5, 8.5), P(1.5, 1.5)), seg(P(1.5, 1.5), P(3, 1.5)));
    q.Add(splineEdge({P(3, 1.5), P(5.5, 2.7), P(6.4, 5), P(5.5, 7.3), P(3, 8.5)}, false));
    q.Add(seg(P(3, 8.5), P(1.5, 8.5)));
    s = cut(drawn(w.Wire(), h), drawn(q.Wire(), h + 2, -1));
    break;
  }
  case 1: {  // O
    s = cut(drawn(BRepBuilderAPI_MakeWire(splineEdge({P(4, 0), P(7.6, 2), P(8, 5), P(7.6, 8), P(4, 10), P(0.4, 8), P(0, 5), P(0.4, 2)}, true)).Wire(), h),
            drawn(BRepBuilderAPI_MakeWire(splineEdge({P(4, 1.6), P(6, 2.6), P(6.4, 5), P(6, 7.4), P(4, 8.4), P(2, 7.4), P(1.6, 5), P(2, 2.6)}, true)).Wire(), h + 2, -1));
    break;
  }
  case 2: {  // S
    BRepBuilderAPI_MakeWire w(splineEdge({P(1, 1.5), P(4, 0), P(7, 2.5), P(4.5, 5.5), P(2.5, 7.3), P(4, 8.6), P(6.3, 7.8)}, false));
    w.Add(seg(P(6.3, 7.8), P(7, 9)));
    w.Add(splineEdge({P(7, 9), P(4, 10), P(1, 7.4), P(3.5, 4.4), P(5.4, 2.6), P(4, 1.4), P(1.7, 2.7)}, false));
    w.Add(seg(P(1.7, 2.7), P(1, 1.5)));
    s = drawn(w.Wire(), h);
    break;
  }
  case 3: {  // A
    s = cut(drawn(polygonWire({P(0, 0), P(1.6, 0), P(2.4, 2.6), P(5.6, 2.6), P(6.4, 0), P(8, 0), P(4.8, 10), P(3.2, 10)}), h),
            drawn(polygonWire({P(2.9, 4), P(5.1, 4), P(4, 8.2)}), h + 2, -1));
    break;
  }
  default: {  // e, with a bowl of arcs
    s = cut(cyl(5, 5, 0, 5, h), cyl(5, 5, -1, 3.5, h + 2));
    s = fuse(s, box(1, 4.4, 0, 8, 1.2, h));
    s = cut(s, box(5, 2.5, -1, 6, 1.9, h + 2));
    break;
  }
  }
  if (r.next() % 2) return s;
  TopoDS_Shape base = box(-3, -3, -4, 15, 16, 4);
  return r.next() % 2 ? one(raw(base, s)) : cut(base, moved(s, 0, 0, -h / 2));
}
/// Round bodies that touch planes or each other along a line, in one plane with others, or from inside.
static TopoDS_Shape touching(Rng &r) {
  double R = half(r, 3, 6), h = half(r, 4, 10);
  bool joined = r.next() % 2;
  auto f = [&](const TopoDS_Shape &a, const TopoDS_Shape &b) { return joined ? one(raw(a, b)) : raw(a, b); };
  switch (r.next() % 12) {
  case 0: return f(f(box(-8, -R, 0, 16, 2 * R, h), cyl(8, 0, 0, R, h)), cyl(-8, 0, 0, R, h));
  case 1: return f(cyl(0, 0, 0, R, h), cyl(0, 0, h, R, h / 2));
  case 2: return f(cyl(0, 0, 0, R, h), BRepPrimAPI_MakeSphere(gp_Pnt(0, 0, h), R).Shape());
  case 3: return f(BRepPrimAPI_MakeCone(R + 2, R, h).Shape(), cyl(0, 0, h, R, h / 2));
  case 4: return f(cyl(0, 0, 0, R, h), cyl(R / 2, 0, 0, R / 2, h + 3));  // One cylinder touches the other from inside.
  case 5: return cut(cyl(0, 0, 0, R, h), cyl(R / 2, 0, h / 2, R / 2, h));
  case 6: return f(box(-10, -10, 0, 20, 20, 5), cyl(10 - R, 0, 5, R, h));
  case 7: return cut(box(-10, -10, 0, 20, 20, 8), cyl(10 - R, 0, 3, R, h));
  case 8: return f(box(0, 0, 0, 10, 10, h), box(10, 0, 0, 10, 10, h));
  case 9: return f(cyl(0, 0, 0, R, h, gp_Dir(1, 0, 0)), cyl(h / 2, 0, 0, R, h));
  case 10: return f(box(0, 0, 0, 10, 10, 5), prism({{0, 0, 5}, {10, 0, 5}, {10, 3, 9}, {0, 3, 9}, {0, 0, 5}}, gp_Vec(0, 7, 0)));
  default: return f(BRepPrimAPI_MakeTorus(8, R / 2).Shape(), cyl(0, 0, -R / 2, 8, R));
  }
}
/// Bores and slots that run over seams and poles.
static TopoDS_Shape overSeams(Rng &r) {
  double a = pick(r, {0, 0, 1e-3, 0.4, M_PI, M_PI / 2});
  gp_Ax2 ax(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), gp_Dir(std::cos(a), std::sin(a), 0));
  TopoDS_Shape s;
  switch (r.next() % 5) {
  case 0: s = BRepPrimAPI_MakeSphere(ax, 9).Shape(); break;
  case 1: s = BRepPrimAPI_MakeCylinder(ax, 8, 14).Shape(); break;
  case 2: s = BRepPrimAPI_MakeTorus(ax, 9, 4).Shape(); break;
  case 3: s = BRepPrimAPI_MakeCone(ax, 9, 0, 16).Shape(); break;
  default: s = BRepPrimAPI_MakeSphere(ax, 9, -1.1, M_PI / 2).Shape(); break;
  }
  switch (r.next() % 5) {
  case 0: return cut(s, cyl(-20, 0, pick(r, {0, 5, 3}), pick(r, {1.5, 2, 3}), 40, gp_Dir(1, 0, 0)));
  case 1: return cut(s, cyl(pick(r, {0, 1, 2}), 0, -20, pick(r, {1, 2, 2.5}), 40));
  case 2: return cut(s, box(pick(r, {0, 3, -2}), pick(r, {0, -2, -20}), -20, 20, pick(r, {4, 20}), 40));
  case 3: return cut(s, box(-20, -20, pick(r, {5, 6, -30}), 40, 40, 25));
  default: return one(raw(s, cyl(0, 0, 0, pick(r, {2, 3}), 20, gp_Dir(1, 0, pick(r, {0, 0.3})))));
  }
}
static TopoDS_Shape splines(Rng &r) {
  int n = 5 + int(r.next() % 4);
  switch (r.next() % 6) {
  case 0: return drawn(BRepBuilderAPI_MakeWire(splineEdge(star(r, n, 7, 10), true)).Wire(), half(r, 3, 10));
  case 1: {  // Turned from a spline, closed by plane faces.
    std::vector<gp_Pnt> p;
    for (int i = 0; i < 5; ++i) p.push_back(gp_Pnt(r.uniform(5, 9), 0, 3.0 * i));
    BRepBuilderAPI_MakeWire w(seg({0, 0, 0}, p[0]), splineEdge(p, false), seg(p[4], {0, 0, 12}), seg({0, 0, 12}, {0, 0, 0}));
    return BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeFace(w.Wire(), true).Face(), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), r.next() % 2 ? 2 * M_PI : r.uniform(1, 5)).Shape();
  }
  case 2: return nurbs(r.next() % 2 ? housing(r) : touching(r));
  case 3: {  // A loft of outlines with splines.
    TopoDS_Wire a = BRepBuilderAPI_MakeWire(splineEdge(star(r, 6, 6, 8), true)).Wire();
    return loft({a, TopoDS::Wire(moved(BRepBuilderAPI_MakeWire(splineEdge(star(r, 6, 6, 8), true)).Wire(), 0, 0, 8))}, true, r.next() % 2);
  }
  case 4: return loft({square(0, 8), square(6, 8, 0.4), square(12, 8, 0.8)}, true, r.next() % 2);  // Twisted.
  default: {  // A cushion: a plate under a bent surface.
    NCollection_Array2<gp_Pnt> p(1, 4, 1, 4);
    for (int i = 1; i <= 4; ++i)
      for (int j = 1; j <= 4; ++j) p(i, j) = gp_Pnt(8.0 * i - 20, 8.0 * j - 20, r.uniform(6, 10));
    NCollection_Array1<double> k(1, 2);
    NCollection_Array1<int> m(1, 2);
    k(1) = 0, k(2) = 1, m(1) = m(2) = 4;
    TopoDS_Face f = BRepBuilderAPI_MakeFace(new Geom_BSplineSurface(p, k, k, m, m, 3, 3), 1e-7).Face();
    return cut(box(-9, -8, 0, 18, 16, 4), moved(BRepPrimAPI_MakePrism(f, gp_Vec(0, 0, 20)).Shape(), 0, 0, -5.5));
  }
  }
}
/// A rod with a groove or a ridge along a helix.
static TopoDS_Shape thread(Rng &r) {
  double R = 5, p = pick(r, {1.5, 2, 3}), turns = pick(r, {1, 2.3});
  occ::handle<Geom_CylindricalSurface> c = new Geom_CylindricalSurface(gp_Ax3(gp_Pnt(0, 0, 3), gp_Dir(0, 0, 1)), R);
  gp_Pnt2d a(0, 0), b(2 * M_PI * turns, p * turns);
  TopoDS_Edge e = BRepBuilderAPI_MakeEdge(GCE2d_MakeSegment(a, b).Value(), c).Edge();
  BRepLib::BuildCurves3d(e);
  BRepOffsetAPI_MakePipeShell m(BRepBuilderAPI_MakeWire(e).Wire());
  m.SetMode(gp_Dir(0, 0, 1));
  double q = p * 0.3;
  m.Add(polygonWire({{R - 0.6, 0, 3 - q / 2}, {R + 0.6, 0, 3 - q}, {R + 0.6, 0, 3 + q}, {R - 0.6, 0, 3 + q / 2}}));
  m.Build();
  m.MakeSolid();
  TopoDS_Shape rod = cyl(0, 0, 0, R, 6 + p * turns);
  return r.next() % 2 ? cut(rod, m.Shape()) : raw(rod, m.Shape());
}
/// Outlines whose corners are almost straight or whose sides are very short.
static TopoDS_Shape nearlyFlat(Rng &r) {
  double e = pick(r, {1e-4, 1e-3, 1e-2, 0.05, 0.3});
  switch (r.next() % 4) {
  case 0: return prism({{0, 0, 0}, {10, -e, 0}, {20, 0, 0}, {20, 10, 0}, {0, 10, 0}}, gp_Vec(0, 0, 6));
  case 1: return prism({{0, 0, 0}, {10, e, 0}, {20, 0, 0}, {20, 10, 0}, {0, 10, 0}}, gp_Vec(0, 0, 6));
  case 2: return prism({{0, 0, 0}, {20, 0, 0}, {20, 10, 0}, {20 - e, 10 + e, 0}, {0, 10 + e, 0}}, gp_Vec(0, 0, 6));
  default: return prism({{0, 0, 0}, {20, 0, 0}, {20, 10, 0}, {10, 10, 0}, {10, 10 + e, 0}, {0, 10 + e, 0}}, gp_Vec(0, 0, 6));
  }
}
static TopoDS_Shape mirrored(const TopoDS_Shape &s, Rng &r) {
  gp_Trsf t;
  switch (r.next() % 3) {
  case 0: t.SetMirror(gp_Ax2(gp_Pnt(1, 2, 3), gp_Dir(1, 0, 0))); break;
  case 1: t.SetMirror(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(1, 2, 2))); break;
  default: t.SetMirror(gp_Pnt(0, 0, 0)); break;
  }
  return BRepBuilderAPI_Transform(s, t, r.next() % 2).Shape();
}
static TopoDS_Shape scaled(const TopoDS_Shape &s, double k) {
  gp_Trsf t;
  t.SetScale(gp_Pnt(0, 0, 0), k);
  return BRepBuilderAPI_Transform(s, t, true).Shape();
}
static TopoDS_Shape checkBody(Rng &r, int kind, double &size) {
  size = 1;
  switch (kind) {
  case 0: return plate(r);
  case 1: return housing(r);
  case 2: return letter(r);
  case 3: return touching(r);
  case 4: return overSeams(r);
  case 5: return splines(r);
  case 6: return nearlyFlat(r);
  case 7: return checkBody(r, int(r.next() % 6), size);
  case 8: {
    TopoDS_Shape s = mirrored(checkBody(r, int(r.next() % 6), size), r);
    return s;
  }
  case 9: {
    TopoDS_Shape s = checkBody(r, int(r.next() % 5), size);
    size = pick(r, {1e-2, 0.05, 50, 1000});
    return scaled(s, size);
  }
  case 10: {
    TopoDS_Shape s = checkBody(r, int(r.next() % 6), size);
    if (r.next() % 3 == 0) return s.Reversed();
    int nf = count(s, TopAbs_FACE);
    std::vector<int> out;
    for (int i = 0, n = 1 + int(r.next() % 2); i < n; ++i) out.push_back(1 + int(r.next() % nf));
    TopoDS_Shape o = withoutFaces(s, out);
    return r.next() % 2 ? o : o.Reversed();
  }
  case 11: return r.next() % 2 ? thread(r) : raw(plate(r), overSeams(r));
  case 13: {  // Turned from an outline that touches the axis: poles on surfaces of revolution.
    double a = r.uniform(4, 9), b = r.uniform(3, 9), c = r.uniform(1, 6);
    BRepBuilderAPI_MakeWire w(splineEdge({{0, 0, -b}, {a * 0.7, 0, -b * 0.6}, {a, 0, 0}, {a * r.uniform(0.4, 0.8), 0, c * 0.7}, {0, 0, c}}, false), seg({0, 0, c}, {0, 0, -b}));
    return BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeFace(w.Wire(), true).Face(), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), r.next() % 2 ? 2 * M_PI : r.uniform(1, 5)).Shape();
  }
  case 14: {  // An ellipsoid, or a part of one.
    gp_GTrsf g;
    g.SetValue(1, 1, r.uniform(0.6, 1.5));
    g.SetValue(2, 2, r.uniform(0.6, 1.5));
    TopoDS_Shape b = BRepBuilderAPI_GTransform(BRepPrimAPI_MakeSphere(gp_Pnt(0, 0, 0), 7, -M_PI / 2, r.next() % 2 ? M_PI / 2 : 0.4, r.next() % 2 ? 2 * M_PI : 2).Shape(), g, true).Shape();
    return r.next() % 3 ? b : cut(b, box(1, -20, -20, 30, 40, 40));
  }
  case 15: {  // A loft that ends in a point.
    BRepOffsetAPI_ThruSections t(true, r.next() % 2);
    if (r.next() % 3 == 0) t.AddVertex(BRepBuilderAPI_MakeVertex(gp_Pnt(0, 0, -5)).Vertex());
    bool round = r.next() % 2;
    t.AddWire(round ? circle(0, 6) : square(0, 6));
    if (r.next() % 2) t.AddWire(round ? circle(4, 5, 0.5) : square(4, 5, 0.2));
    t.AddVertex(BRepBuilderAPI_MakeVertex(gp_Pnt(half(r, -2, 2), 0, 9)).Vertex());
    t.Build();
    return t.Shape();
  }
  case 16: {
    TopoDS_Shape b = r.next() % 2 ? BRepPrimAPI_MakeCone(6, 0, 9, r.next() % 2 ? 2 * M_PI : 2).Shape() : BRepPrimAPI_MakeSphere(gp_Pnt(0, 0, 0), 7, r.next() % 2 ? -M_PI / 2 : 0, M_PI / 2, r.next() % 2 ? 2 * M_PI : 2.5).Shape();
    return r.next() % 2 ? nurbs(b) : nurbs(fuse(b, cyl(0, 0, -4, r.next() % 2 ? 6 : 3, 4)));
  }
  case 17: {  // Four-sided pieces of degree 1 to 3 that meet along lines: a tent, open below, and pieces with a pole.
    double h = r.uniform(1, 6);
    int d = 1 + int(r.next() % 3);
    auto piece = [&](gp_Pnt a, gp_Pnt b, gp_Pnt c, gp_Pnt e, double bulge) {
      NCollection_Array2<gp_Pnt> p(1, d + 1, 1, d + 1);
      for (int i = 0; i <= d; ++i)
        for (int j = 0; j <= d; ++j) {
          double u = double(i) / d, v = double(j) / d;
          gp_XYZ q = a.XYZ() * (1 - u) * (1 - v) + b.XYZ() * u * (1 - v) + c.XYZ() * u * v + e.XYZ() * (1 - u) * v;
          if (i && i < d && j && j < d) q.SetZ(q.Z() + bulge);
          p(i + 1, j + 1) = q;
        }
      return TopoDS_Shape(BRepBuilderAPI_MakeFace(new Geom_BezierSurface(p), 1e-7).Face());
    };
    gp_Pnt a(-6, -5, 0), b(6, -5, 0), c(6, 5, 0), e(-6, 5, 0), top(0, 0, h);
    if (r.next() % 2) return sewn({piece(a, b, top, top, h / 2), piece(b, c, top, top, h / 2), piece(c, e, top, top, h / 2), piece(e, a, top, top, h / 2)});
    gp_Pnt f(-6, 0, h), g(6, 0, h);
    return sewn({piece(a, b, g, f, h), piece(f, g, c, e, h)});
  }
  case 18: {  // A tube of a spline round a bent line, with and without ends.
    TopoDS_Wire path = BRepBuilderAPI_MakeWire(splineEdge({{0, 0, 0}, {2, 0, 6}, {-1, 2, 12}, {0, 0, 18}}, false)).Wire();
    BRepOffsetAPI_MakePipeShell m(path);
    m.Add(r.next() % 2 ? circle(0, 2) : square(0, 2.5), false, true);
    m.Build();
    if (r.next() % 3) m.MakeSolid();
    return m.Shape();
  }
  case 19: return mirrored(checkBody(r, 13 + int(r.next() % 6), size), r);
  default: {
    // One curved face alone.
    TopoDS_Shape s = checkBody(r, int(r.next() % 6), size);
    IMap m;
    TopExp::MapShapes(s, TopAbs_FACE, m);
    return m(1 + int(r.next() % m.Extent()));
  }
  }
}
static std::vector<Run> checkRuns(const TopoDS_Shape &s, Rng &r, double size) {
  int nf = count(s, TopAbs_FACE);
  auto faces = [&](int n) {
    std::set<int> c;
    for (int i = 0; i < n; ++i) c.insert(1 + int(r.next() % nf));
    return std::vector<int>(c.begin(), c.end());
  };
  auto any = [&](std::vector<double> v) { return size * v[r.next() % v.size()]; };
  bool open = count(s, TopAbs_SOLID) == 0;
  std::vector<Run> rs;
  rs.push_back({-any({0.5, 1, 1.2, 2}), 0, 0, 0, 0, faces(1), {}});
  rs.push_back({-any({0.3, 0.8, 1.5}), 0, 0, 0, 0, faces(2), {}});
  rs.push_back({any({0.5, 1, 2}), 0, 0, 0, 0, faces(1), {}});
  rs.push_back({any({0.1, 0.2, 0.75, 3}), 0, 0, 0, 0, {}, {}});
  rs.push_back({-any({0.1, 0.4, 1}), 0, 0, 0, 0, {}, {}});
  if (open) rs.push_back({any({0.5, -0.5, 1}), 0, 0, 1, 0, {}, {}});
  for (int i = 0; i < 5; ++i) {
    Run q;
    q.o = any({1, -1, 0.3, -0.3, 2.5, -2.5, 0.05});
    q.j = int(r.next() % 3);
    q.i = int(r.next() % 2);
    q.t = int(r.next() % 3 == 0);
    q.r = int(r.next() % 2);
    q.c = faces(int(r.next() % 3));
    for (int k = int(r.next() % 3); k > 0; --k) {
      double o[] = {2, 0.5, -1, 0};
      q.f.push_back({1 + int(r.next() % nf), q.o * o[r.next() % 4]});
    }
    rs.push_back(q);
  }
  return rs;
}

/// OCCT writes words of its own while it rounds edges: nothing of them goes into the answers while this lives.
struct Quiet {
  int out;
  Quiet() {
    std::fflush(stdout);
    out = dup(1);
    if (!std::freopen("/dev/null", "w", stdout)) std::abort();
  }
  ~Quiet() {
    std::cout.flush();
    std::fflush(stdout);
    dup2(out, 1);
    close(out);
  }
};
/// The body with the number `i`: its name, its text and its size.
static bool numbered(int i, Body &b, double &size) {
  Quiet quiet;
  const int kind = i < 10000 ? i % 13 : 13 + i % 7;  // The numbers from 10000 on are bodies with poles.
  if (oracle::tooSlow([&] { Rng r(91000 + i); double z; checkBody(r, kind, z); }, 10)) return false;
  Rng r(91000 + i);
  TopoDS_Shape s;
  try {
    s = checkBody(r, kind, size);
    if (!s.IsNull() && r.next() % 4 == 0) s = r.next() % 2 ? rotated(moved(s, 3, -4, 5), gp_Dir(1, 2, 3), 0.7) : s.Moved(moved(s, 3, -4, 5, 0.7).Location());
  } catch (const Standard_Failure &) {
    return false;
  }
  if (s.IsNull() || count(s, TopAbs_FACE) == 0 || !BRepCheck_Analyzer(s).IsValid()) return false;
  b.name = "k" + std::to_string(kind) + "_" + std::to_string(i);
  b.s = roundTrip(s, b.text);
  return true;
}

int main(int argc, char **argv) {
  oracle::Out out;
  out.begin("offset3d_check");
  for (int i = argc > 2 ? std::atoi(argv[1]) : 0, last = argc > 2 ? std::atoi(argv[2]) : 129; i <= last; ++i) {
    Body b;
    double size = 1;
    if (!numbered(i, b, size)) continue;
    Rng q(17 * i + 5);
    std::string c;
    {
      Quiet quiet;
      c = caseOf(b.name, b.text, checkRuns(b.s, q, size));
    }
    out.case_(c);
    std::fflush(stdout);
  }
  out.end();
}
