// BRepOffset_MakeOffset on random bodies of other kinds than offset3d_check: enclosures with bosses and ribs, gears,
// letters on round bodies, pipes, drafted bodies, results of offsets, bodies with voids and inner parts, sheets, plates
// with bores that touch, copies at other places, coils, conic borders, bodies far away from the origin,
// from the number 20000 on bores beside seams, faces that are parts of spline surfaces and slanted prisms, from 30000 on
// spline faces that fold. The offsets are
// often sizes of the body itself, the tolerance, the mode and the use of one object for two calls vary. Written like
// offset3d_make. Arguments: the first and the last number of the bodies.
#include "offset3d_planar.hxx"
#define main offset3d_check_main
#include "offset3d_check.cpp"
#undef main

#include <BRepAlgoAPI_BuilderAlgo.hxx>
#include <BRepAlgoAPI_Splitter.hxx>
#include <BRepOffsetAPI_DraftAngle.hxx>
#include <BRepOffsetAPI_MakeOffsetShape.hxx>
#include <BRepOffsetAPI_MakePipe.hxx>
#include <BRepOffsetAPI_MakeThickSolid.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_Hyperbola.hxx>
#include <Geom_Parabola.hxx>
#include <gp_Elips.hxx>
#include <gp_Hypr.hxx>
#include <gp_Parab.hxx>

/// A body and sizes of its own that are tried as offsets.
struct Sized {
  TopoDS_Shape s;
  std::vector<double> sizes;
  bool sheet = false;
};
static gp_Pnt at(double x, double y, double z = 0) { return gp_Pnt(x, y, z); }
static TopoDS_Face faceOf(const TopoDS_Wire &w) { return BRepBuilderAPI_MakeFace(w, true).Face(); }

static Sized enclosure(Rng &r) {
  double a = half(r, 15, 30), b = half(r, 12, 20), h = half(r, 8, 18), R = pick(r, {1, 2, 3, 5}), t = pick(r, {1, 1.6, 2, 2.4});
  TopoDS_Shape s = cut(drawn(roundRect(a, b, R), h), drawn(roundRect(a - t, b - t, R > t ? R - t : 0), h, t));
  double q = pick(r, {2, 2.5, 3}), in = pick(r, {0, 0.3, 1});
  int n = int(r.next() % 3);
  // Bosses in the corners touch the walls, stand free or go into them.
  for (int i = 0; i < 2 * n; ++i) {
    double x = (i % 2 ? 1 : -1) * (a - t - q - in), y = (i / 2 % 2 ? 1 : -1) * (b - t - q - in);
    s = r.next() % 2 ? fuse(s, cyl(x, y, t / 2, q, h - t / 2 - 2)) : raw(s, cyl(x, y, t, q, h - t - 2));
    s = cut(s, cyl(x, y, t, q / 2, h));
  }
  if (r.next() % 2) s = fuse(s, box(-a + t / 2, half(r, -4, 4), t / 2, 2 * a - t, t / 2, pick(r, {2, h - t / 2 - 1})));
  if (r.next() % 3 == 0) s = cut(s, box(a - 2 * t, -4, h / 2, 4 * t, 8, 3));
  if (r.next() % 3 == 0) s = cut(s, drawn(roundRect(a - t / 2, b - t / 2, R > t / 2 ? R - t / 2 : 0), 2, h - 1));
  return {s, {t, t / 2, q, q / 2, R, R - t}};
}
static Sized gear(Rng &r) {
  int z = 6 + int(r.next() % 7);
  double R = 10, d = pick(r, {1.5, 2, 3}), h = half(r, 2, 6), w = M_PI / z;
  auto P = [&](double q, double a) { return at(q * std::cos(a), q * std::sin(a)); };
  BRepBuilderAPI_MakeWire m;
  bool round = r.next() % 2;
  for (int i = 0; i < z; ++i) {
    double a = 2 * w * i;
    m.Add(round ? arc3(P(R - d, a - 0.6 * w), P(R - d, a), P(R - d, a + 0.4 * w)) : seg(P(R - d, a - 0.6 * w), P(R - d, a + 0.4 * w)));
    if (round && i % 2) m.Add(splineEdge({P(R - d, a + 0.4 * w), P(R - d / 2, a + 0.55 * w), P(R, a + 0.8 * w)}, false));
    else m.Add(seg(P(R - d, a + 0.4 * w), P(R, a + 0.8 * w)));
    m.Add(round ? arc3(P(R, a + 0.8 * w), P(R, a + w), P(R, a + 1.2 * w)) : seg(P(R, a + 0.8 * w), P(R, a + 1.2 * w)));
    m.Add(seg(P(R, a + 1.2 * w), P(R - d, a + 1.4 * w)));
  }
  TopoDS_Shape s = drawn(m.Wire(), h);
  double q = pick(r, {2, 3, 4});
  if (r.next() % 2) s = cut(s, cyl(0, 0, -1, q, h + 2));
  if (r.next() % 3 == 0) s = cut(s, box(-1, 0, -1, 2, q + 1.2, h + 2));
  if (r.next() % 3 == 0) s = one(raw(s, cyl(0, 0, h, q + 1.5, 3)));
  return {s, {h, h / 2, d, 0.2 * R * w}};
}
/// A letter raised on a round rod, or cut into it.
static Sized label(Rng &r) {
  double R = pick(r, {8, 12, 20}), t = pick(r, {0.4, 0.8, 1.5});
  TopoDS_Shape l;
  do l = letter(r); while (count(l, TopAbs_FACE) > 40);
  gp_Trsf k;
  k.SetTransformation(gp_Ax3(gp_Pnt(-4, 0, 5), gp_Dir(0, -1, 0), gp_Dir(1, 0, 0)), gp_Ax3());
  k.Invert();
  gp_Trsf z;
  z.SetScaleFactor(0.8);
  TopoDS_Shape stamp = moved(BRepBuilderAPI_Transform(l, k * z, true).Shape(), 0, -R + t, 0);
  TopoDS_Shape rod = r.next() % 4 ? cyl(0, 0, 0, R, 20) : BRepPrimAPI_MakeCone(R + 1, R - 2, 20).Shape();
  if (r.next() % 2) return {cut(rod, stamp), {t, 1}};
  TopoDS_Shape grown = BRepAlgoAPI_Common(stamp, cyl(0, 0, 0, R + t, 20)).Shape();
  return {one(raw(rod, grown)), {t, 1}};
}
/// A tube round a path of lines and arcs.
static Sized pipe(Rng &r) {
  double q = pick(r, {1, 2, 3}), R = q * pick(r, {1, 1.2, 2, 4}), a = pick(r, {M_PI / 2, M_PI / 3, M_PI});
  gp_Pnt e(R - R * std::cos(a), 0, 8 + R * std::sin(a)), mid(R - R * std::cos(a / 2), 0, 8 + R * std::sin(a / 2));
  BRepBuilderAPI_MakeWire w(seg(at(0, 0), at(0, 0, 8)), arc3(at(0, 0, 8), mid, e));
  if (r.next() % 2) w.Add(seg(e, e.Translated(gp_Vec(std::sin(a), 0, std::cos(a)) * 6)));
  auto along = [&](double d) {
    TopoDS_Shape p = r.next() % 3 ? TopoDS_Shape(faceOf(circle(0, d))) : TopoDS_Shape(faceOf(roundRect(d, d * 0.7, 0)));
    return BRepOffsetAPI_MakePipe(w.Wire(), p).Shape();
  };
  TopoDS_Shape s = along(q);
  if (r.next() % 2) s = cut(s, along(q * 0.6));
  if (r.next() % 3 == 0) s = one(raw(s, cyl(0, 0, -2, q + 2, 2)));
  return {s, {q, q * 0.4, q * 0.6, R, R - q}};
}
static Sized drafted(Rng &r) {
  double a = half(r, 8, 15), b = half(r, 6, 12), h = half(r, 5, 12), R = pick(r, {0, 2, 3});
  TopoDS_Shape s = drawn(roundRect(a, b, R), h);
  if (r.next() % 2) s = cut(s, cyl(0, 0, -1, 3, h + 2));
  BRepOffsetAPI_DraftAngle d(s);
  double angle = pick(r, {0.02, 0.05, 0.15, -0.05});
  gp_Pln neutral(gp_Pnt(0, 0, r.next() % 2 ? 0 : h / 2), gp_Dir(0, 0, 1));
  for (TopExp_Explorer x(s, TopAbs_FACE); x.More(); x.Next()) {
    BRepAdaptor_Surface f(TopoDS::Face(x.Current()));
    bool side = f.GetType() == GeomAbs_Cylinder || (f.GetType() == GeomAbs_Plane && std::abs(f.Plane().Axis().Direction().Z()) < 1e-6);
    if (side) d.Add(TopoDS::Face(x.Current()), gp_Dir(0, 0, 1), angle, neutral);
    if (!d.AddDone()) return {TopoDS_Shape(), {}};
  }
  d.Build();
  TopoDS_Shape q = d.Shape();
  if (r.next() % 3 == 0) q = softer(q, 0.5, false, r.next() % 2, h);
  return {q, {R, 1, h}};
}
/// The result of an offset or a hollowed body, as a body.
static Sized again(Rng &r) {
  double size = 1, d = pick(r, {0.5, 1, 1.5});
  static const int kinds[] = {0, 1, 3, 4, 5, 13, 14};
  TopoDS_Shape s = checkBody(r, kinds[r.next() % 7], size);
  if (count(s, TopAbs_FACE) > 30) return {TopoDS_Shape(), {}};
  if (r.next() % 3) {
    BRepOffsetAPI_MakeOffsetShape m;
    m.PerformByJoin(s, r.next() % 3 ? d : -d, 1e-3, BRepOffset_Skin, false, false, r.next() % 3 ? GeomAbs_Arc : GeomAbs_Intersection);
    return {m.IsDone() ? m.Shape() : TopoDS_Shape(), {d, 2 * d, d / 2}};
  }
  List l;
  IMap m;
  TopExp::MapShapes(s, TopAbs_FACE, m);
  l.Append(m(1 + int(r.next() % m.Extent())));
  BRepOffsetAPI_MakeThickSolid t;
  t.MakeThickSolidByJoin(s, l, r.next() % 4 ? -d : d, 1e-3);
  return {t.IsDone() ? t.Shape() : TopoDS_Shape(), {d, d / 2, d / 4}};
}
/// Voids, cells beside each other, faces, edges and vertices inside of a solid or a face.
static Sized inner(Rng &r) {
  TopoDS_Shape b = box(0, 0, 0, 20, 16, 12);
  BRep_Builder B;
  switch (r.next() % 7) {
  case 0: return {cut(b, box(4, 4, 4, pick(r, {3, 8}), 5, 4)), {1.5, 2, 4}};
  case 1: return {cut(cut(b, BRepPrimAPI_MakeSphere(gp_Pnt(6, 8, 6), 3).Shape()), cyl(14, 8, 3, 2, 6)), {2, 3, 1}};
  case 2: {  // Cells of one body, cut by planes: they share faces.
    BRepAlgoAPI_Splitter sp;
    List a, t;
    a.Append(b);
    t.Append(BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(half(r, 5, 15), 0, 0), gp_Dir(1, 0, pick(r, {0, 0.3}))), -50, 50, -50, 50).Face());
    if (r.next() % 2) t.Append(BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(0, 0, 6), gp_Dir(0, 0, 1)), -50, 50, -50, 50).Face());
    sp.SetArguments(a);
    sp.SetTools(t);
    sp.Build();
    return {sp.Shape(), {1, 3, 6}};
  }
  case 3: {  // A line drawn on a face, which cuts it or ends in it.
    BRepAlgoAPI_BuilderAlgo g;
    List a;
    a.Append(b);
    double to = pick(r, {20, 20, 11});
    a.Append(seg(at(0, 5, 12), at(to, pick(r, {5, 9}), 12)));
    if (r.next() % 2) a.Append(BRepBuilderAPI_MakeVertex(at(3, 11, 12)).Vertex());
    g.SetArguments(a);
    g.Build();
    for (TopExp_Explorer x(g.Shape(), TopAbs_SOLID); x.More(); x.Next()) return {x.Current(), {1, 2, 5}};
    return {TopoDS_Shape(), {}};
  }
  case 4: {  // An edge or a vertex inside of a face or of the solid.
    TopoDS_Shape c = BRepBuilderAPI_Copy(b).Shape();
    TopExp_Explorer x(c, r.next() % 2 ? TopAbs_SOLID : TopAbs_FACE);
    TopoDS_Shape q = x.Current();
    q.Free(true);
    TopoDS_Shape e = r.next() % 2 ? TopoDS_Shape(seg(at(0, 4, 4), at(0, 9, 7))) : TopoDS_Shape(BRepBuilderAPI_MakeVertex(at(0, 5, 5)).Vertex());
    if (q.ShapeType() == TopAbs_FACE && e.ShapeType() == TopAbs_EDGE) {
      e = BRepBuilderAPI_MakeWire(TopoDS::Edge(e)).Wire();
      TopoDS_Iterator i(e);
      BRepLib::BuildCurves3d(c);
    }
    B.Add(q, e.Oriented(TopAbs_INTERNAL));
    return {c, {1, 2}};
  }
  case 5: {  // Bodies that touch at a face, an edge or a corner, not fused.
    TopoDS_Shape o = pick(r, {0, 1}) > 0 ? box(20, 0, 0, 10, 16, 12) : pick(r, {0, 1}) > 0 ? box(20, 16, 0, 8, 8, 12) : box(20, 16, 12, 5, 5, 5);
    return {together({b, o}), {1, 3}};
  }
  default: {  // The same body at two places, fused or not.
    TopoDS_Shape p = plate(r);
    TopoDS_Shape q = moved(p, half(r, 5, 25), half(r, 0, 8), pick(r, {0, 2}));
    return {r.next() % 2 ? together({p, q}) : raw(p, q), {1, 0.5}};
  }
  }
}
static Sized sheet(Rng &r) {
  int nu = 3 + int(r.next() % 3), nv = 2 + int(r.next() % 4);
  double w = half(r, 8, 25), l = half(r, 8, 25), h = pick(r, {0.5, 2, 5});
  auto net = [&](double dy, double sign, const std::vector<double> &z) {
    NCollection_Array2<gp_Pnt> p(1, nu, 1, nv);
    for (int u = 1; u <= nu; ++u)
      for (int v = 1; v <= nv; ++v) p(u, v) = gp_Pnt(w * (u - 1) / (nu - 1), dy + sign * l * (v - 1) / (nv - 1), z[size_t(u * 8 + (sign < 0 && v > 1 ? v + 4 : v))]);
    return new Geom_BezierSurface(p);
  };
  std::vector<double> z(80);
  for (double &x : z) x = r.uniform(-h, h);
  TopoDS_Shape s = BRepBuilderAPI_MakeFace(net(0, 1, z), 1e-7).Face();
  switch (r.next() % 5) {
  case 0: break;
  case 1: s = sewn({s, BRepBuilderAPI_MakeFace(net(0, -1, z), 1e-7).Face()}); break;
  case 2: s = cut(s, cyl(w / 2, l / 2, -20, std::min(w, l) / 4, 40)); break;
  case 3: s = BRepAlgoAPI_Common(s, box(w / 5, l / 5, -20, w / 2, l / 2, 40)).Shape(); break;
  default: {
    TopoDS_Shape c = withoutFaces(cyl(0, 0, 0, w / 2, l), {2, 3});
    s = cut(c, cyl(-40, 0, l / 2, w / 6, r.next() % 2 ? 80 : 40, gp_Dir(1, 0, 0)));
  }
  }
  if (r.next() % 2) s = s.Reversed();
  return {s, {0.5, 1, 2}, true};
}
/// Plates with bores that touch each other or the border, six-sided pockets, grooves.
static Sized pattern(Rng &r) {
  double t = pick(r, {1, 1.5, 2}), h = half(r, 2, 6), gap = pick(r, {0, 1e-3, 0.4, 1}), step = 2 * t + gap;
  int nx = 2 + int(r.next() % 3), ny = 1 + int(r.next() % 2);
  double rim = pick(r, {0.2, 1, 2});
  TopoDS_Shape s = box(-t - rim, -t - rim, 0, (nx - 1) * step + 2 * (t + rim), (ny - 1) * step + 2 * (t + rim), h);
  int how = int(r.next() % 4);
  double floor = pick(r, {-1, h / 2, 1});
  for (int i = 0; i < nx; ++i)
    for (int j = 0; j < ny; ++j) {
      double x = i * step, y = j * step;
      TopoDS_Shape q;
      if (how == 0) q = cyl(x, y, floor, t, h + 5);
      else if (how == 1) {
        std::vector<gp_Pnt> p;
        for (int k = 0; k < 6; ++k) p.push_back(at(x + t * std::cos(k * M_PI / 3), y + t * std::sin(k * M_PI / 3), floor));
        q = prism(p, gp_Vec(0, 0, h + 5));
      } else if (how == 2) q = BRepPrimAPI_MakeSphere(gp_Pnt(x, y, h), t).Shape();
      else q = BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(x, y, h - t), gp_Dir(0, 0, 1)), 0, t, t).Shape();
      s = cut(s, q);
    }
  return {s, {gap / 2, t, rim, h - 1, h / 2}};
}
static TopoDS_Edge helix(double R, double pitch, double turns, double z, double cone = 0) {
  occ::handle<Geom_Surface> c;
  if (cone == 0) c = new Geom_CylindricalSurface(gp_Ax3(gp_Pnt(0, 0, z), gp_Dir(0, 0, 1)), R);
  else c = new Geom_ConicalSurface(gp_Ax3(gp_Pnt(0, 0, z), gp_Dir(0, 0, 1)), cone, R);
  TopoDS_Edge e = BRepBuilderAPI_MakeEdge(GCE2d_MakeSegment(gp_Pnt2d(0, 0), gp_Pnt2d(2 * M_PI * turns, pitch * turns)).Value(), c).Edge();
  BRepLib::BuildCurves3d(e);
  return e;
}
static Sized coil(Rng &r) {
  double R = pick(r, {4, 6}), p = pick(r, {2, 3}), turns = pick(r, {0.8, 1.5, 2.2}), q = pick(r, {0.4, 0.7});
  BRepOffsetAPI_MakePipeShell m(BRepBuilderAPI_MakeWire(helix(R, p, turns, 2, r.next() % 4 ? 0 : 0.15)).Wire());
  m.SetMode(gp_Dir(0, 0, 1));
  TopoDS_Wire o = r.next() % 2 ? BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(R, 0, 2), gp_Dir(0, 1, 0)), q)).Edge()).Wire()
                              : polygonWire({{R - q, 0, 2 - q}, {R + q, 0, 2 - q / 2}, {R + q, 0, 2 + q / 2}, {R - q, 0, 2 + q}});
  m.Add(o);
  m.Build();
  m.MakeSolid();
  TopoDS_Shape s = m.Shape();
  switch (r.next() % 4) {
  case 0: return {s, {q, q / 2}};
  case 1: return {raw(cyl(0, 0, 0, R, 5 + p * turns), s), {q, q / 2}};
  case 2: return {cut(cyl(0, 0, 0, R, 5 + p * turns), s), {q, q / 2}};
  default: return {BRepAlgoAPI_Common(raw(cyl(0, 0, 0, R, 5 + p * turns), s), box(-20, -20, 2.5, 40, 40, 3)).Shape(), {q, q / 2}};
  }
}
/// Borders that are ellipses, parabolas and hyperbolas.
static Sized conic(Rng &r) {
  double a = half(r, 6, 10), b = half(r, 3, 6), h = half(r, 4, 10);
  gp_Ax2 ax(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1));
  switch (r.next() % 7) {
  case 0: return {drawn(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Elips(ax, a, b)).Edge()).Wire(), h), {b * b / a, 1, b}};
  case 1: {
    double u = 1.2;
    occ::handle<Geom_Curve> c = new Geom_TrimmedCurve(new Geom_Ellipse(gp_Elips(ax, a, b)), -u, u);
    BRepBuilderAPI_MakeWire w(BRepBuilderAPI_MakeEdge(c).Edge());
    w.Add(seg(c->Value(u), c->Value(-u)));
    return {drawn(w.Wire(), h), {b * b / a, 1}};
  }
  case 2: {
    occ::handle<Geom_Curve> c = new Geom_TrimmedCurve(new Geom_Parabola(gp_Parab(ax, 2)), -8, 8);
    BRepBuilderAPI_MakeWire w(BRepBuilderAPI_MakeEdge(c).Edge());
    w.Add(seg(c->Value(8), c->Value(-8)));
    return {drawn(w.Wire(), h), {1, 4}};
  }
  case 3: {
    occ::handle<Geom_Curve> c = new Geom_TrimmedCurve(new Geom_Hyperbola(gp_Hypr(ax, 3, 4)), -1.2, 1.2);
    BRepBuilderAPI_MakeWire w(BRepBuilderAPI_MakeEdge(c).Edge());
    w.Add(seg(c->Value(1.2), c->Value(-1.2)));
    return {drawn(w.Wire(), h), {1, 2}};
  }
  case 4: {  // A cone or a rod cut by an oblique plane.
    TopoDS_Shape s = r.next() % 2 ? BRepPrimAPI_MakeCone(a, 0, 14).Shape() : cyl(0, 0, 0, a, 14);
    gp_Trsf t;
    t.SetTransformation(gp_Ax3(gp_Pnt(0, 0, 6), gp_Dir(pick(r, {0.3, 1, 3}), 0, 1)), gp_Ax3());
    return {cut(s, BRepBuilderAPI_Transform(box(-50, -50, 0, 100, 100, 100), t, true).Shape()), {1, 2}};
  }
  case 5: {  // An ellipse turned round one of its axes, or round a line beside it.
    double x = pick(r, {0, 12});
    occ::handle<Geom_Curve> c = new Geom_Ellipse(gp_Elips(gp_Ax2(gp_Pnt(x, 0, 0), gp_Dir(0, 1, 0), gp_Dir(0, 0, 1)), a, b));
    BRepBuilderAPI_MakeWire w;
    if (x > 0) w.Add(BRepBuilderAPI_MakeEdge(c).Edge());
    else {
      gp_Pnt mid = c->Value(M_PI / 2);
      double u = mid.X() > 0 ? 0 : M_PI;
      w.Add(BRepBuilderAPI_MakeEdge(c, u, u + M_PI).Edge());
      w.Add(seg(c->Value(u + M_PI), c->Value(u)));
    }
    return {BRepPrimAPI_MakeRevol(faceOf(w.Wire()), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), r.next() % 2 ? 2 * M_PI : 2.2).Shape(), {b, 1}};
  }
  default: return {cut(cyl(0, 0, 0, a, h + 6), cyl(0, -20, h, b, 40, gp_Dir(pick(r, {0, 0.4}), 1, 0))), {1, b, a}};
  }
}
/// Bodies whose edges are all or partly round.
static Sized soft(Rng &r) {
  double q = pick(r, {0.5, 1, 2});
  TopoDS_Shape s;
  switch (r.next() % 5) {
  case 0: s = gem(r, 1 + int(r.next() % 2)); break;
  case 1: s = drawn(roundRect(half(r, 8, 15), half(r, 7, 12), pick(r, {0, 3, 5})), half(r, 5, 9)); break;
  case 2: s = cut(box(0, 0, 0, 20, 16, 10), cyl(10, 8, -1, 4, 12)); break;
  case 3: s = fuse(box(0, 0, 0, 20, 16, 6), cyl(10, 8, 3, 4, 10)); break;
  default: s = prism({{0, 0, 0}, {20, 0, 0}, {20, 8, 0}, {8, 8, 0}, {8, 18, 0}, {0, 18, 0}}, gp_Vec(0, 0, 8)); break;
  }
  if (r.next() % 2) return {filletAll(s, q), {q, q / 2, 2 * q}};
  std::vector<int> es;
  for (int i = 1, n = count(s, TopAbs_EDGE); i <= n; ++i)
    if (r.next() % 3 == 0) es.push_back(i);
  if (es.empty()) es.push_back(1);
  return {r.next() % 2 ? fillet(s, q, es) : chamfer(s, q, es), {q, q / 2, 2 * q}};
}
static Sized anyOf(Rng &r) {
  switch (r.next() % 8) {
  case 0: return enclosure(r);
  case 1: return gear(r);
  case 2: return pipe(r);
  case 3: return drafted(r);
  case 4: return pattern(r);
  case 5: return conic(r);
  case 6: return soft(r);
  default: return inner(r);
  }
}
/// A round body with a slanted bore, a slot or a rib beside its seam: when its side is tilted the border comes to cross
/// the seam, or leaves it.
static Sized besideSeam(Rng &r) {
  double R = pick(r, {8, 10, 12}), h = half(r, 8, 14), turn = pick(r, {0, 0, 1.1, 2 * M_PI - 0.5});
  gp_Ax2 ax(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), gp_Dir(std::cos(turn), std::sin(turn), 0));
  TopoDS_Shape s = r.next() % 3 ? BRepPrimAPI_MakeCylinder(ax, R, h).Shape() : BRepPrimAPI_MakeCone(ax, R, R * pick(r, {0.7, 0.9, 1.1}), h).Shape();
  for (int i = 0, n = 1 + int(r.next() % 2); i < n; ++i) {
    // The bore goes through a point near the seam and is not parallel to its plane.
    double q = pick(r, {1, 1.5, 2}), off = pick(r, {q, q + 0.05, q + 0.2, -q - 0.1, -q, q - 0.2, 0}), slope = pick(r, {0.3, 0.6, -0.4, 0});
    double x = std::cos(turn) * R - std::sin(turn) * off, y = std::sin(turn) * R + std::cos(turn) * off, z = h / 2 + pick(r, {0, 1, -1});
    gp_Dir d(std::cos(turn) - slope * std::sin(turn), std::sin(turn) + slope * std::cos(turn), pick(r, {0, 0, 0.2}));
    gp_Pnt c = gp_Pnt(x, y, z).Translated(gp_Vec(d) * -R * 0.6);
    TopoDS_Shape t = r.next() % 3 ? cyl(c.X(), c.Y(), c.Z(), q, 2 * R, d) : moved(BRepPrimAPI_MakeBox(gp_Ax2(c, d, gp_Dir(0, 0, 1).Crossed(d)), 2 * q, q, 2 * R).Shape(), 0, 0, 0);
    s = r.next() % 4 ? cut(s, t) : raw(s, cyl(c.X(), c.Y(), c.Z(), q, R, d));
  }
  return {s, {0.3, 1, 0.5}};
}
/// Faces on spline surfaces that go on beyond them, by a length that is tried as an offset.
static Sized cutSplines(Rng &r) {
  double d = pick(r, {0.5, 1, 2});
  TopoDS_Shape s;
  switch (r.next() % 4) {
  case 0: s = nurbs(box(-10 - d, -8 - d, -5 - d, 20 + 2 * d, 16 + 2 * d, 10 + 2 * d)); break;
  case 1: s = nurbs(cyl(0, 0, -5 - d, 9 + d, 10 + 2 * d)); break;
  case 2: s = nurbs(BRepPrimAPI_MakeSphere(gp_Pnt(0, 0, 0), 9 + d).Shape()); break;
  default: s = nurbs(BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(0, 0, -5 - d), gp_Dir(0, 0, 1)), 12, 6, 10 + 2 * d).Shape()); break;
  }
  TopoDS_Shape c = BRepAlgoAPI_Common(s, box(-10, -8, -5, 20, r.next() % 2 ? 16 : 40, r.next() % 2 ? 10 : 40)).Shape();
  if (r.next() % 2) c = cut(c, r.next() % 2 ? box(0, 0, -20, 40, 40, 40) : cyl(3, 2, -20, 2, 40));
  return {c, {d, d / 2, 2 * d}};
}
/// Slanted prisms of circles, ellipses and splines: extrusions that are no cylinders.
static Sized slanted(Rng &r) {
  double a = half(r, 4, 8), h = half(r, 5, 10);
  gp_Vec v(pick(r, {0, 1, 3}), pick(r, {0, 2}), h);
  TopoDS_Wire w;
  switch (r.next() % 4) {
  case 0: w = circle(0, a); break;
  case 1: w = roundRect(a + 2, a, pick(r, {1, 2, 3})); break;
  case 2: w = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Elips(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), a + 2, a)).Edge()).Wire(); break;
  default: w = BRepBuilderAPI_MakeWire(splineEdge(star(r, 6, a, a + 3), true)).Wire(); break;
  }
  TopoDS_Shape s = BRepPrimAPI_MakePrism(faceOf(w), v).Shape();
  if (r.next() % 3 == 0) s = cut(s, cyl(0, 0, -1, 2, h + 2));
  if (r.next() % 3 == 0) s = fuse(s, box(-a - 4, -a - 4, -2, 2 * a + 8, 2 * a + 8, 2));
  return {s, {1, 0.5, a / 2, a}};
}
/// Spline faces without a tangent or a normal at a corner, along a border or in a whole part: rows of poles that fall
/// together. Alone, beside a plane face, or drawn to a body.
static Sized folded(Rng &r) {
  int spans = 1 + int(r.next() % 3), d = 1 + int(r.next() % 3), n = d + 1 + (spans - 1) * d;
  double w = half(r, 6, 14), l = half(r, 6, 14), h = pick(r, {0, 1, 3});
  NCollection_Array2<gp_Pnt> p(1, n, 1, 2 + int(r.next() % 2));
  for (int u = 1; u <= n; ++u)
    for (int v = 1; v <= p.NbColumns(); ++v) p(u, v) = gp_Pnt(w * (u - 1) / (n - 1), l * (v - 1) / (p.NbColumns() - 1), r.uniform(-h, h));
  for (int i = 0, k = 1 + int(r.next() % 2); i < k; ++i) {
    int a = 1 + int(r.next() % (n - 1)), many = 1 + int(r.next() % 3);
    bool part = r.next() % 3 == 0;
    for (int u = a + 1; u <= std::min(n, a + many); ++u)
      for (int v = 1; v <= (part ? 1 : p.NbColumns()); ++v) p(u, v) = p(a, v);
  }
  NCollection_Array1<double> ku(1, spans + 1), kv(1, 2);
  NCollection_Array1<int> mu(1, spans + 1), mv(1, 2);
  for (int i = 1; i <= spans + 1; ++i) ku(i) = i, mu(i) = i == 1 || i == spans + 1 ? d + 1 : d;
  kv(1) = 0, kv(2) = 1, mv(1) = mv(2) = p.NbColumns();
  TopoDS_Shape s = BRepBuilderAPI_MakeFace(new Geom_BSplineSurface(p, ku, kv, mu, mv, d, p.NbColumns() - 1), 1e-7).Face();
  switch (r.next() % 4) {
  case 0: return {s, {0.5, 1, 3}, true};
  case 1: return {BRepPrimAPI_MakePrism(s, gp_Vec(0, 0, 6)).Shape(), {0.5, 1, 3}};
  case 2: return {cut(box(1, 1, -10, w - 2, l - 2, 20), BRepPrimAPI_MakePrism(s, gp_Vec(0, 0, 30)).Shape()), {0.5, 1, 3}};
  default: return {BRepPrimAPI_MakeRevol(s, gp_Ax1(gp_Pnt(-4, 0, 0), gp_Dir(0, 1, 0)), 1.3).Shape(), {0.5, 1, 3}};
  }
}
static Sized secondBody(Rng &r, int kind) {
  switch (kind) {
  case 0: return enclosure(r);
  case 1: return gear(r);
  case 2: return label(r);
  case 3: return pipe(r);
  case 4: return drafted(r);
  case 5: return again(r);
  case 6: return inner(r);
  case 7: return sheet(r);
  case 8: return pattern(r);
  case 9: return coil(r);
  case 10: return conic(r);
  case 11: return soft(r);
  case 20: return besideSeam(r);
  case 21: return cutSplines(r);
  case 22: return slanted(r);
  case 23: return folded(r);
  case 12: {  // Far away, turned, mirrored.
    Sized b = anyOf(r);
    double x = pick(r, {1e3, 1e4, -1e5});
    b.s = r.next() % 2 ? moved(b.s, x, -x / 3, x / 7, pick(r, {0, 0.7})) : mirrored(rotated(moved(b.s, 5, x / 100, 0), gp_Dir(1, 1, 3), 1.1), r);
    return b;
  }
  default: {  // Tiny and huge.
    Sized b = anyOf(r);
    double k = pick(r, {1e-3, 0.02, 200, 1e4});
    b.s = scaled(b.s, k);
    for (double &x : b.sizes) x *= k;
    return b;
  }
  }
}
static std::vector<Run> secondRuns(const Sized &b, const TopoDS_Shape &s, Rng &r) {
  int nf = count(s, TopAbs_FACE);
  auto faces = [&](int n) {
    std::set<int> c;
    for (int i = 0; i < n; ++i) c.insert(1 + int(r.next() % nf));
    return std::vector<int>(c.begin(), c.end());
  };
  auto size = [&] {
    double x = std::abs(b.sizes[r.next() % b.sizes.size()]);
    if (x < 1e-9) x = std::abs(b.sizes[0]) + std::abs(b.sizes[1]);
    return x * pick(r, {1, 1, 0.5, 0.25, 0.9, 1.1, 1.0000001});
  };
  std::vector<Run> rs;
  // As datum calls it.
  rs.push_back({-size(), 0, 0, 0, 0, faces(1), {}});
  rs.push_back({-size(), 0, 0, 0, 0, faces(1 + int(r.next() % 3)), {}});
  rs.push_back({size(), 0, 0, 0, 0, {}, {}});
  rs.push_back({size(), 0, 0, 0, 0, {}, {}});
  if (b.sheet) rs.push_back({size(), 0, 0, 1, 0, {}, {}}), rs.push_back({-size(), int(r.next() % 3), 0, 1, 0, {}, {}});
  for (int i = 0; i < 6; ++i) {
    Run q;
    q.o = (r.next() % 2 ? 1 : -1) * size();
    q.j = int(r.next() % 3);
    q.i = int(r.next() % 3 == 0);
    q.t = int(r.next() % 4 == 0);
    q.r = int(r.next() % 3 == 0);
    q.c = faces(int(r.next() % 3));
    if (r.next() % 3 == 0) q.f.push_back({1 + int(r.next() % nf), q.o * pick(r, {2, 0.5, -1, 0.1})});
    if (r.next() % 4 == 0) q.tol = pick(r, {1e-7, 1e-5, 1e-2, 0.1});
    if (r.next() % 5 == 0) q.mode = 1 + int(r.next() % 2);
    if (r.next() % 5 == 0) q.self = 1;
    if (r.next() % 5 == 0) q.before = (r.next() % 2 ? 1 : -1) * size();
    if (r.next() % 8 == 0) q.kept = 1;
    rs.push_back(q);
  }
  return rs;
}

/// Whether the body can be made in 10 s without the end of the program.
static bool makes(int i, int kind) {
  std::fflush(nullptr);
  const pid_t child = fork();
  if (child == 0) {
    rlimit seconds{10, 10};
    setrlimit(RLIMIT_CPU, &seconds);
    try {
      Rng r(171000 + i);
      Sized b = secondBody(r, kind);
      std::string text;
      if (!b.s.IsNull()) BRepCheck_Analyzer(roundTrip(b.s, text)).IsValid();
    } catch (const Standard_Failure &) {
    }
    _exit(0);
  }
  int status = 0;
  waitpid(child, &status, 0);
  return status == 0;
}

/// The body with the number `i`: its name, its text and its sizes, and the numbers after those that made it.
static bool secondNumbered(int i, Body &b, Sized &z, Rng &r) {
  Quiet quiet;
  const int kind = i < 20000 ? i % 14 : i < 30000 ? 20 + i % 3 : 23;
  if (!makes(i, kind)) return false;
  try {
    z = secondBody(r, kind);
  } catch (const Standard_Failure &) {
    return false;
  }
  if (z.s.IsNull() || count(z.s, TopAbs_FACE) == 0 || count(z.s, TopAbs_FACE) > 90) return false;
  // Results of offsets are taken as they are; other bodies have to be valid.
  if (kind != 5 && !BRepCheck_Analyzer(z.s).IsValid()) return false;
  b.name = "s" + std::to_string(kind) + "_" + std::to_string(i);
  b.s = roundTrip(z.s, b.text);
  return true;
}

#ifndef BODIES_ONLY
int main(int argc, char **argv) {
  oracle::Out out;
  out.begin("offset3d_second");
  for (int i = argc > 2 ? std::atoi(argv[1]) : 0, last = argc > 2 ? std::atoi(argv[2]) : 139; i <= last; ++i) {
    Body b;
    Sized z;
    Rng r(171000 + i);
    if (!secondNumbered(i, b, z, r)) continue;
    std::string c;
    {
      Quiet quiet;
      c = caseOf(b.name, b.text, secondRuns(z, b.s, r));
    }
    out.case_(c);
    std::fflush(stdout);
  }
  out.end();
}
#endif
