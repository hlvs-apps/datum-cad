// BRepOffset_Tool and BRepOffset_Offset on random faces of every kind (badapt_common.hxx), alone and in pairs that cut
// each other.
//   oracle/bin/offset3d_random tool|pairs|offset|sides_tool|sides_offset [take every n-th case]
// "tool" and "pairs" write calls as offset3d_tool.cpp does, "offset" as offset3d_offset.cpp. "sides": faces on surfaces
// with sides that are points, that are closed or infinite.
#include "offset3d_calls.hxx"
#include <BRepAlgoAPI_Section.hxx>
#include <BRepLib.hxx>
#include <BRepOffset_Tool.cxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GeomConvert.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_SurfaceOfLinearExtrusion.hxx>
#include <Geom_SurfaceOfRevolution.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <GCE2d_MakeSegment.hxx>
#include <Geom2dAPI_PointsToBSpline.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_Circle.hxx>
#include <Geom2d_TrimmedCurve.hxx>

static void images(const BRepOffset_Offset &o, const TopoDS_Shape &of, bool status, Names &r, std::vector<double> &v) {
  r.push_back(o.Face());
  if (status) v.push_back(o.Status());
  IMap m;
  TopExp::MapShapes(of, of.ShapeType() == TopAbs_FACE ? TopAbs_EDGE : TopAbs_VERTEX, m);
  for (int i = 1; i <= m.Extent(); ++i) {
    TopoDS_Shape s = o.Generated(m(i));
    v.push_back(s.IsNull());
    if (!s.IsNull()) r.push_back(s);
  }
}

/// A random face, a quarter of them on B-splines.
static TopoDS_Face randomFace(int kind) {
  for (;;) {
    try {
      TopoDS_Shape s = ba::face(rng, kind);
      if (rng.next() % 4 == 0) s = nurbs(s);
      TopExp_Explorer x(s, TopAbs_FACE);
      if (!x.More()) continue;
      TopoDS_Shape f = x.Current();
      if (rng.next() % 4 == 0) f.Reverse();
      if (rng.next() % 5 == 0) {  // a left-handed frame
        gp_Trsf m;
        m.SetMirror(gp_Ax2(gp_Pnt(1, 2, 3), ba::bdir(rng)));
        f = BRepBuilderAPI_Transform(f, m, true).Shape();
      }
      std::string t;
      return TopoDS::Face(roundTrip(f, t));
    } catch (const Standard_Failure &) { }
  }
}
static gp_Pnt middle(const TopoDS_Face &f) {
  BRepAdaptor_Surface a(f);
  return a.Value((a.FirstUParameter() + a.LastUParameter()) / 2, (a.FirstVParameter() + a.LastVParameter()) / 2);
}
static Names listed(const Names &args, const List &l1, const List &l2) {
  Names r = args;
  r.push_back(compound(l1));
  r.push_back(compound(l2));
  return r;
}
/// The degree of a B-spline surface can rise in place when the surface gets larger.
static bool resultAlone(const TopoDS_Face &f) {
  TopLoc_Location l;
  return changedInPlace(f) || !occ::down_cast<Geom_BSplineSurface>(BRep_Tool::Surface(f, l)).IsNull();
}

static void enlarge(const std::string &name, const TopoDS_Face &f) {
  std::vector<int> i;
  for (int k = 0; k < 5; ++k) i.push_back(rng.next() % 4 != 0);
  i.push_back(1 + int(rng.next() % 2));
  i.push_back(resultAlone(f));
  std::vector<double> a = {-1, -1, -1, -1};
  if (rng.next() % 3 == 0)
    for (double &x : a) x = rng.next() % 4 == 0 ? 0 : rng.uniform(0.1, 3);
  run("enlarge", name, {f}, a, i, [&](const Names &s, std::vector<double> &v) {
    TopoDS_Face bf;
    v.push_back(BRepOffset_Tool::EnLargeFace(TopoDS::Face(s[0]), bf, i[0], i[1], i[2], i[3], i[4], i[5], a[0], a[1], a[2], a[3]));
    return i[6] ? Names{bf} : Names{s[0], bf};
  });
}

static void pairCases(const std::string &name) {
  TopoDS_Face g1 = randomFace(-1), g2 = randomFace(-1);
  gp_Trsf t;
  t.SetTranslation(gp_Vec(middle(g2), middle(g1)));
  g2 = TopoDS::Face(g2.Moved(TopLoc_Location(t)));
  double d = rng.uniform(-0.1, 0.1);
  TopoDS_Edge ref;
  TopoDS_Face n1, n2, o1, o2;
  auto prepare = [&] {
    o1 = offsetFace(g1, d);
    o2 = offsetFace(g2, d);
    n1 = o1;
    n2 = o2;
    if (rng.next() % 2) {
      BRepOffset_Tool::EnLargeFace(o1, n1, true, true);
      BRepOffset_Tool::EnLargeFace(o2, n2, true, true);
    }
    TopExp_Explorer x(BRepAlgoAPI_Section(g1, g2).Shape(), TopAbs_EDGE);
    if (x.More()) ref = TopoDS::Edge(x.Current());
  };
  if (!survives(prepare)) return;
  try { prepare(); } catch (const Standard_Failure &) { return; }
  if (changedInPlace(g1) || changedInPlace(g2)) return;
  int side = int(rng.next() % 2);
  for (int with = ref.IsNull() ? 0 : 1; with >= 0; --with)
    run("inter3d", name, with ? Names{n1, n2, ref, g1, g2} : Names{n1, n2}, {}, {side, with}, [&](const Names &s, std::vector<double> &) {
      List l1, l2;
      TopoDS_Edge ne;
      TopoDS_Face nf;
      BRepOffset_Tool::Inter3D(TopoDS::Face(s[0]), TopoDS::Face(s[1]), l1, l2, side ? TopAbs_OUT : TopAbs_IN, with ? TopoDS::Edge(s[2]) : ne, with ? TopoDS::Face(s[3]) : nf,
                               with ? TopoDS::Face(s[4]) : nf);
      return listed({s[0], s[1]}, l1, l2);
    });
  run("pipeinter", name, {n1, n2}, {}, {side}, [&](const Names &s, std::vector<double> &) {
    List l1, l2;
    BRepOffset_Tool::PipeInter(TopoDS::Face(s[0]), TopoDS::Face(s[1]), l1, l2, side ? TopAbs_OUT : TopAbs_IN);
    return listed(s, l1, l2);
  });
}

/// An edge in a face: a line, an arc or a spline in its parameters.
static occ::handle<Geom2d_Curve> curveIn(double u1, double u2, double v1, double v2) {
  auto p = [&] { return gp_Pnt2d(rng.uniform(u1, u2), rng.uniform(v1, v2)); };
  switch (rng.next() % 4) {
    case 0: return GCE2d_MakeSegment(p(), p()).Value();
    case 1: {
      gp_Pnt2d c((u1 + u2) / 2, (v1 + v2) / 2);
      double r = rng.uniform(0.2, 0.5) * std::min(u2 - u1, v2 - v1), a = rng.uniform(0, 6);
      return new Geom2d_TrimmedCurve(new Geom2d_Circle(gp_Ax2d(c, gp_Dir2d(1, 0)), r), a, a + rng.uniform(1, 6.2));
    }
    case 2: return GCE2d_MakeSegment(gp_Pnt2d(u1 + 0.1 * (u2 - u1), (v1 + v2) / 2), gp_Pnt2d(u2 - 0.1 * (u2 - u1), (v1 + v2) / 2)).Value();
    default: {
      NCollection_Array1<gp_Pnt2d> q(1, 5);
      for (int i = 1; i <= 5; ++i) q(i) = gp_Pnt2d(u1 + (u2 - u1) * i / 6, rng.uniform(v1, v2));
      return Geom2dAPI_PointsToBSpline(q).Curve();
    }
  }
}
static void inter2dCases(const std::string &name, const TopoDS_Face &f) {
  TopLoc_Location l;
  occ::handle<Geom_Surface> s = BRep_Tool::Surface(f, l);
  double u1, u2, v1, v2;
  BRepTools::UVBounds(f, u1, u2, v1, v2);
  auto edgeOn = [&](const occ::handle<Geom2d_Curve> &c, double a, double b) {
    TopoDS_Edge e = BRepBuilderAPI_MakeEdge(c, s, a, b).Edge();
    BRepLib::BuildCurve3d(e);
    return TopoDS::Edge(e.Moved(l));
  };
  try {
    occ::handle<Geom2d_Curve> c1 = curveIn(u1, u2, v1, v2), c2 = curveIn(u1, u2, v1, v2);
    double a = c1->FirstParameter(), b = c1->LastParameter();
    bool overlap = rng.next() % 3 == 0;
    TopoDS_Edge e1 = edgeOn(c1, a, overlap ? a + 0.6 * (b - a) : b);
    TopoDS_Edge e2 = overlap ? edgeOn(c1, a + rng.uniform(0.1, 0.5) * (b - a), b) : edgeOn(c2, c2->FirstParameter(), c2->LastParameter());
    if (rng.next() % 3 == 0) e2.Reverse();
    run("inter2d", name, {f, e1, e2}, {}, {}, [&](const Names &x, std::vector<double> &) {
      List lv;
      BRepOffset_Tool::Inter2d(TopoDS::Face(x[0]), TopoDS::Edge(x[1]), TopoDS::Edge(x[2]), lv, 1e-6);
      return listed(x, lv, List());
    });
  } catch (const Standard_Failure &) { }
}

/// Two edges on conics that lie on each other, in frames of their own.
static void concatCases(const std::string &name) {
  gp_Pln pl(ba::bax3(rng));
  TopoDS_Face f = BRepBuilderAPI_MakeFace(pl, -50, 50, -50, 50).Face();
  occ::handle<Geom_Surface> s = BRep_Tool::Surface(f);
  gp_Ax22d a(gp_Pnt2d(rng.uniform(-3, 3), rng.uniform(-3, 3)), gp_Dir2d(std::cos(rng.uniform(0, 6)), 0.3), rng.next() % 2);
  double r = rng.uniform(1, 5), q = r * rng.uniform(0.2, 0.9), t0 = rng.uniform(-1, 1), t1 = t0 + rng.uniform(0.2, 1), t2 = t1 + rng.uniform(0.2, 1);
  auto turned = [&](double by) { return gp_Ax22d(a.Location(), a.XDirection().Rotated(by), a.YDirection().Rotated(by)); };
  double sense = a.XDirection().Crossed(a.YDirection()) > 0 ? 1 : -1;
  occ::handle<Geom2d_Curve> c1, c2;
  double shift = 0;
  switch (rng.next() % 5) {
    case 0: {
      gp_Lin2d l(a.Location(), a.XDirection());
      shift = rng.uniform(-1, 1);
      c1 = new Geom2d_Line(l);
      c2 = new Geom2d_Line(l.Translated(gp_Vec2d(l.Direction()) * shift));
      break;
    }
    case 1: shift = rng.uniform(0, 1); c1 = new Geom2d_Circle(gp_Circ2d(a, r)); c2 = new Geom2d_Circle(gp_Circ2d(turned(sense * shift), r)); break;
    case 2: shift = rng.next() % 2 ? M_PI : 0; c1 = new Geom2d_Ellipse(gp_Elips2d(a, r, q)); c2 = new Geom2d_Ellipse(gp_Elips2d(turned(shift), r, q)); break;
    case 3: c1 = new Geom2d_Parabola(gp_Parab2d(a, r)); c2 = new Geom2d_Parabola(gp_Parab2d(a, r)); break;
    default: c1 = new Geom2d_Hyperbola(gp_Hypr2d(a, r, q)); c2 = new Geom2d_Hyperbola(gp_Hypr2d(a, r, q));
  }
  auto edgeOn = [&](const occ::handle<Geom2d_Curve> &c, double x, double y) {
    TopoDS_Edge e = BRepBuilderAPI_MakeEdge(c, s, x, y).Edge();
    BRepLib::BuildCurve3d(e);
    return e;
  };
  try {
    TopoDS_Edge e1 = edgeOn(c1, t0, t1), e2 = edgeOn(c2, t1 - shift, t2 - shift);
    int after = int(rng.next() % 2);
    run("concat", name, {f, e1, e2}, {}, {after}, [&](const Names &x, std::vector<double> &v) {
      double first, last;
      occ::handle<Geom2d_Curve> c = ConcatPCurves(TopoDS::Edge(x[1]), TopoDS::Edge(x[2]), TopoDS::Face(x[0]), after, first, last);
      v = {first, last};
      BRep_Builder B;
      TopoDS_Edge e;
      B.MakeEdge(e);
      B.UpdateEdge(e, c, TopoDS::Face(x[0]), 1e-7);
      return Names{x[0], e};
    });
  } catch (const Standard_Failure &) { }
}

static void offsetCases(const std::string &name, const TopoDS_Face &f) {
  for (int k = 0; k < 6; ++k) {
    double d = k == 5 ? 0 : (k < 3 ? rng.uniform(0.1, 1) : rng.uniform(1, 9)) * (rng.next() % 2 ? 1 : -1);
    bool outside = rng.next() % 2;
    int join = rng.next() % 2 ? 0 : 2;
    run("face", name, {f}, {d}, {outside, join}, [&](const Names &s, std::vector<double> &v) {
      BRepOffset_Offset o(TopoDS::Face(s[0]), d, outside, GeomAbs_JoinType(join));
      Names r = {s[0]};
      images(o, s[0], true, r, v);
      return r;
    });
  }
  TopExp_Explorer x(f, TopAbs_EDGE);
  for (int k = 0; k < 2 && x.More(); ++k, x.Next()) {
    if (BRep_Tool::Degenerated(TopoDS::Edge(x.Current()))) continue;
    double r = rng.uniform(0.05, 1) * (rng.next() % 2 ? 1 : -1);
    run("free", name, {x.Current()}, {r}, {}, [&](const Names &s, std::vector<double> &v) {
      BRepOffset_Offset o;
      o.Init(TopoDS::Edge(s[0]), r);
      Names n = {s[0]};
      images(o, s[0], false, n, v);
      return n;
    });
  }
}

/// A polygon of arcs on a sphere.
static void sphereCases(const std::string &name) {
  gp_Pnt o(rng.uniform(-9, 9), rng.uniform(-9, 9), rng.uniform(-9, 9));
  double r = rng.uniform(0.2, 5);
  int n = 3 + int(rng.next() % 3);
  gp_Ax2 ax(o, ba::bdir(rng));
  double open = rng.uniform(0.2, 2.6);
  bool even = rng.next() % 3 == 0;
  std::vector<gp_Pnt> p;
  for (int i = 0; i < n; ++i) {
    double a = (i + (even ? 0 : rng.uniform(0, 0.8))) * 2 * M_PI / n, h = open * (even ? 1 : rng.uniform(0.6, 1));
    p.push_back(o.Translated(r * (std::cos(h) * gp_Vec(ax.Direction()) + std::sin(h) * (std::cos(a) * gp_Vec(ax.XDirection()) + std::sin(a) * gp_Vec(ax.YDirection())))));
  }
  std::vector<TopoDS_Vertex> v;
  for (auto &x : p) v.push_back(BRepBuilderAPI_MakeVertex(x));
  Names args = {BRepBuilderAPI_MakeVertex(o)};
  try {
    for (int i = 0; i < n; ++i) {
      int j = (i + 1) % n;
      gp_Vec m = gp_Vec(o, p[i]) + gp_Vec(o, p[j]);
      gp_Pnt q = o.Translated((rng.next() % 6 ? r : -r) / m.Magnitude() * m);  // the long way round at times
      args.push_back(BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(p[i], q, p[j]).Value(), v[i], v[j]).Edge());
    }
  } catch (const StdFail_NotDone &) { return; }
  for (double d : {r, -r}) {
    bool poly = rng.next() % 3 == 0;
    run("sphere", name, args, {d, 1e-4}, {poly}, [&](const Names &s, std::vector<double> &x) {
      List l;
      for (size_t j = 1; j < s.size(); ++j) l.Append(s[j]);
      BRepOffset_Offset off(TopoDS::Vertex(s[0]), l, d, poly, 1e-4, GeomAbs_C1);
      Names y = s;
      y.push_back(off.Face());
      x.push_back(off.Status());
      return y;
    });
  }
}

/// A smooth B-spline surface; the poles of its first or last side, or of both, in one point.
static occ::handle<Geom_Surface> pinched() {
  int n = 4 + int(rng.next() % 3), m = 4 + int(rng.next() % 3), deg = 2 + int(rng.next() % 2);
  NCollection_Array2<gp_Pnt> p(1, n, 1, m);
  int which = int(rng.next() % 4);  // 0 none, 1 first, 2 last, 3 both
  double w = rng.uniform(2, 6);
  for (int i = 1; i <= n; ++i)
    for (int j = 1; j <= m; ++j) {
      double t = double(i - 1) / (n - 1), a = -1 + 2. * (j - 1) / (m - 1);
      bool point = (i == 1 && which % 2) || (i == n && which / 2);
      double wide = point ? 0 : w;
      p(i, j) = gp_Pnt(12 * t, wide * a, point ? 0 : 2 * std::sin(3 * t) + 0.7 * a * a + rng.uniform(-0.2, 0.2));
    }
  auto knots = [&](int np, NCollection_Array1<double> &k, NCollection_Array1<int> &mu) {
    for (int i = 1; i <= k.Upper(); ++i) { k(i) = i - 1; mu(i) = i == 1 || i == k.Upper() ? deg + 1 : 1; }
    (void)np;
  };
  NCollection_Array1<double> uk(1, n - deg + 1), vk(1, m - deg + 1);
  NCollection_Array1<int> um(1, n - deg + 1), vm(1, m - deg + 1);
  knots(n, uk, um);
  knots(m, vk, vm);
  occ::handle<Geom_BSplineSurface> s = new Geom_BSplineSurface(p, uk, vk, um, vm, deg, deg);
  if (rng.next() % 2) s->ExchangeUV();
  if (rng.next() % 4 == 0) s->UReverse();
  return s;
}
static occ::handle<Geom_BSplineCurve> meridian(bool first, bool last) {
  NCollection_Array1<gp_Pnt> p(1, 5);
  for (int i = 1; i <= 5; ++i) p(i) = gp_Pnt((i == 1 && first) || (i == 5 && last) ? 0 : 3 + rng.uniform(-1, 1), 0, 3 * i);
  return GeomAPI_PointsToBSpline(p).Curve();
}
static TopoDS_Face sideFace(bool infinite) {
  gp_Ax3 ax = rng.next() % 2 ? gp_Ax3(gp::XOY()) : ba::bax3(rng);
  if (rng.next() % 3 == 0) ax.YReverse();
  double a1 = rng.uniform(-1, 1), a2 = a1 + (rng.next() % 2 ? 2 * M_PI : rng.uniform(0.5, 5));
  TopoDS_Face f;
  int kind = int(rng.next() % 8);
  switch (kind == 5 && !infinite ? 0 : kind) {
    case 0: case 1: case 2: f = BRepBuilderAPI_MakeFace(pinched(), 1e-7).Face(); break;
    case 3: {  // a cone up to its apex or beyond, above and below it
      double r = rng.uniform(0.5, 5), ang = rng.uniform(0.2, 1.2) * (rng.next() % 2 ? 1 : -1), apex = -r / std::sin(ang);
      double from = rng.next() % 2 ? 0 : rng.uniform(0.5, 3), to = from + rng.uniform(1, 6);
      bool below = rng.next() % 2;
      occ::handle<Geom_Surface> c = new Geom_ConicalSurface(ax, ang, r);
      f = BRepBuilderAPI_MakeFace(c, a1, a2, below ? apex - to : apex + from, below ? apex - from : apex + to, 1e-7).Face();
      break;
    }
    case 4: {  // turned splines that touch the axis
      occ::handle<Geom_Surface> s = new Geom_SurfaceOfRevolution(meridian(rng.next() % 2, rng.next() % 2), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)));
      if (rng.next() % 2) {
        occ::handle<Geom_BSplineSurface> b = GeomConvert::SurfaceToBSplineSurface(new Geom_RectangularTrimmedSurface(s, a1, a2, 0., 1.));
        if (rng.next() % 2) b->ExchangeUV();
        f = BRepBuilderAPI_MakeFace(b, 1e-7).Face();
      } else {
        f = BRepBuilderAPI_MakeFace(s, a1, a2, 0, 1, 1e-7).Face();
      }
      break;
    }
    case 5: {  // infinite
      occ::handle<Geom_Surface> s;
      switch (rng.next() % 4) {
        case 0: s = new Geom_Plane(ax); break;
        case 1: s = new Geom_CylindricalSurface(ax, 3); break;
        case 2: s = new Geom_SurfaceOfLinearExtrusion(meridian(false, false), gp_Dir(0, 1, 0.2)); break;
        default: s = new Geom_SurfaceOfLinearExtrusion(new Geom_Line(gp_Pnt(1, 2, 3), gp_Dir(0, 0, 1)), gp_Dir(0, 1, 0.2));
      }
      f = BRepBuilderAPI_MakeFace(s, 1e-7).Face();
      break;
    }
    case 6: {  // spheres and rings, whole or up to a pole, as they are or as splines
      occ::handle<Geom_Surface> s;
      double v1, v2;
      if (rng.next() % 2) { s = new Geom_SphericalSurface(ax, rng.uniform(1, 5)); v1 = rng.next() % 2 ? -M_PI / 2 : rng.uniform(-1, 0); v2 = rng.next() % 2 ? M_PI / 2 : rng.uniform(0.1, 1); }
      else { s = new Geom_ToroidalSurface(ax, 6, rng.uniform(1, 4)); v1 = rng.uniform(-3, 3); v2 = v1 + (rng.next() % 2 ? 2 * M_PI : rng.uniform(0.5, 4)); }
      if (rng.next() % 2) {
        occ::handle<Geom_BSplineSurface> b = GeomConvert::SurfaceToBSplineSurface(new Geom_RectangularTrimmedSurface(s, a1, a2, v1, v2));
        if (rng.next() % 2) b->ExchangeUV();
        f = BRepBuilderAPI_MakeFace(b, 1e-7).Face();
      } else {
        f = BRepBuilderAPI_MakeFace(s, a1, a2, v1, v2, 1e-7).Face();
      }
      break;
    }
    default: {  // a wall round a closed line
      occ::handle<Geom_Curve> c = rng.next() % 2 ? occ::handle<Geom_Curve>(new Geom_Circle(ax.Ax2(), 3)) : occ::handle<Geom_Curve>(new Geom_Ellipse(ax.Ax2(), 5, 3));
      occ::handle<Geom_Surface> s = new Geom_SurfaceOfLinearExtrusion(c, ax.Direction());
      f = BRepBuilderAPI_MakeFace(s, a1, a2, 0, 5, 1e-7).Face();
    }
  }
  if (rng.next() % 3 == 0) f.Reverse();
  std::string t;
  return TopoDS::Face(roundTrip(f, t));
}

/// The larger face made twice: the edges of the first one stay.
static void extentTwice() {
  for (const Body &b : bodies()) {
    NCollection_IndexedDataMap<TopoDS_Shape, List, TopTools_ShapeMapHasher> ef;
    TopExp::MapShapesAndAncestors(b.s, TopAbs_EDGE, TopAbs_FACE, ef);
    IMap faces;
    TopExp::MapShapes(b.s, TopAbs_FACE, faces);
    for (int i = 1; i <= faces.Extent() && i <= 4; ++i) {
      TopoDS_Face f = TopoDS::Face(faces(i));
      if (changedInPlace(f)) continue;
      Names args = {f};
      std::vector<int> which;
      IMap es;
      TopExp::MapShapes(f, TopAbs_EDGE, es);
      for (int k = 1; k <= es.Extent(); ++k) {
        if (!ef.Contains(es(k)) || BRep_Tool::Degenerated(TopoDS::Edge(es(k)))) continue;
        const List &lf = ef.FindFromKey(es(k));
        if (lf.Extent() != 2 || rng.next() % 4 == 0) continue;
        const TopoDS_Shape &g = lf.First().IsSame(f) ? lf.Last() : lf.First();
        try { args.push_back(offsetFace(TopoDS::Face(g), 0.3)); which.push_back(k); } catch (const Standard_Failure &) { }
      }
      std::vector<int> par = which;
      int side = int(rng.next() % 2);
      par.push_back(side);
      run("extenttwice", b.name + " " + std::to_string(i), args, {}, par, [&](const Names &s, std::vector<double> &) {
        NCollection_DataMap<TopoDS_Shape, TopoDS_Shape, TopTools_ShapeMapHasher> con;
        IMap e2;
        TopExp::MapShapes(s[0], TopAbs_EDGE, e2);
        Names r = {s[0]};
        for (int twice = 0; twice < 2; ++twice) {
          NCollection_DataMap<TopoDS_Shape, TopoDS_Shape, TopTools_ShapeMapHasher> build;
          for (size_t k = 0; k < which.size(); ++k) build.Bind(e2(which[k]), s[k + 1]);
          TopoDS_Face nf;
          BRepOffset_Tool::ExtentFace(TopoDS::Face(s[0]), con, build, side ? TopAbs_OUT : TopAbs_IN, 1e-6, nf);
          r.push_back(nf);
        }
        for (int k = 1; k <= e2.Extent(); ++k)
          if (con.IsBound(e2(k))) r.push_back(con(e2(k)));
        return r;
      });
    }
  }
}

int main(int argc, char **argv) {
  std::string mode = argc > 1 ? argv[1] : "";
  only = mode == "tool" ? "enlarge inter2d concat " : mode == "pairs" ? "inter3d pipeinter " : "";
  bool tool = mode != "offset";
  if (mode == "sides_tool" || mode == "sides_offset") {
    if (argc > 2) every = std::atoi(argv[2]);
    out.begin("offset3d_random");
    for (int n = 0; n < 400; ++n) {
      TopoDS_Face f;
      try { f = sideFace(mode == "sides_tool"); } catch (const Standard_Failure &) { continue; }
      std::string name = std::to_string(n);
      if (mode == "sides_offset") {
        offsetCases(name, f);
        continue;
      }
      for (int k = 0; k < 3; ++k) enlarge(name, f);
      double d = rng.uniform(-0.5, 0.5);
      if (!survives([&] { offsetFace(f, d); })) continue;
      try { enlarge(name + " offset", offsetFace(f, d)); } catch (const Standard_Failure &) { }
    }
    if (mode == "sides_tool") extentTwice();
    out.end();
    return 0;
  }
  if (argc > 2) every = std::atoi(argv[2]);
  out.begin("offset3d_random");
  for (int n = 0; n < 400; ++n) {
    std::string name = std::to_string(n);
    if (tool) {
      TopoDS_Face f = randomFace(-1);
      enlarge(name, f);
      enlarge(name, f);
      inter2dCases(name, f);
      inter2dCases(name, f);
      concatCases(name);
      pairCases(name);
    } else {
      offsetCases(name, randomFace(-1));
      sphereCases(name);
    }
  }
  out.end();
}
