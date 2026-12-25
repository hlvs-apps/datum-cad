// Golden data for occt-bnd: BndLib_Add3dCurve, BndLib_Add2dCurve and BndLib_AddSurface (GeomBndLib), Add and
// AddOptimal, on Bezier, B-spline (also periodic and rational), offset, trimmed, swept and offset geometry, over the whole range, a part of
// it and beyond its ends; and Bnd_OBB on points.
//
// Usage: bnd_free [few]
// Case: {"name", "kind": "curve" | "curve2d" | "surface", "brep": an edge on the curve, an edge with the curve in a
//        plane, a face on the surface, "boxes": [[u1, u2, (v1, v2,) tol, [Add], [AddOptimal]]]} with the fields of the
//        box, or "throw";
//        {"name", "kind": "obb", "points", "tolerances", "other": numbers of another box, "more": points,
//         "out": [ReBuild plain, optimal, with tolerances, optimal with tolerances, + Add(point), + Add(other)],
//         "is_out": per point of "more", "relations": [IsOut(other), IsCompletelyInside(other), other's]}.
#include "bnd_common.hxx"
#include "check_common.hxx"
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BndLib_Add2dCurve.hxx>
#include <BndLib_Add3dCurve.hxx>
#include <BndLib_AddSurface.hxx>
#include <Bnd_OBB.hxx>
#include <Geom2dAPI_Interpolate.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_BezierCurve.hxx>
#include <Geom2d_Circle.hxx>
#include <Geom2d_Ellipse.hxx>
#include <Geom2d_Line.hxx>
#include <Geom2d_OffsetCurve.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <GeomAPI_PointsToBSplineSurface.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <GeomAdaptor_Surface.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_BezierSurface.hxx>
#include <Geom_Circle.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_Hyperbola.hxx>
#include <Geom_Line.hxx>
#include <Geom_OffsetCurve.hxx>
#include <Geom_OffsetSurface.hxx>
#include <Geom_Parabola.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_SurfaceOfLinearExtrusion.hxx>
#include <Geom_SurfaceOfRevolution.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <functional>

using oracle::Rng;
static oracle::Out out;
static BRep_Builder B;

static gp_Pnt at(Rng &r, double s) { return gp_Pnt(r.uniform(-s, s), r.uniform(-s, s), r.uniform(-s, s)); }
static gp_Dir dir(Rng &r) { return r.next() % 4 == 0 ? gp_Dir(0, 0, 1) : gp_Dir(r.uniform(-1, 1), r.uniform(-1, 1), r.uniform(0.1, 1)); }
static gp_Ax2 axes(Rng &r) { return gp_Ax2(at(r, 5), dir(r)); }
static occ::handle<Geom_BSplineCurve> through(Rng &r, int n, bool closed) {
  occ::handle<NCollection_HArray1<gp_Pnt>> a = new NCollection_HArray1<gp_Pnt>(1, n);
  for (int i = 1; i <= n; ++i) a->SetValue(i, at(r, 6));
  GeomAPI_Interpolate I(a, closed, 1e-7); I.Perform(); return I.Curve();
}
static occ::handle<Geom2d_BSplineCurve> through2(Rng &r, int n, bool closed) {
  occ::handle<NCollection_HArray1<gp_Pnt2d>> a = new NCollection_HArray1<gp_Pnt2d>(1, n);
  for (int i = 1; i <= n; ++i) a->SetValue(i, gp_Pnt2d(r.uniform(-6, 6), r.uniform(-6, 6)));
  Geom2dAPI_Interpolate I(a, closed, 1e-7); I.Perform(); return I.Curve();
}
static occ::handle<Geom_Curve> curve(Rng &r, int kind) {
  switch (kind) {
    case 0: case 1: { int n = 2 + (int)(r.next() % 7); NCollection_Array1<gp_Pnt> p(1, n); NCollection_Array1<double> w(1, n); for (int i = 1; i <= n; ++i) { p(i) = at(r, 6); w(i) = r.uniform(0.3, 3); } return kind ? new Geom_BezierCurve(p, w) : new Geom_BezierCurve(p); }
    case 2: return through(r, 4 + (int)(r.next() % 8), false);
    case 3: return through(r, 4 + (int)(r.next() % 8), true);
    case 4: return new Geom_OffsetCurve(through(r, 6, r.next() % 2), r.uniform(-1, 1), dir(r));
    case 5: return new Geom_OffsetCurve(new Geom_Line(at(r, 5), dir(r)), r.uniform(-1, 1), gp_Dir(1, 1, 0.2));
    case 6: { gp_Ax2 a = axes(r); return new Geom_OffsetCurve(new Geom_Circle(a, 3), r.uniform(-4, 4), r.next() % 2 ? a.Direction() : a.Direction().Reversed()); }
    case 7: return new Geom_OffsetCurve(new Geom_Ellipse(axes(r), 5, 3), r.uniform(-1, 1), dir(r));
    case 8: return new Geom_Hyperbola(axes(r), 2, 1);
    case 9: return new Geom_Parabola(axes(r), 1.5);
    case 10: return new Geom_Ellipse(axes(r), 5, 3);
    default: return new Geom_Circle(axes(r), 3);
  }
}
static occ::handle<Geom2d_Curve> curve2(Rng &r, int kind) {
  gp_Ax2d a(gp_Pnt2d(r.uniform(-5, 5), r.uniform(-5, 5)), gp_Dir2d(r.uniform(-1, 1), r.uniform(0.1, 1)));
  switch (kind) {
    case 0: case 1: { int n = 2 + (int)(r.next() % 7); NCollection_Array1<gp_Pnt2d> p(1, n); NCollection_Array1<double> w(1, n); for (int i = 1; i <= n; ++i) { p(i) = gp_Pnt2d(r.uniform(-6, 6), r.uniform(-6, 6)); w(i) = r.uniform(0.3, 3); } return kind ? new Geom2d_BezierCurve(p, w) : new Geom2d_BezierCurve(p); }
    case 2: return through2(r, 4 + (int)(r.next() % 8), false);
    case 3: return through2(r, 4 + (int)(r.next() % 8), true);
    case 4: return new Geom2d_OffsetCurve(through2(r, 6, r.next() % 2), r.uniform(-1, 1));
    case 5: return new Geom2d_OffsetCurve(new Geom2d_Line(a), r.uniform(-1, 1));
    case 6: return new Geom2d_OffsetCurve(new Geom2d_Circle(a, 3), r.uniform(-4, 4));
    case 7: return new Geom2d_OffsetCurve(new Geom2d_Ellipse(a, 5, 3), r.uniform(-1, 1));
    case 8: return new Geom2d_Ellipse(a, 5, 3);
    default: return new Geom2d_Circle(a, 3);
  }
}
static occ::handle<Geom_Surface> surface(Rng &r, int kind) {
  gp_Ax3 a(axes(r));
  switch (kind) {
    case 0: case 1: { int m = 2 + (int)(r.next() % 4), n = 2 + (int)(r.next() % 4); NCollection_Array2<gp_Pnt> p(1, m, 1, n); NCollection_Array2<double> w(1, m, 1, n); for (int i = 1; i <= m; ++i) for (int j = 1; j <= n; ++j) { p(i, j) = gp_Pnt(3 * i, 3 * j, r.uniform(-4, 4)); w(i, j) = r.uniform(0.4, 2.5); } return kind ? new Geom_BezierSurface(p, w) : new Geom_BezierSurface(p); }
    case 2: case 3: { int m = 4 + (int)(r.next() % 4), n = 4 + (int)(r.next() % 4); NCollection_Array2<gp_Pnt> p(1, m, 1, n); for (int i = 1; i <= m; ++i) for (int j = 1; j <= n; ++j) { double w = 2 * M_PI * i / m; p(i, j) = kind == 2 ? gp_Pnt(3 * i, 3 * j, r.uniform(-2, 2)) : gp_Pnt((5 + r.uniform(-1, 1)) * std::cos(w), 5 * std::sin(w), 3 * j); }
      occ::handle<Geom_BSplineSurface> s = GeomAPI_PointsToBSplineSurface(p, 3, 5, GeomAbs_C2, 1e-3).Surface(); return s; }
    case 4: { occ::handle<Geom_BSplineSurface> s; NCollection_Array2<gp_Pnt> p(1, 6, 1, 4); for (int i = 1; i <= 6; ++i) for (int j = 1; j <= 4; ++j) { double w = 2 * M_PI * i / 6; p(i, j) = gp_Pnt((5 + r.uniform(-1, 1)) * std::cos(w), 5 * std::sin(w), 3 * j); }
      NCollection_Array1<double> uk(1, 7), vk(1, 3); NCollection_Array1<int> um(1, 7), vm(1, 3); for (int i = 1; i <= 7; ++i) { uk(i) = i - 1; um(i) = 1; } vk(1) = 0; vk(2) = 0.4; vk(3) = 1; vm(1) = 3; vm(2) = 1; vm(3) = 3; return new Geom_BSplineSurface(p, uk, vk, um, vm, 3, 2, true, false); }
    case 5: return new Geom_SurfaceOfLinearExtrusion(curve(r, (int)(r.next() % 12)), dir(r));
    case 6: { int n = 5; occ::handle<NCollection_HArray1<gp_Pnt>> q = new NCollection_HArray1<gp_Pnt>(1, n); for (int i = 1; i <= n; ++i) q->SetValue(i, gp_Pnt(r.uniform(3, 7), 0, 2 * i)); GeomAPI_Interpolate I(q, false, 1e-7); I.Perform(); occ::handle<Geom_Surface> s = new Geom_SurfaceOfRevolution(I.Curve(), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1))); gp_Trsf t; t.SetTransformation(a); s->Transform(t.Inverted()); return s; }
    case 7: return new Geom_SurfaceOfRevolution(new Geom_Circle(gp_Ax2(gp_Pnt(6, 0, 0), gp_Dir(0, 1, 0.2)), 2), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)));
    case 8: return new Geom_OffsetSurface(surface(r, 2), r.uniform(-0.4, 0.4));
    case 9: return new Geom_OffsetSurface(surface(r, 6), r.uniform(-0.4, 0.4));
    case 10: return new Geom_OffsetSurface(new Geom_SphericalSurface(a, 4), r.uniform(-1, 1));
    case 11: return new Geom_OffsetSurface(new Geom_ToroidalSurface(a, 6, 2), r.uniform(-1, 1));
    case 12: return new Geom_ToroidalSurface(a, 6, 2);
    case 13: return new Geom_SphericalSurface(a, 4);
    default: return new Geom_ConicalSurface(a, 0.4, 3);
  }
}
static double tol(Rng &r) { switch (r.next() % 4) { case 0: return 0; case 1: return 1e-7; case 2: return 1e-3; default: return r.uniform(0, 0.1); } }
// The whole range, a part, a short part, or one that goes beyond an end.
static std::pair<double, double> range(Rng &r, double a, double b, bool beyond) {
  if (Precision::IsInfinite(a) || Precision::IsInfinite(b)) { double c = r.uniform(-4, 4); return {c, c + r.uniform(0.1, 5)}; }
  double d = b - a;
  switch (r.next() % 5) {
    case 0: return {a, b};
    case 1: { double c = a + d * r.uniform(0, 1); return {c, c + (b - c) * r.uniform(0, 0.01)}; }
    case 2: if (beyond) { double c = a + d * r.uniform(-0.5, 0.9); return {c, c + d * r.uniform(0.1, 1)}; } [[fallthrough]];
    default: { double p = r.uniform(0, 0.7); return {a + d * p, a + d * r.uniform(p + 0.05, 1)}; }
  }
}
static std::string box(const std::function<void(Bnd_Box &)> &f) { try { Bnd_Box b; f(b); std::vector<double> v; bndo::raw(v, b); return oracle::arr(v); } catch (Standard_Failure &) { return "\"throw\""; } }
static std::string box2(const std::function<void(Bnd_Box2d &)> &f) { try { Bnd_Box2d b; f(b); std::vector<double> v; bndo::raw(v, b); return oracle::arr(v); } catch (Standard_Failure &) { return "\"throw\""; } }

static std::vector<double> xyz(const std::vector<gp_Pnt> &p) { std::vector<double> v; for (auto &q : p) v.insert(v.end(), {q.X(), q.Y(), q.Z()}); return v; }
static std::string obb(const Bnd_OBB &b) { return oracle::arr({b.Center().X(), b.Center().Y(), b.Center().Z(), b.XDirection().X(), b.XDirection().Y(), b.XDirection().Z(), b.YDirection().X(), b.YDirection().Y(), b.YDirection().Z(), b.ZDirection().X(), b.ZDirection().Y(), b.ZDirection().Z(), b.XHSize(), b.YHSize(), b.ZHSize(), (double)b.IsAABox()}); }
static void obbs(Rng &r, int k) {
  int n = k < 12 ? 1 + k / 3 : k % 3 ? 3 + (int)(r.next() % 30) : 60 + (int)(r.next() % 200);
  std::vector<gp_Pnt> p; NCollection_Array1<gp_Pnt> a(1, n); NCollection_Array1<double> t(1, n); std::vector<double> tv;
  gp_Trsf turn; turn.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), dir(r)), r.uniform(0, 3));
  for (int i = 1; i <= n; ++i) {
    gp_Pnt q(r.uniform(-6, 6), r.uniform(-3, 3), k % 5 == 0 ? 0 : r.uniform(-1, 1));
    if (k % 4 == 1) q = gp_Pnt(std::round(q.X()), std::round(q.Y()), std::round(q.Z()));  // many as far out as each other
    if (k % 7 == 6) q = gp_Pnt(q.X(), 0, 0);
    a(i) = q.Transformed(turn); p.push_back(a(i)); t(i) = r.uniform(0, 0.2); tv.push_back(t(i));
  }
  auto build = [&](bool with, bool optimal) { Bnd_OBB b; b.ReBuild(a, with ? &t : nullptr, optimal); return b; };
  Bnd_OBB plain = build(false, false), other(at(r, 8), gp_Dir(3, 4, 0), gp_Dir(-4, 3, 0), gp_Dir(0, 0, 1), r.uniform(0.1, 3), r.uniform(0.1, 3), r.uniform(0.1, 3));
  std::vector<gp_Pnt> more; std::string is; for (int i = 0; i < 6; ++i) { more.push_back(at(r, 5)); is += std::string(i ? "," : "") + (plain.IsOut(more.back()) ? "1" : "0"); }
  Bnd_OBB with_point = plain, with_box = plain; with_point.Add(more[0]); with_box.Add(other);
  out.case_("{\"name\":\"points " + std::to_string(k) + "\",\"kind\":\"obb\",\"points\":" + oracle::arr(xyz(p)) + ",\"tolerances\":" + oracle::arr(tv) + ",\"other\":" + obb(other) + ",\"more\":" + oracle::arr(xyz(more)) + ",\"out\":[" + obb(plain) + "," + obb(build(false, true)) + "," + obb(build(true, false)) + "," + obb(build(true, true)) + "," + obb(with_point) + "," + obb(with_box) + "],\"is_out\":[" + is + "],\"relations\":" + oracle::arr({(double)plain.IsOut(other), (double)plain.IsCompletelyInside(other), (double)other.IsCompletelyInside(plain), plain.SquareExtent()}) + "}");
}

int main(int argc, char **) {
  bool few = argc > 1;
  out.begin("bnd_free");
  Rng r(4711);
  for (int k = 0; k < (few ? 24 : 720); ++k) try {
    TopoDS_Edge e; B.MakeEdge(e, curve(r, k % 12), 1e-7); std::string text = check::brep_text(e);
    double f, l; occ::handle<Geom_Curve> c = BRep_Tool::Curve(TopoDS::Edge(check::brep_read(text)), f, l);
    std::string j;
    for (int i = 0; i < 4; ++i) { auto [u1, u2] = range(r, c->FirstParameter(), c->LastParameter(), true); double t = tol(r); GeomAdaptor_Curve a(c);
      j += std::string(i ? "," : "") + "[" + oracle::num(u1) + "," + oracle::num(u2) + "," + oracle::num(t) + "," + box([&](Bnd_Box &b) { BndLib_Add3dCurve::Add(a, u1, u2, t, b); }) + "," + box([&](Bnd_Box &b) { BndLib_Add3dCurve::AddOptimal(a, u1, u2, t, b); }) + "]"; }
    out.case_("{\"name\":\"curve " + std::to_string(k) + "\",\"kind\":\"curve\",\"brep\":" + check::jstr(text) + ",\"boxes\":[" + j + "]}");
  } catch (Standard_Failure &) {}
  for (int k = 0; k < (few ? 20 : 600); ++k) try {
    occ::handle<Geom_Plane> pl = new Geom_Plane(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)); TopoDS_Edge e; B.MakeEdge(e); B.UpdateEdge(e, curve2(r, k % 10), pl, TopLoc_Location(), 1e-7); std::string text = check::brep_text(e);
    double f, l; occ::handle<Geom_Surface> s; TopLoc_Location at; occ::handle<Geom2d_Curve> c; BRep_Tool::CurveOnSurface(TopoDS::Edge(check::brep_read(text)), c, s, at, f, l);
    std::string j;
    for (int i = 0; i < 4; ++i) { auto [u1, u2] = range(r, c->FirstParameter(), c->LastParameter(), true); double t = tol(r); 
      j += std::string(i ? "," : "") + "[" + oracle::num(u1) + "," + oracle::num(u2) + "," + oracle::num(t) + "," + box2([&](Bnd_Box2d &b) { BndLib_Add2dCurve::Add(c, u1, u2, t, b); }) + "," + box2([&](Bnd_Box2d &b) { BndLib_Add2dCurve::AddOptimal(c, u1, u2, t, b); }) + "]"; }
    out.case_("{\"name\":\"curve2d " + std::to_string(k) + "\",\"kind\":\"curve2d\",\"brep\":" + check::jstr(text) + ",\"boxes\":[" + j + "]}");
  } catch (Standard_Failure &) {}
  for (int k = 0; k < (few ? 30 : 450); ++k) try {
    TopoDS_Face f; B.MakeFace(f, surface(r, k % 15), 1e-7); std::string text = check::brep_text(f);
    occ::handle<Geom_Surface> s = BRep_Tool::Surface(TopoDS::Face(check::brep_read(text)));
    double a, b, c, d; s->Bounds(a, b, c, d); std::string j;
    for (int i = 0; i < 3; ++i) { auto [u1, u2] = range(r, a, b, s->IsUPeriodic()); auto [v1, v2] = range(r, c, d, s->IsVPeriodic()); double t = tol(r); GeomAdaptor_Surface ga(s);
      j += std::string(i ? "," : "") + "[" + oracle::num(u1) + "," + oracle::num(u2) + "," + oracle::num(v1) + "," + oracle::num(v2) + "," + oracle::num(t) + "," + box([&](Bnd_Box &b) { BndLib_AddSurface::Add(ga, u1, u2, v1, v2, t, b); }) + "," + box([&](Bnd_Box &b) { BndLib_AddSurface::AddOptimal(ga, u1, u2, v1, v2, t, b); }) + "]"; }
    out.case_("{\"name\":\"surface " + std::to_string(k) + "\",\"kind\":\"surface\",\"brep\":" + check::jstr(text) + ",\"boxes\":[" + j + "]}");
  } catch (Standard_Failure &) {}
  for (int k = 0; k < (few ? 20 : 300); ++k) obbs(r, k);
  out.end();
}
