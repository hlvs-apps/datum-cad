// BRepTopAdaptor_FClass2d on narrow faces: slivers between two arcs or two splines, crescents, faces whose wire runs
// back over itself. Their polygon is refined with GCPnts_QuasiUniformDeflection until it follows the wire more
// closely than the face is wide.
// Case: {"name", "brep": .brep text of the face, "inf": PerformInfinitePoint, "p": [u, v, Perform(P, false),
//        Perform(P, true), TestOnRestriction(P, 1e-5, false), ...]}. States: 0 IN, 1 OUT, 2 ON, 3 UNKNOWN.
#include "check_common.hxx"
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepLib.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <BRepTools.hxx>
#include <GC_MakeSegment.hxx>
#include <Geom2dAPI_Interpolate.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Plane.hxx>
#include <gp_Circ.hxx>
using oracle::Rng;
static oracle::Out out;

static void run(Rng &r, const std::string &name, const TopoDS_Shape &s0, const std::vector<gp_Pnt2d> &on) {
  std::string text = check::brep_text(s0);
  TopoDS_Face f = TopoDS::Face(check::brep_read(text));
  std::string j = "{\"name\":" + check::jstr(name) + ",\"brep\":" + check::jstr(text);
  try {
    BRepTopAdaptor_FClass2d c(f, 1e-7);
    double u0, u1, v0, v1;
    BRepTools::UVBounds(f, u0, u1, v0, v1);
    j += ",\"inf\":" + std::to_string((int)c.PerformInfinitePoint()) + ",\"p\":[";
    for (int i = 0; i < 24; ++i) {
      gp_Pnt2d p(r.uniform(u0 - 0.1 * (u1 - u0), u1 + 0.1 * (u1 - u0)), r.uniform(v0 - 0.1 * (v1 - v0), v1 + 0.1 * (v1 - v0)));
      if (i < 16 && !on.empty()) p = on[r.next() % on.size()].Translated(gp_Vec2d(r.uniform(-1, 1), r.uniform(-1, 1)) * std::pow(10., -r.uniform(3, 8)));
      j += (i ? "," : "") + oracle::arr({p.X(), p.Y(), (double)c.Perform(p, false), (double)c.Perform(p, true), (double)c.TestOnRestriction(p, 1e-5, false)});
    }
    j += "]";
  } catch (Standard_Failure &) { j += ",\"e\":1"; }
  out.case_(j + "}");
}

static TopoDS_Edge seg(const gp_Pnt &a, const gp_Pnt &b) { return BRepBuilderAPI_MakeEdge(a, b).Edge(); }

int main() {
  out.begin("classify_thin");
  Rng r(77);
  occ::handle<Geom_Plane> pl = new Geom_Plane(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1));
  for (double t : {1e-1, 1e-2, 1e-3, 1e-4, 1e-5, 1e-6, 1e-7}) for (double R : {1.0, 30.0}) {
    double q = R - t; gp_Ax2 ax(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1));
    BRepBuilderAPI_MakeWire w(BRepBuilderAPI_MakeEdge(gp_Circ(ax, R), 0, M_PI).Edge(), seg(gp_Pnt(-R, 0, 0), gp_Pnt(-q, 0, 0)));
    w.Add(BRepBuilderAPI_MakeEdge(gp_Circ(ax, q), 0, M_PI).Edge()); w.Add(seg(gp_Pnt(q, 0, 0), gp_Pnt(R, 0, 0)));
    if (!w.IsDone()) continue;
    std::vector<gp_Pnt2d> on;
    for (int i = 1; i < 8; ++i) for (double k : {0.0, 0.5, 1.0}) on.push_back(gp_Pnt2d((R - t * k) * std::cos(i * 0.39), (R - t * k) * std::sin(i * 0.39)));
    run(r, "arcs " + oracle::num(t) + " apart, radius " + oracle::num(R), BRepBuilderAPI_MakeFace(pl, w.Wire(), true).Shape(), on);
  }
  for (int k = 0; k < 12; ++k) {  // between a spline and its copy a little to the side
    double t = std::pow(10., -1 - 0.5 * k);
    occ::handle<NCollection_HArray1<gp_Pnt>> a = new NCollection_HArray1<gp_Pnt>(1, 6);
    for (int i = 1; i <= 6; ++i) a->SetValue(i, gp_Pnt(i * 2, r.uniform(-1.5, 1.5), 0));
    GeomAPI_Interpolate I(a, false, 1e-7); I.Perform();
    occ::handle<Geom_BSplineCurve> c = I.Curve(), d = occ::down_cast<Geom_BSplineCurve>(c->Translated(gp_Vec(0, t, 0)));
    BRepBuilderAPI_MakeWire w(BRepBuilderAPI_MakeEdge(c).Edge(), seg(c->EndPoint(), d->EndPoint()));
    w.Add(BRepBuilderAPI_MakeEdge(d).Edge()); w.Add(seg(d->StartPoint(), c->StartPoint()));
    if (!w.IsDone()) continue;
    std::vector<gp_Pnt2d> on;
    for (int i = 0; i < 9; ++i) for (double m : {0.0, 0.5, 1.0}) { gp_Pnt p = c->Value(c->FirstParameter() + (c->LastParameter() - c->FirstParameter()) * (i + 0.37) / 9); on.push_back(gp_Pnt2d(p.X(), p.Y() + m * t)); }
    run(r, "splines " + oracle::num(t) + " apart", BRepBuilderAPI_MakeFace(pl, w.Wire(), true).Shape(), on);
  }
  for (int k = 0; k < 10; ++k) {  // crescents: two arcs with the same ends
    double s = std::pow(10., -0.5 * k);
    BRepBuilderAPI_MakeWire w;
    gp_Pnt A(-1, 0, 0), B(1, 0, 0);
    double R1 = 1.3, h = std::sqrt(R1 * R1 - 1), R2 = 1.3 + s, g = std::sqrt(R2 * R2 - 1);
    w.Add(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(0, -h, 0), gp_Dir(0, 0, 1)), R1), B, A).Edge());
    w.Add(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(0, -g, 0), gp_Dir(0, 0, 1)), R2), B, A).Edge());
    if (!w.IsDone()) continue;
    std::vector<gp_Pnt2d> on;
    for (int i = -4; i <= 4; ++i) { double x = i * 0.2; on.push_back(gp_Pnt2d(x, std::sqrt(R1 * R1 - x * x) - h)); on.push_back(gp_Pnt2d(x, std::sqrt(R2 * R2 - x * x) - g)); }
    run(r, "crescent " + oracle::num(s), BRepBuilderAPI_MakeFace(pl, w.Wire(), true).Shape(), on);
  }
  for (int k = 0; k < 8; ++k) {  // narrow rings on a cylinder, open along the way round
    double t = std::pow(10., -1 - k * 0.7);
    occ::handle<Geom_CylindricalSurface> cy = new Geom_CylindricalSurface(gp_Ax3(), 3);
    occ::handle<NCollection_HArray1<gp_Pnt2d>> a = new NCollection_HArray1<gp_Pnt2d>(1, 8);
    std::vector<gp_Pnt2d> on;
    for (int i = 0; i < 4; ++i) { double x = 0.5 + i * 1.1, y = r.uniform(-1, 1); a->SetValue(i + 1, gp_Pnt2d(x, y)); a->SetValue(8 - i, gp_Pnt2d(x, y + t)); on.push_back(gp_Pnt2d(x, y)); on.push_back(gp_Pnt2d(x, y + t / 2)); }
    Geom2dAPI_Interpolate I(a, true, 1e-12); I.Perform(); if (!I.IsDone()) continue;
    TopoDS_Edge e = BRepBuilderAPI_MakeEdge(I.Curve(), cy).Edge(); BRepLib::BuildCurves3d(e);
    run(r, "loop on a cylinder " + oracle::num(t), BRepBuilderAPI_MakeFace(cy, BRepBuilderAPI_MakeWire(e).Wire(), true).Shape(), on);
  }
  out.end();
}
