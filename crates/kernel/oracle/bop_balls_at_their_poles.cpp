// Golden generator for the booleans: what the pave filler knows at its end and what the boolean makes of it, for pairs
// A ball cut by a plane (a wall of a large box) and by a second ball, beside and through its poles, as OCCT 8.0.2 does it.
#include <BRepAdaptor_Curve.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <cmath>
#include <cstdio>
#include <random>
std::mt19937_64 g(20261226);
double rnd(double a, double b) { return a + (b - a) * (g() >> 11) * 0x1.0p-53; }
gp_Dir any() { for (;;) { gp_Vec v(rnd(-1, 1), rnd(-1, 1), rnd(-1, 1)); if (v.Magnitude() > 0.1 && v.Magnitude() < 1) return gp_Dir(v); } }
void say(const TopoDS_Shape& s, bool last) {
  TopTools_IndexedMapOfShape e, f; TopExp::MapShapes(s, TopAbs_EDGE, e); TopExp::MapShapes(s, TopAbs_FACE, f);
  int circles = 0, poles = 0, others = 0; double tol = 0;
  for (int i = 1; i <= e.Extent(); ++i) {
    const TopoDS_Edge& x = TopoDS::Edge(e(i));
    if (BRep_Tool::Degenerated(x)) { ++poles; continue; }
    tol = std::max(tol, BRep_Tool::Tolerance(x));
    if (BRepAdaptor_Curve(x).GetType() == GeomAbs_Circle) ++circles; else ++others;
  }
  GProp_GProps p; BRepGProp::VolumeProperties(s, p, 1e-9);
  printf("\"faces\":%d,\"circles\":%d,\"others\":%d,\"poles\":%d,\"tol\":%.3g,\"volume\":%.12g,\"valid\":%s}%s\n", f.Extent(), circles, others, poles, tol, p.Mass(),
         BRepCheck_Analyzer(s).IsValid() ? "true" : "false", last ? "" : ",");
}
int main() {
  printf("{\"oracle\":\"bop_balls_at_their_poles\",\"occt\":\"8.0.2\",\"cases\":[\n");
  const int planes = 200, balls = 60;
  for (int i = 0; i < planes + balls; ++i) {
    double r = rnd(1, 20); gp_Pnt pole(0, 0, i % 2 ? r : -r);
    TopoDS_Shape ball = BRepPrimAPI_MakeSphere(r).Shape();
    // Where it passes: the pole itself, beside it by a hair to a tenth, both poles, or anywhere.
    double off = i % 4 == 0 ? 0 : i % 4 == 1 ? std::pow(10, rnd(-8, -1)) : 0;
    if (i < planes) {
      gp_Dir n = any(); gp_Pnt at;
      if (i % 4 == 2) { n = gp_Dir(n.X(), n.Y(), 0); at = gp_Pnt(0, 0, 0); }
      else if (i % 4 == 3) at = gp_Pnt(gp_XYZ(n.XYZ()) * rnd(-0.95 * r, 0.95 * r));
      else at = pole.Translated(gp_Vec(n) * off);
      gp_Ax2 a(at, n); // the wall of the box that cuts goes through `at`, normal to `n`
      gp_Pnt c = at.Translated(gp_Vec(a.XDirection()) * (-3 * r) + gp_Vec(a.YDirection()) * (-3 * r));
      TopoDS_Shape box = BRepPrimAPI_MakeBox(gp_Ax2(c, n, a.XDirection()), 6 * r, 6 * r, 6 * r).Shape();
      gp_Dir x = a.XDirection();
      BRepAlgoAPI_Common o(ball, box);
      printf("{\"r\":%.17g,\"at\":[%.17g,%.17g,%.17g],\"n\":[%.17g,%.17g,%.17g],\"x\":[%.17g,%.17g,%.17g],", r, c.X(), c.Y(), c.Z(), n.X(), n.Y(), n.Z(), x.X(), x.Y(), x.Z());
      say(o.Shape(), false);
    } else {
      double s = rnd(0.3 * r, 1.5 * r); gp_Dir n = any();
      gp_Pnt at = i % 4 == 3 ? gp_Pnt(gp_XYZ(n.XYZ()) * rnd(std::abs(r - s) + 0.05 * r, r + s - 0.05 * r)) : pole.Translated(gp_Vec(n) * (s + off));
      TopoDS_Shape other = BRepPrimAPI_MakeSphere(at, s).Shape();
      BRepAlgoAPI_Common o(ball, other);
      printf("{\"r\":%.17g,\"at\":[%.17g,%.17g,%.17g],\"s\":%.17g,", r, at.X(), at.Y(), at.Z(), s);
      say(o.Shape(), i + 1 == planes + balls);
    }
  }
  printf("]}\n");
}
