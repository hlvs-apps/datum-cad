// GeomGridEval_OffsetCurve::EvaluateGrid over every kind of basis curve; the test builds the same curves.
#include "oracle.hxx"

#include <GeomGridEval_Curve.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_Circle.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_Hyperbola.hxx>
#include <Geom_Line.hxx>
#include <Geom_OffsetCurve.hxx>
#include <Geom_Parabola.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <gp_Ax2.hxx>

int main() {
  oracle::Out out;
  out.begin("geom_offset_grid");
  const gp_Ax2 ax(gp_Pnt(1, 2, 3), gp_Dir(0.36, 0.48, 0.8), gp_Dir(0.8, -0.6, 0));
  NCollection_Array1<gp_Pnt> p(1, 7);
  NCollection_Array1<double> w(1, 7);
  for (int i = 1; i <= 7; ++i) {
    p(i) = gp_Pnt(i * 1.1, (i * i) % 5 * 0.7, (i * 3) % 4 * 0.3);
    w(i) = 1 + (i % 3) * 0.25;
  }
  NCollection_Array1<double> k(1, 4);
  NCollection_Array1<int> m(1, 4), mp(1, 4);
  k(1) = 0; k(2) = 0.7; k(3) = 1.9; k(4) = 3;
  m(1) = m(4) = 4; m(2) = 1; m(3) = 2;
  mp(1) = mp(4) = 2; mp(2) = 3; mp(3) = 2;
  const std::vector<occ::handle<Geom_Curve>> basis = {
    new Geom_Line(gp_Pnt(1, 2, 3), gp_Dir(0.6, 0.8, 0)), new Geom_Circle(ax, 2.5), new Geom_Ellipse(ax, 3.1, 1.7), new Geom_Hyperbola(ax, 1.2, 0.9), new Geom_Parabola(ax, 0.8),
    new Geom_BezierCurve(p), new Geom_BezierCurve(p, w), new Geom_BSplineCurve(p, k, m, 3), new Geom_BSplineCurve(p, w, k, m, 3), new Geom_BSplineCurve(p, w, k, mp, 3, true),
    new Geom_TrimmedCurve(new Geom_Circle(ax, 1.5), 0.1, 2)};
  for (size_t c = 0; c < basis.size(); ++c) {
    const occ::handle<Geom_Curve> o = new Geom_OffsetCurve(basis[c], 0.37, gp_Dir(0.1, -0.2, 0.9), true);
    // Few in a span, then many.
    const std::vector<double> at = {0.05, 0.2, 0.75, 0.8, 0.81, 0.95, 1.0};
    NCollection_Array1<double> ps(1, int(at.size()));
    const double end = c >= 7 && c <= 9 ? 3 : 1;
    for (size_t i = 0; i < at.size(); ++i) ps(int(i) + 1) = at[i] * end;
    const NCollection_Array1<gp_Pnt> g = GeomGridEval_Curve(o).EvaluateGrid(ps);
    std::vector<double> in, xyz;
    for (int i = 1; i <= ps.Length(); ++i) {
      in.push_back(ps(i));
      for (int j = 1; j <= 3; ++j) xyz.push_back(g(i).Coord(j));
    }
    out.case_("{\"curve\":" + std::to_string(c) + ",\"at\":" + oracle::arr(in) + ",\"points\":" + oracle::arr(xyz) + "}");
  }
  out.end();
}
