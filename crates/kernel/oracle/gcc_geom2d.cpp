// Geom2dGcc: every constructor of the classes that take curves of any kind, on lines, circles, ellipses, Bezier and
// B-spline curves. A curve is written as first last kind and what it is made of:
//   0 line: x y dx dy | 1 circle: x y, X direction, Y direction, r | 2 ellipse: the same, two radii
//   3 B-spline: poles, their coordinates, weights or none (count first), knots, multiplicities, degree
//   4 Bezier curve: poles, their coordinates, weights or none | 5 hyperbola: as 2 | 6 parabola: as 1, focal length
//   7 offset curve: the distance and the basis curve, a kind and what it is made of | 8 periodic B-spline: as 3
// Argument: figures per constructor (default 8).
#include "gcc_common.hxx"
#include <Geom2dAdaptor_Curve.hxx>
#include <Geom2dGcc_Circ2d2TanOn.hxx>
#include <Geom2dGcc_Circ2d2TanRad.hxx>
#include <Geom2dGcc_Circ2d3Tan.hxx>
#include <Geom2dGcc_Circ2dTanCen.hxx>
#include <Geom2dGcc_Circ2dTanOnRad.hxx>
#include <Geom2dGcc_Lin2d2Tan.hxx>
#include <Geom2dGcc_Lin2dTanObl.hxx>
#include <Geom2dGcc_QualifiedCurve.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_BezierCurve.hxx>
#include <Geom2d_CartesianPoint.hxx>
#include <Geom2d_Circle.hxx>
#include <Geom2d_Ellipse.hxx>
#include <Geom2d_Hyperbola.hxx>
#include <Geom2d_Line.hxx>
#include <Geom2d_OffsetCurve.hxx>
#include <Geom2d_Parabola.hxx>
#include <cstdlib>
using namespace gcc;
using Point = occ::handle<Geom2d_Point>;

inline void in(V &v, const occ::handle<Geom2d_Curve> &c) {
  auto poles = [&](const auto &b) {
    put(v, (double)b->NbPoles());
    for (int i = 1; i <= b->NbPoles(); i++) put(v, b->Pole(i));
    put(v, b->IsRational() ? (double)b->NbPoles() : 0.);
    if (b->IsRational()) for (int i = 1; i <= b->NbPoles(); i++) put(v, b->Weight(i));
  };
  if (auto x = occ::down_cast<Geom2d_Line>(c)) { put(v, 0.); put(v, x->Lin2d()); }
  else if (auto x = occ::down_cast<Geom2d_Circle>(c)) { put(v, 1.); put(v, x->Circ2d()); }
  else if (auto x = occ::down_cast<Geom2d_Ellipse>(c)) { put(v, 2.); put(v, x->Elips2d()); }
  else if (auto x = occ::down_cast<Geom2d_BezierCurve>(c)) { put(v, 4.); poles(x); }
  else if (auto x = occ::down_cast<Geom2d_Hyperbola>(c)) { put(v, 5.); put(v, x->Hypr2d()); }
  else if (auto x = occ::down_cast<Geom2d_Parabola>(c)) { put(v, 6.); put(v, x->Parab2d()); }
  else if (auto x = occ::down_cast<Geom2d_OffsetCurve>(c)) { put(v, 7.); put(v, x->Offset()); in(v, x->BasisCurve()); }
  else {
    auto b = occ::down_cast<Geom2d_BSplineCurve>(c);
    put(v, b->IsPeriodic() ? 8. : 3.);
    poles(b);
    put(v, (double)b->NbKnots());
    for (int i = 1; i <= b->NbKnots(); i++) put(v, b->Knot(i));
    for (int i = 1; i <= b->NbKnots(); i++) put(v, (double)b->Multiplicity(i));
    put(v, (double)b->Degree());
  }
}
inline void in(V &v, const Geom2dAdaptor_Curve &c) {
  put(v, c.FirstParameter());
  put(v, c.LastParameter());
  in(v, c.Curve());
}
inline void in(V &v, const Geom2dGcc_QualifiedCurve &c) { in(v, c.Qualified()); put(v, (double)c.Qualifier()); }
inline void in(V &v, const Point &p) { put(v, p->Pnt2d()); }

static Geom2dAdaptor_Curve spline(Gen &g) {
  int deg = 1 + g.pick(4), spans = 1 + g.pick(4);
  bool rat = g.pick(4) == 0;
  std::vector<double> k{0};
  std::vector<int> m{deg + 1};
  int np = deg + 1;
  for (int i = 0; i < spans; i++) k.push_back(k.back() + (g.pick(2) ? 1 : g.r.uniform(0.2, 2)));
  for (int i = 1; i < spans; i++) { m.push_back(g.pick(5) ? 1 : deg); np += m.back(); }
  m.push_back(deg + 1);
  NCollection_Array1<gp_Pnt2d> p(1, np);
  NCollection_Array1<double> w(1, np), K(1, spans + 1);
  NCollection_Array1<int> M(1, spans + 1);
  // A path that wanders without turning on the spot.
  gp_Pnt2d q = g.pnt();
  double a = g.r.uniform(-3, 3);
  for (int i = 1; i <= np; i++) {
    p(i) = q;
    w(i) = g.r.uniform(0.5, 2);
    a += g.r.uniform(-1, 1);
    double d = g.r.uniform(0.5, 3);
    q.SetCoord(q.X() + d * std::cos(a), q.Y() + d * std::sin(a));
  }
  for (int i = 0; i <= spans; i++) { K(i + 1) = k[i]; M(i + 1) = m[i]; }
  occ::handle<Geom2d_Curve> c = rat ? new Geom2d_BSplineCurve(p, w, K, M, deg) : new Geom2d_BSplineCurve(p, K, M, deg);
  return Geom2dAdaptor_Curve(c);
}
/// Another source of curves, when set.
static std::function<Geom2dAdaptor_Curve(Gen &, bool)> other_curve;
/// `any`: also a line or a circle.
static Geom2dAdaptor_Curve curve(Gen &g, bool any = true) {
  if (other_curve) return other_curve(g, any);
  int k = any ? g.pick(10) : 5 + g.pick(5);
  if (k < 2) {
    gp_Lin2d l = g.lin();
    if (g.pick(2)) return Geom2dAdaptor_Curve(new Geom2d_Line(l));
    double a = g.r.uniform(-5, 0);
    return Geom2dAdaptor_Curve(new Geom2d_Line(l), a, a + g.r.uniform(1, 10));
  }
  if (k < 5) {
    gp_Circ2d c = g.circ();
    if (g.pick(2)) return Geom2dAdaptor_Curve(new Geom2d_Circle(c));
    double a = g.r.uniform(0, 5);
    return Geom2dAdaptor_Curve(new Geom2d_Circle(c), a, a + g.r.uniform(0.5, 6));
  }
  if (k < 6) {
    gp_Circ2d c = g.circ();
    return Geom2dAdaptor_Curve(new Geom2d_Ellipse(gp_Elips2d(c.Axis(), c.Radius() * g.r.uniform(1.1, 3), c.Radius())));
  }
  return spline(g);
}
static double param(Gen &g, const Geom2dAdaptor_Curve &c) {
  double a = std::max(c.FirstParameter(), -5.), b = std::min(c.LastParameter(), 5.);
  return g.r.uniform(a, std::max(a, b));
}
static Geom2dGcc_QualifiedCurve qual(Gen &g, const Geom2dAdaptor_Curve &c) {
  GccEnt_Position q = g.qual();
  // Lines refuse to be enclosed by the solution; ask them less often.
  if (c.GetType() == GeomAbs_Line && q == GccEnt_enclosing && g.pick(4)) q = GccEnt_unqualified;
  return Geom2dGcc_QualifiedCurve(c, q);
}

template <class S> bool count(V &v, const S &s) {
  put(v, s.IsDone() ? 1. : 0.);
  size_t n = v.size();
  guarded(v, [&] { put(v, (double)s.NbSolutions()); });
  return v[n] > 0;
}
template <class S> void qual1(V &v, const S &s, int i) {
  guarded(v, [&] { GccEnt_Position a = GccEnt_noqualifier; s.WhichQualifier(i, a); put(v, a); });
}
template <class S> void qual2(V &v, const S &s, int i) {
  guarded(v, [&] { GccEnt_Position a = GccEnt_noqualifier, b = a; s.WhichQualifier(i, a, b); put(v, a); put(v, b); });
}
template <class S> void same1(V &v, const S &s, int i) { guarded(v, [&] { put(v, s.IsTheSame1(i) ? 1. : 0.); }); }
template <class S> void same2(V &v, const S &s, int i) { guarded(v, [&] { put(v, s.IsTheSame2(i) ? 1. : 0.); }); }
template <class S> void center3(V &v, const S &s, int i) {
  guarded(v, [&] { double a; gp_Pnt2d p; s.CenterOn3(i, a, p); put(v, a); put(v, p); });
}
template <class S> void solution(V &v, const S &s, int i) { guarded(v, [&] { put(v, s.ThisSolution(i)); }); }
#define SOLUTIONS if (count(v, s)) for (int i = 1; i <= s.NbSolutions(); i++)
void answer(V &v, const Geom2dGcc_Circ2d2TanRad &s) {
  SOLUTIONS {
    solution(v, s, i); qual2(v, s, i); tangency(v, &Geom2dGcc_Circ2d2TanRad::Tangency1, s, i);
    tangency(v, &Geom2dGcc_Circ2d2TanRad::Tangency2, s, i); same1(v, s, i); same2(v, s, i);
  }
}
void answer(V &v, const Geom2dGcc_Circ2d2TanOn &s) {
  SOLUTIONS {
    solution(v, s, i); qual2(v, s, i); tangency(v, &Geom2dGcc_Circ2d2TanOn::Tangency1, s, i);
    tangency(v, &Geom2dGcc_Circ2d2TanOn::Tangency2, s, i); center3(v, s, i); same1(v, s, i); same2(v, s, i);
  }
}
void answer(V &v, const Geom2dGcc_Circ2d3Tan &s) {
  SOLUTIONS {
    solution(v, s, i);
    guarded(v, [&] { GccEnt_Position a, b, c; s.WhichQualifier(i, a, b, c); put(v, a); put(v, b); put(v, c); });
    tangency(v, &Geom2dGcc_Circ2d3Tan::Tangency1, s, i); tangency(v, &Geom2dGcc_Circ2d3Tan::Tangency2, s, i);
    tangency(v, &Geom2dGcc_Circ2d3Tan::Tangency3, s, i); same1(v, s, i); same2(v, s, i);
    guarded(v, [&] { put(v, s.IsTheSame3(i) ? 1. : 0.); });
  }
}
void answer(V &v, const Geom2dGcc_Circ2dTanCen &s) {
  SOLUTIONS { solution(v, s, i); qual1(v, s, i); tangency(v, &Geom2dGcc_Circ2dTanCen::Tangency1, s, i); same1(v, s, i); }
}
void answer(V &v, const Geom2dGcc_Circ2dTanOnRad &s) {
  SOLUTIONS {
    solution(v, s, i); qual1(v, s, i); tangency(v, &Geom2dGcc_Circ2dTanOnRad::Tangency1, s, i); center3(v, s, i); same1(v, s, i);
  }
}
void answer(V &v, const Geom2dGcc_Lin2d2Tan &s) {
  SOLUTIONS {
    solution(v, s, i); qual2(v, s, i); tangency(v, &Geom2dGcc_Lin2d2Tan::Tangency1, s, i);
    tangency(v, &Geom2dGcc_Lin2d2Tan::Tangency2, s, i);
  }
}
void answer(V &v, const Geom2dGcc_Lin2dTanObl &s) {
  SOLUTIONS {
    solution(v, s, i); qual1(v, s, i); tangency(v, &Geom2dGcc_Lin2dTanObl::Tangency1, s, i);
    tangency(v, &Geom2dGcc_Lin2dTanObl::Intersection2, s, i);
  }
}

/// Every constructor on `n` figures of the generator.
void figures(Gen &g, int n) {
  auto point = [&] { return Point(new Geom2d_CartesianPoint(g.pnt())); };
#define EACH for (int k = 0; k < n; k++)
  // The class that rounds corners, twice as often and also on curves that meet.
  EACH { auto a = curve(g), b = curve(g); auto p = qual(g, a), q = qual(g, b); double r = g.radius();
         run<Geom2dGcc_Circ2d2TanRad>("Circ2d2TanRad.curve_curve", p, q, r, g.tol()); }
  EACH { auto a = curve(g, false), b = curve(g, false); auto p = qual(g, a), q = qual(g, b); double r = g.r.uniform(0.05, 2);
         run<Geom2dGcc_Circ2d2TanRad>("Circ2d2TanRad.curve_curve", p, q, r, g.tol()); }
  EACH { auto a = curve(g); auto p = qual(g, a); Point c = point(); double r = g.radius(); run<Geom2dGcc_Circ2d2TanRad>("Circ2d2TanRad.curve_pnt", p, c, r, g.tol()); }
  EACH { Point a = point(), b = point(); double r = g.radius(); run<Geom2dGcc_Circ2d2TanRad>("Circ2d2TanRad.pnt_pnt", a, b, r, g.tol()); }
  EACH { auto a = curve(g), b = curve(g), c = curve(g); auto p = qual(g, a), q = qual(g, b); double u = param(g, a), v = param(g, b), w = param(g, c);
         run<Geom2dGcc_Circ2d2TanOn>("Circ2d2TanOn.curve_curve_curve", p, q, c, g.tol(), u, v, w); }
  EACH { auto a = curve(g), c = curve(g); auto p = qual(g, a); Point b = point(); double u = param(g, a), w = param(g, c);
         run<Geom2dGcc_Circ2d2TanOn>("Circ2d2TanOn.curve_pnt_curve", p, b, c, g.tol(), u, w); }
  EACH { auto c = curve(g); Point a = point(), b = point(); run<Geom2dGcc_Circ2d2TanOn>("Circ2d2TanOn.pnt_pnt_curve", a, b, c, g.tol()); }
  EACH { auto a = curve(g), b = curve(g), c = curve(g); auto p = qual(g, a), q = qual(g, b), r = qual(g, c);
         double u = param(g, a), v = param(g, b), w = param(g, c); run<Geom2dGcc_Circ2d3Tan>("Circ2d3Tan.curve_curve_curve", p, q, r, g.tol(), u, v, w); }
  EACH { auto a = curve(g), b = curve(g); auto p = qual(g, a), q = qual(g, b); Point c = point(); double u = param(g, a), v = param(g, b);
         run<Geom2dGcc_Circ2d3Tan>("Circ2d3Tan.curve_curve_pnt", p, q, c, g.tol(), u, v); }
  EACH { auto a = curve(g); auto p = qual(g, a); Point b = point(), c = point(); double u = param(g, a); run<Geom2dGcc_Circ2d3Tan>("Circ2d3Tan.curve_pnt_pnt", p, b, c, g.tol(), u); }
  EACH { Point a = point(), b = point(), c = point(); run<Geom2dGcc_Circ2d3Tan>("Circ2d3Tan.pnt_pnt_pnt", a, b, c, g.tol()); }
  EACH { auto a = curve(g); auto p = qual(g, a); Point c = point(); run<Geom2dGcc_Circ2dTanCen>("Circ2dTanCen.curve_pnt", p, c, g.tol()); }
  EACH { auto a = curve(g), c = curve(g); auto p = qual(g, a); double r = g.radius(); run<Geom2dGcc_Circ2dTanOnRad>("Circ2dTanOnRad.curve_curve", p, c, r, g.tol()); }
  EACH { auto c = curve(g); Point a = point(); double r = g.radius(); run<Geom2dGcc_Circ2dTanOnRad>("Circ2dTanOnRad.pnt_curve", a, c, r, g.tol()); }
  EACH { auto a = curve(g), b = curve(g); auto p = qual(g, a), q = qual(g, b); run<Geom2dGcc_Lin2d2Tan>("Lin2d2Tan.curve_curve", p, q, 1e-6); }
  EACH { auto a = curve(g); auto p = qual(g, a); gp_Pnt2d c = g.pnt(); run<Geom2dGcc_Lin2d2Tan>("Lin2d2Tan.curve_pnt", p, c, 1e-6); }
  EACH { auto a = curve(g), b = curve(g); auto p = qual(g, a), q = qual(g, b); double u = param(g, a), v = param(g, b); run<Geom2dGcc_Lin2d2Tan>("Lin2d2Tan.curve_curve_from", p, q, 1e-6, u, v); }
  EACH { auto a = curve(g); auto p = qual(g, a); gp_Pnt2d c = g.pnt(); double u = param(g, a); run<Geom2dGcc_Lin2d2Tan>("Lin2d2Tan.curve_pnt_from", p, c, 1e-6, u); }
  EACH { auto a = curve(g); auto p = qual(g, a); gp_Lin2d c = g.lin(); run<Geom2dGcc_Lin2dTanObl>("Lin2dTanObl.curve_lin", p, c, 1e-6, g.r.uniform(-3, 3)); }
  EACH { auto a = curve(g); auto p = qual(g, a); gp_Lin2d c = g.lin(); double u = param(g, a); run<Geom2dGcc_Lin2dTanObl>("Lin2dTanObl.curve_lin_from", p, c, 1e-6, u, g.r.uniform(-3, 3)); }
}
#ifndef GCC_FIGURES_ONLY
int main(int argc, char **argv) {
  int n = argc > 1 ? std::atoi(argv[1]) : 8;
  Gen g(20261226);
  out.begin("gcc_geom2d");
  figures(g, n);
  out.end();
}
#endif
