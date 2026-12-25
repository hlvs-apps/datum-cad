// Geom2dGcc on the figures of check_gcc.hxx and on curves that gcc_geom2d does not make: Bezier curves, hyperbolas,
// parabolas, offset curves, periodic and closed splines, splines without a tangent at a point, pieces of
// all of them, arcs over the seam.
// Case: as gcc_geom2d.cpp says. Arguments: figures per constructor (default 8), seed.
// Which numbers OCCT never wrote: unwritten.py. In the goldens "fault" marks figures whose function is 0 / 0
// ("panic", occt-gcc/tests/no_number.rs) or on which OCCT reads outside an array ("range", Adaptor2d_OffsetCurve on an
// empty range).
#define GCC_FIGURES_ONLY
#include "gcc_geom2d.cpp"
#include "check_gcc.hxx"
#include <Geom2dConvert.hxx>

static occ::handle<Geom2d_Curve> periodic(Gen &g) {
  int deg = 2 + g.pick(2), n = deg + 2 + g.pick(4);
  NCollection_Array1<gp_Pnt2d> p(1, n);
  NCollection_Array1<double> k(1, n + 1);
  NCollection_Array1<int> m(1, n + 1);
  gp_Pnt2d c = g.pnt();
  double R = g.r.uniform(1, 5);
  for (int i = 1; i <= n; i++) {
    double a = 2 * M_PI * i / n, q = R * g.r.uniform(0.6, 1.4);
    p(i) = gp_Pnt2d(c.X() + q * std::cos(a), c.Y() + q * std::sin(a));
  }
  for (int i = 1; i <= n + 1; i++) { k(i) = i; m(i) = 1; }
  return new Geom2d_BSplineCurve(p, k, m, deg, true);
}
static occ::handle<Geom2d_Curve> bezier(Gen &g) {
  int n = 2 + g.pick(6);
  NCollection_Array1<gp_Pnt2d> p(1, n);
  NCollection_Array1<double> w(1, n);
  gp_Pnt2d q = g.pnt();
  double a = g.r.uniform(-3, 3);
  for (int i = 1; i <= n; i++) {
    p(i) = q;
    w(i) = g.r.uniform(0.5, 2);
    a += g.r.uniform(-1.2, 1.2);
    double d = g.r.uniform(0.5, 3);
    q.SetCoord(q.X() + d * std::cos(a), q.Y() + d * std::sin(a));
  }
  if (g.pick(3) == 0) return new Geom2d_BezierCurve(p, w);
  return new Geom2d_BezierCurve(p);
}
/// Poles on one line or on one spot: a curve without a tangent somewhere.
static occ::handle<Geom2d_Curve> degenerate(Gen &g) {
  int n = 3 + g.pick(4), twice = g.pick(n + 1);
  NCollection_Array1<gp_Pnt2d> p(1, n);
  gp_Pnt2d q = g.pnt();
  double a = g.r.uniform(-3, 3), turn = g.pick(2) ? 0 : 1;
  for (int i = 1; i <= n; i++) {
    p(i) = q;
    if (i == twice) continue;
    a += turn * g.r.uniform(-1.2, 1.2);
    q.SetCoord(q.X() + 1.5 * std::cos(a), q.Y() + 1.5 * std::sin(a));
  }
  if (g.pick(2)) return new Geom2d_BezierCurve(p);
  NCollection_Array1<double> k(1, n - 1);
  NCollection_Array1<int> m(1, n - 1);
  for (int i = 1; i < n; i++) { k(i) = i; m(i) = i == 1 || i == n - 1 ? 3 : 1; }
  if (n == 3) return new Geom2d_BezierCurve(p);
  return new Geom2d_BSplineCurve(p, k, m, 2);
}
static Geom2dAdaptor_Curve piece(Gen &g, const occ::handle<Geom2d_Curve> &c, double a, double b) {
  if (g.pick(2)) return Geom2dAdaptor_Curve(c, a, b);
  double u = g.r.uniform(a, b), v = g.r.uniform(a, b);
  if (std::abs(u - v) < 0.1 * (b - a)) return Geom2dAdaptor_Curve(c, a, b);
  return Geom2dAdaptor_Curve(c, std::min(u, v), std::max(u, v));
}
static Geom2dAdaptor_Curve any_curve(Gen &g, bool any) {
  int k = any ? g.pick(13) : 3 + g.pick(10);
  if (k == 0) {
    gp_Lin2d l = g.lin();
    if (g.pick(2)) return Geom2dAdaptor_Curve(new Geom2d_Line(l));
    double a = g.r.uniform(-9, 2);
    return Geom2dAdaptor_Curve(new Geom2d_Line(l), a, a + g.r.uniform(1, 12));
  }
  if (k < 3) {
    gp_Circ2d c = g.circ();
    if (g.pick(3) == 0) return Geom2dAdaptor_Curve(new Geom2d_Circle(c));
    double a = g.r.uniform(-3, 6);
    return Geom2dAdaptor_Curve(new Geom2d_Circle(c), a, a + g.r.uniform(0.5, 6.2));
  }
  gp_Circ2d c = g.circ();
  if (c.Radius() < 0.05 || c.Radius() > 50) c.SetRadius(2);
  gp_Ax22d ax = c.Axis();
  switch (k) {
    case 3: return piece(g, new Geom2d_Ellipse(gp_Elips2d(ax, c.Radius() * g.r.uniform(1.05, 3), c.Radius())), 0, 2 * M_PI);
    case 4: return piece(g, new Geom2d_Hyperbola(gp_Hypr2d(ax, c.Radius(), g.r.uniform(0.3, 3))), -2, 2);
    case 5: return piece(g, new Geom2d_Parabola(gp_Parab2d(ax, g.r.uniform(0.2, 2))), -5, 5);
    case 6: return piece(g, bezier(g), 0, 1);
    case 7: { auto b = periodic(g); return piece(g, b, b->FirstParameter(), b->LastParameter()); }
    case 8: {
      occ::handle<Geom2d_Curve> b = g.pick(2) ? periodic(g) : occ::handle<Geom2d_Curve>(new Geom2d_Ellipse(gp_Elips2d(ax, c.Radius() * 1.5, c.Radius())));
      occ::handle<Geom2d_Curve> o = new Geom2d_OffsetCurve(b, g.r.uniform(-0.5, 0.5));
      return piece(g, o, o->FirstParameter(), o->LastParameter());
    }
    case 9: {
      occ::handle<Geom2d_BSplineCurve> b = Geom2dConvert::CurveToBSplineCurve(new Geom2d_Circle(c));
      return piece(g, b, b->FirstParameter(), b->LastParameter());
    }
    case 10: { auto b = degenerate(g); return piece(g, b, b->FirstParameter(), b->LastParameter()); }
    default: {
      auto s = other_curve;
      other_curve = nullptr;
      Geom2dAdaptor_Curve b = spline(g);
      other_curve = s;
      return piece(g, b.Curve(), b.FirstParameter(), b.LastParameter());
    }
  }
}

int main(int argc, char **argv) {
  Nasty g(argc > 2 ? std::strtoull(argv[2], nullptr, 10) : 4711);
  other_curve = any_curve;
  out.begin("check_gcc_geom2d");
  figures(g, argc > 1 ? std::atoi(argv[1]) : 8);
  out.end();
}
