// Geom2dInt_GInter::Perform(C, TolConf, Tol) and Perform(C, D, TolConf, Tol): one curve with itself
// (IntCurve_IntPolyPolyGen's second Perform). Curves: random Bezier and B-spline curves, closed ones, loops that
// are nearly or just closed, curves that run back over themselves (tangent zones), figures of eight, spikes,
// offsets with swallow tails, and conics (which have none).
// Usage: int2d_self [seed, how many times as many].
// Case: {"c": curve description (oracle/geom2d_common.hxx), "t": TolConf, "u": Tol, "r": [u0, u1, tol0, tol1] of
// the domain (absent: the whole curve), then the result (oracle/int2d_common.hxx) or "e":1 when OCCT threw}.
#include "geom2d_common.hxx"
#include "int2d_common.hxx"
#include <Geom2dAdaptor_Curve.hxx>
#include <Geom2dInt_GInter.hxx>

using oracle::Rng;
using V = std::vector<double>;
using H = occ::handle<Geom2d_Curve>;
static oracle::Out out;

static void run(Rng &r, const H &c, const V &a, double tol) {
  double utol = r.next() % 4 == 0 ? tol * 0.1 : tol;
  std::string s = "{\"c\":" + oracle::arr(a) + ",\"t\":" + oracle::num(tol) + ",\"u\":" + oracle::num(utol) + ",";
  try {
    Geom2dAdaptor_Curve C(c);
    Geom2dInt_GInter I;
    if (r.next() % 2 == 0) {
      I.Perform(C, tol, utol);
    } else {
      double f = C.FirstParameter(), l = C.LastParameter();
      if (f < -1e50) f = -3;
      if (l > 1e50) l = 3;
      double u0 = f, u1 = l;
      if (r.next() % 2 == 0) { u0 = f + (l - f) * r.uniform(0, 0.4); u1 = f + (l - f) * r.uniform(0.6, 1); }
      double t0 = r.next() % 3 == 0 ? 0.0 : i2d::pick(r, {1e-7, 1e-5, 1e-3});
      double t1 = r.next() % 3 == 0 ? 0.0 : i2d::pick(r, {1e-7, 1e-5, 1e-3});
      IntRes2d_Domain D(C.Value(u0), u0, t0, C.Value(u1), u1, t1);
      s += "\"r\":" + oracle::arr({u0, u1, t0, t1}) + ",";
      I.Perform(C, D, tol, utol);
    }
    s += i2d::result(I);
  } catch (Standard_Failure &) {
    s += "\"e\":1";
  }
  out.case_(s + "}");
}

static double tolpick(Rng &r) { return i2d::pick(r, {1e-7, 1e-7, 1e-7, 1e-6, 1e-9, 1e-5, 1e-3, 1e-12}); }

static H bezier(const std::vector<gp_Pnt2d> &p, const std::vector<double> &w, V &v) {
  gpo::put(v, 5.0, (double)p.size());
  for (auto &q : p) gpo::put(v, q);
  gpo::put(v, w.empty() ? 0.0 : 1.0);
  for (double x : w) gpo::put(v, x);
  return w.empty() ? new Geom2d_BezierCurve(gpo::arr1(p)) : new Geom2d_BezierCurve(gpo::arr1(p), gpo::arr1(w));
}

static H spline(const gpo::BSplDesc &d, V &v) { gpo::put_bspl(v, d); return gpo::make_bspl(d); }

// A spline through the given poles: uniform knots, clamped.
static gpo::BSplDesc clamped(const std::vector<gp_Pnt2d> &p, int deg) {
  gpo::BSplDesc d;
  d.degree = deg; d.periodic = false; d.rational = false; d.poles = p; d.weights.assign(p.size(), 1.0);
  int nk = (int)p.size() - deg + 1;
  for (int i = 0; i < nk; ++i) { d.knots.push_back(i); d.mults.push_back(i == 0 || i == nk - 1 ? deg + 1 : 1); }
  return d;
}

int main(int argc, char **argv) {
  out.begin("int2d_self");
  Rng r(argc > 1 ? std::strtoull(argv[1], nullptr, 10) : 20261225);
  const int times = argc > 2 ? std::atoi(argv[2]) : 1;
  for (int i = 0; i < 260 * times; ++i) {  // random
    double s = i2d::pick(r, {1.0, 10.0, 0.1, 100.0});
    V v; H c;
    if (r.next() % 2) {
      std::vector<gp_Pnt2d> p; std::vector<double> w; bool rat = r.next() % 3 == 0;
      int n = 2 + (int)(r.next() % 8);
      for (int k = 0; k < n; ++k) { p.push_back(gp_Pnt2d(r.uniform(-s, s), r.uniform(-s, s))); if (rat) w.push_back(r.uniform(0.3, 3)); }
      if (r.next() % 4 == 0) p.back() = p.front();
      c = bezier(p, w, v);
    } else {
      gpo::BSplDesc d = gpo::bspl_desc(r, 5);
      for (auto &q : d.poles) q = gp_Pnt2d(r.uniform(-s, s), r.uniform(-s, s));
      c = spline(d, v);
    }
    run(r, c, v, tolpick(r));
  }
  for (int i = 0; i < 80 * times; ++i) {  // round trips: rings that end where they begin, once or twice round
    int n = 6 + (int)(r.next() % 12), deg = 2 + (int)(r.next() % 3), turns = 1 + (int)(r.next() % 2);
    double gap = i2d::pick(r, {0.0, 1e-9, 1e-7, 1e-6, 1e-4, -1e-4, 0.05, -0.05});
    double twice = i2d::pick(r, {0.0, 0.0, 1e-9, 1e-7, 1e-5, 0.1});
    std::vector<gp_Pnt2d> p;
    for (int k = 0; k <= n * turns; ++k) {
      double w = 2 * M_PI * k / n + (k == n * turns ? gap : 0.0), R = 5 + twice * (k / n);
      p.push_back(gp_Pnt2d(R * std::cos(w), 0.7 * R * std::sin(w)));
    }
    V v; H c = spline(clamped(p, deg), v);
    run(r, c, v, tolpick(r));
  }
  for (int i = 0; i < 60 * times; ++i) {  // there and back again, exactly or nearly over the same way
    int n = 4 + (int)(r.next() % 4), deg = 1 + (int)(r.next() % 3);
    double off = i2d::pick(r, {0.0, 0.0, 1e-9, 1e-8, 1e-7, 1e-6, 1e-4, 1e-2});
    std::vector<gp_Pnt2d> p;
    for (int k = 0; k < n; ++k) p.push_back(gp_Pnt2d(k, r.uniform(-1, 1) * (i % 3 ? 1 : 0)));
    for (int k = n - 2; k >= 0; --k) p.push_back(gp_Pnt2d(p[k].X(), p[k].Y() + off));
    V v; H c = spline(clamped(p, deg), v);
    run(r, c, v, tolpick(r));
  }
  for (int i = 0; i < 60 * times; ++i) {  // loops of a cubic, from wide to a cusp to none
    double a = i2d::pick(r, {3.0, 1.5, 1.01, 1.0001, 1.0, 0.9999, 0.5, 30.0});
    std::vector<gp_Pnt2d> p = {gp_Pnt2d(0, 0), gp_Pnt2d(a, 1), gp_Pnt2d(1 - a, 1), gp_Pnt2d(1, 0)};
    double s = r.uniform(0.2, 20), t = r.uniform(0, 6.28);
    for (auto &q : p) q = gp_Pnt2d(s * (q.X() * std::cos(t) - q.Y() * std::sin(t)), s * (q.X() * std::sin(t) + q.Y() * std::cos(t)));
    V v; H c = bezier(p, {}, v);
    run(r, c, v, tolpick(r));
  }
  for (int i = 0; i < 60 * times; ++i) {  // offsets of curves that turn tighter than the offset
    std::vector<gp_Pnt2d> p = {gp_Pnt2d(-3, r.uniform(2, 6)), gp_Pnt2d(-1, r.uniform(-1, 1)), gp_Pnt2d(1, r.uniform(-1, 1)), gp_Pnt2d(3, r.uniform(2, 6))};
    V b; H base = bezier(p, {}, b);
    double off = r.uniform(-3, 3);
    V v; gpo::put(v, 8.0, off);
    v = gpo::cat(v, b);
    run(r, new Geom2d_OffsetCurve(base, off), v, tolpick(r));
  }
  for (int i = 0; i < 20 * times; ++i) {  // conics
    V v; H c = gpo::elementary(r, v);
    run(r, c, v, tolpick(r));
  }
  out.end();
}
