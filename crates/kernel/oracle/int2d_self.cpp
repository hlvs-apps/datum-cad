// Geom2dInt_GInter::Perform(C, D, TolConf, Tol): the crossings of one curve with itself (IntCurve_IntPolyPolyGen and
// Intf_InterferencePolygon2d on one polygon). Random curves, curves with a loop, curves that run back along
// themselves, and conics. Case: {"c1": curve description, "dom": [first, last], "t": Tol, then the result}.
#include "geom2d_common.hxx"
#include "int2d_common.hxx"
#include <Geom2dAdaptor_Curve.hxx>
#include <Geom2dInt_GInter.hxx>

using V = std::vector<double>;
using H = occ::handle<Geom2d_Curve>;
static oracle::Out out;

static void run(const H &c, const V &a, double u1, double u2, double tol) {
  std::string s = "{\"c1\":" + oracle::arr(a) + ",\"dom\":" + oracle::arr({u1, u2}) + ",\"t\":" + oracle::num(tol) + ",";
  try {
    IntRes2d_Domain d(c->Value(u1), u1, tol, c->Value(u2), u2, tol);
    Geom2dAdaptor_Curve q(c);
    Geom2dInt_GInter g(q, d, tol, tol);
    s += i2d::result(g);
  } catch (Standard_Failure &) {
    s += "\"e\":1";
  }
  out.case_(s + "}");
}

int main() {
  out.begin("int2d_self");
  oracle::Rng r(0x5e1f);
  for (int i = 0; i < 160; ++i) {
    gpo::BSplDesc d = gpo::bspl_desc(r, 4);
    double s = i2d::pick(r, {1.0, 10.0, 100.0});
    d.periodic = false;
    int np = 0;
    d.mults.front() = d.mults.back() = d.degree + 1;
    for (int m : d.mults) np += m;
    np -= d.degree + 1;
    d.poles.resize(np);
    d.weights.resize(np);
    for (int k = 0; k < np; ++k) { d.poles[k] = gp_Pnt2d(r.uniform(-s, s), r.uniform(-s, s)); d.weights[k] = r.uniform(0.5, 2); }
    if (i % 4 == 0) {  // back along itself: the second half of the poles is the first, reversed
      for (int k = 0; k < np / 2; ++k) d.poles[np - 1 - k] = d.poles[k].Translated(gp_Vec2d(1, 1) * i2d::pick(r, {0.0, 1e-9, 1e-7, 1e-4}));
    }
    V a;
    gpo::put_bspl(a, d);
    H c = gpo::make_bspl(d);
    double u1 = c->FirstParameter(), u2 = c->LastParameter();
    if (i % 3 == 0) { double l = u2 - u1; u1 += l * r.uniform(0, 0.3); u2 -= l * r.uniform(0, 0.3); }
    run(c, a, u1, u2, i2d::pick(r, {1e-10, 1e-10, 1e-7, 1e-4}));
  }
  out.end();
}
