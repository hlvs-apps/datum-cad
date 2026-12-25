// Plate_Plate oracle: random sets of constraints of every kind (pinpoint, linear XYZ, linear scalar, line, plane, sampled
// curve, global translation, GtoC and FreeGtoC up to order 3), solved with orders 2..6 and three anisotropies.
// Per case "c" lists the constraints as [kind, numbers...] in the order of loading; the answer is IsDone, UVBox, Continuity,
// the coefficients of the polynomial and all derivatives up to order 2 at 6 points. "g" are the constraints that a GtoC
// constraint is made of. "x":1 marks a constructor that threw.
#include "oracle.hxx"
#include <Plate_D1.hxx>
#include <Plate_D2.hxx>
#include <Plate_D3.hxx>
#include <Plate_FreeGtoCConstraint.hxx>
#include <Plate_GlobalTranslationConstraint.hxx>
#include <Plate_GtoCConstraint.hxx>
#include <Plate_LineConstraint.hxx>
#include <Plate_LinearScalarConstraint.hxx>
#include <Plate_LinearXYZConstraint.hxx>
#include <Plate_PinpointConstraint.hxx>
#include <Plate_PlaneConstraint.hxx>
#include <Plate_Plate.hxx>
#include <Plate_SampledCurveConstraint.hxx>
#include <NCollection_Sequence.hxx>
#include <Standard_Failure.hxx>
#include <gp_Lin.hxx>
#include <gp_Pln.hxx>
using namespace oracle;
typedef std::vector<double> V;

static Rng r(0x91a7e);
static gp_XYZ rxyz(double m) { double a = r.uniform(-m, m), b = r.uniform(-m, m), c = r.uniform(-m, m); return gp_XYZ(a, b, c); }
static gp_XY rxy() { double a = r.uniform(-2, 3), b = r.uniform(-1, 2); return gp_XY(a, b); }
static void put(V &v, const gp_XYZ &x) { v.push_back(x.X()); v.push_back(x.Y()); v.push_back(x.Z()); }
static void put(V &v, const gp_XY &x) { v.push_back(x.X()); v.push_back(x.Y()); }
static void putp(V &v, const Plate_PinpointConstraint &p) { put(v, p.Pnt2d()); put(v, p.Value()); v.push_back(p.Idu()); v.push_back(p.Idv()); }

int main(int argc, char **argv) {
  int n = argc > 1 ? std::atoi(argv[1]) : 400;
  Out out;
  out.begin("plate_solve");
  for (int k = 0; k < n; ++k) {
    Plate_Plate pl;
    std::string cs = "[", gs = "[";
    bool first = true, firstg = true, threw = false;
    auto con = [&](const V &v) { cs += (first ? "" : ",") + arr(v); first = false; };
    auto gee = [&](const V &v) { gs += (firstg ? "" : ",") + arr(v); firstg = false; };
    auto pin = [&](V &v, int maxd) { gp_XY p = rxy(); gp_XYZ x = rxyz(3); int iu = (int)(r.next() % (maxd + 1)), iv = (int)(r.next() % (maxd + 1 - iu)); Plate_PinpointConstraint c(p, x, iu, iv); putp(v, c); return c; };
    int np = 3 + (int)(r.next() % 20);
    for (int i = 0; i < np; ++i) { V v{0}; pl.Load(pin(v, i < 3 ? 0 : (int)(r.next() % 3))); con(v); }
    int kinds = (int)(r.next() % 4);  // 0 pinpoint only, 1 with linear XYZ, 2 all, 3 GtoC
    int ne = kinds == 0 ? 0 : 1 + (int)(r.next() % 4);
    for (int e = 0; e < ne; ++e) {
      int t = kinds == 1 ? (int[]){1, 5, 6}[r.next() % 3] : kinds == 3 ? 7 + (int)(r.next() % 2) : 1 + (int)(r.next() % 8);
      if (t == 1 || t == 2) {
        int rows = 1 + (int)(r.next() % 3), cols = 1 + (int)(r.next() % 4);
        V v{(double)t, (double)rows, (double)cols};
        NCollection_Array1<Plate_PinpointConstraint> ppc(1, cols);
        for (int i = 1; i <= cols; ++i) ppc(i) = pin(v, 1);
        if (t == 1) {
          NCollection_Array2<double> co(1, rows, 1, cols);
          for (int i = 1; i <= rows; ++i) for (int j = 1; j <= cols; ++j) { co(i, j) = r.uniform(-2, 2); v.push_back(co(i, j)); }
          pl.Load(Plate_LinearXYZConstraint(ppc, co));
        } else {
          NCollection_Array2<gp_XYZ> co(1, rows, 1, cols);
          for (int i = 1; i <= rows; ++i) for (int j = 1; j <= cols; ++j) { co(i, j) = rxyz(2); put(v, co(i, j)); }
          pl.Load(Plate_LinearScalarConstraint(ppc, co));
        }
        con(v);
      } else if (t == 3 || t == 4) {
        gp_XY p = rxy(); gp_XYZ o = rxyz(3), d = rxyz(1); int iu = (int)(r.next() % 2), iv = (int)(r.next() % 2);
        V v{(double)t}; put(v, p); put(v, o); put(v, d); v.push_back(iu); v.push_back(iv);
        if (t == 3) pl.Load(Plate_LineConstraint(p, gp_Lin(gp_Pnt(o), gp_Dir(d)), iu, iv));
        else pl.Load(Plate_PlaneConstraint(p, gp_Pln(gp_Pnt(o), gp_Dir(d)), iu, iv));
        con(v);
      } else if (t == 5) {
        int m = 2 + (int)(r.next() % 5), u = 1 + (int)(r.next() % m);
        V v{5, (double)u};
        NCollection_Sequence<Plate_PinpointConstraint> s;
        for (int i = 0; i < m; ++i) s.Append(pin(v, 0));
        pl.Load(Plate_SampledCurveConstraint(s, u));
        con(v);
      } else if (t == 6) {
        int m = 2 + (int)(r.next() % 3);
        V v{6};
        NCollection_Sequence<gp_XY> s;
        for (int i = 0; i < m; ++i) { gp_XY p = rxy(); s.Append(p); put(v, p); }
        pl.Load(Plate_GlobalTranslationConstraint(s));
        con(v);
      } else {
        gp_XY p = rxy();
        gp_XYZ d[18];
        for (auto &x : d) x = rxyz(1);
        int ord = 1 + (int)(r.next() % 3), near = (int)(r.next() % 4), withn = (int)(r.next() % 2), orient = (int)(r.next() % 3) - 1;
        double load = r.next() % 2 ? 1. : r.uniform(0, 1);
        if (near == 1) { d[2] = d[0] * 1.3 + d[1] * 0.2; d[3] = d[1]; }      // same tangent plane
        if (near == 2) { d[1] = d[0] * 2.; }                                   // S without a normal
        if (near == 3) { gp_XYZ nn = d[0] ^ d[1]; d[2] = nn; d[3] = d[0]; }    // T across S
        gp_XYZ nP = rxyz(1).Normalized();
        V v{(double)t, (double)ord, (double)withn, load, (double)orient}; put(v, p); for (auto &x : d) put(v, x); put(v, nP);
        con(v);
        Plate_D1 a1(d[0], d[1]), b1(d[2], d[3]);
        Plate_D2 a2(d[4], d[5], d[6]), b2(d[7], d[8], d[9]);
        Plate_D3 a3(d[10], d[11], d[12], d[13]), b3(d[14], d[15], d[16], d[17]);
        V g;
        try {
          if (t == 7) {
            Plate_GtoCConstraint c = ord == 1 ? (withn ? Plate_GtoCConstraint(p, a1, b1, nP) : Plate_GtoCConstraint(p, a1, b1))
                                   : ord == 2 ? (withn ? Plate_GtoCConstraint(p, a1, b1, a2, b2, nP) : Plate_GtoCConstraint(p, a1, b1, a2, b2))
                                              : (withn ? Plate_GtoCConstraint(p, a1, b1, a2, b2, a3, b3, nP) : Plate_GtoCConstraint(p, a1, b1, a2, b2, a3, b3));
            for (int i = 0; i < c.nb_PPC(); ++i) putp(g, c.GetPPC(i));
            bool fin = true; for (double x : g) fin = fin && std::isfinite(x);
            if (fin) pl.Load(c); else threw = true;
          } else {
            Plate_FreeGtoCConstraint c = ord == 1 ? Plate_FreeGtoCConstraint(p, a1, b1, load, orient)
                                       : ord == 2 ? Plate_FreeGtoCConstraint(p, a1, b1, a2, b2, load, orient)
                                                  : Plate_FreeGtoCConstraint(p, a1, b1, a2, b2, a3, b3, load, orient);
            for (int i = 0; i < c.nb_PPC(); ++i) putp(g, c.GetPPC(i));
            for (int i = 0; i < c.nb_LSC(); ++i) { putp(g, c.LSC(i).GetPPC()(1)); put(g, c.LSC(i).Coeff()(1, 1)); }
            bool fin = true; for (double x : g) fin = fin && std::isfinite(x);
            if (fin) pl.Load(c); else threw = true;
          }
        } catch (const Standard_Failure &) { threw = true; }
        if (threw) break;
        gee(g);
      }
    }
    int ord = 2 + (int)(r.next() % 5);
    double ani = (double[]){1., 0.3, 4.}[r.next() % 3];
    std::string s = "{\"c\":" + cs + "],\"p\":" + arr({(double)ord, ani});
    if (threw) { out.case_(s + ",\"x\":1}"); continue; }
    pl.SolveTI(ord, ani);
    s += ",\"g\":" + gs + "],\"done\":" + (pl.IsDone() ? "1" : "0");
    if (pl.IsDone()) {
      double a, b, c, d;
      pl.UVBox(a, b, c, d);
      s += ",\"box\":" + arr({a, b, c, d, (double)pl.Continuity()});
      V co, ev;
      auto h = pl.CoefPol();
      for (int i = 0; i < ord; ++i) for (int j = 0; j < ord; ++j) put(co, h->Value(i, j));
      for (int i = 0; i < 6; ++i) {
        gp_XY p = rxy();
        put(ev, p);
        put(ev, pl.Evaluate(p));
        for (int o = 1; o <= 2; ++o) for (int iu = 0; iu <= o; ++iu) put(ev, pl.EvaluateDerivative(p, iu, o - iu));
      }
      s += ",\"co\":" + arr(co) + ",\"ev\":" + arr(ev);
    }
    out.case_(s + "}");
  }
  out.end();
}
