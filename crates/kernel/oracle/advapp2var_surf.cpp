// AdvApp2Var_ApproxAFunc2Var oracle: sums of sine waves and kinks |u-c|, |v-c| in 3D, continuity C0/C1/C2 in u and v,
// all precision codes, degrees 1..45, 1..40 patches, both favorite isos, with and without a criterion (the area of a patch,
// absolute or relative, regular or incremental cuts).
// Per case: "in" the bounds, "prm" the settings, "w" the waves; then "done", poles, knots, multiplicities, degrees, errors
// and the number of evaluations, or "x":1 when the constructor threw.
#include "oracle.hxx"
#include <AdvApp2Var_ApproxAFunc2Var.hxx>
#include <AdvApp2Var_Context.hxx>
#include <AdvApp2Var_Criterion.hxx>
#include <AdvApp2Var_EvaluatorFunc2Var.hxx>
#include <AdvApp2Var_Patch.hxx>
#include <AdvApprox_DichoCutting.hxx>
#include <AdvApprox_PrefCutting.hxx>
#include <Geom_BSplineSurface.hxx>
#include <NCollection_HArray1.hxx>
#include <NCollection_HArray2.hxx>
#include <Standard_Failure.hxx>
#include <string>
using namespace oracle;

__attribute__((noinline)) double S(double x) { return std::sin(x); }
__attribute__((noinline)) double C(double x) { return std::cos(x); }

struct Wave { int coord, kind; double a, wu, wv, p; };  // kind 0 sine, 1 |u-p|, 2 |v-p|

struct Fn : AdvApp2Var_EvaluatorFunc2Var {
  std::vector<Wave> w;
  mutable int calls = 0;
  double value(int c, double u, double v, int du, int dv) const {
    double s = 0;
    for (const Wave &t : w) {
      if (t.coord != c) continue;
      if (t.kind == 0) {
        double f = t.a;
        for (int i = 0; i < du; ++i) f *= t.wu;
        for (int i = 0; i < dv; ++i) f *= t.wv;
        double x = t.wu * u + t.wv * v + t.p;
        int o = (du + dv) % 4;
        s += f * (o == 0 ? S(x) : o == 1 ? C(x) : o == 2 ? -S(x) : -C(x));
      } else {
        double x = (t.kind == 1 ? u : v) - t.p;
        int own = t.kind == 1 ? du : dv, other = t.kind == 1 ? dv : du;
        if (other == 0 && own == 0) s += t.a * std::abs(x);
        if (other == 0 && own == 1) s += x < 0 ? -t.a : t.a;
      }
    }
    return s;
  }
  void Evaluate(int *dim, double *, double *, int *fav, double *cst, int *n, double *par, int *uo, int *vo, double *res, int *err) const override {
    ++calls;
    *err = 0;
    for (int i = 0; i < *n; ++i) {
      double u = *fav == 1 ? *cst : par[i], v = *fav == 1 ? par[i] : *cst;
      for (int c = 0; c < 3; ++c) res[c + i * *dim] = value(c, u, v, *uo, *vo);
    }
  }
};

struct Area : AdvApp2Var_Criterion {
  Area(double m, AdvApp2Var_CriterionType t, AdvApp2Var_CriterionRepartition r) { myMaxValue = m; myType = t; myRepartition = r; }
  void Value(AdvApp2Var_Patch &P, const AdvApp2Var_Context &) const override { P.SetCritValue((P.U1() - P.U0()) * (P.V1() - P.V0())); }
  bool IsSatisfied(const AdvApp2Var_Patch &P) const override { return P.CritValue() < myMaxValue; }
};

int main(int argc, char **argv) {
  int n = argc > 1 ? std::atoi(argv[1]) : 300;
  Rng r(0xadb2);
  Out out;
  out.begin("advapp2var_surf");
  for (int c = 0; c < n; ++c) {
    double u0 = r.uniform(-3, 3), u1 = u0 + r.uniform(0.3, 6), v0 = r.uniform(-3, 3), v1 = v0 + r.uniform(0.3, 6);
    int cu = (int)(r.next() % 3), cv = (int)(r.next() % 3), prec = (int)(r.next() % 4);
    int du = 1 + (int)(r.next() % (c % 6 ? 15 : 45)), dv = 1 + (int)(r.next() % (c % 6 ? 15 : 45)), np = 1 + (int)(r.next() % 40);
    int fav = 1 + (int)(r.next() % 2), crit = (int)(r.next() % 5), cut = (int)(r.next() % 2);
    double tol = std::pow(10.0, r.uniform(-7, -1)), tof = tol * r.uniform(0.1, 1.5);
    double cmax = (u1 - u0) * (v1 - v0) * r.uniform(0.1, 1.1);
    Fn fn;
    int nw = 1 + (int)(r.next() % 6);
    std::vector<double> wl;
    for (int i = 0; i < nw; ++i) {
      Wave w;
      w.coord = (int)(r.next() % 3);
      w.kind = r.next() % 8 == 0 ? 1 + (int)(r.next() % 2) : 0;
      w.a = r.uniform(-2, 2);
      w.wu = r.uniform(-3, 3);
      w.wv = r.uniform(-3, 3);
      w.p = w.kind == 1 ? r.uniform(u0, u1) : w.kind == 2 ? r.uniform(v0, v1) : r.uniform(-3, 3);
      fn.w.push_back(w);
      for (double x : {(double)w.coord, (double)w.kind, w.a, w.wu, w.wv, w.p}) wl.push_back(x);
    }
    double pu = r.uniform(u0, u1), pv = r.uniform(v0, v1);
    auto nul1 = new NCollection_HArray1<double>(1, 1); nul1->Init(0.);
    occ::handle<NCollection_HArray1<double>> n1 = nul1;
    occ::handle<NCollection_HArray2<double>> n2 = new NCollection_HArray2<double>(1, 1, 1, 4); n2->Init(0.);
    occ::handle<NCollection_HArray1<double>> e3 = new NCollection_HArray1<double>(1, 1); e3->Init(tol);
    occ::handle<NCollection_HArray2<double>> ef = new NCollection_HArray2<double>(1, 1, 1, 4); ef->Init(tof);
    std::string s = "{\"in\":" + arr({u0, u1, v0, v1, tol, tof, cmax, pu, pv}) + ",\"prm\":" +
                    arr({(double)cu, (double)cv, (double)prec, (double)du, (double)dv, (double)np, (double)fav, (double)crit, (double)cut}) + ",\"w\":" + arr(wl);
    try {
      GeomAbs_Shape sh[] = {GeomAbs_C0, GeomAbs_C1, GeomAbs_C2};
      NCollection_Array1<double> cutu(1, 1), cutv(1, 1);
      cutu(1) = pu; cutv(1) = pv;
      AdvApprox_DichoCutting dicho;
      AdvApprox_PrefCutting prefu(cutu), prefv(cutv);
      AdvApprox_Cutting &cuu = cut ? (AdvApprox_Cutting &)prefu : dicho, &cuv = cut ? (AdvApprox_Cutting &)prefv : dicho;
      GeomAbs_IsoType it = fav == 1 ? GeomAbs_IsoU : GeomAbs_IsoV;
      std::unique_ptr<AdvApp2Var_ApproxAFunc2Var> a;
      if (crit == 0) {
        a.reset(new AdvApp2Var_ApproxAFunc2Var(0, 0, 1, n1, n1, e3, n2, n2, ef, u0, u1, v0, v1, it, sh[cu], sh[cv], prec, du, dv, np, fn, cuu, cuv));
      } else {
        Area ar(cmax, crit <= 2 ? AdvApp2Var_Absolute : AdvApp2Var_Relative, crit % 2 ? AdvApp2Var_Regular : AdvApp2Var_Incremental);
        a.reset(new AdvApp2Var_ApproxAFunc2Var(0, 0, 1, n1, n1, e3, n2, n2, ef, u0, u1, v0, v1, it, sh[cu], sh[cv], prec, du, dv, np, fn, ar, cuu, cuv));
      }
      occ::handle<Geom_BSplineSurface> b = a->Surface(1);
      std::vector<double> po, ku, kv;
      for (int i = 1; i <= b->NbUPoles(); ++i) for (int j = 1; j <= b->NbVPoles(); ++j) { gp_Pnt p = b->Pole(i, j); po.insert(po.end(), {p.X(), p.Y(), p.Z()}); }
      for (int i = 1; i <= b->NbUKnots(); ++i) { ku.push_back(b->UKnot(i)); ku.push_back(b->UMultiplicity(i)); }
      for (int i = 1; i <= b->NbVKnots(); ++i) { kv.push_back(b->VKnot(i)); kv.push_back(b->VMultiplicity(i)); }
      s += ",\"deg\":" + arr({(double)b->UDegree(), (double)b->VDegree(), (double)a->UDegree(), (double)a->VDegree(), (double)a->IsDone(), (double)fn.calls});
      s += ",\"err\":" + arr({a->MaxError(3, 1), a->AverageError(3, 1), a->UFrontError(3, 1), a->VFrontError(3, 1), a->CritError(3, 1)});
      s += ",\"ku\":" + arr(ku) + ",\"kv\":" + arr(kv) + ",\"po\":" + arr(po);
    } catch (const Standard_Failure &) { s += ",\"x\":1,\"calls\":" + num(fn.calls); }
    out.case_(s + "}");
  }
  out.end();
}
