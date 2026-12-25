// GccAna: every constructor of every class on random and degenerate figures, and everything its accessors say.
// Argument: figures per constructor (default 8).
#include "gcc_common.hxx"
#include <GccAna_Circ2d2TanOn.hxx>
#include <GccAna_Circ2d2TanRad.hxx>
#include <GccAna_Circ2d3Tan.hxx>
#include <GccAna_Circ2dBisec.hxx>
#include <GccAna_Circ2dTanCen.hxx>
#include <GccAna_Circ2dTanOnRad.hxx>
#include <GccAna_CircLin2dBisec.hxx>
#include <GccAna_CircPnt2dBisec.hxx>
#include <GccAna_Lin2d2Tan.hxx>
#include <GccAna_Lin2dBisec.hxx>
#include <GccAna_Lin2dTanObl.hxx>
#include <GccAna_Lin2dTanPar.hxx>
#include <GccAna_Lin2dTanPer.hxx>
#include <GccAna_LinPnt2dBisec.hxx>
#include <GccAna_Pnt2dBisec.hxx>
#include <cstdlib>
using namespace gcc;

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

void answer(V &v, const GccAna_Circ2d2TanRad &s) {
  if (count(v, s))
    for (int i = 1; i <= s.NbSolutions(); i++) {
      put(v, s.ThisSolution(i)); qual2(v, s, i); tangency(v, &GccAna_Circ2d2TanRad::Tangency1, s, i);
      tangency(v, &GccAna_Circ2d2TanRad::Tangency2, s, i); same1(v, s, i); same2(v, s, i);
    }
}
void answer(V &v, const GccAna_Circ2d2TanOn &s) {
  if (count(v, s))
    for (int i = 1; i <= s.NbSolutions(); i++) {
      put(v, s.ThisSolution(i)); qual2(v, s, i); tangency(v, &GccAna_Circ2d2TanOn::Tangency1, s, i);
      tangency(v, &GccAna_Circ2d2TanOn::Tangency2, s, i); center3(v, s, i); same1(v, s, i); same2(v, s, i);
    }
}
void answer(V &v, const GccAna_Circ2d3Tan &s) {
  if (count(v, s))
    for (int i = 1; i <= s.NbSolutions(); i++) {
      put(v, s.ThisSolution(i));
      guarded(v, [&] { GccEnt_Position a, b, c; s.WhichQualifier(i, a, b, c); put(v, a); put(v, b); put(v, c); });
      tangency(v, &GccAna_Circ2d3Tan::Tangency1, s, i); tangency(v, &GccAna_Circ2d3Tan::Tangency2, s, i);
      tangency(v, &GccAna_Circ2d3Tan::Tangency3, s, i); same1(v, s, i); same2(v, s, i);
      guarded(v, [&] { put(v, s.IsTheSame3(i) ? 1. : 0.); });
    }
}
void answer(V &v, const GccAna_Circ2dTanCen &s) {
  if (count(v, s))
    for (int i = 1; i <= s.NbSolutions(); i++) {
      put(v, s.ThisSolution(i)); qual1(v, s, i); tangency(v, &GccAna_Circ2dTanCen::Tangency1, s, i); same1(v, s, i);
    }
}
void answer(V &v, const GccAna_Circ2dTanOnRad &s) {
  if (count(v, s))
    for (int i = 1; i <= s.NbSolutions(); i++) {
      put(v, s.ThisSolution(i)); qual1(v, s, i); tangency(v, &GccAna_Circ2dTanOnRad::Tangency1, s, i); center3(v, s, i); same1(v, s, i);
    }
}
void answer(V &v, const GccAna_Lin2d2Tan &s) {
  if (count(v, s))
    for (int i = 1; i <= s.NbSolutions(); i++) {
      put(v, s.ThisSolution(i)); qual2(v, s, i); tangency(v, &GccAna_Lin2d2Tan::Tangency1, s, i);
      tangency(v, &GccAna_Lin2d2Tan::Tangency2, s, i);
    }
}
void answer(V &v, const GccAna_Lin2dTanObl &s) {
  if (count(v, s))
    for (int i = 1; i <= s.NbSolutions(); i++) {
      put(v, s.ThisSolution(i)); qual1(v, s, i); tangency(v, &GccAna_Lin2dTanObl::Tangency1, s, i);
      tangency(v, &GccAna_Lin2dTanObl::Intersection2, s, i);
    }
}
void answer(V &v, const GccAna_Lin2dTanPar &s) {
  if (count(v, s))
    for (int i = 1; i <= s.NbSolutions(); i++) { put(v, s.ThisSolution(i)); qual1(v, s, i); tangency(v, &GccAna_Lin2dTanPar::Tangency1, s, i); }
}
void answer(V &v, const GccAna_Lin2dTanPer &s) {
  if (count(v, s))
    for (int i = 1; i <= s.NbSolutions(); i++) {
      put(v, s.ThisSolution(i)); qual1(v, s, i); tangency(v, &GccAna_Lin2dTanPer::Tangency1, s, i);
      tangency(v, &GccAna_Lin2dTanPer::Intersection2, s, i);
    }
}
void answer(V &v, const GccAna_Lin2dBisec &s) {
  if (count(v, s))
    for (int i = 1; i <= s.NbSolutions(); i++) {
      put(v, s.ThisSolution(i)); tangency(v, &GccAna_Lin2dBisec::Intersection1, s, i); tangency(v, &GccAna_Lin2dBisec::Intersection2, s, i);
    }
}
template <class S> void bisecs(V &v, const S &s) {
  if (count(v, s))
    for (int i = 1; i <= s.NbSolutions(); i++) guarded(v, [&] { put(v, s.ThisSolution(i)); });
}
void answer(V &v, const GccAna_Circ2dBisec &s) { bisecs(v, s); }
void answer(V &v, const GccAna_CircLin2dBisec &s) { bisecs(v, s); }
void answer(V &v, const GccAna_CircPnt2dBisec &s) { bisecs(v, s); }
void answer(V &v, const GccAna_LinPnt2dBisec &s) { put(v, s.IsDone() ? 1. : 0.); guarded(v, [&] { put(v, s.ThisSolution()); }); }
void answer(V &v, const GccAna_Pnt2dBisec &s) {
  put(v, s.IsDone() ? 1. : 0.);
  guarded(v, [&] { put(v, s.HasSolution() ? 1. : 0.); });
  guarded(v, [&] { put(v, s.ThisSolution()); });
}

/// Every constructor on `n` figures of the generator.
void figures(Gen &g, int n) {
#define EACH for (int k = 0; k < n; k++)
#define ARG(T, name, e) T name = e
  EACH { ARG(auto, a, g.qcirc()); ARG(auto, b, g.qcirc()); ARG(double, r, g.radius()); run<GccAna_Circ2d2TanRad>("Circ2d2TanRad.circ_circ", a, b, r, g.tol()); }
  EACH { ARG(auto, a, g.qcirc()); ARG(auto, b, g.qlin()); ARG(double, r, g.radius()); run<GccAna_Circ2d2TanRad>("Circ2d2TanRad.circ_lin", a, b, r, g.tol()); }
  EACH { ARG(auto, a, g.qcirc()); ARG(auto, b, g.pnt()); ARG(double, r, g.radius()); run<GccAna_Circ2d2TanRad>("Circ2d2TanRad.circ_pnt", a, b, r, g.tol()); }
  EACH { ARG(auto, a, g.qlin()); ARG(auto, b, g.qlin()); ARG(double, r, g.radius()); run<GccAna_Circ2d2TanRad>("Circ2d2TanRad.lin_lin", a, b, r, g.tol()); }
  EACH { ARG(auto, a, g.qlin()); ARG(auto, b, g.pnt()); ARG(double, r, g.radius()); run<GccAna_Circ2d2TanRad>("Circ2d2TanRad.lin_pnt", a, b, r, g.tol()); }
  EACH { ARG(auto, a, g.pnt()); ARG(auto, b, g.pnt()); ARG(double, r, g.pick(20) ? g.radius() : -1.); run<GccAna_Circ2d2TanRad>("Circ2d2TanRad.pnt_pnt", a, b, r, g.tol()); }
#define ON(A, AG, B, BG)                                                                                                         \
  EACH { ARG(auto, a, g.AG()); ARG(auto, b, g.BG()); ARG(auto, c, g.lin()); run<GccAna_Circ2d2TanOn>("Circ2d2TanOn." A "_" B "_lin", a, b, c, g.tol()); } \
  EACH { ARG(auto, a, g.AG()); ARG(auto, b, g.BG()); ARG(auto, c, g.circ()); run<GccAna_Circ2d2TanOn>("Circ2d2TanOn." A "_" B "_circ", a, b, c, g.tol()); }
  ON("circ", qcirc, "circ", qcirc) ON("circ", qcirc, "lin", qlin) ON("circ", qcirc, "pnt", pnt)
  ON("lin", qlin, "lin", qlin) ON("lin", qlin, "pnt", pnt) ON("pnt", pnt, "pnt", pnt)
#define TAN3(A, AG, B, BG, C, CG) \
  EACH { ARG(auto, a, g.AG()); ARG(auto, b, g.BG()); ARG(auto, c, g.CG()); run<GccAna_Circ2d3Tan>("Circ2d3Tan." A "_" B "_" C, a, b, c, g.tol()); }
  TAN3("circ", qcirc, "circ", qcirc, "circ", qcirc) TAN3("circ", qcirc, "circ", qcirc, "lin", qlin)
  TAN3("circ", qcirc, "lin", qlin, "lin", qlin) TAN3("lin", qlin, "lin", qlin, "lin", qlin)
  TAN3("circ", qcirc, "circ", qcirc, "pnt", pnt) TAN3("circ", qcirc, "lin", qlin, "pnt", pnt)
  TAN3("lin", qlin, "lin", qlin, "pnt", pnt) TAN3("circ", qcirc, "pnt", pnt, "pnt", pnt)
  TAN3("lin", qlin, "pnt", pnt, "pnt", pnt) TAN3("pnt", pnt, "pnt", pnt, "pnt", pnt)
  EACH { ARG(auto, a, g.qcirc()); ARG(auto, b, g.pnt()); run<GccAna_Circ2dTanCen>("Circ2dTanCen.circ_pnt", a, b, g.tol()); }
  EACH { ARG(auto, a, g.lin()); ARG(auto, b, g.pnt()); run<GccAna_Circ2dTanCen>("Circ2dTanCen.lin_pnt", a, b); }
  EACH { ARG(auto, a, g.pnt()); ARG(auto, b, g.pnt()); run<GccAna_Circ2dTanCen>("Circ2dTanCen.pnt_pnt", a, b); }
#define ONRAD(A, AG)                                                                                                            \
  EACH { ARG(auto, a, g.AG()); ARG(auto, b, g.lin()); ARG(double, r, g.radius()); run<GccAna_Circ2dTanOnRad>("Circ2dTanOnRad." A "_lin", a, b, r, g.tol()); } \
  EACH { ARG(auto, a, g.AG()); ARG(auto, b, g.circ()); ARG(double, r, g.radius()); run<GccAna_Circ2dTanOnRad>("Circ2dTanOnRad." A "_circ", a, b, r, g.tol()); }
  ONRAD("circ", qcirc) ONRAD("lin", qlin) ONRAD("pnt", pnt)
  EACH { ARG(auto, a, g.pnt()); ARG(auto, b, g.pnt()); run<GccAna_Lin2d2Tan>("Lin2d2Tan.pnt_pnt", a, b, g.tol()); }
  EACH { ARG(auto, a, g.qcirc()); ARG(auto, b, g.pnt()); run<GccAna_Lin2d2Tan>("Lin2d2Tan.circ_pnt", a, b, g.tol()); }
  EACH { ARG(auto, a, g.qcirc()); ARG(auto, b, g.qcirc()); run<GccAna_Lin2d2Tan>("Lin2d2Tan.circ_circ", a, b, g.tol()); }
  EACH { ARG(auto, a, g.pnt()); ARG(auto, b, g.lin()); run<GccAna_Lin2dTanObl>("Lin2dTanObl.pnt_lin", a, b, g.pick(5) ? g.r.uniform(-4, 4) : M_PI / 2); }
  EACH { ARG(auto, a, g.qcirc()); ARG(auto, b, g.lin()); run<GccAna_Lin2dTanObl>("Lin2dTanObl.circ_lin", a, b, g.pick(5) ? g.r.uniform(-4, 4) : 0.); }
  EACH { ARG(auto, a, g.pnt()); ARG(auto, b, g.lin()); run<GccAna_Lin2dTanPar>("Lin2dTanPar.pnt_lin", a, b); }
  EACH { ARG(auto, a, g.qcirc()); ARG(auto, b, g.lin()); run<GccAna_Lin2dTanPar>("Lin2dTanPar.circ_lin", a, b); }
  EACH { ARG(auto, a, g.pnt()); ARG(auto, b, g.lin()); run<GccAna_Lin2dTanPer>("Lin2dTanPer.pnt_lin", a, b); }
  EACH { ARG(auto, a, g.pnt()); ARG(auto, b, g.circ()); run<GccAna_Lin2dTanPer>("Lin2dTanPer.pnt_circ", a, b); }
  EACH { ARG(auto, a, g.qcirc()); ARG(auto, b, g.lin()); run<GccAna_Lin2dTanPer>("Lin2dTanPer.circ_lin", a, b); }
  EACH { ARG(auto, a, g.qcirc()); ARG(auto, b, g.circ()); run<GccAna_Lin2dTanPer>("Lin2dTanPer.circ_circ", a, b); }
  EACH { ARG(auto, a, g.lin()); ARG(auto, b, g.lin()); run<GccAna_Lin2dBisec>("Lin2dBisec.lin_lin", a, b); }
  EACH { ARG(auto, a, g.circ()); ARG(auto, b, g.circ()); run<GccAna_Circ2dBisec>("Circ2dBisec.circ_circ", a, b); }
  EACH { ARG(auto, a, g.circ()); ARG(auto, b, g.lin()); run<GccAna_CircLin2dBisec>("CircLin2dBisec.circ_lin", a, b); }
  EACH { ARG(auto, a, g.circ()); ARG(auto, b, g.pnt()); run<GccAna_CircPnt2dBisec>("CircPnt2dBisec.circ_pnt", a, b); }
  EACH { ARG(auto, a, g.circ()); ARG(auto, b, g.pnt()); run<GccAna_CircPnt2dBisec>("CircPnt2dBisec.circ_pnt_tol", a, b, g.tol()); }
  EACH { ARG(auto, a, g.lin()); ARG(auto, b, g.pnt()); run<GccAna_LinPnt2dBisec>("LinPnt2dBisec.lin_pnt", a, b); }
  EACH { ARG(auto, a, g.pnt()); ARG(auto, b, g.pnt()); run<GccAna_Pnt2dBisec>("Pnt2dBisec.pnt_pnt", a, b); }
}
#ifndef GCC_FIGURES_ONLY
int main(int argc, char **argv) {
  int n = argc > 1 ? std::atoi(argv[1]) : 8;
  Gen g(20261225);
  out.begin("gcc_ana");
  figures(g, n);
  out.end();
}
#endif
