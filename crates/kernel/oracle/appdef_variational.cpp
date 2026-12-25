// AppDef_Variational over random rows of multipoints, with every kind of constraint and every option.
#include "oracle.hxx"

#include <AppDef_MultiLine.hxx>
#include <AppDef_MultiPointConstraint.hxx>
#include <AppDef_Variational.hxx>
#include <AppParCurves_ConstraintCouple.hxx>
#include <AppParCurves_MultiBSpCurve.hxx>
#include <FEmTool_Curve.hxx>
#include <NCollection_HArray1.hxx>
#include <PLib.hxx>
#include <Standard_Failure.hxx>
#include <math_Matrix.hxx>

using std::string;
using std::vector;

// OCCT's own function, which this one takes the place of, but for the test of the degree: an element of degree 1 makes
// OCCT read the memory before the coefficients, so that its results change from run to run.
void FEmTool_Curve::D2(const double U, NCollection_Array1<double>& Vec) {
  if (!myIndex || U < Uf || U > Ul || myKnots->Value(myIndex) != Uf || myKnots->Value(myIndex + 1) != Ul) {
    if (U <= myKnots->Value(2)) myIndex = 1;
    else {
      for (myIndex = 2; myIndex <= myNbElements; myIndex++)
        if (U >= myKnots->Value(myIndex) && U <= myKnots->Value(myIndex + 1)) break;
      if (myIndex > myNbElements) myIndex = myNbElements;
    }
    Uf = myKnots->Value(myIndex);
    Ul = myKnots->Value(myIndex + 1);
    Denom = 1. / (Ul - Uf);
    USum = Uf + Ul;
    myPtr = (myIndex - 1) * (myBase.WorkDegree() + 1) * myDimension + 1;
  }
  const int deg = myDegree(myIndex);
  if (deg < 2) { Vec.Init(0.); return; }
  if (!HasSecn.Value(myIndex)) Update(myIndex, 2);
  double S = (2 * U - USum) * Denom;
  PLib::NoDerivativeEvalPolynomial(S, deg - 2, myDimension, (deg - 2) * myDimension, myDsecn(1 + (myIndex - 1) * (myBase.WorkDegree() - 1) * myDimension), Vec(Vec.Lower()));
  S = 4 * Denom * Denom;
  for (int i = Vec.Lower(); i <= Vec.Upper(); i++) Vec(i) *= S;
}

static string ints(const vector<int>& v) {
  string s = "[";
  for (size_t i = 0; i < v.size(); ++i) s += (i ? "," : "") + std::to_string(v[i]);
  return s + "]";
}

int main(int argc, char**) {
  oracle::Out out;
  // Any argument: only a few cases.
  out.begin(argc > 1 ? "appdef_variational_small" : "appdef_variational");
  oracle::Rng rng(20260);
  auto pick = [&](int a, int b) { return a + int(rng.next() % uint64_t(b - a + 1)); };
  for (int c = 0; c < (argc > 1 ? 40 : 600); ++c) {
    const int nb = c % 7 == 0 ? pick(3, 6) : pick(5, 45);
    int n3 = pick(0, 2), n2 = pick(0, 2);
    if (n3 + n2 == 0) n3 = 1;
    // Waves with a different phase for each curve, and noise in some cases.
    const double noise = c % 3 == 0 ? rng.uniform(0, 0.2) : 0;
    vector<double> phase, freq;
    for (int i = 0; i < n3 + n2; ++i) { phase.push_back(rng.uniform(0, 6)); freq.push_back(rng.uniform(1, 9)); }
    AppDef_MultiLine line(nb);
    vector<double> points, tangents, curvatures;
    vector<int> kinds;
    auto couples = new NCollection_HArray1<AppParCurves_ConstraintCouple>(1, nb);
    for (int i = 1; i <= nb; ++i) {
      int kind = 0;
      if (i == 1 || i == nb) kind = pick(0, 3);
      else if (rng.uniform(0, 1) < 0.08) kind = pick(1, 3);
      const double t = (i - 1.0 + (i > 1 && i < nb ? rng.uniform(-0.3, 0.3) : 0)) / (nb - 1);
      AppDef_MultiPointConstraint mp(n3, n2);
      for (int k = 0; k < n3 + n2; ++k) {
        const double a = freq[k] * t + phase[k];
        const double x[3] = {10 * t + rng.uniform(-noise, noise), 2 * std::sin(a) + rng.uniform(-noise, noise), 3 * t * t};
        const double d[3] = {10, 2 * freq[k] * std::cos(a), 6 * t};
        if (k < n3) mp.SetPoint(k + 1, gp_Pnt(x[0], x[1], x[2]));
        else mp.SetPoint2d(k + 1, gp_Pnt2d(x[0], x[1]));
        for (int j = 0; j < (k < n3 ? 3 : 2); ++j) points.push_back(x[j]);
        if (kind < 2) continue;
        // The curvature is a vector across the tangent.
        const double l = std::sqrt(d[0] * d[0] + d[1] * d[1]), r = rng.uniform(0.01, 0.3);
        const double n[3] = {-d[1] / l * r, d[0] / l * r, 0};
        if (k < n3) mp.SetTang(k + 1, gp_Vec(d[0], d[1], d[2]));
        else mp.SetTang2d(k + 1, gp_Vec2d(d[0], d[1]));
        for (int j = 0; j < (k < n3 ? 3 : 2); ++j) tangents.push_back(d[j]);
        if (kind < 3) continue;
        if (k < n3) mp.SetCurv(k + 1, gp_Vec(n[0], n[1], n[2]));
        else mp.SetCurv2d(k + 1, gp_Vec2d(n[0], n[1]));
        for (int j = 0; j < (k < n3 ? 3 : 2); ++j) curvatures.push_back(n[j]);
      }
      line.SetValue(i, mp);
      kinds.push_back(kind);
      couples->SetValue(i, AppParCurves_ConstraintCouple(i, AppParCurves_Constraint(kind)));
    }
    const int degree = pick(3, 14), continuity = pick(0, 2), segments = c % 4 == 0 ? pick(1, 4) : 60, iterations = pick(0, 5);
    const double tol = c % 11 == 0 ? 0 : std::pow(10, rng.uniform(-4, 0));
    const bool minmax = c % 2, cutting = c % 5 != 1;
    const double w[3] = {rng.uniform(0, 1), rng.uniform(0, 1), rng.uniform(0.01, 1)};
    string j = "{\"n3\":" + std::to_string(n3) + ",\"n2\":" + std::to_string(n2) + ",\"kinds\":" + ints(kinds) + ",\"points\":" + oracle::arr(points) + ",\"tangents\":" + oracle::arr(tangents) + ",\"curvatures\":" +
               oracle::arr(curvatures) + ",\"set\":" + ints({degree, continuity, segments, iterations, minmax, cutting}) + ",\"tol\":" + oracle::num(tol) + ",\"weights\":" + oracle::arr({w[0], w[1], w[2]});
    std::fprintf(stderr, "%d\n", c);
    try {
      AppDef_Variational v(line, 1, nb, couples);
      vector<int> taken;
      taken.push_back(v.SetMaxDegree(degree));
      taken.push_back(v.SetContinuity(continuity == 0 ? GeomAbs_C0 : continuity == 1 ? GeomAbs_C1 : GeomAbs_C2));
      taken.push_back(v.SetMaxSegment(segments));
      v.SetTolerance(tol);
      v.SetWithMinMax(minmax);
      taken.push_back(v.SetWithCutting(cutting));
      v.SetNbIterations(iterations);
      v.SetCriteriumWeight(w[0], w[1], w[2]);
      j += ",\"taken\":" + ints(taken) + ",\"created\":" + std::to_string(v.IsCreated()) + ",\"over\":" + std::to_string(v.IsOverConstrained());
      v.Approximate();
      const AppParCurves_MultiBSpCurve m = v.Value();
      const AppParCurves_MultiCurve& mc = m;
      vector<double> poles, knots, pars;
      vector<int> mults;
      for (int i = 1; i <= m.NbPoles(); ++i) {
        for (int k = 1; k <= n3; ++k) { const gp_Pnt p = mc.Value(i).Point(k); poles.insert(poles.end(), {p.X(), p.Y(), p.Z()}); }
        for (int k = 1; k <= n2; ++k) { const gp_Pnt2d p = mc.Value(i).Point2d(n3 + k); poles.insert(poles.end(), {p.X(), p.Y()}); }
      }
      for (int i = m.Knots().Lower(); i <= m.Knots().Upper(); ++i) { knots.push_back(m.Knots()(i)); mults.push_back(m.Multiplicities()(i)); }
      for (int i = 1; i <= nb; ++i) pars.push_back(v.Parameters()->Value(i));
      double a, b, e;
      v.Criterium(a, b, e);
      j += ",\"poles\":" + oracle::arr(poles) + ",\"knots\":" + oracle::arr(knots) + ",\"mults\":" + ints(mults) + ",\"pars\":" + oracle::arr(pars) + ",\"errors\":" + oracle::arr({v.MaxError(), v.QuadraticError(), v.AverageError(), a, b, e}) +
           ",\"worst\":" + std::to_string(v.MaxErrorIndex());
    } catch (const Standard_Failure&) {
      j += ",\"error\":1";
    }
    out.case_(j + "}");
  }
  out.end();
}
