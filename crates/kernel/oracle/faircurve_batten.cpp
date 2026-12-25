// FairCurve_Batten: battens between two points with and without given angles, free and given lengths, slopes, and battens
// that are bent again afterwards. "p" the points, "o" [height, slope, free sliding, order 1, order 2, angle 1, angle 2,
// sliding factor, iterations, tolerance], then for each computation in "r": [returned, code, angle 1, angle 2, sliding
// factor, degree, poles, knots, mults], "x" when OCCT throws.
#include "oracle.hxx"
#include <FairCurve_Batten.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Standard_Failure.hxx>
using V = std::vector<double>;

static void put(V &r, FairCurve_Batten &b, bool ok, FairCurve_AnalysisCode code) {
  r.insert(r.end(), {(double)ok, (double)code, b.GetAngle1(), b.GetAngle2(), b.GetSlidingFactor()});
  occ::handle<Geom2d_BSplineCurve> c = b.Curve();
  r.push_back(c->Degree());
  r.push_back(c->NbPoles());
  for (int i = 1; i <= c->NbPoles(); ++i) { r.push_back(c->Pole(i).X()); r.push_back(c->Pole(i).Y()); }
  r.push_back(c->NbKnots());
  for (int i = 1; i <= c->NbKnots(); ++i) { r.push_back(c->Knot(i)); r.push_back(c->Multiplicity(i)); }
}

int main() {
  oracle::Out out;
  out.begin("faircurve_batten");
  oracle::Rng r(0xba77);
  for (int i = 0; i < 700; ++i) {
    double s = std::pow(10., r.uniform(-1, 2));
    gp_Pnt2d p1(r.uniform(-s, s), r.uniform(-s, s)), p2(r.uniform(-s, s), r.uniform(-s, s));
    // ChFi3d takes a twentieth of the distance, a free length and few iterations.
    bool chfi = i % 2 == 0;
    double h = chfi ? p2.Distance(p1) / 20 : p2.Distance(p1) * std::pow(10., r.uniform(-3, 0));
    double slope = !chfi && r.next() % 3 == 0 ? r.uniform(-0.05, 0.05) : 0;
    bool freeS = chfi || r.next() % 2;
    int o1 = r.next() % 4 ? 1 : 0, o2 = r.next() % 4 ? 1 : 0;
    double lim = i % 5 == 0 ? 3.1 : 1.2;
    double a1 = r.uniform(-lim, lim), a2 = r.uniform(-lim, lim), sf = r.uniform(0.9, 1.3);
    if (i % 11 == 0) a2 = a1;
    if (i % 13 == 0) a1 = 0;
    int it = chfi ? 25 : 50;
    double tol = chfi ? 1.e-2 : 1.e-3;
    gp_Pnt2d q(p2.X() + r.uniform(-0.4, 0.4) * s, p2.Y() + r.uniform(-0.4, 0.4) * s);
    std::string j = "{\"p\":" + oracle::arr({p1.X(), p1.Y(), p2.X(), p2.Y(), q.X(), q.Y()}) + ",\"o\":" +
                    oracle::arr({h, slope, (double)freeS, (double)o1, (double)o2, a1, a2, sf, (double)it, tol});
    V res;
    try {
      FairCurve_Batten b(p1, p2, h, slope);
      b.SetFreeSliding(freeS);
      if (o1) b.SetAngle1(a1); else b.SetConstraintOrder1(0);
      if (o2) b.SetAngle2(a2); else b.SetConstraintOrder2(0);
      if (!freeS) b.SetSlidingFactor(sf);
      res.push_back(b.SlidingOfReference());
      FairCurve_AnalysisCode code;
      bool ok = b.Compute(code, it, tol);
      put(res, b, ok, code);
      if (!chfi) {
        b.SetP2(q);
        ok = b.Compute(code, it, tol);
        put(res, b, ok, code);
      }
    } catch (Standard_Failure &) {
      j += ",\"x\":1";
    }
    out.case_(j + ",\"r\":" + oracle::arr(res) + "}");
  }
  out.end();
}
