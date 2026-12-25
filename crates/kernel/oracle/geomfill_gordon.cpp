// GeomFill_Gordon: surfaces through networks of profiles and guides, with the report of how each one was built.
#include "oracle.hxx"

#include <GeomFill_Gordon.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <GeomConvert.hxx>
#include <NCollection_Array2.hxx>
#include <Standard_Failure.hxx>
#include <gp_Ax3.hxx>

using std::string;
using std::vector;
using Curve = occ::handle<Geom_BSplineCurve>;

static oracle::Out out;

static string curves(const vector<Curve>& cs) {
  string j = "[";
  for (size_t i = 0; i < cs.size(); ++i) {
    const Curve& c = cs[i];
    vector<double> p, w, k;
    for (int n = 1; n <= c->NbPoles(); ++n) {
      p.insert(p.end(), {c->Pole(n).X(), c->Pole(n).Y(), c->Pole(n).Z()});
      if (c->IsRational()) w.push_back(c->Weight(n));
    }
    for (int n = 1; n <= c->NbKnots(); ++n) k.insert(k.end(), {c->Knot(n), double(c->Multiplicity(n))});
    j += string(i ? "," : "") + "{\"degree\":" + std::to_string(c->Degree()) + ",\"periodic\":" + (c->IsPeriodic() ? "true" : "false") + ",\"poles\":" + oracle::arr(p) + ",\"weights\":" + oracle::arr(w) + ",\"knots\":" + oracle::arr(k) + "}";
  }
  return j + "]";
}

static void run(const string& name, const vector<Curve>& profiles, const vector<Curve>& guides, double tol, bool approximate) {
  string j = "{\"name\":" + oracle::str(name) + ",\"tol\":" + oracle::num(tol) + ",\"approximate\":" + (approximate ? "true" : "false") + ",\"profiles\":" + curves(profiles) + ",\"guides\":" + curves(guides);
  try {
    NCollection_Array1<occ::handle<Geom_Curve>> p(1, int(profiles.size())), g(1, int(guides.size()));
    for (size_t i = 0; i < profiles.size(); ++i) p(int(i) + 1) = profiles[i];
    for (size_t i = 0; i < guides.size(); ++i) g(int(i) + 1) = guides[i];
    GeomFill_Gordon f;
    f.Init(p, g, tol);
    if (approximate) f.SetApproximationMode(GeomFill_Gordon::ApproximationMode::AllowApproximateFallback);
    f.Perform();
    const auto& r = f.Report();
    j += ",\"status\":" + std::to_string(int(r.Status)) + ",\"stage\":" + std::to_string(int(r.FailedStage)) + ",\"is_approximate\":" + (r.IsApproximate ? "true" : "false");
    j += ",\"deviations\":" + oracle::arr({r.MaxContactGap, r.MaxReparametrizationDeviation, r.MaxProfileDeviation, r.MaxGuideDeviation, r.MaxApproximationDeviation});
    if (f.IsDone()) {
      const auto& s = f.Surface();
      vector<double> q, u, v;
      for (int i = 1; i <= s->NbUPoles(); ++i)
        for (int k = 1; k <= s->NbVPoles(); ++k) q.insert(q.end(), {s->Pole(i, k).X(), s->Pole(i, k).Y(), s->Pole(i, k).Z(), s->Weight(i, k)});
      for (int i = 1; i <= s->NbUKnots(); ++i) u.insert(u.end(), {s->UKnot(i), double(s->UMultiplicity(i))});
      for (int i = 1; i <= s->NbVKnots(); ++i) v.insert(v.end(), {s->VKnot(i), double(s->VMultiplicity(i))});
      j += ",\"degree\":" + oracle::arr({double(s->UDegree()), double(s->VDegree()), double(s->IsUPeriodic()), double(s->IsVPeriodic())}) + ",\"u\":" + oracle::arr(u) + ",\"v\":" + oracle::arr(v) + ",\"poles\":" + oracle::arr(q);
    }
    out.case_(j + "}");
  } catch (const Standard_Failure& e) {
    out.case_(j + ",\"error\":" + oracle::str(e.what()) + "}");
  }
}

static occ::handle<Geom_BSplineSurface> wavy(oracle::Rng& r, int nu, int nv, int du, int dv, double noise) {
  NCollection_Array2<gp_Pnt> p(1, nu, 1, nv);
  for (int i = 1; i <= nu; ++i)
    for (int j = 1; j <= nv; ++j) p(i, j) = gp_Pnt(10. * i + r.uniform(-noise, noise), 8. * j + r.uniform(-noise, noise), r.uniform(-4, 4));
  auto basis = [&](int n, int d, NCollection_Array1<double>& k, NCollection_Array1<int>& m) {
    const int inner = n - d - 1;
    k.Resize(1, inner + 2, false);
    m.Resize(1, inner + 2, false);
    for (int i = 1; i <= inner + 2; ++i) { k(i) = i - 1 + (i > 1 && i < inner + 2 ? r.uniform(-0.3, 0.3) : 0); m(i) = 1; }
    m(1) = m(inner + 2) = d + 1;
  };
  NCollection_Array1<double> ku, kv;
  NCollection_Array1<int> mu, mv;
  basis(nu, du, ku, mu);
  basis(nv, dv, kv, mv);
  return new Geom_BSplineSurface(p, ku, kv, mu, mv, du, dv);
}

static vector<double> places(oracle::Rng& r, double a, double b, int n, bool ends) {
  vector<double> v;
  for (int i = 0; i < n; ++i) {
    double t = ends ? double(i) / (n - 1) : (i + 0.5) / n;
    if (!ends || (i > 0 && i < n - 1)) t += r.uniform(-0.25, 0.25) / n;
    v.push_back(a + t * (b - a));
  }
  return v;
}

static Curve iso(const occ::handle<Geom_BSplineSurface>& s, bool u, double t) { return occ::down_cast<Geom_BSplineCurve>(u ? s->UIso(t) : s->VIso(t)); }

static void shuffle(oracle::Rng& r, vector<Curve>& c) {
  for (size_t i = c.size(); i-- > 1;) std::swap(c[i], c[r.next() % (i + 1)]);
  for (Curve& x : c)
    if (r.uniform(0, 1) < 0.4) x->Reverse();
}

// The straight curve from p to q
static Curve segment(gp_Pnt p, gp_Pnt q) {
  NCollection_Array1<gp_Pnt> c(1, 2);
  c(1) = p; c(2) = q;
  NCollection_Array1<double> k(1, 2);
  k(1) = 0; k(2) = 1;
  NCollection_Array1<int> m(1, 2);
  m.Init(2);
  return new Geom_BSplineCurve(c, k, m, 1);
}

int main() {
  out.begin("geomfill_gordon");
  oracle::Rng r(20261225);
  for (int k = 0; k < 60; ++k) {
    const int du = 1 + k % 3, dv = 1 + (k / 3) % 3;
    const auto s = wavy(r, du + 1 + k % 4, dv + 1 + k % 3, du, dv, k % 2 ? 1.5 : 0.);
    double u0, u1, v0, v1;
    s->Bounds(u0, u1, v0, v1);
    vector<Curve> p, g;
    for (double v : places(r, v0, v1, 2 + k % 4, k % 5 != 4)) p.push_back(iso(s, false, v));
    for (double u : places(r, u0, u1, 2 + (k / 2) % 4, k % 5 != 4)) g.push_back(iso(s, true, u));
    if (k % 3) { shuffle(r, p); shuffle(r, g); }
    if (k % 4 == 3) {  // one curve gets other parameters
      p[0]->IncreaseDegree(p[0]->Degree() + 1);
      p[0]->InsertKnot(p[0]->Knot(1) * 0.7 + p[0]->Knot(2) * 0.3);
      p[0]->SetKnot(2, p[0]->Knot(1) * 0.5 + p[0]->Knot(3) * 0.5);
    }
    run("iso-" + std::to_string(k), p, g, 1e-4, k % 8 == 7);
  }
  for (int k = 0; k < 16; ++k) {  // straight rulings of a hyperbolic paraboloid
    const gp_Pnt c[4] = {gp_Pnt(0, 0, r.uniform(-3, 3)), gp_Pnt(10, r.uniform(-1, 1), 0), gp_Pnt(r.uniform(-1, 1), 8, 1), gp_Pnt(11, 9, r.uniform(-3, 3))};
    auto at = [&](double u, double v) { return gp_Pnt(((c[0].XYZ() * (1 - u) + c[1].XYZ() * u) * (1 - v)) + ((c[2].XYZ() * (1 - u) + c[3].XYZ() * u) * v)); };
    vector<Curve> p, g;
    for (double v : places(r, 0, 1, 2 + k % 3, true)) p.push_back(segment(at(0, v), at(1, v)));
    for (double u : places(r, 0, 1, 2 + k % 4, true)) g.push_back(segment(at(u, 0), at(u, 1)));
    if (k % 2) { shuffle(r, p); shuffle(r, g); }
    run("straight-" + std::to_string(k), p, g, 1e-5, false);
  }
  for (int k = 0; k < 40; ++k) {  // rational and closed: cylinder, sphere, torus
    const gp_Ax3 ax(gp_Pnt(1, 2, 3), gp_Dir(0.6, 0, 0.8));
    const bool closed = k % 2;
    occ::handle<Geom_Surface> b;
    const double u1 = closed ? 2 * M_PI : 0.5 + 0.1 * k;
    if (k % 8 < 4) b = new Geom_RectangularTrimmedSurface(new Geom_CylindricalSurface(ax, 5), 0., u1, 0., 12.);
    else if (k % 8 < 6) b = new Geom_RectangularTrimmedSurface(new Geom_SphericalSurface(ax, 7), 0., u1, -0.9, 1.1);
    else b = closed && k % 16 > 8 ? occ::handle<Geom_Surface>(new Geom_ToroidalSurface(ax, 9, 2)) : new Geom_RectangularTrimmedSurface(new Geom_ToroidalSurface(ax, 9, 2), 0., u1, 0.3, 2.5);
    const auto s = GeomConvert::SurfaceToBSplineSurface(b);
    double a0, a1, v0, v1;
    s->Bounds(a0, a1, v0, v1);
    vector<Curve> p, g;
    const bool seam = closed && k % 4 == 3;
    const int n = 3 + k % 3;
    for (double v : places(r, v0, v1, 2 + k % 4, true)) p.push_back(iso(s, false, v));
    if (seam) for (int i = 0; i < n; ++i) g.push_back(iso(s, true, a0 + (a1 - a0) * i / n));  // the seam is left to the algorithm
    else for (double u : places(r, a0, a1, n, true)) g.push_back(iso(s, true, u));
    if (k % 5 == 4) { shuffle(r, p); shuffle(r, g); }
    run("round-" + std::to_string(k), p, g, 1e-4, k % 6 >= 3);
  }
  for (int k = 0; k < 12; ++k) {  // closed polynomial profiles around an axis, guides from ring to ring
    const int n = 5 + k % 4, rings = 2 + k % 3;
    vector<Curve> p, g;
    vector<vector<gp_Pnt>> on;
    const int d = 2 + k % 2;
    for (int i = 0; i < rings; ++i) {
      NCollection_Array1<gp_Pnt> c(1, n);
      NCollection_Array1<double> kn(1, n + 1);
      NCollection_Array1<int> m(1, n + 1);
      m.Init(1);
      for (int q = 1; q <= n; ++q) {
        const double a = 2 * M_PI * q / n, rad = 5 + i + r.uniform(-0.5, 0.5);
        c(q) = gp_Pnt(rad * std::cos(a), rad * std::sin(a), 6 * i + r.uniform(-0.5, 0.5));
      }
      for (int q = 1; q <= n + 1; ++q) kn(q) = q - 1;
      p.push_back(new Geom_BSplineCurve(c, kn, m, d, true));
      on.push_back({});
      for (int q = 0; q < 4; ++q) on.back().push_back(p.back()->Value(p.back()->FirstParameter() + (p.back()->LastParameter() - p.back()->FirstParameter()) * q / 4.));
    }
    for (int q = 0; q < 4; ++q) {
      NCollection_Array1<gp_Pnt> c(1, rings);
      NCollection_Array1<double> kn(1, rings);
      NCollection_Array1<int> m(1, rings);
      m.Init(1);
      for (int i = 1; i <= rings; ++i) { c(i) = on[i - 1][q]; kn(i) = i - 1; }
      m(1) = m(rings) = 2;
      g.push_back(new Geom_BSplineCurve(c, kn, m, 1));
    }
    if (k % 4 == 3) { shuffle(r, p); shuffle(r, g); }
    run("rings-" + std::to_string(k), p, g, 1e-4, k % 6 == 5);
  }
  for (int k = 0; k < 6; ++k) {  // networks that are none
    const auto s = wavy(r, 4, 4, 2, 2, 0.5);
    double u0, u1, v0, v1;
    s->Bounds(u0, u1, v0, v1);
    vector<Curve> p = {iso(s, false, v0), iso(s, false, v1)}, g = {iso(s, true, u0), iso(s, true, u1)};
    if (k == 0) p.pop_back();
    if (k == 1) p[0]->Translate(gp_Vec(0, 0, 1));
    if (k == 2) p.push_back(iso(s, false, v0));
    if (k == 3) g.push_back(iso(s, false, (v0 + v1) / 2));
    if (k == 4) p[0]->Translate(gp_Vec(0, 0, 5e-5));
    if (k == 5) g[1]->Segment(v0 + 0.1, v1);
    run("odd-" + std::to_string(k), p, g, 1e-4, true);
  }
  out.end();
}
