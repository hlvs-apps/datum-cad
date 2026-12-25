// GeomConvert and Geom2dConvert: ConcatC1 (with Hermit::Solution for rational curves) and C0BSplineToC1BSplineCurve.
// Chains of lines, arcs and splines, open and closed, smooth and with corners; splines with C0 knots.
// Curve: [degree, poles, knots, poles.., weights.., knots.., mults..]. Case: {"k", "d": 2|3, "in": [curve..],
// "tol", "closed", "out": [curve..], "ix": [..], "ring"} or "e":1 when OCCT threw.
#include "oracle.hxx"
#include <Convert_ParameterisationType.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GCE2d_MakeArcOfCircle.hxx>
#include <Geom2dConvert.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <GeomConvert.hxx>
#include <GeomConvert_CompCurveToBSplineCurve.hxx>
#include <Geom2dConvert_CompCurveToBSplineCurve.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <NCollection_HArray1.hxx>
#include <Standard_Failure.hxx>
#include <cmath>

using oracle::Rng;
using V = std::vector<double>;
static oracle::Out out;

struct D3 {
  static constexpr int dim = 3;
  using Pnt = gp_Pnt; using Vec = gp_Vec; using Curve = Geom_BSplineCurve; using Any = Geom_Curve;
  static Pnt pnt(double x, double y, double z) { return Pnt(x, y, z); }
  static void put(V &v, const Pnt &p) { v.insert(v.end(), {p.X(), p.Y(), p.Z()}); }
  static occ::handle<Any> arc(const Pnt &a, const Vec &t, const Pnt &b) { GC_MakeArcOfCircle m(a, t, b); return m.IsDone() ? m.Value() : occ::handle<Geom_TrimmedCurve>(); }
  static occ::handle<Curve> convert(const occ::handle<Any> &c) { return GeomConvert::CurveToBSplineCurve(c); }
  static void concat(NCollection_Array1<occ::handle<Curve>> &c, const NCollection_Array1<double> &t, occ::handle<NCollection_HArray1<int>> &ix, occ::handle<NCollection_HArray1<occ::handle<Curve>>> &o, bool &closed) { GeomConvert::ConcatC1(c, t, ix, o, closed, 1e-7); }
  static void c1(occ::handle<Curve> &c, double tol) { GeomConvert::C0BSplineToC1BSplineCurve(c, tol); }
};
struct D2 {
  static constexpr int dim = 2;
  using Pnt = gp_Pnt2d; using Vec = gp_Vec2d; using Curve = Geom2d_BSplineCurve; using Any = Geom2d_Curve;
  static Pnt pnt(double x, double y, double) { return Pnt(x, y); }
  static void put(V &v, const Pnt &p) { v.insert(v.end(), {p.X(), p.Y()}); }
  static occ::handle<Any> arc(const Pnt &a, const Vec &t, const Pnt &b) { GCE2d_MakeArcOfCircle m(a, t, b); return m.IsDone() ? m.Value() : occ::handle<Geom2d_TrimmedCurve>(); }
  static occ::handle<Curve> convert(const occ::handle<Any> &c) { return Geom2dConvert::CurveToBSplineCurve(c); }
  static void concat(NCollection_Array1<occ::handle<Curve>> &c, const NCollection_Array1<double> &t, occ::handle<NCollection_HArray1<int>> &ix, occ::handle<NCollection_HArray1<occ::handle<Curve>>> &o, bool &closed) { Geom2dConvert::ConcatC1(c, t, ix, o, closed, 1e-7); }
  static void c1(occ::handle<Curve> &c, double tol) { Geom2dConvert::C0BSplineToC1BSplineCurve(c, tol); }
};

template <class D> static std::string text(const occ::handle<typename D::Curve> &c) {
  V v{(double)c->Degree(), (double)c->NbPoles(), (double)c->NbKnots()};
  for (int i = 1; i <= c->NbPoles(); ++i) D::put(v, c->Pole(i));
  for (int i = 1; i <= c->NbPoles(); ++i) v.push_back(c->Weight(i));
  for (int i = 1; i <= c->NbKnots(); ++i) v.push_back(c->Knot(i));
  for (int i = 1; i <= c->NbKnots(); ++i) v.push_back(c->Multiplicity(i));
  v.push_back(c->IsPeriodic());
  return oracle::arr(v);
}

template <class D> static occ::handle<typename D::Curve> spline(Rng &r, const typename D::Pnt &a, const typename D::Vec &t, bool c0) {
  int degree = 2 + (int)(r.next() % 3), inner = c0 ? 1 + (int)(r.next() % 3) : (int)(r.next() % 2);
  NCollection_Array1<double> k(1, inner + 2);
  NCollection_Array1<int> m(1, inner + 2);
  int np = -degree - 1;
  for (int i = 1; i <= inner + 2; ++i) { k(i) = i == 1 ? 0 : k(i - 1) + r.uniform(0.3, 1.5); m(i) = i == 1 || i == inner + 2 ? degree + 1 : c0 ? degree : 1; np += m(i); }
  NCollection_Array1<typename D::Pnt> p(1, np);
  NCollection_Array1<double> w(1, np);
  p(1) = a;
  p(2) = a.Translated(t * r.uniform(0.2, 0.8));
  bool rational = r.next() % 2;
  for (int i = 1; i <= np; ++i) {
    if (i > 2) p(i) = D::pnt(p(i - 1).X() + r.uniform(0.2, 1), p(i - 1).Y() + r.uniform(-1, 1), r.uniform(-0.5, 0.5));
    w(i) = rational ? r.uniform(0.6, 1.7) : 1;
  }
  if (c0) for (int i = 2, at = degree + 1; i <= inner + 1; at += degree, ++i) if (r.next() % 2) {  // a smooth junction
    typename D::Vec d(p(at - 1), p(at));
    p(at + 1) = p(at).Translated(d * r.uniform(0.5, 1.5));
  }
  return new typename D::Curve(p, w, k, m, degree);
}

template <class D> static void chain(Rng &r) {
  using C = occ::handle<typename D::Curve>;
  int n = 2 + (int)(r.next() % 4);
  std::vector<C> cs;
  typename D::Pnt a = D::pnt(r.uniform(-3, 3), r.uniform(-3, 3), 0);
  typename D::Vec t(D::pnt(0, 0, 0), D::pnt(1, r.uniform(-1, 1), 0));
  bool closed = r.next() % 3 == 0;
  typename D::Pnt first = a;
  for (int i = 0; i < n; ++i) {
    C c;
    if (r.next() % 4 == 0) t = typename D::Vec(D::pnt(0, 0, 0), D::pnt(r.uniform(-1, 1), r.uniform(-1, 1), r.uniform(-1, 1)));  // a corner
    if (r.next() % 3 == 0) c = spline<D>(r, a, t, false);
    else {
      typename D::Pnt b = D::pnt(a.X() + r.uniform(-2, 2), a.Y() + r.uniform(-2, 2), 0);
      if (closed && i == n - 1 && a.Distance(first) > 1e-3) b = first;
      auto arc = D::arc(a, t, b);
      if (arc.IsNull()) return;
      c = D::convert(arc);
    }
    typename D::Pnt e; typename D::Vec d;
    c->D1(c->LastParameter(), e, d);
    a = e; t = d;
    if (t.Magnitude() < 1e-6) return;
    t.Normalize();
    if (r.next() % 3) {  // another speed
      NCollection_Array1<double> k(c->Knots());
      double f = r.uniform(0.5, 2);
      for (double &x : k) x *= f;
      c->SetKnots(k);
    }
    cs.push_back(c);
  }
  closed = closed && a.Distance(first) < 1e-7;
  std::string s = std::string("{\"k\":\"concat\",\"d\":") + std::to_string(D::dim) + ",\"closed\":" + (closed ? "1" : "0") + ",\"tol\":1e-05,\"in\":[";
  NCollection_Array1<C> tab(0, n - 1);
  NCollection_Array1<double> tol(0, n - 2);
  for (int i = 0; i < n; ++i) { tab(i) = cs[i]; if (i < n - 1) tol(i) = 1e-5; s += (i ? "," : "") + text<D>(cs[i]); }
  s += "],";
  try {
    occ::handle<NCollection_HArray1<int>> ix;
    occ::handle<NCollection_HArray1<C>> o;
    D::concat(tab, tol, ix, o, closed);
    s += "\"out\":[";
    for (int i = o->Lower(); i <= o->Upper(); ++i) s += (i > o->Lower() ? "," : "") + text<D>(o->Value(i));
    V v;
    for (int i = ix->Lower(); i <= ix->Upper(); ++i) v.push_back(ix->Value(i));
    s += "],\"ix\":" + oracle::arr(v) + ",\"ring\":" + (closed ? "1" : "0");
  } catch (const Standard_Failure &) { s += "\"e\":1"; }
  out.case_(s + "}");
}

template <class D> static void smooth(Rng &r) {
  typename D::Vec t(D::pnt(0, 0, 0), D::pnt(1, 0.2, 0));
  occ::handle<typename D::Curve> c = spline<D>(r, D::pnt(0, 0, 0), t, true);
  std::string s = std::string("{\"k\":\"c1\",\"d\":") + std::to_string(D::dim) + ",\"tol\":1e-05,\"in\":[" + text<D>(c) + "],";
  try { D::c1(c, 1e-5); s += "\"out\":[" + text<D>(c) + "]"; } catch (const Standard_Failure &) { s += "\"e\":1"; }
  out.case_(s + "}");
}

int main() {
  out.begin("concat_c1");
  Rng r(0xc0c1);
  for (int i = 0; i < 44; ++i) { chain<D3>(r); chain<D2>(r); }
  for (int i = 0; i < 14; ++i) { smooth<D3>(r); smooth<D2>(r); }
  out.end();
}
