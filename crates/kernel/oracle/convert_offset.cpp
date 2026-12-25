// Golden generator for the offset curves of GeomConvert and Geom2dConvert, which are approximated: CurveToBSplineCurve
// and the ApproxCurve classes, of whole and of trimmed curves beside circles, ellipses, Bezier curves and splines.
//   convert_offset <number of cases>
#include "oracle.hxx"
#include <Geom2dConvert.hxx>
#include <Geom2dConvert_ApproxCurve.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_BezierCurve.hxx>
#include <Geom2d_Circle.hxx>
#include <Geom2d_Ellipse.hxx>
#include <Geom2d_OffsetCurve.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <GeomConvert.hxx>
#include <GeomConvert_ApproxCurve.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_Circle.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_OffsetCurve.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <Standard_Failure.hxx>
#include <type_traits>

using oracle::arr;
template <class T> using H = occ::handle<T>;

template <class C> std::vector<double> numbers(const C& c) {
  if (c.IsNull()) return {};
  std::vector<double> v = {double(c->Degree()), double(c->NbPoles())};
  for (int i = 1; i <= c->NbPoles(); ++i) {
    v.push_back(c->Pole(i).X()), v.push_back(c->Pole(i).Y());
    if constexpr (std::is_same_v<C, H<Geom_BSplineCurve>>) v.push_back(c->Pole(i).Z());
  }
  for (int i = 1; i <= c->NbKnots(); ++i) v.push_back(c->Knot(i)), v.push_back(c->Multiplicity(i));
  return v;
}

template <class F> std::string tried(F f) {
  try {
    return arr(f());
  } catch (const Standard_Failure&) {
    return "null";
  }
}

int main(int, char** a) {
  oracle::Out out;
  out.begin("convert_offset");
  oracle::Rng r(8022026);
  const Convert_ParameterisationType types[] = {Convert_TgtThetaOver2, Convert_RationalC1, Convert_QuasiAngular};
  const GeomAbs_Shape orders[] = {GeomAbs_C0, GeomAbs_C1, GeomAbs_C2};
  for (int i = 0; i < std::atoi(a[1]); ++i) {
    const int kind = i % 4, dim = 2 + i / 4 % 2, nb = kind == 2 ? 3 + int(r.next() % 4) : 5 + int(r.next() % 6);
    const bool trimmed = i / 8 % 2;
    std::vector<double> p;  // The radii, or the poles.
    if (kind < 2) {
      const double a = r.uniform(1, 9);
      p = {a, kind ? a * r.uniform(0.2, 1) : a};
    } else {
      for (int k = 0; k < nb; ++k)
        for (int d = 0; d < dim; ++d) p.push_back(d ? r.uniform(-3, 3) : 3 * k + r.uniform(-1, 1));
    }
    // Knots with a break of C1 or C2 in every second spline.
    std::vector<double> kn = {0};
    std::vector<double> mu = {4};
    for (int left = nb - 4; kind == 3 && left > 0;) {
      const int m = i % 8 == 3 ? 1 : 1 + int(r.next() % std::min(2, left));
      kn.push_back(kn.back() + r.uniform(0.2, 1)), mu.push_back(m), left -= m;
    }
    kn.push_back(kn.back() + r.uniform(0.2, 1)), mu.push_back(4);
    NCollection_Array1<double> knots(1, int(kn.size()));
    NCollection_Array1<int> mults(1, int(kn.size()));
    for (int k = 0; k < int(kn.size()); ++k) knots(k + 1) = kn[k], mults(k + 1) = int(mu[k]);
    const double off = r.uniform(-1, 1) * (i % 3 ? 0.5 : 4);
    double t0 = kind < 2 ? r.uniform(0, 3) : kn.back() * r.uniform(0, 0.4);
    double t1 = kind < 2 ? t0 + r.uniform(0.1, 6) : kn.back() * r.uniform(0.5, 1);
    if (kind == 2) t0 = r.uniform(0, 0.4), t1 = r.uniform(0.5, 1);
    const Convert_ParameterisationType type = types[r.next() % 3];
    const int o = int(r.next() % 3), segments = 1 + int(r.next() % 12), degree = 5 + int(r.next() % 9);
    const double tol = std::pow(10., -double(1 + r.next() % 7));
    std::string answer;
    if (dim == 2) {
      H<Geom2d_Curve> c;
      const gp_Ax2d ax(gp_Pnt2d(1, 2), gp_Dir2d(0.6, 0.8));
      if (kind == 0) c = new Geom2d_Circle(ax, p[0]);
      if (kind == 1) c = new Geom2d_Ellipse(ax, p[0], p[1]);
      NCollection_Array1<gp_Pnt2d> poles(1, nb);
      for (int k = 0; kind > 1 && k < nb; ++k) poles(k + 1) = gp_Pnt2d(p[2 * k], p[2 * k + 1]);
      if (kind == 2) c = new Geom2d_BezierCurve(poles);
      if (kind == 3) c = new Geom2d_BSplineCurve(poles, knots, mults, 3);
      answer = tried([&] {
        H<Geom2d_Curve> f = new Geom2d_OffsetCurve(c, off);
        if (trimmed) f = new Geom2d_TrimmedCurve(f, t0, t1);
        return numbers(Geom2dConvert::CurveToBSplineCurve(f, type));
      }) + "," + tried([&] {
        H<Geom2d_Curve> f = new Geom2d_OffsetCurve(c, off);
        if (trimmed) f = new Geom2d_TrimmedCurve(f, t0, t1);
        const Geom2dConvert_ApproxCurve a(f, tol, orders[o], segments, degree);
        std::vector<double> v = {double(a.IsDone()), double(a.HasResult()), a.MaxError()}, w = numbers(a.Curve());
        v.insert(v.end(), w.begin(), w.end());
        return v;
      });
    } else {
      H<Geom_Curve> c;
      const gp_Ax2 ax(gp_Pnt(1, 2, 3), gp_Dir(0, 0.6, 0.8), gp_Dir(1, 0, 0));
      if (kind == 0) c = new Geom_Circle(ax, p[0]);
      if (kind == 1) c = new Geom_Ellipse(ax, p[0], p[1]);
      NCollection_Array1<gp_Pnt> poles(1, nb);
      for (int k = 0; kind > 1 && k < nb; ++k) poles(k + 1) = gp_Pnt(p[3 * k], p[3 * k + 1], p[3 * k + 2]);
      if (kind == 2) c = new Geom_BezierCurve(poles);
      if (kind == 3) c = new Geom_BSplineCurve(poles, knots, mults, 3);
      const gp_Dir d(0.1, 0.5, 0.8);
      answer = tried([&] {
        H<Geom_Curve> f = new Geom_OffsetCurve(c, off, d);
        if (trimmed) f = new Geom_TrimmedCurve(f, t0, t1);
        return numbers(GeomConvert::CurveToBSplineCurve(f, type));
      }) + "," + tried([&] {
        H<Geom_Curve> f = new Geom_OffsetCurve(c, off, d);
        if (trimmed) f = new Geom_TrimmedCurve(f, t0, t1);
        const GeomConvert_ApproxCurve a(f, tol, orders[o], segments, degree);
        std::vector<double> v = {double(a.IsDone()), double(a.HasResult()), a.MaxError()}, w = numbers(a.Curve());
        v.insert(v.end(), w.begin(), w.end());
        return v;
      });
    }
    out.case_("{\"i\":" + arr({double(kind), double(dim), off, double(trimmed), t0, t1, double(type), double(o), double(segments), double(degree), tol}) +
              ",\"p\":" + arr(p) + ",\"k\":" + arr(kn) + ",\"m\":" + arr(mu) + ",\"r\":[" + answer + "]}");
  }
  out.end();
}
