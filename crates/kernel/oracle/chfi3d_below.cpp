// What ChFi3d_Builder_0.cxx needs from below: Extrema_LocateExtCC, LocalAnalysis_CurveContinuity, GeomLProp_CLProps and
// GeomLib::AdjustExtremity, on random curves, some with ends where the first derivatives are null.
// `chfi3d_below small` writes the golden of the repository.
// The templates are compiled here: with the tests left out, as in the libraries of OCCT.
#define No_Exception
#include "chfi3d_common.hxx"

#include <Extrema_LocateExtCC.hxx>
#include <Extrema_POnCurv.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_Circle.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_Line.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <GeomLib.hxx>
#include <GeomLProp_CLProps.hxx>
#include <LocalAnalysis_CurveContinuity.hxx>
#include <gp_Elips.hxx>

using namespace cf;
using oracle::Rng;

static gp_XYZ rnd3(Rng &r, double a) { double x = r.uniform(-a, a), y = r.uniform(-a, a), z = r.uniform(-a, a); return gp_XYZ(x, y, z); }

/// The curves of the two sides, one after the other from the same random numbers.
static std::vector<Curve3> curves(int n) {
  Rng r(31);
  std::vector<Curve3> l;
  for (int i = 0; i < n; ++i) {
    gp_Pnt o(rnd3(r, 3));
    gp_Dir z(rnd3(r, 1)), x(rnd3(r, 1));
    gp_Ax2 ax(o, z, x);
    double a = r.uniform(1, 4), b = a * r.uniform(0.2, 1);
    switch (i % 6) {
      case 0: l.push_back(new Geom_Line(o, z)); break;
      case 1: l.push_back(new Geom_Circle(ax, a)); break;
      case 2: l.push_back(new Geom_Ellipse(ax, a, b)); break;
      default: {
        int np = 4 + i % 3;
        NCollection_Array1<gp_Pnt> p(1, np);
        for (int k = 1; k <= np; ++k) p(k) = gp_Pnt(o.XYZ() + rnd3(r, 1) + gp_XYZ(k, 0, 0));
        // Equal poles: no first derivative at the start, or no second one either.
        if (i % 12 == 4) p(2) = p(1);
        if (i % 12 == 5) p(2) = p(3) = p(1);
        if (i % 6 == 3) {
          NCollection_Array1<double> k(1, 3);
          k(1) = 0; k(2) = 0.4; k(3) = 1;
          NCollection_Array1<int> m(1, 3);
          m(1) = m(3) = np - 1; m(2) = 1;
          l.push_back(new Geom_BSplineCurve(p, k, m, np - 2));
        } else {
          l.push_back(new Geom_BezierCurve(p));
        }
      }
    }
  }
  return l;
}

int main(int argc, char **argv) {
  bool small = argc > 1 && std::string(argv[1]) == "small";
  oracle::Out out;
  out.begin("chfi3d_below");
  std::vector<Curve3> cs = curves(small ? 18 : 120);
  Rng r(77);
  L ext, cont, props, adj;
  for (size_t i = 0; i < cs.size(); ++i) {
    const Curve3 &c = cs[i], &e = cs[(i * 7 + 3) % cs.size()];
    double cf0 = std::max(c->FirstParameter(), -3.), cl0 = std::min(c->LastParameter(), 3.);
    double ef0 = std::max(e->FirstParameter(), -3.), el0 = std::min(e->LastParameter(), 3.);
    for (int k = 0; k < 6; ++k) {
      double u = cf0 + (cl0 - cf0) * (k == 0 ? 0. : r.uniform(0, 1)), v = ef0 + (el0 - ef0) * (k == 0 ? 0. : r.uniform(0, 1));
      ext.t([&](L &o) {
        GeomAdaptor_Curve a(c, cf0, cl0), b(e, ef0, el0);
        Extrema_LocateExtCC x(a, b, u, v);
        o.i(x.IsDone());
        if (x.IsDone()) {
          Extrema_POnCurv p, q;
          x.Point(p, q);
          o.n(x.SquareDistance()).n(p.Parameter()).n(q.Parameter()).p(p.Value()).p(q.Value());
        }
      });
      // A curve on itself (smooth there), or on another one.
      const Curve3 &g = k % 2 ? c : e;
      double w = k % 2 ? u : v;
      for (auto s : {GeomAbs_C0, GeomAbs_C1, GeomAbs_C2, GeomAbs_G1, GeomAbs_G2, GeomAbs_C3})
        cont.t([&](L &o) {
          LocalAnalysis_CurveContinuity x(c, u, g, w, s, 1e-6, k > 3 ? 100. : 0.001, 0.5, 0.5, 0.5, 0.5);
          o.i(x.IsDone()).i(x.IsDone() ? 0 : x.StatusError());
          if (!x.IsDone()) return;
          o.i(x.IsC0()).i(x.IsC1()).i(x.IsC2()).i(x.IsG1()).i(x.IsG2());
          o.n(x.C0Value()).n(x.C1Angle()).n(x.C2Angle()).n(x.G1Angle()).n(x.G2Angle()).n(x.C1Ratio()).n(x.C2Ratio()).n(x.G2CurvatureVariation());
        });
      for (int n = 0; n <= 3; ++n) {
        GeomLProp_CLProps p(c, u, n, 1e-9);
        props.t([&](L &o) { o.p(p.Value()).i(p.IsTangentDefined()).v(p.D1()).v(p.D2()).v(p.D3()); });
        props.t([&](L &o) { gp_Dir d; p.Tangent(d); o.v(gp_Vec(d)); });
        props.t([&](L &o) { o.n(p.Curvature()); });
        props.t([&](L &o) { gp_Dir d; p.Normal(d); o.v(gp_Vec(d)); });
        props.t([&](L &o) { gp_Pnt q; p.CentreOfCurvature(q); o.p(q); });
      }
    }
    adj.t([&](L &o) {
      occ::handle<Geom_BoundedCurve> t = occ::down_cast<Geom_BoundedCurve>(c);
      if (t.IsNull() || i % 2) t = new Geom_TrimmedCurve(c, cf0 + (cl0 - cf0) * .1, cf0 + (cl0 - cf0) * .8);
      gp_Pnt a, b;
      gp_Vec va, vb;
      t->D1(t->FirstParameter(), a, va);
      t->D1(t->LastParameter(), b, vb);
      a.Translate(gp_Vec(rnd3(r, .1)));
      b.Translate(gp_Vec(rnd3(r, .1)));
      va += gp_Vec(rnd3(r, .2));
      vb += gp_Vec(rnd3(r, .2));
      GeomLib::AdjustExtremity(t, a, b, va, vb);
      curve(o, Curve3(t));
    });
  }
  out.case_("{\"name\":\"below\",\"ext\":" + ext.str() + ",\"cont\":" + cont.str() + ",\"props\":" + props.str() + ",\"adjust\":" + adj.str() + "}");
  out.end();
}
