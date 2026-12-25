// Golden generator for GeomGridEval: grids of points on curves and surfaces of every kind that sample a function of
// their own, above all on offset curves, on what is swept from them, and on offset surfaces.
//   geom_grid <number of rounds>
#include "oracle.hxx"
#include <GeomGridEval_Curve.hxx>
#include <GeomGridEval_Surface.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_BezierSurface.hxx>
#include <Geom_Circle.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_Hyperbola.hxx>
#include <Geom_Line.hxx>
#include <Geom_OffsetCurve.hxx>
#include <Geom_OffsetSurface.hxx>
#include <Geom_Parabola.hxx>
#include <Geom_SurfaceOfLinearExtrusion.hxx>
#include <Geom_SurfaceOfRevolution.hxx>
#include <Standard_Failure.hxx>

using oracle::arr;
template <class T> using H = occ::handle<T>;
oracle::Rng r(424243);

template <class G> struct Made {
  H<G> g;
  std::string json;
};

gp_Pnt point(double size, std::vector<double>& v) {
  const gp_Pnt p(r.uniform(-size, size), r.uniform(-size, size), r.uniform(-size, size));
  v.insert(v.end(), {p.X(), p.Y(), p.Z()});
  return p;
}
gp_Dir direction(std::vector<double>& v) {
  const double x = r.uniform(-1, 1), y = r.uniform(-1, 1), z = r.uniform(0.2, 1);
  v.insert(v.end(), {x, y, z});
  return gp_Dir(x, y, z);
}

/// Knots of a spline of degree 3 with `poles` poles.
void knots(int poles, NCollection_Array1<double>& k, NCollection_Array1<int>& m, std::vector<double>& flat) {
  for (int i = 1; i <= poles - 2; ++i) {
    k(i) = i == 1 ? 0 : k(i - 1) + r.uniform(0.2, 1);
    m(i) = i == 1 || i == poles - 2 ? 4 : 1;
    flat.push_back(k(i));
  }
}

Made<Geom_Curve> curve(int kind) {
  Made<Geom_Curve> c;
  std::vector<double> p, k, w;
  const auto json = [&](const char* name) {
    c.json = std::string("{\"k\":\"") + name + "\",\"p\":" + arr(p) + ",\"n\":" + arr(k) + ",\"w\":" + arr(w) + "}";
  };
  if (kind < 5) {
    const gp_Pnt o = point(5, p);
    const gp_Dir z = direction(p), x = direction(p);
    const gp_Ax2 a(o, z, x);
    const double big = r.uniform(1, 6), small = big * r.uniform(0.2, 1);
    p.insert(p.end(), {big, small});
    if (kind == 0) c.g = new Geom_Line(o, z), json("line");
    if (kind == 1) c.g = new Geom_Circle(a, big), json("circle");
    if (kind == 2) c.g = new Geom_Ellipse(a, big, small), json("ellipse");
    if (kind == 3) c.g = new Geom_Hyperbola(a, big, small), json("hyperbola");
    if (kind == 4) c.g = new Geom_Parabola(a, big), json("parabola");
    return c;
  }
  const int n = 4 + int(r.next() % 6);
  const bool rational = r.next() % 2;
  NCollection_Array1<gp_Pnt> poles(1, n);
  NCollection_Array1<double> weights(1, n);
  for (int i = 1; i <= n; ++i) {
    std::vector<double> v;
    poles(i) = point(1, v);
    poles(i).SetX(poles(i).X() + 2 * i), v[0] = poles(i).X();
    p.insert(p.end(), v.begin(), v.end());
    weights(i) = rational ? r.uniform(0.5, 2) : 1;
    if (rational) w.push_back(weights(i));
  }
  if (kind == 5) {
    if (rational) c.g = new Geom_BezierCurve(poles, weights);
    else c.g = new Geom_BezierCurve(poles);
    json("bezier");
  } else {
    NCollection_Array1<double> kn(1, n - 2);
    NCollection_Array1<int> m(1, n - 2);
    knots(n, kn, m, k);
    if (rational) c.g = new Geom_BSplineCurve(poles, weights, kn, m, 3);
    else c.g = new Geom_BSplineCurve(poles, kn, m, 3);
    json("bspline");
  }
  return c;
}

Made<Geom_Curve> maybe_offset(int kind, bool offset) {
  Made<Geom_Curve> c = curve(kind);
  if (!offset) return c;
  std::vector<double> v;
  const gp_Dir d = direction(v);
  v.push_back(r.uniform(-1, 1));
  c.g = new Geom_OffsetCurve(c.g, v[3], d);
  c.json = "{\"k\":\"offset\",\"c\":" + c.json + ",\"p\":" + arr(v) + "}";
  return c;
}

Made<Geom_Surface> surface(int kind) {
  Made<Geom_Surface> s;
  std::vector<double> p;
  if (kind < 2) {
    const Made<Geom_Curve> c = maybe_offset(1 + int(r.next() % 6), r.next() % 2);
    if (kind == 0) {
      const gp_Dir d = direction(p);
      s.g = new Geom_SurfaceOfLinearExtrusion(c.g, d);
    } else {
      const gp_Pnt o = point(3, p);
      const gp_Dir d = direction(p);
      s.g = new Geom_SurfaceOfRevolution(c.g, gp_Ax1(o, d));
    }
    s.json = std::string("{\"k\":\"") + (kind ? "revolution" : "extrusion") + "\",\"c\":" + c.json + ",\"p\":" + arr(p) + "}";
    return s;
  }
  const int nu = 4 + int(r.next() % 4), nv = 4 + int(r.next() % 4);
  NCollection_Array2<gp_Pnt> poles(1, nu, 1, nv);
  for (int i = 1; i <= nu; ++i)
    for (int j = 1; j <= nv; ++j) {
      poles(i, j) = gp_Pnt(i + r.uniform(-0.2, 0.2), j + r.uniform(-0.2, 0.2), r.uniform(-0.7, 0.7));
      p.insert(p.end(), {poles(i, j).X(), poles(i, j).Y(), poles(i, j).Z()});
    }
  std::vector<double> ku, kv;
  if (kind == 2) s.g = new Geom_BezierSurface(poles);
  else {
    NCollection_Array1<double> u(1, nu - 2), v(1, nv - 2);
    NCollection_Array1<int> mu(1, nu - 2), mv(1, nv - 2);
    knots(nu, u, mu, ku), knots(nv, v, mv, kv);
    s.g = new Geom_BSplineSurface(poles, u, v, mu, mv, 3, 3);
  }
  s.json = std::string("{\"k\":\"") + (kind == 2 ? "beziers" : "bsplines") + "\",\"p\":" + arr(p) + ",\"nv\":" + std::to_string(nv) +
           ",\"u\":" + arr(ku) + ",\"v\":" + arr(kv) + "}";
  return s;
}

/// Parameters inside of the range, in order or not.
NCollection_Array1<double> parameters(double first, double last, std::vector<double>& v) {
  if (last - first > 1e9) first = -2, last = 2;
  const int n = 1 + int(r.next() % 12);
  const bool ordered = r.next() % 4;
  NCollection_Array1<double> a(1, n);
  for (int i = 1; i <= n; ++i)
    v.push_back(a(i) = ordered && n > 1 ? first + (last - first) * (i - 1) / (n - 1) : r.uniform(first, last));
  return a;
}

int main(int, char** a) {
  oracle::Out out;
  out.begin("geom_grid");
  for (int i = 0; i < std::atoi(a[1]); ++i) {
    for (int k = 0; k < 14; ++k) {
      const Made<Geom_Curve> c = maybe_offset(k % 7, k > 6);
      std::vector<double> t, v;
      const NCollection_Array1<double> ps = parameters(c.g->FirstParameter(), c.g->LastParameter(), t);
      const GeomGridEval_Curve eval(c.g);
      for (const gp_Pnt& p : eval.EvaluateGrid(ps)) v.insert(v.end(), {p.X(), p.Y(), p.Z()});
      out.case_("{\"c\":" + c.json + ",\"t\":" + arr(t) + ",\"r\":" + arr(v) + "}");
    }
    for (int k = 0; k < 12; ++k) {
      Made<Geom_Surface> s = surface(k % 4);
      try {
        if (k > 3) {
          const double d = r.uniform(-1, 1) * 0.3;
          s.g = new Geom_OffsetSurface(s.g, d);
          s.json = "{\"k\":\"offsets\",\"s\":" + s.json + ",\"p\":" + arr({d}) + "}";
        }
        double u0, u1, v0, v1;
        s.g->Bounds(u0, u1, v0, v1);
        std::vector<double> tu, tv, v;
        const NCollection_Array1<double> us = parameters(u0, u1, tu), vs = parameters(v0, v1, tv);
        const GeomGridEval_Surface eval(s.g);
        const NCollection_Array2<gp_Pnt> g = eval.EvaluateGrid(us, vs);
        for (int x = g.LowerRow(); x <= g.UpperRow(); ++x)
          for (int y = g.LowerCol(); y <= g.UpperCol(); ++y) v.insert(v.end(), {g(x, y).X(), g(x, y).Y(), g(x, y).Z()});
        out.case_("{\"s\":" + s.json + ",\"t\":" + arr(tu) + ",\"tv\":" + arr(tv) + ",\"r\":" + arr(v) + "}");
      } catch (const Standard_Failure&) {
      }
    }
  }
  out.end();
}
