// GeomFill_ConstrainedFilling: surfaces between three or four borders, some with a tangent plane from a neighbour.
#include "oracle.hxx"

#include <Adaptor3d_CurveOnSurface.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <GeomAdaptor_Surface.hxx>
#include <GeomFill_BoundWithSurf.hxx>
#include <GeomFill_ConstrainedFilling.hxx>
#include <GeomFill_SimpleBound.hxx>
#include <Geom2dAdaptor_Curve.hxx>
#include <Geom2d_Line.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_BezierSurface.hxx>
#include <NCollection_Array2.hxx>
#include <Standard_Failure.hxx>
#include <gp_Pln.hxx>

using std::string;
using std::vector;

static oracle::Out out;

struct Border {
  gp_Pnt c[4];     // a cubic
  gp_Pnt s[4][4];  // the neighbour: its first row is the cubic
  bool touch = false;
};

static string pts(const gp_Pnt* p, int n) {
  vector<double> v;
  for (int i = 0; i < n; ++i) v.insert(v.end(), {p[i].X(), p[i].Y(), p[i].Z()});
  return oracle::arr(v);
}

static occ::handle<GeomFill_Boundary> make(const Border& b, double t3, double ta) {
  if (!b.touch) {
    NCollection_Array1<gp_Pnt> p(1, 4);
    for (int i = 0; i < 4; ++i) p(i + 1) = b.c[i];
    return new GeomFill_SimpleBound(new GeomAdaptor_Curve(new Geom_BezierCurve(p)), t3, ta);
  }
  NCollection_Array2<gp_Pnt> p(1, 4, 1, 4);
  for (int i = 0; i < 4; ++i)
    for (int j = 0; j < 4; ++j) p(i + 1, j + 1) = b.s[i][j];
  occ::handle<Geom2d_Curve> line = new Geom2d_Line(gp_Pnt2d(0, 0), gp_Dir2d(1, 0));
  return new GeomFill_BoundWithSurf(Adaptor3d_CurveOnSurface(new Geom2dAdaptor_Curve(line, 0, 1), new GeomAdaptor_Surface(new Geom_BezierSurface(p))), t3, ta);
}

static void run(const string& name, const vector<Border>& b, int deg, int seg, bool nocheck, const vector<double>& dom, double t3 = 1e-4, double ta = 1e-2) {
  string j = "{\"name\":" + oracle::str(name) + ",\"deg\":" + std::to_string(deg) + ",\"seg\":" + std::to_string(seg) + ",\"nocheck\":" + (nocheck ? "true" : "false");
  j += ",\"tol\":" + oracle::arr({t3, ta}) + ",\"dom\":" + oracle::arr(dom) + ",\"borders\":[";
  for (size_t i = 0; i < b.size(); ++i) {
    j += string(i ? "," : "") + "{\"c\":" + pts(b[i].c, 4) + ",\"s\":" + (b[i].touch ? pts(&b[i].s[0][0], 16) : string("null")) + "}";
  }
  j += "]";
  try {
    vector<occ::handle<GeomFill_Boundary>> g;
    for (const Border& x : b) g.push_back(make(x, t3, ta));
    GeomFill_ConstrainedFilling f(deg, seg);
    if (g.size() == 3) f.Init(g[0], g[1], g[2], nocheck);
    else f.Init(g[0], g[1], g[2], g[3], nocheck);
    if (!dom.empty()) {
      for (size_t i = 0; i < g.size(); ++i)
        if (b[i].touch) f.SetDomain(dom[i], occ::down_cast<GeomFill_BoundWithSurf>(g[i]));
      f.ReBuild();
    }
    const auto s = f.Surface();
    vector<double> p, u, v;
    for (int i = 1; i <= s->NbUPoles(); ++i)
      for (int k = 1; k <= s->NbVPoles(); ++k) p.insert(p.end(), {s->Pole(i, k).X(), s->Pole(i, k).Y(), s->Pole(i, k).Z()});
    for (int i = 1; i <= s->NbUKnots(); ++i) u.insert(u.end(), {s->UKnot(i), double(s->UMultiplicity(i))});
    for (int i = 1; i <= s->NbVKnots(); ++i) v.insert(v.end(), {s->VKnot(i), double(s->VMultiplicity(i))});
    j += ",\"degree\":" + oracle::arr({double(s->UDegree()), double(s->VDegree())}) + ",\"u\":" + oracle::arr(u) + ",\"v\":" + oracle::arr(v) + ",\"poles\":" + oracle::arr(p);
    out.case_(j + "}");
  } catch (const Standard_Failure& e) {
    out.case_(j + ",\"error\":" + oracle::str(e.what()) + "}");
  }
}

int main() {
  out.begin("geomfill_coons");
  oracle::Rng r(20261225);
  for (int k = 0; k < 160; ++k) {
    const int n = k % 4 == 3 ? 3 : 4;
    const int kind = (k / 4) % 5;  // 0: only curves, 1: flat neighbours, 2: a cylinder around, 3: free neighbours, 4: some of them free
    vector<gp_Pnt> corner;
    for (int i = 0; i < n; ++i) {
      const double a = 2 * M_PI * i / n + r.uniform(-0.2, 0.2), d = r.uniform(4, 7);
      corner.emplace_back(d * std::cos(a), d * std::sin(a), kind == 1 ? 0 : r.uniform(-1, 1));
    }
    auto lift = [&](gp_Pnt p) { return kind == 2 ? gp_Pnt(p.X(), p.Y(), 0.02 * p.X() * p.X()) : p; };
    vector<Border> b(n);
    for (int i = 0; i < n; ++i) {
      const gp_Pnt p = corner[i], q = corner[(i + 1) % n];
      const gp_Vec along(p, q), outward(gp_Pnt(0, 0, 0), gp_Pnt((p.X() + q.X()) / 2, (p.Y() + q.Y()) / 2, 0));
      for (int j = 0; j < 4; ++j) {
        gp_Pnt x = p.Translated(along * (j / 3.0));
        if (j == 1 || j == 2) x.Translate(gp_Vec(r.uniform(-0.6, 0.6), r.uniform(-0.6, 0.6), kind == 1 ? 0 : r.uniform(-0.6, 0.6)));
        for (int m = 0; m < 4; ++m) {
          gp_Pnt y = x.Translated(outward * (0.4 * m));
          if (m && kind >= 3) y.Translate(gp_Vec(r.uniform(-0.3, 0.3), r.uniform(-0.3, 0.3), r.uniform(-0.8, 0.8)));
          b[i].s[j][m] = m || j == 0 || j == 3 ? lift(y) : lift(x);
        }
        b[i].c[j] = b[i].s[j][0];
      }
      b[i].touch = kind != 0 && (kind != 4 || r.uniform(0, 1) < 0.5);
      if (r.uniform(0, 1) < 0.4) {  // runs the other way
        std::swap(b[i].c[0], b[i].c[3]);
        std::swap(b[i].c[1], b[i].c[2]);
        for (int m = 0; m < 4; ++m) { std::swap(b[i].s[0][m], b[i].s[3][m]); std::swap(b[i].s[1][m], b[i].s[2][m]); }
      }
    }
    for (int i = n - 1; i > 0; --i) std::swap(b[i], b[r.next() % (i + 1)]);
    vector<double> dom;
    if (k % 7 == 5)
      for (int i = 0; i < n; ++i) dom.push_back(r.uniform(0.2, 1.0));
    run("random-" + std::to_string(k), b, 8 + k % 3 * 3, 10 + k % 2 * 20, k % 5 == 4, dom);
  }
  out.end();
}
