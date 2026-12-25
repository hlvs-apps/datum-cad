// The functions of ChFi3d_Builder_0.cxx that work on curves and surfaces: on the edges and faces of all bodies and on
// random faces. `chfi3d_geom small` writes the golden of the repository.
#include "chfi3d_common.hxx"

#include <GeomFill_BoundWithSurf.hxx>
#include <GeomFill_Boundary.hxx>
#include <Geom2d_BezierCurve.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_Circle.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <GeomAdaptor_Surface.hxx>
#include <ChFi3d_SearchSing.hxx>
#include <ElCLib.hxx>
#include <Geom2d_Circle.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>

using namespace cf;
using HS = occ::handle<Adaptor3d_Surface>;
using HC = occ::handle<Adaptor3d_Curve>;
using oracle::Rng;

occ::handle<Geom_Surface> trsfsurf(const occ::handle<Adaptor3d_Surface> &, occ::handle<Adaptor3d_TopolTool> &);

/// Set for the golden of the repository: fewer cases.
static bool SMALL = false;

// The numbers one after the other: the order of the arguments of a call is open in C++.
static gp_Pnt2d rnd2(Rng &r, double a) { double x = r.uniform(-a, a), y = r.uniform(-a, a); return gp_Pnt2d(x, y); }
static gp_XYZ rnd3(Rng &r, double a) { double x = r.uniform(-a, a), y = r.uniform(-a, a), z = r.uniform(-a, a); return gp_XYZ(x, y, z); }

static void bounds(L &o, const Adaptor3d_Surface &s) {
  o.n(s.FirstUParameter()).n(s.LastUParameter()).n(s.FirstVParameter()).n(s.LastVParameter());
}
static void boundary(L &o, const occ::handle<GeomFill_Boundary> &b) {
  double f, l;
  b->Bounds(f, l);
  o.i(b->IsKind(STANDARD_TYPE(GeomFill_BoundWithSurf))).n(b->Tol3d()).n(b->Tolang()).n(f).n(l);
  for (int k = 0; k <= 4; ++k) {
    gp_Pnt p;
    gp_Vec v;
    b->D1(f + (l - f) * k / 4., p, v);
    o.p(p).v(v);
  }
}
static void box(L &o, const Bnd_Box &b) {
  if (b.IsVoid()) { o.i(-1); return; }
  double x[6];
  b.Get(x[0], x[1], x[2], x[3], x[4], x[5]);
  for (double y : x) o.n(y);
}

// ---------------------------------------------------------------------------------------------- numbers alone

static std::string numbers() {
  Rng r(11);
  L l;
  auto rn = [&](double a, double b) { return r.uniform(a, b); };
  auto p2 = [&] { return rnd2(r, 5); };
  auto p3 = [&] { return gp_Pnt(rnd3(r, 5)); };
  auto v3 = [&] { return gp_Vec(rnd3(r, 5)); };
  for (int k = 0; k < (SMALL ? 6 : 40); ++k) {
    double u = rn(-20, 20), f = rn(-5, 5), p = rn(1, 7);
    if (k % 5 == 0) u = f + 2 * p + (k % 10 ? 1e-9 : -1e-9);
    l.t([&](L &o) { o.n(ChFi3d_InPeriod(u, f, f + p, 1e-8)); });
    gp_Pnt2d a = p2(), b = p2(), c = p2(), d = p2();
    l.t([&](L &o) {
      double x[6];
      ChFi3d_Boite(a, b, x[0], x[1], x[2], x[3]);
      for (int i = 0; i < 4; ++i) o.n(x[i]);
      ChFi3d_Boite(a, b, c, d, x[0], x[1], x[2], x[3], x[4], x[5]);
      for (double y : x) o.n(y);
    });
    gp_Vec v = v3(), du = v3(), dv = v3();
    l.t([&](L &o) { double x, y; ChFi3d_Coefficient(v, du, dv, x, y); o.n(x).n(y); });
    l.t([&](L &o) {
      int s[3];
      double m[3][3];
      for (int i = 0; i < 3; ++i) { s[i] = r.next() % 2 ? 1 : -1; for (int j = 0; j < 3; ++j) m[i][j] = rn(0, 1); }
      o.i(ChFi3d_SearchPivot(s, m, 0.05));
    });
    gp_Pnt pa = p3(), pb = p3();
    l.t([&](L &o) {
      gp_Vec va = v, vb = du;
      curve(o, ChFi3d_Spine(pa, va, pb, vb, 0.7));
      o.v(va).v(vb);
    });
    l.t([&](L &o) {
      double f = -7, l = -8;
      curve(o, ChFi3d_CircularSpine(f, l, pa, v, pb, du, 1.5));
      o.n(f).n(l);
    });
    l.t([&](L &o) {
      // A quarter of a circle, where the planes meet in its axis.
      gp_Ax2 ax(pa, gp_Dir(v), gp_Dir(v ^ du));
      gp_Circ c(ax, 2.5);
      double a0 = rn(0, 1), a1 = a0 + rn(0.2, 3);
      gp_Pnt q0, q1;
      gp_Vec t0, t1;
      ElCLib::D1(a0, c, q0, t0);
      ElCLib::D1(a1, c, q1, t1);
      double f = -7, l = -8;
      curve(o, ChFi3d_CircularSpine(f, l, q0, t0, q1, k % 2 ? t1 : t1.Reversed(), 2.5));
      o.n(f).n(l);
    });
    for (int j = 0; j < 6; ++j) {
      double from = rn(-3, 3), len = rn(0.5, 4);
      gp_Pnt2d q = b;
      if (j == 1) q = gp_Pnt2d(a.X(), a.Y() + len);
      if (j == 2) q = gp_Pnt2d(a.X(), a.Y() - len);
      if (j == 3) q = gp_Pnt2d(a.X() + len, a.Y());
      if (j == 4) q = gp_Pnt2d(a.X() - len, a.Y());
      if (j == 5) q = gp_Pnt2d(a.X() - len * 1.1, a.Y());
      l.t([&](L &o) { Curve2 c; ChFi3d_ComputePCurv(a, q, c, from, from + len, k % 2); curve(o, c); });
    }
    // Lines that cross more than once: circles and waves.
    for (int j = 0; j < 8; ++j) {
      auto trace = [&](int kind) {
        if (kind == 0) { gp_Pnt2d q = p2(); return Curve2(new Geom2d_Circle(gp_Ax2d(gp_Pnt2d(q.XY() * .2), gp::DX2d()), rn(1, 3))); }
        double x0 = rn(-1, 1), y0 = rn(-1, 1), h = rn(1, 3);
        NCollection_Array1<gp_Pnt2d> p(1, 7);
        for (int i = 1; i <= 7; ++i) p(i) = gp_Pnt2d(x0 + (i - 4) * 1.3, y0 + (i % 2 ? h : -h));
        if (kind == 2) for (int i = 1; i <= 7; ++i) p(i) = gp_Pnt2d(p(i).Y(), p(i).X());
        NCollection_Array1<double> kn(1, 5);
        NCollection_Array1<int> mu(1, 5);
        for (int i = 1; i <= 5; ++i) { kn(i) = i - 1; mu(i) = 1; }
        mu(1) = mu(5) = 4;
        return Curve2(new Geom2d_BSplineCurve(p, kn, mu, 3));
      };
      Curve2 t1 = trace(j % 3), t2 = trace(j / 3);
      occ::handle<ChFiDS_SurfData> d1 = new ChFiDS_SurfData(), d2 = new ChFiDS_SurfData();
      auto set = [&](const occ::handle<ChFiDS_SurfData> &d, const Curve2 &c) {
        d->ChangeInterferenceOnS1().SetInterference(1, TopAbs_FORWARD, c, c);
        d->ChangeInterferenceOnS1().SetFirstParameter(c->FirstParameter());
        d->ChangeInterferenceOnS1().SetLastParameter(c->LastParameter());
      };
      set(d1, t1);
      set(d2, t2);
      for (int m = 0; m < 8; ++m) {
        double r1 = rn(0, 4), r2 = rn(0, 4);
        gp_Pnt2d at = p2();
        l.t([&](L &o) {
          double x = -7, y = -8;
          bool ok = ChFi3d_IntTraces(d1, r1, x, 1, m & 1 ? 1 : -1, d2, r2, y, 1, m & 2 ? 1 : -1, at, m & 4, false);
          o.i(ok).n(x).n(y);
        });
      }
    }
    l.t([&](L &o) {
      gp_Dir2d d1(c.X(), c.Y()), d2(d.X(), d.Y());
      curve(o, ChFi3d_BuildPCurve(a, d1, b, d2, k % 2));
      o.n(d1.X()).n(d1.Y()).n(d2.X()).n(d2.Y());
    });
  }
  return l.str();
}

// ---------------------------------------------------------------------------------------------- one face

/// The surface of a face with a location (kind 0), the same with its bounds (1), the surface alone (2), cut at the
/// bounds (3).
static HS adaptor(const TopoDS_Face &F, int kind) {
  if (kind < 2) return new BRepAdaptor_Surface(F, kind == 1);
  if (kind == 3) {
    BRepAdaptor_Surface b(F);
    double u1 = std::max(b.FirstUParameter(), -40.), u2 = std::min(b.LastUParameter(), 40.);
    double v1 = std::max(b.FirstVParameter(), -40.), v2 = std::min(b.LastVParameter(), 40.);
    return new GeomAdaptor_Surface(new Geom_RectangularTrimmedSurface(BRep_Tool::Surface(F), u1, u2, v1, v2));
  }
  return new GeomAdaptor_Surface(BRep_Tool::Surface(F));
}

static void face(L &l, const TopoDS_Face &F, Rng &r) {
  BRepAdaptor_Surface BS(F);
  double u1 = std::max(BS.FirstUParameter(), -50.), u2 = std::min(BS.LastUParameter(), 50.);
  double v1 = std::max(BS.FirstVParameter(), -50.), v2 = std::min(BS.LastVParameter(), 50.);
  auto uv = [&] { double a = r.uniform(0.05, 0.95), b = r.uniform(0.05, 0.95); return gp_Pnt2d(u1 + (u2 - u1) * a, v1 + (v2 - v1) * b); };
  Surf S = BRep_Tool::Surface(F);
  std::vector<TopoDS_Edge> es;
  for (TopExp_Explorer x(F, TopAbs_EDGE); x.More(); x.Next())
    if (!BRep_Tool::Degenerated(TopoDS::Edge(x.Current()))) es.push_back(TopoDS::Edge(x.Current()));

  for (int kind = 0; kind < 4; ++kind) {
    HS s = adaptor(F, kind);
    l.t([&](L &o) { o.n(ChFi3d_ConvTol2dToTol3d(s, 1e-5)); });
    l.t([&](L &o) {
      occ::handle<Adaptor3d_TopolTool> d;
      Surf t = trsfsurf(s, d);
      double b[4];
      t->Bounds(b[0], b[1], b[2], b[3]);
      gp_Pnt2d q = uv();
      o.n(b[0]).n(b[1]).n(b[2]).n(b[3]).p(t->Value(q.X(), q.Y()));
    });
  }
  for (int k = 0; k < 4; ++k) {
    gp_Pnt2d a = uv(), b = uv();
    double x[4];
    ChFi3d_Boite(a, b, x[0], x[1], x[2], x[3]);
    l.t([&](L &o) { BRepAdaptor_Surface s(F, k / 2); ChFi3d_BoundFac(s, x[0], x[1], x[2], x[3], k % 2); bounds(o, s); o.p(s.Value(a.X(), a.Y())); });
    l.t([&](L &o) { GeomAdaptor_Surface s(S); ChFi3d_BoundSrf(s, x[0], x[1], x[2], x[3], k % 2); bounds(o, s); });
    l.t([&](L &o) { occ::handle<GeomAdaptor_Surface> s = occ::down_cast<GeomAdaptor_Surface>(adaptor(F, 3)); ChFi3d_BoundSrf(*s, x[0], x[1], x[2], x[3], k % 2); bounds(o, *s); });
  }
  for (int k = 0; k < 3; ++k) {
    gp_Pnt2d a = uv(), b = uv();
    l.t([&](L &o) {
      gp_Pnt p = S->Value(a.X(), a.Y());
      if (k == 1) p.Translate(gp_Vec(0.01, -0.02, 0.03));
      double u, v;
      ChFi3d_Parameters(S, p, u, v);
      o.n(u).n(v);
    });
    HS s = adaptor(F, k);
    gp_Vec2d wa(rnd2(r, 1).XY()), wb(rnd2(r, 1).XY());
    gp_Vec va(rnd3(r, 1)), vb(rnd3(r, 1));
    l.t([&](L &o) { curve(o, ChFi3d_BuildPCurve(s, a, wa, b, wb, k % 2)); });
    l.t([&](L &o) { curve(o, ChFi3d_BuildPCurve(s, a, va, b, vb, k % 2)); });
    int s1 = k ? 1 : -1, s2 = k == 1 ? 1 : -1;
    l.t([&](L &o) { Curve2 c; boundary(o, ChFi3d_mkbound(s, c, s1, a, wa, s2, b, wb, 1e-4, 1e-3)); curve(o, c); });
    l.t([&](L &o) { Curve2 c; gp_Vec x = va, y = vb; boundary(o, ChFi3d_mkbound(s, c, s1, a, x, s2, b, y, 1e-4, 1e-3)); curve(o, c); o.v(x).v(y); });
    l.t([&](L &o) { boundary(o, ChFi3d_mkbound(S, a, b, 1e-4, 1e-3, k % 2)); });
    l.t([&](L &o) { boundary(o, ChFi3d_mkbound(s, a, b, 1e-4, 1e-3, k % 2)); });
    l.t([&](L &o) { Curve2 c; boundary(o, ChFi3d_mkbound(s, c, a, b, 1e-4, 1e-3, k % 2)); curve(o, c); });
    // A line through the surface, a circle that may cross it more than once.
    gp_Pnt p = s->Value(a.X(), a.Y());
    gp_Vec n = va;
    if (n.Magnitude() < 0.1) n = gp_Vec(0, 0, 1);
    HC line = new GeomAdaptor_Curve(new Geom_Line(p.Translated(n * -3.), gp_Dir(n)), -40, 60);
    HC circ = new GeomAdaptor_Curve(new Geom_Circle(gp_Ax2(p.Translated(n), gp_Dir(n ^ vb)), n.Magnitude()));
    for (auto &c : {line, circ}) {
      for (double w : {-2.e100, 2.e100, 1.0})
        l.t([&](L &o) { gp_Pnt2d q(-1, -2); double x = w; bool ok = ChFi3d_IntCS(s, c, q, x); o.i(ok).q(q).n(x); });
      if (BS.GetType() == GeomAbs_Plane)
        for (bool sens : {true, false})
          l.t([&](L &o) { double x = -77; bool ok = ChFi3d_InterPlaneEdge(s, c, x, sens, 1e-4); o.i(ok).n(x); });
    }
  }
  // Points of the border.
  int ne = std::min<int>(int(es.size()), SMALL ? 1 : 4);
  for (int i = 0; i < ne; ++i) {
    const TopoDS_Edge &E = es[i], &E2 = es[(i + 1) % es.size()];
    double f, t, f2, t2;
    Curve2 pc = BRep_Tool::CurveOnSurface(E, F, f, t), pd = BRep_Tool::CurveOnSurface(E2, F, f2, t2);
    if (E2.IsSame(E)) pd = pc;  // OCCT may make a new curve for each question.
    Curve3 c3 = BRep_Tool::Curve(E, f, t);
    if (pc.IsNull() || pd.IsNull() || c3.IsNull()) continue;
    HC hc = new GeomAdaptor_Curve(c3, f, t);
    for (int kind = 0; kind < 3; ++kind) {
      HS s = adaptor(F, kind);
      l.t([&](L &o) { Curve2 c; double tol = -1; ChFi3d_ProjectPCurv(hc, s, c, 1e-4, tol); curve(o, c); o.n(tol); });
      l.t([&](L &o) { Curve2 c = pc; double tol = -1; bool ok = ChFi3d_CheckSameParameter(hc, c, s, 1e-4, tol); o.i(ok).n(tol); });
      l.t([&](L &o) {
        Curve2 c;
        double tol = -1;
        ChFi3d_ComputePCurv(hc, pc->Value(f), pc->Value(t), c, s, f, t, 1e-4, tol, false);
        curve(o, c);
        o.n(tol);
      });
      l.t([&](L &o) {
        Curve2 c;
        double tol = -1;
        ChFi3d_ComputePCurv(hc, pc->Value(t), pc->Value(f), c, s, f, t, 1e-4, tol, true);
        o.i(ChFi3d_SameParameter(hc, c, s, 1e-6, tol));
        curve(o, c);
        o.n(tol);
      });
    }
    l.t([&](L &o) {
      Curve2 c;
      double tol = -1;
      ChFi3d_ComputePCurv(c3, pc->Value(f), pc->Value(t), c, S, f, t, 1e-4, tol, false);
      o.i(ChFi3d_SameParameter(c3, c, S, f, t, 1e-7, tol));
      curve(o, c);
      o.n(tol);
    });
    l.t([&](L &o) {
      Curve2 c = new Geom2d_TrimmedCurve(pc, f + (t - f) * .2, f + (t - f) * .7);
      ChFi3d_ReparamPcurv(1.0, 2.5, c);
      curve(o, c);
      c = pc;
      ChFi3d_ReparamPcurv(1.0, 2.5, c);
      curve(o, c);
    });
    l.t([&](L &o) {
      occ::handle<Geom_TrimmedCurve> c;
      ChFi3d_TrimCurve(c3, c3->Value(f + (t - f) * .2), c3->Value(f + (t - f) * .7), c);
      curve(o, c);
    });
    l.t([&](L &o) {
      Bnd_Box a, b;
      ChFi3d_EnlargeBox(c3, f, t, a, b);
      box(o, a);
      ChFi3d_EnlargeBox(adaptor(F, 0), pc, f, t, a, b);
      box(o, a);
      box(o, b);
      List lf;
      lf.Append(F);
      ChFi3d_EnlargeBox(E, lf, (f + t) / 2, a);
      box(o, a);
    });
    l.t([&](L &o) {
      double g, h;
      ChFi3d_SearchSing s(c3, BRep_Tool::Curve(E2, g, h));
      for (int k = 0; k < 3; ++k) {
        double x = std::min(t, h) * .3 * (k + 1), v = 0, d = 0;
        s.Value(x, v);
        s.Derivative(x, d);
        o.n(v).n(d);
        s.Values(x, v, d);
        o.n(v).n(d);
      }
    });
    // The edge across a fillet, from this edge to the next.
    bool spline = BS.GetType() == GeomAbs_BSplineSurface || BS.GetType() == GeomAbs_BezierSurface;
    for (int k = 0; k < 7; ++k) {
      if (k == 6 && spline) continue;  // OCCT reads through a null handle.
      double ta = f + (t - f) * .25, tb = f2 + (t2 - f2) * .6;
      gp_Pnt2d a = pc->Value(ta), b = pd->Value(tb);
      if (k == 4) b.SetX(a.X());
      if (k == 5) b.SetY(a.Y());
      ChFiDS_CommonPoint P1, P2;
      P1.SetPoint(S->Value(a.X(), a.Y()));
      P2.SetPoint(S->Value(b.X(), b.Y()));
      if (k != 3) P1.SetArc(1e-4, E, ta, TopAbs_FORWARD);
      P2.SetArc(1e-4, E2, tb, TopAbs_REVERSED);
      if (k == 2) P2.SetVertex(TopExp::FirstVertex(E2));
      l.t([&](L &o) {
        Curve3 c = k == 6 ? c3 : Curve3();
        Curve2 p;
        double x = f, y = t, tol = -1;
        ChFi3d_ComputeArete(P1, a, P2, b, S, c, p, x, y, 1e-4, 1e-5, tol, k == 6 ? 2 : 0);
        curve(o, c);
        curve(o, p);
        o.n(x).n(y).n(tol);
        if (k == 4 || k == 5) {
          ChFi3d_ComputeArete(P1, a, P2, b, S, c, p, x, y, 1e-4, 1e-5, tol, 1);
          curve(o, p);
          o.n(tol);
          ChFi3d_ComputeArete(P1, a, P2, b, S, c, p, x, y, 1e-4, 1e-5, tol, 2);
          curve(o, p);
          o.n(tol);
        }
      });
    }
    // Where the lines of two fillets cross: the border of the face as the lines.
    for (int k = 0; k < 6; ++k) {
      occ::handle<ChFiDS_SurfData> d1 = new ChFiDS_SurfData(), d2 = new ChFiDS_SurfData();
      Curve2 q = k == 5 ? pc : pd;
      int j1 = 1 + k % 2, j2 = 1 + k / 2 % 2;
      d1->ChangeInterference(j1).SetInterference(1, TopAbs_FORWARD, pc, pc);
      d1->ChangeInterference(j1).SetFirstParameter(f);
      d1->ChangeInterference(j1).SetLastParameter(t);
      d2->ChangeInterference(j2).SetInterference(1, TopAbs_FORWARD, q, q);
      d2->ChangeInterference(j2).SetFirstParameter(k == 5 ? f : f2);
      d2->ChangeInterference(j2).SetLastParameter(k == 5 ? t : t2);
      int s1 = k & 1 ? -1 : 1, s2 = k & 2 ? -1 : 1;
      l.t([&](L &o) {
        double x = -7, y = -8;
        bool ok = ChFi3d_IntTraces(d1, s1 > 0 ? f : t, x, j1, s1, d2, s2 > 0 ? f2 : t2, y, j2, s2, pc->Value(t), k >= 3, k != 4);
        o.i(ok).n(x).n(y);
      });
      l.t([&](L &o) {
        occ::handle<GeomAdaptor_Surface> gs = new GeomAdaptor_Surface(S);
        double x = f + (t - f) * (.2 + .1 * k), y = f2 + (t2 - f2) * (.9 - .1 * k);
        gp_Pnt p;
        ChFi3d_ComputesIntPC(d1->Interference(j1), d2->Interference(j2), gs, gs, x, y, p);
        o.n(x).n(y).p(p);
      });
    }
  }
}

// ---------------------------------------------------------------------------------------------- two faces at an edge

static void pair(L &l, const TopoDS_Edge &E, const TopoDS_Face &F1, const TopoDS_Face &F2) {
  double f, t;
  Curve2 p1 = BRep_Tool::CurveOnSurface(E, F1, f, t), p2 = BRep_Tool::CurveOnSurface(E, F2, f, t);
  Curve3 c3 = BRep_Tool::Curve(E, f, t);
  if (p1.IsNull() || p2.IsNull() || c3.IsNull()) return;
  l.t([&](L &o) { o.n(ChFi3d_EvalTolReached(adaptor(F1, 0), p1, adaptor(F2, 0), p2, new Geom_TrimmedCurve(c3, f, t))); });
  for (int k = 0; k < 8; ++k) {
    double x = f + (t - f) * (k >= 2 ? .1 : 0.), y = t - (t - f) * (k >= 2 ? .3 : 0.);
    if (k == 5 || k == 7) std::swap(x, y);
    gp_Pnt2d a1 = p1->Value(x), b1 = p1->Value(y), a2 = p2->Value(x), b2 = p2->Value(y);
    NCollection_Array1<double> D(1, 4), G(1, 4);
    D(1) = a1.X(); D(2) = a1.Y(); D(3) = a2.X(); D(4) = a2.Y();
    G(1) = b1.X(); G(2) = b1.Y(); G(3) = b2.X(); G(4) = b2.Y();
    l.t([&](L &o) {
      occ::handle<BRepAdaptor_Surface> s1 = new BRepAdaptor_Surface(F1, false), s2 = new BRepAdaptor_Surface(F2, false);
      if (k != 1 && k < 6) {
        double q[4];
        ChFi3d_Boite(a1, b1, q[0], q[1], q[2], q[3]);
        ChFi3d_BoundFac(*s1, q[0], q[1], q[2], q[3]);
        ChFi3d_Boite(a2, b2, q[0], q[1], q[2], q[3]);
        ChFi3d_BoundFac(*s2, q[0], q[1], q[2], q[3]);
      }
      Curve3 c;
      Curve2 c1, c2;
      double tol = -1;
      bool ok = ChFi3d_ComputeCurves(s1, s2, D, G, c, c1, c2, k == 4 ? 1e-6 : 1e-4, 1e-5, tol, k < 3);
      o.i(ok);
      if (!ok) return;
      o.n(tol);
      curve(o, c);
      curve(o, c1);
      curve(o, c2);
    });
  }
}

/// Random faces, and faces with a location.
static TopoDS_Shape randomFaces(int n) {
  Rng r(23);
  BRep_Builder B;
  TopoDS_Compound c;
  B.MakeCompound(c);
  for (int i = 0; i < n; ++i) {
    try {
      TopoDS_Shape f = ba::face(r, i % 8);
      if (f.IsNull()) continue;
      if (r.next() % 3 == 0) f.Move(TopLoc_Location(ba::rigid(r)));
      B.Add(c, f);
    } catch (const Standard_Failure &) {
    }
  }
  return c;
}

int main(int argc, char **argv) {
  bool small = SMALL = argc > 1 && std::string(argv[1]) == "small";
  std::vector<Body> bs = allBodies(small);
  Body w;
  w.name = "random_faces";
  w.s = roundTrip(randomFaces(small ? 6 : 80), w.text);
  bs.push_back(w);
  oracle::Out out;
  out.begin("chfi3d_geom");
  out.case_("{\"name\":\"numbers\",\"r\":" + numbers() + "}");
  for (auto &b : bs) {
    Rng r(5);
    IMap fs, es;
    TopExp::MapShapes(b.s, TopAbs_FACE, fs);
    TopExp::MapShapes(b.s, TopAbs_EDGE, es);
    ChFiDS_Map EF;
    EF.Fill(b.s, TopAbs_EDGE, TopAbs_FACE);
    L faces, pairs;
    for (int i = 1; i <= fs.Extent(); ++i) {
      if (small && i > (b.name == "random_faces" ? 6 : 0)) break;
      L l;
      face(l, TopoDS::Face(fs(i)), r);
      faces.raw(l.str());
    }
    for (int i = 1; i <= es.Extent(); ++i) {
      TopoDS_Edge E = TopoDS::Edge(es(i));
      if (BRep_Tool::Degenerated(E)) continue;
      TopoDS_Face F1, F2;
      ChFi3d_conexfaces(E, F1, F2, EF);
      if (F2.IsNull() || F2.IsSame(F1)) continue;
      if (small && (i > 1 || b.name[0] == 'b')) break;
      L l;
      l.i(i);
      pair(l, E, F1, F2);
      pairs.raw(l.str());
    }
    out.case_("{\"name\":\"" + b.name + "\",\"brep\":" + jstr(b.text) + ",\"faces\":" + faces.str() + ",\"pairs\":" + pairs.str() + "}");
  }
  out.end();
}
