// ProjLib_ProjectedCurve and ProjLib_CompProjectedCurve of curves that lie on surfaces cut out of periodic ones, or whole:
// inside, on the border, a little beyond it, ending at it, along a seam, weaving about it and over it. The curve in space
// comes from a known 2D curve, so the right answer needs no kernel.
// Inputs: "in" an edge with its 3D and 2D curve and its face, "b" the bounds of the surface, "tol", "dist" the distance of
// the 3D curve from the 2D one. Answers: "pj" of ProjectedCurve the range and 41 places, "n1", "n2" the parts of
// CompProjectedCurve without and with a largest distance and "b1", "b2" their ranges. A missing one: OCCT throws ("x..")
// or dies or does not end within 20 s ("d..").
#include "approx2_common.hxx"
#include "projapprox_common.hxx"
#include <Adaptor3d_CurveOnSurface.hxx>
#include <Approx_Curve3d.hxx>
#include <Geom2dAdaptor_Curve.hxx>
#include <Geom2dAPI_PointsToBSpline.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <Geom_Circle.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_OffsetSurface.hxx>
#include <ProjLib_HCompProjectedCurve.hxx>
#include <ProjLib_ProjectedCurve.hxx>

typedef std::vector<double> V;

static V guarded(ax2::Obj &o, const char *name, const std::function<V()> &f) {
  V r;
  int fd[2];
  if (pipe(fd) != 0) return r;
  std::fflush(stdout);
  pid_t pid = fork();
  if (pid == 0) {
    close(fd[0]);
    alarm(20);
    V out;
    int st = 0;
    try { out = f(); } catch (const Standard_Failure &) { st = 7; }
    if (!st) { FILE *g = fdopen(fd[1], "w"); std::fwrite(out.data(), sizeof(double), out.size(), g); std::fflush(g); }
    _exit(st);
  }
  close(fd[1]);
  double buf[512];
  for (ssize_t k; (k = read(fd[0], buf, sizeof buf)) > 0;) r.insert(r.end(), buf, buf + k / sizeof(double));
  close(fd[0]);
  int status = 0;
  waitpid(pid, &status, 0);
  if (WIFEXITED(status) && WEXITSTATUS(status) == 0) o.a(name, r);
  else o.i((std::string(WIFEXITED(status) ? "x" : "d") + name).c_str(), 1);
  return r;
}

int main(int argc, char **argv) {
  int n = argc > 1 ? std::atoi(argv[1]) : 400;
  std::printf("{\"cases\":[\n");
  bool first = true;
  const double P = 2 * M_PI;
  for (int c = argc > 2 ? std::atoi(argv[2]) : 0; c < n; ++c) {
    oracle::Rng r(0x9a0 + 7907 * (uint64_t)c);
    double q = std::pow(10., r.uniform(-1, 2)), tol = std::pow(10., r.uniform(-7, -4));
    occ::handle<Geom_Surface> S;
    double u0 = 0, u1 = P, v0 = 0, v1 = 1;
    bool cutU = r.next() % 2, cutV = false;
    gp_Ax1 z(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1));
    int kind = c % 7;
    if (kind == 0) {
      occ::handle<Geom_BSplineCurve> m = ax2::profile(r, true);
      m->Scale(gp_Pnt(0, 0, 0), q * 0.2);
      S = new Geom_SurfaceOfRevolution(m, z);
      v0 = m->FirstParameter(); v1 = m->LastParameter();
    } else if (kind == 1 || kind == 2) {
      occ::handle<Geom_Curve> m = new Geom_Circle(gp_Ax2(gp_Pnt(3 * q, 0, 0), gp_Dir(0, 1, 0), gp_Dir(r.uniform(-1, 1), 0, 1)), q);
      S = new Geom_SurfaceOfRevolution(m, z);
      v0 = 0; v1 = P; cutV = r.next() % 2;
    } else if (kind == 3) {
      S = new Geom_SurfaceOfLinearExtrusion(new Geom_Ellipse(gp_Ax2(), 2 * q, q), gp_Dir(0.1, 0.2, 1));
      v0 = -q; v1 = q;
    } else if (kind == 4) {
      occ::handle<Geom_BSplineCurve> m = ax2::profile(r, false);
      S = new Geom_SurfaceOfLinearExtrusion(m, gp_Dir(0, 0.1, 1));
      u0 = m->FirstParameter(); u1 = m->LastParameter(); v0 = -5; v1 = 5; cutU = false;
    } else if (kind == 5) {
      S = new Geom_OffsetSurface(new Geom_CylindricalSurface(gp_Ax3(), q), 0.2 * q);
      v0 = -q; v1 = q;
    } else {
      S = new Geom_OffsetSurface(new Geom_ToroidalSurface(gp_Ax3(), 3 * q, q), -0.2 * q);
      v0 = 0; v1 = P; cutV = r.next() % 2;
    }
    if (cutU) { u0 = r.uniform(-1, 6); u1 = u0 + r.uniform(0.2, 6.2); }
    if (cutV) { v0 = r.uniform(-1, 6); v1 = v0 + r.uniform(0.2, 6.2); }
    // The 2D curve, by its coordinates from 0 to 1 across the box.
    double a = r.uniform(0.05, 0.95), b = r.uniform(0.05, 0.95), d = r.uniform(0.05, 0.95), e = r.uniform(0.05, 0.95);
    double beyond = std::pow(10., r.uniform(-10, -5)) * (r.next() % 2 ? 1 : -1) / q;
    int way = (int)(r.next() % 9);
    bool alongV = r.next() % 2;
    std::function<gp_XY(double)> f;
    switch (way) {
      case 0: f = [=](double t) { return gp_XY(a + (d - a) * t, b + (e - b) * t); }; break;
      case 1: f = [=](double t) { return gp_XY(0, b + (e - b) * t); }; break;
      case 2: f = [=](double t) { return gp_XY(-beyond, b + (e - b) * t); }; break;
      case 3: f = [=](double t) { return gp_XY(a * t, b + (e - b) * t); }; break;
      case 4: f = [=](double t) { return gp_XY(t, b + (e - b) * t); }; break;
      case 5: f = [=](double t) { return gp_XY(0.4 * (t - a), b + (e - b) * t); }; break;
      case 6: f = [=](double t) { return gp_XY(0.02 * std::sin(12 * t), b + (e - b) * t); }; break;
      case 7: f = [=](double t) { return gp_XY(0.5 + 0.4 * std::cos(P * t), 0.5 + 0.4 * std::sin(P * t)); }; break;
      default: f = [=](double t) { return gp_XY(1 - 0.3 * t * t, 1 - 0.5 * t); };
    }
    bool isPeriodic = alongV ? S->IsVPeriodic() : S->IsUPeriodic(), cut = alongV ? cutV : cutU;
    // Beyond the box there is only surface when it is whole and periodic.
    bool leaves = way == 5 || way == 6;
    int np = 60;
    NCollection_Array1<gp_Pnt2d> p2(1, np);
    double t0 = r.next() % 2 ? 0 : r.uniform(-5, 5), t1 = t0 + r.uniform(0.3, 3) * (r.next() % 3 ? q : 1);
    for (int i = 0; i < np; ++i) {
      gp_XY x = f(i / (np - 1.));
      if (leaves && (!isPeriodic || cut)) x.SetX(std::abs(x.X()));
      if (alongV) x = gp_XY(x.Y(), x.X());
      p2(i + 1) = gp_Pnt2d(u0 + (u1 - u0) * x.X(), v0 + (v1 - v0) * x.Y());
    }
    occ::handle<Geom2d_BSplineCurve> c2;
    double dist = 0;
    occ::handle<Geom_BSplineCurve> c3;
    try {
      NCollection_Array1<double> prm(1, np);
      for (int i = 0; i < np; ++i) prm(i + 1) = t0 + (t1 - t0) * i / (np - 1.);
      c2 = Geom2dAPI_PointsToBSpline(p2, prm, 3, 8, GeomAbs_C2, 1e-9).Curve();
      occ::handle<Geom2dAdaptor_Curve> h2 = new Geom2dAdaptor_Curve(c2);
      occ::handle<GeomAdaptor_Surface> hs = new GeomAdaptor_Surface(S);
      occ::handle<Adaptor3d_CurveOnSurface> on = new Adaptor3d_CurveOnSurface(h2, hs);
      Approx_Curve3d ap(on, 0.1 * tol, GeomAbs_C1, 200, 10);
      if (!ap.HasResult()) continue;
      c3 = ap.Curve();
      for (int i = 0; i <= 200; ++i) { double t = c2->FirstParameter() + (c2->LastParameter() - c2->FirstParameter()) * i / 200; gp_Pnt2d w = c2->Value(t); dist = std::max(dist, S->Value(w.X(), w.Y()).Distance(c3->Value(t))); }
    } catch (const Standard_Failure &) { continue; }
    if (dist > tol) continue;
    BRep_Builder B;
    TopoDS_Face F;
    TopoDS_Edge E;
    B.MakeFace(F, S, 1e-7);
    B.MakeEdge(E, c3, 1e-7);
    B.UpdateEdge(E, c2, F, 1e-7);
    B.Range(E, c2->FirstParameter(), c2->LastParameter());
    TopoDS_Compound cp;
    B.MakeCompound(cp);
    B.Add(cp, E);
    B.Add(cp, F);
    ax2::Obj o;
    std::string text;
    TopoDS_Shape rb = ba::roundTrip(cp, text);
    TopoDS_Iterator it(rb);
    E = TopoDS::Edge(it.Value());
    it.Next();
    S = BRep_Tool::Surface(TopoDS::Face(it.Value()));
    double f0, l0;
    occ::handle<Geom_Curve> C = BRep_Tool::Curve(E, f0, l0);
    o.i("c", c).i("kind", kind).i("way", way).i("alongV", alongV).i("cut", cut).raw("in", ba::jstr(text)).a("b", {u0, u1, v0, v1}).f("tol", tol).f("dist", dist);
    occ::handle<GeomAdaptor_Surface> hs = new GeomAdaptor_Surface(S, u0, u1, v0, v1);
    occ::handle<GeomAdaptor_Curve> hc = new GeomAdaptor_Curve(C, f0, l0);
    guarded(o, "pj", [&] {
      ProjLib_ProjectedCurve p(hs, hc, tol);
      V r;
      if (p.GetType() != GeomAbs_BSplineCurve) return r;
      occ::handle<Geom2d_BSplineCurve> b = p.BSpline();
      double a = b->FirstParameter(), e = b->LastParameter();
      r = {a, e};
      for (int i = 0; i <= 40; ++i) { gp_Pnt2d w = b->Value(a + (e - a) * i / 40.); r.push_back(w.X()); r.push_back(w.Y()); }
      return r;
    });
    auto parts = [&](double most) {
      return [&, most] {
        ProjLib_HCompProjectedCurve p(hs, hc, tol / 10, tol / 10, most);
        V r;
        for (int i = 1; i <= p.NbCurves(); ++i) { double a, b; p.Bounds(i, a, b); r.push_back(a); r.push_back(b); }
        return r;
      };
    };
    guarded(o, "b1", parts(-1));
    guarded(o, "b2", parts(100 * tol));
    std::printf("%s%s", first ? "" : ",\n", o.done().c_str());
    first = false;
  }
  std::printf("\n]}\n");
}
