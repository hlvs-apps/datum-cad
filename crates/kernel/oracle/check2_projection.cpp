// ProjLib_ProjectedCurve of curves that lie on surfaces of revolution, extrusion and offset, on inputs that
// check_projection.cpp does not have: axes anywhere, mirrored and scaled surfaces, meridians that reach the axis, periodic
// B-splines as bases, offsets of revolved, spline, spherical and conical surfaces. The curves start and end on seams with a
// tangent along the seam, run along one and leave it, wind round several times, weave, or lie beside a seam; their
// parameters run fast and slow, far from 0 and over short ranges, and they can lie further from the surface than the
// tolerance says. The curve comes from a known 2D curve, so the right answer needs no kernel.
// The lines are those of check_projection.cpp. With a third argument all curves run along a seam and wobble about it by less
// than the tolerance: to their end (way 10), or until they leave it (way 11).
#include "approx2_common.hxx"
#include "projapprox_common.hxx"
#include <Adaptor3d_CurveOnSurface.hxx>
#include <Approx_Curve3d.hxx>
#include <Geom2dAPI_PointsToBSpline.hxx>
#include <Geom2dAdaptor_Curve.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <GeomAPI_PointsToBSplineSurface.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <GeomConvert.hxx>
#include <Geom_Circle.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_Line.hxx>
#include <Geom_OffsetSurface.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <Geom_TrimmedCurve.hxx>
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

static occ::handle<Geom_BSplineCurve> meridian(oracle::Rng &r, double q, int ends) {
  int np = 5;
  NCollection_Array1<gp_Pnt> p(1, np);
  for (int i = 1; i <= np; ++i) p(i) = gp_Pnt(q * r.uniform(0.6, 1.5), 0, q * 0.6 * (i - 3));
  if (ends & 1) p(1) = gp_Pnt(0, 0, -1.2 * q);
  if (ends & 2) p(np) = gp_Pnt(0, 0, 1.2 * q);
  return GeomAPI_PointsToBSpline(p, 3, 5, GeomAbs_C2, 1e-6 * q).Curve();
}

static occ::handle<Geom_Surface> surface(oracle::Rng &r, int kind, double q, double b[4]) {
  const double P = 2 * M_PI;
  gp_Ax1 z(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1));
  b[0] = 0; b[1] = P;
  occ::handle<Geom_Surface> s;
  switch (kind) {
    case 0: { auto m = meridian(r, q, (int)(r.next() % 4)); s = new Geom_SurfaceOfRevolution(m, z); b[2] = m->FirstParameter(); b[3] = m->LastParameter(); break; }
    case 1: {  // a line beside the axis turned: a hyperboloid
      s = new Geom_SurfaceOfRevolution(new Geom_Line(gp_Pnt(q, 0, 0), gp_Dir(r.uniform(-0.3, 0.3), r.uniform(-1, 1), 1)), z);
      b[2] = -q; b[3] = q * r.uniform(0.2, 2);
      break;
    }
    case 2: {  // a closed outline drawn out
      int n = 6 + (int)(r.next() % 6);
      occ::handle<NCollection_HArray1<gp_Pnt>> p = new NCollection_HArray1<gp_Pnt>(1, n);
      for (int i = 0; i < n; ++i) p->SetValue(i + 1, gp_Pnt(q * r.uniform(0.7, 1.3) * std::cos(P * i / n), q * r.uniform(0.7, 1.3) * std::sin(P * i / n), 0.1 * q * r.uniform(-1, 1)));
      GeomAPI_Interpolate ip(p, true, 1e-9);
      ip.Perform();
      auto c = ip.Curve();
      s = new Geom_SurfaceOfLinearExtrusion(c, gp_Dir(r.uniform(-0.3, 0.3), r.uniform(-0.3, 0.3), 1));
      b[0] = c->FirstParameter(); b[1] = c->LastParameter(); b[2] = -q; b[3] = q;
      break;
    }
    case 3: {
      s = new Geom_SurfaceOfLinearExtrusion(new Geom_Circle(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(r.uniform(-0.3, 0.3), 0, 1)), q), gp_Dir(r.uniform(-0.4, 0.4), 0.1, 1));
      b[2] = -q; b[3] = q;
      break;
    }
    case 4: { auto m = meridian(r, q, 0); s = new Geom_OffsetSurface(new Geom_SurfaceOfRevolution(m, z), q * r.uniform(-0.1, 0.1)); b[2] = m->FirstParameter(); b[3] = m->LastParameter(); break; }
    case 5: {
      NCollection_Array2<gp_Pnt> p(1, 5, 1, 5);
      for (int i = 0; i < 5; ++i) for (int j = 0; j < 5; ++j) p(i + 1, j + 1) = gp_Pnt(q * (i - 2) * 0.6, q * (j - 2) * 0.6, q * 0.2 * r.uniform(-1, 1));
      auto k = GeomAPI_PointsToBSplineSurface(p, 3, 5, GeomAbs_C2, 1e-6 * q).Surface();
      s = new Geom_OffsetSurface(k, q * r.uniform(-0.1, 0.1));
      k->Bounds(b[0], b[1], b[2], b[3]);
      break;
    }
    case 6:
      if (r.next() % 2) { s = new Geom_OffsetSurface(new Geom_SphericalSurface(gp_Ax3(), q), 0.1 * q); b[2] = r.next() % 2 ? -M_PI / 2 : -1; b[3] = r.next() % 2 ? M_PI / 2 : 1; }
      else { s = new Geom_OffsetSurface(new Geom_ConicalSurface(gp_Ax3(), r.uniform(-0.9, 0.9), 2 * q), 0.1 * q); b[2] = -q; b[3] = q; }
      break;
    default: {  // a ring of an ellipse, whole both ways
      s = new Geom_SurfaceOfRevolution(new Geom_Ellipse(gp_Ax2(gp_Pnt(3 * q, 0, 0), gp_Dir(0, 1, 0), gp_Dir(r.uniform(-1, 1), 0, r.uniform(-1, 1))), q, q * r.uniform(0.3, 1)), z);
      b[2] = 0; b[3] = P;
    }
  }
  gp_Trsf t;
  if (r.next() % 3 == 0) { t.SetMirror(gp_Ax2(gp_Pnt(r.uniform(-9, 9), 0, 1), gp_Dir(r.uniform(-1, 1), r.uniform(-1, 1), 1))); s->Transform(t); }
  if (r.next() % 2) s->Transform(ba::rigid(r));
  return s;
}

int main(int argc, char **argv) {
  int n = argc > 1 ? std::atoi(argv[1]) : 400;
  std::printf("{\"cases\":[\n");
  bool first = true;
  const double P = 2 * M_PI;
  for (int c = argc > 2 ? std::atoi(argv[2]) : 0; c < n; ++c) {
    oracle::Rng r((argc > 3 ? 0x5ea3 : 0x2c0de) + 15485863 * (uint64_t)c);
    double q = std::pow(10., r.uniform(-1, 3)), tol = std::pow(10., r.uniform(-7, -3)) * (q > 1 ? 1 : q);
    int kind = c % 8;
    double b[4];
    occ::handle<Geom_Surface> S;
    try { S = surface(r, kind, q, b); } catch (const Standard_Failure &) { continue; }
    bool alongV = kind == 7 ? r.next() % 2 : false;
    bool cut = r.next() % 3 == 0, cutV = kind == 7 && r.next() % 3 == 0;
    if (kind == 5) cut = false;
    if (cut) { double w = b[1] - b[0], a = b[0] + r.uniform(-0.2, 1) * w; b[1] = a + r.uniform(0.1, 0.95) * w; b[0] = a; }
    if (cutV) { double a = r.uniform(-1, 6); b[2] = a; b[3] = a + r.uniform(0.3, 6); }
    bool whole = alongV ? !cutV : !cut && kind != 5;
    double a = r.uniform(0.05, 0.95), e = r.uniform(0.05, 0.95), d = r.uniform(0.1, 0.9), am = r.uniform(0.02, 0.4), ph = r.uniform(0, P);
    double beside = std::pow(10., r.uniform(-9, -2));
    int way = (int)(r.next() % 10), turns = 1 + (int)(r.next() % 4), waves = 1 + (int)(r.next() % 4);
    std::function<gp_XY(double)> f;
    auto up = [](double t) { return t <= 0 ? 0. : t * t * t; };
    switch (way) {
      case 0: f = [=](double t) { return gp_XY(a + (d - a) * t, e + (0.95 - e) * t); }; break;
      case 1: f = [=](double t) { return gp_XY(d * t * t * t, a + (e - a) * t); }; break;           // leaves the seam slowly
      case 2: f = [=](double t) { return gp_XY(d * up(t - 0.4), a + (e - a) * t); }; break;          // along the seam, then off
      case 3: f = [=](double t) { return gp_XY(am * std::sin(P * waves * t + ph), a + (e - a) * t); }; break;  // weaves over it
      case 4: f = [=](double t) { return gp_XY(turns * t, 0.05 + 0.9 * t); }; break;                  // winds round
      case 5: f = [=](double t) { return gp_XY(3 * t * t - 2 * t * t * t, a + (e - a) * t); }; break; // from seam to seam
      case 6: f = [=](double t) { return gp_XY(0.5 + am * std::cos(P * t + ph), 0.5 + am * std::sin(P * t + ph)); }; break;
      case 7: f = [=](double t) { return gp_XY(beside, a + (e - a) * t); }; break;                    // beside the seam
      case 8: f = [=](double t) { return gp_XY(1 - d * t * t, 1 - e * t * t); }; break;               // from the corner
      default: f = [=](double t) { return gp_XY(d * up(0.6 - t), a + (e - a) * t); };                // onto the seam and along it
    }
    if (argc > 3) {
      way = 10 + (int)(r.next() % 2);
      gp_Pnt p;
      gp_Vec du, dv;
      S->D1(b[0], b[2] + 0.5 * (b[3] - b[2]), p, du, dv);
      double speed = alongV ? dv.Magnitude() * (b[3] - b[2]) : du.Magnitude() * (b[1] - b[0]), amp = tol * std::pow(10., r.uniform(-2, -0.1)) / speed;
      bool off = way == 11;
      f = [=](double t) { return gp_XY(amp * std::sin(P * (waves + 0.5) * t + ph) + (off ? d * up(t - 0.4) : 0), a + (e - a) * t); };
    }
    bool leaves = way == 3 || way == 4 || way >= 10;
    int np = way == 4 ? 60 + 60 * turns : 80;
    NCollection_Array1<gp_Pnt2d> p2(1, np);
    NCollection_Array1<double> prm(1, np);
    static const double widths[] = {1e-3, 0.1, 1, 1, 30, 1000}, starts[] = {0, 0, 0, -3, 100, 1e4};
    double wd = widths[r.next() % 6] * r.uniform(0.5, 2), t0 = starts[r.next() % 6] * r.uniform(0.5, 1), pw = r.next() % 3 ? 1 : r.uniform(1, 2.5);
    bool back = r.next() % 2;
    for (int i = 0; i < np; ++i) {
      double t = i / (np - 1.);
      gp_XY x = f(back ? 1 - t : t);
      if (leaves && !whole) x.SetX(std::abs(std::remainder(x.X(), 2.)));
      if (alongV) x = gp_XY(x.Y(), x.X());
      p2(i + 1) = gp_Pnt2d(b[0] + (b[1] - b[0]) * x.X(), b[2] + (b[3] - b[2]) * x.Y());
      prm(i + 1) = t0 + wd * (pw == 1 ? t : 0.5 * t + 0.5 * std::pow(t, pw));
    }
    occ::handle<Geom2d_BSplineCurve> c2;
    double dist = 0;
    occ::handle<Geom_BSplineCurve> c3;
    double loose = r.next() % 4 == 0 ? 30 : 0.1;
    try {
      c2 = Geom2dAPI_PointsToBSpline(p2, prm, 3, 8, GeomAbs_C2, (argc > 3 ? 1e-11 : 1e-9) * (b[1] - b[0])).Curve();
      occ::handle<Geom2dAdaptor_Curve> h2 = new Geom2dAdaptor_Curve(c2);
      occ::handle<GeomAdaptor_Surface> hs = new GeomAdaptor_Surface(S);
      occ::handle<Adaptor3d_CurveOnSurface> on = new Adaptor3d_CurveOnSurface(h2, hs);
      Approx_Curve3d ap(on, loose * tol, GeomAbs_C1, 200, 10);
      if (!ap.HasResult()) continue;
      c3 = ap.Curve();
      for (int i = 0; i <= 200; ++i) { double t = c2->FirstParameter() + (c2->LastParameter() - c2->FirstParameter()) * i / 200; gp_Pnt2d w = c2->Value(t); dist = std::max(dist, S->Value(w.X(), w.Y()).Distance(c3->Value(t))); }
    } catch (const Standard_Failure &) { continue; }
    if (dist > 60 * tol) continue;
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
    o.i("c", c).i("kind", kind).i("way", way).i("alongV", alongV).i("cut", cut).raw("in", ba::jstr(text)).a("b", {b[0], b[1], b[2], b[3]}).f("tol", tol).f("dist", dist).f("size", q);
    occ::handle<GeomAdaptor_Surface> hs = new GeomAdaptor_Surface(S, b[0], b[1], b[2], b[3]);
    occ::handle<GeomAdaptor_Curve> hc = new GeomAdaptor_Curve(C, f0, l0);
    guarded(o, "pj", [&] {
      ProjLib_ProjectedCurve p(hs, hc, tol);
      V z;
      if (p.GetType() != GeomAbs_BSplineCurve) return z;
      occ::handle<Geom2d_BSplineCurve> s = p.BSpline();
      double x = s->FirstParameter(), y = s->LastParameter();
      z = {x, y};
      for (int i = 0; i <= 40; ++i) { gp_Pnt2d w = s->Value(x + (y - x) * i / 40.); z.push_back(w.X()); z.push_back(w.Y()); }
      return z;
    });
    std::printf("%s%s", first ? "" : ",\n", o.done().c_str());
    std::fflush(stdout);
    first = false;
  }
  std::printf("\n]}\n");
}
