// Shared by the oracles of occt-geomplate: contours of curves on surfaces and of free curves, as edges and faces in
// BRepTools text, so that both sides start from the same digits.
#pragma once
#include "approx2_common.hxx"
#include <Adaptor3d_CurveOnSurface.hxx>
#include <GCPnts_AbscissaPoint.hxx>
#include <Geom2dAdaptor_Curve.hxx>
#include <Geom2d_Line.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <GeomAdaptor_Surface.hxx>
#include <GeomPlate_BuildPlateSurface.hxx>
#include <GeomPlate_CurveConstraint.hxx>
#include <GeomPlate_MakeApprox.hxx>
#include <GeomPlate_PlateG0Criterion.hxx>
#include <GeomPlate_PlateG1Criterion.hxx>
#include <GeomPlate_PointConstraint.hxx>
#include <GeomPlate_Surface.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_BezierSurface.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Plane.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>

#include <functional>
#include <sys/wait.h>
#include <unistd.h>

namespace gpl {
using ax2::Obj;
using oracle::Rng;
typedef std::vector<double> V;

/// One side of a contour: a pcurve on a surface, or a curve in space.
struct Side {
  occ::handle<Geom_Surface> s;
  occ::handle<Geom2d_Curve> c2d;
  occ::handle<Geom_Curve> c3d;
  double f = 0, l = 0;
};

inline gp_Pnt jitter(Rng &r, const gp_Pnt &p, double d) {
  double a = r.uniform(-d, d), b = r.uniform(-d, d), c = r.uniform(-d, d);
  return gp_Pnt(p.X() + a, p.Y() + b, p.Z() + c);
}

/// A line in the plane of the parameters from a to b, with its length as parameter.
inline void line2d(Side &s, const gp_Pnt2d &a, const gp_Pnt2d &b) {
  s.f = 0;
  s.l = a.Distance(b);
  s.c2d = new Geom2d_TrimmedCurve(new Geom2d_Line(a, gp_Dir2d(b.X() - a.X(), b.Y() - a.Y())), s.f, s.l);
}

/// From a to b: a cubic, bent by `bend`. With `on` it is the border v = 0 of a Bezier strip that leaves it in the
/// direction `out`; the strip has degree 3 across when `curved`.
inline Side strip(Rng &r, const gp_Pnt &a, const gp_Pnt &b, double bend, bool on, const gp_Vec &out, bool curved, bool against) {
  gp_Vec d(a, b);
  gp_Pnt p1 = jitter(r, a.Translated(d * 0.33), bend), p2 = jitter(r, a.Translated(d * 0.67), bend);
  Side s;
  gp_Pnt q[4] = {a, p1, p2, b};
  if (against) { std::swap(q[0], q[3]); std::swap(q[1], q[2]); }
  if (!on) {
    NCollection_Array1<gp_Pnt> po(1, 4);
    for (int i = 0; i < 4; ++i) po(i + 1) = q[i];
    s.c3d = new Geom_BezierCurve(po);
    s.f = 0; s.l = 1;
    return s;
  }
  int nv = curved ? 4 : 2;
  NCollection_Array2<gp_Pnt> po(1, 4, 1, nv);
  for (int i = 0; i < 4; ++i) for (int j = 0; j < nv; ++j) po(i + 1, j + 1) = j == 0 ? q[i] : jitter(r, q[i].Translated(out * (double(j) / (nv - 1))), curved ? 0.1 * out.Magnitude() : 0.);
  s.s = new Geom_BezierSurface(po);
  line2d(s, gp_Pnt2d(0, 0), gp_Pnt2d(1, 0));
  return s;
}

/// A closed contour of n sides round a bent circle, `lift` high; the surfaces lean by `lean` off the plane.
inline std::vector<Side> contour(Rng &r, int n, double lift, double bend, double lean, bool open, int freeOneIn, bool curved, bool shuffle) {
  std::vector<gp_Pnt> p;
  double R = r.uniform(1, 10);
  for (int i = 0; i < n; ++i) {
    double a = 2 * M_PI * (i + r.uniform(-0.25, 0.25)) / n, q = R * r.uniform(0.7, 1.2);
    p.push_back(gp_Pnt(q * std::cos(a), q * std::sin(a), R * r.uniform(-lift, lift)));
  }
  gp_Trsf t;
  t.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(r.uniform(-1, 1), r.uniform(-1, 1), r.uniform(0.1, 1))), r.uniform(0, 3));
  std::vector<Side> sides;
  for (int i = 0; i < (open ? n - 1 : n); ++i) {
    const gp_Pnt &a = p[i], &b = p[(i + 1) % n];
    gp_Vec out((a.X() + b.X()) / 2, (a.Y() + b.Y()) / 2, 0);
    out = out.Normalized() * (R * 0.5) + gp_Vec(0, 0, R * r.uniform(-lean, lean));
    bool on = freeOneIn == 0 || r.next() % freeOneIn != 0;
    Side s = strip(r, a, b, bend * R, on, out, curved, r.next() % 3 == 0);
    if (!s.s.IsNull()) s.s->Transform(t); else s.c3d->Transform(t);
    sides.push_back(s);
  }
  if (shuffle) for (size_t i = sides.size(); i > 1; --i) std::swap(sides[i - 1], sides[r.next() % i]);
  return sides;
}

/// The corner of a box where three rolled edges of radius ra, rb, rc end: arcs on three cylinders and lines in three
/// planes, as ChFi3d_Builder_CnCrn puts them round a corner with three fillets.
inline std::vector<Side> corner(Rng &r, bool same) {
  double ra = r.uniform(0.5, 3), rad[3] = {ra, same ? ra : ra * r.uniform(0.6, 1.4), same ? ra : ra * r.uniform(0.6, 1.4)};
  double m = std::max(rad[0], std::max(rad[1], rad[2]));
  double at[3] = {m * r.uniform(1.05, 1.6), m * r.uniform(1.05, 1.6), m * r.uniform(1.05, 1.6)};
  const gp_Dir d[3] = {gp_Dir(1, 0, 0), gp_Dir(0, 1, 0), gp_Dir(0, 0, 1)};
  std::vector<Side> s;
  // The cylinder along axis k touches the planes i = 0 and j = 0 (i, j the other axes).
  for (int k = 0; k < 3; ++k) {
    int i = (k + 1) % 3, j = (k + 2) % 3;
    gp_XYZ o = d[i].XYZ() * rad[k] + d[j].XYZ() * rad[k];
    occ::handle<Geom_CylindricalSurface> cy = new Geom_CylindricalSurface(gp_Ax3(gp_Pnt(o), d[k], d[i]), rad[k]);
    // Angle 0 looks along +i; the arc from the plane i = 0 (angle pi) to the plane j = 0 (angle 3pi/2).
    Side a;
    a.s = cy;
    line2d(a, gp_Pnt2d(M_PI, at[k]), gp_Pnt2d(1.5 * M_PI, at[k]));
    s.push_back(a);
    // In the plane j = 0 on to the arc of the cylinder along i, which starts in that plane.
    gp_XYZ from = d[k].XYZ() * at[k] + d[i].XYZ() * rad[k], to = d[i].XYZ() * at[i] + d[k].XYZ() * rad[i];
    Side b;
    occ::handle<Geom_Plane> pl = new Geom_Plane(gp_Ax3(gp_Pnt(0, 0, 0), d[j], d[k]));
    b.s = pl;
    line2d(b, gp_Pnt2d(from * d[k].XYZ(), from * d[i].XYZ()), gp_Pnt2d(to * d[k].XYZ(), to * d[i].XYZ()));
    s.push_back(b);
  }
  return s;
}

/// The sides (and one more surface) as a compound of edges, each with its face behind it when it has one.
inline TopoDS_Compound compound(std::vector<Side> &sides, const occ::handle<Geom_Surface> &extra) {
  BRep_Builder B;
  TopoDS_Compound c;
  B.MakeCompound(c);
  for (Side &s : sides) {
    TopoDS_Edge E;
    if (s.s.IsNull()) {
      B.MakeEdge(E, s.c3d, 1e-7);
      B.Range(E, s.f, s.l, true);
      B.Add(c, E);
    } else {
      TopoDS_Face F;
      B.MakeFace(F, s.s, 1e-7);
      B.MakeEdge(E);
      B.UpdateEdge(E, s.c2d, F, 1e-7);
      B.Range(E, F, s.f, s.l);
      B.Add(c, E);
      B.Add(c, F);
    }
  }
  if (!extra.IsNull()) { TopoDS_Face F; B.MakeFace(F, extra, 1e-7); B.Add(c, F); }
  return c;
}

/// Writes the compound into `o` and reads it back.
inline void roundTrip(Obj &o, std::vector<Side> &sides, occ::handle<Geom_Surface> &extra) {
  std::string text;
  TopoDS_Shape rb = ba::roundTrip(compound(sides, extra), text);
  o.raw("in", ba::jstr(text));
  TopoDS_Iterator it(rb);
  for (Side &s : sides) {
    TopoDS_Edge E = TopoDS::Edge(it.Value());
    it.Next();
    if (s.s.IsNull()) { s.c3d = BRep_Tool::Curve(E, s.f, s.l); continue; }
    TopoDS_Face F = TopoDS::Face(it.Value());
    it.Next();
    s.s = BRep_Tool::Surface(F);
    s.c2d = BRep_Tool::CurveOnSurface(E, F, s.f, s.l);
  }
  if (!extra.IsNull()) extra = BRep_Tool::Surface(TopoDS::Face(it.Value()));
}

inline occ::handle<Adaptor3d_Curve> adaptor(const Side &s) {
  if (s.s.IsNull()) return new GeomAdaptor_Curve(s.c3d, s.f, s.l);
  occ::handle<Geom2dAdaptor_Curve> c = new Geom2dAdaptor_Curve(s.c2d, s.f, s.l);
  occ::handle<GeomAdaptor_Surface> g = new GeomAdaptor_Surface(s.s);
  return new Adaptor3d_CurveOnSurface(c, g);
}

inline void put(V &v, const gp_XYZ &x) { v.push_back(x.X()); v.push_back(x.Y()); v.push_back(x.Z()); }
inline void put(V &v, const gp_XY &x) { v.push_back(x.X()); v.push_back(x.Y()); }

/// "d" degrees, "k" knots and multiplicities, "p" poles of a B-spline surface.
inline void putBs(Obj &o, const char *key, const occ::handle<Geom_BSplineSurface> &b) {
  Obj q;
  V ku, po;
  for (int i = 1; i <= b->NbUKnots(); ++i) { ku.push_back(b->UKnot(i)); ku.push_back(b->UMultiplicity(i)); }
  for (int i = 1; i <= b->NbVKnots(); ++i) { ku.push_back(b->VKnot(i)); ku.push_back(b->VMultiplicity(i)); }
  for (int i = 1; i <= b->NbUPoles(); ++i) for (int j = 1; j <= b->NbVPoles(); ++j) put(po, b->Pole(i, j).XYZ());
  q.a("d", {(double)b->UDegree(), (double)b->VDegree()}).a("k", ku).a("p", po);
  o.raw(key, q.done());
}

/// Runs each case in a process of its own, because OCCT crashes on some of them, and prints the answers of the others as
/// {"cases": [...]}. GPL_FROM is the first of them. With `only` >= 0 one
/// case runs, in this process. `input` gives the line for a case that crashes.
inline void cases(int n, int only, const std::function<std::string(int)> &one, const std::function<std::string(int)> &input = nullptr) {
  std::printf("{\"cases\":[\n");
  if (only >= 0) { std::printf("%s\n]}\n", one(only).c_str()); return; }
  bool first = true;
  int crashed = 0;
  for (int c = std::getenv("GPL_FROM") ? std::atoi(std::getenv("GPL_FROM")) : 0; c < n; ++c) {
    int fd[2];
    if (pipe(fd) != 0) return;
    std::fflush(stdout);
    pid_t pid = fork();
    if (pid == 0) {
      close(fd[0]);
      alarm(120);
      std::string s = one(c);
      FILE *f = fdopen(fd[1], "w");
      std::fwrite(s.data(), 1, s.size(), f);
      std::fflush(f);
      _exit(0);
    }
    close(fd[1]);
    std::string s;
    char buf[65536];
    for (ssize_t k; (k = read(fd[0], buf, sizeof buf)) > 0;) s.append(buf, k);
    close(fd[0]);
    int status = 0;
    waitpid(pid, &status, 0);
    if (status != 0) { std::fprintf(stderr, "case %d: OCCT crashes (%d)\n", c, status); ++crashed; s = input ? input(c) : std::string(); }
    if (s.empty()) continue;
    std::printf("%s%s", first ? "" : ",\n", s.c_str());
    first = false;
  }
  std::printf("\n]}\n");
  std::fprintf(stderr, "%d of %d cases crash\n", crashed, n);
}
}  // namespace gpl
