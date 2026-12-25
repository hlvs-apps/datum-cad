// gce and GC: every constructor on the same points, directions and numbers.
// Case: {"a": four points, two directions, a vector, four numbers, three 2D points, two 2D directions, two numbers and a
//        flag, "r": {"<class>.<arguments>": [0, value...] or [gce_ErrorType] or [-1] when OCCT throws or [-3] when it
//        crashes}}.
// A status that is no gce_ErrorType was never written.
// Arguments: number of cases (default 25), seed, and the exponent of ten up to which sizes grow and shrink from case to
// case; with one, points are also all but on a line or all but the same.
#include "geom2d_common.hxx"
#include <GC_MakeArcOfCircle.hxx>
#include <GC_MakeArcOfCircle2d.hxx>
#include <GC_MakeArcOfEllipse.hxx>
#include <GC_MakeArcOfEllipse2d.hxx>
#include <GC_MakeArcOfHyperbola.hxx>
#include <GC_MakeArcOfHyperbola2d.hxx>
#include <GC_MakeArcOfParabola.hxx>
#include <GC_MakeArcOfParabola2d.hxx>
#include <GC_MakeConicalSurface.hxx>
#include <GC_MakeCylindricalSurface.hxx>
#include <GC_MakeEllipse.hxx>
#include <GC_MakePlane.hxx>
#include <GC_MakeSegment.hxx>
#include <GC_MakeSegment2d.hxx>
#include <GC_MakeTrimmedCone.hxx>
#include <GC_MakeTrimmedCylinder.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_Plane.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <sys/wait.h>
#include <unistd.h>
#include <gce_MakeCirc.hxx>
#include <gce_MakeCirc2d.hxx>
#include <gce_MakeCone.hxx>
#include <gce_MakeCylinder.hxx>
#include <gce_MakeDir.hxx>
#include <gce_MakeDir2d.hxx>
#include <gce_MakeElips.hxx>
#include <gce_MakeElips2d.hxx>
#include <gce_MakeHypr.hxx>
#include <gce_MakeHypr2d.hxx>
#include <gce_MakeLin.hxx>
#include <gce_MakeLin2d.hxx>
#include <gce_MakeMirror.hxx>
#include <gce_MakeMirror2d.hxx>
#include <gce_MakeParab.hxx>
#include <gce_MakeParab2d.hxx>
#include <gce_MakePln.hxx>
#include <gce_MakeRotation.hxx>
#include <gce_MakeRotation2d.hxx>
#include <gce_MakeScale.hxx>
#include <gce_MakeScale2d.hxx>
#include <gce_MakeTranslation.hxx>
#include <gce_MakeTranslation2d.hxx>

namespace gpo {
inline void put(V &v, const gp_Circ &c) { put(v, c.Position()); put(v, c.Radius()); }
inline void put(V &v, const gp_Elips &c) { put(v, c.Position()); put(v, c.MajorRadius()); put(v, c.MinorRadius()); }
inline void put(V &v, const gp_Hypr &c) { put(v, c.Position()); put(v, c.MajorRadius()); put(v, c.MinorRadius()); }
inline void put(V &v, const gp_Parab &c) { put(v, c.Position()); put(v, c.Focal()); }
inline void put(V &v, const gp_Lin &c) { put(v, c.Position()); }
inline void put(V &v, const gp_Pln &c) { put(v, c.Position()); }
inline void put(V &v, const gp_Cone &c) { put(v, c.Position()); put(v, c.SemiAngle()); put(v, c.RefRadius()); }
inline void put(V &v, const gp_Cylinder &c) { put(v, c.Position()); put(v, c.Radius()); }
inline void put(V &v, const gp_Circ2d &c) { put(v, c.Position()); put(v, c.Radius()); }
inline void put(V &v, const gp_Elips2d &c) { put(v, c.Axis()); put(v, c.MajorRadius()); put(v, c.MinorRadius()); }
inline void put(V &v, const gp_Hypr2d &c) { put(v, c.Axis()); put(v, c.MajorRadius()); put(v, c.MinorRadius()); }
inline void put(V &v, const gp_Parab2d &c) { put(v, c.Axis()); put(v, c.Focal()); }
inline void put(V &v, const gp_Lin2d &c) { put(v, c.Position()); }
inline void put(V &v, const occ::handle<Geom_Plane> &c) { put(v, c->Pln()); }
inline void put(V &v, const occ::handle<Geom_Ellipse> &c) { put(v, c->Elips()); }
inline void put(V &v, const occ::handle<Geom_ConicalSurface> &c) { put(v, c->Cone()); }
inline void put(V &v, const occ::handle<Geom_CylindricalSurface> &c) { put(v, c->Cylinder()); }
template <class C> void curve(V &v, const C &c) {
  double a = c->FirstParameter(), b = c->LastParameter();
  put(v, a); put(v, b); put(v, c->Value(a)); put(v, c->Value(0.3 * a + 0.7 * b)); put(v, c->Value(b));
}
inline void put(V &v, const occ::handle<Geom_TrimmedCurve> &c) { curve(v, c); }
inline void put(V &v, const occ::handle<Geom2d_TrimmedCurve> &c) { curve(v, c); }
inline void put(V &v, const occ::handle<Geom_RectangularTrimmedSurface> &s) {
  double a, b, c, d;
  s->Bounds(a, b, c, d);
  put(v, a); put(v, b); put(v, c); put(v, d); put(v, s->Value(a, c)); put(v, s->Value(0.3 * b, 0.3 * c + 0.7 * d));
}
}  // namespace gpo
using namespace gpo;

struct Case {
  std::string s;
  template <class F> void operator()(const char *name, F f) {
    V r;
    // Geom_RectangularTrimmedSurface::SetTrim calls itself without end on numbers that are none.
    if (std::strstr(name, "MakeTrimmed")) {
      std::fflush(stdout);
      pid_t child = fork();
      if (!child) {
        try { f(r); } catch (Standard_Failure &) {}
        _exit(0);
      }
      int end;
      waitpid(child, &end, 0);
      if (end) {
        s += (s.empty() ? "\"" : ",\"") + std::string(name) + "\":[-3]";
        return;
      }
    }
    try {
      f(r);
    } catch (Standard_Failure &) {
      r = {-1.};
    }
    s += (s.empty() ? "\"" : ",\"") + std::string(name) + "\":" + oracle::arr(r);
  }
};
template <class M> void status(V &r, const M &m) {
  put(r, (double)m.Status());
  if (m.IsDone()) put(r, m.Value());
}
/// Makes M where every byte is 0x55, so that a status that is left unwritten is no gce_ErrorType.
template <class M, class... A> void make(V &r, const A &...a) {
  alignas(M) unsigned char memory[sizeof(M)];
  std::fill(memory, memory + sizeof(M), 0x55);
  M *m = new (memory) M(a...);
  status(r, *m);
  m->~M();
}
#define DO(NAME, CLASS, ...) t(NAME, [&](V &r) { make<CLASS>(r, __VA_ARGS__); })
#define GET(NAME, CLASS, ...) t(NAME, [&](V &r) { put(r, 0.); put(r, CLASS(__VA_ARGS__).Value()); })

int main(int argc, char **argv) {
  int n = argc > 1 ? std::atoi(argv[1]) : 25;
  Rng g(argc > 2 ? std::strtoull(argv[2], nullptr, 10) : 20261229);
  int sizes = argc > 3 ? std::atoi(argv[3]) : 0;
  double size = 1;
  oracle::Out out;
  out.begin("gce");
  auto whole = [&] { return (double)(g.next() % 9) - 4; };
  auto num = [&] { return size * (g.next() % 2 ? whole() : g.uniform(-5, 5)); };
  for (int c = 0; c < n; c++) {
    if (sizes) size = std::pow(10., (double)(g.next() % (2 * sizes + 1)) - sizes);
    gp_Pnt P[4];
    for (auto &p : P) p = gp_Pnt(num(), num(), num());
    if (g.next() % 8 == 0) P[1] = P[0];
    if (g.next() % 8 == 0) P[2] = P[1];
    if (g.next() % 8 == 0) P[2] = gp_Pnt(0.5 * (P[0].XYZ() + P[1].XYZ()));
    if (g.next() % 8 == 0) P[3] = P[2];
    if (sizes) {
      static const double off[] = {1e-300, 1e-160, 1e-16, 1e-12, 1e-9, 1e-7, 1e-5};
      double o = off[g.next() % 7];
      for (int i = 1; i < 4; i++) if (g.next() % 6 == 0) P[i].Translate(gp_Vec(o, g.next() % 2 * o, 0));
    }
    auto dir = [&]() -> gp_Dir {
      double x = whole(), y = whole(), z = whole();
      return x || y || z ? gp_Dir(x, y, z) : gp_Dir(g.uniform(0.1, 1), g.uniform(-1, 1), g.uniform(-1, 1));
    };
    gp_Dir D = dir(), X = dir();
    if (D.IsParallel(X, 1e-6)) X = std::abs(D.X()) < 0.5 ? gp_Dir(1, 0, 0) : gp_Dir(0, 1, 0);
    gp_Vec T(num(), num(), size * g.uniform(0.1, 2));
    double r1 = g.next() % 6 ? std::abs(num()) : num(), r2 = g.next() % 6 ? std::abs(num()) : num(), ang = g.uniform(-0.2, 1.7), d = num();
    gp_Pnt2d p[3];
    for (auto &q : p) q = gp_Pnt2d(num(), num());
    if (g.next() % 8 == 0) p[1] = p[0];
    if (g.next() % 8 == 0) p[2] = p[1];
    if (g.next() % 8 == 0) p[2] = p[0];
    if (g.next() % 8 == 0) p[2] = gp_Pnt2d(0.5 * (p[0].XY() + p[1].XY()));
    auto plain = [&] { return g.next() % 2 ? whole() : g.uniform(-5, 5); };
    gp_Dir2d e1(plain() + 0.01, plain()), e2(plain() + 0.01, plain());
    double u = num(), w = num();
    bool sense = g.next() % 2;
    V a;
    for (auto &q : P) put(a, q);
    put(a, D, X); put(a, T); put(a, r1, r2, ang, d);
    for (auto &q : p) put(a, q);
    put(a, e1); put(a, e2); put(a, u, w, sense ? 1. : 0.);

    gp_Ax2 A(P[0], D, X);
    gp_Ax1 A1(P[0], D);
    gp_Lin L(A1);
    gp_Pln Pl(gp_Ax3(A.Location(), D, X));
    gp_Circ C(A, 2);
    gp_Cone K(gp_Ax3(A.Location(), D, X), 0.4, 1.5);
    gp_Cylinder Z(gp_Ax3(A.Location(), D, X), 1.5);
    gp_Ax2d a2(p[0], e1);
    gp_Ax22d a22(p[0], e1, e2);
    gp_Lin2d l2(a2);
    gp_Circ2d c2(a22, 2);
    Case t;
    DO("MakeCirc.pnt_pnt_pnt", gce_MakeCirc, P[0], P[1], P[2]);
    DO("MakeCirc.ax2", gce_MakeCirc, A, r1);
    DO("MakeCirc.pnt_pln", gce_MakeCirc, P[1], Pl, r1);
    DO("MakeCirc.pnt_dir", gce_MakeCirc, P[1], D, r1);
    DO("MakeCirc.pnt_pnt", gce_MakeCirc, P[1], P[2], r1);
    DO("MakeCirc.ax1", gce_MakeCirc, A1, r1);
    DO("MakeCirc.circ_dist", gce_MakeCirc, C, d);
    DO("MakeCirc.circ_pnt", gce_MakeCirc, C, P[1]);
    DO("MakeCirc2d.pnt_pnt_pnt", gce_MakeCirc2d, p[0], p[1], p[2]);
    DO("MakeCirc2d.ax2d", gce_MakeCirc2d, a2, r1, sense);
    DO("MakeCirc2d.ax22d", gce_MakeCirc2d, a22, r1);
    DO("MakeCirc2d.pnt_radius", gce_MakeCirc2d, p[0], r1, sense);
    DO("MakeCirc2d.pnt_pnt", gce_MakeCirc2d, p[0], p[1], sense);
    DO("MakeCirc2d.circ_pnt", gce_MakeCirc2d, c2, p[1]);
    DO("MakeCirc2d.circ_dist", gce_MakeCirc2d, c2, d);
    DO("MakeCone.ax2", gce_MakeCone, A, ang, r1);
    DO("MakeCone.pnt_pnt_pnt_pnt", gce_MakeCone, P[0], P[1], P[2], P[3]);
    DO("MakeCone.ax1_pnt_pnt", gce_MakeCone, A1, P[2], P[3]);
    DO("MakeCone.lin_pnt_pnt", gce_MakeCone, L, P[2], P[3]);
    DO("MakeCone.cone_pnt", gce_MakeCone, K, P[1]);
    DO("MakeCone.cone_dist", gce_MakeCone, K, d);
    DO("MakeCone.pnt_pnt", gce_MakeCone, P[0], P[1], r1, r2);
    DO("MakeCylinder.ax2", gce_MakeCylinder, A, r1);
    DO("MakeCylinder.ax1", gce_MakeCylinder, A1, r1);
    DO("MakeCylinder.circ", gce_MakeCylinder, C);
    DO("MakeCylinder.pnt_pnt_pnt", gce_MakeCylinder, P[0], P[1], P[2]);
    DO("MakeCylinder.cylinder_dist", gce_MakeCylinder, Z, d);
    DO("MakeCylinder.cylinder_pnt", gce_MakeCylinder, Z, P[1]);
    DO("MakeDir.pnt_pnt", gce_MakeDir, P[0], P[1]);
    DO("MakeDir.xyz", gce_MakeDir, T);
    DO("MakeDir.coordinates", gce_MakeDir, T.X(), T.Y(), T.Z());
    DO("MakeDir2d.pnt_pnt", gce_MakeDir2d, p[0], p[1]);
    DO("MakeDir2d.xy", gce_MakeDir2d, p[0].XY());
    DO("MakeDir2d.coordinates", gce_MakeDir2d, p[0].X(), p[0].Y());
    DO("MakeElips.ax2", gce_MakeElips, A, r1, r2);
    DO("MakeElips.pnt_pnt_pnt", gce_MakeElips, P[1], P[2], P[0]);
    if (!p[1].IsEqual(p[0], 0.) && !p[2].IsEqual(p[0], 0.)) DO("MakeElips2d.pnt_pnt_pnt", gce_MakeElips2d, p[1], p[2], p[0]);
    DO("MakeElips2d.ax2d", gce_MakeElips2d, a2, r1, r2, sense);
    DO("MakeElips2d.ax22d", gce_MakeElips2d, a22, r1, r2);
    DO("MakeHypr.pnt_pnt_pnt", gce_MakeHypr, P[1], P[2], P[0]);
    DO("MakeHypr.ax2", gce_MakeHypr, A, r1, r2);
    DO("MakeHypr2d.pnt_pnt_pnt", gce_MakeHypr2d, p[1], p[2], p[0]);
    DO("MakeHypr2d.ax2d", gce_MakeHypr2d, a2, r1, r2, sense);
    DO("MakeHypr2d.ax22d", gce_MakeHypr2d, a22, r1, r2);
    DO("MakeLin.pnt_pnt", gce_MakeLin, P[0], P[1]);
    DO("MakeLin.lin_pnt", gce_MakeLin, L, P[1]);
    DO("MakeLin2d.coefficients", gce_MakeLin2d, u, w, d);
    DO("MakeLin2d.pnt_pnt", gce_MakeLin2d, p[0], p[1]);
    DO("MakeLin2d.lin_pnt", gce_MakeLin2d, l2, p[1]);
    DO("MakeLin2d.lin_dist", gce_MakeLin2d, l2, d);
    GET("MakeMirror.pnt", gce_MakeMirror, P[0]);
    GET("MakeMirror.ax1", gce_MakeMirror, A1);
    GET("MakeMirror.lin", gce_MakeMirror, L);
    GET("MakeMirror.pnt_dir", gce_MakeMirror, P[0], D);
    GET("MakeMirror.ax2", gce_MakeMirror, A);
    GET("MakeMirror.pln", gce_MakeMirror, Pl);
    GET("MakeMirror2d.pnt", gce_MakeMirror2d, p[0]);
    GET("MakeMirror2d.ax2d", gce_MakeMirror2d, a2);
    GET("MakeMirror2d.lin", gce_MakeMirror2d, l2);
    GET("MakeMirror2d.pnt_dir", gce_MakeMirror2d, p[0], e1);
    DO("MakeParab.ax2", gce_MakeParab, A, d);
    DO("MakeParab.ax1_pnt", gce_MakeParab, gp_Ax1(P[0], X), gp_Pnt(P[0].XYZ() + 2. * D.XYZ()));
    DO("MakeParab2d.ax22d", gce_MakeParab2d, a22, d);
    DO("MakeParab2d.ax2d", gce_MakeParab2d, a2, d, sense);
    DO("MakeParab2d.ax2d_pnt", gce_MakeParab2d, a2, p[1], sense);
    DO("MakeParab2d.pnt_pnt", gce_MakeParab2d, p[1], p[0], sense);
    DO("MakePln.ax2", gce_MakePln, A);
    DO("MakePln.pnt_dir", gce_MakePln, P[0], D);
    DO("MakePln.ax1", gce_MakePln, A1);
    DO("MakePln.pnt_pnt", gce_MakePln, P[0], P[1]);
    DO("MakePln.coefficients", gce_MakePln, T.X(), T.Y(), T.Z(), d);
    DO("MakePln.pnt_pnt_pnt", gce_MakePln, P[0], P[1], P[2]);
    DO("MakePln.pln_dist", gce_MakePln, Pl, d);
    DO("MakePln.pln_pnt", gce_MakePln, Pl, P[1]);
    GET("MakeRotation.lin", gce_MakeRotation, L, u);
    GET("MakeRotation.ax1", gce_MakeRotation, A1, u);
    GET("MakeRotation.pnt_dir", gce_MakeRotation, P[0], D, u);
    GET("MakeRotation2d.pnt", gce_MakeRotation2d, p[0], u);
    GET("MakeScale.pnt", gce_MakeScale, P[0], T.Z());
    GET("MakeScale2d.pnt", gce_MakeScale2d, p[0], T.Z());
    GET("MakeTranslation.vec", gce_MakeTranslation, T);
    GET("MakeTranslation.pnt_pnt", gce_MakeTranslation, P[0], P[1]);
    GET("MakeTranslation2d.vec", gce_MakeTranslation2d, gp_Vec2d(u, w));
    GET("MakeTranslation2d.pnt_pnt", gce_MakeTranslation2d, p[0], p[1]);

    gp_Elips E(A, 3, 2);
    gp_Hypr H(A, 3, 2);
    gp_Parab B(A, 1.5);
    gp_Elips2d E2(a22, 3, 2);
    gp_Hypr2d H2(a22, 3, 2);
    gp_Parab2d B2(a22, 1.5);
#define ARCS(NAME, CLASS, CONIC, PNT)                                    \
  DO(NAME ".between", CLASS, CONIC, PNT[1], PNT[2], sense);              \
  DO(NAME ".from_point", CLASS, CONIC, PNT[1], u, sense);                \
  DO(NAME ".between_parameters", CLASS, CONIC, u, w, sense)
    ARCS("MakeArcOfCircle", GC_MakeArcOfCircle, C, P);
    ARCS("MakeArcOfCircle2d", GC_MakeArcOfCircle2d, c2, p);
    ARCS("MakeArcOfEllipse", GC_MakeArcOfEllipse, E, P);
    if (!p[1].IsEqual(p[0], 1e-9) && !p[2].IsEqual(p[0], 1e-9)) ARCS("MakeArcOfEllipse2d", GC_MakeArcOfEllipse2d, E2, p);
    ARCS("MakeArcOfHyperbola", GC_MakeArcOfHyperbola, H, P);
    ARCS("MakeArcOfHyperbola2d", GC_MakeArcOfHyperbola2d, H2, p);
    ARCS("MakeArcOfParabola", GC_MakeArcOfParabola, B, P);
    ARCS("MakeArcOfParabola2d", GC_MakeArcOfParabola2d, B2, p);
    DO("MakeArcOfCircle.pnt_pnt_pnt", GC_MakeArcOfCircle, P[0], P[1], P[2]);
    DO("MakeArcOfCircle2d.pnt_pnt_pnt", GC_MakeArcOfCircle2d, p[0], p[1], p[2]);
    if (P[0].Distance(P[1]) > 0 && !T.IsParallel(gp_Vec(P[0], P[1]), 1e-9)) DO("MakeArcOfCircle.pnt_vec_pnt", GC_MakeArcOfCircle, P[0], T, P[1]);
    if (p[0].Distance(p[1]) > 0) DO("MakeArcOfCircle2d.pnt_vec_pnt", GC_MakeArcOfCircle2d, p[0], gp_Vec2d(e2), p[1]);
    DO("MakeConicalSurface.ax2", GC_MakeConicalSurface, A, ang, r1);
    DO("MakeCylindricalSurface.cylinder_dist", GC_MakeCylindricalSurface, Z, d);
    DO("MakeEllipse.ax2", GC_MakeEllipse, A, r1, r2);
    DO("MakePlane.coefficients", GC_MakePlane, T.X(), T.Y(), T.Z(), d);
    if (P[0].Distance(P[1]) > 0) DO("MakeSegment.pnt_pnt", GC_MakeSegment, P[0], P[1]);
    DO("MakeSegment.lin_pnt", GC_MakeSegment, L, P[1], u);
    DO("MakeSegment.lin_pnt_pnt", GC_MakeSegment, L, P[1], P[2]);
    DO("MakeSegment.lin", GC_MakeSegment, L, u, w);
    DO("MakeSegment2d.pnt_dir_pnt", GC_MakeSegment2d, p[0], e1, p[1]);
    DO("MakeSegment2d.pnt_pnt", GC_MakeSegment2d, p[0], p[1]);
    DO("MakeSegment2d.lin_pnt", GC_MakeSegment2d, l2, p[1], u);
    DO("MakeSegment2d.lin_pnt_pnt", GC_MakeSegment2d, l2, p[1], p[2]);
    DO("MakeSegment2d.lin", GC_MakeSegment2d, l2, u, w);
    DO("MakeTrimmedCone.pnt_pnt_pnt_pnt", GC_MakeTrimmedCone, P[0], P[1], P[2], P[3]);
    DO("MakeTrimmedCone.pnt_pnt", GC_MakeTrimmedCone, P[0], P[1], r1, r2);
    DO("MakeTrimmedCylinder.pnt_pnt_pnt", GC_MakeTrimmedCylinder, P[0], P[1], P[2]);
    DO("MakeTrimmedCylinder.circ", GC_MakeTrimmedCylinder, C, d);
    DO("MakeTrimmedCylinder.ax1", GC_MakeTrimmedCylinder, A1, r1, d);
    out.case_("{\"a\":" + oracle::arr(a) + ",\"r\":{" + t.s + "}}");
  }
  out.end();
}
