// Inputs and answers of the Gcc oracles as flat lists of numbers.
//
// Case: {"f": "<class>.<arguments>", "a": inputs, "r": answer} or {"f", "a", "e": "<exception class>"},
// with "crash" for a figure on which OCCT breaks its own memory. The goldens are written by unwritten.py, which puts
// "u" for numbers OCCT never wrote and "uninitialised" for answers whose shape depends on such numbers.
// Inputs are written in the order of the C++ arguments: a point is x y, a line x y dx dy, a circle x y dx dy sense r
// (its X axis), a qualified one is followed by its GccEnt_Position, a number is itself.
// An answer starts with the number of solutions; what an accessor writes follows for every solution, and an accessor
// that throws writes -9e99.
#pragma once
#include "oracle.hxx"
#include <GccEnt_QualifiedCirc.hxx>
#include <GccEnt_QualifiedLin.hxx>
#include <GccInt_Bisec.hxx>
#include <Standard_Failure.hxx>
#include <functional>
#include <gp_Circ2d.hxx>
#include <gp_Elips2d.hxx>
#include <gp_Hypr2d.hxx>
#include <gp_Lin2d.hxx>
#include <gp_Parab2d.hxx>
#include <sys/wait.h>
#include <unistd.h>

namespace gcc {
using V = std::vector<double>;
using oracle::Rng;
const double THROWN = -9e99;
/// A qualifier that OCCT left unwritten: no GccEnt_Position.
const double UNWRITTEN = -5e99;

inline void put(V &v, double x) { v.push_back(x); }
inline void put(V &v, GccEnt_Position q) { v.push_back(q >= 0 && q <= 4 ? (double)q : UNWRITTEN); }
inline void put(V &v, const gp_Pnt2d &p) { v.insert(v.end(), {p.X(), p.Y()}); }
inline void put(V &v, const gp_Dir2d &d) { v.insert(v.end(), {d.X(), d.Y()}); }
inline void put(V &v, const gp_Lin2d &l) { put(v, l.Location()); put(v, l.Direction()); }
inline void put(V &v, const gp_Ax22d &a) { put(v, a.Location()); put(v, a.XDirection()); put(v, a.YDirection()); }
inline void put(V &v, const gp_Circ2d &c) { put(v, c.Position()); put(v, c.Radius()); }
inline void put(V &v, const gp_Elips2d &c) { put(v, c.Axis()); put(v, c.MajorRadius()); put(v, c.MinorRadius()); }
inline void put(V &v, const gp_Hypr2d &c) { put(v, c.Axis()); put(v, c.MajorRadius()); put(v, c.MinorRadius()); }
inline void put(V &v, const gp_Parab2d &c) { put(v, c.Axis()); put(v, c.Focal()); }
inline void put(V &v, const occ::handle<GccInt_Bisec> &b) {
  put(v, (double)b->ArcType());
  switch (b->ArcType()) {
    case GccInt_Lin: put(v, b->Line()); break;
    case GccInt_Cir: put(v, b->Circle()); break;
    case GccInt_Ell: put(v, b->Ellipse()); break;
    case GccInt_Par: put(v, b->Parabola()); break;
    case GccInt_Hpr: put(v, b->Hyperbola()); break;
    case GccInt_Pnt: put(v, b->Point()); break;
  }
}

/// Runs `f`; when it throws, everything it wrote is replaced by one THROWN.
inline void guarded(V &v, const std::function<void()> &f) {
  size_t n = v.size();
  try {
    f();
  } catch (Standard_Failure &) {
    v.resize(n);
    v.push_back(THROWN);
  }
}
template <class S> void tangency(V &v, void (S::*g)(const int, double &, double &, gp_Pnt2d &) const, const S &s, int i) {
  guarded(v, [&] { double a, b; gp_Pnt2d p; (s.*g)(i, a, b, p); put(v, a); put(v, b); put(v, p); });
}

/// Numbers that often repeat, so that tangent, concentric and coincident figures are common.
struct Gen {
  Rng r;
  explicit Gen(uint64_t seed) : r(seed) {}
  virtual ~Gen() = default;
  int pick(int n) { return (int)(r.next() % n); }
  virtual double coord() {
    switch (pick(4)) {
      case 0: return r.uniform(-10, 10);
      case 1: return pick(9) - 4.;
      default: return (pick(13) - 6) * 0.5;
    }
  }
  virtual double radius() { return pick(3) ? 0.5 * (1 + pick(8)) : r.uniform(0.1, 6); }
  virtual gp_Pnt2d pnt() { double x = coord(); return gp_Pnt2d(x, coord()); }
  virtual gp_Dir2d dir() {
    switch (pick(3)) {
      case 0: { double a = r.uniform(-3.2, 3.2); return gp_Dir2d(std::cos(a), std::sin(a)); }
      case 1: { int k = pick(4); return gp_Dir2d(k == 0 ? 1 : k == 1 ? -1 : 0, k == 2 ? 1 : k == 3 ? -1 : 0); }
      default: { int x = pick(7) - 3, y = pick(7) - 3; return x || y ? gp_Dir2d(x, y) : gp_Dir2d(3, 4); }
    }
  }
  virtual gp_Lin2d lin() { gp_Pnt2d p = pnt(); return gp_Lin2d(p, dir()); }
  virtual gp_Circ2d circ() { gp_Pnt2d p = pnt(); gp_Dir2d d = dir(); bool s = pick(4) != 0; return gp_Circ2d(gp_Ax2d(p, d), radius(), s); }
  /// Mostly unqualified (every branch), now and then one the class refuses.
  GccEnt_Position qual() { int k = pick(12); return (GccEnt_Position)(k < 5 ? 0 : k < 7 ? 1 : k < 9 ? 2 : k < 11 ? 3 : 4); }
  GccEnt_QualifiedCirc qcirc() { gp_Circ2d c = circ(); return GccEnt_QualifiedCirc(c, qual()); }
  GccEnt_QualifiedLin qlin() { gp_Lin2d l = lin(); return GccEnt_QualifiedLin(l, qual()); }
  virtual double tol() { return pick(4) ? 1e-7 : 1e-4; }
};
inline void in(V &v, const gp_Circ2d &c) { put(v, c.Location()); put(v, c.XAxis().Direction()); put(v, c.IsDirect() ? 1. : 0.); put(v, c.Radius()); }
inline void in(V &v, const gp_Lin2d &c) { put(v, c); }
inline void in(V &v, const gp_Pnt2d &c) { put(v, c); }
inline void in(V &v, double c) { put(v, c); }
inline void in(V &v, const GccEnt_QualifiedCirc &c) { in(v, c.Qualified()); put(v, (double)c.Qualifier()); }
inline void in(V &v, const GccEnt_QualifiedLin &c) { in(v, c.Qualified()); put(v, (double)c.Qualifier()); }

inline oracle::Out out;
/// What `f` returns, or "" when it crashes or takes more than 20 s: it runs in a process of its own, for OCCT writes
/// past its arrays on some figures.
inline std::string apart(const std::function<std::string()> &f) {
  int fd[2];
  if (pipe(fd)) return "";
  std::fflush(stdout);
  pid_t child = fork();
  if (!child) {
    alarm(20);
    std::string s = f() + "\n";
    for (size_t n = 0; n < s.size();) n += write(fd[1], s.data() + n, s.size() - n);
    _exit(0);
  }
  close(fd[1]);
  std::string s;
  char b[4096];
  for (ssize_t n; (n = read(fd[0], b, sizeof b)) > 0;) s.append(b, n);
  close(fd[0]);
  int status;
  waitpid(child, &status, 0);
  return status || s.empty() ? "" : s.substr(0, s.size() - 1);
}

/// Builds S from the arguments and writes the case; `answer(v, s)` lists what S says.
template <class S, class... A> void run(const char *name, const A &...args) {
  V a;
  (in(a, args), ...);
  std::string s = apart([&]() -> std::string {
    V v;
    try {
      S x(args...);
      answer(v, x);
      return "\"r\":" + oracle::arr(v);
    } catch (Standard_Failure &e) {
      return std::string("\"e\":\"") + e.ExceptionType() + "\"";
    }
  });
  out.case_(std::string("{\"f\":\"") + name + "\",\"a\":" + oracle::arr(a) + "," + (s.empty() ? "\"e\":\"crash\"" : s) + "}");
}
}  // namespace gcc
