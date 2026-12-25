// Planar contours for the oracles of occt-mat2d and of the offset of wires, and a way to run a case in a process of its
// own: some inputs make OCCT crash or run for ever.
#pragma once
#include "oracle.hxx"

#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepLib.hxx>
#include <BRepTools.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <GeomAPI_PointsToBSpline.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_Circle.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_Plane.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <NCollection_Array1.hxx>
#include <NCollection_HArray1.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>
#include <gp_Elips.hxx>
#include <gp_Pln.hxx>
#include <gp_Trsf.hxx>

#include <functional>
#include <poll.h>
#include <sstream>
#include <sys/wait.h>
#include <unistd.h>

namespace o2d {
using oracle::Rng;

/// The answer of `run` in a child process; "\"crash\"" or "\"hang\"" when it does not come back.
inline std::string isolated(const std::function<std::string()> &run, int seconds) {
  std::fflush(stdout);
  int fd[2];
  if (pipe(fd)) return "\"crash\"";
  pid_t pid = fork();
  if (pid == 0) {
    close(fd[0]);
    alarm(seconds);
    std::string s = run();
    size_t at = 0;
    while (at < s.size()) { ssize_t n = write(fd[1], s.data() + at, s.size() - at); if (n <= 0) break; at += n; }
    _exit(0);
  }
  close(fd[1]);
  std::string r;
  char buf[65536];
  for (ssize_t n; (n = read(fd[0], buf, sizeof buf)) > 0;) r.append(buf, n);
  close(fd[0]);
  int st = 0;
  waitpid(pid, &st, 0);
  if (WIFSIGNALED(st)) return WTERMSIG(st) == SIGALRM ? "\"hang\"" : "\"crash\"";
  return r;
}

inline std::string escape(const std::string &t) {
  std::string r;
  for (char c : t) { if (c == '\n') r += "\\n"; else if (c == '"' || c == '\\') { r += '\\'; r += c; } else r += c; }
  return r;
}
inline std::string text(const TopoDS_Shape &s) {
  std::ostringstream os;
  BRepTools::Write(s, os, false, false, TopTools_FormatVersion_VERSION_3);
  return os.str();
}
inline TopoDS_Shape parse(const std::string &t) {
  TopoDS_Shape s;
  std::istringstream is(t);
  BRep_Builder b;
  BRepTools::Read(s, is, b);
  return s;
}

/// A chain of edges between given points: `bulge` 0 is a line, else the height of an arc over half its chord.
struct Side { double x, y, bulge; };

inline TopoDS_Wire chain(const std::vector<Side> &p, bool closed) {
  std::vector<TopoDS_Vertex> v;
  for (auto &q : p) v.push_back(BRepBuilderAPI_MakeVertex(gp_Pnt(q.x, q.y, 0)).Vertex());
  BRepBuilderAPI_MakeWire w;
  size_t n = closed ? p.size() : p.size() - 1;
  for (size_t i = 0; i < n; ++i) {
    size_t j = (i + 1) % p.size();
    gp_Pnt a(p[i].x, p[i].y, 0), b(p[j].x, p[j].y, 0);
    if (p[i].bulge == 0) w.Add(BRepBuilderAPI_MakeEdge(v[i], v[j]).Edge());
    else {
      gp_Vec d(a, b);
      gp_Pnt m((a.X() + b.X()) / 2 + d.Y() * p[i].bulge / 2, (a.Y() + b.Y()) / 2 - d.X() * p[i].bulge / 2, 0);
      occ::handle<Geom_TrimmedCurve> c = GC_MakeArcOfCircle(a, m, b).Value();
      w.Add(BRepBuilderAPI_MakeEdge(c, v[i], v[j]).Edge());
    }
  }
  return w.Wire();
}
inline TopoDS_Wire ngon(int n, double r, double cx = 0, double cy = 0, double phase = 0, bool cw = false) {
  std::vector<Side> p;
  for (int i = 0; i < n; ++i) { double a = phase + (cw ? -1 : 1) * 2 * M_PI * i / n; p.push_back({cx + r * cos(a), cy + r * sin(a), 0}); }
  return chain(p, true);
}
inline TopoDS_Wire circle(double r, double cx = 0, double cy = 0, bool cw = false) {
  gp_Circ c(gp_Ax2(gp_Pnt(cx, cy, 0), gp_Dir(0, 0, cw ? -1 : 1), gp_Dir(1, 0, 0)), r);
  return BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(c).Edge()).Wire();
}
/// An ellipse as one edge, or cut at `parts` equal steps of its parameter.
inline TopoDS_Wire ellipse(double a, double b, int parts = 1, double cx = 0, double cy = 0, double turn = 0) {
  gp_Ax2 ax(gp_Pnt(cx, cy, 0), gp_Dir(0, 0, 1), gp_Dir(cos(turn), sin(turn), 0));
  occ::handle<Geom_Ellipse> e = new Geom_Ellipse(ax, a, b);
  BRepBuilderAPI_MakeWire w;
  for (int i = 0; i < parts; ++i) w.Add(BRepBuilderAPI_MakeEdge(e, 2 * M_PI * i / parts, 2 * M_PI * (i + 1) / parts).Edge());
  return w.Wire();
}
/// A periodic interpolated spline, as one edge or cut at its knots.
inline TopoDS_Wire spline(const std::vector<std::pair<double, double>> &p, bool cut, bool periodic = true) {
  auto h = new NCollection_HArray1<gp_Pnt>(1, (int)p.size());
  for (size_t i = 0; i < p.size(); ++i) h->SetValue((int)i + 1, gp_Pnt(p[i].first, p[i].second, 0));
  GeomAPI_Interpolate in(h, periodic, Precision::Confusion());
  in.Perform();
  occ::handle<Geom_BSplineCurve> c = in.Curve();
  BRepBuilderAPI_MakeWire w;
  if (!cut) w.Add(BRepBuilderAPI_MakeEdge(c).Edge());
  else for (int i = c->FirstUKnotIndex(); i < c->LastUKnotIndex(); ++i) w.Add(BRepBuilderAPI_MakeEdge(c, c->Knot(i), c->Knot(i + 1)).Edge());
  return w.Wire();
}
inline TopoDS_Face face(const TopoDS_Wire &outer, const std::vector<TopoDS_Wire> &holes = {}) {
  BRepBuilderAPI_MakeFace f(gp_Pln(gp::XOY()), outer);
  for (auto &h : holes) f.Add(h);
  return f.Face();
}
/// The wire alone in the plane: open wires, and wires of either sense.
inline TopoDS_Face bare(const std::vector<TopoDS_Wire> &w) {
  BRep_Builder b;
  TopoDS_Face f;
  b.MakeFace(f, new Geom_Plane(gp_Pln(gp::XOY())), Precision::Confusion());
  for (auto &x : w) b.Add(f, x);
  return f;
}

struct Case { std::string name; TopoDS_Shape shape; bool open; };

/// A star of random radii: `bulges` some sides are arcs.
inline std::vector<Side> star(Rng &g, int n, double lo, double hi, double cx, double cy, bool bulges) {
  std::vector<Side> p;
  double phase = g.uniform(0, 6);
  for (int i = 0; i < n; ++i) {
    double a = phase + 2 * M_PI * (i + g.uniform(-0.3, 0.3)) / n, r = g.uniform(lo, hi);
    double u = g.uniform(0, 1);
    p.push_back({cx + r * cos(a), cy + r * sin(a), !bulges || u < 0.4 ? 0. : g.uniform(-0.35, 0.6)});
  }
  return p;
}

inline std::vector<Case> cases(int random) {
  std::vector<Case> r;
  auto add = [&](const std::string &n, const TopoDS_Shape &s, bool open = false) { r.push_back({n, s, open}); };
  for (int n = 3; n <= 8; ++n) add("ngon" + std::to_string(n), face(ngon(n, 10)));
  add("ngon6cw", bare({ngon(6, 10, 0, 0, 0, true)}));
  add("rect", face(chain({{0, 0, 0}, {20, 0, 0}, {20, 8, 0}, {0, 8, 0}}, true)));
  add("rounded", face(chain({{3, 0, 0}, {17, 0, tan(M_PI / 8)}, {20, 3, 0}, {20, 9, tan(M_PI / 8)}, {17, 12, 0}, {3, 12, tan(M_PI / 8)}, {0, 9, 0}, {0, 3, tan(M_PI / 8)}}, true)));
  add("slot", face(chain({{0, 0, 0}, {20, 0, 1}, {20, 8, 0}, {0, 8, 1}}, true)));
  add("lshape", face(chain({{0, 0, 0}, {20, 0, 0}, {20, 6, 0}, {6, 6, 0}, {6, 15, 0}, {0, 15, 0}}, true)));
  add("ushape", face(chain({{0, 0, 0}, {30, 0, 0}, {30, 20, 0}, {24, 20, 0}, {24, 6, 0}, {8, 6, 0}, {8, 20, 0}, {0, 20, 0}}, true)));
  add("dumbbell", face(chain({{0, 0, 0}, {10, 0, 0}, {10, 4, 0}, {20, 4, 0}, {20, 0, 0}, {30, 0, 0}, {30, 10, 0}, {20, 10, 0}, {20, 6, 0}, {10, 6, 0}, {10, 10, 0}, {0, 10, 0}}, true)));
  add("star5", face(chain([] { std::vector<Side> p; for (int i = 0; i < 10; ++i) p.push_back({(i % 2 ? 5 : 12) * cos(M_PI * i / 5), (i % 2 ? 5 : 12) * sin(M_PI * i / 5), 0}); return p; }(), true)));
  add("dshape", face(chain({{0, 0, 0}, {10, 0, 0.8}, {10, 12, 0}, {0, 12, 0}}, true)));
  add("bitten", face(chain({{0, 0, 0}, {20, 0, 0}, {20, 14, -0.6}, {0, 14, 0}}, true)));
  add("lens", face(chain({{0, 0, 0.5}, {16, 0, 0.5}}, true)));
  add("circle", face(circle(7)));
  add("ring", face(circle(10), {circle(4, 0, 0, true)}));
  add("ring-off", face(circle(10), {circle(3, 4, 1, true)}));
  add("square-in-square", face(ngon(4, 20, 0, 0, M_PI / 4), {ngon(4, 6, 0, 0, M_PI / 4, true)}));
  add("square-in-square-turned", face(ngon(4, 20, 0, 0, M_PI / 4), {ngon(4, 6, 1, 2, 0.2, true)}));
  add("circle-in-square", face(ngon(4, 20, 0, 0, M_PI / 4), {circle(5, 2, -1, true)}));
  add("square-in-circle", face(circle(20), {ngon(4, 6, 2, -1, 0.4, true)}));
  add("three-holes", face(chain({{-20, -15, 0}, {25, -12, 0}, {22, 16, 0}, {-18, 14, 0}}, true), {circle(3, -9, -2, true), ngon(5, 4, 5, 3, 0.3, true), ngon(3, 3, 14, -6, 1.1, true)}));
  add("ellipse", face(ellipse(20, 12)));
  add("ellipse-flat", face(ellipse(30, 10)));
  add("ellipse4", face(ellipse(20, 12, 4)));
  add("ellipse3", face(ellipse(20, 12, 3)));
  add("ellipse-turned", face(ellipse(9, 4, 1, 3, 2, 0.7)));
  add("ellipse-hole", face(ellipse(30, 20), {circle(5, 3, 1, true)}));
  std::vector<std::pair<double, double>> sp = {{20, 0}, {14, 9}, {3, 13}, {-9, 14}, {-15, 3}, {-12, -9}, {0, -17}, {11, -9}};
  add("spline", face(spline(sp, true)));
  add("spline-one", face(spline(sp, false)));
  add("spline-wavy", face(spline({{20, 0}, {11, 7}, {9, 19}, {-2, 11}, {-15, 12}, {-9, 1}, {-14, -13}, {1, -8}, {13, -15}}, true)));
  add("half-ellipse", [] { occ::handle<Geom_Ellipse> e = new Geom_Ellipse(gp_Ax2(gp::Origin(), gp::DZ(), gp::DX()), 14, 6); TopoDS_Vertex a = BRepBuilderAPI_MakeVertex(gp_Pnt(14, 0, 0)), b = BRepBuilderAPI_MakeVertex(gp_Pnt(-14, 0, 0)); BRepBuilderAPI_MakeWire w(BRepBuilderAPI_MakeEdge(e, a, b).Edge(), BRepBuilderAPI_MakeEdge(b, a).Edge()); return face(w.Wire()); }());
  add("bezier", [] { NCollection_Array1<gp_Pnt> q(1, 4); q(1) = gp_Pnt(0, 0, 0); q(2) = gp_Pnt(5, -6, 0); q(3) = gp_Pnt(14, -4, 0); q(4) = gp_Pnt(18, 2, 0); TopoDS_Vertex a = BRepBuilderAPI_MakeVertex(q(1)), b = BRepBuilderAPI_MakeVertex(q(4)), c = BRepBuilderAPI_MakeVertex(gp_Pnt(6, 13, 0)); BRepBuilderAPI_MakeWire w(BRepBuilderAPI_MakeEdge(new Geom_BezierCurve(q), a, b).Edge(), BRepBuilderAPI_MakeEdge(b, c).Edge(), BRepBuilderAPI_MakeEdge(c, a).Edge()); return face(w.Wire()); }());
  { gp_Trsf t; t.SetRotation(gp_Ax1(gp_Pnt(1, 2, 3), gp_Dir(1, 2, -1)), 0.8); gp_Trsf m; m.SetTranslation(gp_Vec(4, -5, 6)); add("lshape-placed", face(chain({{0, 0, 0}, {20, 0, 0}, {20, 6, 0}, {6, 6, 0}, {6, 15, 0}, {0, 15, 0}}, true)).Moved(TopLoc_Location(m * t))); add("ellipse-placed", face(ellipse(20, 12)).Moved(TopLoc_Location(m * t))); }
  add("lshape-reversed", face(chain({{0, 0, 0}, {20, 0, 0}, {20, 6, 0}, {6, 6, 0}, {6, 15, 0}, {0, 15, 0}}, true)).Reversed());
  // Open wires.
  add("open-line", bare({chain({{0, 0, 0}, {10, 3, 0}}, false)}), true);
  add("open-arc", bare({chain({{0, 0, 0.5}, {10, 3, 0}}, false)}), true);
  add("open-corner", bare({chain({{0, 0, 0}, {10, 0, 0}, {10, 8, 0}}, false)}), true);
  add("open-zigzag", bare({chain({{0, 0, 0}, {10, 0, 0}, {13, 8, 0}, {22, 7, 0}, {25, -3, 0}}, false)}), true);
  add("open-line-arc-line", bare({chain({{0, 0, 0}, {10, 0, tan(M_PI / 8)}, {14, 4, 0}, {14, 12, 0}}, false)}), true);
  add("open-arc-corner", bare({chain({{0, 0, 0.3}, {10, 0, 0}, {13, 8, -0.4}, {22, 7, 0}}, false)}), true);
  add("open-spline", bare({spline({{0, 0}, {6, 4}, {13, 1}, {20, 6}, {27, 2}}, false, false)}), true);
  add("open-spline-cut", bare({spline({{0, 0}, {6, 4}, {13, 1}, {20, 6}, {27, 2}}, true, false)}), true);

  Rng g(20261225);
  for (int i = 0; i < random; ++i) {
    std::string n = std::to_string(i);
    add("poly" + n, face(chain(star(g, 3 + i % 8, 5, 20, 0, 0, false), true)));
    add("arcs" + n, face(chain(star(g, 3 + i % 7, 8, 20, 0, 0, true), true)));
    { std::vector<std::pair<double, double>> q; for (auto &s : star(g, 5 + i % 6, 10, 20, 0, 0, false)) q.push_back({s.x, s.y}); add("spline" + n, face(spline(q, i % 2))); }
    { auto h = star(g, 3 + i % 4, 2, 5, g.uniform(-3, 3), g.uniform(-3, 3), i % 2); std::vector<Side> back(h.rbegin(), h.rend()); for (size_t k = 0; k < back.size(); ++k) back[k].bulge = -h[(2 * h.size() - 2 - k) % h.size()].bulge; add("hole" + n, face(chain(star(g, 4 + i % 5, 14, 22, 0, 0, i % 3 == 0), true), {chain(back, true)})); }
    { auto o = star(g, 3 + i % 5, 5, 20, 0, 0, i % 2); add("open" + n, bare({chain(o, false)}), true); }
    add("ell" + n, face(ellipse(g.uniform(8, 20), g.uniform(2, 8), 1 + i % 4, 0, 0, g.uniform(0, 3))));
  }
  return r;
}
}  // namespace o2d
