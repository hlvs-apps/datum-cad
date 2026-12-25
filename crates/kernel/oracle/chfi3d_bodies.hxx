// Bodies for the walk of ChFi3d along a contour, and a process of its own for each case.
#pragma once
#include "chfi3d_common.hxx"

#include <GeomAPI_Interpolate.hxx>
#include <Geom_BezierSurface.hxx>
#include <csignal>
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>

namespace cf {
inline TopoDS_Wire section(double x, const std::vector<std::pair<double, double>> &yz) {
  BRepBuilderAPI_MakePolygon p;
  for (auto &q : yz) p.Add(gp_Pnt(x, q.first, q.second));
  p.Close();
  return p.Wire();
}
/// The part of `s` below a plane through (0, 0, z) that leans by `a` about an axis with the direction `d` in the plane XY.
inline TopoDS_Shape below(const TopoDS_Shape &s, double z, double a, const gp_Dir &d) {
  gp_Trsf t;
  t.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), d), a);
  gp_Trsf u;
  u.SetTranslation(gp_Vec(0, 0, z));
  return cut(s, box(-60, -60, 0, 120, 120, 90).Moved(TopLoc_Location(u * t)));
}
inline TopoDS_Shape splinePrism(double h) {
  NCollection_HArray1<gp_Pnt> *q = new NCollection_HArray1<gp_Pnt>(1, 5);
  occ::handle<NCollection_HArray1<gp_Pnt>> h1(q);
  const double Y[5] = {8, 12, 7, 11, 9};
  for (int i = 0; i < 5; ++i) q->SetValue(i + 1, gp_Pnt(6. * i, Y[i], 0));
  GeomAPI_Interpolate in(h1, false, 1.e-7);
  in.Perform();
  BRepBuilderAPI_MakeWire w;
  w.Add(BRepBuilderAPI_MakeEdge(in.Curve()).Edge());
  w.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(24, 9, 0), gp_Pnt(28, -3, 0)).Edge());
  w.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(28, -3, 0), gp_Pnt(-5, 0, 0)).Edge());
  w.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(-5, 0, 0), gp_Pnt(0, 8, 0)).Edge());
  return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(w.Wire()).Face(), gp_Vec(0, 0, h)).Shape();
}

/// Bodies for the parts of the walk that those of `allBodies` do not reach: contours that end at a slanted face, faces that
/// touch at one end of their edge, faces narrower than the fillet, borders that the fillet has to follow.
inline std::vector<Body> walkBodies() {
  auto wedgeCyl = [](double turn) {
    return cut(below(cyl(0, 0, 0, 10, 40), 25, 0.5, gp_Dir(1, 0, 0)), box(3, -30, -1, 30, 60, 90).Moved(TopLoc_Location([=] {
                 gp_Trsf t;
                 t.SetRotation(gp_Ax1(gp_Pnt(3, 0, 0), gp_Dir(0, 0, 1)), turn);
                 return t;
               }())));
  };
  auto taper = [](double r) { return fillet(loft({square(0, 14), square(20, 17)}, true, true), r, {1, 3, 5, 7}); };
  std::vector<std::pair<const char *, std::function<TopoDS_Shape()>>> ms = {
      {"skew_half", [=] { return wedgeCyl(0); }},
      {"skew_acute", [=] { return wedgeCyl(0.6); }},
      {"skew_obtuse", [=] { return wedgeCyl(-0.7); }},
      {"spline_skew", [] { return below(splinePrism(30), 14, 0.35, gp_Dir(0.3, 1, 0)); }},
      {"spline_flat", [] { return splinePrism(12); }},
      {"twist", [] { return loft({section(0, {{-5, -5}, {5, -5}, {5, 0}, {0, 0}, {-5, 0}}), section(12, {{-5, -5}, {5, -5}, {5, 5}, {0, 0}, {-5, 0}})}, true, true); }},
      {"twist_down", [] { return loft({section(0, {{-5, -5}, {5, -5}, {5, 0}, {0, 0}, {-5, 0}}), section(12, {{-5, -5}, {5, -5}, {5, -4}, {0, 0}, {-5, 0}})}, true, true); }},
      {"narrow_taper", [=] { return taper(8); }},
      {"narrow_box", [] { return fillet(below(box(-10, -8, 0, 20, 16, 30), 18, 0.3, gp_Dir(1, 0.4, 0)), 6.5, {1, 3, 5, 7}); }},
      {"cone_skew", [] { return below(cut(BRepPrimAPI_MakeCone(10, 4, 30).Shape(), box(2, -30, -1, 30, 60, 90)), 15, 0.4, gp_Dir(1, 0, 0)); }},
      {"ledge", [] { return fuse(below(cyl(0, 0, 0, 10, 40), 20, 0.3, gp_Dir(1, 0, 0)), box(-12, -12, 0, 24, 24, 15)); }},
      {"step_cyl", [] { return fuse(cyl(0, 0, 0, 10, 12), cyl(1.2, 0, 11, 8, 10)); }},
      {"thin_rib", [] { return below(fuse(box(-20, -15, 0, 40, 30, 5), box(-20, -1.2, 4, 40, 2.4, 20)), 17, 0.2, gp_Dir(0, 1, 0)); }},
      {"pipe_boss", [] { return fuse(cyl(-20, 0, 0, 8, 40, gp_Dir(1, 0, 0)), cyl(0, 2, 0, 5, 20)); }},
      {"pipe_equal", [] { return fuse(cyl(-20, 0, 0, 6, 40, gp_Dir(1, 0, 0)), cyl(0, 0, 0, 6, 20)); }},
      {"skew_hole", [] { return cut(box(-15, -15, 0, 30, 30, 8), cyl(0, -6, -10, 5, 40, gp_Dir(0, 0.4, 1))); }},
      {"skew_hole_edge", [] { return cut(box(-15, -15, 0, 30, 30, 8), cyl(0, -14, -10, 5, 40, gp_Dir(0, 0.4, 1))); }},
      {"spline_open", [] { return withoutFaces(below(splinePrism(30), 14, 0.35, gp_Dir(0.3, 1, 0)), {1, 3}); }},
      {"wedge_top", [] { return prism({{0, 0, 0}, {30, 0, 0}, {30, 1, 0}, {0, 8, 0}}, gp_Vec(0, 0, 10)); }},
      {"wedge_mid", [] { return prism({{0, 0, 0}, {30, 0, 0}, {30, 1, 0}, {15, 8, 0}, {0, 1, 0}}, gp_Vec(0, 3, 10)); }},
      {"wedge_spline", [] { return below(cut(splinePrism(30), prism({{-9, 20, -1}, {40, 20, -1}, {40, 7, -1}, {-9, 11, -1}}, gp_Vec(0, 0, 60))), 14, 0.35, gp_Dir(0.3, 1, 0)); }},
      {"strip", [] { return fillet(box(0, 0, 0, 30, 20, 10), 9, {12}); }},
      {"strips", [] { return fillet(below(box(0, 0, 0, 30, 20, 40), 10, 0.2, gp_Dir(1, 0, 0)), 5, {1, 3, 5, 7}); }},
      {"bitten_open", [] {
         TopoDS_Shape s = cut(box(0, 0, 0, 30, 20, 10), BRepPrimAPI_MakeSphere(gp_Pnt(29, 1.5, 8), 6).Shape());
         IMap m;
         TopExp::MapShapes(s, TopAbs_FACE, m);
         std::vector<int> out;
         for (int i = 1; i <= m.Extent(); ++i)
           if (BRepAdaptor_Surface(TopoDS::Face(m(i))).GetType() == GeomAbs_Sphere) out.push_back(i);
         return withoutFaces(s, out);
       }},
      {"twist_open", [] { return withoutFaces(loft({section(0, {{-5, -5}, {5, -5}, {5, 0}, {0, 0}, {-5, 0}}), section(12, {{-5, -5}, {5, -5}, {5, 5}, {0, 0}, {-5, 0}})}, true, true), {6, 7}); }},
      {"twist_down_open", [] { return withoutFaces(loft({section(0, {{-5, -5}, {5, -5}, {5, 0}, {0, 0}, {-5, 0}}), section(12, {{-5, -5}, {5, -5}, {5, -4}, {0, 0}, {-5, 0}})}, true, true), {6, 7}); }},
      {"bezier_dome", [] {
         const double Z[4][4] = {{4, 6, 7, 5}, {6, 14, 12, 7}, {5, 13, 16, 8}, {3, 6, 8, 6}};
         NCollection_Array2<gp_Pnt> q(1, 4, 1, 4);
         for (int i = 0; i < 4; ++i)
           for (int j = 0; j < 4; ++j) q(i + 1, j + 1) = gp_Pnt(20. * i / 3, 20. * j / 3, Z[i][j]);
         occ::handle<Geom_BezierSurface> f = new Geom_BezierSurface(q);
         TopoDS_Shape column = BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(f, 1e-9).Face(), gp_Vec(0, 0, -40)).Shape();
         return BRepAlgoAPI_Common(column, box(-1, -1, 0, 22, 22, 41)).Shape();
       }},
      // A sharp seam: one face on both sides of the edge, which ends at closed edges.
      {"teardrop", [] {
         occ::handle<NCollection_HArray1<gp_Pnt>> q = new NCollection_HArray1<gp_Pnt>(1, 6);
         const double X[6][2] = {{0, 0}, {8, -5}, {14, -3}, {14, 4}, {7, 6}, {0, 0}};
         for (int i = 0; i < 6; ++i) q->SetValue(i + 1, gp_Pnt(X[i][0], X[i][1], 0));
         GeomAPI_Interpolate in(q, false, 1.e-7);
         in.Perform();
         return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(in.Curve()).Edge()).Wire()).Face(), gp_Vec(0, 1, 15)).Shape();
       }},
      // More solids and shells than one, and so many that the order of OCCT's hash map shows.
      {"boxes", [] {
         BRep_Builder B;
         TopoDS_Compound c;
         B.MakeCompound(c);
         B.Add(c, box(0, 0, 0, 10, 10, 10));
         B.Add(c, withoutFaces(box(20, 0, 0, 10, 10, 10), {2}));
         B.Add(c, cyl(40, 0, 0, 5, 10));
         return c;
       }},
      {"boxes_many", [] {
         BRep_Builder B;
         TopoDS_Compound c;
         B.MakeCompound(c);
         for (int i = 0; i < 22; ++i) B.Add(c, box(20 * i, 0, 0, 10, 10 + i, 10));
         return c;
       }},
  };
  std::vector<Body> r;
  for (auto &m : ms) {
    Body b;
    b.name = m.first;
    try {
      b.s = roundTrip(m.second(), b.text);
    } catch (const Standard_Failure &e) {
      std::fprintf(stderr, "%s: %s\n", m.first, e.what());
      std::exit(1);
    }
    r.push_back(b);
  }
  return r;
}

/// What `f` writes, from a process of its own: OCCT reads through null handles on some of the contours. It gets a minute, or
/// `cpu` seconds of processor time.
template <class F> std::string apart(F &&f, int cpu = 0) {
  int fd[2];
  if (pipe(fd) != 0) std::abort();
  pid_t pid = fork();
  if (pid == 0) {
    close(fd[0]);
    alarm(cpu ? 600 : 60);
    if (cpu) {
      rlimit l{(rlim_t)cpu, (rlim_t)cpu + 5};
      setrlimit(RLIMIT_CPU, &l);
    }
    L o;
    o.t(f);
    for (size_t i = 0; i < o.s.size();) {
      ssize_t n = write(fd[1], o.s.data() + i, o.s.size() - i);
      if (n <= 0) break;
      i += n;
    }
    _exit(0);
  }
  close(fd[1]);
  std::string r;
  char b[65536];
  for (ssize_t n; (n = read(fd[0], b, sizeof b)) > 0;) r.append(b, n);
  close(fd[0]);
  int status;
  waitpid(pid, &status, 0);
  return status == 0 ? r : WIFSIGNALED(status) && (WTERMSIG(status) == SIGALRM || WTERMSIG(status) == SIGXCPU) ? "[\"hangs\"]" : "[\"crash\"]";
}
}  // namespace cf
