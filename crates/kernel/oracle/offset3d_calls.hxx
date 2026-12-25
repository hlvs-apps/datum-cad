// Calls of single functions of the 3D offset: a case has "q" the function, "in" a compound with its arguments in
// BRepTools' text, "a" and "i" numbers, "out" a compound with the arguments again and the results, "v" what else comes
// out. The oracles that include this take one argument: every how many cases one is written.
#pragma once
#include "offset3d_common.hxx"
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepOffset_Offset.hxx>
#include <GeomAPI_PointsToBSpline.hxx>
#include <Geom_OffsetSurface.hxx>
#include <cstdlib>
#include <sys/wait.h>
#include <unistd.h>

using namespace o3;
using Names = std::vector<TopoDS_Shape>;

static int every = 1, counter = 0;
static std::string only;  // the functions to write, with a blank after each; all when empty
static oracle::Out out;
static oracle::Rng rng(20261226);

/// Reads the arguments back from their text and calls `f` with them. `f` gives the shapes to write.
static void run(const std::string &q, const std::string &name, const Names &args, const std::vector<double> &a, const std::vector<int> &i,
                const std::function<Names(const Names &, std::vector<double> &)> &f) {
  if (!only.empty() && only.find(q + " ") == std::string::npos) return;
  if (counter++ % every != 0) return;
  List l;
  for (auto &s : args) l.Append(s);
  std::string in;
  TopoDS_Shape c = roundTrip(compound(l), in);
  Names back;
  for (TopoDS_Iterator it(c); it.More(); it.Next()) back.push_back(it.Value());
  // In a process of its own: OCCT writes past the end of arrays or goes on for ever in a few cases, which are left out.
  int fd[2];
  if (pipe(fd) != 0) std::abort();
  std::cout.flush();
  pid_t child = fork();
  if (child == 0) {
    alarm(20);
    std::vector<double> v;
    std::string res = "\"x\"";
    try {
      Names o = f(back, v);
      List lo;
      for (auto &s : o) lo.Append(s);
      res = jstr(text(compound(lo)));
    } catch (const Standard_Failure &) {
      v.clear();
    }
    res = ",\"out\":" + res + ",\"v\":" + oracle::arr(v);
    for (size_t n = 0; n < res.size();) {
      ssize_t w = write(fd[1], res.data() + n, res.size() - n);
      if (w <= 0) _exit(1);
      n += size_t(w);
    }
    _exit(0);
  }
  close(fd[1]);
  std::string res;
  char buf[65536];
  for (ssize_t n; (n = read(fd[0], buf, sizeof buf)) > 0;) res.append(buf, size_t(n));
  close(fd[0]);
  int status = 0;
  waitpid(child, &status, 0);
  if (status != 0) {
    std::cerr << "OCCT crashes: " << q << " " << name << "\n";
    return;
  }
  out.case_("{\"q\":" + jstr(q) + ",\"name\":" + jstr(name) + ",\"in\":" + jstr(in) + ",\"a\":" + oracle::arr(a) + ",\"i\":" + iarr(i) + res + "}");
}

static TopoDS_Shape splinePrism(bool closed, const gp_Vec &v) {
  NCollection_Array1<gp_Pnt> p(1, 7);
  for (int i = 1; i <= 7; ++i) p(i) = gp_Pnt(4 * i, 3 * std::sin(1.3 * i), 0);
  occ::handle<Geom_BSplineCurve> c = GeomAPI_PointsToBSpline(p).Curve();
  TopoDS_Edge e = BRepBuilderAPI_MakeEdge(c).Edge();
  if (!closed) return BRepPrimAPI_MakePrism(e, v).Shape();
  BRepBuilderAPI_MakeWire w(e);
  TopoDS_Vertex a, b;
  TopExp::Vertices(e, a, b);
  TopoDS_Vertex q = BRepBuilderAPI_MakeVertex(gp_Pnt(14, 16, 0));
  w.Add(BRepBuilderAPI_MakeEdge(b, q).Edge());
  w.Add(BRepBuilderAPI_MakeEdge(q, a).Edge());
  return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(w.Wire()).Face(), v).Shape();
}
static TopoDS_Shape splineRevol(bool apex, double angle) {
  NCollection_Array1<gp_Pnt> p(1, 5);
  for (int i = 1; i <= 5; ++i) p(i) = gp_Pnt(apex && i == 1 ? 0 : 3 + std::sin(1.0 * i), 0, 3 * i);
  occ::handle<Geom_BSplineCurve> c = GeomAPI_PointsToBSpline(p).Curve();
  return BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeEdge(c).Edge(), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), angle).Shape();
}
static TopoDS_Shape splineFace(int k) {
  Rng r(31 + k);
  return BRepBuilderAPI_MakeFace(bsurf(r), 1e-7).Face();
}

static std::vector<Body> allBodies() {
  std::vector<Body> r = bodies();
  auto add = [&](const char *name, const TopoDS_Shape &s) {
    Body b;
    b.name = name;
    b.s = roundTrip(s, b.text);
    r.push_back(b);
  };
  add("spline_prism", splinePrism(true, gp_Vec(0, 0, 9)));
  add("spline_prism_slanted", splinePrism(true, gp_Vec(2, 1, 9)));
  add("spline_wall", splinePrism(false, gp_Vec(0, 0, 9)));
  add("spline_revolved", splineRevol(false, 2 * M_PI));
  add("spline_revolved_part", splineRevol(false, 2.5));
  add("spline_revolved_apex", splineRevol(true, 2 * M_PI));
  add("spline_revolved_apex_part", splineRevol(true, 2));
  add("spline_face_1", splineFace(1));
  add("spline_face_2", splineFace(2));
  add("spline_face_3", splineFace(3));
  return r;
}

/// GeomLib::ExtendSurfByLength raises the degree of a B-spline surface of degree 1 in place, and with it the surface of
/// the argument. The port leaves the argument alone: such faces are not compared after the call.
static bool changedInPlace(const TopoDS_Face &f) {
  TopLoc_Location l;
  occ::handle<Geom_Surface> s = BRep_Tool::Surface(f, l);
  if (occ::handle<Geom_OffsetSurface> o = occ::down_cast<Geom_OffsetSurface>(s); !o.IsNull()) s = o->BasisSurface();
  occ::handle<Geom_BSplineSurface> b = occ::down_cast<Geom_BSplineSurface>(s);
  return !b.IsNull() && (b->UDegree() < 2 || b->VDegree() < 2);
}

/// Whether OCCT gets through the call.
static bool survives(const std::function<void()> &f) {
  pid_t child = fork();
  if (child == 0) {
    alarm(20);
    try { f(); } catch (const Standard_Failure &) { _exit(2); }
    _exit(0);
  }
  int status = 0;
  waitpid(child, &status, 0);
  return status == 0;
}

static TopoDS_Face offsetFace(const TopoDS_Face &f, double d) { return BRepOffset_Offset(f, d).Face(); }
