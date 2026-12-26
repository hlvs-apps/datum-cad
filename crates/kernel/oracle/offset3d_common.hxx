// The bodies the oracles of the 3D offset work on. Every body is written as .brep text and read back before it is used,
// so that both sides start from the same bits.
#pragma once
#include "badapt_common.hxx"

#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_NurbsConvert.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <TopExp.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <functional>

namespace o3 {
using namespace ba;
using List = NCollection_List<TopoDS_Shape>;
using IMap = NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher>;

struct Body {
  std::string name, text;
  TopoDS_Shape s;
};

inline TopoDS_Face polygon(const std::vector<gp_Pnt> &p) {
  BRepBuilderAPI_MakePolygon w;
  for (auto &x : p) w.Add(x);
  w.Close();
  return BRepBuilderAPI_MakeFace(w.Wire()).Face();
}
inline TopoDS_Shape prism(const std::vector<gp_Pnt> &p, const gp_Vec &v) { return BRepPrimAPI_MakePrism(polygon(p), v).Shape(); }
inline TopoDS_Shape box(double x, double y, double z, double a, double b, double c) { return BRepPrimAPI_MakeBox(gp_Pnt(x, y, z), a, b, c).Shape(); }
inline TopoDS_Shape cyl(double x, double y, double z, double r, double h, gp_Dir d = gp_Dir(0, 0, 1)) { return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, y, z), d), r, h).Shape(); }
inline TopoDS_Shape fuse(const TopoDS_Shape &a, const TopoDS_Shape &b) {
  ShapeUpgrade_UnifySameDomain u(BRepAlgoAPI_Fuse(a, b).Shape());
  u.Build();
  return u.Shape();
}
inline TopoDS_Shape cut(const TopoDS_Shape &a, const TopoDS_Shape &b) { return BRepAlgoAPI_Cut(a, b).Shape(); }
inline TopoDS_Edge edge(const TopoDS_Shape &s, int i) {
  IMap m;
  TopExp::MapShapes(s, TopAbs_EDGE, m);
  return TopoDS::Edge(m(i));
}
inline TopoDS_Shape face(const TopoDS_Shape &s, int i) {
  IMap m;
  TopExp::MapShapes(s, TopAbs_FACE, m);
  return m(i);
}
inline TopoDS_Shape fillet(const TopoDS_Shape &s, double r, const std::vector<int> &es) {
  BRepFilletAPI_MakeFillet f(s);
  for (int i : es) f.Add(r, edge(s, i));
  return f.Shape();
}
inline TopoDS_Shape filletAll(const TopoDS_Shape &s, double r) {
  BRepFilletAPI_MakeFillet f(s);
  IMap m;
  TopExp::MapShapes(s, TopAbs_EDGE, m);
  for (int i = 1; i <= m.Extent(); ++i) f.Add(r, TopoDS::Edge(m(i)));
  return f.Shape();
}
inline TopoDS_Shape chamfer(const TopoDS_Shape &s, double d, const std::vector<int> &es) {
  BRepFilletAPI_MakeChamfer f(s);
  for (int i : es) f.Add(d, edge(s, i));
  return f.Shape();
}
inline TopoDS_Shape moved(const TopoDS_Shape &s, double x, double y, double z, double a = 0) {
  gp_Trsf t, r;
  r.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(1, 2, 3)), a);
  t.SetTranslation(gp_Vec(x, y, z));
  return s.Moved(TopLoc_Location(t * r));
}
inline TopoDS_Shape nurbs(const TopoDS_Shape &s) { return BRepBuilderAPI_NurbsConvert(s, true).Shape(); }
inline TopoDS_Wire circle(double z, double r, double x = 0) {
  return BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(x, 0, z), gp_Dir(0, 0, 1)), r)).Edge()).Wire();
}
inline TopoDS_Wire square(double z, double a, double turn = 0) {
  BRepBuilderAPI_MakePolygon p;
  for (int i = 0; i < 4; ++i) p.Add(gp_Pnt(a * std::cos(turn + i * M_PI / 2), a * std::sin(turn + i * M_PI / 2), z));
  p.Close();
  return p.Wire();
}
inline TopoDS_Shape loft(const std::vector<TopoDS_Wire> &w, bool solid, bool ruled) {
  BRepOffsetAPI_ThruSections t(solid, ruled);
  for (auto &x : w) t.AddWire(x);
  t.Build();
  return t.Shape();
}
inline TopoDS_Shape withoutFaces(const TopoDS_Shape &s, const std::vector<int> &out) {
  IMap m;
  TopExp::MapShapes(s, TopAbs_FACE, m);
  BRep_Builder B;
  TopoDS_Shell sh;
  B.MakeShell(sh);
  for (int i = 1; i <= m.Extent(); ++i)
    if (std::find(out.begin(), out.end(), i) == out.end()) B.Add(sh, m(i));
  return sh;
}
/// Three faces that meet at one edge, and two boxes that touch at an edge.
inline TopoDS_Shape manyAtEdge() {
  TopoDS_Edge e = BRepBuilderAPI_MakeEdge(gp_Pnt(0, 0, 0), gp_Pnt(0, 0, 10)).Edge();
  BRep_Builder B;
  TopoDS_Compound c;
  B.MakeCompound(c);
  for (int i = 0; i < 3; ++i) {
    double a = i * 2.0;
    B.Add(c, BRepPrimAPI_MakePrism(e, gp_Vec(5 * std::cos(a), 5 * std::sin(a), 0)).Shape());
  }
  return c;
}

inline std::vector<std::pair<const char *, std::function<TopoDS_Shape()>>> makers() {
  auto L = [] { return prism({{0, 0, 0}, {20, 0, 0}, {20, 10, 0}, {10, 10, 0}, {10, 20, 0}, {0, 20, 0}}, gp_Vec(0, 0, 8)); };
  return {
      {"box", [] { return box(0, 0, 0, 10, 20, 30); }},
      {"box_moved", [] { return moved(box(0, 0, 0, 10, 20, 30), 3, 4, 5, 0.7); }},
      {"box_reversed", [] { return box(0, 0, 0, 10, 20, 30).Reversed(); }},
      {"l_prism", L},
      {"u_prism", [] { return prism({{0, 0, 0}, {30, 0, 0}, {30, 20, 0}, {20, 20, 0}, {20, 5, 0}, {10, 5, 0}, {10, 20, 0}, {0, 20, 0}}, gp_Vec(0, 0, 8)); }},
      {"wedge", [] { return prism({{0, 0, 0}, {20, 0, 0}, {3, 12, 0}}, gp_Vec(1, 2, 15)); }},
      {"cylinder", [] { return cyl(0, 0, 0, 5, 12); }},
      {"cone", [] { return BRepPrimAPI_MakeCone(6, 2, 9).Shape(); }},
      {"cone_apex", [] { return BRepPrimAPI_MakeCone(6, 0, 9).Shape(); }},
      {"sphere", [] { return BRepPrimAPI_MakeSphere(7).Shape(); }},
      {"half_sphere", [] { return BRepPrimAPI_MakeSphere(7, 0, M_PI / 2).Shape(); }},
      {"torus", [] { return BRepPrimAPI_MakeTorus(10, 3).Shape(); }},
      {"half_torus", [] { return BRepPrimAPI_MakeTorus(10, 3, M_PI).Shape(); }},
      {"box_hole", [] { return cut(box(0, 0, 0, 20, 20, 10), cyl(10, 10, -1, 4, 12)); }},
      {"box_pocket", [] { return cut(box(0, 0, 0, 20, 20, 10), cyl(10, 10, 4, 4, 12)); }},
      {"box_boss", [] { return fuse(box(0, 0, 0, 20, 20, 10), cyl(10, 10, 5, 4, 12)); }},
      {"slot", [] { return cut(cyl(0, 0, 0, 10, 10), box(-2, -20, 5, 4, 40, 10)); }},
      {"cross_cylinders", [] { return fuse(cyl(0, 0, -15, 5, 30), cyl(-15, 0, 0, 3, 30, gp_Dir(1, 0, 0))); }},
      {"box_fillet_one", [] { return fillet(box(0, 0, 0, 10, 20, 30), 2, {1}); }},
      {"box_fillet_all", [] { return filletAll(box(0, 0, 0, 10, 20, 30), 2); }},
      {"l_fillet", [L] { return fillet(L(), 1.5, {1, 2, 3, 4}); }},
      {"box_chamfer", [] { return chamfer(box(0, 0, 0, 10, 20, 30), 2, {1, 5, 9}); }},
      {"cylinder_fillet", [] { return fillet(cyl(0, 0, 0, 5, 12), 1, {1}); }},
      {"loft_smooth", [] { return loft({circle(0, 5), circle(6, 8), circle(12, 4, 1)}, true, false); }},
      {"loft_ruled", [] { return loft({square(0, 5), square(6, 8, 0.3), square(12, 4)}, true, true); }},
      {"loft_square_smooth", [] { return loft({square(0, 5), square(6, 8, 0.3), square(12, 4)}, true, false); }},
      {"box_nurbs", [] { return nurbs(box(0, 0, 0, 10, 20, 30)); }},
      {"fillet_nurbs", [] { return nurbs(fillet(box(0, 0, 0, 10, 20, 30), 2, {1, 2})); }},
      {"cylinder_nurbs", [] { return nurbs(cyl(0, 0, 0, 5, 12)); }},
      {"box_open", [] { return withoutFaces(box(0, 0, 0, 10, 20, 30), {6}); }},
      {"l_open", [L] { return withoutFaces(L(), {1, 8}); }},
      {"cylinder_open", [] { return withoutFaces(cyl(0, 0, 0, 5, 12), {2}); }},
      {"single_face", [] { return polygon({{0, 0, 0}, {10, 0, 0}, {10, 10, 0}, {0, 10, 0}}); }},
      {"revolved", [] { return BRepPrimAPI_MakeRevol(polygon({{4, 0, 0}, {10, 0, 0}, {8, 0, 6}, {5, 0, 9}}), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 4.0).Shape(); }},
      {"many_at_edge", manyAtEdge},
      {"tangent_plates", [] { return BRepAlgoAPI_Fuse(box(0, 0, 0, 10, 10, 5), box(10, 0, 0, 10, 10, 5)).Shape(); }},
      {"round_box", [] { return fuse(box(0, 0, 0, 10, 10, 5), cyl(10, 5, 0, 5, 5)); }},
  };
}

inline std::vector<Body> bodies() {
  std::vector<Body> r;
  for (auto &m : makers()) {
    Body b;
    b.name = m.first;
    b.s = roundTrip(m.second(), b.text);
    r.push_back(b);
  }
  return r;
}

/// More bodies with a free border.
inline std::vector<Body> openBodies() {
  std::vector<std::pair<const char *, TopoDS_Shape>> l = {
      {"open_fillet", withoutFaces(fillet(box(0, 0, 0, 10, 20, 30), 2, {1, 2}), {3, 4})},
      {"open_loft", loft({circle(0, 5), circle(6, 8), circle(12, 4, 1)}, false, false)},
      {"open_loft_square", loft({square(0, 5), square(6, 8, 0.3), square(12, 4)}, false, false)},
      {"cylinder_side", withoutFaces(cyl(0, 0, 0, 5, 12), {2, 3})},
      {"half_cylinder_side", withoutFaces(BRepPrimAPI_MakeCylinder(5, 12, M_PI).Shape(), {2, 3, 4, 5})},
      {"cone_side", withoutFaces(BRepPrimAPI_MakeCone(6, 2, 9).Shape(), {2, 3})},
      {"sphere_cap", withoutFaces(BRepPrimAPI_MakeSphere(7, 0.3, M_PI / 2).Shape(), {2})},
      {"sphere_patch", BRepBuilderAPI_MakeFace(gp_Sphere(gp_Ax3(), 7), 0.2, 1.4, -0.5, 0.8).Face()},
      {"torus_patch", moved(BRepBuilderAPI_MakeFace(gp_Torus(gp_Ax3(), 10, 3), 0.2, 1.4, -0.5, 0.8).Face(), 1, 2, 3, 0.4)},
      {"nurbs_patch", nurbs(BRepBuilderAPI_MakeFace(gp_Torus(gp_Ax3(), 10, 3), 0.2, 1.4, -0.5, 0.8).Face())},
      {"ring", BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeFace(circle(0, 8), true).Face(), TopoDS::Wire(circle(0, 3).Reversed())).Shape()},
  };
  std::vector<Body> r;
  for (auto &m : l) {
    Body b;
    b.name = m.first;
    b.s = roundTrip(m.second, b.text);
    r.push_back(b);
  }
  return r;
}

/// Shapes by their place in the list of all shapes of a body: 4 * index + orientation; -1 for a null shape, -2 for one
/// that is not there.
struct Index {
  IMap m;
  explicit Index(const TopoDS_Shape &s) { TopExp::MapShapes(s, m); }
  int of(const TopoDS_Shape &s) const {
    if (s.IsNull()) return -1;
    int i = m.FindIndex(s);
    return i == 0 ? -2 : 4 * i + int(s.Orientation());
  }
  std::string list(const List &l) const {
    std::vector<int> v;
    for (List::Iterator it(l); it.More(); it.Next()) v.push_back(of(it.Value()));
    return iarr(v);
  }
};
inline std::string text(const TopoDS_Shape &s) {
  if (s.IsNull()) return "";
  std::ostringstream os;
  BRepTools::Write(s, os, false, false, TopTools_FormatVersion_VERSION_3);
  return os.str();
}
inline TopoDS_Shape fromText(const std::string &t) {
  TopoDS_Shape s;
  std::istringstream is(t);
  BRep_Builder B;
  BRepTools::Read(s, is, B);
  return s;
}
inline TopoDS_Shape compound(const List &l) {
  BRep_Builder B;
  TopoDS_Compound c;
  B.MakeCompound(c);
  for (List::Iterator it(l); it.More(); it.Next()) B.Add(c, it.Value());
  return c;
}
}  // namespace o3

#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>
namespace o3 {
/// The text f gives, made in a process of its own: "crash" where OCCT ends it, does not come to an end or takes all memory.
/// APART=<number> gives it other seconds of computing than 4.
inline std::string apart(const std::function<std::string()> &f) {
  int p[2];
  if (pipe(p) != 0) return "\"crash\"";
  std::fflush(stdout);
  pid_t pid = fork();
  if (pid == 0) {
    close(p[0]);
    const char *given = std::getenv("APART");
    const rlim_t most = given ? rlim_t(std::atoi(given)) : 4;
    rlimit seconds{most, most}, bytes{rlim_t(6) << 30, rlim_t(6) << 30};
    setrlimit(RLIMIT_CPU, &seconds);
    setrlimit(RLIMIT_AS, &bytes);
    std::string s = f();
    size_t at = 0;
    while (at < s.size()) {
      ssize_t n = write(p[1], s.data() + at, s.size() - at);
      if (n <= 0) break;
      at += size_t(n);
    }
    _exit(0);
  }
  close(p[1]);
  std::string s;
  char buf[65536];
  ssize_t n;
  while ((n = read(p[0], buf, sizeof buf)) > 0) s.append(buf, size_t(n));
  close(p[0]);
  int status = 0;
  waitpid(pid, &status, 0);
  return WIFEXITED(status) && !s.empty() ? s : "\"crash\"";
}
}  // namespace o3
