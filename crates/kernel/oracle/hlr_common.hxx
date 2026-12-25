// The bodies and views of the hlr_* oracles. Every body goes through BRepTools' text once before it is used, so that
// the test, which reads the same text, works on the same numbers.
#pragma once
#include "oracle.hxx"
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepOffsetAPI_MakePipe.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRepPrimAPI_MakeWedge.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <GeomAPI_PointsToBSpline.hxx>
#include <Geom_BSplineCurve.hxx>
#include <HLRAlgo_Projector.hxx>
#include <NCollection_HArray1.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <gp_Ax2.hxx>
#include <gp_Elips.hxx>
#include <sstream>

namespace hlr {
struct Body { std::string name; TopoDS_Shape shape; std::string text; };

inline Body body(const std::string& name, const TopoDS_Shape& s) {
  std::ostringstream o;
  BRepTools::Write(s, o, false, false, TopTools_FormatVersion_VERSION_3);
  Body b{name, TopoDS_Shape(), o.str()};
  std::istringstream i(b.text);
  BRep_Builder bb;
  BRepTools::Read(b.shape, i, bb);
  return b;
}
inline std::string quoted(const std::string& t) {
  std::string s = "\"";
  for (char c : t) { if (c == '\n') s += "\\n"; else if (c == '"' || c == '\\') { s += '\\'; s += c; } else s += c; }
  return s + "\"";
}
inline TopoDS_Shape moved(const TopoDS_Shape& s, gp_Dir axis, double deg, gp_Vec by = gp_Vec(0, 0, 0)) {
  gp_Trsf r, t;
  r.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), axis), deg * M_PI / 180);
  t.SetTranslation(by);
  return BRepBuilderAPI_Transform(s, t * r, true).Shape();
}
inline TopoDS_Face polygon(std::initializer_list<gp_Pnt> pts) {
  BRepBuilderAPI_MakePolygon p;
  for (const gp_Pnt& q : pts) p.Add(q);
  p.Close();
  return BRepBuilderAPI_MakeFace(p.Wire());
}
inline occ::handle<Geom_BSplineCurve> spline(std::initializer_list<gp_Pnt> pts, bool closed) {
  occ::handle<NCollection_HArray1<gp_Pnt>> a = new NCollection_HArray1<gp_Pnt>(1, (int)pts.size());
  int i = 1;
  for (const gp_Pnt& q : pts) a->SetValue(i++, q);
  GeomAPI_Interpolate ip(a, closed, 1e-7);
  ip.Perform();
  return ip.Curve();
}
inline TopoDS_Shape round_all(const TopoDS_Shape& s, double r) {
  BRepFilletAPI_MakeFillet f(s);
  for (TopExp_Explorer e(s, TopAbs_EDGE); e.More(); e.Next()) f.Add(r, TopoDS::Edge(e.Current()));
  return f.Shape();
}
inline TopoDS_Face spline_face() {
  occ::handle<Geom_BSplineCurve> c = spline({{20, 0, 0}, {14, 9, 0}, {3, 13, 0}, {-9, 14, 0}, {-15, 3, 0}, {-12, -9, 0}, {0, -17, 0}, {11, -9, 0}}, true);
  return BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(c)).Wire());
}
inline TopoDS_Wire ring(double z, double rx, double ry) {
  gp_Ax2 a(gp_Pnt(0, 0, z), gp_Dir(0, 0, 1));
  if (rx == ry) return BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(a, rx)));
  return BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Elips(a, rx, ry)));
}
inline TopoDS_Shape turned_spline() {
  occ::handle<Geom_BSplineCurve> c = spline({{6, 0, 0}, {8, 0, 4}, {5, 0, 9}, {7, 0, 14}, {4, 0, 18}}, false);
  BRepBuilderAPI_MakeWire w;
  w.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(0, 0, 0), gp_Pnt(6, 0, 0)));
  w.Add(BRepBuilderAPI_MakeEdge(c));
  w.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(4, 0, 18), gp_Pnt(0, 0, 18)));
  w.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(0, 0, 18), gp_Pnt(0, 0, 0)));
  return BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeFace(w.Wire()), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)));
}
inline TopoDS_Shape bolt() {
  BRepBuilderAPI_MakePolygon p;
  for (int i = 0; i < 6; i++) p.Add(gp_Pnt(6 * cos(i * M_PI / 3), 6 * sin(i * M_PI / 3), 0));
  p.Close();
  TopoDS_Shape head = BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(p.Wire()), gp_Vec(0, 0, 4));
  TopoDS_Shape cone = BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(0, 0, -6), gp_Dir(0, 0, 1)), 14.0, 5.0, 10.0);
  head = BRepAlgoAPI_Common(head, cone);
  return BRepAlgoAPI_Fuse(head, BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, -20), gp_Dir(0, 0, 1)), 3, 20));
}
inline TopoDS_Shape compound(std::initializer_list<TopoDS_Shape> l) {
  TopoDS_Compound c;
  BRep_Builder b;
  b.MakeCompound(c);
  for (const TopoDS_Shape& s : l) b.Add(c, s);
  return c;
}

inline std::vector<Body> bodies() {
  std::vector<Body> v;
  const TopoDS_Shape cube = BRepPrimAPI_MakeBox(10, 10, 10), box = BRepPrimAPI_MakeBox(10, 20, 30);
  const gp_Ax2 xy(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1));
  v.push_back(body("box", box));
  v.push_back(body("box-turned", moved(box, gp_Dir(1, 2, 3), 33)));
  v.push_back(body("ell", BRepPrimAPI_MakePrism(polygon({{0, 0, 0}, {30, 0, 0}, {30, 10, 0}, {10, 10, 0}, {10, 25, 0}, {0, 25, 0}}), gp_Vec(0, 0, 12))));
  v.push_back(body("wedge", BRepPrimAPI_MakeWedge(12, 8, 10, 3, 2, 7, 6).Shape()));
  v.push_back(body("cylinder", BRepPrimAPI_MakeCylinder(5, 10)));
  v.push_back(body("cylinder-turned", moved(BRepPrimAPI_MakeCylinder(5, 10), gp_Dir(3, -1, 2), 71, gp_Vec(1, 2, 3))));
  v.push_back(body("cylinder-part", BRepPrimAPI_MakeCylinder(5, 10, 2.1)));
  v.push_back(body("cone", BRepPrimAPI_MakeCone(6, 0, 9)));
  v.push_back(body("frustum", BRepPrimAPI_MakeCone(6, 2, 9)));
  v.push_back(body("frustum-turned", moved(BRepPrimAPI_MakeCone(6, 2, 9), gp_Dir(1, 1, 0.3), 58)));
  v.push_back(body("sphere", BRepPrimAPI_MakeSphere(5)));
  v.push_back(body("sphere-part", BRepPrimAPI_MakeSphere(xy, 5, -0.4, 1.0, 4.0)));
  v.push_back(body("torus", BRepPrimAPI_MakeTorus(8, 3)));
  v.push_back(body("torus-turned", moved(BRepPrimAPI_MakeTorus(8, 3), gp_Dir(1, 2, 3), 40)));
  v.push_back(body("torus-part", BRepPrimAPI_MakeTorus(xy, 8, 3, 0.5, 2.5, 3.0)));
  v.push_back(body("bored-box", BRepAlgoAPI_Cut(cube, BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(5, 5, -1), gp_Dir(0, 0, 1)), 2, 12))));
  v.push_back(body("cross-bored", BRepAlgoAPI_Cut(BRepPrimAPI_MakeCylinder(6, 20), BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(-10, 0, 10), gp_Dir(1, 0, 0)), 3, 20))));
  v.push_back(body("rounded-box", round_all(BRepPrimAPI_MakeBox(10, 12, 14), 2)));
  {
    BRepFilletAPI_MakeChamfer c(cube);
    for (TopExp_Explorer e(cube, TopAbs_EDGE); e.More(); e.Next()) c.Add(1.5, TopoDS::Edge(e.Current()));
    v.push_back(body("chamfered-box", c.Shape()));
  }
  v.push_back(body("spline-prism", BRepPrimAPI_MakePrism(spline_face(), gp_Vec(0, 0, 10))));
  v.push_back(body("spline-turned", turned_spline()));
  {
    BRepOffsetAPI_ThruSections t(true, false);
    t.AddWire(ring(0, 5, 5)); t.AddWire(ring(10, 3, 3)); t.AddWire(ring(20, 6, 6));
    v.push_back(body("loft", t.Shape()));
    BRepOffsetAPI_ThruSections u(true, false);
    u.AddWire(ring(0, 7, 4)); u.AddWire(ring(8, 5, 3)); u.AddWire(ring(20, 8, 5));
    v.push_back(body("loft-oval", u.Shape()));
  }
  {
    occ::handle<Geom_BSplineCurve> c = spline({{0, 0, 0}, {4, 3, 10}, {12, 0, 18}, {20, -6, 20}}, false);
    gp_Pnt p; gp_Vec t; c->D1(c->FirstParameter(), p, t);
    TopoDS_Wire w = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(p, gp_Dir(t)), 2)));
    v.push_back(body("pipe", BRepOffsetAPI_MakePipe(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(c)), BRepBuilderAPI_MakeFace(w))));
  }
  v.push_back(body("stack", BRepAlgoAPI_Fuse(BRepAlgoAPI_Fuse(BRepPrimAPI_MakeBox(gp_Pnt(-8, -8, 0), gp_Pnt(8, 8, 5)), BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 3), gp_Dir(0, 0, 1)), 5, 9)), BRepPrimAPI_MakeSphere(gp_Pnt(0, 0, 13), 3.5))));
  v.push_back(body("bolt", bolt()));
  v.push_back(body("dished-box", BRepAlgoAPI_Cut(BRepPrimAPI_MakeBox(gp_Pnt(-6, -6, -6), gp_Pnt(6, 6, 1)), BRepPrimAPI_MakeTorus(3.5, 1.5))));
  v.push_back(body("two-apart", compound({cube, moved(BRepPrimAPI_MakeCylinder(4, 9), gp_Dir(1, 0, 0), 25, gp_Vec(16, 4, 2))})));
  v.push_back(body("one-round-face", TopExp_Explorer(BRepPrimAPI_MakeCylinder(5, 10).Shape(), TopAbs_FACE).Current()));
  return v;
}
// Some of them, for the goldens that lie beside the kernel.
inline std::vector<Body> few_bodies() {
  std::vector<Body> v;
  for (const Body& b : bodies())
    for (const char* n : {"cylinder-turned", "bored-box", "torus"})
      if (b.name == n) v.push_back(b);
  return v;
}

struct View { std::string name; gp_Ax2 ax; bool persp; double focus; };
inline std::vector<View> views() {
  auto ax = [](double x, double y, double z) { return gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(x, y, z)); };
  auto up = [](gp_Dir n, gp_Dir vx) { return gp_Ax2(gp_Pnt(0, 0, 0), n, vx); };
  return {{"top", ax(0, 0, 1), false, 0},       {"bottom", ax(0, 0, -1), false, 0},
          {"front", up(gp_Dir(0, -1, 0), gp_Dir(1, 0, 0)), false, 0}, {"right", up(gp_Dir(1, 0, 0), gp_Dir(0, 1, 0)), false, 0},
          {"corner", ax(1, 1, 1), false, 0},    {"iso", up(gp_Dir(1, -1, sqrt(2.0)), gp_Dir(1, 1, 0)), false, 0},
          {"skew", ax(1, 2, 3), false, 0},      {"low", ax(0.9, -0.4, 0.1), false, 0},
          {"under", ax(-0.3, 0.7, -0.6), false, 0}, {"eye", ax(1, 2, 3), true, 120}};
}
inline std::vector<View> few_views() {
  std::vector<View> v;
  for (const View& w : views())
    if (w.name == "low" || w.name == "eye") v.push_back(w);
  return v;
}
inline HLRAlgo_Projector projector(const View& w) { return w.persp ? HLRAlgo_Projector(w.ax, w.focus) : HLRAlgo_Projector(w.ax); }
}  // namespace hlr
