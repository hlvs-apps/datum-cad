// Golden data for occt-bop: BOPAlgo_ArgumentAnalyzer and BRepAlgoAPI_Check on bodies that are whole and on bodies
// that meet themselves: solids in one compound that overlap, touch or lie in each other, sweeps and lofts that
// fold, prisms of outlines that cross themselves, edges on top of each other, small edges, kinked curves.
//
// Usage: bop_argcheck [few]. Each body is checked in a process of its own.
// Case: {"name", "brep", "self": pairs of sub-shapes (numbers in TopExp::MapShapes of the body) with
//        SelfInterMode, "err": the alerts of BOPAlgo_CheckerSI, "small", "rebuild" (operation FUSE), "c0": numbers,
//        "cos": [edge, face, distance, parameter], "api": the statuses of BRepAlgoAPI_Check} or "crash".
// Two shapes: {"name", "brep", "brep2", "types": per operation the number of BadType results, "vertices", "edges":
//        [numbers in the first, numbers in the second] with MergeVertexMode and MergeEdgeMode}.
#include "check_common.hxx"
#include <BOPAlgo_ArgumentAnalyzer.hxx>
#include <BOPAlgo_CheckerSI.hxx>
#include <BRepAlgoAPI_Check.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepOffsetAPI_MakePipeShell.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <GeomAPI_PointsToBSpline.hxx>
#include <GeomAPI_PointsToBSplineSurface.hxx>
#include <Geom2d_Curve.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_BezierSurface.hxx>
#include <Geom_Plane.hxx>
#include <Message_Report.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <functional>
#include <sys/prctl.h>
#include <sys/wait.h>
#include <unistd.h>

using oracle::Rng;
static oracle::Out out;
static BRep_Builder B;
using Map = NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher>;
static const double PI = M_PI;

static TopoDS_Shape moved(const TopoDS_Shape &s, double x, double y, double z) { gp_Trsf t; t.SetTranslation(gp_Vec(x, y, z)); return BRepBuilderAPI_Transform(s, t, true).Shape(); }
static TopoDS_Shape turned(const TopoDS_Shape &s, const gp_Dir &d, double w) { gp_Trsf t; t.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), d), w); return BRepBuilderAPI_Transform(s, t, true).Shape(); }
static TopoDS_Shape all(std::initializer_list<TopoDS_Shape> v) { TopoDS_Compound c; B.MakeCompound(c); for (auto &s : v) B.Add(c, s); return c; }
static TopoDS_Shape box(double x, double y, double z) { return BRepPrimAPI_MakeBox(x, y, z).Shape(); }
static TopoDS_Shape cyl(double r, double h) { return BRepPrimAPI_MakeCylinder(r, h).Shape(); }
static TopoDS_Shape ball(double r) { return BRepPrimAPI_MakeSphere(r).Shape(); }
static TopoDS_Wire wire(const TopoDS_Edge &e) { return BRepBuilderAPI_MakeWire(e).Wire(); }
static TopoDS_Wire poly(const std::vector<gp_Pnt> &p, bool close) { BRepBuilderAPI_MakePolygon m; for (auto &q : p) m.Add(q); if (close) m.Close(); return m.Wire(); }
static occ::handle<Geom_BSplineCurve> through(const std::vector<gp_Pnt> &p, bool closed) {
  occ::handle<NCollection_HArray1<gp_Pnt>> a = new NCollection_HArray1<gp_Pnt>(1, (int)p.size());
  for (size_t i = 0; i < p.size(); ++i) a->SetValue((int)i + 1, p[i]);
  GeomAPI_Interpolate I(a, closed, 1e-7); I.Perform(); return I.Curve();
}
static TopoDS_Wire circle(const gp_Pnt &c, const gp_Dir &n, double r) { return wire(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(c, n), r)).Edge()); }
static TopoDS_Shape pipe(const TopoDS_Wire &spine, const TopoDS_Wire &section) {
  BRepOffsetAPI_MakePipeShell m(spine); m.SetMode(false); m.Add(section); m.Build();
  if (!m.IsDone() || !m.MakeSolid()) return TopoDS_Shape();
  return m.Shape();
}
static TopoDS_Shape loft(bool ruled, const std::vector<TopoDS_Wire> &w) { BRepOffsetAPI_ThruSections t(true, ruled, 1e-6); for (auto &x : w) t.AddWire(x); t.Build(); return t.Shape(); }
static TopoDS_Wire square(double a, double z, double w) {
  std::vector<gp_Pnt> p; for (int i = 0; i < 4; ++i) p.push_back(gp_Pnt(a * std::cos(w + i * PI / 2), a * std::sin(w + i * PI / 2), z)); return poly(p, true);
}
static TopoDS_Wire outline(Rng &r, int n, double wild, double size) {
  std::vector<gp_Pnt> p;
  for (int i = 0; i < n; ++i) { double w = 2 * PI * i / n + wild * r.uniform(-1, 1), q = size * (1 + wild * r.uniform(-0.8, 0.8)); p.push_back(gp_Pnt(q * std::cos(w), q * std::sin(w), 0)); }
  return wire(BRepBuilderAPI_MakeEdge(through(p, true)).Edge());
}
static TopoDS_Face flat(const TopoDS_Wire &w) { return BRepBuilderAPI_MakeFace(new Geom_Plane(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), w, true).Face(); }
// Pcurves pushed off their edges by d, further on each one after the other.
static TopoDS_Shape off(const TopoDS_Shape &s, double d) {
  int n = 0;
  for (TopExp_Explorer f(s, TopAbs_FACE); f.More(); f.Next()) for (TopExp_Explorer e(f.Current(), TopAbs_EDGE); e.More(); e.Next()) {
    const TopoDS_Edge &E = TopoDS::Edge(e.Current()); const TopoDS_Face &F = TopoDS::Face(f.Current()); double a, b; bool stored = false;
    occ::handle<Geom2d_Curve> c = BRep_Tool::CurveOnSurface(E, F, a, b, &stored);
    if (c.IsNull() || !stored || BRep_Tool::IsClosed(E, F) || BRep_Tool::Degenerated(E)) continue;
    c->Translate(gp_Vec2d(d * ++n, -0.7 * d * n));
  }
  return s;
}
static TopoDS_Shape primitive(Rng &r) {
  switch (r.next() % 5) {
    case 0: return box(r.uniform(2, 8), r.uniform(2, 8), r.uniform(2, 8));
    case 1: return cyl(r.uniform(1, 4), r.uniform(2, 8));
    case 2: return ball(r.uniform(1, 4));
    case 3: return BRepPrimAPI_MakeCone(r.uniform(2, 4), r.uniform(0, 1.5), r.uniform(3, 7)).Shape();
    default: return BRepPrimAPI_MakeTorus(r.uniform(3, 5), r.uniform(0.5, 1.5)).Shape();
  }
}

static std::vector<std::pair<std::string, std::function<TopoDS_Shape(Rng &)>>> bodies(bool few) {
  using R = Rng &;
  std::vector<std::pair<std::string, std::function<TopoDS_Shape(R)>>> v;
  v.push_back({"box", [](R) { return box(4, 5, 6); }});
  v.push_back({"cylinder", [](R) { return cyl(3, 7); }});
  v.push_back({"torus", [](R) { return BRepPrimAPI_MakeTorus(6, 2).Shape(); }});
  v.push_back({"torus through its axis", [](R) { return BRepPrimAPI_MakeTorus(2, 3).Shape(); }});
  v.push_back({"box less cylinder", [](R) { return BRepAlgoAPI_Cut(box(10, 10, 5), moved(cyl(2, 20), 5, 5, -5)).Shape(); }});
  v.push_back({"ball less cylinder", [](R) { return BRepAlgoAPI_Cut(ball(6), moved(cyl(2, 20), 2.5, 0.4, -10)).Shape(); }});
  v.push_back({"boxes apart", [](R) { return all({box(1, 1, 1), moved(box(1, 1, 1), 3, 0, 0)}); }});
  v.push_back({"boxes overlapping", [](R) { return all({box(4, 4, 4), moved(box(4, 4, 4), 2, 2, 2)}); }});
  v.push_back({"boxes face to face", [](R) { return all({box(4, 4, 4), moved(box(4, 4, 4), 4, 0, 0)}); }});
  v.push_back({"boxes face to face, shifted", [](R) { return all({box(4, 4, 4), moved(box(4, 4, 4), 4, 1.3, 0.7)}); }});
  v.push_back({"boxes edge to edge", [](R) { return all({box(4, 4, 4), moved(box(4, 4, 4), 4, 4, 0)}); }});
  v.push_back({"boxes corner to corner", [](R) { return all({box(4, 4, 4), moved(box(4, 4, 4), 4, 4, 4)}); }});
  v.push_back({"box in a box", [](R) { return all({box(9, 9, 9), moved(box(2, 2, 2), 3, 3, 3)}); }});
  v.push_back({"ball in a box", [](R) { return all({box(9, 9, 9), moved(ball(2), 4, 4, 4)}); }});
  v.push_back({"ball on a box", [](R) { return all({box(9, 9, 9), moved(ball(2), 4, 4, 11)}); }});
  v.push_back({"box twice", [](R) { return all({box(4, 4, 4), box(4, 4, 4)}); }});
  v.push_back({"same box twice", [](R) { TopoDS_Shape b = box(4, 4, 4); return all({b, b}); }});
  v.push_back({"solid with a cavity", [](R) { TopoDS_Solid s; B.MakeSolid(s); for (TopExp_Explorer e(box(9, 9, 9), TopAbs_SHELL); e.More(); e.Next()) B.Add(s, e.Current()); for (TopExp_Explorer e(moved(box(2, 2, 2), 3, 3, 3), TopAbs_SHELL); e.More(); e.Next()) B.Add(s, e.Current().Reversed()); return TopoDS_Shape(s); }});
  v.push_back({"solid with a cavity through its wall", [](R) { TopoDS_Solid s; B.MakeSolid(s); for (TopExp_Explorer e(box(9, 9, 9), TopAbs_SHELL); e.More(); e.Next()) B.Add(s, e.Current()); for (TopExp_Explorer e(moved(box(2, 2, 2), 8, 3, 3), TopAbs_SHELL); e.More(); e.Next()) B.Add(s, e.Current().Reversed()); return TopoDS_Shape(s); }});
  v.push_back({"edges that cross", [](R) { return all({BRepBuilderAPI_MakeEdge(gp_Pnt(0, 0, 0), gp_Pnt(4, 4, 0)).Shape(), BRepBuilderAPI_MakeEdge(gp_Pnt(0, 4, 0), gp_Pnt(4, 0, 0)).Shape()}); }});
  v.push_back({"edges on each other", [](R) { return all({BRepBuilderAPI_MakeEdge(gp_Pnt(0, 0, 0), gp_Pnt(4, 0, 0)).Shape(), BRepBuilderAPI_MakeEdge(gp_Pnt(1, 0, 0), gp_Pnt(6, 0, 0)).Shape()}); }});
  v.push_back({"edges end to end, not joined", [](R) { return all({BRepBuilderAPI_MakeEdge(gp_Pnt(0, 0, 0), gp_Pnt(4, 0, 0)).Shape(), BRepBuilderAPI_MakeEdge(gp_Pnt(4, 0, 0), gp_Pnt(6, 1, 0)).Shape()}); }});
  v.push_back({"edge through a box", [](R) { return all({box(4, 4, 4), BRepBuilderAPI_MakeEdge(gp_Pnt(-1, 1, 2), gp_Pnt(6, 2, 2)).Shape()}); }});
  v.push_back({"edge in a box", [](R) { return all({box(4, 4, 4), BRepBuilderAPI_MakeEdge(gp_Pnt(1, 1, 2), gp_Pnt(3, 2, 2)).Shape()}); }});
  v.push_back({"faces that cross", [](R) { return all({flat(poly({gp_Pnt(0, 0, 0), gp_Pnt(4, 0, 0), gp_Pnt(4, 4, 0), gp_Pnt(0, 4, 0)}, true)), BRepBuilderAPI_MakeFace(poly({gp_Pnt(1, 2, -1), gp_Pnt(3, 2, -1), gp_Pnt(3, 2, 2), gp_Pnt(1, 2, 2)}, true)).Shape()}); }});
  v.push_back({"flat bow tie", [](R) { return TopoDS_Shape(flat(poly({gp_Pnt(0, 0, 0), gp_Pnt(4, 4, 0), gp_Pnt(4, 0, 0), gp_Pnt(0, 4, 0)}, true))); }});
  v.push_back({"extruded bow tie", [](R) { return BRepPrimAPI_MakePrism(flat(poly({gp_Pnt(0, 0, 0), gp_Pnt(4, 4, 0), gp_Pnt(4, 0, 0), gp_Pnt(0, 4, 0)}, true)), gp_Vec(0, 0, 3)).Shape(); }});
  v.push_back({"box with tiny edge", [](R) { return BRepPrimAPI_MakePrism(flat(poly({gp_Pnt(0, 0, 0), gp_Pnt(4, 0, 0), gp_Pnt(4, 4, 0), gp_Pnt(4 - 1.2e-7, 4, 0), gp_Pnt(0, 4, 0)}, true)), gp_Vec(0, 0, 3)).Shape(); }});
  v.push_back({"kinked spline face", [](R) {
    NCollection_Array1<gp_Pnt> p(1, 5); p(1) = gp_Pnt(0, 0, 0); p(2) = gp_Pnt(1, 2, 0); p(3) = gp_Pnt(2, 0, 0); p(4) = gp_Pnt(3, 2, 0); p(5) = gp_Pnt(4, 0, 0);
    NCollection_Array1<double> k(1, 3); k(1) = 0; k(2) = 1; k(3) = 2; NCollection_Array1<int> m(1, 3); m(1) = 3; m(2) = 2; m(3) = 3;
    BRepBuilderAPI_MakeWire w(BRepBuilderAPI_MakeEdge(new Geom_BSplineCurve(p, k, m, 2)).Edge(), BRepBuilderAPI_MakeEdge(gp_Pnt(4, 0, 0), gp_Pnt(2, -3, 0)).Edge(), BRepBuilderAPI_MakeEdge(gp_Pnt(2, -3, 0), gp_Pnt(0, 0, 0)).Edge());
    return BRepPrimAPI_MakePrism(flat(w.Wire()), gp_Vec(0, 0, 2)).Shape(); }});
  v.push_back({"filleted box", [](R) { TopoDS_Shape b = box(10, 12, 8); BRepFilletAPI_MakeFillet f(b); Map m; TopExp::MapShapes(b, TopAbs_EDGE, m); f.Add(1.5, TopoDS::Edge(m(1))); f.Add(1.0, TopoDS::Edge(m(5))); f.Build(); return f.Shape(); }});
  for (double d : {1e-8, 1e-4, 0.02}) v.push_back({"curves off by " + std::to_string(d), [d](R) { return off(all({BRepAlgoAPI_Cut(moved(ball(4), 5, 5, 5), cyl(6, 12)).Shape(), BRepPrimAPI_MakeCone(4, 1.5, 6).Shape()}), d); }});
  v.push_back({"extruded spline", [](R r) { return BRepPrimAPI_MakePrism(flat(outline(r, 7, 0.12, 5)), gp_Vec(0, 0, 4)).Shape(); }});
  v.push_back({"turned spline", [](R r) { return turned(BRepPrimAPI_MakeRevol(moved(turned(flat(outline(r, 6, 0.1, 2)), gp_Dir(1, 0, 0), PI / 2), 8, 0, 0), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 4.0).Shape(), gp_Dir(1, 0, 0), 0.3); }});
  v.push_back({"smooth loft", [](R) { return loft(false, {square(5, 0, 0), square(3, 4, 0.2), square(4, 9, 0.1)}); }});
  v.push_back({"ruled loft", [](R) { return loft(true, {square(5, 0, 0), square(3, 4, 0.2), square(4, 9, 0.1)}); }});
  v.push_back({"loft that comes back", [](R) { return loft(false, {square(5, 0, 0), square(4, 9, 0), square(3, 3, 0), square(2, 12, 0)}); }});
  v.push_back({"loft of circles that comes back", [](R) { return loft(false, {circle(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), 3), circle(gp_Pnt(1, 0, 9), gp_Dir(0, 0, 1), 3), circle(gp_Pnt(3, 0, 3), gp_Dir(0, 0, 1), 3), circle(gp_Pnt(5, 0, 12), gp_Dir(0, 0, 1), 3)}); }});
  v.push_back({"ring round a corner", [](R) { return pipe(wire(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(6, 0, 0), gp_Dir(0, 1, 0), gp_Dir(-1, 0, 0)), 6), 0, 2).Edge()), circle(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), 2)); }});
  v.push_back({"bar bent tighter than its width", [](R) { return pipe(wire(BRepBuilderAPI_MakeEdge(through({gp_Pnt(0, 0, 0), gp_Pnt(0, 0, 6), gp_Pnt(1, 0, 7.5), gp_Pnt(3, 0, 7), gp_Pnt(3, 0, 0)}, false)).Edge()), circle(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), 2)); }});
  v.push_back({"bar along a loop", [](R) { return pipe(wire(BRepBuilderAPI_MakeEdge(through({gp_Pnt(0, 0, 0), gp_Pnt(0, 0, 9), gp_Pnt(5, 0, 12), gp_Pnt(9, 0, 8), gp_Pnt(4, 0, 4), gp_Pnt(-6, 0, 4)}, false)).Edge()), circle(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), 1)); }});
  v.push_back({"bar along a loop, clear of itself", [](R) { return pipe(wire(BRepBuilderAPI_MakeEdge(through({gp_Pnt(0, 0, 0), gp_Pnt(0, 0, 9), gp_Pnt(5, 2, 12), gp_Pnt(9, 4, 8), gp_Pnt(4, 6, 4), gp_Pnt(-6, 6, 4)}, false)).Edge()), circle(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), 1)); }});
  v.push_back({"square bar along a spline", [](R) { return pipe(wire(BRepBuilderAPI_MakeEdge(through({gp_Pnt(0, 0, 0), gp_Pnt(0, 0, 9), gp_Pnt(5, 2, 14), gp_Pnt(12, 4, 14)}, false)).Edge()), square(1.5, 0, 0.3)); }});
  for (int k = 0; k < (few ? 0 : 12); ++k) v.push_back({"spline sheet " + std::to_string(k), [k](R r) {
    // sheets that roll up over themselves more and more
    NCollection_Array2<gp_Pnt> p(1, 9, 1, 3); double turn = 0.35 + 0.08 * k;
    for (int i = 1; i <= 9; ++i) for (int j = 1; j <= 3; ++j) { double w = turn * (i - 1) * 2, q = 5 + (k % 2 ? 0.2 : 0) * (i - 1); p(i, j) = gp_Pnt(q * std::cos(w), q * std::sin(w), j * 3 + r.uniform(-0.3, 0.3)); }
    return BRepBuilderAPI_MakeFace(GeomAPI_PointsToBSplineSurface(p).Surface(), 1e-7).Shape(); }});
  for (int k = 0; k < (few ? 1 : 12); ++k) v.push_back({"Bezier sheet " + std::to_string(k), [k](R r) {
    NCollection_Array2<gp_Pnt> p(1, 4, 1, 3); double f = 0.4 + 0.35 * k;
    for (int j = 1; j <= 3; ++j) { double e = r.uniform(-0.2, 0.2); p(1, j) = gp_Pnt(0, e, 4 * j); p(2, j) = gp_Pnt(4 * f, 4, 4 * j); p(3, j) = gp_Pnt(4 - 4 * f, 4 + e, 4 * j + e); p(4, j) = gp_Pnt(4, 0, 4 * j); }
    return BRepBuilderAPI_MakeFace(new Geom_BezierSurface(p), 1e-7).Shape(); }});
  for (int k = 0; k < (few ? 2 : 14); ++k) v.push_back({"prism of a wild outline " + std::to_string(k), [k](R r) { return BRepPrimAPI_MakePrism(flat(outline(r, 6 + (int)(r.next() % 5), 0.05 * k, 5)), gp_Vec(0, 0, 4)).Shape(); }});
  for (int k = 0; k < (few ? 2 : 60); ++k) v.push_back({"two at random " + std::to_string(k), [](R r) {
    gp_Trsf t; t.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(r.uniform(-1, 1), r.uniform(-1, 1), 1)), r.uniform(0, 3));
    TopoDS_Shape a = primitive(r), b = primitive(r);
    if (r.next() % 2) b = BRepBuilderAPI_Transform(b, t, true).Shape();
    return all({a, moved(b, r.uniform(-4, 6), r.uniform(-4, 6), r.uniform(-4, 6))}); }});
  // The small golden leaves out what has long splines.
  if (few) v.erase(std::remove_if(v.begin(), v.end(), [](auto &x) { return x.first == "ball less cylinder" || x.first == "bar along a loop" || x.first == "bar bent tighter than its width" || x.first == "curves off by 0.020000" || x.first == "curves off by 0.000000"; }), v.end());
  for (int k = 0; k < (few ? 0 : 16); ++k) v.push_back({"twisted loft " + std::to_string(k), [k](R r) { return loft(k % 2 == 0, {square(5, 0, 0), square(4, 5, 0.25 * (k / 2)), square(r.uniform(2, 5), 9, 0.5 * (k / 2))}); }});
  return v;
}

static std::string ints(const std::vector<std::vector<int>> &v) { std::string s = "["; for (size_t i = 0; i < v.size(); ++i) { s += i ? ",[" : "["; for (size_t k = 0; k < v[i].size(); ++k) s += (k ? "," : "") + std::to_string(v[i][k]); s += "]"; } return s + "]"; }
static std::vector<int> numbers(const Map &m, const NCollection_List<TopoDS_Shape> &l) { std::vector<int> v; for (auto &s : l) v.push_back(m.FindIndex(s)); return v; }

static std::string one(const std::string &text) {
  TopoDS_Shape s = check::brep_read(text);
  Map m; TopExp::MapShapes(s, m);
  auto ask = [&](const std::function<void(BOPAlgo_ArgumentAnalyzer &)> &set) { BOPAlgo_ArgumentAnalyzer a; a.SetShape1(s); set(a); a.Perform(); return a.GetCheckResult(); };
  auto found = [&](const NCollection_List<BOPAlgo_CheckResult> &l) { std::vector<std::vector<int>> v; for (auto &r : l) { v.push_back({(int)r.GetCheckStatus()}); for (int n : numbers(m, r.GetFaultyShapes1())) v.back().push_back(n); } return v; };
  auto self = found(ask([](BOPAlgo_ArgumentAnalyzer &a) { a.SelfInterMode() = true; }));
  for (auto &p : self) if (p.size() > 2) std::sort(p.begin() + 1, p.end());
  std::sort(self.begin(), self.end());
  std::string j = ",\"self\":" + ints(self);
  { BOPAlgo_CheckerSI c; NCollection_List<TopoDS_Shape> l; l.Append(s); c.SetArguments(l); c.Perform(); j += ",\"err\":["; bool f = true;
    for (auto &a : c.GetReport()->GetAlerts(Message_Fail)) { j += std::string(f ? "" : ",") + "\"" + a->DynamicType()->Name() + "\""; f = false; } j += "]"; }
  j += ",\"small\":" + ints(found(ask([](BOPAlgo_ArgumentAnalyzer &a) { a.SmallEdgeMode() = true; })));
  j += ",\"rebuild\":" + ints(found(ask([](BOPAlgo_ArgumentAnalyzer &a) { a.RebuildFaceMode() = true; a.OperationType() = BOPAlgo_FUSE; })));
  j += ",\"c0\":" + ints(found(ask([](BOPAlgo_ArgumentAnalyzer &a) { a.ContinuityMode() = true; })));
  j += ",\"cos\":["; bool f = true;
  for (auto &r : ask([](BOPAlgo_ArgumentAnalyzer &a) { a.CurveOnSurfaceMode() = true; })) { auto n = numbers(m, r.GetFaultyShapes1()); j += (f ? "" : ",") + oracle::arr({(double)n[0], (double)n[1], r.GetMaxDistance1(), r.GetMaxParameter1()}); f = false; }
  j += "],\"api\":[";
  { BRepAlgoAPI_Check c(s); std::vector<int> v; for (auto &r : c.Result()) v.push_back((int)r.GetCheckStatus()); std::sort(v.begin(), v.end()); for (size_t i = 0; i < v.size(); ++i) j += (i ? "," : "") + std::to_string(v[i]); }
  return j + "]}";
}
static std::string two(const std::string &t1, const std::string &t2) {
  TopoDS_Shape a = check::brep_read(t1), b = check::brep_read(t2);
  Map ma, mb; TopExp::MapShapes(a, ma); TopExp::MapShapes(b, mb);
  std::string j = ",\"types\":[";
  for (int op = 0; op <= 5; ++op) { BOPAlgo_ArgumentAnalyzer x; x.SetShape1(a); x.SetShape2(b); x.ArgumentTypeMode() = true; x.OperationType() = (BOPAlgo_Operation)op; x.Perform(); j += (op ? "," : "") + std::to_string(x.GetCheckResult().Extent()); }
  j += "]";
  for (int k = 0; k < 2; ++k) {
    BOPAlgo_ArgumentAnalyzer x; x.SetShape1(a); x.SetShape2(b); (k ? x.MergeEdgeMode() : x.MergeVertexMode()) = true; x.Perform();
    j += k ? ",\"edges\":[" : ",\"vertices\":["; bool f = true;
    for (auto &r : x.GetCheckResult()) { j += std::string(f ? "" : ",") + ints({{(int)r.GetCheckStatus()}, numbers(ma, r.GetFaultyShapes1()), numbers(mb, r.GetFaultyShapes2())}); f = false; }
    j += "]";
  }
  return j + "}";
}
static std::string apart(const std::function<std::string()> &f) {
  int p[2]; if (pipe(p)) return "";
  std::fflush(stdout);
  pid_t pid = fork();
  if (pid == 0) { close(p[0]); alarm(60); prctl(PR_SET_DUMPABLE, 0); std::string s = f(); size_t at = 0; while (at < s.size()) { ssize_t n = write(p[1], s.data() + at, s.size() - at); if (n <= 0) break; at += (size_t)n; } _exit(0); }
  close(p[1]); std::string s; char buf[65536]; ssize_t n;
  while ((n = read(p[0], buf, sizeof buf)) > 0) s.append(buf, (size_t)n);
  close(p[0]); int st = 0; waitpid(pid, &st, 0);
  if (WIFSIGNALED(st)) return ",\"crash\":" + std::to_string(WTERMSIG(st)) + "}";
  return s;
}

int main(int argc, char **) {
  bool few = argc > 1;
  out.begin("bop_argcheck");
  int b = 0;
  for (auto &body : bodies(few)) {
    Rng r(500 + 31 * (uint64_t)b++);
    std::string text;
    try { TopoDS_Shape s = body.second(r); if (s.IsNull()) { std::fprintf(stderr, "no %s\n", body.first.c_str()); continue; } text = check::brep_text(check::brep_read(check::brep_text(s))); }
    catch (Standard_Failure &e) { std::fprintf(stderr, "no %s: %s\n", body.first.c_str(), e.ExceptionType()); continue; }
    time_t t0 = time(nullptr);
    out.case_("{\"name\":" + check::jstr(body.first) + ",\"brep\":" + check::jstr(text) + apart([&] { return one(text); }));
    if (time(nullptr) - t0 > 5) std::fprintf(stderr, "%s took %d s\n", body.first.c_str(), (int)(time(nullptr) - t0));
  }
  TopoDS_Shape e = BRepBuilderAPI_MakeEdge(gp_Pnt(0, 0, 0), gp_Pnt(4, 0, 0)).Shape(), f = flat(poly({gp_Pnt(0, 0, 0), gp_Pnt(4, 0, 0), gp_Pnt(4, 4, 0)}, true));
  TopoDS_Compound none; B.MakeCompound(none);
  TopoDS_Shape near = all({BRepBuilderAPI_MakeEdge(gp_Pnt(0, 0, 0), gp_Pnt(2, 0, 0)).Shape(), BRepBuilderAPI_MakeEdge(gp_Pnt(2, 0, 0), gp_Pnt(4, 0, 0)).Shape(), BRepBuilderAPI_MakeEdge(gp_Pnt(4, 0, 1e-7), gp_Pnt(4, 0, 4)).Shape()});
  std::vector<std::pair<std::string, TopoDS_Shape>> v = {{"box", box(4, 4, 4)}, {"edge", e}, {"face", f}, {"nothing", none}, {"edges in a row", near}, {"box and edge", all({box(4, 4, 4), e})}, {"cylinder", cyl(4, 4)}};
  if (few) v = {v[1], v[2], v[3], v[4]};
  for (auto &x : v) for (auto &y : v) {
    std::string t1 = check::brep_text(x.second), t2 = check::brep_text(y.second);
    out.case_("{\"name\":" + check::jstr(x.first + ", " + y.first) + ",\"brep\":" + check::jstr(t1) + ",\"brep2\":" + check::jstr(t2) + apart([&] { return two(t1, t2); }));
  }
  out.end();
}
