// Golden data for occt-brepbnd: BRepBndLib::Add, AddClose, AddOptimal and AddOBB on whole shapes: primitives and parts
// of them, booleans, sweeps, lofts, fillets, faces on Bezier, B-spline, swept and offset surfaces with outlines of
// their own, free edges and vertices, moved compounds; some of them meshed.
//
// Usage: brepbnd [few]. Each body is measured in a process of its own.
// Case: {"name", "brep", "mesh": [[face, deflection, range or [], [coordinates of the nodes], [triangles]]],
//        "polygons": [[edge, deflection, [coordinates]]], "on_mesh": [[edge, face, deflection, [nodes]]] (numbers in
//        TopExp::MapShapes of the body), "boxes": [[what, numbers or "throw"]]}
//   what: add0/add1 (useTriangulation), close, opt00..opt11 (useTriangulation, useShapeTolerance): the fields of
//   Bnd_Box; obb000..obb111 (IsTriangulationUsed, IsOptimal, IsShapeToleranceUsed): centre, axes, half sizes, IsAABox;
//   obbadd: AddOBB on the box of something else.
// First: it opens the private fields of the boxes.
#include "bnd_common.hxx"
#include "check_common.hxx"
#include <BRepAdaptor_Curve.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepLib.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepOffsetAPI_MakePipeShell.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <Bnd_OBB.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_Circle.hxx>
#include <Geom2d_Line.hxx>
#include <Geom2dAPI_Interpolate.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <GeomAPI_PointsToBSplineSurface.hxx>
#include <GeomConvert.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_BezierSurface.hxx>
#include <Geom_Circle.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_Line.hxx>
#include <Geom_OffsetCurve.hxx>
#include <Geom_OffsetSurface.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_SurfaceOfLinearExtrusion.hxx>
#include <Geom_SurfaceOfRevolution.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <Poly_Polygon3D.hxx>
#include <Poly_PolygonOnTriangulation.hxx>
#include <Poly_Triangulation.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Wire.hxx>
#include <functional>
#include <sys/prctl.h>
#include <sys/wait.h>
#include <unistd.h>

using oracle::Rng;
static oracle::Out out;
static BRep_Builder B;
static bool coarse = false;  // the meshes of the small golden
using Map = NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher>;
static const double PI = M_PI;
using Points = NCollection_Array2<gp_Pnt>;

static gp_Trsf turn(const gp_Dir &d, double w, double x, double y, double z) { gp_Trsf t, m; t.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), d), w); m.SetTranslation(gp_Vec(x, y, z)); return m * t; }
static gp_Trsf anywhere(Rng &r) { return turn(gp_Dir(r.uniform(-1, 1), r.uniform(-1, 1), r.uniform(0.2, 1)), r.uniform(0, 6), r.uniform(-20, 20), r.uniform(-20, 20), r.uniform(-20, 20)); }
static TopoDS_Shape put(const TopoDS_Shape &s, const gp_Trsf &t, bool copy) { return BRepBuilderAPI_Transform(s, t, copy).Shape(); }
static TopoDS_Shape all(std::initializer_list<TopoDS_Shape> v) { TopoDS_Compound c; B.MakeCompound(c); for (auto &s : v) B.Add(c, s); return c; }
static TopoDS_Shape box(double x, double y, double z) { return BRepPrimAPI_MakeBox(x, y, z).Shape(); }
static TopoDS_Shape cyl(double r, double h) { return BRepPrimAPI_MakeCylinder(r, h).Shape(); }
static TopoDS_Wire wire(const TopoDS_Edge &e) { return BRepBuilderAPI_MakeWire(e).Wire(); }
static TopoDS_Wire poly(const std::vector<gp_Pnt> &p, bool close) { BRepBuilderAPI_MakePolygon m; for (auto &q : p) m.Add(q); if (close) m.Close(); return m.Wire(); }
static occ::handle<Geom_BSplineCurve> through(const std::vector<gp_Pnt> &p, bool closed) {
  occ::handle<NCollection_HArray1<gp_Pnt>> a = new NCollection_HArray1<gp_Pnt>(1, (int)p.size());
  for (size_t i = 0; i < p.size(); ++i) a->SetValue((int)i + 1, p[i]);
  GeomAPI_Interpolate I(a, closed, 1e-7); I.Perform(); return I.Curve();
}
static TopoDS_Edge edge(const occ::handle<Geom_Curve> &c) { return BRepBuilderAPI_MakeEdge(c).Edge(); }
static TopoDS_Edge edge(const occ::handle<Geom_Curve> &c, double a, double b) { return BRepBuilderAPI_MakeEdge(c, a, b).Edge(); }
static TopoDS_Face flat(const TopoDS_Wire &w) { return BRepBuilderAPI_MakeFace(new Geom_Plane(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), w, true).Face(); }
static TopoDS_Wire outline(Rng &r, int n, double wild, double size) {
  std::vector<gp_Pnt> p;
  for (int i = 0; i < n; ++i) { double w = 2 * PI * i / n, q = size * (1 + wild * r.uniform(-1, 1)); p.push_back(gp_Pnt(q * std::cos(w), q * std::sin(w), 0)); }
  return wire(edge(through(p, true)));
}
static TopoDS_Wire square(double a, double z, double w) { std::vector<gp_Pnt> p; for (int i = 0; i < 4; ++i) p.push_back(gp_Pnt(a * std::cos(w + i * PI / 2), a * std::sin(w + i * PI / 2), z)); return poly(p, true); }
static TopoDS_Shape loft(bool ruled, const std::vector<TopoDS_Wire> &w) { BRepOffsetAPI_ThruSections t(true, ruled, 1e-6); for (auto &x : w) t.AddWire(x); t.Build(); return t.Shape(); }
static TopoDS_Wire circle(const gp_Pnt &c, const gp_Dir &n, double r) { return wire(edge(new Geom_Circle(gp_Ax2(c, n), r))); }
static TopoDS_Shape pipe(const TopoDS_Wire &spine, const TopoDS_Wire &section) { BRepOffsetAPI_MakePipeShell m(spine); m.Add(section); m.Build(); m.MakeSolid(); return m.Shape(); }
static occ::handle<Geom_BezierSurface> bezier(Rng &r, int nu, int nv, double wild, bool rational) {
  Points p(1, nu, 1, nv); NCollection_Array2<double> w(1, nu, 1, nv);
  for (int i = 1; i <= nu; ++i) for (int j = 1; j <= nv; ++j) { p(i, j) = gp_Pnt(3 * i + wild * r.uniform(-1, 1), 3 * j + wild * r.uniform(-1, 1), wild * r.uniform(-3, 3)); w(i, j) = r.uniform(0.5, 2); }
  return rational ? new Geom_BezierSurface(p, w) : new Geom_BezierSurface(p);
}
static occ::handle<Geom_BSplineSurface> spline(Rng &r, int nu, int nv, double wild) {
  Points p(1, nu, 1, nv);
  for (int i = 1; i <= nu; ++i) for (int j = 1; j <= nv; ++j) p(i, j) = gp_Pnt(3 * i, 3 * j, wild * r.uniform(-3, 3));
  return GeomAPI_PointsToBSplineSurface(p, 3, 5, GeomAbs_C2, 1e-3).Surface();
}
// A face on a surface inside a closed curve of its parameters.
static TopoDS_Shape cut_out(Rng &r, const occ::handle<Geom_Surface> &s, double u, double v, double ru, double rv) {
  int n = 5 + (int)(r.next() % 3);
  occ::handle<NCollection_HArray1<gp_Pnt2d>> a = new NCollection_HArray1<gp_Pnt2d>(1, n);
  for (int i = 0; i < n; ++i) { double w = 2 * PI * i / n, q = r.uniform(0.6, 1); a->SetValue(i + 1, gp_Pnt2d(u + ru * q * std::cos(w), v + rv * q * std::sin(w))); }
  Geom2dAPI_Interpolate I(a, true, 1e-9); I.Perform();
  TopoDS_Edge e = BRepBuilderAPI_MakeEdge(I.Curve(), s).Edge(); BRepLib::BuildCurves3d(e);
  return BRepBuilderAPI_MakeFace(s, wire(e), true).Shape();
}
static TopoDS_Shape inner(Rng &r, const occ::handle<Geom_Surface> &s) { double a, b, c, d; s->Bounds(a, b, c, d); return cut_out(r, s, a + (b - a) * r.uniform(0.35, 0.65), c + (d - c) * r.uniform(0.35, 0.65), (b - a) * r.uniform(0.1, 0.33), (d - c) * r.uniform(0.1, 0.33)); }
static TopoDS_Shape whole(const occ::handle<Geom_Surface> &s) { return BRepBuilderAPI_MakeFace(s, 1e-7).Shape(); }
static TopoDS_Shape part(Rng &r, const occ::handle<Geom_Surface> &s) { double a, b, c, d; s->Bounds(a, b, c, d); double p = r.uniform(0, 0.4), q = r.uniform(0.6, 1), m = r.uniform(0, 0.4), n = r.uniform(0.6, 1); return BRepBuilderAPI_MakeFace(s, a + p * (b - a), a + q * (b - a), c + m * (d - c), c + n * (d - c), 1e-7).Shape(); }
static TopoDS_Shape primitive(Rng &r) {
  double w = r.next() % 3 ? 2 * PI : r.uniform(0.3, 6);
  switch (r.next() % 5) {
    case 0: return box(r.uniform(2, 8), r.uniform(2, 8), r.uniform(2, 8));
    case 1: return BRepPrimAPI_MakeCylinder(r.uniform(1, 4), r.uniform(2, 8), w).Shape();
    case 2: { double a = r.next() % 2 ? -PI / 2 : r.uniform(-1.5, 0), b = r.next() % 2 ? PI / 2 : r.uniform(0.1, 1.5); return BRepPrimAPI_MakeSphere(r.uniform(1, 4), a, b, w).Shape(); }
    case 3: return BRepPrimAPI_MakeCone(r.uniform(2, 4), r.uniform(0, 1.5), r.uniform(3, 7), w).Shape();
    default: { double a = r.uniform(-3, 0), b = r.next() % 2 ? a + 2 * PI : r.uniform(0.5, 3); return BRepPrimAPI_MakeTorus(r.uniform(3, 5), r.uniform(0.5, 1.5), a, b, w).Shape(); }
  }
}

struct Body { std::string name; std::function<TopoDS_Shape(Rng &)> make; double mesh; };
static std::vector<Body> bodies(bool few) {
  using R = Rng &;
  std::vector<Body> v;
  auto add = [&](const std::string &n, std::function<TopoDS_Shape(R)> f, double mesh = 0) { v.push_back({n, std::move(f), mesh}); };
  auto times = [&](int some, int many) { return few ? some : many; };
  add("box", [](R) { return box(4, 5, 6); });
  add("box, turned", [](R r) { return put(box(4, 5, 6), anywhere(r), true); });
  add("box in a location", [](R r) { return put(box(4, 5, 6), anywhere(r), false); });
  add("ball in a cylinder", [](R) { gp_Trsf t; t.SetTranslation(gp_Vec(0, 2.9762, 5)); return BRepAlgoAPI_Common(put(put(BRepPrimAPI_MakeSphere(5).Shape(), turn(gp_Dir(0, 1, 1), PI / 2, 0, 0, 0), true), t, true), put(cyl(4.75, 11.5), turn(gp_Dir(0, 0, 1), 0, -3, 1.5, -6.5), true)).Shape(); });
  add("offset of a twisted sleeve", [](R) {
    // Straight lines between two circles that are turned against each other: a hyperboloid.
    occ::handle<Geom_BSplineCurve> low = GeomConvert::CurveToBSplineCurve(new Geom_Circle(gp_Ax2(gp_Pnt(0, 0, -1), gp_Dir(0, 0, 1), gp_Dir(std::cos(0.6), -std::sin(0.6), 0)), 10)), high = GeomConvert::CurveToBSplineCurve(new Geom_Circle(gp_Ax2(gp_Pnt(0, 0, 1), gp_Dir(0, 0, 1), gp_Dir(std::cos(0.6), std::sin(0.6), 0)), 10));
    low->SetNotPeriodic(); high->SetNotPeriodic(); int n = low->NbPoles(); Points p(1, n, 1, 2); NCollection_Array2<double> w(1, n, 1, 2);
    for (int i = 1; i <= n; ++i) { p(i, 1) = low->Pole(i); p(i, 2) = high->Pole(i); w(i, 1) = low->Weight(i); w(i, 2) = high->Weight(i); }
    NCollection_Array1<double> vk(1, 2); vk(1) = 0; vk(2) = 1; NCollection_Array1<int> vm(1, 2); vm(1) = vm(2) = 2;
    return whole(new Geom_OffsetSurface(new Geom_BSplineSurface(p, w, low->Knots(), vk, low->Multiplicities(), vm, low->Degree(), 1), 3)); });
  add("half a sleeve on a quarter of one", [](R) {
    // The outline goes on beyond the end of its surface, where the arc of the spline goes on round the circle.
    Points p(1, 3, 1, 2); NCollection_Array2<double> w(1, 3, 1, 2); double q = std::sqrt(0.5), u = 2 + std::sqrt(2.0);
    for (int j = 1; j <= 2; ++j) { gp_Dir2d x(std::cos(0.6), (2 * j - 3) * std::sin(0.6)), y(-x.Y(), x.X()); double z = 2 * j - 3;
      auto at = [&](double a, double b) { return gp_Pnt(10 * (a * x.X() + b * y.X()), 10 * (a * x.Y() + b * y.Y()), z); };
      p(1, j) = at(0, -1); p(2, j) = at(1, -1); p(3, j) = at(1, 0); w(1, j) = w(3, j) = 1; w(2, j) = q; }
    occ::handle<Geom_Surface> s = new Geom_OffsetSurface(new Geom_BezierSurface(p, w), 3);
    auto line = [&](double a, double b, double c, double d) { TopoDS_Edge e = BRepBuilderAPI_MakeEdge(new Geom2d_Line(gp_Pnt2d(a, b), gp_Dir2d(c - a, d - b)), s, 0, std::hypot(c - a, d - b)).Edge(); BRepLib::BuildCurves3d(e); return e; };
    TopoDS_Wire o; B.MakeWire(o); B.Add(o, line(0, 0, u, 0)); B.Add(o, line(u, 0, u, 1)); B.Add(o, line(u, 1, 0, 1)); B.Add(o, line(0, 1, 0, 0));
    TopoDS_Face f; B.MakeFace(f, s, 1e-7); B.Add(f, o); return TopoDS_Shape(f); });
  add("nothing", [](R) { TopoDS_Compound c; B.MakeCompound(c); return TopoDS_Shape(c); });
  add("vertex", [](R) { return BRepBuilderAPI_MakeVertex(gp_Pnt(1, 2, 3)).Shape(); });
  add("two vertices", [](R) { return all({BRepBuilderAPI_MakeVertex(gp_Pnt(1, 2, 3)).Shape(), BRepBuilderAPI_MakeVertex(gp_Pnt(4, 2, 1)).Shape()}); });
  add("three vertices in a row", [](R) { return all({BRepBuilderAPI_MakeVertex(gp_Pnt(1, 2, 3)).Shape(), BRepBuilderAPI_MakeVertex(gp_Pnt(4, 2, 1)).Shape(), BRepBuilderAPI_MakeVertex(gp_Pnt(7, 2, -1)).Shape()}); });
  add("straight edge", [](R) { return edge(new Geom_Line(gp_Pnt(1, 1, 1), gp_Dir(1, 2, 3)), 0, 5); });
  add("polygon", [](R r) { std::vector<gp_Pnt> p; for (int i = 0; i < 7; ++i) p.push_back(gp_Pnt(r.uniform(-5, 5), r.uniform(-5, 5), r.uniform(-5, 5))); return TopoDS_Shape(poly(p, false)); });
  add("circle", [](R) { return edge(new Geom_Circle(gp_Ax2(gp_Pnt(1, 1, 1), gp_Dir(1, 2, 3)), 4)); }, 0.1);
  add("arc", [](R) { return edge(new Geom_Circle(gp_Ax2(gp_Pnt(1, 1, 1), gp_Dir(1, 2, 3)), 4), 0.4, 2.5); }, 0.1);
  add("ellipse", [](R) { return edge(new Geom_Ellipse(gp_Ax2(gp_Pnt(1, 1, 1), gp_Dir(1, -2, 3)), 6, 2), 0.4, 4.5); });
  add("cylinder, turned", [](R r) { return put(cyl(2, 9), anywhere(r), true); }, 0.1);
  add("ball, turned", [](R r) { return put(BRepPrimAPI_MakeSphere(3).Shape(), anywhere(r), true); }, 0.2);
  add("half a ball, turned", [](R r) { return put(BRepPrimAPI_MakeSphere(3, 0, PI / 2, 5).Shape(), anywhere(r), true); });
  add("torus, turned", [](R r) { return put(BRepPrimAPI_MakeTorus(5, 1.5).Shape(), anywhere(r), true); }, 0.2);
  add("cone, turned", [](R r) { return put(BRepPrimAPI_MakeCone(5, 1.5, 7).Shape(), anywhere(r), true); }, 0.2);
  add("filleted box", [](R r) { TopoDS_Shape b = box(10, 12, 8); BRepFilletAPI_MakeFillet f(b); Map m; TopExp::MapShapes(b, TopAbs_EDGE, m); for (int i = 1; i <= 12; i += 3) f.Add(1.5, TopoDS::Edge(m(i))); f.Build(); return put(f.Shape(), anywhere(r), true); }, 0.2);
  add("rounded cylinder", [](R r) { TopoDS_Shape b = cyl(4, 6); BRepFilletAPI_MakeFillet f(b); for (TopExp_Explorer e(b, TopAbs_EDGE); e.More(); e.Next()) if (!BRep_Tool::Degenerated(TopoDS::Edge(e.Current())) && BRepAdaptor_Curve(TopoDS::Edge(e.Current())).GetType() == GeomAbs_Circle) { f.Add(1, TopoDS::Edge(e.Current())); } f.Build(); return put(f.Shape(), anywhere(r), true); });
  for (int k = 0; k < times(1, 6); ++k) {
    add("spline edge " + std::to_string(k), [](R r) { std::vector<gp_Pnt> p; for (int i = 0; i < 8; ++i) p.push_back(gp_Pnt(r.uniform(-5, 5), r.uniform(-5, 5), r.uniform(-5, 5))); return edge(through(p, r.next() % 2)); }, k % 2 ? 0.1 : 0);
    add("part of a spline edge " + std::to_string(k), [](R r) { std::vector<gp_Pnt> p; for (int i = 0; i < 8; ++i) p.push_back(gp_Pnt(r.uniform(-5, 5), r.uniform(-5, 5), r.uniform(-5, 5))); auto c = through(p, false); double a = c->FirstParameter(), b = c->LastParameter(); return edge(c, a + 0.2 * (b - a), a + 0.7 * (b - a)); });
    add("Bezier edge " + std::to_string(k), [](R r) { NCollection_Array1<gp_Pnt> p(1, 6); for (int i = 1; i <= 6; ++i) p(i) = gp_Pnt(r.uniform(-5, 5), r.uniform(-5, 5), r.uniform(-5, 5)); return edge(new Geom_BezierCurve(p), r.next() % 2 ? 0 : 0.2, 1); });
    add("offset curve " + std::to_string(k), [](R r) { std::vector<gp_Pnt> p; for (int i = 0; i < 6; ++i) p.push_back(gp_Pnt(3 * i, r.uniform(-2, 2), 0)); return put(edge(new Geom_OffsetCurve(through(p, false), 0.4, gp_Dir(0, 0, 1))), anywhere(r), r.next() % 2); });
    add("curve of a surface only " + std::to_string(k), [](R r) { auto s = spline(r, 5, 6, 0.6); double a, b, c, d; s->Bounds(a, b, c, d); occ::handle<Geom2d_Circle> q = new Geom2d_Circle(gp_Ax2d(gp_Pnt2d((a + b) / 2, (c + d) / 2), gp_Dir2d(1, 0)), 0.3 * (b - a)); TopoDS_Edge e; B.MakeEdge(e); B.UpdateEdge(e, q, s, TopLoc_Location(), 1e-7); B.Range(e, 0.1, 5); return e; });
    add("curve of a plane only " + std::to_string(k), [k](R r) { occ::handle<NCollection_HArray1<gp_Pnt2d>> a = new NCollection_HArray1<gp_Pnt2d>(1, 6); for (int i = 1; i <= 6; ++i) a->SetValue(i, gp_Pnt2d(3 * i, r.uniform(-3, 3))); Geom2dAPI_Interpolate I(a, false, 1e-9); I.Perform(); gp_Trsf t = anywhere(r); occ::handle<Geom_Plane> pl = new Geom_Plane(gp_Ax3().Transformed(t)); TopoDS_Edge e; B.MakeEdge(e); if (k % 2) B.UpdateEdge(e, I.Curve(), pl, TopLoc_Location(), 1e-7); else B.UpdateEdge(e, new Geom2d_Circle(gp_Ax2d(gp_Pnt2d(1, 2), gp_Dir2d(1, 1)), 3), pl, TopLoc_Location(), 1e-7); B.Range(e, k % 2 ? I.Curve()->FirstParameter() : 0.3, k % 2 ? I.Curve()->LastParameter() : 4); return e; });
    add("extruded spline " + std::to_string(k), [](R r) { return put(BRepPrimAPI_MakePrism(flat(outline(r, 7, 0.3, 5)), gp_Vec(1, 0, 4)).Shape(), anywhere(r), true); }, k == 1 ? 0.2 : 0);
    add("turned spline " + std::to_string(k), [](R r) { return put(BRepPrimAPI_MakeRevol(put(flat(outline(r, 6, 0.3, 2)), turn(gp_Dir(1, 0, 0), PI / 2, 8, 0, 0), true), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), r.uniform(1, 6)).Shape(), anywhere(r), r.next() % 2); }, k == 1 ? 0.2 : 0);
    add("smooth loft " + std::to_string(k), [](R r) { return put(loft(false, {square(5, 0, 0), square(r.uniform(2, 6), 4, 0.2), square(4, 9, r.uniform(0, 0.5))}), anywhere(r), true); });
    add("ruled loft " + std::to_string(k), [](R r) { return put(loft(true, {square(5, 0, 0), square(r.uniform(2, 6), 4, 0.2), square(4, 9, r.uniform(0, 0.5))}), anywhere(r), true); });
    add("pipe " + std::to_string(k), [](R r) { return pipe(wire(edge(through({gp_Pnt(0, 0, 0), gp_Pnt(0, 0, 9), gp_Pnt(5, r.uniform(0, 3), 14), gp_Pnt(12, 4, 14)}, false))), circle(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), 1)); }, k == 2 ? 0.2 : 0);
  }
  for (int k = 0; k < times(1, 6); ++k) {
    std::string n = " " + std::to_string(k);
    bool rational = k % 2;
    add("Bezier sheet" + n, [rational](R r) { return put(whole(bezier(r, 4, 5, 2, rational)), anywhere(r), true); });
    add("part of a Bezier sheet" + n, [rational](R r) { return part(r, bezier(r, 4, 5, 2, rational)); });
    add("piece of a Bezier sheet" + n, [rational](R r) { return inner(r, bezier(r, 4, 5, 2, rational)); });
    add("straight Bezier sheet" + n, [rational](R r) { return part(r, bezier(r, 2, 5, 2, rational)); });
    add("spline sheet" + n, [](R r) { return whole(spline(r, 6, 7, 0.8)); });
    add("part of a spline sheet" + n, [](R r) { return part(r, spline(r, 6, 7, 0.8)); });
    add("piece of a spline sheet" + n, [](R r) { return put(inner(r, spline(r, 6, 7, 0.8)), anywhere(r), r.next() % 2); });
    add("piece of a ball" + n, [](R r) { return put(cut_out(r, new Geom_SphericalSurface(gp_Ax3(), 4), 3, 0.2, r.uniform(0.3, 2), r.uniform(0.2, 1.1)), anywhere(r), true); });
    add("piece of a torus" + n, [](R r) { return put(cut_out(r, new Geom_ToroidalSurface(gp_Ax3(), 6, 2), 3, 3, r.uniform(0.3, 2.5), r.uniform(0.3, 2.5)), anywhere(r), true); });
    add("piece of a cylinder" + n, [](R r) { return put(cut_out(r, new Geom_CylindricalSurface(gp_Ax3(), 4), 3, 3, r.uniform(0.3, 2.5), r.uniform(0.3, 2.5)), anywhere(r), true); });
    add("piece of a turned curve" + n, [](R r) { std::vector<gp_Pnt> p; for (int i = 0; i < 6; ++i) p.push_back(gp_Pnt(r.uniform(3, 6), 0, 2 * i)); return put(inner(r, new Geom_SurfaceOfRevolution(through(p, false), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)))), anywhere(r), true); });
    add("piece of a drawn curve" + n, [](R r) { std::vector<gp_Pnt> p; for (int i = 0; i < 6; ++i) p.push_back(gp_Pnt(3 * i, r.uniform(-3, 3), 0)); auto c = through(p, false); return put(cut_out(r, new Geom_SurfaceOfLinearExtrusion(c, gp_Dir(0, 1, 3)), (c->FirstParameter() + c->LastParameter()) / 2, 3, 0.3 * (c->LastParameter() - c->FirstParameter()), 2), anywhere(r), true); });
    add("piece of an offset sheet" + n, [k](R r) { occ::handle<Geom_Surface> s = k % 3 == 0 ? occ::handle<Geom_Surface>(bezier(r, 4, 4, 0.6, false)) : occ::handle<Geom_Surface>(spline(r, 6, 7, 0.3)); return inner(r, new Geom_OffsetSurface(s, r.uniform(-0.5, 0.5))); });
    add("offset sheet" + n, [](R r) { return whole(new Geom_OffsetSurface(spline(r, 6, 7, 0.3), r.uniform(-0.5, 0.5))); });
    add("offset cylinder" + n, [](R r) { return BRepBuilderAPI_MakeFace(new Geom_OffsetSurface(new Geom_CylindricalSurface(gp_Ax3(gp_Pnt(1, 2, 3), gp_Dir(1, 2, 3)), 4), r.uniform(-1, 1)), 0.3, 4, 1, 6, 1e-7).Shape(); });
    add("offset plane" + n, [](R r) { return BRepBuilderAPI_MakeFace(new Geom_OffsetSurface(new Geom_Plane(gp_Pnt(1, 2, 3), gp_Dir(1, 2, 3)), r.uniform(-1, 1)), 0.3, 4, 1, 6, 1e-7).Shape(); });
  }
  for (int k = 0; k < times(4, 40); ++k) add("primitive " + std::to_string(k), [](R r) { TopoDS_Shape s = primitive(r); return r.next() % 3 ? put(s, anywhere(r), r.next() % 2) : s; }, k % 7 == 3 ? 0.2 : 0);
  for (int k = 0; k < times(3, 40); ++k) add("boolean " + std::to_string(k), [k](R r) {
    TopoDS_Shape a = primitive(r), b = put(primitive(r), turn(gp_Dir(r.uniform(-1, 1), r.uniform(-1, 1), 1), r.uniform(0, 3), r.uniform(-2, 2), r.uniform(-2, 2), r.uniform(-1, 3)), true);
    TopoDS_Shape s = k % 3 == 0 ? BRepAlgoAPI_Cut(a, b).Shape() : k % 3 == 1 ? BRepAlgoAPI_Common(a, b).Shape() : BRepAlgoAPI_Fuse(a, b).Shape();
    return r.next() % 2 ? put(s, anywhere(r), true) : s; }, k % 7 == 3 ? 0.2 : 0);
  add("compound of many", [](R r) { return all({primitive(r), put(primitive(r), anywhere(r), false), edge(new Geom_Circle(gp_Ax2(gp_Pnt(1, 9, 1), gp_Dir(1, 2, 3)), 4), 0.4, 2.5), BRepBuilderAPI_MakeVertex(gp_Pnt(30, 2, 3)).Shape()}); }, 0.3);
  // The small golden leaves out what is long.
  if (few) v.erase(std::remove_if(v.begin(), v.end(), [](auto &x) { return x.name.rfind("offset sheet", 0) == 0 || x.name.rfind("pipe", 0) == 0 || x.name == "filleted box" || x.name == "torus, turned" || x.name == "piece of a spline sheet 0" || x.name == "smooth loft 0" || x.name == "boolean 2" || x.name == "cone, turned" || x.name == "ruled loft 0" || x.name == "boolean 1" || x.name == "primitive 3" || x.name == "compound of many"; }), v.end());
  return v;
}

static std::string pack(const std::vector<double> &v) { return oracle::arr(v); }
static std::string obb(const Bnd_OBB &b) { return oracle::arr({b.Center().X(), b.Center().Y(), b.Center().Z(), b.XDirection().X(), b.XDirection().Y(), b.XDirection().Z(), b.YDirection().X(), b.YDirection().Y(), b.YDirection().Z(), b.ZDirection().X(), b.ZDirection().Y(), b.ZDirection().Z(), b.XHSize(), b.YHSize(), b.ZHSize(), (double)b.IsAABox()}); }
static std::string one(const std::string &text, double mesh) {
  TopoDS_Shape s = check::brep_read(text);
  std::string j;
  if (mesh > 0) {
    BRepMesh_IncrementalMesh(s, mesh, false, coarse ? 1.2 : 0.5, false);
    Map m; TopExp::MapShapes(s, m);
    std::string faces, polygons, on;
    for (int i = 1; i <= m.Extent(); ++i) {
      TopLoc_Location l;
      if (m(i).ShapeType() == TopAbs_FACE) {
        occ::handle<Poly_Triangulation> t = BRep_Tool::Triangulation(TopoDS::Face(m(i)), l);
        if (t.IsNull()) continue;
        std::vector<double> p, q, range;
        for (int k = 1; k <= t->NbNodes(); ++k) { gp_Pnt x = t->Node(k); p.insert(p.end(), {x.X(), x.Y(), x.Z()}); }
        for (int k = 1; k <= t->NbTriangles(); ++k) { int a, b, c; t->Triangle(k).Get(a, b, c); q.insert(q.end(), {(double)a, (double)b, (double)c}); }
        if (t->HasCachedMinMax()) { const Bnd_Box &b = t->CachedMinMax(); double a[6]; b.Get(a[0], a[1], a[2], a[3], a[4], a[5]); range.assign(a, a + 6); }
        faces += std::string(faces.empty() ? "" : ",") + "[" + std::to_string(i) + "," + oracle::num(t->Deflection()) + "," + pack(range) + "," + pack(p) + "," + pack(q) + "]";
        for (TopExp_Explorer e(m(i), TopAbs_EDGE); e.More(); e.Next()) {
          occ::handle<Poly_PolygonOnTriangulation> g = BRep_Tool::PolygonOnTriangulation(TopoDS::Edge(e.Current()), t, l);
          if (g.IsNull()) continue;
          std::vector<double> n; for (int k = 1; k <= g->NbNodes(); ++k) n.push_back(g->Node(k));
          on += std::string(on.empty() ? "" : ",") + "[" + std::to_string(m.FindIndex(e.Current())) + "," + std::to_string(i) + "," + oracle::num(g->Deflection()) + "," + pack(n) + "]";
        }
      } else if (m(i).ShapeType() == TopAbs_EDGE) {
        occ::handle<Poly_Polygon3D> g = BRep_Tool::Polygon3D(TopoDS::Edge(m(i)), l);
        if (g.IsNull()) continue;
        std::vector<double> p; for (int k = 1; k <= g->NbNodes(); ++k) { const gp_Pnt &x = g->Nodes()(k); p.insert(p.end(), {x.X(), x.Y(), x.Z()}); }
        polygons += std::string(polygons.empty() ? "" : ",") + "[" + std::to_string(i) + "," + oracle::num(g->Deflection()) + "," + pack(p) + "]";
      }
    }
    j += ",\"mesh\":[" + faces + "],\"polygons\":[" + polygons + "],\"on_mesh\":[" + on + "]";
  }
  j += ",\"boxes\":[";
  bool first = true;
  auto say = [&](const std::string &what, const std::function<std::string()> &f) {
    std::string r; try { r = f(); } catch (Standard_Failure &) { r = "\"throw\""; }
    j += std::string(first ? "" : ",") + "[\"" + what + "\"," + r + "]"; first = false;
  };
  auto raw = [](const Bnd_Box &b) { std::vector<double> v; bndo::raw(v, b); return pack(v); };
  say("add0", [&] { Bnd_Box b; BRepBndLib::Add(s, b, false); return raw(b); });
  if (mesh > 0) say("add1", [&] { Bnd_Box b; BRepBndLib::Add(s, b, true); return raw(b); });
  say("close", [&] { Bnd_Box b; BRepBndLib::AddClose(s, b); return raw(b); });
  for (int t = 0; t <= (mesh > 0); ++t) for (int tol = 0; tol < 2; ++tol) say("opt" + std::to_string(t) + std::to_string(tol), [&] { Bnd_Box b; BRepBndLib::AddOptimal(s, b, t, tol); return raw(b); });
  for (int t = 0; t <= (mesh > 0); ++t) for (int o = 0; o < 2; ++o) for (int tol = 0; tol < 2; ++tol) say("obb" + std::to_string(t) + std::to_string(o) + std::to_string(tol), [&] { Bnd_OBB b; BRepBndLib::AddOBB(s, b, t, o, tol); return obb(b); });
  say("obbadd", [&] { Bnd_OBB b(gp_Pnt(1, 2, 3), gp_Dir(3, 4, 0), gp_Dir(-4, 3, 0), gp_Dir(0, 0, 1), 2, 3, 4); BRepBndLib::AddOBB(s, b, true, false, true); return obb(b); });
  return j + "]}";
}
static std::string apart(const std::function<std::string()> &f) {
  int p[2]; if (pipe(p)) return "";
  std::fflush(stdout);
  pid_t pid = fork();
  if (pid == 0) { close(p[0]); alarm(100); prctl(PR_SET_DUMPABLE, 0); std::string s = f(); size_t at = 0; while (at < s.size()) { ssize_t n = write(p[1], s.data() + at, s.size() - at); if (n <= 0) break; at += (size_t)n; } _exit(0); }
  close(p[1]); std::string s; char buf[65536]; ssize_t n;
  while ((n = read(p[0], buf, sizeof buf)) > 0) s.append(buf, (size_t)n);
  close(p[0]); int st = 0; waitpid(pid, &st, 0);
  if (WIFSIGNALED(st)) return ",\"crash\":" + std::to_string(WTERMSIG(st)) + "}";
  return s;
}

int main(int argc, char **) {
  bool few = coarse = argc > 1;
  out.begin("brepbnd");
  int b = 0;
  for (auto &body : bodies(few)) {
    Rng r(900 + 37 * (uint64_t)b++);
    std::string text;
    try { TopoDS_Shape s = body.make(r); if (s.IsNull()) { std::fprintf(stderr, "no %s\n", body.name.c_str()); continue; } text = check::brep_text(check::brep_read(check::brep_text(s))); }
    catch (Standard_Failure &e) { std::fprintf(stderr, "no %s: %s\n", body.name.c_str(), e.ExceptionType()); continue; }
    time_t t0 = time(nullptr);
    out.case_("{\"name\":" + check::jstr(body.name) + ",\"brep\":" + check::jstr(text) + apart([&] { return one(text, body.mesh); }));
    if (time(nullptr) - t0 > 4) std::fprintf(stderr, "%s took %d s\n", body.name.c_str(), (int)(time(nullptr) - t0));
  }
  out.end();
}
