// BRepPrimAPI_MakeRevol: faces, wires, edges and vertices turned about an axis, all the way round and by angles.
#include "brepfill_common.hxx"

#include <BRepPrimAPI_MakeRevol.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GeomConvert.hxx>
#include <gp_Hypr.hxx>
#include <gp_Pln.hxx>

static oracle::Out out;

static void run(const string& name, const TopoDS_Shape& from, const gp_Ax1& axis, double angle, bool copy) {
  std::fflush(stdout);
  const TopoDS_Shape s = reread(from);
  const gp_Pnt o = axis.Location();
  const gp_Dir d = axis.Direction();
  string j = "{\"name\":" + oracle::str(name) + ",\"shape\":" + shape_json(s) + ",\"axis\":" + oracle::arr({o.X(), o.Y(), o.Z(), d.X(), d.Y(), d.Z()}) + ",\"angle\":" + oracle::num(angle) + ",\"copy\":" + yes(copy);
  try {
    BRepPrimAPI_MakeRevol mk(s, axis, angle, copy);
    j += ",\"done\":" + string(yes(mk.IsDone()));
    if (mk.IsDone()) {
      const TopoDS_Shape r = mk.Shape();
      j += ",\"result\":" + shape_json(r) + ",\"first\":" + shape_json(mk.FirstShape()) + ",\"last\":" + shape_json(mk.LastShape()) + ",\"generated\":[";
      string deleted;
      bool more = false;
      NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> m;
      for (TopAbs_ShapeEnum k : {TopAbs_FACE, TopAbs_EDGE, TopAbs_VERTEX}) TopExp::MapShapes(s, k, m);
      for (int i = 1; i <= m.Extent(); ++i) {
        TopoDS_Compound c;
        BRep_Builder b;
        b.MakeCompound(c);
        for (const TopoDS_Shape& g : mk.Generated(m(i))) b.Add(c, g);
        j += string(more ? "," : "") + shape_json(c);
        deleted += string(more ? "," : "") + yes(mk.IsDeleted(m(i)));
        more = true;
      }
      j += "],\"deleted\":[" + deleted + "],\"degenerated\":" + std::to_string(mk.Degenerated().Size());
      j += ",\"valid\":" + string(yes(!r.IsNull() && BRepCheck_Analyzer(r).IsValid()));
    }
    out.case_(j + "}");
  } catch (const Standard_Failure& e) {
    out.case_(j + ",\"error\":" + esc(e.what()) + "}");
  }
}

// Outlines in the plane XOZ; an edge with a bulge is an arc.
static TopoDS_Wire xz(const vector<std::pair<double, double>>& p, bool close = true, const vector<std::pair<int, double>>& bulge = {}) {
  BRepBuilderAPI_MakeWire m;
  const size_t n = p.size();
  for (size_t i = 0; i + (close ? 0 : 1) < n; ++i) {
    const gp_Pnt a(p[i].first, 0, p[i].second), b(p[(i + 1) % n].first, 0, p[(i + 1) % n].second);
    double h = 0;
    for (const auto& u : bulge) if (u.first == int(i)) h = u.second;
    if (h == 0) { m.Add(BRepBuilderAPI_MakeEdge(a, b).Edge()); continue; }
    const gp_Vec v(a, b);
    m.Add(BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(a, a.Translated(v * 0.5 + gp_Vec(-v.Z(), 0, v.X()) * h), b).Value()).Edge());
  }
  return m.Wire();
}

int main() {
  out.begin("prim_revol");
  auto face = [](const TopoDS_Wire& w) -> TopoDS_Shape { return BRepBuilderAPI_MakeFace(w, true).Face(); };
  auto edge = [](const TopoDS_Shape& e) -> TopoDS_Shape { return e; };
  gp_Trsf up;
  up.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0)), M_PI / 2);
  const gp_Ax2 xoz(gp_Pnt(6, 0, 1), gp_Dir(0, 1, 0), gp_Dir(1, 0, 0));
  const TopoDS_Wire ring = TopoDS::Wire(moved(circle(2, 0, 6, 1), up));
  const TopoDS_Shape spline = face(TopoDS::Wire(moved(blob(1.5, 0), [&] { gp_Trsf t; t.SetTranslation(gp_Vec(7, 0, 0)); return up * t; }())));
  BRepBuilderAPI_MakeFace pierced(xz({{3, 0}, {9, 0}, {9, 6}, {3, 6}}), true);
  pierced.Add(TopoDS::Wire(xz({{5, 2}, {5, 4}, {7, 4}, {7, 2}})));
  TopoDS_Compound two;
  BRep_Builder().MakeCompound(two);
  BRep_Builder().Add(two, face(xz({{1, 0}, {2, 0}, {2, 1}})));
  BRep_Builder().Add(two, face(xz({{0, 3}, {2, 3}, {0, 5}})));
  gp_Trsf away;
  away.SetTranslation(gp_Vec(0.5, 0, 2));
  const std::pair<string, TopoDS_Shape> shapes[] = {
    {"plate", face(xz({{2, 0}, {5, 0}, {5, 3}, {2, 3}}))}, {"on-axis", face(xz({{0, 0}, {5, 0}, {5, 3}, {0, 3}}))}, {"cone", face(xz({{0, 0}, {4, 0}, {0, 6}}))}, {"tip", face(xz({{0, 0}, {4, 3}, {4, -3}}))},
    {"tips", face(xz({{0, 0}, {4, 2}, {0, 4}, {2, 2}}))}, {"half-disk", face(xz({{0, 3}, {0, -3}}, true, {{1, 0.5}}))}, {"dome", face(xz({{0, 0}, {4, 0}, {0, 4}}, true, {{1, 0.2}}))}, {"bowl", face(xz({{0, 0}, {4, 2}, {4, 5}, {0, 1}}, true, {{0, -0.2}, {2, 0.2}}))},
    {"torus", face(ring)}, {"spline", spline}, {"pierced", pierced.Face()}, {"two", two}, {"slanted", face(xz({{3, 0}, {6, 1}, {5, 4}, {2, 3}}))}, {"moved", face(xz({{2, 0}, {5, 0}, {5, 3}, {2, 3}})).Moved(TopLoc_Location(away))},
    {"wire", xz({{2, 0}, {5, 0}, {5, 3}, {3, 6}}, false)}, {"wire-from-axis", xz({{0, 0}, {5, 0}, {5, 3}, {0, 6}}, false)}, {"wire-closed", xz({{2, 0}, {5, 0}, {5, 3}})}, {"wire-smooth", xz({{2, 0}, {4, 2}, {4, 5}}, false, {{0, -0.2071067811865}})},
    {"edge-parallel", edge(BRepBuilderAPI_MakeEdge(gp_Pnt(3, 0, 0), gp_Pnt(3, 0, 5)).Edge())}, {"edge-flat", edge(BRepBuilderAPI_MakeEdge(gp_Pnt(3, 0, 1), gp_Pnt(6, 0, 1)).Edge())}, {"edge-flat-in", edge(BRepBuilderAPI_MakeEdge(gp_Pnt(6, 0, 1), gp_Pnt(0, 0, 1)).Edge())},
    {"edge-oblique", edge(BRepBuilderAPI_MakeEdge(gp_Pnt(3, 0, 1), gp_Pnt(6, 0, 3)).Edge())}, {"edge-skew", edge(BRepBuilderAPI_MakeEdge(gp_Pnt(3, -2, 1), gp_Pnt(3, 2, 3)).Edge())}, {"edge-across", edge(BRepBuilderAPI_MakeEdge(gp_Pnt(-3, 0, 1), gp_Pnt(4, 0, 3)).Edge())},
    {"edge-arc", edge(BRepBuilderAPI_MakeEdge(gp_Circ(xoz, 2), 0.3, 2.5).Edge())}, {"edge-arc-seam", edge(BRepBuilderAPI_MakeEdge(gp_Circ(xoz, 2), 5, 8).Edge())}, {"edge-spindle", edge(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(1, 0, 0), gp_Dir(0, 1, 0), gp_Dir(1, 0, 0)), 3), -1, 1).Edge())},
    {"edge-ellipse", edge(BRepBuilderAPI_MakeEdge(gp_Elips(xoz, 3, 2), 0.3, 2.5).Edge())}, {"edge-hyperbola", edge(BRepBuilderAPI_MakeEdge(gp_Hypr(xoz, 1, 2), -1, 1).Edge())}, {"edge-on-axis", edge(BRepBuilderAPI_MakeEdge(gp_Pnt(0, 0, 0), gp_Pnt(0, 0, 5)).Edge())},
    {"edge-spline", edge(BRepBuilderAPI_MakeEdge(GeomConvert::CurveToBSplineCurve(GC_MakeArcOfCircle(gp_Pnt(3, 0, 0), gp_Pnt(5, 1, 2), gp_Pnt(4, 0, 5)).Value())).Edge())}, {"vertex", BRepBuilderAPI_MakeVertex(gp_Pnt(3, 1, 2)).Vertex()}, {"vertex-on-axis", BRepBuilderAPI_MakeVertex(gp_Pnt(0, 0, 2)).Vertex()}};
  const std::pair<string, gp_Ax1> axes[] = {{"z", gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1))}, {"down", gp_Ax1(gp_Pnt(0, 0, 7), gp_Dir(0, 0, -1))}, {"off", gp_Ax1(gp_Pnt(-1, 0, 0), gp_Dir(-0.28, 0, 0.96))}};
  const double angles[] = {2 * M_PI, 1.1, -2.2, 5, 7};
  for (const auto& s : shapes)
    for (const auto& a : axes)
      for (int k = 0; k < 5; ++k)
        for (int copy = 0; copy < 2; ++copy) run(s.first + "-" + a.first + "-" + std::to_string(k) + (copy ? "-copy" : ""), s.second, a.second, angles[k], copy);
  out.end();
}
