// Golden data for occt-check: BRepCheck_Edge::CheckPolygonOnTriangulation on meshed bodies whose polygons are as the
// mesher made them, or spoiled: a smaller deflection, no parameters, another node, moved nodes of a triangulation.
//
// Case: {"name", "brep", "mesh": [[face, deflection, [coordinates of the nodes], [triangles]]],
//        "polygons": [[edge, face, deflection, [nodes], [parameters], [nodes of the second of a seam]]] (numbers in
//        TopExp::MapShapes of the body), "bad": the edges with BRepCheck_InvalidPolygonOnTriangulation, "valid"}
#include "check_common.hxx"
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <Poly_PolygonOnTriangulation.hxx>
#include <Poly_Triangulation.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS_Compound.hxx>
#include <functional>

using oracle::Rng;
static oracle::Out out;
static BRep_Builder B;
using Map = NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher>;

static TopoDS_Shape put(const TopoDS_Shape &s, double w, double x, double y, double z, bool copy) { gp_Trsf t, m; t.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(1, 2, 3)), w); m.SetTranslation(gp_Vec(x, y, z)); return BRepBuilderAPI_Transform(s, m * t, copy).Shape(); }

int main() {
  out.begin("check_polygons");
  std::vector<std::pair<std::string, std::function<TopoDS_Shape()>>> bodies = {
    {"cylinder", [] { return BRepPrimAPI_MakeCylinder(3, 5).Shape(); }},
    {"cone in a location", [] { return put(BRepPrimAPI_MakeCone(3, 1, 5).Shape(), 0.7, 1, 2, 3, false); }},
    {"ball", [] { return put(BRepPrimAPI_MakeSphere(3).Shape(), 0.7, 1, 2, 3, true); }},
    {"box less cylinder", [] { return BRepAlgoAPI_Cut(BRepPrimAPI_MakeBox(6, 6, 6).Shape(), put(BRepPrimAPI_MakeCylinder(2, 9).Shape(), 0.3, 3, 3, -1, true)).Shape(); }}};
  int b = 0;
  for (auto &body : bodies) for (int spoil = 0; spoil < 6; ++spoil) {
    Rng r(77 + 13 * (uint64_t)b++);
    std::string text = check::brep_text(body.second()); TopoDS_Shape s = check::brep_read(text);
    BRepMesh_IncrementalMesh(s, 0.9, false, 1.2, false);
    Map m; TopExp::MapShapes(s, m); int at = 0;
    for (int i = 1; i <= m.Extent(); ++i) if (m(i).ShapeType() == TopAbs_EDGE) {
      auto &curves = occ::down_cast<BRep_TEdge>(m(i).TShape())->ChangeCurves();
      for (NCollection_List<occ::handle<BRep_CurveRepresentation>>::Iterator c(curves); c.More(); c.Next()) {
        if (!c.Value()->IsPolygonOnTriangulation()) continue;
        ++at;
        for (auto p : {c.Value()->PolygonOnTriangulation(), c.Value()->IsPolygonOnClosedTriangulation() ? c.Value()->PolygonOnTriangulation2() : occ::handle<Poly_PolygonOnTriangulation>()}) {
          if (p.IsNull()) continue;
          if (spoil == 1 && at % 3 == 0) p->Deflection(1e-9);
          if ((spoil == 2 || spoil == 5) && at % 2) p->SetParameters(nullptr);
          if (spoil == 3 && at % 3 == 1) p->SetNode(2, 1 + (int)(r.next() % c.Value()->Triangulation()->NbNodes()));
          if (spoil == 5) p->Deflection(1e-9);
        }
      }
    }
    std::string faces, polygons, bad;
    for (int i = 1; i <= m.Extent(); ++i) if (m(i).ShapeType() == TopAbs_FACE) {
      TopLoc_Location l; occ::handle<Poly_Triangulation> t = BRep_Tool::Triangulation(TopoDS::Face(m(i)), l);
      if (t.IsNull()) continue;
      if (spoil == 4) t->SetNode(1 + (int)(r.next() % t->NbNodes()), gp_Pnt(9, 9, 9));
      std::vector<double> p, q;
      for (int k = 1; k <= t->NbNodes(); ++k) { gp_Pnt x = t->Node(k); p.insert(p.end(), {x.X(), x.Y(), x.Z()}); }
      for (int k = 1; k <= t->NbTriangles(); ++k) { int a, b2, c; t->Triangle(k).Get(a, b2, c); q.insert(q.end(), {(double)a, (double)b2, (double)c}); }
      faces += std::string(faces.empty() ? "" : ",") + "[" + std::to_string(i) + "," + oracle::num(t->Deflection()) + "," + oracle::arr(p) + "," + oracle::arr(q) + "]";
      Map done;
      for (TopExp_Explorer e(m(i), TopAbs_EDGE); e.More(); e.Next()) {
        if (!done.Contains(e.Current())) done.Add(e.Current()); else continue;
        TopoDS_Edge E = TopoDS::Edge(e.Current().Oriented(TopAbs_FORWARD));
        occ::handle<Poly_PolygonOnTriangulation> g = BRep_Tool::PolygonOnTriangulation(E, t, l), h = BRep_Tool::PolygonOnTriangulation(TopoDS::Edge(E.Reversed()), t, l);
        if (g.IsNull()) continue;
        std::vector<double> n, u, n2; for (int k = 1; k <= g->NbNodes(); ++k) { n.push_back(g->Node(k)); if (g->HasParameters()) u.push_back(g->Parameter(k)); }
        if (h != g && !h.IsNull()) for (int k = 1; k <= h->NbNodes(); ++k) n2.push_back(h->Node(k));
        polygons += std::string(polygons.empty() ? "" : ",") + "[" + std::to_string(m.FindIndex(E)) + "," + std::to_string(i) + "," + oracle::num(g->Deflection()) + "," + oracle::arr(n) + "," + oracle::arr(u) + "," + oracle::arr(n2) + "]";
      }
    }
    BRepCheck_Analyzer a(s);
    for (int i = 1; i <= m.Extent(); ++i) if (m(i).ShapeType() == TopAbs_EDGE) for (auto &st : a.Result(m(i))->Status()) if (st == BRepCheck_InvalidPolygonOnTriangulation) bad += (bad.empty() ? "" : ",") + std::to_string(i);
    static const char *how[] = {"as it is", "small deflection", "no parameters", "other nodes", "moved node", "no parameters, small deflection"};
    out.case_("{\"name\":" + check::jstr(body.first + ", " + how[spoil]) + ",\"brep\":" + check::jstr(text) + ",\"mesh\":[" + faces + "],\"polygons\":[" + polygons + "],\"bad\":[" + bad + "],\"valid\":" + (a.IsValid() ? "1" : "0") + "}");
  }
  out.end();
}
