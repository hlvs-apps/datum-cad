// BRepBuilderAPI_MakeShapeOnMesh on closed meshes, sheets, and meshes with triangles that have no area.
#include "oracle.hxx"

#include <BRepBuilderAPI_MakeShapeOnMesh.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <Poly_Triangulation.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>

#include <array>
#include <sstream>

using P = std::array<double, 3>;
using T = std::array<int, 3>;

static void emit(oracle::Out& o, const std::string& name, const std::vector<P>& p, const std::vector<T>& t) {
  const occ::handle<Poly_Triangulation> m = p.empty() ? new Poly_Triangulation() : new Poly_Triangulation(int(p.size()), int(t.size()), false);
  std::string nodes, triangles, brep;
  for (size_t i = 0; i < p.size(); ++i) {
    m->SetNode(int(i) + 1, gp_Pnt(p[i][0], p[i][1], p[i][2]));
    nodes += (i ? "," : "") + oracle::arr({p[i][0], p[i][1], p[i][2]});
  }
  for (size_t i = 0; i < t.size(); ++i) {
    m->SetTriangle(int(i) + 1, Poly_Triangle(t[i][0], t[i][1], t[i][2]));
    triangles += (i ? ",[" : "[") + std::to_string(t[i][0]) + "," + std::to_string(t[i][1]) + "," + std::to_string(t[i][2]) + "]";
  }
  try {
    BRepBuilderAPI_MakeShapeOnMesh made(m);
    made.Build();
    if (made.IsDone()) {
      std::ostringstream os;
      BRepTools::Write(made.Shape(), os, false, false, TopTools_FormatVersion_VERSION_3);
      for (const char c : os.str()) brep += c == '\n' ? std::string("\\n") : std::string(1, c);
    } else brep = "not done";
  } catch (const Standard_Failure&) { brep = "raised"; }
  o.case_("{\"name\":\"" + name + "\",\"nodes\":[" + nodes + "],\"triangles\":[" + triangles + "],\"brep\":\"" + brep + "\"}");
}

int main() {
  oracle::Out o;
  o.begin("mesh_onmesh");
  const std::vector<P> tetra = {{0, 0, 0}, {3, .1, 0}, {.3, 4, .2}, {1, 1, 5}};
  const std::vector<T> closed = {{1, 3, 2}, {1, 2, 4}, {2, 3, 4}, {3, 1, 4}};
  emit(o, "tetra", tetra, closed);
  emit(o, "inside-out", tetra, {{1, 2, 3}, {1, 4, 2}, {2, 4, 3}, {3, 4, 1}});
  emit(o, "sheet", {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}, {.5, .5, 0}}, {{1, 2, 5}, {2, 3, 5}, {3, 4, 5}, {4, 1, 5}});
  emit(o, "same-node", tetra, {{1, 1, 2}, {1, 2, 3}, {2, 3, 4}});
  emit(o, "same-place", {{0, 0, 0}, {0, 0, 0}, {1, 0, 0}, {0, 1, 0}}, {{1, 2, 3}, {1, 3, 4}, {2, 3, 4}});
  emit(o, "in-a-line", {{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {0, 1, 0}}, {{1, 2, 3}, {1, 2, 4}, {2, 3, 4}});
  emit(o, "close", {{0, 0, 0}, {5e-8, 0, 0}, {1, 0, 0}, {0, 1, 0}}, {{1, 2, 4}, {2, 3, 4}});
  emit(o, "three-on-an-edge", tetra, {{1, 2, 3}, {2, 1, 4}, {1, 2, 4}});
  emit(o, "nothing", {}, {});
  oracle::Rng r(7);
  std::vector<P> p;
  std::vector<T> t;
  for (int i = 0; i < 40; ++i) p.push_back({r.uniform(-9, 9), r.uniform(-9, 9), r.uniform(-9, 9)});
  for (int i = 0; i < 40; ++i) t.push_back({int(r.uniform(1, 41)), int(r.uniform(1, 41)), int(r.uniform(1, 41))});
  emit(o, "random", p, t);
  // A ball, whose faces have their nodes once each.
  const TopoDS_Shape ball = BRepPrimAPI_MakeSphere(3).Shape();
  BRepMesh_IncrementalMesh(ball, .4);
  TopLoc_Location l;
  const occ::handle<Poly_Triangulation> m = BRep_Tool::Triangulation(TopoDS::Face(TopExp_Explorer(ball, TopAbs_FACE).Current()), l);
  p.clear();
  t.clear();
  for (int i = 1; i <= m->NbNodes(); ++i) p.push_back({m->Node(i).X(), m->Node(i).Y(), m->Node(i).Z()});
  for (int i = 1; i <= m->NbTriangles(); ++i) { T q; m->Triangle(i).Get(q[0], q[1], q[2]); t.push_back(q); }
  emit(o, "ball", p, t);
  o.end();
  return 0;
}
