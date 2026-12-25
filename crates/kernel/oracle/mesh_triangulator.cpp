// BRepMesh_Triangulator on rows of three, four and more points, with holes and crossings, and BRepMesh_MeshTool and
// BRepMesh_Delaun::RemoveVertex on a mesh of random points.
#include "oracle.hxx"

#include <BRepMesh_Delaun.hxx>
#include <BRepMesh_MeshTool.hxx>
#include <BRepMesh_Triangulator.hxx>
#include <Poly_Triangle.hxx>
#include <Standard_Failure.hxx>
#include <gp_Dir.hxx>

#include <cmath>

static oracle::Out o;

static void emit(const std::vector<gp_XYZ>& p, const std::vector<std::vector<int>>& w, const gp_Dir& n) {
  NCollection_DynamicArray<gp_XYZ> points;
  NCollection_List<NCollection_Sequence<int>> wires;
  std::string ps, ws, ts;
  for (const gp_XYZ& q : p) { points.Append(q); ps += (ps.empty() ? "" : ",") + oracle::arr({q.X(), q.Y(), q.Z()}); }
  for (const auto& v : w) {
    NCollection_Sequence<int> s;
    std::string t;
    for (const int i : v) { s.Append(i); t += (t.empty() ? "" : ",") + std::to_string(i); }
    wires.Append(s);
    ws += (ws.empty() ? "[" : ",[") + t + "]";
  }
  NCollection_List<Poly_Triangle> out;
  const bool is_done = BRepMesh_Triangulator(points, wires, n).Perform(out);
  for (const Poly_Triangle& t : out) ts += (ts.empty() ? "[" : ",[") + std::to_string(t(1)) + "," + std::to_string(t(2)) + "," + std::to_string(t(3)) + "]";
  o.case_("{\"op\":\"polygon\",\"points\":[" + ps + "],\"wires\":[" + ws + "],\"norm\":" + oracle::arr({n.X(), n.Y(), n.Z()}) + ",\"triangles\":" + (is_done ? "[" + ts + "]" : "null") + "}");
}

static std::string triangles(const occ::handle<BRepMesh_DataStructureOfDelaun>& ds) {
  std::string s;
  for (IMeshData::IteratorOfMapOfInteger it(ds->ElementsOfDomain()); it.More(); it.Next()) {
    int n[3];
    ds->ElementNodes(ds->GetElement(it.Key()), n);
    s += (s.empty() ? "[" : ",[") + std::to_string(n[0]) + "," + std::to_string(n[1]) + "," + std::to_string(n[2]) + "]";
  }
  return "[" + s + "]";
}

int main() {
  o.begin("mesh_triangulator");
  oracle::Rng r(42);
  for (int k = 0; k < 50; ++k) {
    const gp_Dir n(r.uniform(-1, 1), r.uniform(-1, 1), r.uniform(.1, 1));
    const gp_Dir x = n.Crossed(gp_Dir(1, 0, .01)), y = n.Crossed(x);
    std::vector<gp_XYZ> p;
    std::vector<std::vector<int>> w;
    const int m = k < 24 ? 3 + k % 3 : 3 + k;
    const auto row = [&](double cx, double cy, double lo, double hi, int nb, bool back) {
      std::vector<int> v;
      for (int i = 0; i < nb; ++i) {
        const double a = 2 * M_PI * i / nb * (back ? -1 : 1), q = r.uniform(lo, hi);
        v.push_back(int(p.size()));
        p.push_back(x.XYZ() * (cx + q * std::cos(a)) + y.XYZ() * (cy + q * std::sin(a)) + n.XYZ() * 3);
      }
      w.push_back(v);
    };
    row(0, 0, k % 2 ? 9 : 4, 10, m, false);
    if (k > 30 && k % 2) row(2, 1, 1, 2, 3 + k % 7, true);
    if (k > 40 && k % 2) row(-3, -2, 1, 2, 4, true);
    if (k % 10 == 9 && m > 5) std::swap(w[0][2], w[0][4]);  // crosses itself
    emit(p, w, n);
  }
  // An inner corner, and points in one place.
  emit({{0, 0, 0}, {4, 0, 0}, {1, 1, 0}, {0, 4, 0}}, {{0, 1, 2, 3}}, gp::DZ());
  emit({{0, 0, 0}, {4, 0, 0}, {4, 4, 0}, {1.5, 1, 0}}, {{0, 1, 2, 3}}, gp::DZ());
  for (int k = 0; k < 15; ++k) {
    const int nb = 6 + 9 * k;
    IMeshData::Array1OfVertexOfDelaun v(1, nb);
    std::string ps;
    for (int i = 1; i <= nb; ++i) {
      v(i) = BRepMesh_Vertex(gp_XY(r.uniform(0, 10), r.uniform(0, 10)), i, BRepMesh_Free);
      ps += (i > 1 ? "," : "") + oracle::arr({v(i).Coord().X(), v(i).Coord().Y()});
    }
    BRepMesh_Delaun d(v);
    std::string j = "{\"op\":\"tool\",\"points\":[" + ps + "],\"mesh\":" + triangles(d.Result());
    BRepMesh_MeshTool tool(d.Result());
    for (int i = 1; i <= d.Result()->NbLinks(); i += 3) tool.Legalize(i);
    j += ",\"legal\":" + triangles(d.Result());
    tool.EraseItemsConnectedTo(1 + nb / 2);
    j += ",\"erased\":" + triangles(d.Result());
    d.RemoveVertex(v(2));
    j += ",\"removed\":" + triangles(d.Result());
    tool.CleanFrontierLinks();
    o.case_(j + ",\"cleaned\":" + triangles(d.Result()) + "}");
  }
  o.end();
  return 0;
}
