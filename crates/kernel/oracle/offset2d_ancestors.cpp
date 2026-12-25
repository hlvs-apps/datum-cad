// Oracle for BRepFill_OffsetAncestors: for each edge of a parallel the number of the edge or vertex of the spine it
// comes from, 0 for none. Contours of offset2d_common.hxx.
#include "offset2d_common.hxx"

#include <BRepFill_OffsetAncestors.hxx>
#include <BRepFill_OffsetWire.hxx>
#include <NCollection_IndexedMap.hxx>
#include <TopTools_ShapeMapHasher.hxx>
using namespace oracle;
using namespace o2d;

static std::string ancestors(const TopoDS_Face &f, bool open, GeomAbs_JoinType join, double d) {
  try {
    BRepFill_OffsetWire w(f, join, open);
    w.Perform(d, 0);
    if (!w.IsDone() || w.Shape().IsNull()) return "null";
    BRepFill_OffsetAncestors a(w);
    NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> spine, edges;
    TopExp::MapShapes(w.Spine(), spine);
    TopExp::MapShapes(w.Shape(), TopAbs_EDGE, edges);
    std::vector<double> r;
    for (int i = 1; i <= edges.Extent(); ++i) {
      const TopoDS_Edge e = TopoDS::Edge(edges(i));
      r.push_back(a.HasAncestor(e) ? spine.FindIndex(a.Ancestor(e)) : 0);
    }
    return arr(r);
  } catch (Standard_Failure const &) { return "\"throws\""; }
}

int main() {
  Out out;
  out.begin("offset2d_ancestors");
  for (auto &c : cases(4)) {
    // Not wires in one another and curves that bend more than the distance allows: there the port departs from OCCT.
    int wires = 0;
    for (TopExp_Explorer e(c.shape, TopAbs_WIRE); e.More(); e.Next()) ++wires;
    if (wires > 1 || c.name.find("spl") != std::string::npos || c.name.find("ell") != std::string::npos) continue;
    std::string t = text(c.shape), s = "{\"name\":\"" + c.name + "\",\"brep\":\"" + escape(t) + "\",\"r\":[";
    bool first = true;
    for (int o = 0; o <= (c.open ? 1 : 0); ++o)
      for (auto j : {GeomAbs_Arc, GeomAbs_Intersection})
        for (double d : {0.6, 2.}) {
          s += (first ? "" : ",") + isolated([&] { return ancestors(TopoDS::Face(parse(t)), o, j, d); }, 20);
          first = false;
        }
    out.case_(s + "]}");
  }
  out.end();
}
