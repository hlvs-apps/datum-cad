// Oracle for BRepFill_OffsetWire: the parallels of the contours of offset2d_common.hxx, on both sides, with round and
// with sharp corners, as text of BRepTools::Write, and which edge or vertex of the spine gave which edge.
#include "offset2d_common.hxx"

#include <BRepFill_OffsetWire.hxx>
#include <NCollection_IndexedMap.hxx>
#include <NCollection_List.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <algorithm>
using namespace oracle;
using namespace o2d;

static std::string offset(const TopoDS_Face &f, bool open, GeomAbs_JoinType join, const std::vector<double> &d, double alt) {
  std::string s = "[";
  try {
    BRepFill_OffsetWire w(f, join, open);
    for (size_t i = 0; i < d.size(); ++i) {
      if (i) s += ",";
      try {
        w.Perform(d[i], alt);
        s += "{\"done\":" + std::to_string(w.IsDone());
        if (w.IsDone() && !w.Shape().IsNull()) {
          s += ",\"brep\":\"" + escape(text(w.Shape())) + "\"";
          NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> spine, result;
          TopExp::MapShapes(w.Spine(), spine);
          TopExp::MapShapes(w.Shape(), result);
          s += ",\"gen\":[";
          for (int k = 1; k <= spine.Extent(); ++k) {
            std::vector<double> l;
            for (auto o : {TopAbs_FORWARD, TopAbs_REVERSED})
              for (NCollection_List<TopoDS_Shape>::Iterator it(w.GeneratedShapes(spine(k).Oriented(o))); it.More(); it.Next()) l.push_back(result.FindIndex(it.Value()));
            std::sort(l.begin(), l.end());
            s += (k > 1 ? "," : "") + arr(l);
          }
          s += "]";
        }
        s += "}";
      } catch (Standard_Failure const &) { s += "\"throws\""; }
    }
  } catch (Standard_Failure const &) { return "\"throws\""; }
  return s + "]";
}

int main(int argc, char **argv) {
  int random = argc > 1 ? atoi(argv[1]) : 20;
  Out out;
  out.begin("offset2d_wire");
  Rng g(7);
  for (auto &c : cases(random)) {
    for (int turned = 0; turned < 2; ++turned) {
      TopoDS_Shape shape = c.shape;
      if (turned) {
        // The wires run the other way: the parallel on the other side.
        TopLoc_Location l;
        TopoDS_Face old = TopoDS::Face(c.shape), n;
        BRep_Builder b;
        b.MakeFace(n, BRep_Tool::Surface(old, l), Precision::Confusion());
        for (TopoDS_Iterator it(old.Located(TopLoc_Location())); it.More(); it.Next()) b.Add(n, it.Value().Reversed());
        shape = n.Located(old.Location());
      }
      std::string t = text(shape);
      TopoDS_Face f = TopoDS::Face(parse(t));
      std::vector<double> d = {std::round(g.uniform(0.2, 2) * 10) / 10, std::round(g.uniform(1, 5) * 10) / 10, std::round(g.uniform(4, 14) * 10) / 10};
      double alt = c.name == "lshape" || c.name == "lshape-placed" || c.name == "spline" ? 2.5 : 0;
      std::string s = "{\"name\":\"" + c.name + (turned ? "-turned" : "") + "\",\"brep\":\"" + escape(t) + "\",\"open\":" + (c.open ? "true" : "false") + ",\"d\":" + arr(d) + ",\"alt\":" + num(alt) + ",\"r\":[";
      bool first = true;
      for (int o = 0; o <= (c.open ? 1 : 0); ++o)
        for (auto j : {GeomAbs_Arc, GeomAbs_Intersection})
          for (size_t i = 0; i <= d.size(); ++i) {
            // Each distance with an object of its own, then all with one object.
            std::vector<double> x = i < d.size() ? std::vector<double>{d[i]} : d;
            if (i == d.size() && !(c.name == "lshape" || c.name == "rounded" || c.name == "open-zigzag" || c.name == "circle" || c.name == "ellipse")) x.clear();
            s += (first ? "" : ",") + (x.empty() ? std::string("null") : isolated([&] { return offset(f, o, j, x, alt); }, 20));
            first = false;
          }
      out.case_(s + "]}");
    }
  }
  out.end();
}
