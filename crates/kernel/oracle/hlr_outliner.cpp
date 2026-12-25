// HLRTopoBRep_OutLiner on the hlr bodies: the outlined shape as text, and which of its edges and vertices belong to
// the outline.
#include "hlr_common.hxx"
#include <HLRTopoBRep_OutLiner.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
using namespace oracle;
static std::string text(const TopoDS_Shape& s) {
  std::ostringstream o;
  BRepTools::Write(s, o, false, false, TopTools_FormatVersion_VERSION_3);
  return hlr::quoted(o.str());
}
int main(int argc, char** argv) {
  const int iso = argc > 1 ? atoi(argv[1]) : 0;
  Out o;
  o.begin("hlr_outliner");
  for (const hlr::Body& b : hlr::bodies()) {
    o.case_("{\"body\":" + str(b.name) + ",\"text\":" + hlr::quoted(b.text) + "}");
    for (const hlr::View& w : hlr::views()) {
      std::string s = "{\"on\":" + str(b.name) + ",\"view\":" + str(w.name) + ",\"persp\":" + (w.persp ? "true" : "false") + ",\"focus\":" + num(w.focus)
        + ",\"ax\":" + arr({w.ax.Direction().X(), w.ax.Direction().Y(), w.ax.Direction().Z(), w.ax.XDirection().X(), w.ax.XDirection().Y(), w.ax.XDirection().Z()});
      try {
        HLRTopoBRep_OutLiner l(b.shape);
        NCollection_DataMap<TopoDS_Shape, BRepTopAdaptor_Tool, TopTools_ShapeMapHasher> mst;
        l.Fill(hlr::projector(w), mst, iso);
        HLRTopoBRep_Data& d = l.DataStructure();
        std::vector<double> flags;
        TopExp_Explorer of(b.shape, TopAbs_FACE);
        for (TopExp_Explorer f(l.OutLinedShape(), TopAbs_FACE); f.More(); f.Next(), of.Next())
          for (TopExp_Explorer e(f.Current(), TopAbs_EDGE); e.More(); e.Next()) {
            const TopoDS_Edge& x = TopoDS::Edge(e.Current());
            const TopoDS_Face& g = TopoDS::Face(of.Current());
            TopoDS_Vertex v1, v2;
            TopExp::Vertices(x, v1, v2);
            flags.push_back(d.IsIntLFaceEdge(g, x) + 2 * d.IsOutLFaceEdge(g, x) + 4 * d.IsIsoLFaceEdge(g, x)
              + (v1.IsNull() ? 0 : 8 * d.IsOutV(v1) + 16 * d.IsIntV(v1)) + (v2.IsNull() ? 0 : 32 * d.IsOutV(v2) + 64 * d.IsIntV(v2)));
          }
        s += ",\"outlined\":" + text(l.OutLinedShape()) + ",\"flags\":" + arr(flags);
      } catch (const Standard_Failure& f) { s += ",\"throws\":" + str(f.what()); }
      o.case_(s + "}");
    }
  }
  o.end();
}
