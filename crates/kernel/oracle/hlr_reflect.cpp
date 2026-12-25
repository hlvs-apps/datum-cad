// HLRAppli_ReflectLines on the hlr bodies: the outlines and other edges in space, as text.
#include "hlr_common.hxx"
#include <HLRAppli_ReflectLines.hxx>
#include <Standard_Failure.hxx>
using namespace oracle;
static std::string text(const TopoDS_Shape& s) {
  if (s.IsNull()) return "null";
  std::ostringstream o;
  BRepTools::Write(s, o, false, false, TopTools_FormatVersion_VERSION_3);
  return hlr::quoted(o.str());
}
int main() {
  Out o;
  o.begin("hlr_reflect");
  const double axes[][9] = {{1, 1, 1, 0, 0, 0, 0, 0, 1}, {-3, 1, 0.4, 5, 2, 1, 0, 0, 1}, {0.2, 0.1, -1, 1, 1, 1, 1, 0, 0}, {0, 1, 0, 0, 0, 0, 0, 0, 1}};
  for (const hlr::Body& b : hlr::bodies()) {
    o.case_("{\"body\":" + str(b.name) + ",\"text\":" + hlr::quoted(b.text) + "}");
    for (const double* x : axes) {
      std::string s = "{\"on\":" + str(b.name) + ",\"axes\":" + arr(std::vector<double>(x, x + 9));
      try {
        HLRAppli_ReflectLines r(b.shape);
        r.SetAxes(x[0], x[1], x[2], x[3], x[4], x[5], x[6], x[7], x[8]);
        r.Perform();
        // One after the other: each raises tolerances of vertices that the next ones share.
        s += ",\"lines\":[" + text(r.GetResult());
        s += "," + text(r.GetCompoundOf3dEdges(HLRBRep_OutLine, false, true));
        s += "," + text(r.GetCompoundOf3dEdges(HLRBRep_Sharp, true, true));
        s += "," + text(r.GetCompoundOf3dEdges(HLRBRep_Rg1Line, true, true));
        s += "," + text(r.GetCompoundOf3dEdges(HLRBRep_Sharp, false, false)) + "]";
      } catch (const Standard_Failure& f) { s += ",\"throws\":" + str(f.what()); }
      o.case_(s + "}");
    }
  }
  o.end();
}
