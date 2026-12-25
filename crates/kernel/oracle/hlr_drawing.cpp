// HLRBRep_Algo and HLRBRep_HLRToShape on the hlr bodies, alone and several at once: the seen parts of every edge, and
// the compounds of every kind of line as text.
#include "hlr_common.hxx"
#include <HLRBRep_Algo.hxx>
#include <HLRBRep_Data.hxx>
#include <HLRBRep_HLRToShape.hxx>
#include <Standard_Failure.hxx>
using namespace oracle;
static std::string text(const TopoDS_Shape& s) {
  if (s.IsNull()) return "null";
  std::ostringstream o;
  BRepTools::Write(s, o, false, false, TopTools_FormatVersion_VERSION_3);
  return hlr::quoted(o.str());
}
static std::string lines(HLRBRep_HLRToShape& d, const TopoDS_Shape& s) {
  std::string r;
  for (int k = 1; k <= 5; k++)
    for (int seen = 1; seen >= 0; seen--)
      for (int in3d = 0; in3d < 2; in3d++) {
        if (in3d && (!s.IsNull() || !seen)) continue;
        r += (r.empty() ? "[" : ",");
        r += text(d.CompoundOfEdges(s, HLRBRep_TypeOfResultingEdge(k), seen, in3d));
      }
  return r + "]";
}
// With an argument: a few bodies from a few views only.
int main(int argc, char**) {
  const bool few = argc > 1;
  Out o;
  o.begin("hlr_drawing");
  const std::vector<hlr::Body> bodies = few ? hlr::few_bodies() : hlr::bodies();
  const std::vector<hlr::View> views = few ? hlr::few_views() : hlr::views();
  std::vector<std::vector<int>> groups;
  auto at = [&](const std::string& n) { for (size_t i = 0; i < bodies.size(); i++) if (bodies[i].name == n) return int(i); throw n; };
  for (size_t i = 0; i < bodies.size(); i++) {
    o.case_("{\"body\":" + str(bodies[i].name) + ",\"text\":" + hlr::quoted(bodies[i].text) + "}");
    groups.push_back({int(i)});
  }
  if (few) {
    groups.push_back({at("bored-box"), at("cylinder-turned")});
  } else {
    groups.push_back({at("box"), at("cylinder-turned")});
    groups.push_back({at("stack"), at("torus")});
    groups.push_back({at("bolt"), at("bored-box"), at("sphere")});
    groups.push_back({at("rounded-box"), at("cone"), at("pipe")});
    groups.push_back({at("dished-box"), at("two-apart"), at("loft"), at("frustum-turned")});
    groups.push_back({at("cross-bored"), at("one-round-face"), at("wedge")});
  }
  for (int iso : {0, 3})
  for (const std::vector<int>& g : groups)
    for (const hlr::View& w : views) {
      if (iso && (few ? w.name != "low" || bodies[g.back()].name != "bored-box" : w.name != "corner" && w.name != "low" && w.name != "eye")) continue;
      std::string names;
      for (int i : g) names += (names.empty() ? "" : ",") + str(bodies[i].name);
      std::string s = "{\"on\":[" + names + "],\"iso\":" + num(iso) + ",\"view\":" + str(w.name) + ",\"persp\":" + (w.persp ? "true" : "false") + ",\"focus\":" + num(w.focus)
        + ",\"ax\":" + arr({w.ax.Direction().X(), w.ax.Direction().Y(), w.ax.Direction().Z(), w.ax.XDirection().X(), w.ax.XDirection().Y(), w.ax.XDirection().Z()});
      try {
        occ::handle<HLRBRep_Algo> a = new HLRBRep_Algo();
        for (int i : g) a->Add(bodies[i].shape, iso);
        a->Projector(hlr::projector(w));
        a->Update();
        a->Hide();
        std::vector<double> parts;
        occ::handle<HLRBRep_Data> d = a->DataStructure();
        for (int e = 1; e <= d->NbEdges(); e++) {
          const HLRAlgo_EdgeStatus& st = d->EDataArray().ChangeValue(e).Status();
          parts.push_back(st.NbVisiblePart());
          for (int k = 1; k <= st.NbVisiblePart(); k++) {
            double p1, p2; float t1, t2;
            const_cast<HLRAlgo_EdgeStatus&>(st).VisiblePart(k, p1, t1, p2, t2);
            for (double x : {p1, double(t1), p2, double(t2)}) parts.push_back(x);
          }
        }
        s += ",\"parts\":" + arr(parts);
        HLRBRep_HLRToShape draw(a);
        s += ",\"lines\":" + lines(draw, TopoDS_Shape());
        if (g.size() > 1) {
          s += ",\"by_shape\":[";
          for (size_t k = 0; k < g.size(); k++) s += (k ? "," : "") + lines(draw, bodies[g[k]].shape);
          s += "]";
          s += ",\"face\":" + lines(draw, TopExp_Explorer(bodies[g[0]].shape, TopAbs_FACE).Current());
        }
      } catch (const Standard_Failure& f) { s += ",\"throws\":" + str(f.what()); }
      o.case_(s + "}");
    }
  o.end();
}
