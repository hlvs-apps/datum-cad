// HLRBRep_PolyAlgo and HLRBRep_PolyHLRToShape on the hlr bodies with a mesh: every segment with its seen parts, and
// from some views the compounds of every kind of line and the outlined shape as text.
#include "hlr_common.hxx"
#include <BRepMesh_IncrementalMesh.hxx>
#include <HLRAlgo_EdgeStatus.hxx>
#include <HLRAlgo_PolyAlgo.hxx>
#include <HLRBRep_PolyAlgo.hxx>
#include <HLRBRep_PolyHLRToShape.hxx>
#include <Poly_Triangulation.hxx>
#include <Standard_Failure.hxx>
#include <ctime>
using namespace oracle;
static hlr::Body meshed(const hlr::Body& of, double deflection, double angle, bool normals) {
  hlr::Body b = of;
  BRepMesh_IncrementalMesh(b.shape, deflection, false, angle);
  if (normals)
    for (TopExp_Explorer f(b.shape, TopAbs_FACE); f.More(); f.Next()) {
      TopLoc_Location l;
      const occ::handle<Poly_Triangulation>& t = BRep_Tool::Triangulation(TopoDS::Face(f.Current()), l);
      if (!t.IsNull()) t->ComputeNormals();
    }
  std::ostringstream o;
  BRepTools::Write(b.shape, o, true, normals, TopTools_FormatVersion_VERSION_3);
  b.text = o.str();
  b.shape.Nullify();
  std::istringstream i(b.text);
  BRep_Builder bb;
  BRepTools::Read(b.shape, i, bb);
  return b;
}
static std::string text(const TopoDS_Shape& s) {
  if (s.IsNull()) return "null";
  std::ostringstream o;
  BRepTools::Write(s, o, false, false, TopTools_FormatVersion_VERSION_3);
  return hlr::quoted(o.str());
}
static TopoDS_Shape wires() {
  BRep_Builder b;
  TopoDS_Compound c;
  b.MakeCompound(c);
  b.Add(c, BRepBuilderAPI_MakeEdge(gp_Pnt(-9, 3, 4), gp_Pnt(14, 4, 5)).Edge());
  b.Add(c, hlr::ring(4, 7, 5));
  b.Add(c, hlr::moved(BRepBuilderAPI_MakeEdge(hlr::spline({{0, 0, 0}, {4, 3, 10}, {12, 0, 18}, {20, -6, 20}}, false)).Edge(), gp_Dir(1, 0, 1), 40));
  return c;
}
// The curved faces of a body without their shell.
static TopoDS_Shape loose_faces(const TopoDS_Shape& s) {
  BRep_Builder b;
  TopoDS_Compound c;
  b.MakeCompound(c);
  for (TopExp_Explorer f(s, TopAbs_FACE); f.More(); f.Next()) b.Add(c, f.Current());
  return c;
}
// With `time`: only the processor time of a drawing of each group in ms. With `few`: a few bodies from a few views.
int main(int argc, char** argv) {
  const std::string arg = argc > 1 ? argv[1] : "";
  const bool timed = arg == "time", few = arg == "few";
  const std::vector<hlr::View> views = few ? hlr::few_views() : hlr::views();
  Out o;
  o.begin("hlr_polygons");
  std::vector<hlr::Body> bodies;
  std::vector<std::vector<int>> groups;
  auto at = [&](const std::string& n) { for (size_t i = 0; i < bodies.size(); i++) if (bodies[i].name == n) return int(i); throw n; };
  for (const hlr::Body& b : few ? hlr::few_bodies() : hlr::bodies()) bodies.push_back(meshed(b, few ? 1.0 : 0.3, few ? 1.2 : 0.5, b.name == "stack" || b.name == "torus-turned" || (few && b.name == "torus")));
  if (!few) for (const char* n : {"torus", "sphere", "spline-turned", "rounded-box", "cross-bored", "pipe", "bolt"}) {
    // hlr::body leaves the mesh out.
    bodies.push_back(meshed(hlr::body(std::string(n) + "-fine", bodies[at(n)].shape), 0.02, 0.15, false));
  }
  bodies.push_back(meshed(hlr::body("wires", wires()), few ? 1.0 : 0.1, few ? 1.2 : 0.3, false));
  if (!few) bodies.push_back(meshed(hlr::body("loose-faces", loose_faces(bodies[at("dished-box")].shape)), 0.2, 0.4, false));
  for (size_t i = 0; i < bodies.size(); i++) {
    o.case_("{\"body\":" + str(bodies[i].name) + ",\"text\":" + hlr::quoted(bodies[i].text) + "}");
    groups.push_back({int(i)});
  }
  groups.push_back({at(few ? "bored-box" : "box"), at("cylinder-turned"), at("wires")});
  if (!few) {
    groups.push_back({at("stack"), at("torus")});
    groups.push_back({at("bolt"), at("one-round-face"), at("sphere")});
  }
  for (const std::vector<int>& g : groups) {
    double ms = 0;
    for (const hlr::View& w : views) {
      std::string names;
      for (int i : g) names += (names.empty() ? "" : ",") + str(bodies[i].name);
      std::string s = "{\"on\":[" + names + "],\"view\":" + str(w.name) + ",\"persp\":" + (w.persp ? "true" : "false") + ",\"focus\":" + num(w.focus);
      try {
        const clock_t t0 = clock();
        occ::handle<HLRBRep_PolyAlgo> a = new HLRBRep_PolyAlgo();
        for (int i : g) a->Load(bodies[i].shape);
        a->Projector(hlr::projector(w));
        a->Update();
        if (timed) {
          HLRBRep_PolyHLRToShape t;
          t.Update(a);
          t.VCompound(), t.OutLineVCompound(), t.HCompound(), t.OutLineHCompound();
          ms += 1e3 * double(clock() - t0) / CLOCKS_PER_SEC;
          continue;
        }
        std::vector<double> n;
        HLRAlgo_EdgeStatus st;
        int index;
        bool reg1, regn, outl, intl;
        for (a->InitHide(); a->MoreHide(); a->NextHide()) {
          const HLRAlgo_BiPoint::PointsT& p = a->Algo()->Hide(st, index, reg1, regn, outl, intl);
          for (const gp_XYZ& q : {p.Pnt1, p.Pnt2, p.PntP1, p.PntP2}) for (int k = 1; k <= 3; k++) n.push_back(q.Coord(k));
          n.push_back(index);
          n.push_back(reg1 + 2 * regn + 4 * outl + 8 * intl);
          n.push_back(st.NbVisiblePart());
          for (int k = 1; k <= st.NbVisiblePart(); k++) {
            double p1, p2; float t1, t2;
            st.VisiblePart(k, p1, t1, p2, t2);
            n.push_back(p1); n.push_back(p2);
          }
        }
        s += ",\"segments\":" + arr(n);
        if (w.name == "corner" || (w.name == "eye" && !(few && g.size() == 1))) {
          HLRBRep_PolyHLRToShape t;
          t.Update(a);
          s += ",\"lines\":[" + text(t.OutLineVCompound()) + "," + text(t.OutLineHCompound()) + "," + text(t.Rg1LineVCompound()) + "," + text(t.Rg1LineHCompound())
            + "," + text(t.RgNLineVCompound()) + "," + text(t.RgNLineHCompound()) + "," + text(t.VCompound()) + "," + text(t.HCompound()) + "]";
          const TopoDS_Shape of = TopExp_Explorer(bodies[g[0]].shape, bodies[g[0]].name == "wires" ? TopAbs_EDGE : TopAbs_FACE).Current();
          s += ",\"of_a_face\":[" + text(t.OutLineVCompound(of)) + "," + text(t.VCompound(of)) + "]";
          t.Show();
          s += ",\"shown\":[" + text(t.OutLineVCompound()) + "," + text(t.VCompound()) + "]";
          s += ",\"outlined\":" + text(a->OutLinedShape(bodies[g[0]].shape));
        }
      } catch (const Standard_Failure& f) { s += ",\"throws\":" + str(f.what()); }
      if (!timed) o.case_(s + "}");
    }
    if (timed) {
      for (int i : g) std::cerr << bodies[i].name << " ";
      std::cerr << ms / views.size() << "\n";
    }
  }
  o.end();
}
