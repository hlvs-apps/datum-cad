// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Everything the pave filler and the boolean after it know, step by step, as text:
//   gaps_ds <common|fuse|cut|tuc|section|filler> <a.brep> <b.brep> [steps|last] [fuzzy value]
// `occt-probe ds` prints the same lines for the port; the first line that differs shows where the two part.
#include <BOPAlgo_PaveFiller.hxx>
#include <BOPAlgo_Alerts.hxx>
#include <BOPDS_CommonBlock.hxx>
#include <BOPDS_DS.hxx>
#include <BOPDS_Iterator.hxx>
#include <BRepAlgoAPI_BooleanOperation.hxx>
#include <BRepAlgoAPI_Section.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <Geom2dAdaptor_Curve.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <Message_Report.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopExp.hxx>
#include <TopoDS.hxx>
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

static std::vector<int> sorted(const NCollection_Map<int>& m) { std::vector<int> v; for (NCollection_Map<int>::Iterator i(m); i.More(); i.Next()) v.push_back(i.Value()); std::sort(v.begin(), v.end()); return v; }
static void ints(const char* k, const std::vector<int>& v) { std::printf(" %s[", k); for (std::size_t i = 0; i < v.size(); ++i) std::printf(i ? " %d" : "%d", v[i]); std::printf("]"); }
static void block(const occ::handle<BOPDS_PaveBlock>& p) {
  std::printf(" (o%d e%d v%d %.17g v%d %.17g", p->OriginalEdge(), p->Edge(), p->Pave1().Index(), p->Pave1().Parameter(), p->Pave2().Index(), p->Pave2().Parameter());
  for (NCollection_List<BOPDS_Pave>::Iterator i(p->ExtPaves()); i.More(); i.Next()) std::printf(" x%d %.17g", i.Value().Index(), i.Value().Parameter());
  std::printf(")"); }
static void blocks(const char* k, const NCollection_IndexedMap<occ::handle<BOPDS_PaveBlock>>& m) { std::printf(" %s[", k); for (int i = 1; i <= m.Extent(); ++i) block(m(i)); std::printf("]"); }

static void dump(const char* step, BOPDS_DS& d, bool all) {
  std::printf("== %s\n", step);
  for (int i = all ? 0 : d.NbSourceShapes(); i < d.NbShapes(); ++i) {
    const BOPDS_ShapeInfo& s = d.ShapeInfo(i); if (s.Shape().IsNull()) { std::printf("shape %d null\n", i); continue; }
    std::printf("shape %d %d ref %d flag %d", i, int(s.ShapeType()), s.Reference(), s.Flag());
    if (s.ShapeType() == TopAbs_VERTEX) { const TopoDS_Vertex v = TopoDS::Vertex(s.Shape()); const gp_Pnt p = BRep_Tool::Pnt(v); std::printf(" at %.17g %.17g %.17g tol %.17g", p.X(), p.Y(), p.Z(), BRep_Tool::Tolerance(v)); }
    if (s.ShapeType() == TopAbs_EDGE) { const TopoDS_Edge e = TopoDS::Edge(s.Shape()); double a, b; BRep_Tool::Range(e, a, b); std::printf(" from %.17g to %.17g tol %.17g", a, b, BRep_Tool::Tolerance(e)); }
    if (s.ShapeType() == TopAbs_FACE) std::printf(" tol %.17g", BRep_Tool::Tolerance(TopoDS::Face(s.Shape())));
    if (i >= d.NbSourceShapes() || all) { if (!s.Box().IsVoid()) { double x, y, z, X, Y, Z; s.Box().Get(x, y, z, X, Y, Z); std::printf(" box %.17g %.17g %.17g %.17g %.17g %.17g", x, y, z, X, Y, Z); } }
    std::vector<int> u; for (NCollection_List<int>::Iterator j(s.SubShapes()); j.More(); j.Next()) u.push_back(j.Value()); ints("of", u); std::printf("\n"); }
  { std::vector<std::pair<int, int>> v; for (NCollection_DataMap<int, int>::Iterator i(d.ShapesSD()); i.More(); i.Next()) v.push_back({i.Key(), i.Value()}); std::sort(v.begin(), v.end()); for (auto& p : v) std::printf("same %d %d\n", p.first, p.second); }
  for (auto& x : d.InterfVV()) std::printf("vv %d %d new %d\n", x.Index1(), x.Index2(), x.HasIndexNew() ? x.IndexNew() : -1);
  for (auto& x : d.InterfVE()) std::printf("ve %d %d new %d at %.17g\n", x.Index1(), x.Index2(), x.HasIndexNew() ? x.IndexNew() : -1, x.Parameter());
  for (auto& x : d.InterfVF()) { double u, v; x.UV(u, v); std::printf("vf %d %d new %d at %.17g %.17g\n", x.Index1(), x.Index2(), x.HasIndexNew() ? x.IndexNew() : -1, u, v); }
  auto part = [](const IntTools_CommonPrt& c) { double a, b; c.Range1(a, b); std::printf(" part %d %.17g %.17g", int(c.Type()), a, b); for (int i = 1; i <= c.Ranges2().Length(); ++i) std::printf(" %.17g %.17g", c.Ranges2()(i).First(), c.Ranges2()(i).Last()); std::printf(" at %.17g %.17g\n", c.VertexParameter1(), c.VertexParameter2()); };
  for (auto& x : d.InterfEE()) { std::printf("ee %d %d new %d", x.Index1(), x.Index2(), x.HasIndexNew() ? x.IndexNew() : -1); part(x.CommonPart()); }
  for (auto& x : d.InterfEF()) { std::printf("ef %d %d new %d", x.Index1(), x.Index2(), x.HasIndexNew() ? x.IndexNew() : -1); part(x.CommonPart()); }
  for (auto& x : d.InterfFF()) {
    std::printf("ff %d %d tangent %d\n", x.Index1(), x.Index2(), int(x.TangentFaces()));
    for (auto& c : x.Curves()) { const IntTools_Curve& k = c.Curve(); std::printf("  curve %d range", int(k.Type())); if (k.HasBounds()) { double a, b; gp_Pnt p, q; k.Bounds(a, b, p, q); std::printf(" %.17g %.17g ends %.17g %.17g %.17g %.17g %.17g %.17g", a, b, p.X(), p.Y(), p.Z(), q.X(), q.Y(), q.Z()); }
      std::printf(" tol %.17g %.17g pc %d %d", c.Tolerance(), c.TangentialTolerance(), k.FirstCurve2d().IsNull() ? -1 : int(Geom2dAdaptor_Curve(k.FirstCurve2d()).GetType()), k.SecondCurve2d().IsNull() ? -1 : int(Geom2dAdaptor_Curve(k.SecondCurve2d()).GetType()));
      if (k.Type() == GeomAbs_BSplineCurve) std::printf(" poles %d", GeomAdaptor_Curve(k.Curve()).NbPoles());
      std::vector<int> t; for (NCollection_List<int>::Iterator j(c.TechnoVertices()); j.More(); j.Next()) t.push_back(j.Value()); ints("tv", t);
      for (NCollection_List<occ::handle<BOPDS_PaveBlock>>::Iterator j(c.PaveBlocks()); j.More(); j.Next()) block(j.Value()); std::printf("\n"); }
    for (auto& p : x.Points()) std::printf("  point %.17g %.17g %.17g uv %.17g %.17g %.17g %.17g is %d\n", p.Pnt().X(), p.Pnt().Y(), p.Pnt().Z(), p.Pnt2D1().X(), p.Pnt2D1().Y(), p.Pnt2D2().X(), p.Pnt2D2().Y(), p.Index()); }
  int n = 0; for (auto& l : d.PaveBlocksPool()) { std::printf("pool %d", n++); for (NCollection_List<occ::handle<BOPDS_PaveBlock>>::Iterator j(l); j.More(); j.Next()) { const occ::handle<BOPDS_PaveBlock>& p = j.Value(); block(p); if (p->HasShrunkData()) { double a, b; Bnd_Box x; bool s; p->ShrunkData(a, b, x, s); std::printf(" shrunk %.17g %.17g %d", a, b, int(s)); }
      const occ::handle<BOPDS_CommonBlock> c = d.CommonBlock(p); if (!c.IsNull()) { std::printf(" common{tol %.17g", c->Tolerance()); std::vector<int> f; for (NCollection_List<int>::Iterator k(c->Faces()); k.More(); k.Next()) f.push_back(k.Value()); ints("faces", f); for (NCollection_List<occ::handle<BOPDS_PaveBlock>>::Iterator k(c->PaveBlocks()); k.More(); k.Next()) block(k.Value()); std::printf("}"); } } std::printf("\n"); }
  for (auto& f : d.FaceInfoPool()) { std::printf("face %d", f.Index()); ints("vin", sorted(f.VerticesIn())); ints("von", sorted(f.VerticesOn())); ints("vsc", sorted(f.VerticesSc())); blocks("in", f.PaveBlocksIn()); blocks("on", f.PaveBlocksOn()); blocks("sc", f.PaveBlocksSc()); std::printf("\n"); }
  std::fflush(stdout); }

struct Filler : BOPAlgo_PaveFiller {
  bool steps = false;
  void at(const char* s) { if (steps) dump(s, *myDS, false); }
  void PerformInternal(const Message_ProgressRange& r) override {
    if (!steps) { BOPAlgo_PaveFiller::PerformInternal(r); return; }
    Init(r); if (HasErrors()) return; dump("init", *myDS, true);
    Prepare(r); if (HasErrors()) return; at("prepare");
    PerformVV(r); if (HasErrors()) return; at("vv");
    PerformVE(r); if (HasErrors()) return; UpdatePaveBlocksWithSDVertices(); at("ve");
    PerformEE(r); if (HasErrors()) return; UpdatePaveBlocksWithSDVertices(); at("ee");
    PerformVF(r); if (HasErrors()) return; UpdatePaveBlocksWithSDVertices(); at("vf");
    PerformEF(r); if (HasErrors()) return; UpdatePaveBlocksWithSDVertices(); UpdateInterfsWithSDVertices(); at("ef");
    RepeatIntersection(r); if (HasErrors()) return; at("repeat");
    ForceInterfEE(r); if (HasErrors()) return; at("force_ee");
    ForceInterfEF(r); if (HasErrors()) return; at("force_ef");
    PerformFF(r); if (HasErrors()) return; at("ff");
    UpdateBlocksWithSharedVertices(); myDS->RefineFaceInfoIn(); at("shared");
    MakeSplitEdges(r); if (HasErrors()) return; UpdatePaveBlocksWithSDVertices(); at("split_edges");
    MakeBlocks(r); if (HasErrors()) return; at("blocks");
    CheckSelfInterference(); UpdateInterfsWithSDVertices(); myDS->ReleasePaveBlocks(); myDS->RefineFaceInfoOn(); at("release");
    RemoveMicroEdges(); at("micro");
    MakePCurves(r); if (HasErrors()) return; at("pcurves");
    ProcessDE(r); } };

static void alerts(const char* k, const occ::handle<Message_Report>& r, Message_Gravity g) { for (NCollection_List<occ::handle<Message_Alert>>::Iterator i(r->GetAlerts(g)); i.More(); i.Next()) std::printf("%s %s\n", k, i.Value()->DynamicType()->Name()); }

static void shape(const TopoDS_Shape& s) {
  NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> m; TopExp::MapShapes(s, m); int n[9] = {0}; for (int i = 1; i <= m.Extent(); ++i) ++n[m(i).ShapeType()];
  std::printf("== result\ncount compsolid %d solid %d shell %d face %d wire %d edge %d vertex %d\n", n[1], n[2], n[3], n[4], n[5], n[6], n[7]);
  for (int i = 1; i <= m.Extent(); ++i) { const TopoDS_Shape& x = m(i);
    if (x.ShapeType() == TopAbs_VERTEX) { const gp_Pnt p = BRep_Tool::Pnt(TopoDS::Vertex(x)); std::printf("vertex at %.17g %.17g %.17g tol %.17g\n", p.X(), p.Y(), p.Z(), BRep_Tool::Tolerance(TopoDS::Vertex(x))); }
    if (x.ShapeType() == TopAbs_EDGE) { double a, b; BRep_Tool::Range(TopoDS::Edge(x), a, b); std::printf("edge from %.17g to %.17g tol %.17g o %d\n", a, b, BRep_Tool::Tolerance(TopoDS::Edge(x)), int(x.Orientation())); }
    if (x.ShapeType() == TopAbs_FACE) std::printf("face tol %.17g o %d\n", BRep_Tool::Tolerance(TopoDS::Face(x)), int(x.Orientation())); }
  GProp_GProps v, a; BRepGProp::VolumeProperties(s, v); BRepGProp::SurfaceProperties(s, a); std::printf("volume %.17g\narea %.17g\n", v.Mass(), a.Mass());
  std::printf("valid %d\n", int(BRepCheck_Analyzer(s).IsValid())); }

int main(int n, char** a) {
  if (n < 4) return 2;
  std::string op = a[1]; const bool many = op.back() == '+'; if (many) op.pop_back(); // "+": every sub-shape of the second file is a tool
  const bool steps = n > 4 && !std::strcmp(a[4], "steps"); const double fuzzy = n > 5 ? std::atof(a[5]) : 0;
  BRep_Builder b; TopoDS_Shape s, t; if (!BRepTools::Read(s, a[2], b) || !BRepTools::Read(t, a[3], b)) { std::printf("not read\n"); return 1; }
  NCollection_List<TopoDS_Shape> p, q; p.Append(s); if (many) for (TopoDS_Iterator i(t); i.More(); i.Next()) q.Append(i.Value()); else q.Append(t);
  NCollection_List<TopoDS_Shape> l; l.Append(s); for (const TopoDS_Shape& x : q) l.Append(x);
  Filler f; f.steps = steps; f.SetArguments(l); f.SetRunParallel(false); f.SetNonDestructive(true); if (fuzzy > 0) f.SetFuzzyValue(fuzzy);
  if (op == "section") { BOPAlgo_SectionAttribute x(true, true, true); f.SetSectionAttribute(x); }
  f.Perform(); alerts("error", f.GetReport(), Message_Fail); alerts("warning", f.GetReport(), Message_Warning);
  if (f.HasErrors()) return 0;
  dump("last", *f.PDS(), true); if (op == "filler") return 0;
  BRepAlgoAPI_BooleanOperation o(f); o.SetOperation(op == "common" ? BOPAlgo_COMMON : op == "fuse" ? BOPAlgo_FUSE : op == "cut" ? BOPAlgo_CUT : op == "tuc" ? BOPAlgo_CUT21 : BOPAlgo_SECTION);
  o.SetArguments(p); o.SetTools(q); o.SetRunParallel(false); o.SetNonDestructive(true); if (fuzzy > 0) o.SetFuzzyValue(fuzzy); o.Build();
  alerts("error", o.GetReport(), Message_Fail); alerts("warning", o.GetReport(), Message_Warning); if (o.HasErrors()) return 0; shape(o.Shape());
  if (const char* w = std::getenv("RESULT")) BRepTools::Write(o.Shape(), w); return 0; }
