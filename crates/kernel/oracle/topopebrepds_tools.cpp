// Oracle for the tools of TopOpeBRepDS: data structures that TopOpeBRep_DSFiller fills from two solids, before and
// after each tool, and what the tools that only answer say of them.
//
//   make -C oracle bin/topopebrepds_tools && oracle/bin/topopebrepds_tools small > goldens/topopebrepds_tools_small.json
//   oracle/bin/topopebrepds_tools > $OCCT_GOLDENS/topopebrepds_tools.json
//   oracle/bin/topopebrepds_tools fuzz > $OCCT_GOLDENS/topopebrepds_fuzz.json
//   oracle/bin/topopebrepds_tools rest small > goldens/topopebrepds_rest_small.json
//   oracle/bin/topopebrepds_tools rest > $OCCT_GOLDENS/topopebrepds_rest.json
//
// A case: `text` (BREP of a compound: the two solids, then the edges that the builder split), `esp` (the splits ON of
// the edges), `stages` (`in` and `out` are data structures), `ask` (answers on the last one). A shape is
// [index in TopExp::MapShapes of the compound, orientation]. An interference of `out` names the one of `in` that it is.
//
// With `fuzz` the interferences are changed at random before each tool, to reach what the data structures of these pairs
// do not: other states, shapes and supports, copies, points that are split in two. `out` is "error" where OCCT throws.
//
// With `rest` a case has one data structure, `ds`, and in `rest` what the functions say of it that none of these tools
// calls. `names`: the last entry of all, with the texts for the enumerations.
//
// The old booleans crash or hang on some pairs: each case runs in a process of its own, and a pair that fails is left
// out.
#include "oracle.hxx"
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <NCollection_DataMap.hxx>
#include <NCollection_IndexedMap.hxx>
#include <BRep_Tool.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopOpeBRepBuild_Builder.hxx>
#include <TopOpeBRepDS.hxx>
#include <TopOpeBRepDS_Association.hxx>
#include <TopOpeBRepDS_BuildTool.hxx>
#include <TopOpeBRepDS_Check.hxx>
#include <TopOpeBRepDS_CurveExplorer.hxx>
#include <TopOpeBRepDS_CurvePointInterference.hxx>
#include <TopOpeBRepDS_EXPORT.hxx>
#include <TopOpeBRepDS_EdgeVertexInterference.hxx>
#include <TopOpeBRepDS_FaceEdgeInterference.hxx>
#include <TopOpeBRepDS_Filter.hxx>
#include <TopOpeBRepDS_GapFiller.hxx>
#include <TopOpeBRepDS_GapTool.hxx>
#include <TopOpeBRepDS_HDataStructure.hxx>
#include <TopOpeBRepDS_InterferenceTool.hxx>
#include <TopOpeBRepDS_PointExplorer.hxx>
#include <TopOpeBRepDS_ProcessInterferencesTool.hxx>
#include <TopOpeBRepDS_Reducer.hxx>
#include <TopOpeBRepDS_ShapeWithState.hxx>
#include <TopOpeBRepDS_SolidSurfaceInterference.hxx>
#include <TopOpeBRepDS_SurfaceCurveInterference.hxx>
#include <TopOpeBRepDS_SurfaceExplorer.hxx>
#include <TopOpeBRepDS_TOOL.hxx>
#include <TopOpeBRepDS_connex.hxx>
#include <TopOpeBRepDS_samdom.hxx>
#include <TopOpeBRepTool_GeomTool.hxx>
#include <TopOpeBRepTool_ShapeClassifier.hxx>
#include <TopOpeBRep_DSFiller.hxx>
#include <TopOpeBRepDS_TKI.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <algorithm>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <csignal>
#include <map>
#include <sstream>
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>

using namespace oracle;
typedef occ::handle<TopOpeBRepDS_Interference> HI;
typedef NCollection_List<HI> LI;
typedef occ::handle<TopOpeBRepDS_HDataStructure> HDS;
typedef NCollection_DataMap<TopoDS_Shape, TopOpeBRepDS_ListOfShapeOn1State, TopTools_ShapeMapHasher> MSp;
Standard_EXPORT bool FDSSDM_hass1s2(const TopoDS_Shape &S);
Standard_EXPORT bool FUN_keepFinterference(const TopOpeBRepDS_DataStructure &DS, const HI &I, const TopoDS_Shape &F);

static std::string brep_text(const TopoDS_Shape &s) {
  std::ostringstream os;
  BRepTools::Write(s, os, false, false, TopTools_FormatVersion_VERSION_3);
  return os.str();
}
static TopoDS_Shape brep_read(const std::string &text) {
  std::istringstream is(text);
  TopoDS_Shape s;
  BRep_Builder B;
  BRepTools::Read(s, is, B);
  return s;
}
static std::string esc(const std::string &t) {
  std::string o = "\"";
  for (char c : t) {
    if (c == '\n') o += "\\n";
    else if (c == '\t') o += "\\t";
    else if (c == '"') o += "\\\"";
    else if (c == '\\') o += "\\\\";
    else o += c;
  }
  return o + "\"";
}
static std::string I(int i) { return std::to_string(i); }

struct Dump {
  TopTools_IndexedMapOfShape map;
  std::map<const void *, int> old_ids;  // the interferences of the last dump
  std::vector<HI> alive;                // no address is used again

  std::string shape(const TopoDS_Shape &s) {
    if (s.IsNull()) return "null";
    int i = map.FindIndex(s);
    if (i == 0) { std::fprintf(stderr, "a shape that is not in the compound\n"); std::_Exit(3); }
    return "[" + I(i) + "," + I((int)s.Orientation()) + "]";
  }
  template <class L> std::string shapes(const L &l) {
    std::string r = "[";
    bool f = true;
    for (typename L::Iterator it(l); it.More(); it.Next()) { r += (f ? "" : ",") + shape(it.Value()); f = false; }
    return r + "]";
  }

  std::string ds(const HDS &h) {
    const TopOpeBRepDS_DataStructure &D = h->DS();
    std::map<const void *, int> ids;
    std::string tab;
    auto list = [&](const LI &l) {
      std::string r = "[";
      bool f = true;
      for (LI::Iterator it(l); it.More(); it.Next()) {
        const HI &i = it.Value();
        auto k = ids.find(i.get());
        int id;
        if (k != ids.end()) id = k->second;
        else {
          id = (int)ids.size();
          ids[i.get()] = id;
          alive.push_back(i);
          auto o = old_ids.find(i.get());
          tab += (id ? "," : "") + interference(i, o == old_ids.end() ? -1 : o->second);
        }
        r += (f ? "" : ",") + I(id);
        f = false;
      }
      return r + "]";
    };
    std::string s = "{\"shapes\":[";
    for (int i = 1; i <= D.NbShapes(); ++i) {
      const TopoDS_Shape &S = D.Shape(i, false);
      s += (i > 1 ? "," : "") + std::string("[") + shape(S) + "," + I(D.KeepShape(i, true)) + "," + I(D.AncestorRank(i)) +
           "," + I(D.SameDomainRef(i)) + "," + I((int)D.SameDomainOri(i)) + "," + I(D.SameDomainInd(i)) + "," +
           shapes(D.ShapeSameDomain(i)) + "," + list(D.ShapeInterferences(i, false)) + "]";
    }
    s += "],\"surfaces\":[";
    for (int i = 1; i <= D.NbSurfaces(); ++i) s += (i > 1 ? "," : "") + list(D.SurfaceInterferences(i));
    s += "],\"curves\":[";
    for (int i = 1; i <= D.NbCurves(); ++i) {
      const TopOpeBRepDS_Curve &C = D.Curve(i);
      s += (i > 1 ? "," : "") + std::string("[") + shape(C.Shape1()) + "," + shape(C.Shape2()) + "," + I(C.Keep()) + "," +
           list(D.CurveInterferences(i)) + "]";
    }
    s += "],\"points\":[";
    for (int i = 1; i <= D.NbPoints(); ++i) {
      const TopOpeBRepDS_Point &P = D.Point(i);
      s += (i > 1 ? "," : "") + std::string("[") + num(P.Point().X()) + "," + num(P.Point().Y()) + "," +
           num(P.Point().Z()) + "," + num(P.Tolerance()) + "," + I(P.Keep()) + "," + list(D.PointInterferences(i)) + "]";
    }
    s += "],\"section\":[";
    for (int i = 1; i <= D.NbSectionEdges(); ++i) s += (i > 1 ? "," : "") + shape(D.SectionEdge(i, false));
    s += "],\"interferences\":[" + tab + "]}";
    old_ids = ids;
    return s;
  }

  // [old id, class, state before, after, shape before, after, index before, after, support type, support, geometry type,
  // geometry, GBound, config, parameter]
  static std::string interference(const HI &i, int old) {
    int c = 0, gb = 0, conf = 0;
    double par = 0;
    if (i->IsKind(STANDARD_TYPE(TopOpeBRepDS_EdgeVertexInterference))) c = 5;
    else if (i->IsKind(STANDARD_TYPE(TopOpeBRepDS_FaceEdgeInterference))) c = 6;
    else if (i->IsKind(STANDARD_TYPE(TopOpeBRepDS_ShapeShapeInterference))) c = 4;
    else if (i->IsKind(STANDARD_TYPE(TopOpeBRepDS_CurvePointInterference))) c = 1;
    else if (i->IsKind(STANDARD_TYPE(TopOpeBRepDS_SurfaceCurveInterference))) c = 2;
    else if (i->IsKind(STANDARD_TYPE(TopOpeBRepDS_SolidSurfaceInterference))) c = 3;
    if (c >= 4) {
      auto s = occ::down_cast<TopOpeBRepDS_ShapeShapeInterference>(i);
      gb = s->GBound();
      conf = (int)s->Config();
    }
    if (c == 5) par = occ::down_cast<TopOpeBRepDS_EdgeVertexInterference>(i)->Parameter();
    if (c == 1) par = occ::down_cast<TopOpeBRepDS_CurvePointInterference>(i)->Parameter();
    const TopOpeBRepDS_Transition &t = i->Transition();
    std::string s = "[";
    for (int v : {old, c, (int)t.Before(), (int)t.After(), (int)t.ShapeBefore(), (int)t.ShapeAfter(), t.IndexBefore(),
                  t.IndexAfter(), (int)i->SupportType(), i->Support(), (int)i->GeometryType(), i->Geometry(), gb, conf})
      s += I(v) + ",";
    return s + num(par) + "]";
  }
};

static std::string answers(Dump &d, const HDS &h, const MSp &esp) {
  const TopOpeBRepDS_DataStructure &D = h->DS();
  std::string s = "{";
  // connex
  s += "\"connex\":[";
  bool f = true;
  for (int i = 1; i <= D.NbShapes(); ++i) {
    const TopoDS_Shape &S = D.Shape(i);
    if (S.IsNull()) continue;
    TopAbs_ShapeEnum t = S.ShapeType();
    if (t != TopAbs_EDGE && t != TopAbs_FACE) continue;
    if (!FDSCNX_HasConnexFace(S, h)) continue;
    s += (f ? "" : ",") + std::string("[") + I(i) + "," + d.shapes(FDSCNX_EdgeConnexitySameShape(S, h));
    f = false;
    std::string o = "[";
    if (t == TopAbs_FACE)
      for (TopTools_ListOfShape::Iterator it(FDSCNX_EdgeConnexitySameShape(S, h)); it.More(); it.Next()) {
        TopTools_ListOfShape lf;
        FDSCNX_FaceEdgeConnexFaces(S, it.Value(), h, lf);
        o += (o.size() > 1 ? "," : "") + d.shapes(lf);
      }
    s += "," + o + "]]";
  }
  // samdom, TOOL
  s += "],\"samdom\":[";
  FDSSDM_prepare(h);
  f = true;
  for (int i = 1; i <= D.NbShapes(); ++i) {
    const TopoDS_Shape &S = D.Shape(i);
    if (S.IsNull() || !h->HasSameDomain(S)) continue;
    TopTools_ListOfShape so, dor, l1, l2;
    FDSSDM_s1s2(S, l1, l2);
    FDSSDM_sordor(S, so, dor);
    s += (f ? "" : ",") + std::string("[") + I(i) + "," + d.shapes(l1) + "," + d.shapes(l2) + "," + d.shapes(so) + "," +
         d.shapes(dor) + "]";
    f = false;
  }
  s += "],\"shareg\":[";
  f = true;
  for (int i = 1; i <= D.NbShapes(); ++i) {
    const TopoDS_Shape &S = D.Shape(i);
    if (S.IsNull() || S.ShapeType() != TopAbs_EDGE) continue;
    TopTools_ListOfShape le;
    int n = 0;
    try { n = TopOpeBRepDS_TOOL::EShareG(h, TopoDS::Edge(S), le); } catch (Standard_Failure const &) { n = -1; }
    if (n == 0) continue;
    // a hash of addresses gives their order
    std::vector<int> v;
    for (TopTools_ListOfShape::Iterator it(le); it.More(); it.Next()) v.push_back(D.Shape(it.Value()));
    std::sort(v.begin(), v.end());
    std::string cs = "[";
    for (int j : v) {
      int c = 0;
      bool ok = false;
      if (esp.IsBound(S) && esp.IsBound(D.Shape(j))) ok = TopOpeBRepDS_TOOL::GetConfig(h, esp, i, j, c);
      cs += (cs.size() > 1 ? "," : "") + std::string("[") + I(j) + "," + I(TopOpeBRepDS_TOOL::ShareG(h, i, j)) + "," +
            I(ok) + "," + I(c) + "]";
    }
    s += (f ? "" : ",") + std::string("[") + I(i) + "," + I(n) + "," + cs + "]]";
    f = false;
  }
  s += "],\"esd\":[";
  f = true;
  for (int i = 1; i <= D.NbShapes(); ++i) {
    const TopoDS_Shape &S = D.Shape(i);
    if (S.IsNull() || S.ShapeType() != TopAbs_EDGE || !h->HasSameDomain(S)) continue;
    for (int j = 1; j <= D.NbShapes(); ++j) {
      const TopoDS_Shape &F = D.Shape(j);
      if (F.IsNull() || F.ShapeType() != TopAbs_FACE) continue;
      int k = 0;
      if (!TopOpeBRepDS_TOOL::GetEsd(h, F, i, k)) continue;
      s += (f ? "" : ",") + std::string("[") + I(i) + "," + I(j) + "," + I(k) + "]";
      f = false;
    }
  }
  // redu: the transitions of each edge at each geometry
  s += "],\"tr\":[";
  f = true;
  for (int i = 1; i <= D.NbShapes(); ++i) {
    const TopoDS_Shape &S = D.Shape(i);
    if (S.IsNull() || S.ShapeType() != TopAbs_EDGE) continue;
    TopOpeBRepDS_TKI tki;
    tki.FillOnGeometry(D.ShapeInterferences(i));
    for (tki.Init(); tki.More(); tki.Next()) {
      TopOpeBRepDS_Kind K;
      int G;
      const LI &l = tki.Value(K, G);
      TopAbs_State b, a;
      int ib, bd, ia, ad;
      FUN_ds_GetTr(D, i, G, l, b, ib, bd, a, ia, ad);
      s += (f ? "" : ",") + std::string("[") + I(i) + "," + I((int)K) + "," + I(G) + "," + I((int)b) + "," + I(ib) + "," +
           I(bd) + "," + I((int)a) + "," + I(ia) + "," + I(ad) + "]";
      f = false;
    }
  }
  // Check
  TopOpeBRepDS_Check chk(h);
  bool intg = chk.ChkIntg(), sam = chk.ChkIntgSamDom(), one = chk.OneVertexOnPnt();
  std::ostringstream os;
  chk.PrintIntg(os);
  s += "],\"check\":[" + I(intg) + "," + I(sam) + "," + I(one) + "," + esc(os.str()) + "]}";
  return s;
}

static TopoDS_Shape moved(const TopoDS_Shape &s, const gp_Trsf &t) { return BRepBuilderAPI_Transform(s, t, true).Shape(); }

struct Case { std::string name; TopoDS_Shape a, b; };

static std::vector<Case> cases() {
  std::vector<Case> r;
  TopoDS_Shape box = BRepPrimAPI_MakeBox(gp_Pnt(0, 0, 0), 10, 10, 10).Shape();
  auto tr = [](double x, double y, double z) { gp_Trsf t; t.SetTranslation(gp_Vec(x, y, z)); return t; };
  auto rot = [](double x, double y, double z, double a) {
    gp_Trsf t;
    t.SetRotation(gp_Ax1(gp_Pnt(5, 5, 5), gp_Dir(x, y, z)), a);
    return t;
  };
  // boxes that share planes, edges and vertices
  double off[] = {-5, 0, 3, 10};
  for (double x : off) for (double y : off) for (double z : off) r.push_back({"box-box", box, moved(box, tr(x, y, z))});
  for (double s : {4., 10., 14.})
    for (double z : {-2., 0., 10.}) {
      TopoDS_Shape b = BRepPrimAPI_MakeBox(gp_Pnt(3, 3, z), s, 4, 5).Shape();
      r.push_back({"box-in-box", box, b});
      r.push_back({"box-turned", box, moved(b, rot(0, 0, 1, M_PI / 4))});
      r.push_back({"box-tilted", box, moved(b, rot(1, 2, 3, 0.7))});
    }
  // cylinders: through, tangent to a face, tangent to an edge, on a face
  for (double rad : {2., 5., 6.})
    for (double x : {5., 3., 10.})
      for (double z : {-3., 0., 4.}) {
        TopoDS_Shape c = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, 5, z), gp_Dir(0, 0, 1)), rad, 10).Shape();
        r.push_back({"box-cylinder", box, c});
        if (x == 5.) r.push_back({"box-cylinder-tilted", box, moved(c, rot(1, 1, 0, 0.4))});
      }
  TopoDS_Shape cyl = BRepPrimAPI_MakeCylinder(4, 20).Shape();
  for (double x : {0., 2., 4., 8.}) {
    r.push_back({"cylinder-cylinder", cyl, BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, 0, 5), gp_Dir(0, 0, 1)), 4, 20).Shape()});
    r.push_back({"cylinder-across", cyl, BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(-10, x, 10), gp_Dir(1, 0, 0)), 3, 20).Shape()});
  }
  for (double x : {0., 3., 6., 10.}) {
    r.push_back({"box-sphere", box, BRepPrimAPI_MakeSphere(gp_Pnt(5, 5, x), 4).Shape()});
    r.push_back({"box-cone", box, BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(5, 5, x - 5), gp_Dir(0, 0, 1)), 5, 2, 10).Shape()});
    r.push_back({"box-torus", box, BRepPrimAPI_MakeTorus(gp_Ax2(gp_Pnt(5, 5, x), gp_Dir(0, 0, 1)), 4, 1).Shape()});
    r.push_back({"cylinder-sphere", cyl, BRepPrimAPI_MakeSphere(gp_Pnt(0, 0, x), 4).Shape()});
  }
  // edges and faces that lie along two others: each part of a fused box keeps its own
  auto two = [&](double w, double x, double y, double z) {
    TopoDS_Shape a = BRepPrimAPI_MakeBox(gp_Pnt(x, y, z), w, 10, 10).Shape(),
                 b = BRepPrimAPI_MakeBox(gp_Pnt(x + w, y, z), 10 - w, 10, 10).Shape();
    TopExp_Explorer e(BRepAlgoAPI_Fuse(a, b).Shape(), TopAbs_SOLID);
    return e.Current();
  };
  for (double w : {5., 3.})
    for (double x : {0., -5., 5.})
      for (double z : {0., 10., -4.}) {
        r.push_back({"box-two", box, two(w, x, 0, z)});
        r.push_back({"two-box", two(w, x, 0, z), moved(box, rot(0, 0, 1, M_PI))});
        r.push_back({"two-two", two(w, x, 0, z), moved(two(w, 0, 0, 0), rot(0, 1, 0, M_PI))});
      }
  // boxes and cylinders anywhere
  Rng g(20261225);
  for (int i = 0; i < 40; ++i) {
    TopoDS_Shape b = BRepPrimAPI_MakeBox(gp_Pnt(g.uniform(-3, 8), g.uniform(-3, 8), g.uniform(-3, 8)), g.uniform(2, 12),
                                         g.uniform(2, 12), g.uniform(2, 12)).Shape();
    r.push_back({"random-box", box, moved(b, rot(g.uniform(-1, 1), g.uniform(-1, 1), g.uniform(0.1, 1), g.uniform(0, 3)))});
  }
  return r;
}

static void insert(TopOpeBRep_DSFiller &F, const TopoDS_Shape &a, const TopoDS_Shape &b, const HDS &h) {
  F.Insert(a, b, h);
}

// Changes the interferences as a data structure of other shapes might have them. The indices stay those of shapes of the
// right kind.
static void mutate(const HDS &h, Rng &g, const std::string &tool) {
  TopOpeBRepDS_DataStructure &D = h->ChangeDS();
  std::vector<int> E, F, V;
  for (int i = 1; i <= D.NbShapes(); ++i) {
    if (!D.KeepShape(i)) continue;
    TopAbs_ShapeEnum t = D.Shape(i).ShapeType();
    (t == TopAbs_EDGE ? E : t == TopAbs_FACE ? F : V).push_back(i);
    if (t != TopAbs_EDGE && t != TopAbs_FACE && t != TopAbs_VERTEX) V.pop_back();
  }
  auto pick = [&](const std::vector<int> &v) { return v[g.next() % v.size()]; };
  auto st = [&] { return (TopAbs_State)(g.next() % 8 == 0 ? g.next() % 4 : g.next() % 2); };
  if (E.empty() || F.empty() || V.empty()) return;
  if (tool == "gap_filler") {
    // a point that two curves and an edge have in common becomes two
    for (int n = 0; n < 6; ++n) {
      if (D.NbCurves() == 0 || D.NbPoints() == 0) return;
      LI &lc = D.ChangeCurveInterferences(1 + (int)(g.next() % D.NbCurves()));
      std::vector<HI> pts;
      for (LI::Iterator it(lc); it.More(); it.Next())
        if (it.Value()->GeometryType() == TopOpeBRepDS_POINT) pts.push_back(it.Value());
      if (pts.empty()) continue;
      HI i = pts[g.next() % pts.size()];
      int G = i->Geometry();
      TopOpeBRepDS_Point P = D.Point(G);
      double r = P.Tolerance() * (g.next() % 3 ? 5 : 30);
      gp_Pnt q(P.Point().X() + g.uniform(-r, r), P.Point().Y() + g.uniform(-r, r), P.Point().Z() + g.uniform(-r, r));
      int G2 = D.AddPoint(TopOpeBRepDS_Point(q, P.Tolerance() * g.uniform(0.5, 2)));
      i->SetGeometry(G2);
      for (int e : E) {
        LI add;
        for (LI::Iterator it(D.ShapeInterferences(e)); it.More(); it.Next()) {
          auto c = occ::down_cast<TopOpeBRepDS_CurvePointInterference>(it.Value());
          if (c.IsNull() || c->Geometry() != G || c->GeometryType() != TopOpeBRepDS_POINT) continue;
          add.Append(new TopOpeBRepDS_CurvePointInterference(c->Transition(), c->SupportType(), c->Support(),
                                                             TopOpeBRepDS_POINT, G2, c->Parameter() + g.uniform(-r, r)));
        }
        D.ChangeShapeInterferences(e).Append(add);
      }
    }
    return;
  }
  if (tool == "filter_curve") {
    for (int c = 1; c <= D.NbCurves(); ++c) {
      LI &l = D.ChangeCurveInterferences(c), add;
      for (LI::Iterator it(l); it.More(); it.Next()) {
        if (g.next() % 2) { it.Value()->GeometryType(TopOpeBRepDS_VERTEX); it.Value()->SetGeometry(pick(V)); }
        if (g.next() % 2) continue;
        auto p = occ::down_cast<TopOpeBRepDS_CurvePointInterference>(it.Value());
        if (p.IsNull()) continue;
        TopOpeBRepDS_Transition t = p->Transition();
        if (g.next() % 2) t.Set(st(), st());
        add.Append(new TopOpeBRepDS_CurvePointInterference(t, p->SupportType(), p->Support(), p->GeometryType(),
                                                           p->Geometry(), p->Parameter()));
      }
      l.Append(add);
    }
    return;
  }
  bool face = tool == "filter_face" || tool == "reducer_face" || tool == "double_bound";
  for (int s : face ? F : E) {
    LI &l = D.ChangeShapeInterferences(s);
    std::vector<int> geo;  // the geometries here, so that interferences meet
    for (LI::Iterator it(l); it.More(); it.Next())
      if (it.Value()->GeometryType() == (face ? TopOpeBRepDS_EDGE : TopOpeBRepDS_VERTEX)) geo.push_back(it.Value()->Geometry());
    if (geo.empty()) {
      if (face) for (TopExp_Explorer x(D.Shape(s), TopAbs_EDGE); x.More(); x.Next()) { int k = D.Shape(x.Current()); if (k) geo.push_back(k); }
      else geo.push_back(pick(V));
    }
    if (geo.empty()) continue;
    int more = (int)(g.next() % 4);
    for (int n = 0; n < more; ++n) {
      // two faces that share an edge give a 3d transition, one face a 2d one
      int f = pick(F), G = pick(geo);
      TopOpeBRepDS_Transition t(st(), st(), TopAbs_FACE, TopAbs_FACE);
      if (g.next() % 5 == 0) t.Set(TopAbs_UNKNOWN, TopAbs_UNKNOWN);
      t.Index(f);
      TopOpeBRepDS_Config c = (TopOpeBRepDS_Config)(g.next() % 3);
      if (face) {
        // a face with the edge
        std::vector<int> with;
        for (int k : F) if (k != s) for (TopExp_Explorer x(D.Shape(k), TopAbs_EDGE); x.More(); x.Next()) if (x.Current().IsSame(D.Shape(G))) { with.push_back(k); break; }
        if (!with.empty() && g.next() % 4) { f = pick(with); t.Index(f); }
        l.Append(new TopOpeBRepDS_FaceEdgeInterference(t, f, G, g.next() % 3 == 0, c));
        continue;
      }
      double a, b;
      BRep_Tool::Range(TopoDS::Edge(D.Shape(s)), a, b);
      double p = g.next() % 3 ? g.uniform(a, b) : (g.next() % 2 ? a : b);
      std::vector<int> ef;
      for (TopExp_Explorer x(D.Shape(f), TopAbs_EDGE); x.More(); x.Next()) { int k = D.Shape(x.Current()); if (k) ef.push_back(k); }
      int kind = (int)(g.next() % 4);
      // an edge with the domain of this one, at one of its vertices
      const TopTools_ListOfShape &sd = D.ShapeSameDomain(s);
      if (kind == 0 || (!sd.IsEmpty() && g.next() % 2)) {
        int e = pick(E);
        if (!sd.IsEmpty() && g.next() % 5) {
          TopTools_ListOfShape::Iterator x(sd);
          for (int skip = (int)(g.next() % sd.Extent()); skip > 0; --skip) x.Next();
          e = D.Shape(x.Value());
          TopExp_Explorer v(x.Value(), TopAbs_VERTEX);
          if (g.next() % 2) v.Next();
          if (v.More() && D.Shape(v.Current()) && g.next() % 3) G = D.Shape(v.Current());
        }
        t = TopOpeBRepDS_Transition(st(), st(), TopAbs_EDGE, TopAbs_EDGE);
        t.Index(e);
        l.Append(new TopOpeBRepDS_EdgeVertexInterference(t, e, G, g.next() % 3 == 0, c, p));
        if (g.next() % 2) {
          // the other way round, or on another edge there
          TopOpeBRepDS_Transition o(t.After(), t.Before(), TopAbs_EDGE, TopAbs_EDGE);
          int k = sd.IsEmpty() || g.next() % 2 ? e : D.Shape(g.next() % 2 ? sd.First() : sd.Last());
          o.Index(k);
          l.Append(new TopOpeBRepDS_EdgeVertexInterference(o, k, G, g.next() % 3 == 0, c, p));
        }
      } else if (kind == 1 && D.NbPoints() > 0) {
        bool onf = g.next() % 2 || ef.empty();
        l.Append(new TopOpeBRepDS_CurvePointInterference(t, onf ? TopOpeBRepDS_FACE : TopOpeBRepDS_EDGE,
                                                         onf ? f : pick(ef), TopOpeBRepDS_POINT,
                                                         1 + (int)(g.next() % D.NbPoints()), p));
      } else {
        bool onf = g.next() % 3 == 0 || ef.empty();
        l.Append(new TopOpeBRepDS_EdgeVertexInterference(t, onf ? TopOpeBRepDS_FACE : TopOpeBRepDS_EDGE,
                                                         onf ? f : pick(ef), G, g.next() % 3 == 0, c, p));
      }
    }
    for (LI::Iterator it(l); it.More(); it.Next()) {
      if (g.next() % 6 == 0) {
        TopOpeBRepDS_Transition &t = it.Value()->ChangeTransition();
        t.Set(st(), st(), t.ShapeBefore(), t.ShapeAfter());
      }
      if (g.next() % 12 == 0) {
        auto q = occ::down_cast<TopOpeBRepDS_ShapeShapeInterference>(it.Value());
        if (!q.IsNull()) q->SetGBound(g.next() % 2);
      }
    }
    if (g.next() % 3 == 0 && !l.IsEmpty()) l.Append(HI(l.First()));
    if (tool == "symmetric" || tool == "double_bound") {
      // the same again, from the other side or with another face
      LI add;
      for (LI::Iterator it(l); it.More(); it.Next()) {
        if (g.next() % 3 == 0) continue;
        TopOpeBRepDS_Transition t = it.Value()->Transition();
        int S = it.Value()->Support(), G = it.Value()->Geometry();
        auto fe = occ::down_cast<TopOpeBRepDS_FaceEdgeInterference>(it.Value());
        auto ev = occ::down_cast<TopOpeBRepDS_EdgeVertexInterference>(it.Value());
        if (!fe.IsNull()) add.Append(new TopOpeBRepDS_FaceEdgeInterference(t, pick(F), G, g.next() % 2, fe->Config()));
        if (!ev.IsNull()) {
          t.Set(g.next() % 4 ? t.After() : t.Before(), t.Before(), t.ShapeBefore(), t.ShapeAfter());
          add.Append(new TopOpeBRepDS_EdgeVertexInterference(t, ev->SupportType(), S, G, ev->GBound(), ev->Config(), ev->Parameter()));
        }
      }
      l.Append(add);
    }
  }
}

Standard_EXPORT void FUN_unkeepEsymetrictransitions(LI &LI, const TopOpeBRepDS_DataStructure &BDS, const int SIX);
Standard_EXPORT void FUN_unkeepFdoubleGBoundinterferences(LI &LI, const TopOpeBRepDS_DataStructure &BDS, const int SIX);

// The selections that none of the tools uses, one after the other on the interferences of each shape
static void select(const HDS &h) {
  TopOpeBRepDS_DataStructure &D = h->ChangeDS();
  for (int i = 1; i <= D.NbShapes(); ++i) {
    LI &l = D.ChangeShapeInterferences(i), a, b, c;
    if (l.IsEmpty()) continue;
    int G = l.Last()->Geometry(), S = l.First()->Support();
    FUN_selectGIinterference(l, G, a);
    FUN_selectSIinterference(l, S, b);
    FUN_selectTRAORIinterference(l, TopAbs_REVERSED, c);
    c.Append(l);
    l.Append(b);
    l.Append(c);
    l.Append(a);
  }
}

// A list as JSON
struct Join {
  std::string s;
  void add(const std::string &x) { s += (s.empty() ? "" : ",") + x; }
  std::string arr() const { return "[" + s + "]"; }
};

template <class E> static std::string explored(E &x) {
  Join j;
  for (; x.More(); x.Next()) j.add(I(x.Index()));
  return j.arr();
}

static std::string rest(Dump &d, const HDS &h, const MSp &esp) {
  TopOpeBRepDS_DataStructure &D = h->ChangeDS();
  auto id = [&](const HI &i) { return I(d.old_ids.at(i.get())); };
  auto ids = [&](const LI &l) {
    Join j;
    for (LI::Iterator it(l); it.More(); it.Next()) j.add(id(it.Value()));
    return j.arr();
  };
  std::vector<HI> all(d.old_ids.size());
  for (int i = 1; i <= D.NbSurfaces(); ++i)
    for (LI::Iterator it(D.SurfaceInterferences(i)); it.More(); it.Next()) all[d.old_ids.at(it.Value().get())] = it.Value();
  for (int i = 1; i <= D.NbPoints(); ++i)
    for (LI::Iterator it(D.PointInterferences(i)); it.More(); it.Next()) all[d.old_ids.at(it.Value().get())] = it.Value();
  for (int i = 1; i <= D.NbShapes(); ++i)
    for (LI::Iterator it(D.ShapeInterferences(i, false)); it.More(); it.Next()) all[d.old_ids.at(it.Value().get())] = it.Value();
  for (int i = 1; i <= D.NbCurves(); ++i)
    for (LI::Iterator it(D.CurveInterferences(i)); it.More(); it.Next()) all[d.old_ids.at(it.Value().get())] = it.Value();

  // some have no orientation to each other
  for (int i = 4; i <= D.NbShapes(); i += 4) D.SameDomainOri(i, TopOpeBRepDS_UNSHGEOMETRY);
  Join has, sdm, keepf, tki, edge, asso, make, share, expl;
  FDSSDM_prepare(h);
  TopOpeBRepDS_GapFiller gf(h);
  TopOpeBRepDS_GapTool gt(h);
  for (int i = 1; i <= D.NbShapes(); ++i) {
    const TopoDS_Shape S = D.Shape(i);
    if (S.IsNull()) continue;
    if (FDSSDM_hass1s2(S)) has.add(I(i));
    if (h->HasSameDomain(S)) {
      TopTools_ListOfShape l3, l2;
      TopoDS_Shape oov;
      Join j;
      j.add(I(i));
      j.add(I(FDS_HasSameDomain3d(D, S)));
      j.add(I(FDS_HasSameDomain3d(D, S, &l3)));
      j.add(d.shapes(l3));
      j.add(I(FDS_HasSameDomain2d(D, S)));
      j.add(I(FDS_HasSameDomain2d(D, S, &l2)));
      j.add(d.shapes(l2));
      j.add(I(FUN_ds_getoov(S, h, oov)));
      j.add(d.shape(oov));
      sdm.add(j.arr());
    }
    const LI l = D.ShapeInterferences(i);
    if (l.IsEmpty()) continue;
    if (S.ShapeType() == TopAbs_FACE) {
      Join j;
      for (LI::Iterator it(l); it.More(); it.Next()) j.add(I(FUN_keepFinterference(D, it.Value(), S)));
      keepf.add("[" + I(i) + "," + j.arr() + "]");
    }
    TopOpeBRepDS_TKI t;
    t.FillOnSupport(l);
    Join j;
    for (t.Init(); t.More(); t.Next()) {
      TopOpeBRepDS_Kind K;
      int G;
      const LI &li = t.Value(K, G);
      j.add("[" + I((int)K) + "," + I(G) + "," + ids(li) + "," + I(t.HasInterferences(K, G)) + "," + I(t.HasInterferences(K, G + 1)) + "]");
    }
    t.Clear();
    t.Init();
    tki.add("[" + I(i) + "," + j.arr() + "," + I(t.More()) + "]");
    if (S.ShapeType() == TopAbs_EDGE) {
      LI p;
      for (LI::Iterator it(l); it.More(); it.Next()) if (it.Value()->GeometryType() == TopOpeBRepDS_POINT) p.Append(it.Value());
      Join on, same;
      for (LI::Iterator it(p); it.More(); it.Next()) {
        on.add(I(gf.IsOnEdge(it.Value(), TopoDS::Edge(S))));
        same.add(I(gt.ChangeSameInterferences(it.Value()).Extent()));
      }
      // those of another edge: some are on this one too
      LI o;
      for (const HI &x : all) if (x->GeometryType() == TopOpeBRepDS_POINT) o.Append(x);
      gf.FilterByEdge(TopoDS::Edge(S), o);
      edge.add("[" + I(i) + "," + on.arr() + "," + same.arr() + "," + ids(o) + "]");
    }
  }
  // each with the next of the same parity
  TopOpeBRepDS_Association as;
  size_t n = std::min<size_t>(all.size(), 14);
  for (size_t i = 0; i + 2 < n; ++i) as.Associate(all[i], all[i + 2]);
  for (size_t i = 0; i < n; ++i) {
    std::string r;
    for (size_t k = 0; k < n; ++k) r += as.AreAssociated(all[i], all[k]) ? "1" : "0";
    asso.add("\"" + r + "\"");
  }
  for (const HI &i : all) {
    const TopOpeBRepDS_Transition &t = i->Transition();
    make.add(Dump::interference(MakeCPVInterference(t, i->Support(), i->Geometry(), 0.25, i->GeometryType()), -1));
    make.add(Dump::interference(TopOpeBRepDS_InterferenceTool::MakeSolidSurfaceInterference(t, i->Support(), i->Geometry()), -1));
    make.add(Dump::interference(TopOpeBRepDS_InterferenceTool::MakeFaceCurveInterference(t, i->Support(), i->Geometry(), occ::handle<Geom2d_Curve>()), -1));
    if (i->IsKind(STANDARD_TYPE(TopOpeBRepDS_CurvePointInterference))) {
      HI k = TopOpeBRepDS_InterferenceTool::DuplicateCurvePointInterference(i);
      make.add(Dump::interference(k, -1));
      TopOpeBRepDS_InterferenceTool::Parameter(k, 0.5 * TopOpeBRepDS_InterferenceTool::Parameter(k));
      make.add(Dump::interference(k, -1));
    }
  }
  // two edges of one domain with a split ON in common, and no orientation to each other
  for (int i = 1; i <= D.NbShapes(); ++i) {
    const TopoDS_Shape S = D.Shape(i);
    if (S.IsNull() || S.ShapeType() != TopAbs_EDGE || !h->HasSameDomain(S)) continue;
    for (int j = 1; j <= D.NbShapes(); ++j) {
      const TopoDS_Shape T = D.Shape(j);
      if (i == j || T.IsNull() || T.ShapeType() != TopAbs_EDGE) continue;
      if (!TopOpeBRepDS_TOOL::ShareG(h, i, j)) continue;
      TopoDS_Shape common = esp.IsBound(S) && !esp.Find(S).ListOnState().IsEmpty() ? esp.Find(S).ListOnState().First() : S;
      TopOpeBRepDS_ListOfShapeOn1State a, b;
      a.Split(true);
      b.Split(true);
      if (i % 3) a.ChangeListOnState().Append(T);
      a.ChangeListOnState().Append(common);
      b.ChangeListOnState().Append(S);
      b.ChangeListOnState().Append(common);
      MSp m;
      m.Bind(S, a);
      m.Bind(T, b);
      TopoDS_Shape on;
      bool ok = TopOpeBRepDS_TOOL::ShareSplitON(h, m, i, j, on);
      TopOpeBRepDS_Config ci = D.SameDomainOri(i), cj = D.SameDomainOri(j);
      int c0 = 0, c1 = 0;
      bool g0 = TopOpeBRepDS_TOOL::GetConfig(h, m, i, j, c0);
      D.SameDomainOri(i, TopOpeBRepDS_UNSHGEOMETRY);
      bool g1 = TopOpeBRepDS_TOOL::GetConfig(h, m, i, j, c1);
      D.SameDomainOri(i, ci);
      D.SameDomainOri(j, cj);
      share.add("[" + I(i) + "," + I(j) + "," + I(ok) + "," + d.shape(on) + "," + I(g0) + "," + I(c0) + "," + I(g1) + "," + I(c1) + "]");
    }
  }
  if (D.NbCurves() > 1) D.ChangeKeepCurve(2, false);
  if (D.NbSurfaces() > 1) D.ChangeKeepSurface(2, false);
  if (D.NbPoints() > 1) D.ChangeKeepPoint(2, false);
  for (bool keep : {true, false}) {
    TopOpeBRepDS_CurveExplorer c(D, keep);
    TopOpeBRepDS_SurfaceExplorer u(D, keep);
    TopOpeBRepDS_PointExplorer p(D, keep);
    expl.add(explored(c));
    expl.add(I(c.NbCurve()));
    expl.add(I(c.IsCurve(D.NbCurves() + 1)));
    expl.add(explored(u));
    expl.add(I(u.NbSurface()));
    expl.add(I(u.IsSurface(D.NbSurfaces() + 1)));
    expl.add(explored(p));
    expl.add(I(p.NbPoint()));
    expl.add(I(p.IsPoint(D.NbPoints() + 1)));
  }
  TopOpeBRepDS_ShapeWithState w;
  Join sw;
  sw.add(I(w.State()));
  sw.add(I(w.IsSplitted()));
  TopTools_ListOfShape two;
  two.Append(D.Shape(1));
  two.Append(D.Shape(2));
  w.AddPart(D.Shape(3), TopAbs_IN);
  w.AddParts(two, TopAbs_IN);
  w.AddParts(two, TopAbs_OUT);
  w.AddPart(D.Shape(1), TopAbs_ON);
  w.AddPart(D.Shape(1), TopAbs_UNKNOWN);
  w.SetState(TopAbs_ON);
  w.SetIsSplitted(true);
  for (TopAbs_State s : {TopAbs_IN, TopAbs_OUT, TopAbs_ON, TopAbs_UNKNOWN}) sw.add(d.shapes(w.Part(s)));
  sw.add(I(w.State()));
  sw.add(I(w.IsSplitted()));
  TopOpeBRepDS_Check chk(h);
  chk.ChkIntg();
  Join pr;
  for (int i = 0; i <= D.NbShapes() + 1; ++i) {
    std::ostringstream os;
    chk.PrintShape(i, os);
    pr.add(esc(os.str()));
  }
  return "{\"has\":" + has.arr() + ",\"sdm\":" + sdm.arr() + ",\"keepf\":" + keepf.arr() + ",\"tki\":" + tki.arr() + ",\"edge\":" +
         edge.arr() + ",\"asso\":" + asso.arr() + ",\"make\":" + make.arr() + ",\"share\":" + share.arr() + ",\"explore\":" +
         expl.arr() + ",\"state\":" + sw.arr() + ",\"print\":" + pr.arr() + "}";
}

static std::string names() {
  Join j;
  auto text = [&](const TCollection_AsciiString &a) { j.add(esc(a.ToCString())); };
  for (int i = TopAbs_IN; i <= TopAbs_UNKNOWN; ++i) text(TopOpeBRepDS::SPrint((TopAbs_State)i));
  for (int i = TopAbs_FORWARD; i <= TopAbs_EXTERNAL; ++i) text(TopOpeBRepDS::SPrint((TopAbs_Orientation)i));
  for (int i = 0; i < 3; ++i) text(TopOpeBRepDS::SPrint((TopOpeBRepDS_Config)i));
  for (int i = TopOpeBRepDS_POINT; i <= TopOpeBRepDS_UNKNOWN; ++i) {
    TopOpeBRepDS_Kind k = (TopOpeBRepDS_Kind)i;
    text(TopOpeBRepDS::SPrint(k));
    text(TopOpeBRepDS::SPrint(k, i));
    text(TopOpeBRepDS::SPrint(k, 17 * i, "a", "b"));
    j.add(I(TopOpeBRepDS::IsGeometry(k)));
    j.add(I(TopOpeBRepDS::IsTopology(k)));
    j.add(I(TopOpeBRepDS::KindToShape(k)));
  }
  TopOpeBRepDS_Check chk;
  for (int i = TopAbs_COMPOUND; i <= TopAbs_SHAPE; ++i) {
    TopAbs_ShapeEnum t = (TopAbs_ShapeEnum)i;
    std::ostringstream os;
    chk.PrintShape(t, os);
    j.add(esc(os.str()));
    if (t == TopAbs_SHAPE) continue;
    text(TopOpeBRepDS::SPrint(t));
    text(TopOpeBRepDS::SPrint(t, i));
    j.add(I(TopOpeBRepDS::ShapeToKind(t)));
  }
  for (TopOpeBRepDS_CheckStatus x : {TopOpeBRepDS_OK, TopOpeBRepDS_NOK}) {
    std::ostringstream os;
    chk.Print(x, os);
    j.add(esc(os.str()));
  }
  TopOpeBRepDS_BuildTool T;
  for (int k = 0; k < 2; ++k) {
    j.add(I(T.OverWrite()));
    j.add(I(T.Translate()));
    j.add(I(T.Approximation()));
    T.OverWrite(false);
    T.Translate(false);
    T.ChangeGeomTool().Define(TopOpeBRepTool_BSPLINE1);
  }
  return "{\"names\":" + j.arr() + "}";
}

static std::string run(const Case &c, int fuzz = -1, bool others = false) {
  // The splits of the edges, from one run
  TopoDS_Compound comp;
  BRep_Builder BB;
  BB.MakeCompound(comp);
  BB.Add(comp, c.a);
  BB.Add(comp, c.b);
  std::vector<std::pair<TopoDS_Shape, std::pair<bool, std::vector<TopoDS_Shape>>>> esp0;
  {
    TopOpeBRep_DSFiller F;
    HDS h = new TopOpeBRepDS_HDataStructure();
    insert(F, c.a, c.b, h);
    TopOpeBRepBuild_Builder B((TopOpeBRepDS_BuildTool(TopOpeBRepTool_GeomTool(TopOpeBRepTool_BSPLINE1, true, true, true))));
    B.Perform(h);
    const MSp &m = B.MSplit(TopAbs_ON);
    for (int i = 1; i <= h->NbShapes(); ++i) {
      const TopoDS_Shape &e = h->Shape(i);
      if (e.IsNull() || !m.IsBound(e)) continue;
      const TopOpeBRepDS_ListOfShapeOn1State &l = m.Find(e);
      std::vector<TopoDS_Shape> v;
      for (TopTools_ListOfShape::Iterator it(l.ListOnState()); it.More(); it.Next()) {
        v.push_back(it.Value());
        BB.Add(comp, it.Value());
      }
      esp0.push_back({e, {l.IsSplit(), v}});
    }
  }
  std::string text = brep_text(comp);
  TopoDS_Shape C = brep_read(text);
  TopTools_IndexedMapOfShape m0;
  TopExp::MapShapes(comp, m0);
  Dump d;
  TopExp::MapShapes(C, d.map);
  if (m0.Extent() != d.map.Extent()) std::_Exit(4);
  // the same shape in the compound that was read
  auto now = [&](const TopoDS_Shape &s) { return d.map.FindKey(m0.FindIndex(s)).Oriented(s.Orientation()); };
  MSp esp;
  std::string js = "[";
  for (auto &e : esp0) {
    TopOpeBRepDS_ListOfShapeOn1State l;
    l.Split(e.second.first);
    for (auto &x : e.second.second) l.ChangeListOnState().Append(now(x));
    esp.Bind(now(e.first), l);
    js += (js.size() > 1 ? "," : "") + std::string("[") + d.shape(now(e.first)) + "," + I(e.second.first) + "," +
          d.shapes(l.ListOnState()) + "]";
  }
  js += "]";

  TopoDS_Iterator it(C);
  TopoDS_Shape S1 = it.Value();
  it.Next();
  TopoDS_Shape S2 = it.Value();
  static const char *TOOLS[] = {"gap_filler", "filter_edge", "filter_curve", "reducer_edge", "filter_face", "reducer_face",
                                "symmetric", "double_bound", "select"};
  Rng g(1000003 + fuzz);
  // the tools for edges and faces have more to do
  const std::string tool = fuzz < 0 ? "" : TOOLS[std::vector<int>{0, 1, 3, 4, 5, 1, 3, 5, 3, 5, 2, 4, 3, 3, 6, 7, 8}[fuzz % 17]];
  TopOpeBRep_DSFiller F;
  HDS h = new TopOpeBRepDS_HDataStructure();
  F.InsertIntersection(S1, S2, h);
  FDSCNX_Prepare(S1, S2, h);

  std::string st;
  std::string last;
  auto stage = [&](const char *name, auto &&f) {
    if (fuzz >= 0) {
      if (tool != name) { f(); return; }
      mutate(h, g, tool);
    }
    std::string in = d.ds(h);
    try { f(); last = d.ds(h); } catch (Standard_Failure const &e) {
      if (fuzz < 0) throw;
      last = "\"error\"";
    }
    st += (st.empty() ? "" : ",") + std::string("{\"name\":\"") + name + "\",\"in\":" + in + ",\"out\":" + last + "}";
    // the one tool of this case has run
    if (fuzz >= 0)
      throw "{\"name\":\"" + c.name + "\",\"text\":" + esc(text) + ",\"esp\":" + js + ",\"stages\":[" + st + "]}";
  };
  if (others) {
    FUN_ds_PointToVertex(h);
    std::string in = d.ds(h);
    return "{\"name\":\"" + c.name + "\",\"text\":" + esc(text) + ",\"esp\":" + js + ",\"ds\":" + in + ",\"rest\":" + rest(d, h, esp) + "}";
  }
  stage("gap_filler", [&] { TopOpeBRepDS_GapFiller(h).Perform(); });
  FUN_ds_PointToVertex(h);
  FUN_ds_redusamsha(h);
  FUN_ds_PURGEforE9(h);
  FUN_ds_completeforSE8(h);
  FUN_ds_completeforSE1(h);
  FUN_ds_completeforSE2(h);
  FUN_ds_completeforSE3(h);
  FUN_ds_completeforSE4(h);
  FUN_ds_completeforSE5(h);
  FUN_ds_completeforSE6(h);
  FUN_ds_completeforE7(h);
  FUN_ds_completeforSE9(h);
  FUN_ds_complete1dForSESDM(h);
  TopOpeBRepTool_ShapeClassifier sc;
  TopOpeBRepDS_Filter fi(h, &sc);
  TopOpeBRepDS_Reducer re(h);
  stage("filter_edge", [&] { fi.ProcessEdgeInterferences(); });
  stage("filter_curve", [&] { fi.ProcessCurveInterferences(); });
  stage("reducer_edge", [&] { re.ProcessEdgeInterferences(); });
  if (fuzz >= 0) {
    auto each = [&](TopAbs_ShapeEnum t, auto &&f) {
      TopOpeBRepDS_DataStructure &D = h->ChangeDS();
      for (int i = 1; i <= D.NbShapes(); ++i)
        if (D.KeepShape(i) && D.Shape(i).ShapeType() == t) f(D.ChangeShapeInterferences(i), D, i);
    };
    stage("symmetric", [&] { each(TopAbs_EDGE, FUN_unkeepEsymetrictransitions); });
    stage("double_bound", [&] { each(TopAbs_FACE, FUN_unkeepFdoubleGBoundinterferences); });
    stage("select", [&] { select(h); });
  }
  stage("filter_face", [&] { fi.ProcessFaceInterferences(esp); });
  stage("reducer_face", [&] { re.ProcessFaceInterferences(esp); });
  std::string ask = answers(d, h, esp);
  return "{\"name\":\"" + c.name + "\",\"text\":" + esc(text) + ",\"esp\":" + js + ",\"stages\":[" + st + "],\"ask\":" +
         ask + "}";
}

int main(int argc, char **argv) {
  bool small = argc > 1 && std::string(argv[argc - 1]) == "small";
  bool others = argc > 1 && std::string(argv[1]) == "rest";
  bool fuzz = argc > 1 && std::string(argv[1]) == "fuzz";
  std::vector<Case> cs = cases();
  size_t total = fuzz ? 2400 : cs.size();
  Out out;
  out.begin(others ? "topopebrepds_rest" : "topopebrepds_tools");
  int failed = 0;
  std::fflush(stdout);
  for (size_t k = 0; k < total; ++k) {
    // 245 and 17 have no common factor: each pair meets each tool
    size_t i = k % cs.size();
    // small ones on which every tool but one has something to do
    if (small && others && i != 60 && i != 114) continue;
    if (small && i != 60 && i != 114 && i != 127 && i != 133 && i != 149 && i != 202) continue;
    int fd[2];
    if (pipe(fd)) return 1;
    pid_t p = fork();
    if (p == 0) {
      close(fd[0]);
      alarm(20);
      struct rlimit rl = {4000000000ul, 4000000000ul};
      setrlimit(RLIMIT_AS, &rl);
      std::string s;
      try { s = run(cs[i], fuzz ? (int)k : -1, others); } catch (std::string const &one) { s = one; } catch (Standard_Failure const &e) { std::fprintf(stderr, "%zu %s: %s\n", i, cs[i].name.c_str(), e.what()); std::_Exit(2); }
      size_t at = 0;
      while (at < s.size()) { ssize_t n = write(fd[1], s.data() + at, s.size() - at); if (n <= 0) std::_Exit(5); at += n; }
      close(fd[1]);
      std::_Exit(0);
    }
    close(fd[1]);
    std::string s;
    char b[65536];
    ssize_t n;
    while ((n = read(fd[0], b, sizeof b)) > 0) s.append(b, n);
    close(fd[0]);
    int st = 0;
    waitpid(p, &st, 0);
    if (st != 0) { if (!fuzz) std::fprintf(stderr, "%zu %s: status %d\n", i, cs[i].name.c_str(), st); ++failed; continue; }
    out.case_(s);
    std::fflush(stdout);
  }
  if (others) out.case_(names());
  out.end();
  std::fprintf(stderr, "%zu cases, %d left out\n", total, failed);
}
