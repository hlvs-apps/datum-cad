// Oracle for the tools of TopOpeBRepDS: data structures that TopOpeBRep_DSFiller fills from two solids, before and
// after each tool, and what the tools that only answer say of them.
//
//   make -C oracle bin/topopebrepds_tools && oracle/bin/topopebrepds_tools small > goldens/topopebrepds_tools_small.json
//   oracle/bin/topopebrepds_tools > $OCCT_GOLDENS/topopebrepds_tools.json
//
// A case: `text` (BREP of a compound: the two solids, then the edges that the builder split), `esp` (the splits ON of
// the edges), `stages` (`in` and `out` are data structures), `ask` (answers on the last one). A shape is
// [index in TopExp::MapShapes of the compound, orientation]. An interference of `out` names the one of `in` that it is.
//
// The old booleans crash or hang on some pairs: each case runs in a process of its own, and a pair that fails is left
// out.
#include "oracle.hxx"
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
#include <TopExp.hxx>
#include <TopOpeBRepBuild_Builder.hxx>
#include <TopOpeBRepDS_BuildTool.hxx>
#include <TopOpeBRepDS_Check.hxx>
#include <TopOpeBRepDS_CurvePointInterference.hxx>
#include <TopOpeBRepDS_EXPORT.hxx>
#include <TopOpeBRepDS_EdgeVertexInterference.hxx>
#include <TopOpeBRepDS_FaceEdgeInterference.hxx>
#include <TopOpeBRepDS_Filter.hxx>
#include <TopOpeBRepDS_GapFiller.hxx>
#include <TopOpeBRepDS_HDataStructure.hxx>
#include <TopOpeBRepDS_Reducer.hxx>
#include <TopOpeBRepDS_SolidSurfaceInterference.hxx>
#include <TopOpeBRepDS_SurfaceCurveInterference.hxx>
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

static std::string run(const Case &c) {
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
  TopOpeBRep_DSFiller F;
  HDS h = new TopOpeBRepDS_HDataStructure();
  F.InsertIntersection(S1, S2, h);
  FDSCNX_Prepare(S1, S2, h);

  std::string st;
  std::string last;
  auto stage = [&](const char *name, auto &&f) {
    std::string in = d.ds(h);
    f();
    last = d.ds(h);
    st += (st.empty() ? "" : ",") + std::string("{\"name\":\"") + name + "\",\"in\":" + in + ",\"out\":" + last + "}";
  };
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
  stage("filter_face", [&] { fi.ProcessFaceInterferences(esp); });
  stage("reducer_face", [&] { re.ProcessFaceInterferences(esp); });
  std::string ask = answers(d, h, esp);
  return "{\"name\":\"" + c.name + "\",\"text\":" + esc(text) + ",\"esp\":" + js + ",\"stages\":[" + st + "],\"ask\":" +
         ask + "}";
}

int main(int argc, char **argv) {
  bool small = argc > 1 && std::string(argv[1]) == "small";
  std::vector<Case> cs = cases();
  Out out;
  out.begin("topopebrepds_tools");
  int failed = 0;
  std::fflush(stdout);
  for (size_t i = 0; i < cs.size(); ++i) {
    if (small && i % 37 != 5) continue;
    int fd[2];
    if (pipe(fd)) return 1;
    pid_t p = fork();
    if (p == 0) {
      close(fd[0]);
      alarm(20);
      struct rlimit rl = {4000000000ul, 4000000000ul};
      setrlimit(RLIMIT_AS, &rl);
      std::string s;
      try { s = run(cs[i]); } catch (Standard_Failure const &e) { std::fprintf(stderr, "%zu %s: %s\n", i, cs[i].name.c_str(), e.what()); std::_Exit(2); }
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
    if (st != 0) { std::fprintf(stderr, "%zu %s: status %d\n", i, cs[i].name.c_str(), st); ++failed; continue; }
    out.case_(s);
    std::fflush(stdout);
  }
  out.end();
  std::fprintf(stderr, "%zu cases, %d left out\n", cs.size(), failed);
}
