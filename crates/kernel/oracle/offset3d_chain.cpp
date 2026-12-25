// BRepOffset_Inter3d, BRepOffset_Inter2d and BRepOffset_MakeLoops, called as BRepOffset_MakeOffset calls them, on the
// bodies of offset3d_common.hxx: both joins, with and without the complete intersection, with and without closing faces.
//
// The state before a chain of steps is written as text and read back, then OCCT goes on from what it read. After each
// step the state is written again. O3_FULL=<a case> writes the shapes of that case in full, otherwise only their hash.
#include "offset3d_common.hxx"

#include <BRepLib.hxx>
#include <BRepTools_Quilt.hxx>
#include <GeomAbs_JoinType.hxx>
#include <fstream>
#include <iostream>
#include <sstream>
// The steps are private members of BRepOffset_MakeOffset, and some are static functions of its file.
#define private public
#define protected public
#include <BRepOffset_MakeOffset.cxx>
#undef private
#undef protected

using namespace o3;

using ShapeMap = NCollection_DataMap<TopoDS_Shape, TopoDS_Shape, TopTools_ShapeMapHasher>;
using ListMap = NCollection_DataMap<TopoDS_Shape, List, TopTools_ShapeMapHasher>;
using Chains = NCollection_IndexedDataMap<TopoDS_Shape, List, TopTools_ShapeMapHasher>;
using Offsets = NCollection_DataMap<TopoDS_Shape, BRepOffset_Offset, TopTools_ShapeMapHasher>;
using Ints = std::vector<int>;

static List listOf(const IMap &m) {
  List l;
  for (int i = 1; i <= m.Extent(); ++i) l.Append(m(i));
  return l;
}

/// All shapes of a state, each orientation of a shape on its own.
struct World {
  std::vector<TopoDS_Shape> v;
  NCollection_DataMap<TopoDS_Shape, int, TopTools_ShapeMapHasher> at[4];
  int of(const TopoDS_Shape &s) {
    if (s.IsNull()) return -1;
    auto &m = at[int(s.Orientation())];
    if (!m.IsBound(s)) {
      m.Bind(s, int(v.size()));
      v.push_back(s);
      // The edges of a chain, which is one compound.
      if (s.ShapeType() == TopAbs_COMPOUND)
        for (TopoDS_Iterator it(s); it.More(); it.Next()) of(it.Value());
    }
    return m(s);
  }
};

/// Lists of shapes, and relations that give a list for a shape, by the places of the shapes in a World.
struct State {
  World w;
  std::vector<std::pair<std::string, Ints>> lists;
  struct Rel {
    std::string name;
    int size;
    std::function<bool(const TopoDS_Shape &, List &)> f;
    std::vector<Ints> r;
  };
  std::vector<Rel> rels;
  std::string text_;
  std::vector<TopoDS_Shape> back;

  void list(const std::string &n, const List &l) {
    Ints r;
    for (List::Iterator it(l); it.More(); it.Next()) r.push_back(w.of(it.Value()));
    lists.push_back({n, r});
  }
  void rel(const std::string &n, const ListMap &m) {
    rels.push_back({n, int(m.Extent()), [&m](const TopoDS_Shape &s, List &l) {
                      if (!m.IsBound(s)) return false;
                      l = m(s);
                      return true;
                    }, {}});
  }
  void rel(const std::string &n, const ShapeMap &m) {
    rels.push_back({n, int(m.Extent()), [&m](const TopoDS_Shape &s, List &l) {
                      if (!m.IsBound(s)) return false;
                      l.Append(m(s));
                      return true;
                    }, {}});
  }
  void asDes(const std::string &n, const occ::handle<BRepAlgo_AsDes> &d) {
    rel(n + ".down", d->down);
    rel(n + ".up", d->up);
  }
  void image(const std::string &n, const BRepAlgo_Image &i) {
    list(n + ".roots", i.roots);
    rel(n + ".down", i.down);
    rel(n + ".up", i.up);
  }
  /// The parallel faces, and what is in them: BRepOffset_Offset::Generated reads no more for a face.
  void offsets(const std::string &n, const Offsets &m) {
    IMap sub;
    for (const char *k : {"comp", "added"}) {
      List l = byPlace(k);
      for (List::Iterator it(l); it.More(); it.Next())
        if (m.IsBound(it.Value())) TopExp::MapShapes(m(it.Value()).Face(), sub);
    }
    list(n + ".sub", listOf(sub));
    rels.push_back({n, int(m.Extent()), [&m](const TopoDS_Shape &s, List &l) {
                      if (!m.IsBound(s)) return false;
                      l.Append(m(s).Face());
                      return true;
                    }, {}});
  }
  List byPlace(const std::string &n) const {
    List l;
    for (auto &x : lists)
      if (x.first == n)
        for (int i : x.second) l.Append(w.v[size_t(i)]);
    return l;
  }
  std::string json(bool full) {
    std::vector<IMap> done(rels.size());
    for (size_t i = 0; i < w.v.size(); ++i)
      for (size_t k = 0; k < rels.size(); ++k) {
        TopoDS_Shape s = w.v[i];
        List l;
        if (done[k].Contains(s) || !rels[k].f(s, l)) continue;
        done[k].Add(s);
        Ints r{int(i)};
        for (List::Iterator it(l); it.More(); it.Next()) r.push_back(w.of(it.Value()));
        rels[k].r.push_back(r);
      }
    std::string o = "{\"lists\":{";
    for (size_t k = 0; k < lists.size(); ++k) o += (k ? "," : "") + ("\"" + lists[k].first + "\":") + iarr(lists[k].second);
    o += "},\"rels\":{";
    for (size_t k = 0; k < rels.size(); ++k) {
      if (int(rels[k].r.size()) != rels[k].size) std::fprintf(stderr, "%s: a key is not reached\n", rels[k].name.c_str());
      o += (k ? "," : "") + ("\"" + rels[k].name + "\":[");
      for (size_t j = 0; j < rels[k].r.size(); ++j) o += (j ? "," : "") + iarr(rels[k].r[j]);
      o += "]";
    }
    List all;
    for (auto &s : w.v) all.Append(s);
    text_ = text(compound(all));
    unsigned long long h = 14695981039346656037ull;
    for (unsigned char c : text_) h = (h ^ c) * 1099511628211ull;
    char b[32];
    std::snprintf(b, sizeof b, "%016llx", h);
    return o + "},\"w\":" + (full ? jstr(text_) : "\"" + std::string(b) + "\"") + "}";
  }

  // The state from the text.
  void readBack() {
    std::istringstream is(text_);
    TopoDS_Shape s;
    BRep_Builder B;
    BRepTools::Read(s, is, B);
    back.clear();
    for (TopoDS_Iterator it(s); it.More(); it.Next()) back.push_back(it.Value());
  }
  TopoDS_Shape get(int i) const { return i < 0 ? TopoDS_Shape() : back[size_t(i)]; }
  const std::vector<Ints> &relOf(const std::string &n) const {
    for (auto &r : rels)
      if (r.name == n) return r.r;
    throw Standard_NoSuchObject(n.c_str());
  }
  List getList(const std::string &n) const {
    List l;
    for (auto &x : lists)
      if (x.first == n)
        for (int i : x.second) l.Append(get(i));
    return l;
  }
  IMap getMap(const std::string &n) const {
    IMap m;
    List l = getList(n);
    for (List::Iterator it(l); it.More(); it.Next()) m.Add(it.Value());
    return m;
  }
  ListMap getListMap(const std::string &n) const {
    ListMap m;
    for (auto &r : relOf(n)) {
      List l;
      for (size_t i = 1; i < r.size(); ++i) l.Append(get(r[i]));
      m.Bind(get(r[0]), l);
    }
    return m;
  }
  ShapeMap getShapeMap(const std::string &n) const {
    ShapeMap m;
    for (auto &r : relOf(n)) m.Bind(get(r[0]), get(r[1]));
    return m;
  }
  occ::handle<BRepAlgo_AsDes> getAsDes(const std::string &n) const {
    occ::handle<BRepAlgo_AsDes> d = new BRepAlgo_AsDes();
    d->down = getListMap(n + ".down");
    d->up = getListMap(n + ".up");
    return d;
  }
  BRepAlgo_Image getImage(const std::string &n) const {
    BRepAlgo_Image i;
    i.roots = getList(n + ".roots");
    i.down = getListMap(n + ".down");
    i.up = getShapeMap(n + ".up");
    return i;
  }
  Offsets getOffsets(const std::string &n) const {
    Offsets m;
    for (auto &r : relOf(n)) {
      BRepOffset_Offset o;
      o.myShape = get(r[0]);
      o.myStatus = BRepOffset_Good;
      o.myFace = TopoDS::Face(get(r[1]));
      m.Bind(o.myShape, o);
    }
    return m;
  }
};

static bool full = false;
static const Message_ProgressRange none;

/// What a case is made from.
struct Case {
  double off;
  bool inter;
  GeomAbs_JoinType join;
  double tol = 0, tolAngle = 0;
  bool planar = false, solid = false;
  /// Faces with an offset of their own, by their place in the compound of faces.
  std::vector<std::pair<int, double>> own = {};
};

static void seeds(State &s, const TopoDS_Shape &comp, const IMap &caps, const List &added = List()) {
  List l;
  for (TopExp_Explorer x(comp, TopAbs_FACE); x.More(); x.Next()) l.Append(x.Current());
  s.list("comp", l);
  IMap m;
  TopExp::MapShapes(comp, TopAbs_EDGE, m);
  TopExp::MapShapes(comp, TopAbs_VERTEX, m);
  s.list("sub", listOf(m));
  s.list("caps", listOf(caps));
  // The faces that BRepOffset_Analyse puts between tangent faces with different offsets.
  s.list("added", added);
}

struct Steps {
  std::string o;
  void add(const std::string &n, State &s) { o += ",\"" + n + "\":" + s.json(full); }
};

static BRepOffset_Analyse analyse(const Case &c, const TopoDS_Shape &comp) {
  BRepOffset_Analyse a;
  if (c.join == GeomAbs_Intersection && c.inter && c.planar) {
    NCollection_DataMap<TopoDS_Shape, double, TopTools_ShapeMapHasher> m;
    int i = 0;
    for (TopExp_Explorer x(comp, TopAbs_FACE); x.More(); x.Next(), ++i)
      for (auto &o : c.own)
        if (o.first == i) m.Bind(x.Current(), o.second);
    a.SetOffsetValue(c.off);
    a.SetFaceOffsetMap(m);
  }
  a.Perform(comp, c.tolAngle);
  return a;
}

/// Fails as OCCT does: the steps so far, then "x".
static void guarded(Steps &st, const std::function<void()> &f) {
  try {
    f();
  } catch (const Standard_Failure &) {
    st.o += ",\"x\":true";
  }
}

/// BRepOffset_MakeOffset::BuildOffsetByInter up to the cut faces.
static std::string byInter(const Case &c, const TopoDS_Shape &comp0, const IMap &caps0, const List &added0, const Offsets &sf0) {
  State b;
  seeds(b, comp0, caps0, added0);
  b.offsets("sf", sf0);
  Steps st;
  st.o = "{\"before\":" + b.json(true);
  b.readBack();
  guarded(st, [&] {
    TopoDS_Shape comp = compound(b.getList("comp"));
    IMap caps = b.getMap("caps");
    Offsets sf = b.getOffsets("sf");
    BRepOffset_Analyse an = analyse(c, comp);
    // The added faces are made again.
    List added = an.NewFaces(), read = b.getList("added");
    for (List::Iterator it(added), old(read); it.More() && old.More(); it.Next(), old.Next()) {
      BRepOffset_Offset o = sf(old.Value());
      o.myShape = it.Value();
      sf.UnBind(old.Value());
      sf.Bind(it.Value(), o);
    }
    ShapeMap mes, build;
    List failed, faces = b.getList("comp");
    for (List::Iterator it(added); it.More(); it.Next()) faces.Append(it.Value());
    occ::handle<BRepAlgo_AsDes> d = new BRepAlgo_AsDes(), d2 = new BRepAlgo_AsDes();
    BRepOffset_Inter3d i3(d, TopAbs_IN, c.tol);
    BRepAlgo_Image vv;
    ListMap ee;
    auto snap = [&](const char *n) {
      State s;
      seeds(s, comp, caps, added);
      s.offsets("sf", sf);
      s.list("touched", listOf(i3.TouchedFaces()));
      s.list("new", listOf(i3.NewEdges()));
      s.list("failed", failed);
      s.rel("mes", mes);
      s.rel("build", build);
      s.asDes("d", d);
      s.asDes("d2", d2);
      s.image("vv", vv);
      s.rel("ee", ee);
      st.add(n, s);
    };
    i3.ConnexIntByInt(comp, sf, an, mes, build, failed, none, c.planar);
    snap("connex_int");
    i3.ContextIntByInt(caps, c.off > 0, sf, an, mes, build, failed, none, c.planar);
    snap("context_int");
    Chains dmvv;
    IMap fv;
    for (List::Iterator it(faces); it.More(); it.Next()) {
      TopoDS_Face f = TopoDS::Face(it.Value());
      if (!BRepOffset_Inter2d::ConnexIntByInt(f, sf(f), mes, build, d, d2, c.off, BRep_Tool::Tolerance(f), an, fv, vv, ee, dmvv, none)) {
        st.o += ",\"extent\":false";
        return;
      }
    }
    for (int i = 1; i <= fv.Extent(); ++i) {
      TopoDS_Face f = TopoDS::Face(fv(i));
      BRepOffset_Inter2d::ConnexIntByIntInVert(f, sf(f), mes, build, d, d2, BRep_Tool::Tolerance(f), an, dmvv, none);
    }
    snap("connex_2d");
    bool ok = BRepOffset_Inter2d::FuseVertices(dmvv, d2, vv);
    snap(ok ? "fused_2d" : "not_fused_2d");
    if (!ok) return;

    ListMap origins;
    ShapeMap eTrim, fOrigins;
    IMap news;
    if (!TrimEdges(comp, c.off, an, sf, mes, build, d, d2, news, eTrim, origins)) return;
    List lfe;
    BRepAlgo_Image imoe;
    GetEnlargedFaces(faces, sf, mes, fOrigins, imoe, lfe);
    auto cut = [&](State &s) {
      seeds(s, comp, caps, added);
      s.list("new", listOf(news));
      s.list("lfe", lfe);
      s.offsets("sf", sf);
      s.rel("mes", mes);
      s.asDes("d", d);
      s.image("imoe", imoe);
      s.image("vv", vv);
      s.rel("ee", ee);
    };
    State t;
    cut(t);
    st.o += ",\"trimmed\":" + t.json(true);
    t.readBack();
    comp = compound(t.getList("comp"));
    caps = t.getMap("caps");
    added = t.getList("added");
    news = t.getMap("new");
    lfe = t.getList("lfe");
    sf = t.getOffsets("sf");
    mes = t.getShapeMap("mes");
    d = t.getAsDes("d");
    imoe = t.getImage("imoe");
    vv = t.getImage("vv");
    ee = t.getListMap("ee");
    dmvv.Clear();
    for (List::Iterator it(lfe); it.More(); it.Next()) {
      TopoDS_Face f = TopoDS::Face(it.Value());
      BRepOffset_Inter2d::Compute(d, f, news, BRep_Tool::Tolerance(f), ee, dmvv, none);
    }
    for (int i = 1; i <= caps.Extent(); ++i) {
      TopoDS_Face f = TopoDS::Face(caps(i));
      BRepOffset_Inter2d::Compute(d, f, news, BRep_Tool::Tolerance(f), ee, dmvv, none);
    }
    BRepOffset_Inter2d::FuseVertices(dmvv, d, vv);
    {
      State s;
      cut(s);
      st.add("compute", s);
    }
    if (c.inter && c.planar) return;
    BRepOffset_MakeLoops ml;
    ml.Build(lfe, d, imoe, vv, none);
    State s;
    cut(s);
    st.add("build", s);
  });
  return st.o + "}";
}

/// BRepOffset_MakeOffset::Intersection3D, Intersection2D, MakeLoops and MakeFaces.
static std::string after(const Case &c, const BRepOffset_MakeOffset &m) {
  State b;
  seeds(b, m.myFaceComp, m.myFaces);
  b.asDes("d", m.myAsDes);
  b.image("iof", m.myInitOffsetFace);
  b.image("ioe", m.myInitOffsetEdge);
  b.image("img", m.myImageOffset);
  b.image("vv", m.myImageVV);
  b.rel("ee", m.myEdgeIntEdges);
  Steps st;
  st.o = "{\"before\":" + b.json(true);
  if (c.inter && c.join == GeomAbs_Intersection && c.planar && m.myFaces.IsEmpty() && c.solid) return st.o + "}";
  b.readBack();
  guarded(st, [&] {
    TopoDS_Shape comp = compound(b.getList("comp"));
    IMap caps = b.getMap("caps");
    BRepOffset_Analyse an = analyse(c, comp);
    occ::handle<BRepAlgo_AsDes> d = b.getAsDes("d");
    BRepAlgo_Image iof = b.getImage("iof"), ioe = b.getImage("ioe"), img = b.getImage("img"), vv = b.getImage("vv");
    ListMap ee = b.getListMap("ee");
    BRepOffset_Inter3d i3(d, c.off < 0 ? TopAbs_OUT : TopAbs_IN, c.tol);
    auto snap = [&](const char *n) {
      State s;
      seeds(s, comp, caps);
      s.list("touched", listOf(i3.TouchedFaces()));
      s.list("new", listOf(i3.NewEdges()));
      s.asDes("d", d);
      s.image("iof", iof);
      s.image("ioe", ioe);
      s.image("img", img);
      s.image("vv", vv);
      st.add(n, s);
    };
    List faces;
    MakeList(faces, iof, caps);
    if (!caps.IsEmpty() && c.join == GeomAbs_Arc) {
      i3.ContextIntByArc(caps, c.off < 0, an, iof, ioe, none);
      snap("context_arc");
    }
    if (c.inter) {
      i3.CompletInt(faces, iof, none);
      snap("complet");
      if (c.join == GeomAbs_Intersection) BRepOffset_Tool::CorrectOrientation(comp, i3.NewEdges(), d, iof, c.off);
    } else {
      i3.ConnexIntByArc(faces, comp, an, iof, none);
      snap("connex_arc");
    }
    IMap &modif = i3.TouchedFaces();
    Chains dmvv;
    for (int i = 1; i <= modif.Extent(); ++i) BRepOffset_Inter2d::Compute(d, TopoDS::Face(modif(i)), i3.NewEdges(), c.tol, ee, dmvv, none);
    if (!modif.IsEmpty()) {
      BRepOffset_Inter2d::FuseVertices(dmvv, d, vv);
      snap("inter2d");
    }
    if (c.inter && c.join == GeomAbs_Intersection && c.planar) return;
    List lf;
    for (int i = 1; i <= modif.Extent(); ++i)
      if (!caps.Contains(modif(i))) lf.Append(modif(i));
    BRepOffset_MakeLoops ml;
    ml.Build(lf, d, img, vv, none);
    snap("loops");
    ml.BuildOnContext(listOf(caps), an, d, img, !(c.off > 0), none);
    snap("context_loops");
    if (modif.IsEmpty()) return;
    List lof;
    for (List::Iterator it(iof.Roots()); it.More(); it.Next()) {
      TopoDS_Face f = TopoDS::Face(iof.Image(it.Value()).First());
      if (!img.HasImage(f)) lof.Append(f);
    }
    ml.BuildFaces(lof, d, img, none);
    snap("faces");
  });
  return st.o + "}";
}

/// BRepOffset_MakeOffset::MakeOffsetShape up to the parallel faces.
static std::string run(Case c, const TopoDS_Shape &s, const std::vector<int> &caps) {
  BRepOffset_MakeOffset m;
  m.Initialize(s, c.off, 1e-3, BRepOffset_Skin, c.inter, false, c.join);
  for (auto &o : c.own) m.SetOffsetOnFace(TopoDS::Face(face(s, o.first)), o.second);
  for (int i : caps) m.AddFace(TopoDS::Face(face(s, i)));
  try {
    m.myIsPlanar = m.IsPlanar();
    m.SetFaces();
    m.SetFacesWithOffset();
    m.BuildFaceComp();
    if (!m.myFaces.IsEmpty()) {
      RemoveCorks(m.myShape, m.myOriginalFaces);
      RemoveCorks(m.myFaceComp, m.myFaces);
    }
    if (!m.CheckInputData(none) || m.myError != BRepOffset_NoError) return "\"input\"";
    EvalMax(m.myShape, m.myTol);
    c.tol = m.myTol;
    c.tolAngle = 4 * std::asin(std::min(m.myTol / (std::abs(m.myOffset * 0.5) + Precision::Confusion()), 1.0));
    c.planar = m.myIsPlanar;
    c.solid = IsSolid(m.myShape);
    c.own.clear();
    int at = 0;
    for (TopExp_Explorer x(m.myFaceComp, TopAbs_FACE); x.More(); x.Next(), ++at)
      if (m.myFaceOffset.IsBound(x.Current())) c.own.push_back({at, m.myFaceOffset(x.Current())});
    m.myAnalyse = analyse(c, m.myFaceComp);
    for (TopExp_Explorer x(m.myFaceComp, TopAbs_EDGE); x.More(); x.Next()) {
      const auto &l = m.myAnalyse.Type(TopoDS::Edge(x.Current()));
      if (!l.IsEmpty() && l.Last().Type() == ChFiDS_Mixed) return "\"mixed\"";
    }
    m.UpdateFaceOffset();
    std::string o = "{\"tol\":" + oracle::num(c.tol) + ",\"angle\":" + oracle::num(c.tolAngle) + ",\"planar\":" + std::to_string(c.planar) + ",\"solid\":" + std::to_string(c.solid) + ",\"own\":[";
    for (size_t i = 0; i < c.own.size(); ++i) o += (i ? ",[" : "[") + std::to_string(c.own[i].first) + "," + oracle::num(c.own[i].second) + "]";
    o += "]";
    if (c.join == GeomAbs_Arc) m.BuildOffsetByArc(none);
    else {
      Offsets sf;
      m.MakeOffsetFaces(sf, none);
      o += ",\"by_inter\":" + byInter(c, m.myFaceComp, m.myFaces, m.myAnalyse.NewFaces(), sf);
      m.BuildOffsetByInter(none);
    }
    if (m.myError == BRepOffset_NoError) o += ",\"after\":" + after(c, m);
    return o + "}";
  } catch (const Standard_Failure &) {
    return "\"x\"";
  }
}

int main() {
  const char *only = std::getenv("O3_FULL");
  oracle::Out out;
  out.begin("offset3d_chain");
  oracle::Rng rng(20261226);
  for (auto &b : bodies()) {
    IMap m;
    TopExp::MapShapes(b.s, TopAbs_FACE, m);
    int n = m.Extent();
    for (int k = 0; k < 24; ++k) {
      Case c;
      c.inter = k % 4 == 1 || k % 4 == 3 || (k > 13 && k < 18);
      c.join = k % 4 < 2 && (k < 14 || k > 17) ? GeomAbs_Arc : GeomAbs_Intersection;
      c.off = (k / 4 % 2 ? -1 : 1) * (k < 8 ? 0.6 : rng.uniform(0.2, 1.4));
      std::vector<int> caps;
      // From 14 on some faces have an offset of their own.
      if (k > 13)
        for (int i = 1; i <= n; ++i)
          if (rng.next() % 3 == 0) c.own.push_back({i, rng.next() % 2 ? 0.0 : c.off * rng.uniform(0.3, 1.8)});
      if (k >= 4 && n > 1 && (k < 14 || k % 2)) {
        caps.push_back(1 + int(rng.next() % n));
        if (k >= 10 && n > 3) {
          int o = 1 + int(rng.next() % n);
          if (o != caps[0]) caps.push_back(o);
        }
      }
      std::string name = b.name + "/" + std::to_string(k);
      if (only && name != only) continue;
      // The port differs there in the last digits of a pcurve, which a hash cannot show.
      full = only != nullptr || name == "loft_ruled/19";
      out.case_("{\"name\":" + oracle::str(name) + ",\"off\":" + oracle::num(c.off) + ",\"inter\":" + std::to_string(c.inter) + ",\"arc\":" + std::to_string(c.join == GeomAbs_Arc) + ",\"r\":" + apart([&] { return run(c, b.s, caps); }) + "}");
    }
  }
  out.end();
}
