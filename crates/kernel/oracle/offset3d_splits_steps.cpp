// The class BRepOffset_BuildOffsetFaces of BRepOffset_MakeOffset_1.cxx step by step. The arguments are those that
// BRepOffset_MakeOffset gives it for the bodies of offset3d_splits: "shapes" is the text of a compound with all shapes
// in them; every shape is 4 * its place among the subshapes of the compound + its orientation. "faces", "body" (the
// shape of the analysis), "angle", "asdes" (faces or edges with what lies in them), "eor", "for", "inf" (origins of the
// edges and of the faces, unbounded edges). "steps": after each step the name and size of each map and a hash of its
// content, in which a vertex is its point to 3 digits, an edge its vertices, a face the mean of its vertices, and the
// order plays no role. "other": the same for other addresses in memory, when something comes out different. With an
// argument only the bodies that have it in their name, and with a second one only that offset; "small" gives a few cases
// with many rounds, for goldens/offset3d_splits_small.json. With STEPS set the content of the maps is printed too.
#include "offset3d_planar.hxx"

/// The .cxx defines the two methods of BRepOffset_MakeOffset; here they get another class, and this program has its own.
class MakeOffsetInner {
public:
  static void BuildSplitsOfTrimmedFaces(const List &, const occ::handle<BRepAlgo_AsDes> &, BRepAlgo_Image &, const Message_ProgressRange &);
  static void BuildSplitsOfExtendedFaces(const List &, const BRepOffset_Analyse &, const occ::handle<BRepAlgo_AsDes> &, NCollection_DataMap<TopoDS_Shape, List, TopTools_ShapeMapHasher> &, NCollection_DataMap<TopoDS_Shape, TopoDS_Shape, TopTools_ShapeMapHasher> &, NCollection_DataMap<TopoDS_Shape, TopoDS_Shape, TopTools_ShapeMapHasher> &, BRepAlgo_Image &, const Message_ProgressRange &);
};
#define BRepOffset_MakeOffset MakeOffsetInner
#include <BRepOffset_MakeOffset_1.cxx>
#undef BRepOffset_MakeOffset

using Lists = NCollection_DataMap<TopoDS_Shape, List, TopTools_ShapeMapHasher>;
using Shapes = NCollection_DataMap<TopoDS_Shape, TopoDS_Shape, TopTools_ShapeMapHasher>;

static std::string point(const gp_XYZ &q) {
  std::string r;
  for (int i = 1; i <= 3; ++i) {
    double x = std::round(q.Coord(i) * 1000);
    char b[40];
    if (std::abs(x) > 1e9) std::snprintf(b, sizeof b, "%sinf", x < 0 ? "-" : "");
    else std::snprintf(b, sizeof b, "%lld", (long long)x);
    r += (i > 1 ? "," : "") + std::string(b);
  }
  return r;
}
static std::string label(const TopoDS_Shape &s) {
  if (s.IsNull()) return "null";
  std::vector<std::string> v;
  gp_XYZ c(0, 0, 0);
  for (TopExp_Explorer x(s, TopAbs_VERTEX); x.More(); x.Next()) {
    gp_XYZ q = BRep_Tool::Pnt(TopoDS::Vertex(x.Current())).XYZ();
    v.push_back(point(q));
    c += q;
  }
  std::string r = std::to_string(int(s.ShapeType())) + ":";
  if (s.ShapeType() >= TopAbs_EDGE) {
    std::sort(v.begin(), v.end());
    for (auto &x : v) r += "(" + x + ")";
    return r;
  }
  if (!v.empty()) c /= double(v.size());
  int edges = 0;
  for (TopExp_Explorer x(s, TopAbs_EDGE); x.More(); x.Next()) ++edges;
  return r + std::to_string(edges) + "(" + point(c) + ")";
}
template <class C> static std::string labels(const C &m) {
  std::vector<std::string> v;
  for (typename C::Iterator it(m); it.More(); it.Next()) v.push_back(label(it.Value()));
  std::sort(v.begin(), v.end());
  std::string r;
  for (auto &x : v) r += " " + x;
  return r;
}

struct State {
  std::string out;
  void part(const char *name, std::vector<std::string> v) {
    std::sort(v.begin(), v.end());
    uint64_t h = 1469598103934665603ull;
    for (auto &s : v)
      for (char c : s + "\n") h = (h ^ uint8_t(c)) * 1099511628211ull;
    out += std::string(out.empty() || out.back() == '[' ? "" : ",") + "\"" + name + " " + std::to_string(v.size()) + " " + std::to_string(h) + "\"";
    if (std::getenv("STEPS"))
      for (auto &s : v) std::fprintf(stderr, "  %s %s\n", name, s.c_str());
  }
  template <class M> void map(const char *name, const M &m) {
    std::vector<std::string> v;
    for (typename M::Iterator it(m); it.More(); it.Next()) v.push_back(label(it.Key()) + " ->" + labels(it.Value()));
    part(name, v);
  }
  template <class M> void imap(const char *name, const M &m) {
    std::vector<std::string> v;
    for (int i = 1; i <= m.Extent(); ++i) v.push_back(label(m.FindKey(i)) + " ->" + labels(m(i)));
    part(name, v);
  }
  template <class M> void set(const char *name, const M &m) {
    std::vector<std::string> v;
    for (typename M::Iterator it(m); it.More(); it.Next()) v.push_back(label(it.Value()));
    part(name, v);
  }
  void step(const char *name, BRepOffset_BuildOffsetFaces &b) {
    if (std::getenv("STEPS")) std::fprintf(stderr, "## %s\n", name);
    out += std::string(out.empty() ? "" : ",") + "[\"" + name + "\",[";
    imap("faces", b.myOFImages);
    map("edges", b.myOEImages);
    map("edge_origins", b.myOEOrigins);
    set("invalid_edges", b.myInvalidEdges);
    set("valid_edges", b.myValidEdges);
    set("inverted_edges", b.myInvertedEdges);
    set("edges_to_avoid", b.myEdgesToAvoid);
    set("last_inv_edges", b.myLastInvEdges);
    set("modified_edges", b.myModifiedEdges);
    set("inside_edges", b.myInsideEdges);
    imap("invalid_faces", b.myInvalidFaces);
    map("art_invalid_faces", b.myArtInvalidFaces);
    map("ss_interfs", b.mySSInterfs);
    map("ss_interfs_art", b.mySSInterfsArt);
    imap("faces_to_rebuild", b.myFacesToRebuild);
    set("f_self_reb_avoid", b.myFSelfRebAvoid);
    Lists d;
    for (List::Iterator it(*b.myFaces); it.More(); it.Next()) d.Bind(it.Value(), b.myAsDes->Descendant(it.Value()));
    map("asdes", d);
    if (b.myEdgesOrigins) map("eor", *b.myEdgesOrigins);
    part("solids", {label(b.mySolids)});
    out += "]]";
  }
};

/// The arguments of one call, as the golden has them.
struct Call {
  bool trimmed = false;
  double angle = 0;
  std::string text;
  int body = 0;
  std::vector<int> faces;
  std::vector<std::vector<int>> asdes, eor, orf, inf;
};
static std::vector<Call> calls;

static std::string json(const std::vector<std::vector<int>> &l) {
  std::string o = "[";
  for (auto &x : l) o += (o.size() > 1 ? "," : "") + iarr(x);
  return o + "]";
}

static void record(const List &faces, const BRepOffset_Analyse *a, const occ::handle<BRepAlgo_AsDes> &asdes, const Lists *eor, const Shapes *orf, const Shapes *inf) {
  if (a && !a->NewFaces().IsEmpty()) return;
  TopoDS_Compound c;
  BRep_Builder B;
  B.MakeCompound(c);
  std::vector<std::vector<TopoDS_Shape>> all(1), ad, ev, fv, iv;
  auto list = [](const TopoDS_Shape &k, const List &l) {
    std::vector<TopoDS_Shape> v{k};
    for (List::Iterator it(l); it.More(); it.Next()) v.push_back(it.Value());
    return v;
  };
  for (List::Iterator it(faces); it.More(); it.Next()) {
    all[0].push_back(it.Value());
    ad.push_back(list(it.Value(), asdes->Descendant(it.Value())));
  }
  if (eor)
    for (Lists::Iterator it(*eor); it.More(); it.Next()) ev.push_back(list(it.Key(), it.Value()));
  if (orf)
    for (Shapes::Iterator it(*orf); it.More(); it.Next()) fv.push_back({it.Key(), it.Value()});
  if (inf)
    for (Shapes::Iterator it(*inf); it.More(); it.Next()) iv.push_back({it.Key(), it.Value()});
  if (a) all.push_back({a->myShape});
  Call k;
  k.trimmed = a == nullptr;
  for (auto *l : {&all, &ad, &ev, &fv, &iv})
    for (auto &v : *l)
      for (auto &s : v) B.Add(c, s);
  Index ix(c);
  auto places = [&](const std::vector<std::vector<TopoDS_Shape>> &l) {
    std::vector<std::vector<int>> r;
    for (auto &v : l) {
      r.emplace_back();
      for (auto &s : v) r.back().push_back(ix.of(s));
    }
    return r;
  };
  k.faces = places(all)[0];
  if (a) {
    k.body = ix.of(a->myShape);
    k.angle = a->myAngle;
  }
  k.asdes = places(ad);
  k.eor = places(ev);
  k.orf = places(fv);
  k.inf = places(iv);
  k.text = text(c);
  calls.push_back(k);
}

/// Maps of OCCT are walked in the order of the addresses of the shapes: other blocks taken before give other addresses.
static void otherAddresses(int variant) {
  oracle::Rng g(variant);
  std::vector<void *> p;
  for (int i = 0; i < 3000 * variant; ++i) p.push_back(std::malloc(16 + g.next() % 700));
  for (size_t i = 0; i < p.size(); ++i)
    if (g.next() % 3) std::free(p[i]);
}

/// All steps on the arguments, read back from their text.
static std::string steps(const Call &k, int variant) {
  std::string r = apart([&]() -> std::string {
    alarm(20);
    otherAddresses(variant);
    TopoDS_Shape c = fromText(k.text);
    IMap m;
    TopExp::MapShapes(c, m);
    auto at = [&](int i) { return i < 0 ? TopoDS_Shape() : m(i / 4).Oriented(TopAbs_Orientation(i % 4)); };
    auto lists = [&](const std::vector<std::vector<int>> &l, Lists &o) {
      for (auto &v : l) {
        List x;
        for (size_t i = 1; i < v.size(); ++i) x.Append(at(v[i]));
        o.Bind(at(v[0]), x);
      }
    };
    List faces;
    for (int i : k.faces) faces.Append(at(i));
    occ::handle<BRepAlgo_AsDes> asdes = new BRepAlgo_AsDes();
    for (auto &v : k.asdes)
      for (size_t i = 1; i < v.size(); ++i) asdes->Add(at(v[0]), at(v[i]));
    Lists eor;
    lists(k.eor, eor);
    Shapes orf, inf;
    for (auto &v : k.orf) orf.Bind(at(v[0]), at(v[1]));
    for (auto &v : k.inf) inf.Bind(at(v[0]), at(v[1]));
    BRepAlgo_Image image;
    BRepOffset_BuildOffsetFaces b(image);
    b.SetFaces(faces);
    b.SetAsDesInfo(asdes);
    State st;
    Message_ProgressRange p;
    try {
      if (k.trimmed) {
        // UpdateIntersectedEdges reads this map, which nobody sets in this case.
        b.SetInfEdges(inf);
        b.BuildSplitsOfTrimmedFaces(p);
        b.myEdgesOrigins = nullptr;
        st.step("BuildSplitsOfTrimmedFaces", b);
      } else {
        BRepOffset_Analyse a(at(k.body), k.angle);
        b.SetAnalysis(a);
        b.SetEdgesOrigins(eor);
        b.SetFacesOrigins(orf);
        b.SetInfEdges(inf);
        b.IntersectTrimmedEdges(p);
        st.step("IntersectTrimmedEdges", b);
        NCollection_Map<TopoDS_Shape, TopTools_ShapeMapHasher> avoid;
        for (int i = 1; i <= 10; ++i) {
          b.myInvalidFaces.Clear();
          b.myArtInvalidFaces.Clear();
          b.myInvalidEdges.Clear();
          b.myInvertedEdges.Clear();
          b.mySSInterfs.Clear();
          b.mySSInterfsArt.Clear();
          b.myIntersectionPairs.Clear();
          b.mySolids.Nullify();
          b.myFacesToRebuild.Clear();
          b.myFSelfRebAvoid.Clear();
          b.BuildSplitsOfFaces(p);
          st.step("BuildSplitsOfFaces", b);
          if (b.myInvalidFaces.IsEmpty()) break;
          b.FindFacesToRebuild();
          st.step("FindFacesToRebuild", b);
          if (b.myFacesToRebuild.IsEmpty()) break;
          b.myModifiedEdges.Clear();
          b.IntersectFaces(avoid, p);
          st.step("IntersectFaces", b);
        }
        b.FillGaps(p);
        st.step("FillGaps", b);
        b.FillHistory();
      }
      st.out += ",[\"image\",[";
      Lists im;
      for (List::Iterator it(image.Roots()); it.More(); it.Next())
        if (image.HasImage(it.Value())) im.Bind(it.Value(), image.Image(it.Value()));
      st.map("image", im);
      st.out += "]]";
    } catch (const Standard_Failure &) {
      st.out += std::string(st.out.empty() ? "" : ",") + "\"x\"";
    }
    return "[" + st.out + "]";
  });
  return r;
}

void BRepOffset_MakeOffset::BuildSplitsOfTrimmedFaces(const List &faces, const occ::handle<BRepAlgo_AsDes> &asdes, BRepAlgo_Image &image, const Message_ProgressRange &p) {
  record(faces, nullptr, asdes, nullptr, nullptr, nullptr);
  MakeOffsetInner::BuildSplitsOfTrimmedFaces(faces, asdes, image, p);
}
void BRepOffset_MakeOffset::BuildSplitsOfExtendedFaces(const List &faces, const BRepOffset_Analyse &a, const occ::handle<BRepAlgo_AsDes> &asdes, Lists &eor, Shapes &orf, Shapes &inf, BRepAlgo_Image &image, const Message_ProgressRange &p) {
  record(faces, &a, asdes, &eor, &orf, &inf);
  MakeOffsetInner::BuildSplitsOfExtendedFaces(faces, a, asdes, eor, orf, inf, image, p);
}

int main(int argc, char **argv) {
  oracle::Out out;
  out.begin("offset3d_splits_steps");
  const bool small = argc > 1 && std::string(argv[1]) == "small";
  const std::vector<std::string> few = {"boxes_29 -3 closing", "boxes_8 -3", "boxes_8 -3 closing", "gem_5 -3 closing", "boxes_13 -1", "boxes_19 -3 closing", "corner_out -3 closing"};
  for (auto &m : planar()) {
    if (small ? std::none_of(few.begin(), few.end(), [&](auto &f) { return f.rfind(m.first + " ", 0) == 0; }) : argc > 1 && !std::strstr(m.first.c_str(), argv[1])) continue;
    std::string in;
    TopoDS_Shape s;
    try {
      s = roundTrip(m.second(), in);
    } catch (const Standard_Failure &) {
      continue;
    }
    int nf = count(s, TopAbs_FACE);
    if (nf == 0) continue;
    for (double o : {0.25, 1.0, 3.0, -0.25, -1.0, -3.0})
      for (int closing : {0, nf}) {
        if (argc > 2 && std::atof(argv[2]) != o) continue;
        const std::string name = m.first + " " + num(o) + (closing ? " closing" : "");
        if (small && std::find(few.begin(), few.end(), name) == few.end()) continue;
        // Offsets that crash are not looked at.
        std::string r = apart([&]() -> std::string {
          alarm(60);
          calls.clear();
          TopoDS_Shape t = fromText(in);
          IMap fs;
          TopExp::MapShapes(t, TopAbs_FACE, fs);
          BRepOffset_MakeOffset mo;
          mo.Initialize(t, o, 1e-3, BRepOffset_Skin, true, false, GeomAbs_Intersection, false, false);
          if (closing) mo.AddFace(TopoDS::Face(fs(closing)));
          try {
            if (closing) mo.MakeThickSolid(); else mo.MakeOffsetShape();
          } catch (const Standard_Failure &) {
          }
          std::string l;
          for (auto &k : calls) {
            std::string first = steps(k, 0), others;
            for (int variant = 1; variant < 4; ++variant) {
              std::string v = steps(k, variant);
              if (v != first && others.find(v) == std::string::npos) others += (others.empty() ? "" : ",") + v;
            }
            l += std::string(l.empty() ? "" : ",\n") + "{\"shapes\":" + jstr(k.text) + ",\"trimmed\":" + std::to_string(k.trimmed) + ",\"angle\":" + num(k.angle) + ",\"body\":" + std::to_string(k.body) + ",\"faces\":" + iarr(k.faces) + ",\"asdes\":" + json(k.asdes) + ",\"eor\":" + json(k.eor) + ",\"for\":" + json(k.orf) + ",\"inf\":" + json(k.inf) + ",\"steps\":" + first + ",\"other\":[" + others + "]}";
          }
          return "[" + l + "]";
        });
        if (r != "\"crash\"" && r != "[]") out.case_("{\"name\":\"" + name + "\",\"calls\":" + r + "}");
      }
  }
  out.end();
}
