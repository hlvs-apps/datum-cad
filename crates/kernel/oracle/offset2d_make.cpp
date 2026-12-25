// Oracle for BRepOffsetAPI_MakeOffset: parallels of faces, of single wires and of several wires, on both sides, of the
// contours as they are or turned into arcs and segments, and parallels of parallels. The results are texts of
// BRepTools::Write.
// goldens/offset2d_make_small.json is the output for the arguments "4 small", offset2d_make_tangent.json
// (GeomAbs_Tangent) for "12 tangent".
#include "offset2d_common.hxx"

#include <BRepOffsetAPI_MakeOffset.hxx>
#include <NCollection_IndexedMap.hxx>
#include <NCollection_List.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Iterator.hxx>
#include <algorithm>
using namespace oracle;
using namespace o2d;

/// The result, and for each shape of the input the numbers of what it gave.
static std::string answer(BRepOffsetAPI_MakeOffset &m, const TopoDS_Shape &input, bool gen) {
  std::string s = "{\"done\":" + std::to_string(m.IsDone());
  if (!m.IsDone()) return s + "}";
  TopoDS_Shape r = m.Shape();
  if (r.IsNull()) return s + "}";
  s += ",\"brep\":\"" + escape(text(r)) + "\"";
  if (gen) {
    NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> spine, result;
    TopExp::MapShapes(input, spine);
    TopExp::MapShapes(r, result);
    s += ",\"gen\":[";
    for (int k = 1; k <= spine.Extent(); ++k) {
      std::vector<double> l;
      for (NCollection_List<TopoDS_Shape>::Iterator it(m.Generated(spine(k))); it.More(); it.Next()) l.push_back(result.FindIndex(it.Value()));
      std::sort(l.begin(), l.end());
      s += (k > 1 ? "," : "") + arr(l);
    }
    s += "]";
  }
  return s + "}";
}

/// `kind`: 1 = the wires of the shape are given instead of the face, 2 = SetApprox, 4 = twice: the parallel of the
/// first wire of the parallel.
static std::string offset(const TopoDS_Shape &in, int kind, GeomAbs_JoinType join, bool open, double d, double alt) {
  try {
    BRepOffsetAPI_MakeOffset m;
    if (kind & 1) {
      m.Init(join, open);
      for (TopoDS_Iterator it(in); it.More(); it.Next()) m.AddWire(TopoDS::Wire(it.Value()));
    } else m.Init(TopoDS::Face(in), join, open);
    m.SetApprox(kind & 2);
    m.Perform(d, alt);
    if (!(kind & 4)) return answer(m, in, !(kind & 2));
    if (!m.IsDone()) return "\"not done\"";
    TopExp_Explorer e(m.Shape(), TopAbs_WIRE);
    if (!e.More()) return "\"not done\"";
    BRepOffsetAPI_MakeOffset n(TopoDS::Wire(e.Current()), join, open);
    n.Perform(d / 2, 0);
    return answer(n, e.Current(), true);
  } catch (Standard_Failure const &) { return "\"throws\""; }
}

static TopoDS_Compound wires(const TopoDS_Shape &s) {
  BRep_Builder b;
  TopoDS_Compound c;
  b.MakeCompound(c);
  for (TopExp_Explorer e(s, TopAbs_WIRE); e.More(); e.Next()) b.Add(c, e.Current());
  return c;
}

int main(int argc, char **argv) {
  int random = argc > 1 ? atoi(argv[1]) : 6;
  bool tangent = argc > 2 && std::string(argv[2]) == "tangent", small = argc > 2 && !tangent;
  Out out;
  out.begin("offset2d_make");
  Rng g(11);
  std::vector<Case> list = cases(random);
  // Several wires: beside each other, an island in a hole, and wires that touch.
  auto add = [&](const std::string &n, const std::vector<TopoDS_Wire> &w) { list.push_back({n, bare(w), false}); };
  add("two-squares", {ngon(4, 6, -10, 0), ngon(4, 6, 10, 1)});
  add("two-circles", {circle(5, -8, 0), circle(3, 6, 0)});
  add("island", {ngon(4, 30, 0, 0, M_PI / 4), ngon(6, 14, 1, 0, 0.1, true), ngon(3, 5, 0, 1, 0.3)});
  add("inner-first", {ngon(6, 6, 1, 0, 0.1, true), ngon(4, 30, 0, 0, M_PI / 4), ngon(5, 5, 60, 0, 0.3), ngon(3, 2, 14, 5, 0.3, true)});
  add("same-sense", {ngon(4, 20, 0, 0, M_PI / 4), ngon(5, 6, 2, 1, 0.2)});
  add("row", {ngon(4, 4, 0, 0), ngon(5, 4, 12, 0, 0.1), ngon(6, 4, 24, 0, 0.2), ngon(7, 4, 36, 0, 0.3)});
  {
    TopoDS_Wire o = chain({{2, 3, 0}, {8, 4, 0}, {9, 9, 0}}, false), far = chain({{40, 3, 0}, {48, 4, 0}}, false);
    list.push_back({"open-in-closed", bare({ngon(4, 25, 5, 5, M_PI / 4), o}), false});
    list.push_back({"open-in-closed-and-far", bare({ngon(4, 25, 5, 5, M_PI / 4), o, far}), false});
    list.push_back({"two-open", bare({o, far}), true});
  }
  for (auto &c : list) {
    if (small && std::string(" rounded lshape circle ellipse bezier two-squares circle-in-square arcs1 poly3 open-corner ").find(" " + c.name + " ") == std::string::npos) continue;
    double a = std::round(g.uniform(0.2, 2.5) * 10) / 10, b = std::round(g.uniform(1, 6) * 10) / 10;
    double alt = c.name == "lshape" || c.name == "spline0" ? 1.5 : 0;
    // The two inputs of all calls: the face, and the wires in a compound.
    std::string tf = text(c.shape), tw = text(wires(c.shape));
    TopoDS_Shape f = parse(tf), w = parse(tw);
    std::string s = "{\"name\":\"" + c.name + "\",\"face\":\"" + escape(tf) + "\",\"wires\":\"" + escape(tw) + "\",\"alt\":" + num(alt) + ",\"r\":[";
    bool first = true;
    auto put = [&](int kind, GeomAbs_JoinType j, bool open, double d) {
      if (!first) s += ",";
      first = false;
      s += "{\"kind\":" + std::to_string(kind) + ",\"join\":" + std::to_string((int)j) + ",\"open\":" + (open ? "true" : "false") + ",\"d\":" + num(d) + ",\"r\":";
      std::string r = isolated([&] { return offset(kind & 1 ? w : f, kind, j, open, d, alt); }, 20);
      s += (r.empty() ? "\"crash\"" : r) + "}";
    };
    if (tangent) {
      for (double d : {a, -a, b, -b})
        for (int kind = 0; kind < 2; ++kind)
          for (int o = 0; o <= (c.open ? 1 : 0); ++o) put(kind, GeomAbs_Tangent, o, d);
      out.case_(s + "]}");
      continue;
    }
    for (double d : small ? std::vector<double>{a, -a} : std::vector<double>{a, -a, b, -b}) {
      for (auto j : {GeomAbs_Arc, GeomAbs_Intersection})
        for (int kind = 0; kind < 2; ++kind) put(kind, j, false, d);
      if (small) continue;
      if (c.open) for (auto j : {GeomAbs_Arc, GeomAbs_Intersection}) put(1, j, true, d);
      put(4, GeomAbs_Arc, false, d);
      put(5, GeomAbs_Intersection, false, d);
      put(2, GeomAbs_Arc, false, d);
      put(3, GeomAbs_Arc, false, d);
    }
    out.case_(s + "]}");
  }
  out.end();
}
