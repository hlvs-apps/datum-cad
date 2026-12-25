// BRepOffsetAPI_MakeEvolved: profiles led along wires and faces, on both sides of the spine, open and closed.
#include "brepfill_common.hxx"

#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepOffsetAPI_MakeEvolved.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <gp_Pln.hxx>

static oracle::Out out;
static bool volume = false;

static TopoDS_Shape together(const NCollection_List<TopoDS_Shape>& l) {
  TopoDS_Compound c;
  BRep_Builder b;
  b.MakeCompound(c);
  for (const TopoDS_Shape& s : l) b.Add(c, s);
  return c;
}

static void run(const string& name, const TopoDS_Shape& spine, const TopoDS_Wire& profile, bool axe, bool solid) {
  // CASE names the one case that is wanted.
  const char* only = std::getenv("CASE");
  if (only && name != only) return;
  std::fflush(stdout);
  std::fprintf(stderr, "%s\n", name.c_str());
  const TopoDS_Shape s = reread(spine);
  const TopoDS_Wire p = TopoDS::Wire(reread(profile));
  string j = "{\"name\":" + oracle::str(name) + ",\"spine\":" + shape_json(s) + ",\"profile\":" + shape_json(p) + ",\"axe\":" + yes(axe) + ",\"solid\":" + yes(solid);
  started = j;
  try {
    BRepOffsetAPI_MakeEvolved mk(s, p, GeomAbs_Arc, axe, solid, false, 1e-7, volume);
    const TopoDS_Shape r = mk.Shape();
    j += ",\"result\":" + shape_json(r);
    if (!volume) {
      j += ",\"top\":" + shape_json(mk.Top()) + ",\"bottom\":" + shape_json(mk.Bottom()) + ",\"counts\":[";
      NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> ms, mp;
      for (TopAbs_ShapeEnum k : {TopAbs_EDGE, TopAbs_VERTEX}) { TopExp::MapShapes(s, k, ms); TopExp::MapShapes(p, k, mp); }
      string some;
      for (int a = 1; a <= ms.Extent(); ++a)
        for (int b = 1; b <= mp.Extent(); ++b) {
          const auto& l = mk.GeneratedShapes(ms(a), mp(b));
          j += string(a + b > 2 ? "," : "") + std::to_string(l.Size());
          if (b == 1 && (a == 1 || a == ms.Extent())) some += string(some.empty() ? "" : ",") + shape_json(together(l));
        }
      j += "],\"generated\":[" + some + "]";
    }
    j += ",\"valid\":" + string(yes(!r.IsNull() && BRepCheck_Analyzer(r).IsValid()));
    out.case_(j + "}");
  } catch (const Standard_Failure& e) {
    out.case_(j + ",\"error\":" + esc(e.what()) + "}");
  }
}

// A profile in the plane x = 0; an edge that bends is an arc through the point between its ends.
static TopoDS_Wire bent(const vector<gp_Pnt>& p, const vector<int>& arcs, bool close = false) {
  BRepBuilderAPI_MakeWire m;
  const size_t n = p.size();
  for (size_t i = 0; i + (close ? 0 : 1) < n; ++i) {
    const gp_Pnt &a = p[i], &b = p[(i + 1) % n];
    bool arc = false;
    for (int k : arcs) arc |= k == int(i);
    if (!arc) { m.Add(BRepBuilderAPI_MakeEdge(a, b).Edge()); continue; }
    const gp_Vec d(a, b);
    const gp_Pnt mid = a.Translated(d * 0.5 + gp_Vec(0, -d.Z(), d.Y()) * 0.2);
    m.Add(BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(a, mid, b).Value()).Edge());
  }
  return m.Wire();
}

int main(int argc, char** argv) {
  volume = argc > 1 && string(argv[1]) == "volume";
  out.begin(volume ? "brepfill_evolved_volume" : "brepfill_evolved");
  auto face = [](const TopoDS_Wire& w) -> TopoDS_Shape { return BRepBuilderAPI_MakeFace(w, true).Face(); };
  auto holed = [](const TopoDS_Wire& w, const TopoDS_Wire& h) -> TopoDS_Shape {
    BRepBuilderAPI_MakeFace f(w, true);
    f.Add(TopoDS::Wire(h.Reversed()));
    return f.Face();
  };
  gp_Trsf tilt;
  tilt.SetTransformation(gp_Ax3(gp_Pnt(1, 2, 3), gp_Dir(0.6, 0, 0.8), gp_Dir(0, 1, 0)), gp_Ax3());
  const TopoDS_Wire ell = polygon({{0, 0, 0}, {20, 0, 0}, {20, 8, 0}, {9, 8, 0}, {9, 20, 0}, {0, 20, 0}});
  const std::pair<string, TopoDS_Shape> spines[] = {{"rect", rect(20, 14)}, {"hexagon", ngon(6, 12)}, {"ell", ell}, {"slot", slot(24, 18, 4)}, {"circle", circle(10)}, {"blob", blob(7)},
                                                   {"plate", face(rect(20, 14))}, {"ring", holed(circle(14), circle(5))}, {"frame", holed(rect(30, 26), rect(12, 10))}, {"tilted", moved(face(rect(20, 14)), tilt)},
                                                   {"open", polygon({{0, 0, 0}, {20, 0, 0}, {20, 15, 0}, {40, 20, 0}}, false)}};
  const std::pair<string, TopoDS_Wire> profiles[] = {
    {"in", bent({{0, 0, 0}, {0, 2, 3}}, {})}, {"out", bent({{0, 0, 0}, {0, -2, 3}}, {})}, {"flat-in", bent({{0, 0, 0}, {0, 2, 0}}, {})}, {"flat-out", bent({{0, 0, 0}, {0, -2, 0}}, {})},
    {"up", bent({{0, 0, 0}, {0, 0, 4}}, {})}, {"step", bent({{0, 0, 0}, {0, -2, 0}, {0, -2, 3}, {0, -3, 5}}, {})}, {"across", bent({{0, -2, 0}, {0, 2, 3}}, {})}, {"arc-out", bent({{0, 0, 0}, {0, -3, 3}}, {0})},
    {"arc-in", bent({{0, 0, 0}, {0, 3, 3}}, {0})}, {"gutter", bent({{0, 0, 0}, {0, -1, 1}, {0, -2, 1}, {0, -3, 0}, {0, -3, -2}}, {0, 2})}, {"closed-out", bent({{0, -1, 0}, {0, -3, 0}, {0, -3, 2}, {0, -1.5, 3}}, {}, true)},
    {"closed-in", bent({{0, 1, 0}, {0, 3, 0.5}, {0, 2, 2}}, {}, true)}, {"wide", bent({{0, 0, 0}, {0, 6, 2}}, {})}, {"deep", bent({{0, 0, 0}, {0, 12, 9}}, {})}};
  for (const auto& s : spines)
    for (const auto& p : profiles)
      for (int solid = 0; solid < 2; ++solid) {
        // OCCT does not end with these.
        if (s.first == "blob" && (p.first == "wide" || p.first == "deep")) continue;
        // These get another number of edges or solids in each run.
        if (!volume && (s.first == "slot" || s.first == "blob") && p.first == "arc-in") continue;
        if (!volume && s.first == "blob" && p.first == "arc-out") continue;
        run(s.first + "-" + p.first + (solid ? "-solid" : ""), s.second, p.second, true, solid);
      }
  // The profile stands at the spine: its frame is looked for.
  auto at = [](double x, double y, const TopoDS_Wire& w) {
    gp_Trsf t;
    t.SetTranslation(gp_Vec(x, y, 0));
    return TopoDS::Wire(moved(w, t));
  };
  run("rect-placed", rect(20, 14), at(0, -7, bent({{0, 0, 0}, {0, -2, 3}}, {})), false, false);
  run("rect-placed-solid", rect(20, 14), at(3, -7, bent({{0, 0, 0}, {0, -1, 0}, {0, -2, 3}}, {})), false, true);
  run("plate-placed", face(rect(20, 14)), at(0, -7, bent({{0, 0, 0}, {0, 2, 3}}, {})), false, false);
  out.end();
}
