// BRepOffsetAPI_MakePipe and BRepFill_Pipe: a profile of any kind along a wire, and what they say of its history.
#include "brepfill_common.hxx"

#include <BRepBuilderAPI_Copy.hxx>
#include <BRepFill_Pipe.hxx>
#include <BRepOffsetAPI_MakePipe.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GeomFill_Trihedron.hxx>
#include <gp_Pln.hxx>

static oracle::Out out;

static TopoDS_Edge seg(const gp_Pnt& a, const gp_Pnt& b) { return BRepBuilderAPI_MakeEdge(a, b).Edge(); }
static TopoDS_Edge arc3(const gp_Pnt& a, const gp_Pnt& b, const gp_Pnt& c) { return BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(a, b, c).Value()).Edge(); }

static void run(const string& name, const TopoDS_Wire& spine0, const TopoDS_Shape& profile0, int mode, bool c1, bool history) {
  std::fflush(stdout);
  std::fprintf(stderr, "%s\n", name.c_str());
  const TopoDS_Shape spine = reread(spine0), profile = reread(profile0);
  const bool point = profile.ShapeType() == TopAbs_VERTEX;  // OCCT crashes when it is asked for the edge or the section of a lone vertex
  string j = "{\"name\":" + oracle::str(name) + ",\"spine\":" + shape_json(spine) + ",\"profile\":" + shape_json(profile) + ",\"mode\":" + std::to_string(mode) + ",\"c1\":" + yes(c1);
  started = j;
  try {
    BRepOffsetAPI_MakePipe mk = mode < 0 ? BRepOffsetAPI_MakePipe(TopoDS::Wire(spine), profile)
                                         : BRepOffsetAPI_MakePipe(TopoDS::Wire(spine), profile, (GeomFill_Trihedron)mode, c1);
    j += ",\"done\":" + string(yes(mk.IsDone())) + ",\"err\":" + oracle::num(mk.ErrorOnSurface());
    const TopoDS_Shape s = mk.Shape();
    // (The check comes last: it freezes wires.)
    j += ",\"shape\":" + shape_json(s);
    j += ",\"first\":" + shape_json(mk.FirstShape()) + ",\"last\":" + shape_json(mk.LastShape());
    if (history) {
      string gen, pair, sec;
      auto each = [](const TopoDS_Shape& of, TopAbs_ShapeEnum t, const std::function<void(const TopoDS_Shape&)>& f) {
        NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> m;
        TopExp::MapShapes(of, t, m);
        for (int i = 1; i <= m.Extent(); ++i) f(m(i));
      };
      auto add = [](string& to, const std::function<string()>& f) {
        string v = "\"raised\"";
        try { v = f(); } catch (const Standard_Failure&) {}
        to += (to.empty() ? "" : ",") + v;
      };
      for (TopAbs_ShapeEnum t : {TopAbs_VERTEX, TopAbs_EDGE, TopAbs_FACE})
        for (const TopoDS_Shape& of : {spine, profile})
          each(of, t, [&](const TopoDS_Shape& x) {
            add(gen, [&] {
              string l = "[";
              for (NCollection_List<TopoDS_Shape>::Iterator it(mk.Generated(x)); it.More(); it.Next()) l += string(l.size() > 1 ? "," : "") + shape_json(it.Value());
              return l + "]";
            });
          });
      BRepFill_Pipe pipe = mk.Pipe();
      each(spine, TopAbs_EDGE, [&](const TopoDS_Shape& e) {
        if (!point) for (TopAbs_ShapeEnum t : {TopAbs_EDGE, TopAbs_VERTEX})
          each(profile, t, [&](const TopoDS_Shape& x) { add(pair, [&] { return shape_json(mk.Generated(e, x)); }); });
      });
      if (!point) each(spine, TopAbs_VERTEX, [&](const TopoDS_Shape& v) { add(sec, [&] { return shape_json(pipe.Section(TopoDS::Vertex(v))); }); });
      j += ",\"generated\":[" + gen + "],\"pairs\":[" + pair + "],\"sections\":[" + sec + "]";
      string line;
      add(line, [&] { return shape_json(pipe.PipeLine(gp_Pnt(0.7, 0.4, 0))); });
      j += ",\"line\":" + line;
    }
    j += string(",\"valid\":") + (s.IsNull() ? "null" : yes(BRepCheck_Analyzer(s).IsValid()));
    out.case_(j + "}");
  } catch (const Standard_Failure& e) {
    out.case_(j + ",\"error\":" + esc(e.what()) + "}");
  }
}

int main() {
  out.begin("brepfill_pipe");
  const TopoDS_Wire straight = polygon({{0, 0, 0}, {0, 0, 20}}, false);
  const TopoDS_Wire elbow = polygon({{0, 0, 0}, {0, 0, 20}, {15, 0, 25}}, false);
  const TopoDS_Wire bend = wire_of({seg({0, 0, 0}, {0, 0, 10}), arc3({0, 0, 10}, {8 - 8 * std::cos(M_PI / 4), 0, 10 + 8 * std::sin(M_PI / 4)}, {8, 0, 18}), seg({8, 0, 18}, {20, 0, 18})});
  const TopoDS_Wire arc = wire_of({arc3({0, 0, 0}, {10 - 10 * std::cos(1), 0, 10 * std::sin(1)}, {20, 0, 0})});
  const vector<gp_Pnt> p{{0, 0, 0}, {0.5, 1, 6}, {3, 2, 12}, {8, 1, 17}, {15, -2, 20}};
  const gp_Vec d0(0, 0, 1), d1(1, 0, 0.2);
  const TopoDS_Wire spline = wire_of({BRepBuilderAPI_MakeEdge(through(p, chords(p, false), false, &d0, &d1)).Edge()});
  // Closed, starting along +Z.
  const gp_Ax2 ax(gp_Pnt(15, 0, 0), gp_Dir(0, 1, 0), gp_Dir(-1, 0, 0));
  const TopoDS_Wire ring = wire_of({BRepBuilderAPI_MakeEdge(gp_Circ(ax, 15)).Edge()});
  const TopoDS_Wire frame = polygon({{0, 0, 0}, {0, 0, 15}, {30, 0, 15}, {30, 0, 0}});
  gp_Trsf up;
  up.SetTranslation(gp_Vec(0, 0, 10));
  const TopoDS_Wire loop = wire_of({seg({0, 0, 0}, {0, 0, 10}), arc3({0, 0, 10}, {8, 0, 18}, {16, 0, 10}), seg({16, 0, 10}, {16, 0, 0}), arc3({16, 0, 0}, {8, 0, -8}, {0, 0, 0})});

  const TopoDS_Shape vertex = BRepBuilderAPI_MakeVertex(gp_Pnt(1, 0.5, 0)).Vertex();
  const TopoDS_Shape edge = BRepBuilderAPI_MakeEdge(gp_Pnt(1, 0, 0), gp_Pnt(2, 1, 0)).Edge();
  const TopoDS_Shape half = BRepBuilderAPI_MakeEdge(gp_Circ(gp::XOY(), 2), 0, 2.5).Edge();
  const TopoDS_Shape open = polygon({{-1, 0, 0}, {1, 0, 0}, {2, 1.5, 0}}, false);
  const TopoDS_Shape round = circle(1.5);
  const TopoDS_Shape square = rect(3, 2);
  BRepBuilderAPI_MakeFace holed(gp_Pln(gp::XOY()), rect(5, 4));
  holed.Add(TopoDS::Wire(circle(1).Reversed()));
  const TopoDS_Shape face = holed.Face();
  const TopoDS_Shape disk = BRepBuilderAPI_MakeFace(circle(1.5)).Face();
  // Two faces with a common edge, as a shell.
  const TopoDS_Vertex a = BRepBuilderAPI_MakeVertex(gp_Pnt(-2, -1, 0)), b = BRepBuilderAPI_MakeVertex(gp_Pnt(0, -1, 0)), c = BRepBuilderAPI_MakeVertex(gp_Pnt(2, -1, 0)),
                      d = BRepBuilderAPI_MakeVertex(gp_Pnt(2, 1, 0)), e = BRepBuilderAPI_MakeVertex(gp_Pnt(0, 1, 0)), f = BRepBuilderAPI_MakeVertex(gp_Pnt(-2, 1, 0));
  auto me = [](const TopoDS_Vertex& x, const TopoDS_Vertex& y) { return BRepBuilderAPI_MakeEdge(x, y).Edge(); };
  const TopoDS_Edge common = me(b, e);
  const TopoDS_Face f1 = BRepBuilderAPI_MakeFace(gp_Pln(gp::XOY()), wire_of({me(a, b), common, me(e, f), me(f, a)})).Face();
  const TopoDS_Face f2 = BRepBuilderAPI_MakeFace(gp_Pln(gp::XOY()), wire_of({me(b, c), me(c, d), me(d, e), TopoDS::Edge(common.Reversed())})).Face();
  BRep_Builder bb;
  TopoDS_Shell shell;
  bb.MakeShell(shell);
  bb.Add(shell, f1);
  bb.Add(shell, f2);
  TopoDS_Compound mixed;
  bb.MakeCompound(mixed);
  bb.Add(mixed, disk);
  bb.Add(mixed, BRepBuilderAPI_MakeEdge(gp_Pnt(3, 0, 0), gp_Pnt(3, 2, 0)).Edge());

  const std::pair<string, TopoDS_Wire> spines[] = {{"straight", straight}, {"elbow", elbow}, {"bend", bend}, {"arc", arc}, {"spline", spline}, {"ring", ring}, {"frame", frame}, {"loop", loop}};
  const std::pair<string, TopoDS_Shape> profiles[] = {{"vertex", vertex}, {"edge", edge}, {"half", half}, {"open", open}, {"round", round}, {"square", square},
                                                      {"face", face}, {"disk", disk}, {"shell", shell}, {"mixed", mixed}};
  for (const auto& s : spines)
    for (const auto& q : profiles) run(s.first + "-" + q.first, s.second, q.second, -1, false, true);
  for (const auto& s : spines)
    for (int m = 0; m < 3; ++m) run(s.first + "-square-mode" + std::to_string(m), s.second, square, m == 0 ? GeomFill_IsCorrectedFrenet : m == 1 ? GeomFill_IsFrenet : GeomFill_IsDiscreteTrihedron, m == 2, false);
  run("elbow-face-c1", elbow, face, GeomFill_IsCorrectedFrenet, true, false);
  out.end();
}
