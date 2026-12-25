// BRepOffsetAPI_ThruSections: what datum builds with it (lofts, twisted gears) and every way to call it.
//   brepfill_thrusections [datum|modes]
#include "brepfill_common.hxx"

#include <BRepOffsetAPI_ThruSections.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GeomAbs_Shape.hxx>
#include <TopExp_Explorer.hxx>

static oracle::Out out;

struct Loft {
  string name;
  vector<TopoDS_Shape> sections;  // wires, or a vertex at either end
  bool solid = true, ruled = false;
  double pres = 1e-6;
  int check = -1, degree = 0, smoothing = -1, par = -1, cont = -1;
  vector<double> weights;
  bool mutable_input = true, history = false;
};

static void run(Loft c) {
  std::fflush(stdout);
  std::fprintf(stderr, "%s\n", c.name.c_str());
  // The sections go through one file so that a section that comes twice stays one shape.
  TopoDS_Compound all;
  BRep_Builder b;
  b.MakeCompound(all);
  for (const TopoDS_Shape& s : c.sections) b.Add(all, s);
  const TopoDS_Shape in = reread(all);
  c.sections.clear();
  for (TopoDS_Iterator it(in); it.More(); it.Next()) c.sections.push_back(it.Value());
  string j = "{\"name\":" + oracle::str(c.name) + ",\"sections\":" + shape_json(in) + ",\"solid\":" + yes(c.solid) + ",\"ruled\":" + yes(c.ruled);
  j += ",\"pres\":" + oracle::num(c.pres) + ",\"check\":" + std::to_string(c.check) + ",\"degree\":" + std::to_string(c.degree);
  j += ",\"smoothing\":" + std::to_string(c.smoothing) + ",\"par\":" + std::to_string(c.par) + ",\"cont\":" + std::to_string(c.cont);
  j += ",\"weights\":" + oracle::arr(c.weights) + ",\"mutable\":" + yes(c.mutable_input);
  started = j;
  try {
    BRepOffsetAPI_ThruSections mk(c.solid, c.ruled, c.pres);
    if (c.degree) mk.SetMaxDegree(c.degree);
    if (c.check >= 0) mk.CheckCompatibility(c.check != 0);
    if (c.smoothing >= 0) mk.SetSmoothing(c.smoothing != 0);
    if (c.par >= 0) mk.SetParType((Approx_ParametrizationType)c.par);
    if (c.cont >= 0) mk.SetContinuity((GeomAbs_Shape)c.cont);
    if (c.weights.size() == 3) mk.SetCriteriumWeight(c.weights[0], c.weights[1], c.weights[2]);
    mk.SetMutableInput(c.mutable_input);
    for (const TopoDS_Shape& s : c.sections) {
      if (s.ShapeType() == TopAbs_VERTEX) mk.AddVertex(TopoDS::Vertex(s));
      else mk.AddWire(TopoDS::Wire(s));
    }
    mk.Build();
    j += ",\"done\":" + string(yes(mk.IsDone())) + ",\"status\":" + std::to_string((int)mk.GetStatus());
    if (!mk.IsDone()) { out.case_(j + "}"); return; }
    j += ",\"shape\":" + shape_json(mk.Shape()) + ",\"valid\":" + yes(BRepCheck_Analyzer(mk.Shape()).IsValid());
    j += ",\"first\":" + shape_json(mk.FirstShape()) + ",\"last\":" + shape_json(mk.LastShape());
    if (c.history) {
      auto list = [&](const NCollection_List<TopoDS_Shape>& l) {
        string r = "[";
        bool first = true;
        for (NCollection_List<TopoDS_Shape>::Iterator it(l); it.More(); it.Next()) { r += string(first ? "" : ",") + shape_json(it.Value()); first = false; }
        return r + "]";
      };
      string gen, face;
      for (TopAbs_ShapeEnum t : {TopAbs_EDGE, TopAbs_VERTEX, TopAbs_WIRE}) {
        NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> m;
        TopExp::MapShapes(in, t, m);
        for (int i = 1; i <= m.Extent(); ++i) {
          // (Generated() raises for some edges.)
          string g = "null";
          try { g = list(mk.Generated(m(i))); } catch (const Standard_Failure&) {}
          gen += string(gen.empty() ? "" : ",") + g;
          if (t == TopAbs_EDGE) face += string(face.empty() ? "" : ",") + shape_json(mk.GeneratedFace(m(i)));
        }
      }
      j += ",\"generated\":[" + gen + "],\"faces\":[" + face + "]";
    }
    out.case_(j + "}");
  } catch (const Standard_Failure& e) {
    out.case_(j + ",\"error\":" + esc(e.what()) + "}");
  } catch (const std::exception& e) {
    out.case_(j + ",\"error\":" + esc(e.what()) + "}");
  }
}

static gp_Trsf rise(double z, double turn = 0) {
  gp_Trsf r, t;
  r.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), turn);
  t.SetTranslation(gp_Vec(0, 0, z));
  return t * r;
}

// The outer wire of a planar face, as datum hands it over.
static TopoDS_Wire of_face(const TopoDS_Wire& w) {
  const TopoDS_Face f = BRepBuilderAPI_MakeFace(w, true).Face();
  TopExp_Explorer e(f, TopAbs_WIRE);
  return TopoDS::Wire(e.Current());
}

// ---- what datum builds ---------------------------------------------------------------------------------------

static vector<gp_Pnt> gear_outline(int teeth, double r, double h, int per_flank) {
  vector<gp_Pnt> p;
  for (int t = 0; t < teeth; ++t) {
    const double a = 2 * M_PI * t / teeth, w = 2 * M_PI / teeth;
    for (int k = 0; k <= per_flank; ++k) {
      const double s = double(k) / per_flank, rr = r - h + 2 * h * s, aa = a + w * (0.10 + 0.15 * s * s);
      p.emplace_back(rr * std::cos(aa), rr * std::sin(aa), 0);
    }
    for (int k = per_flank; k >= 0; --k) {
      const double s = double(k) / per_flank, rr = r - h + 2 * h * s, aa = a + w * (0.60 - 0.15 * s * s);
      p.emplace_back(rr * std::cos(aa), rr * std::sin(aa), 0);
    }
  }
  return p;
}

// OcctCtx::gear_prism
static void gear(const string& name, int teeth, double r, double h, int per_flank, double height, double twist) {
  const TopoDS_Wire base = polygon(gear_outline(teeth, r, h, per_flank));
  int n = (int)std::ceil(std::fabs(twist) / 0.12);
  n = std::min(std::max(n, 2), 64);
  Loft c;
  c.name = name;
  c.ruled = true;
  for (int i = 0; i <= n; ++i) c.sections.push_back(moved(base, rise(height * i / n, twist * i / n)));
  run(c);
}

// OcctCtx::loft: the wires of placed faces. With checks: cubic, and compatibility only for unequal counts.
static void loft(const string& name, const vector<TopoDS_Wire>& w) {
  for (int checked = 0; checked < 2; ++checked) {
    Loft c;
    c.name = name + (checked ? "-checked" : "");
    int first = 0;
    bool matching = true;
    for (size_t i = 0; i < w.size(); ++i) {
      c.sections.push_back(of_face(w[i]));
      int n = 0;
      for (TopExp_Explorer e(w[i], TopAbs_EDGE); e.More(); e.Next()) ++n;
      if (i == 0) first = n;
      else if (n != first) matching = false;
    }
    if (checked) { c.degree = 3; c.check = !matching; }
    run(c);
  }
}

static TopoDS_Wire tilted(const TopoDS_Wire& w, const gp_Pnt& p, const gp_Dir& n) {
  gp_Trsf t;
  t.SetDisplacement(gp_Ax3(gp::XOY()), gp_Ax3(p, n, gp_Dir(gp_Vec(1, 0.1, 0).Crossed(gp_Vec(n)).Crossed(gp_Vec(n)).Reversed())));
  return TopoDS::Wire(moved(w, t));
}

static void datum() {
  gear("gear-8-half", 8, 10, 1.2, 1, 6, 0.5);
  gear("gear-12", 12, 12, 1.0, 3, 10, 1.4);
  gear("gear-18-back", 18, 16, 0.9, 4, 12, -2.1);
  gear("gear-10-full", 10, 9, 1.0, 2, 25, 7.7);
  gear("gear-6-small-twist", 6, 9, 1.0, 2, 5, 0.01);
  loft("circles-2", {circle(5), circle(3, 10)});
  loft("circles-3", {circle(5), circle(3, 10), circle(4, 25)});
  loft("circles-5", {circle(5), circle(5.2, 4), circle(6, 10), circle(4, 14), circle(2, 30)});
  loft("ellipses-3", {ellipse(5, 3), ellipse(6, 2, 10), ellipse(4, 3.5, 22)});
  loft("circle-ellipse", {circle(4), ellipse(6, 3, 9), circle(3, 20)});
  loft("hexagons-2", {ngon(6, 5), ngon(6, 3, 10)});
  loft("hexagons-3", {ngon(6, 5), ngon(6, 3, 10), ngon(6, 4, 25)});
  loft("hexagons-turned", {ngon(6, 5), ngon(6, 4, 10, 0.3), ngon(6, 5, 20, 0.6), ngon(6, 4, 30, 0.9)});
  loft("rects", {rect(6, 4), rect(5, 5, 8), rect(8, 3, 20), rect(4, 4, 30)});
  loft("square-round", {rect(8, 8), circle(3, 12)});
  loft("square-round-3", {rect(8, 8), circle(5, 12), circle(3, 20)});
  loft("round-square-round", {circle(5), rect(8, 8, 10), circle(4, 22)});
  loft("square-hexagon", {rect(8, 8), ngon(6, 4, 12)});
  loft("tri-square-hexagon", {ngon(3, 6), ngon(4, 6, 10), ngon(6, 6, 20)});
  loft("slots", {slot(8, 5, 1), slot(7, 6, 1.5, 9), slot(5, 5, 2, 20)});
  loft("slot-circle", {slot(8, 5, 1), circle(3, 15)});
  loft("blobs-2", {blob(2), blob(1.5, 10)});
  loft("blobs-3", {blob(2), blob(1.5, 10), blob(2.5, 24)});
  loft("blobs-6", {blob(2), blob(1.9, 1), blob(1.7, 2.5), blob(1.5, 10), blob(1.8, 17), blob(2.2, 30)});
  loft("blob-circle", {blob(2), circle(3, 12), blob(1, 20)});
  loft("tilted-circles", {circle(4), tilted(circle(4), {1, 0, 10}, gp_Dir(0.28, 0, 0.96)), tilted(circle(4), {5, 0, 19}, gp_Dir(0.6, 0, 0.8))});
  loft("tilted-hexagons", {ngon(6, 4), tilted(ngon(6, 4), {1, 0, 10}, gp_Dir(0.3, 0.1, 1)), tilted(ngon(6, 3), {5, 1, 19}, gp_Dir(0.8, 0.2, 1))});
  loft("tilted-blobs", {blob(2), tilted(blob(1.8), {1, 0, 10}, gp_Dir(0.3, 0, 1)), tilted(blob(1.6), {5, 0, 19}, gp_Dir(0.8, 0, 1)), tilted(blob(1.4), {12, 0, 24}, gp_Dir(1, 0, 0.3))});
  loft("off-axis", {circle(4), circle(3, 10, 5, 2), circle(5, 22, 9, -3)});
  // A blade: profiles of splines with one sharp edge, many stations.
  vector<TopoDS_Wire> blade;
  for (int i = 0; i < 9; ++i) {
    const double k = 6 - 0.4 * i;
    vector<gp_Pnt> p{{k, 0, 0}, {0.5 * k, 0.14 * k, 0}, {0, 0.2 * k, 0}, {-0.6 * k, 0.15 * k, 0}, {-k, 0, 0}, {-0.6 * k, -0.05 * k, 0}, {0, -0.03 * k, 0}, {0.5 * k, -0.01 * k, 0}, {k, 0, 0}};
    const TopoDS_Wire w = wire_of({BRepBuilderAPI_MakeEdge(through(p, chords(p, false), false)).Edge()});
    blade.push_back(TopoDS::Wire(moved(w, rise(4.0 * i, 0.07 * i))));
  }
  loft("blade", blade);
}

// ---- every way to call it ------------------------------------------------------------------------------------

static TopoDS_Wire open_line(double z, double k) { return polygon({{0, 0, z}, {4 * k, 1, z}, {8 * k, 0, z}}, false); }
static TopoDS_Wire open_curve(double z, double k) {
  const vector<gp_Pnt> p{{0, 0, z}, {2, k, z}, {5, -k, z}, {8, 0.5 * k, z}};
  return wire_of({BRepBuilderAPI_MakeEdge(through(p, chords(p, false), false)).Edge()});
}
static TopoDS_Vertex apex(double x, double y, double z) { return BRepBuilderAPI_MakeVertex(gp_Pnt(x, y, z)).Vertex(); }

static void modes() {
  const vector<std::pair<string, vector<TopoDS_Shape>>> sets = {
      {"circles", {circle(5), circle(3, 10), circle(4, 25)}},
      {"hexagons", {ngon(6, 5), ngon(6, 4, 10, 0.3), ngon(6, 5, 20, 0.6)}},
      {"slots", {slot(8, 5, 1), slot(7, 6, 1.5, 9), slot(5, 5, 2, 20)}},
      {"blobs", {blob(2), blob(1.5, 10), blob(2.5, 24), blob(2, 30)}},
      {"mixed", {rect(8, 8), circle(5, 12), ngon(5, 4, 20)}},
      {"open-lines", {open_line(0, 1), open_line(5, 1.2), open_line(12, 0.8)}},
      {"open-curves", {open_curve(0, 1), open_curve(5, 2), open_curve(12, -1), open_curve(20, 1)}},
      {"apex-circle", {apex(0, 0, 0), circle(4, 10), circle(3, 20)}},
      {"circle-apex", {circle(4), circle(5, 8), apex(1, 0, 20)}},
      {"apex-both", {apex(0, 0, 0), ngon(6, 4, 8), ngon(6, 5, 14, 0.2), apex(0, 0, 22)}},
      {"apex-blob", {apex(0, 0, 0), blob(2, 10), blob(1.5, 16), apex(0, 0, 25)}},
      {"cone", {circle(4), apex(0, 0, 9)}},
      {"pyramid", {rect(6, 5), apex(0.5, 0, 9)}},
      {"two-apexes", {apex(0, 0, 0), circle(4, 10), apex(0, 0, 20)}},
  };
  for (const auto& s : sets)
    for (int ruled = 0; ruled < 2; ++ruled)
      for (int solid = 0; solid < 2; ++solid) {
        Loft c;
        c.name = s.first + (ruled ? "-ruled" : "-smooth") + (solid ? "-solid" : "-shell");
        c.sections = s.second;
        c.ruled = ruled;
        c.solid = solid;
        c.history = true;
        run(c);
      }
  for (const auto& s : {sets[0], sets[1], sets[3], sets[6]}) {
    for (int k = 0; k < 9; ++k) {
      Loft c;
      c.name = s.first + "-option-" + std::to_string(k);
      c.sections = s.second;
      c.solid = s.first != "open-curves";
      if (k == 0) c.check = 0;
      if (k == 1) c.degree = 3;
      if (k == 2) c.degree = 5, c.cont = GeomAbs_C1;
      if (k == 3) c.par = Approx_Centripetal;
      if (k == 4) c.par = Approx_IsoParametric;
      if (k == 5) c.smoothing = 1;
      if (k == 6) c.smoothing = 1, c.weights = {0.1, 0.3, 0.6}, c.cont = GeomAbs_C1;
      if (k == 7) c.pres = 1e-3;
      if (k == 8) c.mutable_input = false, c.ruled = true;
      run(c);
    }
  }
  // The last section is the first one: a ring.
  for (int ruled = 0; ruled < 2; ++ruled)
    for (int kind = 0; kind < 3; ++kind) {
      Loft c;
      c.name = string("ring-") + (kind == 0 ? "circles" : kind == 1 ? "hexagons" : "blobs") + (ruled ? "-ruled" : "-smooth");
      c.ruled = ruled;
      for (int i = 0; i < 8; ++i) {
        const double a = 2 * M_PI * i / 8;
        const gp_Ax3 at(gp_Pnt(20 * std::cos(a), 20 * std::sin(a), 0), gp_Dir(-std::sin(a), std::cos(a), 0), gp_Dir(std::cos(a), std::sin(a), 0));
        gp_Trsf t;
        t.SetDisplacement(gp_Ax3(gp::XOY()), at);
        c.sections.push_back(moved(kind == 0 ? circle(3 + 0.5 * (i % 2)) : kind == 1 ? ngon(6, 3) : blob(1.2), t));
      }
      c.sections.push_back(c.sections[0]);
      run(c);
    }
  // Wires that start elsewhere, run the other way, or have more edges.
  Loft c;
  c.name = "turned-start";
  c.sections = {ngon(6, 5), ngon(6, 4, 10, M_PI / 3 * 2), ngon(6, 5, 20, M_PI)};
  run(c);
  c.name = "other-way";
  c.sections = {ngon(6, 5), ngon(6, 4, 10).Reversed(), ngon(6, 5, 20)};
  run(c);
  c.name = "other-way-ruled";
  c.ruled = true;
  run(c);
  c.name = "circle-other-way";
  c.sections = {circle(5), circle(4, 10).Reversed(), circle(5, 20)};
  c.ruled = false;
  run(c);
  c.name = "counts-unchecked";
  c.sections = {ngon(6, 5), ngon(5, 5, 10), ngon(6, 5, 20)};
  c.check = 0;
  run(c);
  c.name = "counts-unchecked-ruled";
  c.ruled = true;
  run(c);
  // (OCCT crashes with a single section.)
  c.name = "only-points";
  c.check = -1;
  c.ruled = false;
  c.sections = {apex(0, 0, 0), apex(0, 0, 4)};
  run(c);
  c.name = "point-in-the-middle";
  c.sections = {circle(4), apex(0, 0, 5), circle(4, 10)};
  run(c);
  c.name = "open-and-closed";
  c.sections = {open_line(0, 1), circle(4, 8), circle(4, 15)};
  run(c);
  c.name = "open-solid-ruled";
  c.sections = {open_line(0, 1), open_line(8, 1)};
  c.ruled = true;
  run(c);
  c.name = "many-to-few";
  c.sections = {ngon(12, 5), ngon(5, 4, 10, 0.1), ngon(7, 5, 20, 0.2)};
  c.ruled = false;
  run(c);
}

int main(int argc, char** argv) {
  const string which = argc > 1 ? argv[1] : "datum";
  out.begin(("brepfill_thrusections_" + which).c_str());
  if (which == "datum") datum();
  if (which == "modes") modes();
  out.end();
}
