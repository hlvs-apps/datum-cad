// BRepOffsetAPI_MakePipeShell: every way to turn the section, sections at vertices, laws, transitions, and the
// calls datum makes (arcs, helices in half turns, guided stretches of a spline path).
//   brepfill_pipeshell [datum|modes|corners]
#include "brepfill_common.hxx"

#include <BRepFill_TypeOfContact.hxx>
#include <BRepOffsetAPI_MakePipeShell.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Law_BSpFunc.hxx>
#include <Law_Interpol.hxx>
#include <Law_Linear.hxx>
#include <Law_S.hxx>
#include <TopExp_Explorer.hxx>

static oracle::Out out;

struct Sect {
  TopoDS_Shape shape;
  int vertex = 0;  // index in the spine's vertex map; 0: none
  bool contact = false, correction = false;
};

struct Pipe {
  string name;
  TopoDS_Shape spine;
  string mode = "none";  // none corrected frenet discrete fixed binormal support aux
  gp_Ax2 ax;
  gp_Dir dir{0, 0, 1};
  TopoDS_Shape other;  // support or auxiliary spine
  bool equivalence = false;
  int contact = 0;
  int transition = -1;
  int degree = 0, segments = 0;
  bool c1 = false;
  vector<double> tol;
  vector<Sect> sections;
  vector<double> law;  // kind, then its numbers
  int simulate = 0;
  bool generated = false;
};

static occ::handle<Law_Function> law_of(const vector<double>& l) {
  if (l[0] == 0) { occ::handle<Law_Linear> f = new Law_Linear(); f->Set(l[1], l[2], l[3], l[4]); return f; }
  if (l[0] == 1) { occ::handle<Law_S> f = new Law_S(); f->Set(l[1], l[2], l[3], l[4]); return f; }
  occ::handle<Law_Interpol> f = new Law_Interpol();
  const int n = (int)(l.size() - 2) / 2;
  NCollection_Array1<gp_Pnt2d> a(1, n);
  for (int i = 0; i < n; ++i) a(i + 1) = gp_Pnt2d(l[2 + 2 * i], l[3 + 2 * i]);
  f->Set(a, l[1] != 0);
  return f;
}

// Of some broken bodies BRepCheck raises.
static bool valid(const TopoDS_Shape& s) {
  try { return BRepCheck_Analyzer(s).IsValid(); } catch (const Standard_Failure&) { return false; }
}

static void (*change)(Pipe&) = nullptr;  // what check_sweeps_solids does to the case before it is run

static void run(Pipe c) {
  if (change) change(c);
  std::fflush(stdout);
  std::fprintf(stderr, "%s\n", c.name.c_str());
  c.spine = reread(c.spine);
  if (!c.other.IsNull()) c.other = reread(c.other);
  for (Sect& s : c.sections) s.shape = reread(s.shape);
  string j = "{\"name\":" + oracle::str(c.name) + ",\"spine\":" + shape_json(c.spine) + ",\"mode\":" + oracle::str(c.mode);
  j += ",\"ax\":" + oracle::arr({c.ax.Location().X(), c.ax.Location().Y(), c.ax.Location().Z(), c.ax.Direction().X(),
                                 c.ax.Direction().Y(), c.ax.Direction().Z(), c.ax.XDirection().X(), c.ax.XDirection().Y(), c.ax.XDirection().Z()});
  j += ",\"dir\":" + oracle::arr({c.dir.X(), c.dir.Y(), c.dir.Z()}) + ",\"other\":" + shape_json(c.other);
  j += ",\"equivalence\":" + string(yes(c.equivalence)) + ",\"contact\":" + std::to_string(c.contact);
  j += ",\"transition\":" + std::to_string(c.transition) + ",\"degree\":" + std::to_string(c.degree) + ",\"segments\":" + std::to_string(c.segments);
  j += ",\"c1\":" + string(yes(c.c1)) + ",\"tol\":" + oracle::arr(c.tol) + ",\"law\":" + oracle::arr(c.law) + ",\"sections\":[";
  for (size_t i = 0; i < c.sections.size(); ++i) {
    const Sect& s = c.sections[i];
    j += string(i ? "," : "") + "{\"shape\":" + shape_json(s.shape) + ",\"vertex\":" + std::to_string(s.vertex) + ",\"contact\":" + yes(s.contact) + ",\"correction\":" + yes(s.correction) + "}";
  }
  j += "],\"simulate\":" + std::to_string(c.simulate) + ",\"generated\":" + yes(c.generated);
  // The test makes these from the same numbers, and that turns them into unit vectors once more.
  {
    const gp_Dir z = c.ax.Direction(), x = c.ax.XDirection();
    c.ax = gp_Ax2(c.ax.Location(), gp_Dir(z.X(), z.Y(), z.Z()), gp_Dir(x.X(), x.Y(), x.Z()));
    c.dir = gp_Dir(c.dir.X(), c.dir.Y(), c.dir.Z());
  }
  started = j;
  auto fail = [&](const string& what) { out.case_(j + ",\"error\":" + esc(what) + "}"); };
  auto set_up = [&](BRepOffsetAPI_MakePipeShell& mk) {
    if (c.mode == "corrected") mk.SetMode(false);
    else if (c.mode == "frenet") mk.SetMode(true);
    else if (c.mode == "discrete") mk.SetDiscreteMode();
    else if (c.mode == "fixed") mk.SetMode(c.ax);
    else if (c.mode == "binormal") mk.SetMode(c.dir);
    else if (c.mode == "support") mk.SetMode(c.other);
    else if (c.mode == "aux") mk.SetMode(TopoDS::Wire(c.other), c.equivalence, (BRepFill_TypeOfContact)c.contact);
    if (c.transition >= 0) mk.SetTransitionMode((BRepBuilderAPI_TransitionMode)c.transition);
    if (c.degree) mk.SetMaxDegree(c.degree);
    if (c.segments) mk.SetMaxSegments(c.segments);
    if (c.c1) mk.SetForceApproxC1(true);
    if (!c.tol.empty()) mk.SetTolerance(c.tol[0], c.tol[1], c.tol[2]);
    for (const Sect& s : c.sections) {
      if (!c.law.empty()) {
        if (s.vertex) mk.SetLaw(s.shape, law_of(c.law), vertex_at(c.spine, s.vertex), s.contact, s.correction);
        else mk.SetLaw(s.shape, law_of(c.law), s.contact, s.correction);
      } else if (s.vertex) mk.Add(s.shape, vertex_at(c.spine, s.vertex), s.contact, s.correction);
      else mk.Add(s.shape, s.contact, s.correction);
    }
  };
  try {
    if (c.simulate) {
      // A builder of its own: OCCT forgets its sections when Build() follows Simulate().
      BRepOffsetAPI_MakePipeShell sim(TopoDS::Wire(c.spine));
      set_up(sim);
      NCollection_List<TopoDS_Shape> l;
      sim.Simulate(c.simulate, l);
      j += ",\"simulated\":[";
      bool first = true;
      for (NCollection_List<TopoDS_Shape>::Iterator it(l); it.More(); it.Next()) { j += string(first ? "" : ",") + shape_json(it.Value()); first = false; }
      j += "]";
    }
    BRepOffsetAPI_MakePipeShell mk(TopoDS::Wire(c.spine));
    set_up(mk);
    mk.Build();
    j += ",\"done\":" + string(yes(mk.IsDone())) + ",\"status\":" + std::to_string((int)mk.GetStatus());
    if (!mk.IsDone()) { out.case_(j + "}"); return; }
    const TopoDS_Shape shell = mk.Shape();
    j += ",\"err\":" + oracle::num(mk.ErrorOnSurface()) + ",\"shell\":" + shape_json(shell) + ",\"shell_valid\":" + yes(valid(shell));
    j += ",\"first\":" + shape_json(mk.FirstShape()) + ",\"last\":" + shape_json(mk.LastShape());
    if (c.generated) {
      j += ",\"history\":[";
      bool first = true;
      auto add = [&](const TopoDS_Shape& s) {
        j += string(first ? "" : ",") + "[";
        first = false;
        bool f2 = true;
        for (NCollection_List<TopoDS_Shape>::Iterator it(mk.Generated(s)); it.More(); it.Next()) { j += string(f2 ? "" : ",") + shape_json(it.Value()); f2 = false; }
        j += "]";
      };
      for (const TopoDS_Shape& s : {c.spine, c.sections[0].shape}) {
        for (TopAbs_ShapeEnum t : {TopAbs_EDGE, TopAbs_VERTEX}) {
          NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> m;
          TopExp::MapShapes(s, t, m);
          for (int i = 1; i <= m.Extent(); ++i) add(m(i));
        }
      }
      j += "]";
    }
    const bool solid = mk.MakeSolid();
    j += ",\"solid_ok\":" + string(yes(solid));
    if (solid) j += ",\"solid\":" + shape_json(mk.Shape()) + ",\"solid_valid\":" + yes(valid(mk.Shape()));
    out.case_(j + "}");
  } catch (const Standard_Failure& e) {
    fail(e.what());
  } catch (const std::exception& e) {
    fail(e.what());
  }
}

// ---- what datum builds ---------------------------------------------------------------------------------------

static gp_Trsf seat(const gp_Pnt& p, const gp_Dir& t, const gp_Dir& x) {
  gp_Trsf s;
  s.SetDisplacement(gp_Ax3(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0)), gp_Ax3(p, t, x));
  return s;
}

// OcctCtx::sweep, an arc: one section, Frenet frame.
static void arc(const string& name, const TopoDS_Wire& profile, double radius, double angle) {
  GC_MakeArcOfCircle a(gp_Pnt(0, 0, 0), gp_Pnt(radius * (1.0 - std::cos(angle * 0.5)), 0.0, radius * std::sin(angle * 0.5)),
                       gp_Pnt(radius * (1.0 - std::cos(angle)), 0.0, radius * std::sin(angle)));
  Pipe c;
  c.name = name;
  c.spine = wire_of({BRepBuilderAPI_MakeEdge(a.Value()).Edge()});
  c.mode = "frenet";
  c.sections = {{profile}};
  run(c);
}

static TopoDS_Edge helix_edge(double radius, double pitch, double t0, double t1) {
  const gp_Ax3 axis(gp_Pnt(-radius, 0, 0), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0));
  Handle(Geom_CylindricalSurface) cyl = new Geom_CylindricalSurface(axis, radius);
  Handle(Geom2d_Line) line = new Geom2d_Line(gp_Lin2d(gp_Pnt2d(0, 0), gp_Dir2d(2 * M_PI, pitch)));
  TopoDS_Edge e = BRepBuilderAPI_MakeEdge(line, cyl, t0, t1).Edge();
  BRepLib::BuildCurve3d(e, 1.0e-6, GeomAbs_C1, 14, 30);
  return e;
}

// helix_sweep and analytic_sweep_sections: half turns with a fixed binormal and a section at both ends.
static void helix(const string& name, const std::function<TopoDS_Wire(double)>& profile, double radius, double pitch, double turns, double per_turn = 2.0,
                  std::initializer_list<int> only = {}) {
  const double tau = 2 * M_PI;
  const int n = std::max(1, (int)std::ceil(turns * per_turn - 1e-9));
  gp_Trsf up;
  up.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0)), M_PI / 2.0);
  auto section = [&](int k) {
    const double theta = turns * tau * k / n;
    gp_Trsf turn, rise;
    turn.SetRotation(gp_Ax1(gp_Pnt(-radius, 0, 0), gp_Dir(0, 0, 1)), theta);
    rise.SetTranslation(gp_Vec(0, 0, pitch * theta / tau));
    return moved(moved(profile((double)k / n), up), rise.Multiplied(turn));
  };
  const double len = std::sqrt(tau * tau + pitch * pitch);
  for (int k = 0; k < n; ++k) {
    if (only.size() && std::find(only.begin(), only.end(), k) == only.end()) continue;
    Pipe c;
    const TopoDS_Edge e = helix_edge(radius, pitch, turns * len * k / n, turns * len * (k + 1) / n);
    c.spine = wire_of({e});
    c.name = name + "-" + std::to_string(k);
    c.mode = "binormal";
    c.sections = {{section(k), 1}, {section(k + 1), 2}};
    run(c);
  }
}

// analytic_sweep_sections, a circle: quarter edges, Frenet frame.
static void ring(const string& name, const vector<TopoDS_Wire>& profiles, double radius, double angle) {
  const size_t spans = profiles.size() - 1;
  const gp_Circ circ(gp_Ax2(gp_Pnt(radius, 0, 0), gp_Dir(0, 1, 0), gp_Dir(-1, 0, 0)), radius);
  auto section = [&](size_t i) {
    gp_Trsf t;
    t.SetRotation(gp_Ax1(gp_Pnt(radius, 0, 0), gp_Dir(0, 1, 0)), angle * i / spans);
    return moved(profiles[i], t);
  };
  for (size_t i = 0; i < spans; ++i) {
    const double a = angle * i / spans, b = angle * (i + 1) / spans;
    const int edges = std::max(1, (int)std::ceil((b - a) / (M_PI / 2) - 1e-10));
    BRepBuilderAPI_MakeWire spine;
    for (int j = 0; j < edges; ++j) spine.Add(BRepBuilderAPI_MakeEdge(circ, a + (b - a) * j / edges, a + (b - a) * (j + 1) / edges).Edge());
    TopoDS_Vertex v0, v1;
    TopExp::Vertices(spine.Wire(), v0, v1);
    Pipe c;
    c.name = name + "-" + std::to_string(i);
    c.spine = spine.Wire();
    c.mode = "frenet";
    c.sections = {{section(i), vertex_index(c.spine, v0)}, {section(i + 1), vertex_index(c.spine, v1)}};
    run(c);
  }
}

using Up = std::function<gp_Vec(double)>;

static Handle(Geom_BSplineCurve) upright_guide(const Handle(Geom_BSplineCurve)& curve, double u0, double u1, int ng, double lift, bool closed, const Up& upw) {
  vector<gp_Pnt> gpts;
  vector<double> gparams;
  for (int k = 0; k <= ng; ++k) {
    if (closed && k == ng) { gparams.push_back(u1); break; }
    const double u = k == ng ? u1 : u0 + (u1 - u0) * static_cast<double>(k) / ng;
    gp_Pnt p;
    gp_Vec d1;
    curve->D1(u, p, d1);
    const gp_Vec t = d1.Normalized();
    gp_Vec up = upw(u).Normalized();
    const gp_Dir U(up - t * up.Dot(t));
    gpts.push_back(p.Translated(gp_Vec(U) * lift));
    gparams.push_back(u);
  }
  return through(gpts, gparams, closed);
}

// pipe_piece: a stretch of a spline spine, guided by the spine moved up a little.
static void guided(const string& name, const vector<gp_Pnt>& pts, bool closed, int pieces, const std::function<TopoDS_Wire(double)>& profile, const Up& upw,
                   bool seat_end = true, const gp_Vec* d0 = nullptr, const gp_Vec* d1 = nullptr, std::initializer_list<int> only = {}) {
  const Handle(Geom_BSplineCurve) curve = through(pts, chords(pts, closed), closed, d0, d1);
  const double u0 = curve->FirstParameter(), u1 = curve->LastParameter();
  const int spans = curve->NbKnots() - 1, ns = std::max(spans * 32, 512);
  double kappa = 0;
  for (int k = 0; k <= ns; ++k) {
    gp_Pnt p;
    gp_Vec a, b;
    curve->D2(u0 + (u1 - u0) * k / ns, p, a, b);
    kappa = std::max(kappa, a.Crossed(b).Magnitude() / (a.Magnitude() * a.Magnitude() * a.Magnitude()));
  }
  const double lift = kappa > 0 ? std::min(1.0, std::max(1e-3, 0.05 / kappa)) : 1.0;
  const Handle(Geom_BSplineCurve) guide = upright_guide(curve, u0, u1, std::max(spans * 8, 64), lift, closed, upw);
  const double margin = 4.0 * (u1 - u0) / ns;
  auto section = [&](double u) {
    gp_Pnt p;
    gp_Vec a, b;
    curve->D2(u, p, a, b);
    const gp_Dir T(a);
    const gp_Vec up = upw(u).Normalized();
    const gp_Dir U(up - gp_Vec(T) * up.Dot(gp_Vec(T)));
    return moved(profile((u - u0) / (u1 - u0)), seat(p, T, U.Crossed(T)));
  };
  for (int i = 0; i < pieces; ++i) {
    if (only.size() && std::find(only.begin(), only.end(), i) == only.end()) continue;
    const double a = u0 + (u1 - u0) * i / pieces, b = u0 + (u1 - u0) * (i + 1) / pieces;
    double ga = a - margin, gb = b + margin;
    if (!closed) { ga = std::max(ga, u0); gb = std::min(gb, u1); }
    Pipe c;
    c.name = name + "-" + std::to_string(i);
    c.spine = wire_of({BRepBuilderAPI_MakeEdge(curve, a, b).Edge()});
    c.mode = "aux";
    c.other = wire_of({BRepBuilderAPI_MakeEdge(guide, ga, gb).Edge()});
    int inner = 1;
    for (int k = 1; k <= curve->NbKnots(); ++k) if (curve->Knot(k) > a && curve->Knot(k) < b) ++inner;
    c.segments = std::max(30, 4 * inner);
    c.sections = {{section(a), 1}};
    if (seat_end) c.sections.push_back({section(b), 2});
    run(c);
  }
}

static void datum() {
  auto same = [](const TopoDS_Wire& w) { return [w](double) { return w; }; };
  arc("arc-circle", circle(3), 25, M_PI / 2);
  arc("arc-hexagon", ngon(6, 3), 50, M_PI / 2);
  arc("arc-blob", blob(4), 60, 1.2);
  arc("arc-slot", slot(8, 5, 1), 30, 2.5);
  arc("arc-rect", rect(4, 2), 12, 0.4);
  arc("arc-ellipse", ellipse(5, 2), 20, 3.0);
  helix("coil-circle", same(circle(2)), 20, 8, 1);
  helix("coil-square", same(ngon(4, 1.5)), 20, 8, 1.3);
  helix("thread", same(polygon({{-0.3, -0.9, 0}, {0.9, -0.15, 0}, {0.9, 0.15, 0}, {-0.3, 0.9, 0}})), 5, 2, 6, 2.0, {0, 5, 11});
  helix("coil-blob", same(blob(1)), 15, 7, 0.8);
  helix("coil-slot", same(slot(3, 2, 0.5)), 12, 5, 0.5);
  helix("spring-ends", [](double f) { return rect(2 + f, 1.5 + 0.5 * f); }, 10, 5, 3);
  helix("spring-taper", [](double f) { return ellipse(1.5 + f, 1 + 0.5 * f); }, 10, 5, 2);
  helix("ridge-run-out", [](double f) { const double k = 0.2 + 0.8 * f; return polygon({{-0.3, -0.9 * k, 0}, {0.9 * k, -0.15 * k, 0}, {0.9 * k, 0.15 * k, 0}, {-0.3, 0.9 * k, 0}}); }, 6, 2.5, 1, 4);
  ring("ring-circles", {circle(2), circle(3), circle(1)}, 20, 1.5 * M_PI);
  ring("ring-rects", {rect(3, 2), rect(4, 4), rect(2, 5)}, 15, M_PI);
  ring("ring-blobs", {blob(1), blob(1.5)}, 15, 2 * M_PI / 3);
  ring("ring-long", {slot(4, 3, 0.5), slot(3, 5, 0.7)}, 25, 1.9 * M_PI);
  const Up z = [](double) { return gp_Vec(0, 0, 1); };
  guided("path-flat", {{0, 0, 0}, {20, 5, 0}, {40, -5, 0}, {60, 0, 0}}, false, 1, same(rect(4, 3)), z, false);
  guided("path-flat-both", {{0, 0, 0}, {20, 5, 0}, {40, -5, 0}, {60, 0, 0}}, false, 1, same(ellipse(2, 1.5)), z);
  guided("path-space", {{0, 0, 0}, {15, 5, 3}, {30, -4, 8}, {45, 10, 14}, {60, 30, 10}, {50, 50, 5}}, false, 3, same(slot(4, 3, 0.6)), z);
  guided("path-loop", {{30, 0, 0}, {20, 25, 4}, {-5, 30, 6}, {-30, 5, 3}, {-15, -25, 0}, {15, -20, -2}}, true, 4, same(ngon(6, 2)), z);
  vector<gp_Pnt> rail;
  for (int i = 0; i < 14; ++i) rail.emplace_back(12.0 * i, 9.0 * std::sin(0.6 * i), 2.5 * i + 3.0 * std::cos(0.8 * i));
  guided("rail", rail, false, 3, same(rect(3, 5)), z);
  guided("rail-one", rail, false, 1, same(circle(1.5)), z, false);
  guided("rail-tilting", rail, false, 2, same(rect(5, 2)), [](double u) { return gp_Vec(0.3 * std::sin(u / 40), 0.4 * std::cos(u / 30), 1); });
  guided("varying", {{0, 0, 0}, {20, 6, 4}, {45, -3, 9}, {70, 4, 6}}, false, 3, [](double f) { return rect(3 + 2 * f, 4 - f); }, z);
  guided("varying-blob", {{0, 0, 0}, {20, 6, 4}, {45, -3, 9}, {70, 4, 6}}, false, 2, [](double f) { return blob(1.5 + f); }, z);
  const gp_Vec t0(1, 0, 0), t1(0.6, 0.8, 0);
  guided("transition", {{0, 0, 0}, {5, 0.2, 0}, {10, 1.1, 0}, {15, 3.2, 0}, {19, 6.8, 0}}, false, 1, same(slot(3, 2, 0.4)), z, true, &t0, &t1);
  vector<gp_Pnt> tight;
  for (int i = 0; i <= 12; ++i) tight.emplace_back(8 * std::cos(0.7 * i), 8 * std::sin(0.7 * i), 1.7 * i);
  guided("coil-path", tight, false, 6, same(rect(1.5, 1)), z, true, nullptr, nullptr, {0, 2, 5});
}

// ---- the other ways -----------------------------------------------------------------------------------------

static TopoDS_Edge seg(const gp_Pnt& a, const gp_Pnt& b) { return BRepBuilderAPI_MakeEdge(a, b).Edge(); }
static TopoDS_Edge arc3(const gp_Pnt& a, const gp_Pnt& b, const gp_Pnt& c) { return BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(a, b, c).Value()).Edge(); }

static void run_support(const Pipe& q, const TopoDS_Shape& both);

static void modes() {
  const vector<gp_Pnt> pp{{0, 0, 0}, {3, 2, 10}, {-2, 8, 22}, {5, 12, 35}};
  const TopoDS_Wire spline = wire_of({BRepBuilderAPI_MakeEdge(through(pp, chords(pp, false), false)).Edge()});
  gp_Pnt p0;
  gp_Vec t0;
  through(pp, chords(pp, false), false)->D1(0, p0, t0);
  const gp_Trsf at = seat(p0, gp_Dir(t0), gp_Dir(gp_Vec(0, 1, 0).Crossed(t0)));
  const TopoDS_Wire bend = wire_of({seg({0, 0, 0}, {0, 0, 20}), arc3({0, 0, 20}, {10 - 10 * std::cos(M_PI / 4), 0, 20 + 10 * std::sin(M_PI / 4)}, {10, 0, 30}), seg({10, 0, 30}, {30, 0, 30})});
  const TopoDS_Wire helix1 = wire_of({helix_edge(10, 6, 0, std::sqrt(4 * M_PI * M_PI + 36))});
  for (const string m : {"none", "corrected", "frenet", "discrete", "fixed", "binormal"}) {
    for (int s = 0; s < 3; ++s) {
      Pipe c;
      c.mode = m;
      c.ax = gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0));
      c.dir = s == 0 ? gp_Dir(1, 0, 0) : s == 1 ? gp_Dir(0, 1, 0) : gp_Dir(0, 0, 1);
      c.spine = s == 0 ? spline : s == 1 ? bend : helix1;
      c.sections = {{s == 0 ? moved(slot(3, 2, 0.5), at) : s == 1 ? (TopoDS_Shape)ngon(6, 2) : (TopoDS_Shape)moved(rect(2, 2), seat({0, 0, 0}, {0, 1, 0}, {1, 0, 0}))}};
      c.name = m + (s == 0 ? "-spline" : s == 1 ? "-bend" : "-helix");
      run(c);
    }
  }
  {  // three sections found by themselves, with contact and correction
    for (int k = 0; k < 4; ++k) {
      Pipe c;
      c.name = "three-" + std::to_string(k);
      c.spine = wire_of({seg({0, 0, 0}, {0, 0, 40})});
      const bool a = k & 1, b = k & 2;
      gp_Trsf tilt;
      tilt.SetRotation(gp_Ax1(gp_Pnt(0, 0, 20), gp_Dir(1, 0, 0)), b ? 0.2 : 0.0);
      c.sections = {{circle(3, 0, a ? 1 : 0), 0, a, b}, {moved(circle(5, 20, a ? 2 : 0), tilt), 0, a, b}, {circle(2, 40), 0, a, b}};
      run(c);
    }
    Pipe c;
    c.name = "three-rect-bend";
    c.spine = bend;
    c.mode = "frenet";
    c.sections = {{rect(4, 2), 1}, {moved(rect(2, 4), seat({0, 0, 20}, {0, 0, 1}, {1, 0, 0})), 2}, {moved(rect(3, 3), seat({30, 0, 30}, {1, 0, 0}, {0, 0, -1})), 4}};
    run(c);
  }
  {  // a point at one end
    Pipe c;
    c.name = "to-a-point";
    c.spine = wire_of({seg({0, 0, 0}, {0, 0, 30})});
    c.sections = {{circle(4)}, {BRepBuilderAPI_MakeVertex(gp_Pnt(0, 0, 30)).Vertex()}};
    run(c);
    c.name = "from-a-point";
    c.sections = {{BRepBuilderAPI_MakeVertex(gp_Pnt(0, 0, 0)).Vertex()}, {ngon(5, 3, 30)}};
    run(c);
    c.name = "point-circle-point";
    c.sections = {{BRepBuilderAPI_MakeVertex(gp_Pnt(0, 0, 0)).Vertex()}, {circle(3, 12)}, {BRepBuilderAPI_MakeVertex(gp_Pnt(0, 0, 30)).Vertex()}};
    run(c);
    c.name = "two-points";
    c.sections = {{BRepBuilderAPI_MakeVertex(gp_Pnt(0, 0, 0)).Vertex()}, {BRepBuilderAPI_MakeVertex(gp_Pnt(0, 0, 30)).Vertex()}};
    run(c);
  }
  {  // laws
    for (int k = 0; k < 4; ++k) {
      Pipe c;
      c.name = "law-" + std::to_string(k);
      c.spine = k == 3 ? spline : wire_of({seg({0, 0, 0}, {0, 0, 30})});
      c.sections = {{k == 3 ? moved(circle(1.5), at) : (TopoDS_Shape)rect(3, 2)}};
      if (k == 0 || k == 3) c.law = {0, 0, 1, 1, 2.5};
      if (k == 1) c.law = {1, 0, 1, 1, 2};
      if (k == 2) c.law = {2, 0, 0, 1, 0.4, 1.6, 0.7, 0.8, 1, 1.3};
      c.simulate = 5;
      run(c);
    }
  }
  {  // closed spines
    const TopoDS_Wire ring = wire_of({BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(20, 0, 0), gp_Dir(0, 1, 0), gp_Dir(-1, 0, 0)), 20)).Edge()});
    const gp_Circ r2(gp_Ax2(gp_Pnt(20, 0, 0), gp_Dir(0, 1, 0), gp_Dir(-1, 0, 0)), 20);
    const TopoDS_Wire halves = wire_of({BRepBuilderAPI_MakeEdge(r2, 0, M_PI).Edge(), BRepBuilderAPI_MakeEdge(r2, M_PI, 2 * M_PI).Edge()});
    const vector<gp_Pnt> lp{{0, 0, 0}, {20, 6, 15}, {40, 0, 0}, {20, -6, -15}};
    const TopoDS_Wire loop = wire_of({BRepBuilderAPI_MakeEdge(through(lp, chords(lp, true), true)).Edge()});
    for (int k = 0; k < 3; ++k) {
      Pipe c;
      c.name = "ring-" + std::to_string(k);
      c.spine = k == 0 ? ring : k == 1 ? halves : loop;
      gp_Trsf t;
      if (k == 2) { gp_Pnt p; gp_Vec d; through(lp, chords(lp, true), true)->D1(0, p, d); t = seat(p, gp_Dir(d), gp_Dir(gp_Vec(0, 1, 0).Crossed(d))); }
      c.sections = {{moved(k == 1 ? rect(4, 3) : circle(3), t)}};
      c.simulate = 4;
      c.generated = true;
      run(c);
      if (k == 1) {
        c.name = "ring-two-sections";
        c.simulate = 0;
        c.sections = {{rect(4, 3), 1}, {rect(3, 5, 0), 0}};
        gp_Trsf far;
        far.SetTranslation(gp_Vec(40, 0, 0));
        c.sections[1].shape = moved(c.sections[1].shape, far);
        run(c);
      }
    }
  }
  {  // on a face
    const TopoDS_Shape cyl = BRepPrimAPI_MakeCylinder(10, 40).Shape();
    const TopoDS_Shape ball = BRepPrimAPI_MakeSphere(12).Shape();
    TopoDS_Shape side, round;
    for (TopExp_Explorer x(cyl, TopAbs_FACE); x.More(); x.Next()) { side = x.Current(); break; }
    for (TopExp_Explorer x(ball, TopAbs_FACE); x.More(); x.Next()) { round = x.Current(); break; }
    for (int k = 0; k < 3; ++k) {
      const TopoDS_Shape f = k == 2 ? round : side;
      TopLoc_Location loc;
      const Handle(Geom_Surface) s = BRep_Tool::Surface(TopoDS::Face(f), loc);
      const gp_Pnt2d a(0.2, k == 2 ? -0.4 : 3), b(k == 0 ? 3.0 : 1.7, k == 2 ? 0.7 : 25);
      const Handle(Geom2d_Line) l = new Geom2d_Line(a, gp_Dir2d(b.XY() - a.XY()));
      TopoDS_Edge e = BRepBuilderAPI_MakeEdge(l, s, 0, a.Distance(b)).Edge();
      BRepLib::BuildCurves3d(e);
      gp_Pnt p;
      gp_Vec d;
      double u0, u1;
      const Handle(Geom_Curve) cc = BRep_Tool::Curve(e, u0, u1);
      cc->D1(u0, p, d);
      Pipe c;
      c.name = "support-" + std::to_string(k);
      TopoDS_Wire w = wire_of({e});
      // The spine and its face have to share the surface: they go through the text together.
      TopoDS_Compound both;
      BRep_Builder().MakeCompound(both);
      BRep_Builder().Add(both, w);
      BRep_Builder().Add(both, f);
      c.mode = "support";
      c.sections = {{moved(rect(2, 1), seat(p, gp_Dir(d), gp_Dir(gp_Vec(0, 0, 1).Crossed(d))))}};
      const TopoDS_Shape again = reread(both);
      TopoDS_Iterator it(again);
      c.spine = it.Value();
      it.Next();
      c.other = it.Value();
      run_support(c, again);
    }
  }
  {  // guides with equivalence and contact
    const TopoDS_Wire up = wire_of({seg({0, 0, 0}, {0, 0, 40})});
    const vector<gp_Pnt> gp{{5, 0, 0}, {7, 1, 13}, {6, 3, 27}, {8, 2, 40}};
    const TopoDS_Wire guide = wire_of({BRepBuilderAPI_MakeEdge(through(gp, chords(gp, false), false)).Edge()});
    const TopoDS_Wire lines = polygon({{5, 0, 0}, {7, 1, 13}, {6, 3, 27}, {8, 2, 40}}, false);
    const vector<gp_Pnt> sp{{0, 0, 0}, {1, 2, 13}, {-1, 1, 27}, {0, 0, 40}};
    const TopoDS_Wire wavy = wire_of({BRepBuilderAPI_MakeEdge(through(sp, chords(sp, false), false)).Edge()});
    for (int k = 0; k < 3; ++k)
      for (int eq = 0; eq < 2; ++eq)
        for (int ct = 0; ct < 3; ++ct) {
          Pipe c;
          c.name = string(k == 0 ? "guide-line" : k == 1 ? "guide-polyline" : "guide-wavy") + (eq ? "-ac" : "-plan") + (ct == 0 ? "" : ct == 1 ? "-contact" : "-border");
          c.spine = k == 2 ? wavy : up;
          c.other = k == 1 ? lines : guide;
          c.mode = "aux";
          c.equivalence = eq;
          c.contact = ct;
          c.sections = {{circle(5)}};
          run(c);
        }
    Pipe c;
    c.name = "guide-two-edges";
    c.spine = wire_of({seg({0, 0, 0}, {0, 0, 15}), seg({0, 0, 15}, {0, 0, 40})});
    c.other = guide;
    c.mode = "aux";
    c.equivalence = true;
    c.sections = {{rect(3, 4)}};
    run(c);
    c.name = "guide-closed";
    const vector<gp_Pnt> cp{{10, 0, 0}, {0, 10, 1}, {-10, 0, 0}, {0, -10, -1}}, cg{{14, 0, 2}, {0, 14, 3}, {-14, 0, 2}, {0, -14, 1}};
    c.spine = wire_of({BRepBuilderAPI_MakeEdge(through(cp, chords(cp, true), true)).Edge()});
    c.other = wire_of({BRepBuilderAPI_MakeEdge(through(cg, chords(cg, true), true)).Edge()});
    c.sections = {{moved(rect(2, 2), seat({10, 0, 0}, {0, 1, 0}, {1, 0, 0}))}};
    for (int eq = 0; eq < 2; ++eq) { c.equivalence = eq; c.name = string("guide-closed") + (eq ? "-ac" : "-plan"); run(c); }
  }
  for (int k = 0; k < 2; ++k)  // twisted along a straight line by a curve on a cylinder (a blade) or on a cone
    for (int eq = 0; eq < 2; ++eq) {
      const double h = k ? 40 : 60, a = k ? 15 : 20, b = k ? 15 : 0.2, slope = k ? std::atan((5 - 15) * std::sqrt(2.0) / h) : 0;
      Handle(Geom_Surface) on;
      if (k) on = new Geom_ConicalSurface(gp_Ax3(gp::XOY()), slope, 15 * std::sqrt(2.0));
      else on = new Geom_CylindricalSurface(gp_Ax3(gp::XOY()), std::hypot(a, b));
      const double du = (k ? M_PI : 2 * M_PI) / h, dv = 1 / std::cos(slope);
      TopoDS_Edge e = BRepBuilderAPI_MakeEdge(new Geom2d_Line(gp_Pnt2d(std::atan2(b, a), 0), gp_Dir2d(du, dv)), on, 0, h * std::hypot(du, dv)).Edge();
      BRepLib::BuildCurves3d(e, 1e-9, GeomAbs_C2, 14, 0);
      Pipe c;
      c.name = string(k ? "taper" : "blade") + (eq ? "-ac" : "-plan");
      c.spine = wire_of({seg({0, 0, 0}, {0, 0, h})});
      c.other = wire_of({e});
      c.mode = "aux";
      c.equivalence = eq;
      c.contact = k ? 1 : 0;
      c.degree = 14;
      c.tol = {1e-7, 1e-7, 1e-6};
      c.sections = {{rect(2 * a, 2 * b)}};
      run(c);
    }
  {  // approximation settings
    const TopoDS_Wire helix2 = wire_of({helix_edge(10, 6, 0, 2 * std::sqrt(4 * M_PI * M_PI + 36))});
    for (int k = 0; k < 4; ++k) {
      Pipe c;
      c.name = "limits-" + std::to_string(k);
      c.spine = helix2;
      c.sections = {{moved(ellipse(1.5, 1), seat({0, 0, 0}, {0, 1, 0}, {1, 0, 0}))}};
      c.degree = k == 0 ? 5 : 0;
      c.segments = k == 1 ? 3 : 0;
      c.c1 = k == 2;
      if (k == 3) c.tol = {1e-6, 1e-6, 1e-3};
      run(c);
    }
    Pipe c;
    c.name = "force-c1-kinked";
    const TopoDS_Edge e = BRepBuilderAPI_MakeEdge([] {
      NCollection_Array1<gp_Pnt> p(1, 5);
      p(1) = gp_Pnt(0, 0, 0); p(2) = gp_Pnt(0, 0, 10); p(3) = gp_Pnt(0, 0, 20); p(4) = gp_Pnt(3, 0, 30); p(5) = gp_Pnt(6, 0, 40);
      NCollection_Array1<double> k(1, 3);
      k(1) = 0; k(2) = 1; k(3) = 2;
      NCollection_Array1<int> m(1, 3);
      m(1) = 3; m(2) = 2; m(3) = 3;
      return Handle(Geom_BSplineCurve)(new Geom_BSplineCurve(p, k, m, 2));
    }()).Edge();
    c.spine = wire_of({e});
    c.sections = {{circle(2)}};
    run(c);
    c.name = "force-c1-kinked-on";
    c.c1 = true;
    run(c);
  }
}

// The spine lies on a face: both are read from one text.
static void run_support(const Pipe& q, const TopoDS_Shape& both) {
  string j = "{\"name\":" + oracle::str(q.name) + ",\"both\":" + shape_json(both) + ",\"mode\":\"support\"";
  Sect s = q.sections[0];
  s.shape = reread(s.shape);
  j += ",\"sections\":[{\"shape\":" + shape_json(s.shape) + ",\"vertex\":0,\"contact\":false,\"correction\":false}]";
  try {
    BRepOffsetAPI_MakePipeShell mk(TopoDS::Wire(q.spine));
    j += ",\"support_ok\":" + string(yes(mk.SetMode(q.other)));
    mk.Add(s.shape);
    mk.Build();
    j += ",\"done\":" + string(yes(mk.IsDone())) + ",\"status\":" + std::to_string((int)mk.GetStatus());
    if (mk.IsDone()) {
      j += ",\"err\":" + oracle::num(mk.ErrorOnSurface()) + ",\"shell\":" + shape_json(mk.Shape()) + ",\"shell_valid\":" + yes(valid(mk.Shape()));
      const bool ok = mk.MakeSolid();
      j += ",\"solid_ok\":" + string(yes(ok));
      if (ok) j += ",\"solid\":" + shape_json(mk.Shape()) + ",\"solid_valid\":" + yes(valid(mk.Shape()));
    }
    out.case_(j + "}");
  } catch (const Standard_Failure& e) {
    out.case_(j + ",\"error\":" + esc(e.what()) + "}");
  }
}

static void corners() {
  const TopoDS_Wire ell = polygon({{0, 0, 0}, {0, 0, 20}, {15, 0, 20}}, false);
  const TopoDS_Wire zig = polygon({{0, 0, 0}, {0, 0, 20}, {15, 0, 30}, {15, 12, 45}}, false);
  const TopoDS_Wire blunt = polygon({{0, 0, 0}, {0, 0, 20}, {4, 0, 40}}, false);
  const TopoDS_Wire frame = polygon({{0, 0, 0}, {0, 0, 30}, {40, 0, 30}, {40, 0, 0}});
  const TopoDS_Wire mixed = wire_of({seg({0, 0, 0}, {0, 0, 20}), arc3({0, 0, 20}, {10 - 10 * std::cos(M_PI / 4), 0, 20 + 10 * std::sin(M_PI / 4)}, {10, 0, 30}), seg({10, 0, 30}, {10, 15, 30})});
  const TopoDS_Wire spines[5] = {ell, zig, blunt, frame, mixed};
  const char* names[5] = {"ell", "zig", "blunt", "frame", "mixed"};
  const TopoDS_Wire prof[4] = {circle(2), rect(3, 2), blob(1), slot(4, 3, 0.8)};
  const char* pn[4] = {"circle", "rect", "blob", "slot"};
  for (int s = 0; s < 5; ++s)
    for (int p = 0; p < 4; ++p)
      for (int t = 0; t < 3; ++t) {
        Pipe c;
        c.name = string(names[s]) + "-" + pn[p] + (t == 0 ? "-modified" : t == 1 ? "-right" : "-round");
        c.spine = spines[s];
        c.transition = t;
        c.sections = {{prof[p]}};
        c.generated = s == 1 && p == 1;
        run(c);
      }
}

int main(int argc, char** argv) {
  const string which = argc > 1 ? argv[1] : "datum";
  out.begin(("brepfill_pipeshell_" + which).c_str());
  if (which == "datum") datum();
  if (which == "modes") modes();
  if (which == "corners") corners();
  out.end();
}
