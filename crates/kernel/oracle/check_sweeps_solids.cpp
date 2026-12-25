// Random sweeps and lofts of wires as a modelled part has them: cut out of solids, with 2D curves, seams and reversed
// edges, offset, rational, cut in many pieces or not in order. The answers have the formats of check_sweeps.
//   check_sweeps_solids pipeshell|loft|pipe|draft|evolved|ruled|support|corner <seed> <count> [first]
//   check_sweeps_solids turned-pipeshell|turned-pipe|turned-loft ...: round paths and sections of lines and arcs, whose
// walls are cylinders, cones, balls and rings
//   check_sweeps_solids pointed-pipeshell ...: the same with a section that shrinks to a point at an end, or inside
#define CHECK_SWEEPS_TAKEN_IN
#include "check_sweeps.cpp"

#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepAlgoAPI_Section.hxx>
#include <BRepBuilderAPI_NurbsConvert.hxx>
#include <BRepFill.hxx>
#include <BRepFill_CompatibleWires.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepGProp.hxx>
#include <BRepOffsetAPI_MakeOffset.hxx>
#include <GProp_GProps.hxx>
#include <GeomConvert.hxx>
#include <Geom_Hyperbola.hxx>
#include <Geom_OffsetCurve.hxx>
#include <NCollection_HSequence.hxx>
#include <ShapeAnalysis_FreeBounds.hxx>

using Edges = vector<TopoDS_Edge>;

static Edges edges_of(const TopoDS_Shape& s) {
  Edges v;
  for (TopExp_Explorer x(s, TopAbs_EDGE); x.More(); x.Next()) v.push_back(TopoDS::Edge(x.Current()));
  return v;
}

static double length_of(const TopoDS_Shape& s) {
  GProp_GProps g;
  BRepGProp::LinearProperties(s, g);
  return g.Mass();
}

static TopoDS_Shape shifted(const TopoDS_Shape& s, double x, double y, double z) {
  gp_Trsf t;
  t.SetTranslation(gp_Vec(x, y, z));
  return moved(s, t);
}

// The longest wire that the edges of a section make.
static TopoDS_Wire longest(const TopoDS_Shape& section) {
  occ::handle<NCollection_HSequence<TopoDS_Shape>> e = new NCollection_HSequence<TopoDS_Shape>(), w;
  for (const TopoDS_Edge& q : edges_of(section)) e->Append(q);
  if (e->IsEmpty()) throw Standard_Failure("no section");
  ShapeAnalysis_FreeBounds::ConnectEdgesToWires(e, 1e-6, false, w);
  TopoDS_Shape best;
  double most = -1;
  for (int i = 1; i <= w->Length(); ++i) {
    const double l = length_of(w->Value(i));
    if (l > most) { most = l; best = w->Value(i); }
  }
  return TopoDS::Wire(best);
}

// A plate about the origin, from z = 0 up: bosses, bores, notches, round edges.
static TopoDS_Shape plate(Pick& r, double k, double h) {
  const double w = k * r.nice(0.8, 1.4), d = k * r.nice(0.6, 1.2);
  TopoDS_Shape s = BRepPrimAPI_MakeBox(gp_Pnt(-w, -d, 0), gp_Pnt(w, d, h)).Solid();
  if (r.chance(0.5)) {
    BRepFilletAPI_MakeFillet f(s);
    int n = 0;
    for (const TopoDS_Edge& e : edges_of(s)) {
      double a, b;
      const gp_Pnt p = BRep_Tool::Curve(e, a, b)->Value(a), q = BRep_Tool::Curve(e, a, b)->Value(b);
      if (std::fabs(p.Z() - q.Z()) > h / 2 && r.chance(0.35)) { f.Add(std::min(w, d) * r.u(0.1, 0.5), e); ++n; }
    }
    if (n) { f.Build(); if (f.IsDone()) s = f.Shape(); }
  }
  const int cuts = r.below(4);
  for (int i = 0; i < cuts; ++i) {
    const double x = r.u(-1.1, 1.1) * w, y = (r.chance(0.5) ? 1 : -1) * d * r.u(0.8, 1.2), q = k * r.u(0.1, 0.35);
    TopoDS_Shape tool;
    if (r.chance(0.5)) tool = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, y, -h), gp::DZ()), q, 4 * h).Shape();
    else tool = BRepPrimAPI_MakeBox(gp_Pnt(x - q, y - q, -h), gp_Pnt(x + q, y + 0.7 * q, 3 * h)).Shape();
    if (r.chance(0.5)) s = BRepAlgoAPI_Cut(s, tool).Shape();
    else s = BRepAlgoAPI_Fuse(s, r.chance(0.5) ? tool : (TopoDS_Shape)BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, y, 0), gp::DZ()), q, h).Shape()).Shape();
  }
  return s;
}

static TopoDS_Face lowest_face(const TopoDS_Shape& s, double z) {
  for (TopExp_Explorer x(s, TopAbs_FACE); x.More(); x.Next()) {
    const occ::handle<Geom_Plane> p = occ::down_cast<Geom_Plane>(BRep_Tool::Surface(TopoDS::Face(x.Current())));
    if (!p.IsNull() && p->Pln().Axis().Direction().IsParallel(gp::DZ(), 1e-9) && std::fabs(p->Location().Z() - z) < 1e-9) return TopoDS::Face(x.Current());
  }
  throw Standard_Failure("no flat face");
}

// The same edges in another order, put into the wire by the builder.
static TopoDS_Wire shuffled(Pick& r, const TopoDS_Wire& w) {
  Edges e;
  for (BRepTools_WireExplorer x(w); x.More(); x.Next()) e.push_back(x.Current());
  for (size_t i = e.size(); i > 1; --i) std::swap(e[i - 1], e[(size_t)r.below((int)i)]);
  TopoDS_Wire q;
  BRep_Builder b;
  b.MakeWire(q);
  for (const TopoDS_Edge& x : e) b.Add(q, x);
  q.Closed(w.Closed());
  return q;
}

static TopoDS_Wire pieces(Pick& r, double k) {
  const gp_Circ c(gp::XOY(), k);
  const int n = 2 + r.below(9);
  vector<double> a{r.u(0, 1)};
  for (int i = 1; i < n; ++i) a.push_back(a.back() + (r.chance(0.2) ? 1e-3 : r.u(0.2, 2)));
  const double all = a.back() + r.u(0.2, 2) - a[0];
  BRepBuilderAPI_MakeWire m;
  for (int i = 0; i < n; ++i) {
    const double f = a[0] + 2 * M_PI * (a[i] - a[0]) / all, l = i + 1 < n ? a[0] + 2 * M_PI * (a[i + 1] - a[0]) / all : a[0] + 2 * M_PI;
    m.Add(BRepBuilderAPI_MakeEdge(c, f, l).Edge());
  }
  return m.Wire();
}

static TopoDS_Wire gear_wire(Pick& r, double k) {
  const int teeth = 6 + r.below(14), per = 1 + r.below(3);
  vector<gp_Pnt> p = lofts::gear_outline(teeth, k, k * r.u(0.04, 0.12), per);
  return polygon(p);
}

// A profile in the plane z = 0, about the origin.
static TopoDS_Wire part_profile(Pick& r, int kind, double k) {
  switch (kind) {
    case 0: {  // cut across
      const TopoDS_Shape body = shifted(plate(r, k, 2 * k), 0, 0, -k);
      BRepAlgoAPI_Section s(body, gp_Pln(gp::XOY()), false);
      if (r.chance(0.5)) s.ComputePCurveOn1(true);
      s.Build();
      return longest(s.Shape());
    }
    case 1: return BRepTools::OuterWire(lowest_face(plate(r, k, k), 0));
    case 2: {
      BRepOffsetAPI_MakeOffset m(BRepBuilderAPI_MakeFace(profile_of(r, r.of({0, 2, 3, 4, 5}), k * 0.8), true).Face(), r.chance(0.6) ? GeomAbs_Arc : GeomAbs_Intersection);
      m.Perform(k * r.u(-0.1, 0.25));
      return longest(m.Shape());
    }
    case 3: return TopoDS::Wire(BRepBuilderAPI_NurbsConvert(profile_of(r, r.below(PROFILES), k), true).Shape());
    case 4: return pieces(r, k);
    case 5: return shuffled(r, profile_of(r, r.of({2, 3, 4, 5, 7}), k));
    case 6: return gear_wire(r, k);
    case 7: return r.chance(0.5) ? rect(2 * k, k * r.of({1e-2, 1e-3, 1e-4})) : polygon({{-k, -k, 0}, {k, -k, 0}, {k, k, 0}, {k * 0.999, k, 0}, {-k, k * 0.9, 0}});
    case 8: {  // an outline with parallel curves of splines
      const occ::handle<Geom_Curve> c = BRep_Tool::Curve(edges_of(spline_outline(r, k))[0], *new double, *new double);
      return wire_of({BRepBuilderAPI_MakeEdge(occ::handle<Geom_Curve>(new Geom_OffsetCurve(c, k * r.u(-0.1, 0.1), gp::DZ()))).Edge()});
    }
    default: {  // half an ellipse and a chord, the ellipse from a rational spline
      TopoDS_Wire w = half_moon(r, k);
      BRep_Builder b;
      TopoDS_Wire q;
      b.MakeWire(q);
      for (const TopoDS_Edge& e : edges_of(w.Reversed())) b.Add(q, e);
      q.Closed(true);
      return q;
    }
  }
}
static const int PARTS = 10;

static TopoDS_Wire any_profile(Pick& r, double k) { return r.chance(0.8) ? part_profile(r, r.below(PARTS), k) : profile_of(r, r.below(PROFILES), k); }

static Spine part_spine(Pick& r, double L) {
  Spine s;
  s.tight = L;
  const int kind = r.below(13);
  auto at = [&](double x, double y, double z) { return gp_Pnt(L * x, L * y, L * z); };
  if (kind == 0) {  // round the top of a body
    s.kind = "rim";
    s.wire = BRepTools::OuterWire(lowest_face(plate(r, 4 * L, L), L));
    s.tight = 0.3 * L;
  } else if (kind == 1) {  // where two round bodies meet
    s.kind = "crossing";
    const double a = L * r.nice(1, 2), b = L * r.nice(2, 3);
    const TopoDS_Shape c = BRepPrimAPI_MakeCylinder(gp_Ax2(at(0, 0, -5), gp::DZ()), a, 10 * L).Shape();
    const TopoDS_Shape d = BRepPrimAPI_MakeCylinder(gp_Ax2(at(-5, r.u(-0.4, 0.4), 0), gp_Dir(1, r.u(-0.4, 0.4), 0)), b, 10 * L).Shape();
    BRepAlgoAPI_Section q(c, d, false);
    q.Approximation(r.chance(0.7));
    q.ComputePCurveOn1(r.chance(0.5));
    q.Build();
    s.wire = longest(q.Shape());
    s.tight = 0.5 * a;
  } else if (kind == 2) {
    s = spine_of(r, 3, L);
    s.wire = TopoDS::Wire(BRepBuilderAPI_NurbsConvert(s.wire, true).Shape());
    s.kind = "nurbs-tube";
  } else if (kind == 3) {  // one curve with kinks
    s.kind = "kinks";
    vector<gp_Pnt> p{at(0, 0, 0)};
    const int n = 3 + r.below(4);
    for (int i = 1; i < n; ++i) p.push_back(at(r.u(-0.5, 0.5), r.u(-0.5, 0.5), i));
    NCollection_Array1<gp_Pnt> a(1, n);
    NCollection_Array1<double> u(1, n);
    NCollection_Array1<int> m(1, n);
    for (int i = 0; i < n; ++i) { a(i + 1) = p[i]; u(i + 1) = i; m(i + 1) = i == 0 || i == n - 1 ? 2 : 1; }
    occ::handle<Geom_BSplineCurve> c = new Geom_BSplineCurve(a, u, m, 1);
    if (r.chance(0.5)) c->IncreaseDegree(3);
    s.wire = wire_of({BRepBuilderAPI_MakeEdge(c).Edge()});
  } else if (kind == 4) {
    s.kind = "parallel";
    BRepOffsetAPI_MakeOffset m(BRepBuilderAPI_MakeFace(r.chance(0.5) ? rect(4 * L, 6 * L) : ngon(5, 3 * L), true).Face(), GeomAbs_Arc);
    m.Perform(L * r.u(0.6, 1.5));
    s.wire = longest(m.Shape());
    s.tight = 0.5 * L;
  } else if (kind == 5) {  // a helix that grows
    s.kind = "cone-helix";
    const occ::handle<Geom_ConicalSurface> c = new Geom_ConicalSurface(gp_Ax3(at(-2, 0, 0), gp::DZ(), gp::DX()), r.u(0.1, 0.7), 2 * L);
    TopoDS_Edge e = BRepBuilderAPI_MakeEdge(new Geom2d_Line(gp_Pnt2d(0, 0), gp_Dir2d(2 * M_PI, L * r.u(0.5, 1.5))), c, 0, r.of({3.0, 7.0, 15.0})).Edge();
    BRepLib::BuildCurve3d(e, 1e-6, GeomAbs_C1, 14, 30);
    s.wire = wire_of({e});
    s.tight = 0.5 * L;
  } else if (kind == 6) {
    s.kind = "bezier";
    const int n = 3 + r.below(6);
    NCollection_Array1<gp_Pnt> p(1, n);
    for (int i = 1; i <= n; ++i) p(i) = at(r.u(-1, 1), r.u(-1, 1), i * 1.0);
    if (r.chance(0.4)) {
      NCollection_Array1<double> w(1, n);
      for (int i = 1; i <= n; ++i) w(i) = r.u(0.5, 2);
      s.wire = wire_of({BRepBuilderAPI_MakeEdge(occ::handle<Geom_Curve>(new Geom_BezierCurve(p, w))).Edge()});
    } else s.wire = wire_of({BRepBuilderAPI_MakeEdge(occ::handle<Geom_Curve>(new Geom_BezierCurve(p))).Edge()});
    s.tight = 0.5 * L;
  } else if (kind == 7) {  // short and long edges in a line, or almost
    s.kind = "steps";
    vector<gp_Pnt> p{at(0, 0, 0)};
    const double lean = r.of({0.0, 1e-9, 1e-6, 1e-3, 0.02});
    const int n = 3 + r.below(6);
    for (int i = 1; i < n; ++i) p.push_back(p.back().Translated(gp_Vec(r.u(-1, 1) * lean, r.u(-1, 1) * lean, 1) * L * r.of({1.0, 0.01, 0.3})));
    s.wire = polygon(p, false);
  } else if (kind == 8) {  // edges against the wire
    s = spine_of(r, r.of({1, 3, 11}), L);
    BRepBuilderAPI_MakeWire m;
    for (BRepTools_WireExplorer x(s.wire); x.More(); x.Next()) {
      double a, b;
      const occ::handle<Geom_Curve> c = BRep_Tool::Curve(x.Current(), a, b);
      if (r.chance(0.5)) m.Add(x.Current());
      else m.Add(TopoDS::Edge(BRepBuilderAPI_MakeEdge(c->Reversed(), c->ReversedParameter(b), c->ReversedParameter(a)).Edge().Reversed()));
    }
    s.wire = m.Wire();
    s.kind += "-against";
  } else if (kind == 9) {
    s.kind = "hyperbola";
    s.wire = wire_of({BRepBuilderAPI_MakeEdge(occ::handle<Geom_Curve>(new Geom_Hyperbola(gp_Ax2(gp::Origin(), any_dir(r)), L, L * r.u(0.5, 2))), -r.u(0.2, 1.5), r.u(0.2, 1.5)).Edge()});
    s.tight = 0.4 * L;
  } else if (kind == 10) {  // the parallel of a curve in space
    s.kind = "offset";
    const Spine q = spine_of(r, r.of({4, 9, 6}), L);
    const TopoDS_Edge e = edges_of(q.wire)[0];
    double a, b;
    const occ::handle<Geom_Curve> c = BRep_Tool::Curve(e, a, b);
    s.wire = wire_of({BRepBuilderAPI_MakeEdge(occ::handle<Geom_Curve>(new Geom_OffsetCurve(c, L * r.u(-0.2, 0.2), any_dir(r))), a, b).Edge()});
    s.tight = 0.5 * L;
  } else if (kind == 11) {  // many edges in space, all smooth
    s.kind = "chain";
    vector<gp_Pnt> p;
    const int n = 5 + r.below(8);
    for (int i = 0; i < n; ++i) p.push_back(at(std::cos(0.7 * i) + r.u(-0.1, 0.1), std::sin(0.7 * i), 0.6 * i));
    const Handle(Geom_BSplineCurve) c = through(p, chords(p, false), false);
    BRepBuilderAPI_MakeWire m;
    const int cuts = 2 + r.below(12);
    for (int i = 0; i < cuts; ++i) {
      const double a = c->FirstParameter(), d = c->LastParameter() - a;
      m.Add(BRepBuilderAPI_MakeEdge(c, a + d * i / cuts, i + 1 == cuts ? c->LastParameter() : a + d * (i + 1) / cuts).Edge());
    }
    s.wire = m.Wire();
    s.tight = 0.4 * L;
  } else {  // a rounded rectangle that starts anywhere, or an eight
    s.kind = "track";
    if (r.chance(0.5)) s.wire = shuffled(r, slot(8 * L, 5 * L, L * r.u(0.5, 2)));
    else {
      vector<gp_Pnt> p;
      for (int i = 0; i < 8; ++i) p.push_back(at(4 * std::cos(M_PI * i / 4), 2 * std::sin(M_PI * i / 2), 0.7 * std::sin(M_PI * i / 4 + 0.3)));
      s.wire = outline(p);
    }
    s.tight = 0.5 * L;
  }
  if (r.chance(0.15)) {
    const gp_Trsf t = displaced(at(r.u(-3, 3), r.u(-3, 3), r.u(-3, 3)), any_dir(r), any_dir(r));
    s.wire = r.chance(0.5) ? TopoDS::Wire(s.wire.Moved(TopLoc_Location(t))) : TopoDS::Wire(moved(s.wire, t));
    s.kind += "-moved";
  }
  begin_of(s);
  return s;
}

static void end_of(const TopoDS_Shape& spine, gp_Pnt& p, gp_Vec& d) {
  BRepTools_WireExplorer w(TopoDS::Wire(spine));
  TopoDS_Edge last;
  for (; w.More(); w.Next()) last = w.Current();
  double a, b;
  const occ::handle<Geom_Curve> g = BRep_Tool::Curve(last, a, b);
  const bool back = last.Orientation() == TopAbs_REVERSED;
  g->D1(back ? a : b, p, d);
  if (back) d.Reverse();
}

static void part_pipeshell(const string& name, Pick& r) {
  const double L = size_of(r);
  const bool odd_path = r.chance(0.7);
  const Spine s = odd_path ? part_spine(r, L) : spine_of(r, r.below(SPINES), L);
  const double k = s.tight * (r.chance(0.8) ? r.u(0.05, 0.4) : r.u(0.4, 1.0));
  shells::Pipe c;
  c.name = name + "-" + s.kind;
  c.spine = s.wire;
  const gp_Dir t(s.t);
  gp_Dir x = across(t);
  if (r.chance(0.3)) x.Rotate(gp_Ax1(gp::Origin(), t), r.u(0, 6));
  const uint64_t shape = r.next();
  const int kind = r.below(PARTS);
  auto section = [&](double f) { Pick q(shape); return part_profile(q, kind, k * f); };
  c.sections.push_back({worn(r, section(1), displaced(s.p, t, x))});
  const int m = r.below(10);
  c.mode = m < 1 ? "none" : m < 3 ? "corrected" : m < 5 ? "frenet" : m < 6 ? "discrete" : m < 7 ? "fixed" : m < 8 ? "binormal" : "aux";
  c.ax = gp_Ax2(s.p, any_dir(r));
  c.dir = r.chance(0.5) ? gp::DZ() : any_dir(r);
  if (c.mode == "aux") {
    gp_Trsf aside;
    aside.SetTranslation(gp_Vec(x) * L * r.u(0.05, 0.5));
    c.other = r.chance(0.8) ? (TopoDS_Shape)moved(s.wire, aside) : (TopoDS_Shape)part_spine(r, L).wire;
    c.equivalence = r.chance(0.5);
    c.contact = r.chance(0.6) ? 0 : 1 + r.below(2);
  }
  c.transition = r.chance(0.3) ? -1 : r.below(3);
  if (r.chance(0.15)) c.degree = r.of({3, 5, 8, 14});
  if (r.chance(0.25)) c.segments = r.of({1, 5, 60, 120});
  c.c1 = r.chance(0.2);
  if (r.chance(0.2)) c.tol = {L * r.of({1e-3, 1e-5, 1e-7, 1e-9}), L * r.of({1e-3, 1e-6}), r.of({1e-2, 1e-4, 1e-6})};
  if (r.chance(0.15)) {
    if (r.chance(0.4)) c.law = {0, 0, 1, r.u(0.5, 1.5), r.u(0.3, 2)};
    else if (r.chance(0.5)) c.law = {1, 0, 1, r.u(0.5, 1.5), r.u(0.3, 2)};
    else c.law = {2, 0, 0, 1, 0.3, r.u(0.5, 1.5), 0.7, r.u(0.5, 1.5), 1, 1};
  } else if (r.chance(0.35)) {
    gp_Pnt p;
    gp_Vec d;
    end_of(c.spine, p, d);
    TopoDS_Vertex v0, v1;
    TopExp::Vertices(TopoDS::Wire(c.spine), v0, v1);
    if (r.chance(0.1)) c.sections.push_back({BRepBuilderAPI_MakeVertex(p).Vertex()});
    else c.sections.push_back({worn(r, r.chance(0.6) ? section(r.u(0.5, 1.5)) : any_profile(r, k * r.u(0.5, 1.5)), displaced(p, gp_Dir(d), across(gp_Dir(d))))});
    if (r.chance(0.7) && !v0.IsNull() && !v0.IsSame(v1)) {
      c.sections[0].vertex = vertex_index(c.spine, v0);
      c.sections[1].vertex = vertex_index(c.spine, v1);
    }
  }
  if (r.chance(0.12)) for (auto& q : c.sections) q.contact = true;
  if (r.chance(0.12)) for (auto& q : c.sections) q.correction = true;
  if (r.chance(0.1)) c.simulate = 2 + r.below(5);
  c.generated = r.chance(0.3);
  shells::run(c);
}

static void part_loft(const string& name, Pick& r) {
  lofts::Loft c;
  const double L = size_of(r) / 10, step = L * r.nice(2, 12);
  const int n = 2 + r.below(r.chance(0.2) ? 9 : 4), kind = r.below(PARTS), how = r.below(6);
  const uint64_t shape = r.next();
  const double turn = r.chance(0.5) ? 0 : r.u(-0.5, 0.5);
  const TopoDS_Wire same = part_profile(r, kind, L * r.nice(1, 6));
  double z = 0;
  for (int i = 0; i < n; ++i) {
    Pick q(shape);
    const double k = L * r.nice(1, 6);
    gp_Trsf t = displaced(gp_Pnt(r.chance(0.2) ? L * r.u(-2, 2) : 0, 0, z), gp_Dir(r.chance(0.2) ? r.u(-0.2, 0.2) : 0, 0, 1), gp_Dir(std::cos(turn * i), std::sin(turn * i), 0));
    if (how == 0) c.sections.push_back(same.Moved(TopLoc_Location(t)));  // one wire, in many places
    else c.sections.push_back(worn(r, how < 3 ? part_profile(q, kind, k) : how == 3 ? part_profile(r, kind, k) : any_profile(r, k), t));
    z += step * (r.chance(0.7) ? 1 : r.chance(0.8) ? r.u(0.1, 3) : r.of({1e-3, 1e-5, 1e-7}));
  }
  string more = how == 0 ? "-one" : how < 3 ? "-alike" : how == 3 ? "-kind" : "-mixed";
  if (r.chance(0.1)) {  // round, back to the first section
    more = "-round";
    c.sections.clear();
    const int m = 3 + r.below(4);
    for (int i = 0; i < m; ++i) {
      Pick q(shape);
      const double a = 2 * M_PI * i / m;
      c.sections.push_back(moved(part_profile(q, kind, L * r.nice(1, 3)), displaced(gp_Pnt(12 * L * std::cos(a), 12 * L * std::sin(a), 0), gp_Dir(-std::sin(a), std::cos(a), 0), gp::DZ())));
    }
    c.sections.push_back(c.sections[0]);
  } else {
    if (r.chance(0.1)) c.sections.insert(c.sections.begin(), lofts::apex(0, 0, -step));
    if (r.chance(0.1)) c.sections.push_back(lofts::apex(0, 0, z));
  }
  c.name = name + more + std::to_string(c.sections.size());
  c.ruled = r.chance(0.35);
  c.solid = r.chance(0.8);
  if (r.chance(0.4)) c.check = r.below(2);
  if (r.chance(0.3)) c.degree = r.of({1, 2, 3, 5});
  if (r.chance(0.15)) c.smoothing = 1;
  if (r.chance(0.15)) c.par = r.below(3);
  if (r.chance(0.15)) c.cont = GeomAbs_C1;
  if (r.chance(0.2)) c.pres = r.of({1e-3, 1e-5, 1e-8});
  c.mutable_input = r.chance(0.7);
  c.history = r.chance(0.3);
  lofts::run(c);
}

static void part_pipe(const string& name, Pick& r) {
  const double L = size_of(r);
  const Spine s = r.chance(0.7) ? part_spine(r, L) : spine_of(r, r.below(SPINES), L);
  const double k = s.tight * r.u(0.05, 0.45);
  const gp_Dir t(s.t);
  const gp_Trsf at = displaced(s.p, t, r.chance(0.6) ? across(t) : across(t).Rotated(gp_Ax1(gp::Origin(), t), r.u(0, 6)));
  TopoDS_Shape q;
  const int what = r.below(8);
  if (what < 2) q = any_profile(r, k);
  else if (what < 5) q = lowest_face(plate(r, k, k), 0);  // a face with holes, perhaps
  else if (what == 5) {  // two faces side by side
    BRep_Builder b;
    TopoDS_Compound both;
    b.MakeCompound(both);
    b.Add(both, lowest_face(plate(r, k, k), 0));
    b.Add(both, shifted(BRepBuilderAPI_MakeFace(any_profile(r, 0.5 * k), true).Face(), 2.5 * k, 0, 0));
    q = both;
  } else if (what == 6) {  // a shell of two faces with one edge in common
    const TopoDS_Shape f = BRepAlgoAPI_Fuse(BRepBuilderAPI_MakeFace(rect(2 * k, k), true).Face(), shifted(BRepBuilderAPI_MakeFace(rect(2 * k, k), true).Face(), 0.5 * k, k, 0)).Shape();
    TopExp_Explorer x(f, TopAbs_SHELL);
    q = x.More() ? x.Current() : f;
  } else q = BRepBuilderAPI_MakeFace(any_profile(r, k), true).Face();
  pipes::run(name + "-" + s.kind + "-" + std::to_string(what), s.wire, worn(r, q, at), r.chance(0.5) ? -1 : r.of({(int)GeomFill_IsCorrectedFrenet, (int)GeomFill_IsFrenet, (int)GeomFill_IsDiscreteTrihedron}), r.chance(0.2), r.chance(0.3));
}

static void part_draft(const string& name, Pick& r) {
  const double k = r.nice(2, 12);
  const int what = r.below(3);
  TopoDS_Shape s;
  if (what == 0) s = any_profile(r, k);
  else if (what == 1) s = lowest_face(plate(r, k, k), 0);
  else {  // the free border of a cup
    const TopoDS_Shape body = plate(r, k, k);
    TopoDS_Shell cup;
    BRep_Builder b;
    b.MakeShell(cup);
    const TopoDS_Face top = lowest_face(body, k);
    for (TopExp_Explorer x(body, TopAbs_FACE); x.More(); x.Next()) if (!x.Current().IsSame(top)) b.Add(cup, x.Current());
    s = cup;
  }
  if (r.chance(0.2)) s.Reverse();
  if (r.chance(0.3)) s = s.Moved(TopLoc_Location(displaced(gp_Pnt(r.u(-9, 9), 2, 1), gp::DZ(), gp_Dir(1, r.u(-1, 1), 0))));
  const double angle = r.chance(0.1) ? 0 : r.u(-0.2, 0.7);
  const occ::handle<Geom_Surface> none;
  if (r.chance(0.5)) drafts::run(name + "-length", s, angle, r.below(2), r.chance(0.5), k * r.nice(0.3, 2), none, TopoDS_Shape(), false);
  else {
    const double z = k * r.u(1.5, 3);
    drafts::run(name + "-shape", s, angle, r.below(2), r.chance(0.5), 0, none, shifted(plate(r, 9 * k, 2 * z), 0, 0, z), r.chance(0.5));
  }
}

static void part_evolved(const string& name, Pick& r) {
  const double k = r.nice(5, 20);
  const TopoDS_Shape s = r.chance(0.6) ? (TopoDS_Shape)lowest_face(plate(r, k, k), 0) : (TopoDS_Shape)polygon({{0, 0, 0}, {2 * k, 0, 0}, {2 * k, k, 0}, {0.7 * k, 0.8 * k, 0}, {0, 2 * k, 0}});
  vector<gp_Pnt> p{{0, 0, 0}};
  const int n = 1 + r.below(4);
  const double side = r.chance(0.5) ? 1 : -1;
  for (int i = 0; i < n; ++i) p.push_back(p.back().Translated(gp_Vec(0, side * k * r.u(0, 0.12), k * r.u(-0.05, 0.3))));
  const bool solid = r.chance(0.5);
  evolved::run(name + (solid ? "-solid" : ""), s, evolved::bent(p, r.chance(0.3) ? vector<int>{0} : vector<int>{}), true, solid);
}

// BRepFill::Face and Shell, and BRepFill_CompatibleWires with nothing behind it.
static void ruled(const string& name, Pick& r) {
  static oracle::Out out;
  const double k = r.nice(1, 9);
  const bool edges = r.chance(0.5), open = edges || r.chance(0.3);
  auto one = [&](double f) -> TopoDS_Shape {
    if (!edges) return open ? open_profile(r, f) : any_profile(r, f);
    const Edges e = edges_of(r.chance(0.3) ? profile_of(r, r.below(PROFILES), f) : r.chance(0.5) ? open_profile(r, f) : part_spine(r, f).wire);
    return e[(size_t)r.below((int)e.size())];
  };
  const uint64_t shape = r.next();
  const int kind = r.below(PARTS);
  const bool alike = !edges && r.chance(0.7);
  auto next = [&]() -> TopoDS_Shape { Pick q(shape); return alike ? (TopoDS_Shape)part_profile(q, kind, k * r.u(0.5, 1.5)) : one(k); };
  const gp_Trsf t = r.chance(0.7) ? displaced(gp_Pnt(r.u(-1, 1), r.u(-1, 1), k * r.u(0.5, 3)), gp::DZ(), gp_Dir(1, r.u(-0.5, 0.5), 0)) : displaced(gp_Pnt(r.u(-3, 3), 1, k), any_dir(r), any_dir(r));
  const TopoDS_Shape a = next(), b = r.chance(0.1) ? a.Moved(TopLoc_Location(t)) : worn(r, next(), t);
  TopoDS_Compound both;
  BRep_Builder().MakeCompound(both);
  BRep_Builder().Add(both, a);
  BRep_Builder().Add(both, b);
  const TopoDS_Shape in = reread(both);
  TopoDS_Iterator it(in);
  const TopoDS_Shape p = it.Value();
  it.Next();
  const TopoDS_Shape q = it.Value();
  string j = "{\"name\":" + oracle::str(name + (edges ? "-edges" : "-wires")) + ",\"both\":" + shape_json(in);
  started = j;
  auto answer = [&](const char* key, const std::function<TopoDS_Shape()>& f) {
    string v;
    try {
      const TopoDS_Shape s = f();
      v = string(",\"") + key + "\":" + shape_json(s);
      if (!s.IsNull()) v += string(",\"") + key + "_valid\":" + yes(BRepCheck_Analyzer(s).IsValid());
    } catch (const Standard_Failure& e) { v = string(",\"") + key + "_error\":" + esc(e.what()); }
    j += v;
  };
  if (edges) answer("face", [&] { return TopoDS_Shape(BRepFill::Face(TopoDS::Edge(p), TopoDS::Edge(q))); });
  else {
    const bool rotation = r.chance(0.7);
    j += string(",\"rotation\":") + yes(rotation);
    // Before Shell(), which gives the edges tolerances.
    const TopoDS_Shape again = BRepBuilderAPI_Copy(in).Shape();
    (void)again;
    answer("compatible", [&] {
      NCollection_Sequence<TopoDS_Shape> l;
      l.Append(p);
      l.Append(q);
      BRepFill_CompatibleWires w(l);
      w.Perform(rotation);
      if (!w.IsDone()) throw Standard_Failure(("status " + std::to_string((int)w.GetStatus())).c_str());
      TopoDS_Compound c;
      BRep_Builder().MakeCompound(c);
      for (const TopoDS_Shape& s : w.Shape()) BRep_Builder().Add(c, s);
      return TopoDS_Shape(c);
    });
    int n[2] = {0, 0};
    for (TopoDS_Iterator x(p); x.More(); x.Next()) ++n[0];
    for (TopoDS_Iterator x(q); x.More(); x.Next()) ++n[1];
    if (n[0] == n[1]) answer("shell", [&] { return TopoDS_Shape(BRepFill::Shell(TopoDS::Wire(p), TopoDS::Wire(q))); });
  }
  out.case_(j + "}");
}

// Along edges of a body, the section kept to its faces.
static void part_support(const string& name, Pick& r) {
  const double k = r.nice(5, 20);
  TopoDS_Shape body;
  const int what = r.below(5);
  if (what == 0) body = plate(r, k, k);
  else if (what == 1) body = BRepPrimAPI_MakeCylinder(gp_Ax2(gp::Origin(), any_dir(r)), k, 2 * k).Solid();
  else if (what == 2) body = BRepAlgoAPI_Common(BRepPrimAPI_MakeSphere(gp_Pnt(0, 0, 0), k).Solid(), BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(k * r.u(0, 0.3), 0, -2 * k), gp::DZ()), 0.6 * k, 4 * k).Solid()).Shape();
  else if (what == 3) body = BRepAlgoAPI_Cut(BRepPrimAPI_MakeCylinder(k, 3 * k).Solid(), BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(-2 * k, 0, 1.5 * k), gp::DX()), k * r.u(0.3, 0.8), 4 * k).Solid()).Shape();
  else body = BRepBuilderAPI_NurbsConvert(plate(r, k, k), true).Shape();
  if (r.chance(0.2)) { gp_Trsf m; m.SetMirror(gp_Ax2(gp::Origin(), gp::DX())); body = moved(body, m); }
  // One face, or the whole body, and one to three edges of a wire of a face.
  vector<TopoDS_Face> faces;
  for (TopExp_Explorer x(body, TopAbs_FACE); x.More(); x.Next()) faces.push_back(TopoDS::Face(x.Current()));
  const TopoDS_Face face = faces[(size_t)r.below((int)faces.size())];
  Edges e;
  for (BRepTools_WireExplorer x(BRepTools::OuterWire(face)); x.More(); x.Next()) if (!BRep_Tool::Degenerated(x.Current())) e.push_back(x.Current());
  const size_t first = (size_t)r.below((int)e.size()), n = 1 + (size_t)r.below(3);
  BRepBuilderAPI_MakeWire m;
  for (size_t i = 0; i < std::min(n, e.size()); ++i) m.Add(e[(first + i) % e.size()]);
  Spine s;
  s.wire = m.Wire();
  begin_of(s);
  TopoDS_Compound both;
  BRep_Builder().MakeCompound(both);
  BRep_Builder().Add(both, s.wire);
  BRep_Builder().Add(both, r.chance(0.7) ? (TopoDS_Shape)face : body);
  shells::Pipe c;
  c.name = name + "-" + std::to_string(what) + "-" + std::to_string(n);
  c.mode = "support";
  c.sections = {{moved(any_profile(r, k * r.u(0.02, 0.15)), displaced(s.p, gp_Dir(s.t), across(gp_Dir(s.t))))}};
  c.transition = r.chance(0.6) ? -1 : r.below(3);
  const TopoDS_Shape again = reread(both);
  TopoDS_Iterator it(again);
  c.spine = it.Value();
  it.Next();
  c.other = it.Value();
  shells::run_support(c, again);
}

// Bends of every angle, to turning back, and frames that do not follow the path.
static void part_corner(const string& name, Pick& r) {
  const int n = 2 + r.below(3);
  vector<gp_Pnt> p{{0, 0, 0}};
  gp_Vec d(0, 0, 1);
  for (int i = 0; i < n; ++i) {
    p.push_back(p.back().Translated(d * r.nice(5, 30)));
    const gp_Dir side = across(gp_Dir(d)).Rotated(gp_Ax1(gp::Origin(), gp_Dir(d)), r.u(0, 6));
    const double a = r.chance(0.3) ? M_PI - r.of({0.5, 0.1, 0.03, 0.02, 0.0}) : r.chance(0.2) ? r.of({1e-9, 1e-4, 0.009, 0.011}) : r.u(0.02, 3.1);
    d = gp_Vec(d * std::cos(a) + gp_Vec(side) * std::sin(a)).Normalized();
  }
  shells::Pipe c;
  c.name = name + "-" + std::to_string(n);
  const bool closed = r.chance(0.2);
  c.spine = polygon(p, closed);
  const double k = r.u(0.2, 2);
  c.sections = {{any_profile(r, k)}};
  const int m = r.below(6);
  c.mode = m < 2 ? "none" : m == 2 ? "frenet" : m == 3 ? "discrete" : m == 4 ? "fixed" : "binormal";
  c.ax = gp_Ax2(gp::Origin(), r.chance(0.5) ? gp::DZ() : any_dir(r));
  c.dir = r.chance(0.5) ? gp::DX() : any_dir(r);
  c.transition = r.below(3);
  c.generated = r.chance(0.3);
  if (r.chance(0.15)) c.law = {0, 0, 1, 1, r.u(0.5, 1.5)};
  shells::run(c);
}

// ---- walls that have a name ----------------------------------------------------------------------------------------

// An outline in the half plane x > 0, of lines and arcs. The axis of the turn is x = 0.
static TopoDS_Wire meridian(Pick& r, double R) {
  auto P = [](double x, double y) { return gp_Pnt(x, y, 0); };
  auto arc = [&](double x, double y, double q, double a, double b) {
    const bool back = r.chance(0.4);
    const gp_Circ c(gp_Ax2(P(x, y), back ? gp::DZ().Reversed() : gp::DZ(), gp_Dir(std::cos(0.3), std::sin(0.3), 0)), q);
    const gp_Pnt f(x + q * std::cos(a), y + q * std::sin(a), 0), l(x + q * std::cos(b), y + q * std::sin(b), 0);
    // From f to l, counter-clockwise; the edge itself may run the other way.
    TopoDS_Edge e = back ? BRepBuilderAPI_MakeEdge(c, l, f).Edge() : BRepBuilderAPI_MakeEdge(c, f, l).Edge();
    return e;
  };
  const double y = R * (r.chance(0.5) ? 0 : r.u(-0.5, 0.5));
  switch (r.below(7)) {
    case 0: {  // a piece of a ball about a point of the axis, and an inner wall
      const double q = R * r.nice(1, 1.75), a = -r.u(0.05, 0.9), b = r.u(0.05, 0.9), in = R * r.u(0.05, 0.5) * std::min(std::cos(a), std::cos(b));
      const gp_Pnt f(q * std::cos(a), y + q * std::sin(a), 0), l(q * std::cos(b), y + q * std::sin(b), 0);
      return wire_of({arc(0, y, q, a, b), seg(l, P(in, l.Y())), seg(P(in, l.Y()), P(in, f.Y())), seg(P(in, f.Y()), f)});
    }
    case 1: {  // between two balls
      const double q = R * r.nice(1, 1.75), p = q * r.u(0.4, 0.9), a = -r.u(0.05, 0.9), b = r.u(0.05, 0.9);
      const gp_Pnt f(q * std::cos(a), y + q * std::sin(a), 0), l(q * std::cos(b), y + q * std::sin(b), 0), g(p * std::cos(a), y + p * std::sin(a), 0), m(p * std::cos(b), y + p * std::sin(b), 0);
      return wire_of({arc(0, y, q, a, b), seg(l, m), TopoDS::Edge(arc(0, y, p, a, b).Reversed()), seg(g, f)});
    }
    case 2: {  // lines along, across and aslant
      const double x0 = R * r.u(0.2, 0.7), x1 = R * r.u(0.9, 1.6);
      return polygon({P(x0, y - 0.3 * R), P(x1, y - 0.3 * R), P(x1, y), P(x1 * r.u(0.7, 0.95), y + 0.2 * R), P(x0, y + 0.2 * R)});
    }
    case 3: {  // it reaches the axis
      const double x1 = R * r.u(0.6, 1.4);
      return r.chance(0.5) ? polygon({P(0, y - 0.3 * R), P(x1, y - 0.3 * R), P(x1, y), P(0, y + 0.3 * R)}) : polygon({P(0, y), P(x1, y - 0.2 * R), P(x1, y + 0.4 * R)});
    }
    case 4: {  // a slot with arcs whose centres lie off the axis
      const double q = R * r.u(0.05, 0.3), h = R * r.u(0.1, 0.5);
      return wire_of({arc(R, y + h, q, 0, M_PI), seg(P(R - q, y + h), P(R - q, y - h)), arc(R, y - h, q, M_PI, 2 * M_PI), seg(P(R + q, y - h), P(R + q, y + h))});
    }
    case 5: {
      const gp_Circ c(gp_Ax2(P(R * r.u(0.8, 1.2), y), r.chance(0.5) ? gp::DZ() : gp::DZ().Reversed(), gp_Dir(std::cos(1.1), std::sin(1.1), 0)), R * r.u(0.05, 0.6));
      return wire_of({BRepBuilderAPI_MakeEdge(c).Edge()});
    }
    default: {  // a dome that ends on the axis
      const double q = R * r.nice(1, 1.5);
      return wire_of({arc(0, y, q, 0, M_PI / 2), seg(P(0, y + q), P(0, y)), seg(P(0, y), P(q, y))});
    }
  }
}

struct Turn {
  TopoDS_Wire spine;
  TopoDS_Shape section;
  bool closed;
};

static Turn turned(Pick& r) {
  const double R = size_of(r) * r.nice(0.5, 2);
  Turn t;
  t.closed = r.chance(0.3);
  // The path turns about the y axis of the outline. At its start it runs upright to the plane of the outline.
  const gp_Ax2 ax(gp::Origin(), r.chance(0.5) ? gp::DY() : gp::DY().Reversed(), gp::DX());
  const gp_Circ c(ax, R);
  const double all = t.closed ? 2 * M_PI : r.u(0.1, 6.1);
  const int n = r.chance(0.5) ? 1 : 1 + r.below(4);
  BRepBuilderAPI_MakeWire m;
  if (t.closed && n == 1) m.Add(BRepBuilderAPI_MakeEdge(c).Edge());
  else for (int i = 0; i < n; ++i) m.Add(BRepBuilderAPI_MakeEdge(c, all * i / n, all * (i + 1) / n).Edge());
  t.spine = m.Wire();
  t.section = meridian(r, R);
  if (r.chance(0.25)) {
    const gp_Trsf q = displaced(gp_Pnt(R * r.u(-3, 3), R * r.u(-3, 3), 0), any_dir(r), any_dir(r));
    const bool by_place = r.chance(0.5);
    t.spine = by_place ? TopoDS::Wire(t.spine.Moved(TopLoc_Location(q))) : TopoDS::Wire(moved(t.spine, q));
    t.section = by_place ? t.section.Moved(TopLoc_Location(q)) : moved(t.section, q);
  }
  if (r.chance(0.2)) t.section.Reverse();
  return t;
}

static void turned_pipeshell(const string& name, Pick& r) {
  shells::Pipe c;
  if (r.chance(0.8)) {
    const Turn t = turned(r);
    c.spine = t.spine;
    c.sections = {{t.section}};
    c.name = name + (t.closed ? "-whole" : "-part");
    c.mode = r.chance(0.6) ? "frenet" : r.of({"none", "corrected", "discrete"});
  } else {  // straight, and a circle that grows
    const double L = size_of(r);
    c.spine = r.chance(0.7) ? wire_of({seg(gp::Origin(), gp_Pnt(0, 0, L))}) : polygon({gp::Origin(), {0, 0, L}, {0, 0, 3 * L}}, false);
    const gp_Circ k(gp_Ax2(r.chance(0.5) ? gp::Origin() : gp_Pnt(L * r.u(-1, 1), 0, 0), r.chance(0.5) ? gp::DZ() : gp::DZ().Reversed(), gp_Dir(1, r.u(-1, 1), 0)), L * r.u(0.1, 1));
    if (r.chance(0.6)) c.sections = {{wire_of({BRepBuilderAPI_MakeEdge(k).Edge()})}};
    else { const double a = r.u(0, 3), b = a + r.u(0.3, 3); c.sections = {{wire_of({BRepBuilderAPI_MakeEdge(k, a, b).Edge()})}}; }
    if (r.chance(0.7)) c.law = {0, 0, 1, r.chance(0.2) ? 1.0 : r.u(0.1, 2), r.u(0.1, 2)};
    c.name = name + "-straight";
  }
  c.transition = r.chance(0.5) ? -1 : r.below(3);
  c.generated = r.chance(0.3);
  shells::run(c);
}

static void turned_pipe(const string& name, Pick& r) {
  const Turn t = turned(r);
  const TopoDS_Shape s = r.chance(0.6) ? (TopoDS_Shape)BRepBuilderAPI_MakeFace(TopoDS::Wire(t.section), true).Face() : t.section;
  pipes::run(name + (t.closed ? "-whole" : "-part"), t.spine, s, r.chance(0.5) ? -1 : r.of({(int)GeomFill_IsCorrectedFrenet, (int)GeomFill_IsFrenet}), false, r.chance(0.3));
}

// Circles and pieces of circles about one axis, lines beside them, points on the axis.
static void turned_loft(const string& name, Pick& r) {
  lofts::Loft c;
  const double L = size_of(r) / 5;
  const int what = r.below(4), n = 2 + r.below(3);
  const double a = r.u(0, 6), b = a + r.u(0.2, 5.5);
  auto one = [&](double k, double z) -> TopoDS_Wire {
    const bool back = r.chance(0.3);
    const double x = r.chance(0.85) ? 0 : L * r.u(-0.3, 0.3);
    const double off = r.chance(0.85) ? 0 : 0.4;
    const gp_Circ q(gp_Ax2(gp_Pnt(x, 0, z), back ? gp::DZ().Reversed() : gp::DZ(), gp_Dir(std::cos(off), std::sin(off), 0)), k);
    auto on = [&](double t, double f) { return gp_Pnt(x + f * k * std::cos(t), f * k * std::sin(t), z); };
    auto arc = [&](double f) {
      gp_Circ w = q;
      w.SetRadius(k * f);
      return back ? BRepBuilderAPI_MakeEdge(w, on(b, f), on(a, f)).Edge() : BRepBuilderAPI_MakeEdge(w, on(a, f), on(b, f)).Edge();
    };
    if (what == 0) return wire_of({BRepBuilderAPI_MakeEdge(q).Edge()});
    if (what == 1) return wire_of({arc(1), seg(on(b, 1), gp_Pnt(x, 0, z)), seg(gp_Pnt(x, 0, z), on(a, 1))});  // a sector
    if (what == 2) return wire_of({arc(1), seg(on(b, 1), on(b, 0.5)), arc(0.5), seg(on(a, 0.5), on(a, 1))});
    return wire_of({arc(1)});
  };
  double z = 0;
  const double k = L * r.nice(0.5, 3);
  for (int i = 0; i < n; ++i) {
    TopoDS_Shape w = one(r.chance(0.3) ? k : L * r.nice(0.5, 3), z);
    if (r.chance(0.2)) w.Reverse();
    c.sections.push_back(w);
    z += L * (r.chance(0.1) ? 0 : r.nice(0.25, 4)) * (r.chance(0.95) ? 1 : -1);
  }
  if (r.chance(0.3)) c.sections.insert(c.sections.begin(), lofts::apex(r.chance(0.8) ? 0 : 0.2 * L, 0, r.chance(0.9) ? -L : 0));
  if (r.chance(0.3)) c.sections.push_back(lofts::apex(r.chance(0.8) ? 0 : 0.2 * L, 0, z));
  if (r.chance(0.2)) {
    const gp_Trsf t = displaced(gp_Pnt(L * r.u(-3, 3), 0, 0), any_dir(r), any_dir(r));
    const bool by_place = r.chance(0.5);
    for (TopoDS_Shape& s : c.sections) s = by_place ? s.Moved(TopLoc_Location(t)) : moved(s, t);
  }
  c.name = name + "-" + std::to_string(what) + "-" + std::to_string(c.sections.size());
  c.ruled = r.chance(0.75);
  c.solid = r.chance(0.7);
  if (r.chance(0.4)) c.check = r.below(2);
  c.mutable_input = r.chance(0.7);
  c.history = r.chance(0.3);
  lofts::run(c);
}

static void to_a_point(shells::Pipe& c) {
  c.sections.resize(1);
  uint64_t seed = 0;
  for (char q : c.name) seed = seed * 131 + q;
  Pick r(seed);
  const double k = r.u(0.4, 1.6);
  switch (r.below(6)) {
    case 0: c.law = {0, 0, 1, 1, 0}; break;
    case 1: c.law = {0, 0, 0, 1, 1}; break;
    case 2: c.law = {0, 0, k, 1, 0}; break;
    case 3: c.law = {1, 0, 1, 1, 0}; break;
    case 4: c.law = {2, 0, 0, 0, 0.4, k, 1, 0}; break;
    default: c.law = {0, 0, 1, 1, -k};
  }
}

int main(int argc, char** argv) {
  string what = argc > 1 ? argv[1] : "";
  if (what == "pointed-pipeshell") {
    shells::change = to_a_point;
    argv[1] += 8;
    return every(argc, argv, turned_pipeshell);
  }
  if (what.rfind("turned-", 0) == 0) {
    what = what.substr(7);
    argv[1] += 7;
    return every(argc, argv, what == "pipeshell" ? turned_pipeshell : what == "loft" ? turned_loft : turned_pipe);
  }
  return every(argc, argv, what == "pipeshell" ? part_pipeshell : what == "loft" ? part_loft : what == "pipe" ? part_pipe : what == "draft" ? part_draft : what == "evolved" ? part_evolved : what == "support" ? part_support : what == "corner" ? part_corner : ruled);
}
