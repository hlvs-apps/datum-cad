// Golden data for the package "checks" (occt-bop/tests/checks_designs.rs): validity, boxes and the self check on
// bodies like those datum makes, whole and broken: plates with bores, bosses and ribs that touch and fall together,
// rounded and hollow housings, text, threads, turned parts, gears, sheets with several holes; put into a location,
// mirrored, scaled from 1e-3 to 1e3, moved far away, squeezed. The faults of check_mutants.cpp and others of its own.
//
// Usage: checks_designs <family> <first> <count> <faults per body> [boxes] [self] [modes] [exact], and the same again
// after a comma of its own.
// Case: {"base": .brep text}, then per variant {"name", "from", "to", "text", answers (check_common.hxx)} or "crash"
//       or "random"; with `boxes` "boxes": [[what, numbers]] and with `self` "self", "errors", with `modes` "modes".
#include "bnd_common.hxx"
#define main mutants_main
#include "check_mutants.cpp"
#undef main
#include <BOPAlgo_ArgumentAnalyzer.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_GTransform.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepOffsetAPI_MakePipeShell.hxx>
#include <BRepOffsetAPI_MakeThickSolid.hxx>
#include <BRepPrimAPI_MakeHalfSpace.hxx>
#include <BRepPrimAPI_MakeWedge.hxx>
#include <BRepTools_ReShape.hxx>
#include <Bnd_OBB.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_Circle.hxx>
#include <TopoDS_CompSolid.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_OffsetSurface.hxx>
#include <Geom_SurfaceOfLinearExtrusion.hxx>
#include <Geom_SurfaceOfRevolution.hxx>
#include <Geom_ToroidalSurface.hxx>

static const double PI = M_PI;
static gp_Pnt P(double x, double y, double z = 0) { return gp_Pnt(x, y, z); }
static TopoDS_Shape box_at(double x, double y, double z, double a, double b, double c) { return BRepPrimAPI_MakeBox(P(x, y, z), a, b, c).Shape(); }
static TopoDS_Shape rod(double x, double y, double z, double r, double h) { return BRepPrimAPI_MakeCylinder(gp_Ax2(P(x, y, z), gp_Dir(0, 0, 1)), r, h).Shape(); }
static TopoDS_Shape rod(const gp_Ax2 &a, double r, double h) { return BRepPrimAPI_MakeCylinder(a, r, h).Shape(); }
static TopoDS_Shape cut(const TopoDS_Shape &a, const TopoDS_Shape &b) { return BRepAlgoAPI_Cut(a, b).Shape(); }
static TopoDS_Shape fuse(const TopoDS_Shape &a, const TopoDS_Shape &b) { return BRepAlgoAPI_Fuse(a, b).Shape(); }
static TopoDS_Shape common(const TopoDS_Shape &a, const TopoDS_Shape &b) { return BRepAlgoAPI_Common(a, b).Shape(); }
static int upto(Rng &r, int n) { return (int)(r.next() % (uint64_t)n); }
// A number on a grid, so that sizes meet.
static double snap(Rng &r, double a, double b, double step) { return a + step * upto(r, (int)std::lround((b - a) / step) + 1); }
static TopoDS_Edge line(const gp_Pnt &a, const gp_Pnt &b) { return BRepBuilderAPI_MakeEdge(a, b).Edge(); }
static TopoDS_Edge arc(const gp_Pnt &c, double r, double a, double b) { return BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(c, gp_Dir(0, 0, 1)), r), a, b).Edge(); }
static TopoDS_Wire rounded(double a, double b, double r) {
  BRepBuilderAPI_MakeWire w;
  w.Add(line(P(r, 0), P(a - r, 0))); w.Add(arc(P(a - r, r), r, -PI / 2, 0));
  w.Add(line(P(a, r), P(a, b - r))); w.Add(arc(P(a - r, b - r), r, 0, PI / 2));
  w.Add(line(P(a - r, b), P(r, b))); w.Add(arc(P(r, b - r), r, PI / 2, PI));
  w.Add(line(P(0, b - r), P(0, r))); w.Add(arc(P(r, r), r, PI, 1.5 * PI));
  return w.Wire();
}
static TopoDS_Shape prism(const TopoDS_Shape &f, double h) { return BRepPrimAPI_MakePrism(f, gp_Vec(0, 0, h)).Shape(); }
static TopoDS_Shape fillet_some(Rng &r, const TopoDS_Shape &s, double q, int n) {
  Map m; TopExp::MapShapes(s, TopAbs_EDGE, m);
  for (int k = 0; k < 6; ++k) {
    try {
      BRepFilletAPI_MakeFillet f(s);
      for (int i = 0; i < n; ++i) { TopoDS_Edge e = TopoDS::Edge(m(1 + upto(r, m.Extent()))); if (!BRep_Tool::Degenerated(e)) f.Add(q, e); }
      f.Build(); if (f.IsDone()) return f.Shape();
    } catch (Standard_Failure &) {}
  }
  return s;
}

static TopoDS_Shape plate(Rng &r) {
  double a = snap(r, 10, 40, 2), b = snap(r, 10, 30, 2), h = snap(r, 1, 6, 1);
  TopoDS_Shape s = r.next() % 2 ? box_at(0, 0, 0, a, b, h) : prism(flat_face(rounded(a, b, snap(r, 1, 4, 1))), h);
  for (int i = 0, n = 1 + upto(r, 6); i < n; ++i) {
    double x = snap(r, 0, a, 1), y = snap(r, 0, b, 1), q = snap(r, 0.5, 4, 0.5);
    switch (upto(r, 7)) {
      case 0: case 1: s = cut(s, rod(x, y, -1, q, h + 2)); break;
      case 2: s = fuse(s, rod(x, y, 0, q, h + snap(r, 0, 4, 1))); break;
      case 3: s = cut(cut(s, rod(x, y, -1, q, h + 2)), rod(x, y, h / 2, q + 1, h)); break;
      case 4: s = fuse(s, box_at(x, 0, 0, 1 + q / 2, b, h + snap(r, 0, 3, 1))); break;
      case 5: s = cut(s, box_at(x, y, h - 1, 2 * q, 3 * q, 5)); break;
      default: s = cut(s, BRepPrimAPI_MakeCone(gp_Ax2(P(x, y, 0), gp_Dir(0, 0, 1)), q, q + h, h).Shape()); break;
    }
  }
  return s;
}
static TopoDS_Shape housing(Rng &r) {
  double a = snap(r, 20, 40, 5), b = snap(r, 15, 30, 5), h = snap(r, 8, 20, 4), q = snap(r, 2, 5, 1), t = snap(r, 1, 2, 0.5);
  TopoDS_Shape s = prism(flat_face(rounded(a, b, q)), h);
  if (r.next() % 2) {
    BRepFilletAPI_MakeFillet f(s);
    for (TopExp_Explorer e(s, TopAbs_EDGE); e.More(); e.Next()) { TopoDS_Vertex v = TopExp::FirstVertex(TopoDS::Edge(e.Current())), w = TopExp::LastVertex(TopoDS::Edge(e.Current())); if (BRep_Tool::Pnt(v).Z() < 1e-9 && BRep_Tool::Pnt(w).Z() < 1e-9) { f.Add(q * 0.6, TopoDS::Edge(e.Current())); break; } }
    f.Build(); if (f.IsDone()) s = f.Shape();
  }
  NCollection_List<TopoDS_Shape> open;
  for (TopExp_Explorer e(s, TopAbs_FACE); e.More(); e.Next()) { Bnd_Box x; BRepBndLib::Add(e.Current(), x); double z0, z1, d; x.Get(d, d, z0, d, d, z1); if (z0 > h - 0.01) open.Append(e.Current()); }
  try { BRepOffsetAPI_MakeThickSolid m; m.MakeThickSolidByJoin(s, open, -t, 1e-3); if (m.IsDone() && !m.Shape().IsNull()) s = m.Shape(); } catch (Standard_Failure &) {}
  for (int i = 0, n = upto(r, 4); i < n; ++i) s = cut(s, rod(gp_Ax2(P(-1, snap(r, q + 1, b - q - 1, 1), snap(r, 3, h - 2, 1)), gp_Dir(1, 0, 0)), snap(r, 0.5, 2, 0.5), 5));
  if (r.next() % 2) s = fuse(s, cut(rod(q + 3, q + 3, t / 2, 2.5, h - 2), rod(q + 3, q + 3, t, 1, h)));
  return s;
}
// Letters: outlines of Bezier curves and lines, as fonts have them.
static TopoDS_Edge bez(std::initializer_list<gp_Pnt> p) { NCollection_Array1<gp_Pnt> a(1, (int)p.size()); int i = 1; for (auto &q : p) a(i++) = q; return BRepBuilderAPI_MakeEdge(new Geom_BezierCurve(a)).Edge(); }
static TopoDS_Wire oval(double x, double y, double a, double b, double k, bool back) {
  BRepBuilderAPI_MakeWire w; double kx = a * k, ky = b * k;
  std::vector<gp_Pnt> p = {P(x + a, y), P(x + a, y + ky), P(x + kx, y + b), P(x, y + b), P(x - kx, y + b), P(x - a, y + ky), P(x - a, y), P(x - a, y - ky), P(x - kx, y - b), P(x, y - b), P(x + kx, y - b), P(x + a, y - ky), P(x + a, y)};
  for (int i = 0; i < 4; ++i) { TopoDS_Edge e = bez({p[3 * i], p[3 * i + 1], p[3 * i + 2], p[3 * i + 3]}); w.Add(e); }
  return back ? TopoDS::Wire(w.Wire().Reversed()) : w.Wire();
}
static TopoDS_Face letter(Rng &r, double x) {
  double k = r.uniform(0.4, 0.75), a = r.uniform(1.6, 2.6), b = r.uniform(2.6, 3.6), t = r.uniform(0.3, 1.1);
  switch (upto(r, 4)) {
    case 0: { BRepBuilderAPI_MakeFace f(new Geom_Plane(P(0, 0), gp_Dir(0, 0, 1)), oval(x, 0, a, b, k, false)); f.Add(oval(x, 0, a - t, b - t, k, true)); return f.Face(); }
    case 1: { BRepBuilderAPI_MakeFace f(new Geom_Plane(P(0, 0), gp_Dir(0, 0, 1)), oval(x, 0, a, b, k, false)); f.Add(oval(x, b / 2, a - 0.8, b / 2 - 0.5, k, true)); f.Add(oval(x, -b / 2, a - 0.8, b / 2 - 0.5, k, true)); return f.Face(); }
    case 2: { BRepBuilderAPI_MakeWire w; // D
      w.Add(line(P(x - 1, 3), P(x - 1, -3))); w.Add(bez({P(x - 1, -3), P(x + a, -3), P(x + a, 0)})); w.Add(bez({P(x + a, 0), P(x + a, 3), P(x - 1, 3)}));
      BRepBuilderAPI_MakeWire h; h.Add(line(P(x - 1 + t, -3 + t), P(x - 1 + t, 3 - t))); h.Add(bez({P(x - 1 + t, 3 - t), P(x + a - t, 3 - t), P(x + a - t, 0)})); h.Add(bez({P(x + a - t, 0), P(x + a - t, -3 + t), P(x - 1 + t, -3 + t)}));
      BRepBuilderAPI_MakeFace f(new Geom_Plane(P(0, 0), gp_Dir(0, 0, 1)), w.Wire()); f.Add(h.Wire()); return f.Face(); }
    default: { BRepBuilderAPI_MakeWire w; // C
      w.Add(bez({P(x + a, 2), P(x + a, 3.4), P(x, 3.4)})); w.Add(bez({P(x, 3.4), P(x - a, 3.4), P(x - a, 0)})); w.Add(bez({P(x - a, 0), P(x - a, -3.4), P(x, -3.4)})); w.Add(bez({P(x, -3.4), P(x + a, -3.4), P(x + a, -2)}));
      w.Add(line(P(x + a, -2), P(x + a - t, -2))); w.Add(bez({P(x + a - t, -2), P(x + a - t, -3.4 + t), P(x, -3.4 + t)})); w.Add(bez({P(x, -3.4 + t), P(x - a + t, -3.4 + t), P(x - a + t, 0)})); w.Add(bez({P(x - a + t, 0), P(x - a + t, 3.4 - t), P(x, 3.4 - t)})); w.Add(bez({P(x, 3.4 - t), P(x + a - t, 3.4 - t), P(x + a - t, 2)})); w.Add(line(P(x + a - t, 2), P(x + a, 2)));
      return flat_face(w.Wire()); }
  }
}
static TopoDS_Shape text(Rng &r) {
  int n = 1 + upto(r, 3), how = upto(r, 4); TopoDS_Shape s = how >= 2 ? box_at(-4, -5, -2, 6.0 * n + 2, 10, 2) : TopoDS_Shape();
  TopoDS_Compound c; B.MakeCompound(c);
  for (int i = 0; i < n; ++i) {
    TopoDS_Shape l = letter(r, 6.0 * i);
    if (how == 0) B.Add(c, l); else if (how == 1) B.Add(c, prism(l, 1.5)); else if (how == 2) s = fuse(s, prism(l, 1)); else s = cut(s, prism(moved(l, 0, 0, -1), 5));
  }
  return how < 2 ? TopoDS_Shape(c) : s;
}
static TopoDS_Shape thread(Rng &r) {
  double q = r.uniform(3, 6), p = r.uniform(0.8, 2), turns = r.uniform(1.2, 2.6), d = p * r.uniform(0.3, 0.6);
  occ::handle<Geom_CylindricalSurface> c = new Geom_CylindricalSurface(gp_Ax3(), q);
  double len = turns * std::hypot(2 * PI, p);
  TopoDS_Edge e = BRepBuilderAPI_MakeEdge(new Geom2d_Line(gp_Pnt2d(0, 0), gp_Dir2d(2 * PI, p)), c, 0, len).Edge(); BRepLib::BuildCurve3d(e);
  BRepOffsetAPI_MakePipeShell m(BRepBuilderAPI_MakeWire(e).Wire());
  m.SetMode(gp_Dir(0, 0, 1));
  BRepBuilderAPI_MakePolygon w(P(q - 0.2, 0, -p * 0.4), P(q + d, 0, -p * 0.05), P(q + d, 0, p * 0.05), P(q - 0.2, 0, p * 0.4), true);
  m.Add(w.Wire()); m.Build(); if (!m.IsDone() || !m.MakeSolid()) return TopoDS_Shape();
  TopoDS_Shape s = m.Shape();
  if (r.next() % 2) s = fuse(rod(0, 0, -1, q, turns * p + 2), s);
  return s;
}
static TopoDS_Shape turned(Rng &r) {
  std::vector<gp_Pnt> p; double z = 0; bool axis = r.next() % 2; int n = 2 + upto(r, 4);
  p.push_back(P(axis ? 0 : snap(r, 1, 3, 1), 0, 0));
  double x0 = p[0].X();
  for (int i = 0; i < n; ++i) { double x = x0 + snap(r, 1, 6, 1), h = snap(r, 1, 4, 1); p.push_back(P(x, 0, z)); z += h; p.push_back(P(r.next() % 3 ? x : x0 + snap(r, 1, 6, 1), 0, z)); }
  p.push_back(P(x0, 0, z));
  BRepBuilderAPI_MakePolygon w; for (auto &q : p) if (!w.IsDone() || q.Distance(BRep_Tool::Pnt(w.LastVertex())) > 1e-9) w.Add(q); w.Close();
  TopoDS_Shape s = BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeFace(w.Wire(), true).Face(), gp_Ax1(P(0, 0, 0), gp_Dir(0, 0, 1)), r.next() % 3 ? 2 * PI : r.uniform(0.5, 6)).Shape();
  if (r.next() % 2) s = fillet_some(r, s, 0.3, 2);
  if (r.next() % 2) s = cut(s, BRepPrimAPI_MakeTorus(gp_Ax2(P(0, 0, z / 2), gp_Dir(0, 0, 1)), x0 + 4, 0.7).Shape());
  if (r.next() % 2) s = cut(s, rod(gp_Ax2(P(-20, 0, z / 2), gp_Dir(1, 0, 0)), 0.5, 40));
  return s;
}
static TopoDS_Shape gear(Rng &r) {
  int n = 6 + upto(r, 14); double q = r.uniform(5, 10), d = r.uniform(0.5, 1.8), twist = r.next() % 2 ? r.uniform(-0.5, 0.5) : 0;
  auto ring_at = [&](double z, double w) { BRepBuilderAPI_MakePolygon p; for (int i = 0; i < n; ++i) for (int k = 0; k < 4; ++k) { double a = w + 2 * PI * (i + 0.25 * k) / n, x = k == 1 || k == 2 ? q + d : q; p.Add(P(x * std::cos(a), x * std::sin(a), z)); } p.Close(); return p.Wire(); };
  TopoDS_Shape s = twist == 0 ? prism(flat_face(ring_at(0, 0)), 3) : loft(true, {ring_at(0, 0), ring_at(3, twist)});
  s = cut(s, rod(0, 0, -1, snap(r, 1, 4, 1), 5));
  if (r.next() % 2) s = cut(s, box_at(-0.5, 0, -1, 1, q * 0.6, 5));
  return s;
}
static TopoDS_Shape solid(Rng &r) {
  switch (upto(r, 7)) {
    case 0: return BRepPrimAPI_MakeBox(P(-3, -3, -3), snap(r, 2, 8, 1), snap(r, 2, 8, 1), snap(r, 2, 8, 1)).Shape();
    case 1: return rod(0, 0, -3, snap(r, 1, 4, 1), snap(r, 2, 8, 1));
    case 2: return BRepPrimAPI_MakeSphere(snap(r, 1, 4, 1)).Shape();
    case 3: return BRepPrimAPI_MakeCone(gp_Ax2(P(0, 0, -3), gp_Dir(0, 0, 1)), snap(r, 2, 4, 1), snap(r, 0, 1, 1), snap(r, 3, 7, 1)).Shape();
    case 4: return BRepPrimAPI_MakeTorus(snap(r, 3, 5, 1), snap(r, 1, 2, 0.5)).Shape();
    case 5: return BRepPrimAPI_MakeWedge(5, 4, 3, snap(r, 0, 4, 1)).Shape();
    default: return BRepPrimAPI_MakeSphere(snap(r, 2, 4, 1), -PI / 2, r.uniform(0, 1.2), r.uniform(1, 6)).Shape();
  }
}
static TopoDS_Shape turned_to(Rng &r, const TopoDS_Shape &s) {
  gp_Trsf t, m; t.SetRotation(gp_Ax1(P(0, 0, 0), upto(r, 2) ? gp_Dir(1, 0, 0) : gp_Dir(0, 1, 0)), PI / 2 * upto(r, 4)); m.SetTranslation(gp_Vec(snap(r, -4, 4, 1), snap(r, -4, 4, 1), snap(r, -4, 4, 1)));
  return BRepBuilderAPI_Transform(s, m * t, true).Shape();
}
static TopoDS_Shape pair(Rng &r) {
  TopoDS_Shape a = solid(r), b = turned_to(r, solid(r)); int how = upto(r, 4);
  TopoDS_Shape s = how == 0 ? cut(a, b) : how == 1 ? fuse(a, b) : how == 2 ? common(a, b) : cut(fuse(a, b), turned_to(r, solid(r)));
  return s;
}
static TopoDS_Shape bent(Rng &r) {
  auto spine = [&](int n) { std::vector<gp_Pnt> p; for (int i = 0; i < n; ++i) p.push_back(P(r.uniform(-2, 2), r.uniform(-2, 2), 5 * i)); occ::handle<NCollection_HArray1<gp_Pnt>> a = new NCollection_HArray1<gp_Pnt>(1, n); for (int i = 0; i < n; ++i) a->SetValue(i + 1, p[i]); GeomAPI_Interpolate I(a, false, 1e-7); I.Perform(); return BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(I.Curve()).Edge()).Wire(); };
  switch (upto(r, 4)) {
    case 0: { BRepOffsetAPI_MakePipeShell m(spine(4)); gp_Trsf t; t.SetTranslation(gp_Vec(P(0, 0), BRep_Tool::Pnt(TopExp::FirstVertex(TopoDS::Edge(TopExp_Explorer(m.Shape().IsNull() ? spine(4) : spine(4), TopAbs_EDGE).Current()))))); m.Add(square(1, 0), true, true); m.Build(); if (!m.IsDone() || !m.MakeSolid()) return TopoDS_Shape(); return m.Shape(); }
    case 1: { std::vector<TopoDS_Wire> w; int n = 3 + upto(r, 3); for (int i = 0; i < n; ++i) w.push_back(r.next() % 2 ? square(r.uniform(1, 5), 4 * i) : circle(r.uniform(1, 5), 4 * i)); return loft(r.next() % 2, w); }
    case 2: { std::vector<TopoDS_Wire> w; for (int i = 0; i < 4; ++i) w.push_back(outline(r, 6, 0.05, 3 * i)); return loft(false, w); }
    default: { TopoDS_Shape s = BRepPrimAPI_MakePrism(flat_face(outline(r, 6 + upto(r, 5), 0.1, 0)), gp_Vec(0, 0, 4)).Shape(); s = cut(s, rod(snap(r, -2, 2, 1), 0, -1, 1, 6)); return r.next() % 2 ? fillet_some(r, s, 0.4, 1) : s; }
  }
}
// Flat faces with many wires that lie apart, in each other, touch or cross.
static TopoDS_Shape many_wires(Rng &r) {
  BRepBuilderAPI_MakeFace f(new Geom_Plane(P(0, 0), gp_Dir(0, 0, 1)), r.next() % 2 ? rounded(20, 14, 3) : square(8, 0));
  double cx = r.next() % 2 ? 10 : 0, cy = cx > 0 ? 7 : 0;
  for (int i = 0, n = 1 + upto(r, 4); i < n; ++i) {
    double x = cx + snap(r, -8, 8, 1), y = cy + snap(r, -5, 5, 1), q = snap(r, 0.5, 3, 0.5); TopoDS_Wire w;
    switch (upto(r, 4)) {
      case 0: w = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(P(x, y), gp_Dir(0, 0, 1)), q)).Edge()).Wire(); break;
      case 1: w = BRepBuilderAPI_MakePolygon(P(x, y), P(x + q, y), P(x + q, y + q), P(x, y + q), true).Wire(); break;
      case 2: w = oval(x, y, q, 0.7 * q, 0.55, false); break;
      default: w = TopoDS::Wire(moved(outline(r, 5, 0.1, 0), x, y, 0)); break;
    }
    f.Add(upto(r, 6) ? TopoDS::Wire(w.Reversed()) : w);
  }
  return f.Face();
}
// Faces on every kind of surface with an outline of free-form pcurves and holes.
static TopoDS_Shape sheet(Rng &r) {
  occ::handle<Geom_Surface> s; double u0 = 3, v0 = 1, size = r.uniform(0.3, 1.4);
  std::vector<gp_Pnt> p; for (int i = 0; i < 5; ++i) p.push_back(P(4 + r.uniform(-1, 1), 0, 2 * i));
  occ::handle<NCollection_HArray1<gp_Pnt>> a = new NCollection_HArray1<gp_Pnt>(1, 5); for (int i = 0; i < 5; ++i) a->SetValue(i + 1, p[i]);
  GeomAPI_Interpolate I(a, false, 1e-7); I.Perform(); double cl = I.Curve()->LastParameter();
  switch (upto(r, 8)) {
    case 0: s = new Geom_CylindricalSurface(gp_Ax3(), 4); break;
    case 1: s = new Geom_ConicalSurface(gp_Ax3(), 0.4, 4); break;
    case 2: s = new Geom_SphericalSurface(gp_Ax3(), 4); v0 = 0.1; size = std::min(size, 1.2); break;
    case 3: s = new Geom_ToroidalSurface(gp_Ax3(), 6, 2); break;
    case 4: s = new Geom_SurfaceOfRevolution(I.Curve(), gp_Ax1(P(0, 0, 0), gp_Dir(0, 0, 1))); v0 = cl / 2; size = cl * r.uniform(0.1, 0.4); break;
    case 5: s = new Geom_SurfaceOfLinearExtrusion(I.Curve(), gp_Dir(0, 1, 0.3)); u0 = cl / 2; size = cl * r.uniform(0.1, 0.4); break;
    default: {
      NCollection_Array2<gp_Pnt> q(1, 6, 1, 6); for (int i = 1; i <= 6; ++i) for (int j = 1; j <= 6; ++j) q(i, j) = P(3 * i, 3 * j, r.uniform(-1, 1));
      s = GeomAPI_PointsToBSplineSurface(q).Surface(); u0 = v0 = 0.5; size = r.uniform(0.1, 0.4); if (r.next() % 2) s = new Geom_OffsetSurface(s, r.uniform(-0.5, 0.5)); }
  }
  auto loop = [&](double u, double v, double q, double wild) {
    int n = 5 + upto(r, 4); occ::handle<NCollection_HArray1<gp_Pnt2d>> z = new NCollection_HArray1<gp_Pnt2d>(1, n);
    for (int i = 0; i < n; ++i) { double w = 2 * PI * i / n, x = q * (1 + wild * r.uniform(-1, 0)); z->SetValue(i + 1, gp_Pnt2d(u + x * std::cos(w), v + x * std::sin(w))); }
    Geom2dAPI_Interpolate J(z, true, 1e-9); J.Perform(); TopoDS_Edge e = BRepBuilderAPI_MakeEdge(J.Curve(), s).Edge(); BRepLib::BuildCurves3d(e); return BRepBuilderAPI_MakeWire(e).Wire(); };
  BRepBuilderAPI_MakeFace f(s, loop(u0, v0, size, 0.2), true);
  for (int i = 0, n = upto(r, 3); i < n; ++i) f.Add(TopoDS::Wire(loop(u0 + size * r.uniform(-0.6, 0.6), v0 + size * r.uniform(-0.6, 0.6), size * r.uniform(0.05, 0.3), 0.1).Reversed()));
  return f.Face();
}

// Odd things that a program can hand over: nothing in it, no end to it, no geometry, whole surfaces, cones on their
// points, tubes of periodic splines.
static TopoDS_Shape odd(Rng &r) {
  auto whole = [](const occ::handle<Geom_Surface> &s) { return BRepBuilderAPI_MakeFace(s, 1e-7).Shape(); };
  gp_Ax3 a(P(r.uniform(-3, 3), r.uniform(-3, 3), r.uniform(-3, 3)), gp_Dir(r.uniform(-1, 1), r.uniform(-1, 1), r.uniform(0.1, 1)));
  TopoDS_Compound c; B.MakeCompound(c);
  static int next = 0;
  switch (next++ % 32) {
    case 0: return c;
    case 1: { TopoDS_Solid s; B.MakeSolid(s); return s; }
    case 2: { TopoDS_Solid s; B.MakeSolid(s); TopoDS_Shell h; B.MakeShell(h); B.Add(s, h); return s; }
    case 3: { TopoDS_Shell h; B.MakeShell(h); return h; }
    case 4: { TopoDS_Wire w; B.MakeWire(w); return w; }
    case 5: { TopoDS_Face f; B.MakeFace(f); return f; }
    case 6: { TopoDS_Edge e; B.MakeEdge(e); return e; }
    case 7: { TopoDS_Face f; B.MakeFace(f, new Geom_Plane(a), 1e-7); return f; }
    case 8: return BRepPrimAPI_MakeHalfSpace(BRepBuilderAPI_MakeFace(gp_Pln(a)).Face(), P(9, 9, 99)).Solid();
    case 9: return BRepBuilderAPI_MakeEdge(gp_Lin(a.Axis())).Shape();
    case 10: { occ::handle<Geom_Curve> l = new Geom_Line(a.Axis()); return BRepBuilderAPI_MakeEdge(l, 0, 2e100).Shape(); }
    case 11: return whole(new Geom_CylindricalSurface(a, 2));
    case 12: return whole(new Geom_ConicalSurface(a, 0.5, 2));
    case 13: return whole(new Geom_SphericalSurface(a, 2));
    case 14: return whole(new Geom_ToroidalSurface(a, 3, 2));
    case 15: { TopoDS_Face f; B.MakeFace(f, new Geom_SphericalSurface(a, 2), 1e-7); B.NaturalRestriction(f, true); TopoDS_Shell h; B.MakeShell(h); B.Add(h, f); h.Closed(true); TopoDS_Solid s; B.MakeSolid(s); B.Add(s, h); return s; }
    case 16: { TopoDS_Face f; B.MakeFace(f, new Geom_ToroidalSurface(a, 5, 2), 1e-7); TopoDS_Shell h; B.MakeShell(h); B.Add(h, f); h.Closed(true); TopoDS_Solid s; B.MakeSolid(s); B.Add(s, h); return s; }
    case 17: return BRepPrimAPI_MakeTorus(2, 3).Shape();
    case 18: return BRepPrimAPI_MakeTorus(3, 3).Shape();
    case 19: return BRepPrimAPI_MakeCone(3, 0, 1e-6).Shape();
    case 20: return BRepPrimAPI_MakeBox(1e-5, 1e-5, 1e-5).Shape();
    case 21: return BRepPrimAPI_MakeBox(3e-7, 5, 5).Shape();
    case 22: return BRepPrimAPI_MakeBox(1e7, 1e7, 1e-2).Shape();
    case 23: return BRepPrimAPI_MakeCylinder(1e6, 1e-3).Shape();
    case 24: return BRepBuilderAPI_MakeVertex(P(1e99, 0, 0)).Shape();
    case 25: { TopoDS_Shape s = BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(gp_Pln(a)).Shape(), gp_Dir(a.Direction())).Shape(); return s; }
    case 26: return BRepPrimAPI_MakePrism(square(2, 0), gp_Dir(0, 0, 1), true).Shape();
    case 27: { TopoDS_Shape s = rod(0, 0, 0, 2, 5); B.Add(c, s); B.Add(c, s.Reversed()); B.Add(c, s.Oriented(TopAbs_INTERNAL)); return c; }
    case 28: { TopoDS_Compound d; B.MakeCompound(d); B.Add(c, d); B.Add(c, d); return c; }
    case 29: { TopoDS_Shape s = rod(0, 0, 0, 2, 5); for (TopExp_Explorer e(s, TopAbs_FACE); e.More(); e.Next()) B.Add(c, e.Current()); return c; }
    case 30: { TopoDS_CompSolid s; B.MakeCompSolid(s); B.Add(s, box_at(0, 0, 0, 1, 1, 1)); B.Add(s, box_at(1, 0, 0, 1, 1, 1)); return s; }
    default: return BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeEdge(P(0, 0, 0), P(3, 0, 4)).Shape(), gp_Ax1(P(0, 0, 0), gp_Dir(0, 0, 1))).Shape();
  }
}
// Cones cut along their axes (hyperbolas) or along a line (parabolas), as a file gives them: no curves on the planes, and
// the planes with directions of few digits.
static TopoDS_Shape conic(Rng &r) {
  TopoDS_Shape s = BRepPrimAPI_MakeCone(4, 1, 6).Shape();
  double w = r.next() % 3 ? 0 : std::atan(0.5), d = pick(r, {0, 1e-9, 1e-8, 1e-7, 1e-6, 5e-6, 2e-5});
  gp_Ax2 at(P(r.uniform(0.3, 1.5), 0, 0), gp_Dir(std::cos(w), 0, std::sin(w)));
  s = cut(s, BRepPrimAPI_MakeHalfSpace(BRepBuilderAPI_MakeFace(gp_Pln(at.Location(), at.Direction())).Face(), P(99, 0, 0)).Solid());
  s = check::brep_read(check::brep_text(s));
  for (TopExp_Explorer f(s, TopAbs_FACE); f.More(); f.Next()) {
    TopLoc_Location l; occ::handle<BRep_TFace> t = occ::down_cast<BRep_TFace>(f.Current().TShape()); occ::handle<Geom_Plane> p = occ::down_cast<Geom_Plane>(t->Surface()); if (p.IsNull()) continue;
    for (TopExp_Explorer e(f.Current(), TopAbs_EDGE); e.More(); e.Next()) B.UpdateEdge(TopoDS::Edge(e.Current()), occ::handle<Geom2d_Curve>(), TopoDS::Face(f.Current()), 0);
    gp_Ax3 q = p->Position(); if (std::abs(q.Direction().Z()) > 0.99) continue;
    gp_Trsf m; m.SetRotation(gp_Ax1(P(1, 0, 2), gp_Dir(r.uniform(-1, 1), r.uniform(-1, 1), r.uniform(-1, 1))), d); t->Surface(new Geom_Plane(q.Transformed(m)));
  }
  for (TopExp_Explorer e(s, TopAbs_EDGE); e.More(); e.Next()) te(e.Current())->Tolerance(1e-3);
  for (TopExp_Explorer v(s, TopAbs_VERTEX); v.More(); v.Next()) occ::down_cast<BRep_TVertex>(v.Current().TShape())->Tolerance(1.1e-3);
  return s;
}
// Bars along splines and helices that come near themselves, touch or run through themselves.
static TopoDS_Shape swept(Rng &r) {
  int how = upto(r, 5); double q = r.uniform(0.5, 1.6);
  auto along = [&](const TopoDS_Wire &spine, const gp_Pnt &at, const gp_Dir &d, bool frenet) {
    BRepOffsetAPI_MakePipeShell m(spine); m.SetMode(frenet); gp_Trsf t; t.SetTransformation(gp_Ax3(at, d), gp_Ax3());
    m.Add(BRepBuilderAPI_Transform(r.next() % 2 ? square(q, 0) : circle(q, 0), t, true).Shape()); m.Build(); if (!m.IsDone() || !m.MakeSolid()) return TopoDS_Shape(); return m.Shape(); };
  if (how < 3) {  // round and back
    int n = 5 + upto(r, 3); occ::handle<NCollection_HArray1<gp_Pnt>> a = new NCollection_HArray1<gp_Pnt>(1, n); double w = r.uniform(0.8, 1.5), rise = pick(r, {0, 0.3, 1, 3});
    for (int i = 0; i < n; ++i) a->SetValue(i + 1, P(6 * std::cos(w * i), 6 * std::sin(w * i), rise * i));
    GeomAPI_Interpolate I(a, false, 1e-7); I.Perform(); gp_Pnt p; gp_Vec v; I.Curve()->D1(I.Curve()->FirstParameter(), p, v);
    return along(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(I.Curve()).Edge()).Wire(), p, gp_Dir(v), false);
  }
  if (how == 3) {  // a spring whose turns lie apart or in each other
    double R = r.uniform(3, 6), p = r.uniform(0.7, 4); occ::handle<Geom_CylindricalSurface> c = new Geom_CylindricalSurface(gp_Ax3(), R);
    TopoDS_Edge e = BRepBuilderAPI_MakeEdge(new Geom2d_Line(gp_Pnt2d(0, 0), gp_Dir2d(2 * PI, p)), c, 0, r.uniform(1.2, 2.5) * std::hypot(2 * PI, p)).Edge(); BRepLib::BuildCurve3d(e);
    return along(BRepBuilderAPI_MakeWire(e).Wire(), P(R, 0, 0), gp_Dir(0, R, p / (2 * PI)), true);
  }
  std::vector<TopoDS_Wire> w;  // sections that turn or change their places
  for (int i = 0; i < 4; ++i) { gp_Trsf t, m; t.SetRotation(gp_Ax1(P(0, 0, 0), gp_Dir(0, 1, 0)), r.uniform(-0.6, 0.9)); m.SetTranslation(gp_Vec(r.uniform(-2, 2), 0, 3 * i + r.uniform(-2, 2))); w.push_back(TopoDS::Wire(BRepBuilderAPI_Transform(square(r.uniform(1, 3), 0), m * t, true).Shape())); }
  return loft(r.next() % 3 == 0, w);
}
// Faces whose outline goes on beyond the bounds of its spline surface, as files have them.
static TopoDS_Shape beyond(Rng &r) {
  int m = 4 + upto(r, 4), n = 4 + upto(r, 4), closed = upto(r, 2); NCollection_Array2<gp_Pnt> q(1, m, 1, n);
  for (int i = 1; i <= m; ++i) for (int j = 1; j <= n; ++j) { double w = 4.0 * i / m; q(i, j) = closed ? P((5 + r.uniform(-1, 1)) * std::cos(w), 5 * std::sin(w), 3 * j) : P(3 * i, 3 * j, r.uniform(-1, 1)); }
  occ::handle<Geom_Surface> s = GeomAPI_PointsToBSplineSurface(q).Surface(); if (r.next() % 3 == 0) s = new Geom_OffsetSurface(s, r.uniform(-0.5, 0.5));
  double a = -r.uniform(0, 0.4) * (r.next() % 2), b = 1 + r.uniform(0, 0.6), c = r.uniform(0, 0.3), d = r.uniform(0.6, 1);
  auto side = [&](double u1, double v1, double u2, double v2) { TopoDS_Edge e = BRepBuilderAPI_MakeEdge(new Geom2d_Line(gp_Pnt2d(u1, v1), gp_Dir2d(u2 - u1, v2 - v1)), s, 0, std::hypot(u2 - u1, v2 - v1)).Edge(); BRepLib::BuildCurves3d(e); return e; };
  BRepBuilderAPI_MakeWire w; w.Add(side(a, c, b, c)); w.Add(side(b, c, b, d)); w.Add(side(b, d, a, d)); w.Add(side(a, d, a, c));
  TopoDS_Face f; B.MakeFace(f, s, 1e-7); B.Add(f, w.Wire()); return f;
}
static TopoDS_Shape small_pair(Rng &r) { TopoDS_Compound c; B.MakeCompound(c); B.Add(c, solid(r)); B.Add(c, turned_to(r, solid(r))); return c; }

// ------------------------------------------------------------------------------------------------- where it stands
static TopoDS_Shape placed(Rng &r, const TopoDS_Shape &s, std::string &how) {
  gp_Trsf t, m; t.SetRotation(gp_Ax1(P(0, 0, 0), gp_Dir(r.uniform(-1, 1), r.uniform(-1, 1), r.uniform(0.1, 1))), r.uniform(0, 6)); m.SetTranslation(gp_Vec(r.uniform(-30, 30), r.uniform(-30, 30), r.uniform(-30, 30)));
  switch (upto(r, 9)) {
    case 0: how = "in a location"; return s.Moved(TopLoc_Location(m * t));
    case 1: how = "turned"; return BRepBuilderAPI_Transform(s, m * t, true).Shape();
    case 2: { how = "mirrored"; gp_Trsf x; x.SetMirror(gp_Ax2(P(1, 2, 3), gp_Dir(r.uniform(-1, 1), 1, r.uniform(0, 1)))); return BRepBuilderAPI_Transform(s, x, true).Shape(); }
    case 3: { double k = pick(r, {1e-3, 1e-2, 0.1, 10, 100, 1000}); how = "scaled by " + oracle::num(k); gp_Trsf x; x.SetScale(P(0, 0, 0), k); return BRepBuilderAPI_Transform(s, x, true).Shape(); }
    case 4: { double k = pick(r, {1e3, 1e4, 1e5}); how = "far away " + oracle::num(k); gp_Trsf x; x.SetTranslation(gp_Vec(k, -k / 3, k / 7)); return BRepBuilderAPI_Transform(s, x * t, true).Shape(); }
    case 5: { how = "squeezed"; gp_GTrsf g; g.SetValue(1, 1, r.uniform(0.5, 2)); g.SetValue(2, 2, r.uniform(0.5, 2)); g.SetValue(1, 2, r.uniform(-0.3, 0.3)); return BRepBuilderAPI_GTransform(s, g, true).Shape(); }
    case 6: { how = "in two locations, reversed"; TopoDS_Compound c; B.MakeCompound(c); B.Add(c, s.Moved(TopLoc_Location(t))); return c.Moved(TopLoc_Location(m)).Reversed(); }
    default: how = "as it is"; return s;
  }
}

// ------------------------------------------------------------------------------------------------- more faults
static std::string own_fault(Rng &r, TopoDS_Shape &s) {
  switch (upto(r, 14)) {
    case 0: { TopoDS_Shape f = any(r, s, TopAbs_FACE), g = any(r, s, TopAbs_WIRE); if (f.IsNull() || g.IsNull()) return ""; f.Free(true); f.TShape()->Locked(false); B.Add(f, g); return "a wire of another face"; }
    case 1: { TopoDS_Shape w = any(r, s, TopAbs_WIRE), e = any(r, s, TopAbs_EDGE); if (w.IsNull() || e.IsNull()) return ""; w.TShape()->Free(true); w.TShape()->Locked(false); w.Location(TopLoc_Location()); B.Add(w, e); return "an edge of another wire"; }
    case 2: { TopoDS_Shape h = any(r, s, TopAbs_SHELL), f = any(r, s, TopAbs_FACE); if (h.IsNull()) return ""; double d = small_or_big(r); gp_Trsf t; t.SetTranslation(gp_Vec(d, 0, d)); h.TShape()->Free(true); h.TShape()->Locked(false); B.Add(h, f.Moved(TopLoc_Location(t))); return "a face again, moved by " + oracle::num(d); }
    case 3: case 4: { // another shell inside, outside or across, turned rightly or not
      TopoDS_Shape o = any(r, s, TopAbs_SOLID), h = any(r, s, TopAbs_SHELL); if (o.IsNull() || h.IsNull()) return "";
      double k = pick(r, {0.2, 0.5, 0.9, 1, 1.5}), d = pick(r, {0, 0.5, 3, 40}); gp_Trsf t, m; Bnd_Box b; BRepBndLib::Add(h, b); gp_Pnt c = b.IsVoid() ? P(0, 0, 0) : gp_Pnt((b.CornerMin().XYZ() + b.CornerMax().XYZ()) / 2);
      t.SetScale(c, k); m.SetTranslation(gp_Vec(d, 0, 0)); TopoDS_Shape n = BRepBuilderAPI_Transform(h, m * t, true).Shape(); if (r.next() % 2) n.Reverse();
      o.TShape()->Free(true); o.TShape()->Locked(false); B.Add(o, n); return "a second shell, " + oracle::num(k) + " times as large, moved by " + oracle::num(d); }
    case 5: { // a hole moved in its face
      Map m; TopExp::MapShapes(s, TopAbs_FACE, m); std::vector<TopoDS_Shape> v; for (int i = 1; i <= m.Extent(); ++i) if (m(i).NbChildren() > 1) v.push_back(m(i)); if (v.empty()) return "";
      TopoDS_Shape f = v[r.next() % v.size()]; double d = pick(r, {0.1, 1, 3, 10}); Map e; int k = 1 + upto(r, f.NbChildren() - 1), i = 0;
      for (TopoDS_Iterator it(f); it.More(); it.Next(), ++i) if (i == k) TopExp::MapShapes(it.Value(), TopAbs_EDGE, e);
      for (int q = 1; q <= e.Extent(); ++q) for (NCollection_List<occ::handle<BRep_CurveRepresentation>>::Iterator it(te(e(q))->ChangeCurves()); it.More(); it.Next()) if (it.Value()->IsCurveOnSurface(BRep_Tool::Surface(TopoDS::Face(f), *new TopLoc_Location()), TopLoc_Location()) || it.Value()->IsCurveOnSurface()) it.Value()->PCurve(occ::down_cast<Geom2d_Curve>(it.Value()->PCurve()->Translated(gp_Vec2d(d, 0))));
      return "the pcurves of a hole moved by " + oracle::num(d); }
    case 6: { TopoDS_Shape e = any(r, s, TopAbs_EDGE), v = any(r, s, TopAbs_VERTEX); if (e.IsNull() || v.IsNull()) return ""; relist(e, [&](int i, const TopoDS_Shape &c) -> std::vector<TopoDS_Shape> { return {i == 0 ? v.Oriented(c.Orientation()) : c}; }); return "another vertex of an edge"; }
    case 7: { TopoDS_Shape a = any(r, s, TopAbs_FACE), b = any(r, s, TopAbs_FACE); if (a.IsNull()) return ""; auto x = occ::down_cast<BRep_TFace>(a.TShape()), y = occ::down_cast<BRep_TFace>(b.TShape()); auto t = x->Surface(); x->Surface(y->Surface()); y->Surface(t); return "the surfaces of two faces exchanged"; }
    case 8: { TopoDS_Shape a = any(r, s, TopAbs_EDGE), b = any(r, s, TopAbs_EDGE); if (a.IsNull()) return ""; auto c = rep(r, a, [](const BRep_CurveRepresentation &x) { return x.IsCurveOnSurface(); }), d = rep(r, b, [](const BRep_CurveRepresentation &x) { return x.IsCurveOnSurface(); }); if (c.IsNull() || d.IsNull()) return ""; auto t = c->PCurve(); c->PCurve(d->PCurve()); d->PCurve(t); return "the pcurves of two edges exchanged"; }
    case 9: { TopoDS_Shape f = any(r, s, TopAbs_FACE); if (f.IsNull()) return ""; auto t = occ::down_cast<BRep_TFace>(f.TShape()); t->NaturalRestriction(!t->NaturalRestriction()); return "natural restriction"; }
    case 10: { TopoDS_Shape f = any(r, s, TopAbs_FACE); if (f.IsNull()) return ""; auto t = occ::down_cast<BRep_TFace>(f.TShape()); if (t->Surface().IsNull()) return ""; gp_Trsf m; m.SetRotation(gp_Ax1(P(0, 0, 0), gp_Dir(1, 1, 0)), 0.1); t->Location(TopLoc_Location(m)); return "a face turned in its place"; }
    case 11: { TopoDS_Shape x = any(r, s, (TopAbs_ShapeEnum)(TopAbs_SHELL + upto(r, 3))); if (x.IsNull()) return ""; x.TShape()->Infinite(true); return "Infinite flag"; }
    case 12: { TopoDS_Shape x = any(r, s, TopAbs_WIRE); if (x.IsNull()) return ""; int n = x.NbChildren(); std::vector<int> at(n); std::vector<TopoDS_Shape> kids; for (TopoDS_Iterator it(x.Located(TopLoc_Location()).Oriented(TopAbs_FORWARD), false, false); it.More(); it.Next()) kids.push_back(it.Value()); for (int i = n - 1; i > 0; --i) std::swap(kids[i], kids[upto(r, i + 1)]); relist(x, [&](int i, const TopoDS_Shape &) -> std::vector<TopoDS_Shape> { return {kids[i]}; }); return "the edges of a wire in another order"; }
    default: { TopoDS_Shape h = any(r, s, TopAbs_SHELL); if (h.IsNull() || h.NbChildren() < 4) return ""; int n = h.NbChildren(); relist(h, [&](int i, const TopoDS_Shape &c) -> std::vector<TopoDS_Shape> { return i < n / 2 ? std::vector<TopoDS_Shape>{c.Reversed()} : std::vector<TopoDS_Shape>{c}; }); return "half of a shell turned"; }
  }
}

// ------------------------------------------------------------------------------------------------- the run
static std::string obb_text(const Bnd_OBB &b) { return oracle::arr({b.Center().X(), b.Center().Y(), b.Center().Z(), b.XDirection().X(), b.XDirection().Y(), b.XDirection().Z(), b.YDirection().X(), b.YDirection().Y(), b.YDirection().Z(), b.ZDirection().X(), b.ZDirection().Y(), b.ZDirection().Z(), b.XHSize(), b.YHSize(), b.ZHSize(), (double)b.IsAABox()}); }
static std::string boxes(const std::string &text) {
  TopoDS_Shape s = check::brep_read(text); std::string j = ",\"boxes\":["; bool first = true;
  auto say = [&](const std::string &what, const std::function<std::string()> &f) { std::string r; try { r = f(); } catch (Standard_Failure &) { r = "\"throw\""; } j += std::string(first ? "" : ",") + "[\"" + what + "\"," + r + "]"; first = false; };
  auto raw = [](const Bnd_Box &b) { std::vector<double> v; bndo::raw(v, b); return oracle::arr(v); };
  say("add0", [&] { Bnd_Box b; BRepBndLib::Add(s, b, false); return raw(b); });
  for (int t = 0; t < 2; ++t) say("opt0" + std::to_string(t), [&] { Bnd_Box b; BRepBndLib::AddOptimal(s, b, false, t); return raw(b); });
  for (int o = 0; o < 2; ++o) for (int t = 0; t < 2; ++t) say("obb0" + std::to_string(o) + std::to_string(t), [&] { Bnd_OBB b; BRepBndLib::AddOBB(s, b, false, o, t); return obb_text(b); });
  return j + "]";
}
static std::string self(const std::string &text) {
  TopoDS_Shape s = check::brep_read(text); Map m; TopExp::MapShapes(s, m);
  BOPAlgo_ArgumentAnalyzer a; a.SetShape1(s); a.SelfInterMode() = true; a.Perform();
  std::vector<std::vector<int>> v;
  for (auto &r : a.GetCheckResult()) { std::vector<int> x; for (auto &q : r.GetFaultyShapes1()) x.push_back(m.FindIndex(q)); std::sort(x.begin(), x.end()); x.insert(x.begin(), (int)r.GetCheckStatus()); v.push_back(x); }
  std::sort(v.begin(), v.end()); std::string j = ",\"errors\":" + std::string(a.HasErrors() ? "1" : "0") + ",\"self\":[";
  for (size_t i = 0; i < v.size(); ++i) { j += i ? ",[" : "["; for (size_t k = 0; k < v[i].size(); ++k) j += (k ? "," : "") + std::to_string(v[i][k]); j += "]"; }
  return j + "]";
}

// What the other modes of the analyzer find: small edges, faces that do not come out again, kinks, curves off surfaces.
static std::string modes(const std::string &text) {
  TopoDS_Shape s = check::brep_read(text); Map m; TopExp::MapShapes(s, m); std::string j = ",\"modes\":[";
  for (int k = 0; k < 4; ++k) {
    BOPAlgo_ArgumentAnalyzer a; a.SetShape1(s); a.OperationType() = BOPAlgo_FUSE; (k == 0 ? a.SmallEdgeMode() : k == 1 ? a.RebuildFaceMode() : k == 2 ? a.ContinuityMode() : a.CurveOnSurfaceMode()) = true; a.Perform();
    j += k ? ",[" : "["; bool first = true;
    for (auto &r : a.GetCheckResult()) { j += (first ? "[" : ",[") + std::to_string((int)r.GetCheckStatus()); first = false; for (auto &q : r.GetFaultyShapes1()) j += "," + std::to_string(m.FindIndex(q)); j += "]"; }
    j += "]"; }
  return j + "]";
}

static int some(int argc, char **argv) {
  if (argc < 5) return 1;
  std::string family = argv[1]; int first = std::atoi(argv[2]), count = std::atoi(argv[3]), faults = std::atoi(argv[4]);
  bool with_boxes = false, with_self = false, with_modes = false, exact = false;
  for (int i = 5; i < argc; ++i) { with_boxes |= !strcmp(argv[i], "boxes"); with_self |= !strcmp(argv[i], "self"); with_modes |= !strcmp(argv[i], "modes"); exact |= !strcmp(argv[i], "exact"); }
  std::map<std::string, TopoDS_Shape (*)(Rng &)> all = {{"plate", plate}, {"housing", housing}, {"text", text}, {"thread", thread}, {"turned", turned}, {"gear", gear}, {"pair", pair}, {"bent", bent}, {"wires", many_wires}, {"sheet", sheet}, {"compound", small_pair}, {"odd", odd}, {"conic", conic}, {"swept", swept}, {"beyond", beyond}};
  if (!all.count(family)) return 1;
  for (int k = first; k < first + count; ++k) {
    Rng r(777000 + 131 * (uint64_t)k + 7 * family.size() + (uint64_t)family[0] * 100003);
    std::string t0, how, name = family + " " + std::to_string(k);
    try { TopoDS_Shape s = all[family](r); if (s.IsNull()) continue; if (family == "odd" && k < first + 32) how = "as it is"; else s = placed(r, s, how); if (s.IsNull()) continue; t0 = check::brep_text(check::brep_read(check::brep_text(s))); }
    catch (Standard_Failure &e) { std::fprintf(stderr, "no %s: %s\n", name.c_str(), e.ExceptionType()); continue; }
    if (t0.size() > 1200000) { std::fprintf(stderr, "%s is long\n", name.c_str()); continue; }
    auto base = lines(t0);
    out.case_("{\"base\":" + check::jstr(t0) + "}");
    for (int q = 0; q <= faults; ++q) {
      std::string what = "whole", t2 = t0;
      if (q > 0) {
        // OCCT itself may fall over an odd thing while it is broken: that happens in a process of its own.
        auto broken = [&]() -> std::string {
          std::string names; TopoDS_Shape s = check::brep_read(t0);
          try { for (int i = 0, n = 1 + upto(r, 3) / 2; i < n; ++i) { std::string f = r.next() % 2 ? own_fault(r, s) : fault(r, s); if (!f.empty()) names += (names.empty() ? "" : "; ") + f; } return names + "\x01" + check::brep_text(s); }
          catch (Standard_Failure &) { return ""; } };
        if (family == "odd") r = Rng(5000 + 100 * (uint64_t)k + (uint64_t)q);
        std::string both = family == "odd" ? apart(broken) : broken(); size_t cut_at = both.find('\x01');
        if (cut_at == std::string::npos) continue;
        what = both.substr(0, cut_at); t2 = both.substr(cut_at + 1);
        if (what.empty()) continue;
      }
      std::string j = "{\"name\":" + check::jstr(name + ", " + how + ": " + what) + "," + difference(base, lines(t2)) + (exact ? ",\"exact\":1" : "");
      auto more = [&](const std::string &x) { if (x.find("\"crash\"") != std::string::npos) j += ",\"crash_in\":\"" + std::string("more") + "\""; else j += x; };
      if (with_boxes) more(apart([&] { return boxes(t2); }));
      if (with_self) more(apart([&] { return self(t2); }));
      if (with_modes) more(apart([&] { return modes(t2); }));
      out.case_(j + often([&] { return check::analyze_text(t2, exact); }));
    }
  }
  return 0;
}

#ifndef CHECKS_DESIGNS_WITHOUT_MAIN
int main(int argc, char **argv) {
  out.begin("checks_designs");
  for (int from = 0, i = 1; i <= argc; ++i) if (i == argc || !strcmp(argv[i], ",")) { if (some(i - from, argv + from)) return 1; from = i; }
  out.end();
}
#endif
