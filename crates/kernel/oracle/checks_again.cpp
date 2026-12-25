// Golden data for the package "checks" (occt-bop/tests/checks_again.rs), other bodies and other faults than
// checks_designs.cpp: offsets, drafts, chamfers, bodies turned into splines, sewn sheets, tangent and coaxial booleans,
// cells and compsolids, sections, outlines across seams and round poles, hollow bodies, faces put together by
// ShapeUpgrade_UnifySameDomain, patches filled between curves, pairs that nearly touch.
//
// Usage: checks_again <family> <first> <count> <faults per body> [boxes] [self] [modes] [exact], and the same again
// after a comma of its own. The cases are those of checks_designs.cpp.
#define CHECKS_DESIGNS_WITHOUT_MAIN
#include "checks_designs.cpp"
#include <BOPAlgo_Builder.hxx>
#include <BOPAlgo_CellsBuilder.hxx>
#include <BOPAlgo_MakerVolume.hxx>
#include <BRepAlgoAPI_Check.hxx>
#include <BRepAlgoAPI_Section.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_NurbsConvert.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepFill.hxx>
#include <BRepOffsetAPI_DraftAngle.hxx>
#include <BRepOffsetAPI_MakeFilling.hxx>
#include <BRepOffsetAPI_MakeOffsetShape.hxx>
#include <BRep_CurveOnClosedSurface.hxx>
#include <BRep_CurveOnSurface.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRep_PointOnCurve.hxx>
#include <Poly_Polygon3D.hxx>
#include <Poly_PolygonOnTriangulation.hxx>
#include <Poly_Triangulation.hxx>
#include <Geom2d_Circle.hxx>
#include <Geom_BoundedSurface.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <GeomConvert.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>

static TopoDS_Shape sized_box(Rng &r) { return box_at(-3, -2, 0, snap(r, 3, 9, 1), snap(r, 3, 9, 1), snap(r, 3, 9, 1)); }
static gp_Dir any_dir(Rng &r) { return gp_Dir(r.uniform(-1, 1), r.uniform(-1, 1), r.uniform(0.05, 1)); }
static TopoDS_Shape sum(std::initializer_list<TopoDS_Shape> l) { TopoDS_Compound c; B.MakeCompound(c); for (auto &s : l) if (!s.IsNull()) B.Add(c, s); return c; }

// A wall, a boss or a housing grown or shrunk, with round or sharp corners.
static TopoDS_Shape grown(Rng &r) {
  TopoDS_Shape s = upto(r, 3) == 0 ? plate(r) : upto(r, 2) ? solid(r) : fuse(sized_box(r), rod(0, 0, 2, 1.5, 9));
  BRepOffsetAPI_MakeOffsetShape m;
  m.PerformByJoin(s, pick(r, {-0.3, 0.2, 0.5, 1}), 1e-4, BRepOffset_Skin, false, false, upto(r, 2) ? GeomAbs_Arc : GeomAbs_Intersection);
  return m.IsDone() ? m.Shape() : TopoDS_Shape();
}
static TopoDS_Shape drafted(Rng &r) {
  TopoDS_Shape s = upto(r, 2) ? sized_box(r) : prism(flat_face(rounded(12, 9, 2)), 5);
  BRepOffsetAPI_DraftAngle d(s); double a = pick(r, {0.02, 0.05, 0.15, -0.1});
  for (TopExp_Explorer e(s, TopAbs_FACE); e.More(); e.Next()) { TopLoc_Location l; occ::handle<Geom_Plane> p = occ::down_cast<Geom_Plane>(BRep_Tool::Surface(TopoDS::Face(e.Current()), l)); if (!p.IsNull() && std::abs(p->Position().Direction().Z()) > 0.5) continue; if (upto(r, 5) == 0) continue; d.Add(TopoDS::Face(e.Current()), gp_Dir(0, 0, 1), a, gp_Pln(P(0, 0, 0), gp_Dir(0, 0, 1))); if (!d.AddDone()) { d.Remove(TopoDS::Face(e.Current())); } }
  d.Build(); if (!d.IsDone()) return TopoDS_Shape();
  s = d.Shape(); if (upto(r, 2)) s = cut(s, rod(2, 2, -1, 1, 20)); return upto(r, 2) ? fillet_some(r, s, 0.5, 2) : s;
}
static TopoDS_Shape chamfered(Rng &r) {
  TopoDS_Shape s = upto(r, 2) ? plate(r) : turned(r); Map m; TopExp::MapShapes(s, TopAbs_EDGE, m);
  for (int k = 0; k < 6; ++k) try { BRepFilletAPI_MakeChamfer c(s); for (int i = 0; i < 2; ++i) c.Add(0.3, TopoDS::Edge(m(1 + upto(r, m.Extent())))); c.Build(); if (c.IsDone()) return c.Shape(); } catch (Standard_Failure &) {}
  return TopoDS_Shape();
}
// Every surface and curve a spline: poles, apexes and seams of B-splines.
static TopoDS_Shape splined(Rng &r) {
  TopoDS_Shape s; switch (upto(r, 5)) { case 0: s = solid(r); break; case 1: s = plate(r); break; case 2: s = pair(r); break; case 3: s = turned(r); break; default: s = housing(r); }
  if (s.IsNull()) return s;
  return BRepBuilderAPI_NurbsConvert(s, true).Shape();
}
// The faces of a body taken apart, shifted by a little and sewn together again.
static TopoDS_Shape sewn(Rng &r) {
  TopoDS_Shape s = upto(r, 2) ? plate(r) : solid(r); double d = pick(r, {0, 1e-7, 1e-6, 1e-5, 1e-4, 1e-3}), tol = pick(r, {1e-6, 1e-4, 1e-2});
  BRepBuilderAPI_Sewing w(tol);
  for (TopExp_Explorer e(s, TopAbs_FACE); e.More(); e.Next()) { gp_Trsf t; t.SetTranslation(gp_Vec(r.uniform(-d, d), r.uniform(-d, d), r.uniform(-d, d))); w.Add(BRepBuilderAPI_Transform(e.Current(), t, true).Shape()); }
  w.Perform(); TopoDS_Shape o = w.SewedShape();
  if (!o.IsNull() && o.ShapeType() == TopAbs_SHELL) { TopoDS_Solid q; B.MakeSolid(q); B.Add(q, o); return q; }
  return o;
}
// Bodies that touch along lines, share an axis or a radius.
static TopoDS_Shape tangent(Rng &r) {
  double q = snap(r, 1, 3, 1), e = pick(r, {0, 0, 0, 1e-8, 1e-6, -1e-6, 1e-4}); TopoDS_Shape a, b;
  switch (upto(r, 9)) {
    case 0: a = box_at(-5, -5, 0, 10, 10, 4); b = rod(gp_Ax2(P(-8, 0, 4 + q + e), gp_Dir(1, 0, 0)), q, 16); break;
    case 1: a = rod(0, 0, 0, q, 6); b = rod(2 * q + e, 0, 1, q, 6); break;
    case 2: a = rod(0, 0, 0, q, 6); b = BRepPrimAPI_MakeSphere(P(0, 0, 3), q + e).Shape(); break;
    case 3: a = BRepPrimAPI_MakeTorus(5, 1).Shape(); b = rod(0, 0, -3, 4 + e, 6); break;
    case 4: a = BRepPrimAPI_MakeTorus(5, 1).Shape(); b = box_at(-8, -8, 1 + e, 16, 16, 2); break;
    case 5: a = rod(0, 0, 0, q, 6); b = BRepPrimAPI_MakeCone(gp_Ax2(P(0, 0, 6 + e), gp_Dir(0, 0, 1)), q, 0, 3).Shape(); break;
    case 6: a = rod(gp_Ax2(P(-6, 0, 0), gp_Dir(1, 0, 0)), q, 12); b = rod(gp_Ax2(P(0, -6, e), gp_Dir(0, 1, 0)), q, 12); break;
    case 7: a = box_at(0, 0, 0, 6, 6, 6); b = rod(0 + e, 3, -1, 3, 8); break;
    default: a = BRepPrimAPI_MakeSphere(3).Shape(); b = BRepPrimAPI_MakeSphere(P(0, 0, 3 + q + e), q).Shape(); break;
  }
  if (upto(r, 3) == 0) { gp_Trsf t; t.SetRotation(gp_Ax1(P(0, 0, 0), any_dir(r)), r.uniform(0, 3)); a = BRepBuilderAPI_Transform(a, t, true).Shape(); b = BRepBuilderAPI_Transform(b, t, true).Shape(); }
  switch (upto(r, 4)) { case 0: return cut(a, b); case 1: return fuse(a, b); case 2: return common(a, b); default: return sum({a, b}); }
}
// All pieces of several bodies, some of them joined, with faces that belong to two solids.
static TopoDS_Shape cells(Rng &r) {
  NCollection_List<TopoDS_Shape> l; for (int i = 0, n = 2 + upto(r, 2); i < n; ++i) l.Append(i ? turned_to(r, solid(r)) : solid(r));
  if (upto(r, 3) == 0) l.Append(BRepBuilderAPI_MakeFace(gp_Pln(P(0, 0, 0), any_dir(r)), -9, 9, -9, 9).Shape());
  switch (upto(r, 4)) {
    case 0: { BOPAlgo_Builder b; b.SetArguments(l); b.Perform(); return b.HasErrors() ? TopoDS_Shape() : b.Shape(); }
    case 1: { BOPAlgo_CellsBuilder b; b.SetArguments(l); b.Perform(); if (b.HasErrors()) return TopoDS_Shape(); b.AddAllToResult(); if (upto(r, 2)) b.MakeContainers(); return b.Shape(); }
    case 2: { BOPAlgo_CellsBuilder b; b.SetArguments(l); b.Perform(); if (b.HasErrors()) return TopoDS_Shape(); b.AddAllToResult(1, false); b.RemoveInternalBoundaries(); return b.Shape(); }
    default: { BOPAlgo_MakerVolume b; b.SetArguments(l); b.SetIntersect(true); b.SetAvoidInternalShapes(upto(r, 2)); b.Perform(); return b.HasErrors() ? TopoDS_Shape() : b.Shape(); }
  }
}
// The lines where bodies meet, loose edges and wires, with curves on both faces.
static TopoDS_Shape section(Rng &r) {
  BRepAlgoAPI_Section s(pair(r), turned_to(r, solid(r)), false); s.ComputePCurveOn1(upto(r, 2)); s.ComputePCurveOn2(upto(r, 2)); s.Approximation(upto(r, 2)); s.Build();
  return s.IsDone() ? s.Shape() : TopoDS_Shape();
}
// Fused bodies whose faces in one place are put together again; splines too.
static TopoDS_Shape unified(Rng &r) {
  TopoDS_Shape s = plate(r); if (upto(r, 2)) s = fuse(s, moved(s, snap(r, 0, 6, 2), 0, 0)); else { s = rod(0, 0, 0, 3, 4); s = fuse(s, rod(0, 0, upto(r, 5), 3, 4)); if (upto(r, 2)) s = cut(s, box_at(0, -1, 1, 9, 2, 3)); }
  ShapeUpgrade_UnifySameDomain u(s, true, true, upto(r, 2)); if (upto(r, 3) == 0) u.AllowInternalEdges(true); u.Build(); return u.Shape();
}
static TopoDS_Shape hollow(Rng &r) {
  TopoDS_Shape s = upto(r, 2) ? box_at(-10, -10, -10, 20, 20, 20) : BRepPrimAPI_MakeSphere(11).Shape();
  for (int i = 0, n = 1 + upto(r, 4); i < n; ++i) { TopoDS_Shape h = upto(r, 2) ? BRepPrimAPI_MakeSphere(P(snap(r, -5, 5, 5), snap(r, -5, 5, 5), 0), snap(r, 1, 3, 1)).Shape() : moved(solid(r), snap(r, -4, 4, 4), 0, snap(r, -4, 4, 4)); s = cut(s, h); if (upto(r, 3) == 0) s = fuse(s, BRepPrimAPI_MakeSphere(P(0, 0, 0), 0.5).Shape()); }
  return s;
}
static TopoDS_Edge spline_edge(const std::vector<gp_Pnt> &p) { occ::handle<NCollection_HArray1<gp_Pnt>> a = new NCollection_HArray1<gp_Pnt>(1, (int)p.size()); for (size_t i = 0; i < p.size(); ++i) a->SetValue((int)i + 1, p[i]); GeomAPI_Interpolate I(a, false, 1e-7); I.Perform(); return BRepBuilderAPI_MakeEdge(I.Curve()).Edge(); }
// A patch between four free curves, or a ruled face between two.
static TopoDS_Shape filled(Rng &r) {
  auto z = [&] { return r.uniform(-1, 1); };
  gp_Pnt a = P(0, 0, z()), b = P(8, 0, z()), c = P(8, 6, z()), d = P(0, 6, z());
  TopoDS_Edge e1 = spline_edge({a, P(3, -0.5, z()), P(5, 0.4, z()), b}), e2 = spline_edge({b, P(8.4, 3, z()), c}), e3 = spline_edge({c, P(4, 6.3, z()), d}), e4 = spline_edge({d, P(-0.3, 3, z()), a});
  if (upto(r, 3) == 0) return BRepFill::Face(e1, TopoDS::Edge(e3.Reversed()));
  BRepOffsetAPI_MakeFilling f(3, 10, 2); f.Add(e1, GeomAbs_C0); f.Add(e2, GeomAbs_C0); f.Add(e3, GeomAbs_C0); f.Add(e4, GeomAbs_C0); if (upto(r, 2)) f.Add(P(4, 3, 1)); f.Build();
  if (!f.IsDone()) return TopoDS_Shape();
  TopoDS_Shape s = f.Shape(); return upto(r, 2) ? BRepPrimAPI_MakePrism(s, gp_Vec(0, 0, 5)).Shape() : s;
}
// A closed line of straight pieces in the parameters of a surface, as a face: across the seam, round the axis or round a
// pole. The surfaces have their seams at u = 0.
static TopoDS_Edge on(const occ::handle<Geom_Surface> &s, const gp_Pnt2d &a, const gp_Pnt2d &b) { gp_Vec2d v(a, b); TopoDS_Edge e = BRepBuilderAPI_MakeEdge(new Geom2d_Line(a, gp_Dir2d(v)), s, 0, v.Magnitude()).Edge(); BRepLib::BuildCurves3d(e); return e; }
static TopoDS_Face loop_on(const occ::handle<Geom_Surface> &s, const std::vector<std::vector<gp_Pnt2d>> &loops) {
  TopoDS_Face f; B.MakeFace(f, s, 1e-7);
  for (auto &l : loops) { TopoDS_Wire w; B.MakeWire(w); size_t n = l.size(); std::vector<TopoDS_Vertex> v(n); for (size_t i = 0; i < n; ++i) B.MakeVertex(v[i], s->Value(l[i].X(), l[i].Y()), 1e-7);
    for (size_t i = 0; i < n; ++i) { TopoDS_Edge g = on(s, l[i], l[(i + 1) % n]), e = g; e = TopoDS::Edge(g.EmptyCopied()); double a, b; BRep_Tool::Range(g, a, b); B.Add(e, v[i].Oriented(TopAbs_FORWARD)); B.Add(e, v[(i + 1) % n].Oriented(TopAbs_REVERSED)); B.Range(e, a, b); BRepLib::SameParameter(e, 1e-7); B.Add(w, e); }
    w.Closed(true); B.Add(f, w); }
  return f;
}
static TopoDS_Shape seams(Rng &r) {
  occ::handle<Geom_Surface> s; double v0 = 1, top = 1.2;
  switch (upto(r, 6)) {
    case 0: s = new Geom_CylindricalSurface(gp_Ax3(), 4); break;
    case 1: s = new Geom_ConicalSurface(gp_Ax3(), 0.4, 4); break;
    case 2: s = new Geom_SphericalSurface(gp_Ax3(), 4); v0 = 0; top = 1.1; break;
    case 3: s = new Geom_ToroidalSurface(gp_Ax3(), 6, 2); break;
    case 4: s = GeomConvert::SurfaceToBSplineSurface(new Geom_ToroidalSurface(gp_Ax3(), 6, 2)); break;
    default: { std::vector<gp_Pnt> p; for (int i = 0; i < 5; ++i) p.push_back(P(4 + r.uniform(-1, 1), 0, i)); double a, b; s = new Geom_SurfaceOfRevolution(BRep_Tool::Curve(spline_edge(p), a, b), gp_Ax1(P(0, 0, 0), gp_Dir(0, 0, 1))); v0 = (a + b) / 2; top = 0.45 * (b - a); }
  }
  double u0 = pick(r, {0, 2 * PI, PI, 3, -1}), size = r.uniform(0.3, 1.5), wild = r.uniform(0, 0.8);
  auto ring = [&](double u, double v, double q, double h, bool back) { std::vector<gp_Pnt2d> l; int n = 3 + upto(r, 6); for (int i = 0; i < n; ++i) { double w = 2 * PI * (i + 0.4 * wild * r.uniform(-1, 1)) / n, x = 1 + 0.6 * wild * r.uniform(-1, 0.3); l.push_back(gp_Pnt2d(u + q * x * std::cos(w), v + h * x * std::sin(w))); } if (back) std::reverse(l.begin(), l.end()); return l; };
  std::vector<std::vector<gp_Pnt2d>> l; l.push_back(ring(u0, v0, size, top, upto(r, 8) == 0));
  for (int i = 0, n = upto(r, 3); i < n; ++i) l.push_back(ring(u0 + size * r.uniform(-0.6, 0.6) + (upto(r, 6) ? 0 : 2 * PI), v0 + top * r.uniform(-0.6, 0.6), size * 0.15, top * 0.15, upto(r, 6) != 0));
  TopoDS_Face f = loop_on(s, l);
  switch (upto(r, 4)) { case 0: return f.Reversed(); case 1: return BRepPrimAPI_MakePrism(f, gp_Vec(3, 1, 9)).Shape(); default: return f; }
}
// Balls, rods and boxes a little apart or a little in each other, small and large tolerances.
static TopoDS_Shape near_pair(Rng &r) {
  double q = snap(r, 1, 3, 1), e = pick(r, {-1e-2, -1e-3, -1e-4, -1e-5, -1e-6, -1e-7, -1e-8, 0, 1e-8, 1e-7, 1e-6, 1e-5, 1e-4}); TopoDS_Shape a, b;
  switch (upto(r, 7)) {
    case 0: a = BRepPrimAPI_MakeSphere(2).Shape(); b = BRepPrimAPI_MakeSphere(gp_Pnt(any_dir(r).XYZ() * (2 + q + e)), q).Shape(); break;
    case 1: a = box_at(0, 0, 0, 4, 4, 4); b = box_at(4 + e, snap(r, -1, 1, 1), 1, 3, 4, 2); break;
    case 2: a = box_at(0, 0, 0, 4, 4, 4); b = rod(2, 2, 4 + e, q, 3); break;
    case 3: a = rod(0, 0, 0, 2, 6); b = rod(gp_Ax2(P(-5, 2 + q + e, 3), gp_Dir(1, 0, 0)), q, 10); break;
    case 4: a = box_at(-4, -4, 0, 8, 8, 3); b = BRepPrimAPI_MakeSphere(P(0, 0, 3 + q + e), q).Shape(); break;
    case 5: a = BRepPrimAPI_MakeTorus(5, 1).Shape(); b = BRepPrimAPI_MakeSphere(4 + e).Shape(); break;
    default: a = cut(box_at(-4, -4, 0, 8, 8, 5), rod(0, 0, -1, 2, 9)); b = rod(0, 0, -2, 2 - (e == 0 ? 1e-9 : e) , 9); break;
  }
  if (upto(r, 3) == 0) for (TopExp_Explorer x(a, TopAbs_FACE); x.More(); x.Next()) occ::down_cast<BRep_TFace>(x.Current().TShape())->Tolerance(1e-5);
  return sum({a, b, upto(r, 4) ? TopoDS_Shape() : box_at(20, 20, 20, 1, 1, 1)});
}
// Letters with curves of B-splines, that stand, are cut into a plate, or lie across each other.
static TopoDS_Shape words(Rng &r) {
  TopoDS_Compound c; B.MakeCompound(c); double step = pick(r, {6, 6, 3, 1});
  for (int i = 0, n = 2 + upto(r, 2); i < n; ++i) { TopoDS_Face f = TopoDS::Face(letter(r, step * i));
    BRep_Builder().UpdateFace(f, 1e-7);
    for (TopExp_Explorer e(f, TopAbs_EDGE); e.More(); e.Next()) for (NCollection_List<occ::handle<BRep_CurveRepresentation>>::Iterator it(te(e.Current())->ChangeCurves()); it.More(); it.Next()) if (it.Value()->IsCurve3D() && it.Value()->Curve3D()->IsKind(STANDARD_TYPE(Geom_BezierCurve))) it.Value()->Curve3D(GeomConvert::CurveToBSplineCurve(it.Value()->Curve3D()));
    B.Add(c, prism(f, 1.5)); }
  return c;
}
// Ribs and tabs that meet a round wall, with roundings run into each other.
static TopoDS_Shape ribbed(Rng &r) {
  double q = snap(r, 4, 7, 1); TopoDS_Shape s = rod(0, 0, 0, q, 2); s = fuse(s, rod(0, 0, 0, q / 2, 8)); int n = 2 + upto(r, 5);
  for (int i = 0; i < n; ++i) { gp_Trsf t; t.SetRotation(gp_Ax1(P(0, 0, 0), gp_Dir(0, 0, 1)), 2 * PI * i / n); s = fuse(s, BRepBuilderAPI_Transform(box_at(0, -0.4, 1, q, 0.8, snap(r, 2, 6, 1)), t, true).Shape()); }
  s = cut(s, rod(0, 0, -1, q / 4, 12)); return fillet_some(r, s, 0.25, 3);
}

// A spline sheet with many hills, inside an outline and round holes; some of it offset, turned or on other pages.
static TopoDS_Shape wavy(Rng &r) {
  int m = 4 + upto(r, 22), n = 4 + upto(r, 22); double high = pick(r, {0.01, 0.3, 1, 4}); NCollection_Array2<gp_Pnt> q(1, m, 1, n);
  for (int i = 1; i <= m; ++i) for (int j = 1; j <= n; ++j) q(i, j) = P(10.0 * i / m, 10.0 * j / n, high * r.uniform(-1, 1));
  occ::handle<Geom_Surface> s = GeomAPI_PointsToBSplineSurface(q, 3, 3, GeomAbs_C2, 1e-3).Surface(); if (r.next() % 4 == 0) s = new Geom_OffsetSurface(s, r.uniform(-0.2, 0.2));
  auto ring = [&](double u, double v, double x, double y, int k, bool back) { std::vector<gp_Pnt2d> l; double w0 = r.uniform(0, 6); for (int i = 0; i < k; ++i) l.push_back(gp_Pnt2d(u + x * std::cos(w0 + 2 * PI * i / k), v + y * std::sin(w0 + 2 * PI * i / k))); if (back) std::reverse(l.begin(), l.end()); return l; };
  std::vector<std::vector<gp_Pnt2d>> l; double x = r.uniform(0.03, 0.45), y = r.uniform(0.03, 0.45); l.push_back(ring(0.5, 0.5, x, y, 3 + upto(r, 7), false));
  for (int i = 0, k = upto(r, 4); i < k; ++i) l.push_back(ring(0.5 + 0.3 * x * std::cos(2.1 * i), 0.5 + 0.3 * y * std::sin(2.1 * i), 0.15 * x, 0.15 * y, 3 + upto(r, 5), true));
  return loop_on(s, l);
}
// A narrow band that goes round a surface aslant, as the flanks of threads and grooves do.
static TopoDS_Shape band(Rng &r) {
  occ::handle<Geom_Surface> s; double top = 1.3, turns = r.uniform(0.2, 0.95) * 2 * PI, wide = pick(r, {0.02, 0.1, 0.4});
  switch (upto(r, 4)) { case 0: s = new Geom_SphericalSurface(gp_Ax3(), 5); break; case 1: s = new Geom_ToroidalSurface(gp_Ax3(), 6, 2); top = 3; break; case 2: s = new Geom_ToroidalSurface(gp_Ax3(), 2, 1.9); top = 3; break; default: s = new Geom_ConicalSurface(gp_Ax3(), 0.3, 6); top = 4; break; }
  double a = r.uniform(0, 6), v1 = r.uniform(-top, top), v2 = r.uniform(-top, top);
  gp_Vec2d d(turns, v2 - v1), n(-d.Y(), d.X()); n *= wide / n.Magnitude(); gp_Pnt2d p(a, v1), q(a + turns, v2);
  return loop_on(s, {{p, q, q.Translated(n), p.Translated(n)}});
}
// Bodies with triangles, and faces that have nothing but triangles, as files of meshes give them.
static TopoDS_Shape facets(Rng &r) {
  TopoDS_Shape s; switch (upto(r, 4)) { case 0: s = plate(r); break; case 1: s = turned(r); break; case 2: s = solid(r); break; default: s = sheet(r); } if (s.IsNull()) return s;
  s = BRepBuilderAPI_Copy(s).Shape(); BRepMesh_IncrementalMesh(s, pick(r, {0.02, 0.2, 2}), false, 0.5); int how = upto(r, 4); if (how == 0) return s;
  Map m; TopExp::MapShapes(s, TopAbs_FACE, m); TopoDS_Compound c; B.MakeCompound(c);
  if (how == 1) { for (int i = 1; i <= m.Extent(); ++i) { TopLoc_Location l; auto t = BRep_Tool::Triangulation(TopoDS::Face(m(i)), l); if (t.IsNull()) continue; TopoDS_Face f; B.MakeFace(f, t); B.Add(c, f.Moved(l).Oriented(m(i).Orientation())); } return c; }
  if (how == 2) { for (int i = 1; i <= m.Extent(); ++i) if (upto(r, 2)) occ::down_cast<BRep_TFace>(m(i).TShape())->Surface(nullptr); return s; }
  Map e; TopExp::MapShapes(s, TopAbs_EDGE, e); for (int i = 1; i <= e.Extent(); ++i) if (upto(r, 3) == 0) { TopLoc_Location l; occ::handle<Poly_PolygonOnTriangulation> p; occ::handle<Poly_Triangulation> t; BRep_Tool::PolygonOnTriangulation(TopoDS::Edge(e(i)), p, t, l); if (p.IsNull()) continue; NCollection_Array1<gp_Pnt> a(1, p->NbNodes()); for (int k = 1; k <= p->NbNodes(); ++k) a(k) = t->Node(p->Node(k)); B.UpdateEdge(TopoDS::Edge(e(i)), new Poly_Polygon3D(a), l); }
  return s;
}
static void onto(const TopoDS_Shape &f, const occ::handle<Geom_Surface> &n);
// The same body with B-splines for all Bezier curves, of which OCCT's self check takes no drawn up one.
static std::string without_beziers(const std::string &text) {
  TopoDS_Shape s = check::brep_read(text); Map m, f; TopExp::MapShapes(s, TopAbs_EDGE, m); TopExp::MapShapes(s, TopAbs_FACE, f);
  std::map<const Geom_Curve *, occ::handle<Geom_Curve>> made; auto of = [&](const occ::handle<Geom_Curve> &c) -> occ::handle<Geom_Curve> { occ::handle<Geom_Curve> b = c; if (auto t = occ::down_cast<Geom_TrimmedCurve>(b)) b = t->BasisCurve(); if (!b->IsKind(STANDARD_TYPE(Geom_BezierCurve))) return c; auto &x = made[b.get()]; if (x.IsNull()) x = GeomConvert::CurveToBSplineCurve(b); return x; };
  for (int i = 1; i <= m.Extent(); ++i) for (NCollection_List<occ::handle<BRep_CurveRepresentation>>::Iterator it(te(m(i))->ChangeCurves()); it.More(); it.Next()) if (it.Value()->IsCurve3D() && !it.Value()->Curve3D().IsNull()) it.Value()->Curve3D(of(it.Value()->Curve3D()));
  for (int i = 1; i <= f.Extent(); ++i) if (auto e = occ::down_cast<Geom_SurfaceOfLinearExtrusion>(occ::down_cast<BRep_TFace>(f(i).TShape())->Surface())) onto(f(i), new Geom_SurfaceOfLinearExtrusion(of(e->BasisCurve()), e->Direction()));
  return check::brep_text(s);
}
// Letters of Bezier curves side by side, across each other, on a plate, in it, or with a slit.
static TopoDS_Shape letters(Rng &r) {
  double step = pick(r, {6, 6, 3, 1}); TopoDS_Compound c; B.MakeCompound(c); int n = 1 + upto(r, 3), how = upto(r, 6); TopoDS_Shape s = box_at(-4, -5, -2, step * n + 5, 10, 2);
  for (int i = 0; i < n; ++i) { TopoDS_Shape l = letter(r, step * i); switch (how) { case 0: case 1: case 2: B.Add(c, prism(l, 1.5)); break; case 3: s = fuse(s, prism(l, 1)); break; case 4: s = cut(s, prism(moved(l, 0, 0, -1), 5)); break; default: s = sum({s, prism(moved(l, 0, 0, pick(r, {-0.5, 0, 0.5})), 1)}); } }
  if (how > 2) return s;
  return how == 2 ? cut(c, box_at(-9, -0.2, -1, 40, 0.4, 9)) : TopoDS_Shape(c);
}
static std::string full_text(const TopoDS_Shape &s) { std::ostringstream os; BRepTools::Write(s, os, true, false, TopTools_FormatVersion_VERSION_3); return os.str(); }
static std::string mesh_boxes(const std::string &text) {
  TopoDS_Shape s = check::brep_read(text); std::string j = ",\"boxes\":["; bool first = true;
  auto say = [&](const std::string &what, const std::function<std::string()> &f) { std::string x; try { x = f(); } catch (Standard_Failure &) { x = "\"throw\""; } j += std::string(first ? "" : ",") + "[\"" + what + "\"," + x + "]"; first = false; };
  auto raw = [](const Bnd_Box &b) { std::vector<double> v; bndo::raw(v, b); return oracle::arr(v); };
  for (int k = 0; k < 2; ++k) say("add" + std::to_string(k), [&] { Bnd_Box b; BRepBndLib::Add(s, b, k); return raw(b); });
  for (int k = 0; k < 4; ++k) say("opt" + std::to_string(k / 2) + std::to_string(k % 2), [&] { Bnd_Box b; BRepBndLib::AddOptimal(s, b, k / 2, k % 2); return raw(b); });
  for (int k = 0; k < 8; ++k) say("obb" + std::to_string(k / 4) + std::to_string(k / 2 % 2) + std::to_string(k % 2), [&] { Bnd_OBB b; BRepBndLib::AddOBB(s, b, k / 4, k / 2 % 2, k % 2); return obb_text(b); });
  return j + "]";
}

// ------------------------------------------------------------------------------------------------- other faults
static void each_curve(const TopoDS_Shape &e, const std::function<void(BRep_CurveRepresentation &)> &f) { for (NCollection_List<occ::handle<BRep_CurveRepresentation>>::Iterator it(te(e)->ChangeCurves()); it.More(); it.Next()) f(*it.Value()); }
static bool is_on(const BRep_CurveRepresentation &c, const TopoDS_Shape &f) { return c.IsCurveOnSurface() && c.Surface() == occ::down_cast<BRep_TFace>(f.TShape())->Surface(); }
// The curves of the edges of a face on another surface.
static void onto(const TopoDS_Shape &f, const occ::handle<Geom_Surface> &n) {
  Map m; TopExp::MapShapes(f, TopAbs_EDGE, m);
  for (int i = 1; i <= m.Extent(); ++i)
    for (NCollection_List<occ::handle<BRep_CurveRepresentation>>::Iterator it(te(m(i))->ChangeCurves()); it.More(); it.Next()) {
      auto c = it.Value(); if (!is_on(*c, f)) continue;
      double a, b; occ::down_cast<BRep_GCurve>(c)->Range(a, b); occ::handle<BRep_GCurve> x;
      if (c->IsCurveOnClosedSurface()) x = new BRep_CurveOnClosedSurface(c->PCurve(), c->PCurve2(), n, c->Location(), c->Continuity()); else x = new BRep_CurveOnSurface(c->PCurve(), n, c->Location());
      x->SetRange(a, b); it.ChangeValue() = x;
    }
  occ::down_cast<BRep_TFace>(f.TShape())->Surface(n);
}
static std::string other_fault(Rng &r, TopoDS_Shape &s) {
  switch (upto(r, 20)) {
    case 0: case 1: { // one outline or one edge, or all of the face, a period on
      TopoDS_Shape f = any(r, s, TopAbs_FACE); if (f.IsNull()) return ""; auto g = occ::down_cast<BRep_TFace>(f.TShape())->Surface(); if (g.IsNull()) return "";
      double u = g->IsUPeriodic() ? g->UPeriod() : 2 * PI, v = g->IsVPeriodic() ? g->VPeriod() : 0; if (upto(r, 2)) u = -u; if (v > 0 && upto(r, 2)) u = 0; else v = 0;
      TopoDS_Shape w = upto(r, 3) == 0 ? any(r, f, TopAbs_EDGE) : upto(r, 2) ? any(r, f, TopAbs_WIRE) : f; if (w.IsNull()) return "";
      Map m; TopExp::MapShapes(w, TopAbs_EDGE, m); gp_Vec2d d(u, v);
      for (int i = 1; i <= m.Extent(); ++i) each_curve(m(i), [&](BRep_CurveRepresentation &c) { if (!is_on(c, f)) return; c.PCurve(occ::down_cast<Geom2d_Curve>(c.PCurve()->Translated(d))); if (c.IsCurveOnClosedSurface()) c.PCurve2(occ::down_cast<Geom2d_Curve>(c.PCurve2()->Translated(d))); });
      return std::string(TopAbs::ShapeTypeToString(w.ShapeType())) + " a period on"; }
    case 2: { // an edge of a wire that is another shape in the same place
      TopoDS_Shape w = any(r, s, TopAbs_WIRE); if (w.IsNull() || w.NbChildren() == 0) return ""; int k = upto(r, w.NbChildren());
      relist(w, [&](int i, const TopoDS_Shape &c) -> std::vector<TopoDS_Shape> { return {i == k ? BRepBuilderAPI_Copy(c, false).Shape() : c}; }); return "an edge not shared"; }
    case 3: { // a face that is another shape in the same place
      TopoDS_Shape w = any(r, s, TopAbs_SHELL); if (w.IsNull() || w.NbChildren() == 0) return ""; int k = upto(r, w.NbChildren());
      relist(w, [&](int i, const TopoDS_Shape &c) -> std::vector<TopoDS_Shape> { return {i == k ? BRepBuilderAPI_Copy(c, false).Shape() : c}; }); return "a face not shared"; }
    case 4: { // a vertex on an edge, in its place or beside it
      TopoDS_Shape e = any(r, s, TopAbs_EDGE); if (e.IsNull()) return ""; double a, b; BRep_Tool::Range(TopoDS::Edge(e), a, b); TopLoc_Location l; double f, g; occ::handle<Geom_Curve> c = BRep_Tool::Curve(TopoDS::Edge(e.Located(TopLoc_Location())), l, f, g); if (c.IsNull() || !(b - a < 1e50)) return "";
      double t = a + (b - a) * r.uniform(0.1, 0.9), d = pick(r, {0, 1e-8, 1e-5, 0.1}); TopoDS_Vertex v; B.MakeVertex(v, c->Value(t).Transformed(l).Translated(gp_Vec(d, 0, 0)), pick(r, {1e-7, 1e-4}));
      TopoDS_Shape q = e.Located(TopLoc_Location()).Oriented(TopAbs_FORWARD); q.Free(true); q.TShape()->Locked(false); B.Add(q, v.Oriented(upto(r, 2) ? TopAbs_INTERNAL : TopAbs_EXTERNAL)); B.UpdateVertex(v, t, TopoDS::Edge(q), 1e-7); return "a vertex on an edge, off by " + oracle::num(d); }
    case 5: { // an edge inside a face, or across its outline
      TopoDS_Shape f = any(r, s, TopAbs_FACE); if (f.IsNull()) return ""; TopLoc_Location l; auto g = BRep_Tool::Surface(TopoDS::Face(f.Located(TopLoc_Location())), l); if (g.IsNull()) return ""; double u1, u2, v1, v2; BRepTools::UVBounds(TopoDS::Face(f), u1, u2, v1, v2); if (!(u2 - u1 < 1e9 && v2 - v1 < 1e9 && u2 > u1 && v2 > v1)) return "";
      auto p = [&] { return gp_Pnt2d(r.uniform(u1, u2), r.uniform(v1, v2)); }; TopoDS_Edge e = on(g, p(), p()); TopoDS_Wire w; B.MakeWire(w); TopAbs_Orientation o = upto(r, 3) ? TopAbs_INTERNAL : upto(r, 2) ? TopAbs_EXTERNAL : TopAbs_FORWARD; B.Add(w, e.Oriented(o)); TopoDS_Shape q = f.Located(TopLoc_Location()).Oriented(TopAbs_FORWARD); q.Free(true); q.TShape()->Locked(false); B.Add(q, w.Moved(l)); return "an edge in a face"; }
    case 6: { // the wires of a face in another order
      Map m; TopExp::MapShapes(s, TopAbs_FACE, m); std::vector<TopoDS_Shape> v; for (int i = 1; i <= m.Extent(); ++i) if (m(i).NbChildren() > 1) v.push_back(m(i)); if (v.empty()) return ""; TopoDS_Shape f = v[r.next() % v.size()]; std::vector<TopoDS_Shape> kids; for (TopoDS_Iterator it(f.Located(TopLoc_Location()).Oriented(TopAbs_FORWARD), false, false); it.More(); it.Next()) kids.push_back(it.Value());
      relist(f, [&](int i, const TopoDS_Shape &) -> std::vector<TopoDS_Shape> { return {kids[kids.size() - 1 - i]}; }); return "wires in another order"; }
    case 7: { // the tolerances of all edges, or of all
      double k = pick(r, {1e-3, 10, 1e3, 1e5}); int how = upto(r, 3);
      for (TopExp_Explorer e(s, TopAbs_EDGE); e.More(); e.Next()) te(e.Current())->Tolerance(1e-7 * k);
      if (how) for (TopExp_Explorer e(s, TopAbs_VERTEX); e.More(); e.Next()) occ::down_cast<BRep_TVertex>(e.Current().TShape())->Tolerance(1e-7 * k * (how == 1 ? 1 : 1.1));
      return "all tolerances " + oracle::num(1e-7 * k); }
    case 8: { // a sub-shape in another place
      TopAbs_ShapeEnum t = (TopAbs_ShapeEnum)(TopAbs_SHELL + upto(r, 4)); TopoDS_Shape p = any(r, s, t); if (p.IsNull() || p.NbChildren() == 0) return ""; int k = upto(r, p.NbChildren()); double d = small_or_big(r); gp_Trsf m; if (upto(r, 2)) m.SetTranslation(gp_Vec(0, d, 0)); else m.SetRotation(gp_Ax1(P(0, 0, 0), any_dir(r)), d);
      relist(p, [&](int i, const TopoDS_Shape &c) -> std::vector<TopoDS_Shape> { return {i == k ? c.Moved(TopLoc_Location(m)) : c}; }); return std::string("a child of ") + TopAbs::ShapeTypeToString(t) + " moved by " + oracle::num(d); }
    case 9: { // the 3D curve turned round while the pcurves stay
      TopoDS_Shape e = any(r, s, TopAbs_EDGE); if (e.IsNull()) return ""; bool all = upto(r, 3) == 0; double a, b; BRep_Tool::Range(TopoDS::Edge(e), a, b); double x = 0, y = 0;
      each_curve(e, [&](BRep_CurveRepresentation &c) { if (c.IsCurve3D() && !c.Curve3D().IsNull()) { x = c.Curve3D()->ReversedParameter(b); y = c.Curve3D()->ReversedParameter(a); c.Curve3D(c.Curve3D()->Reversed()); } else if (all && c.IsCurveOnSurface()) c.PCurve(c.PCurve()->Reversed()); });
      for (NCollection_List<occ::handle<BRep_CurveRepresentation>>::Iterator it(te(e)->ChangeCurves()); it.More(); it.Next()) { auto g = occ::down_cast<BRep_GCurve>(it.Value()); if (!g.IsNull() && (g->IsCurve3D() || all)) g->SetRange(x, y); }
      return all ? "all curves of an edge turned round" : "a 3D curve turned round"; }
    case 10: { // a curve as a spline, right or a little off
      TopoDS_Shape e = any(r, s, TopAbs_EDGE); if (e.IsNull()) return ""; double a, b, d = pick(r, {0, 0, 1e-8, 1e-6, 1e-4}); BRep_Tool::Range(TopoDS::Edge(e), a, b); if (!(b - a < 1e50) || b <= a) return "";
      each_curve(e, [&](BRep_CurveRepresentation &c) { if (c.IsCurve3D() && !c.Curve3D().IsNull()) { auto q = GeomConvert::CurveToBSplineCurve(new Geom_TrimmedCurve(c.Curve3D(), a, b)); if (d > 0) q->SetPole(1 + q->NbPoles() / 2, q->Pole(1 + q->NbPoles() / 2).Translated(gp_Vec(0, d, d))); c.Curve3D(q); } }); return "a 3D curve as a spline, off by " + oracle::num(d); }
    case 11: { // a surface as a spline
      TopoDS_Shape f = any(r, s, TopAbs_FACE); if (f.IsNull()) return ""; auto t = occ::down_cast<BRep_TFace>(f.TShape()); auto g = t->Surface(); if (g.IsNull()) return ""; double u1, u2, v1, v2; BRepTools::UVBounds(TopoDS::Face(f), u1, u2, v1, v2); if (!(u2 - u1 < 1e6 && v2 - v1 < 1e6 && u2 > u1 && v2 > v1)) return "";
      auto n = GeomConvert::SurfaceToBSplineSurface(new Geom_RectangularTrimmedSurface(g, u1, u2, v1, v2)); onto(f, n); return "a surface as a spline"; }
    case 12: { // only a trimmed part of the surface
      TopoDS_Shape f = any(r, s, TopAbs_FACE); if (f.IsNull()) return ""; auto t = occ::down_cast<BRep_TFace>(f.TShape()); auto g = t->Surface(); if (g.IsNull()) return ""; double u1, u2, v1, v2, d = pick(r, {0, 0.1, -0.1}); BRepTools::UVBounds(TopoDS::Face(f), u1, u2, v1, v2); if (!(u2 - u1 < 1e6 && v2 - v1 < 1e6 && u2 > u1 && v2 > v1)) return "";
      double x = d * (u2 - u1), y = d * (v2 - v1); if (g->IsUPeriodic()) x = 0; if (g->IsVPeriodic()) y = 0; auto n = new Geom_RectangularTrimmedSurface(g, u1 - x, u2 + x, v1 - y, v2 + y); onto(f, n); return "a surface trimmed by " + oracle::num(d); }
    case 13: { // the seam of a closed face torn: two edges with one curve each instead of one with two
      TopoDS_Shape w = any(r, s, TopAbs_WIRE); if (w.IsNull()) return ""; bool done = false; relist(w, [&](int, const TopoDS_Shape &c) -> std::vector<TopoDS_Shape> { bool seam = false; each_curve(c, [&](BRep_CurveRepresentation &x) { seam |= x.IsCurveOnClosedSurface(); }); if (!seam || done) return {c}; done = true; return {BRepBuilderAPI_Copy(c, false).Shape()}; }); return done ? "a seam torn" : ""; }
    case 14: { TopoDS_Shape a = any(r, s, TopAbs_VERTEX), b = any(r, s, TopAbs_VERTEX); if (a.IsNull()) return ""; auto x = occ::down_cast<BRep_TVertex>(a.TShape()), y = occ::down_cast<BRep_TVertex>(b.TShape()); gp_Pnt p = x->Pnt(); x->Pnt(y->Pnt()); y->Pnt(p); return "the places of two vertices exchanged"; }
    case 15: { TopoDS_Shape h = any(r, s, TopAbs_SOLID); if (h.IsNull()) return ""; relist(h, [&](int, const TopoDS_Shape &c) -> std::vector<TopoDS_Shape> { return {c.Reversed()}; }); return "shells turned inside out"; }
    case 16: { // the outline of a face twice as large as it was, or half
      TopoDS_Shape f = any(r, s, TopAbs_FACE); if (f.IsNull()) return ""; double k = pick(r, {-1, 0.5, 2, 1.001}); gp_Trsf2d t; Map m; TopExp::MapShapes(f, TopAbs_WIRE, m); if (m.IsEmpty()) return ""; TopoDS_Shape w = m(1 + upto(r, m.Extent())); Map e; TopExp::MapShapes(w, TopAbs_EDGE, e); gp_Pnt2d c(0, 0); if (k < 0) t.SetMirror(c); else t.SetScale(c, k);
      for (int i = 1; i <= e.Extent(); ++i) each_curve(e(i), [&](BRep_CurveRepresentation &x) { if (is_on(x, f)) x.PCurve(occ::down_cast<Geom2d_Curve>(x.PCurve()->Transformed(t))); }); return "an outline times " + oracle::num(k); }
    case 17: { // a second solid: the same, a moved one or one inside out
      if (s.IsNull()) return ""; double d = pick(r, {0, 1e-7, 1e-3, 0.5, 100}); gp_Trsf m; m.SetTranslation(gp_Vec(d, d, 0)); TopoDS_Shape q = s.Moved(TopLoc_Location(m)); if (upto(r, 3) == 0) q.Reverse(); s = sum({s, q}); return "twice, moved by " + oracle::num(d); }
    case 18: { // edges of the face joined to one that is no curve of it
      TopoDS_Shape e = any(r, s, TopAbs_EDGE); if (e.IsNull()) return ""; te(e)->SameParameter(false); te(e)->SameRange(false); double k = r.uniform(0.3, 3); for (NCollection_List<occ::handle<BRep_CurveRepresentation>>::Iterator it(te(e)->ChangeCurves()); it.More(); it.Next()) if (it.Value()->IsCurveOnSurface()) { auto g = occ::down_cast<BRep_GCurve>(it.Value()); double a, b; g->Range(a, b); g->SetRange(a, a + (b - a) * k); break; } return "a pcurve " + oracle::num(k) + " times as long"; }
    default: { TopoDS_Shape a = any(r, s, TopAbs_WIRE), b = any(r, s, TopAbs_WIRE); if (a.IsNull() || a.IsSame(b)) return ""; TopoDS_Shape f = any(r, s, TopAbs_FACE); relist(f, [&](int i, const TopoDS_Shape &c) -> std::vector<TopoDS_Shape> { return {i ? c : a}; }); return "the outline of another face"; }
  }
}

// A number or two of the text of a body changed: of a curve, a surface, a point, a tolerance, a range, or a flag.
static std::string wrong_number(Rng &r, std::string &text) {
  size_t from = text.find("Curve2ds"); if (from == std::string::npos) return "";
  std::vector<std::pair<size_t, size_t>> at; for (size_t i = from; i < text.size();) { while (i < text.size() && std::isspace((unsigned char)text[i])) ++i; size_t e = i; while (e < text.size() && !std::isspace((unsigned char)text[e])) ++e; if (e > i && (std::isdigit((unsigned char)text[i]) || text[i] == '-') && (text.find('.', i) < e || upto(r, 4) == 0)) at.push_back({i, e - i}); i = e; }
  if (at.empty()) return ""; auto [i, n] = at[r.next() % at.size()]; std::string old = text.substr(i, n), now; bool whole = old.find('.') == std::string::npos && old.find('e') == std::string::npos;
  if (whole && old.size() == 7) { now = old; size_t k = r.next() % 7; now[k] = now[k] == '0' ? '1' : '0'; }
  else if (whole) { size_t line = text.rfind('\n', i) + 1, end = text.find('\n', i); if (text.compare(line, 8, "Polygon3") == 0 || text.compare(line, 7, "TShapes") == 0 || text.compare(line, 8, "Surfaces") == 0 || text.compare(line, 6, "Curves") == 0 || text.compare(line, 9, "Locations") == 0 || end - line > 0) return ""; }
  else { double x = std::atof(old.c_str()), y; switch (upto(r, 9)) { case 0: y = -x; break; case 1: y = 0; break; case 2: y = x * 2; break; case 3: y = x * (1 + 1e-6); break; case 4: y = x + 1e-4; break; case 5: y = x * 1e6; break; case 6: y = x * 1e-6; break; case 7: y = x + 1; break; default: y = x * 1e3; } now = oracle::num(y); }
  text.replace(i, n, now); return old + " is " + now;
}

static int some_again(int argc, char **argv) {
  if (argc < 5) return 1;
  std::string family = argv[1]; int first = std::atoi(argv[2]), count = std::atoi(argv[3]), faults = std::atoi(argv[4]);
  auto has = [&](const char *w) { for (int i = 5; i < argc; ++i) if (!strcmp(argv[i], w)) return true; return false; };
  static const std::map<std::string, TopoDS_Shape (*)(Rng &)> all = {{"grown", grown}, {"drafted", drafted}, {"chamfered", chamfered}, {"splined", splined}, {"sewn", sewn}, {"tangent", tangent}, {"cells", cells}, {"section", section}, {"unified", unified}, {"hollow", hollow}, {"filled", filled}, {"seams", seams}, {"near", near_pair}, {"words", words}, {"ribbed", ribbed}, {"wavy", wavy}, {"band", band}, {"facets", facets}, {"letters", letters}};
  if (!all.count(family)) return 1;
  auto text_of = [&](const TopoDS_Shape &s) { return family == "facets" ? full_text(s) : check::brep_text(s); };
  for (int k = first; k < first + count; ++k) {
    uint64_t seed = 991000 + 173 * (uint64_t)k; for (char c : family) seed = seed * 31 + (uint64_t)c;
    Rng r(seed); std::string how, name = family + " " + std::to_string(k);
    // OCCT itself may fall over while it makes a body: each is made in a process of its own.
    std::string made = apart([&]() -> std::string { try { TopoDS_Shape s = all.at(family)(r); if (s.IsNull()) return ""; s = placed(r, s, how); return s.IsNull() ? "" : how + "\x01" + text_of(check::brep_read(text_of(s))); } catch (Standard_Failure &) { return ""; } });
    size_t at = made.find('\x01'); if (at == std::string::npos || made.find("\"crash\"") != std::string::npos) { std::fprintf(stderr, "no %s\n", name.c_str()); continue; }
    how = made.substr(0, at); std::string t0 = made.substr(at + 1); if (t0.size() > 900000) { std::fprintf(stderr, "%s is long\n", name.c_str()); continue; }
    auto base = lines(t0); out.case_("{\"base\":" + check::jstr(t0) + "}");
    for (int q = 0; q <= faults; ++q) {
      std::string what = "whole", t2 = t0;
      if (q > 0) {
        Rng x(seed * 7 + 100 * (uint64_t)q);
        std::string both = has("text") ? [&] { std::string n, changed = t0; for (int i = 0; i < 9 && n.empty(); ++i) n = wrong_number(x, changed); return n + "\x01" + changed; }() : apart([&]() -> std::string { std::string names; TopoDS_Shape s = check::brep_read(t0); try { for (int i = 0, n = 1 + upto(x, 4) / 3; i < n; ++i) { std::string f = other_fault(x, s); if (!f.empty()) names += (names.empty() ? "" : "; ") + f; } return names + "\x01" + text_of(s); } catch (Standard_Failure &) { return ""; } });
        size_t cut_at = both.find('\x01'); if (cut_at == std::string::npos || cut_at == 0) continue;
        what = both.substr(0, cut_at); t2 = both.substr(cut_at + 1);
      }
      std::string j = "{\"name\":" + check::jstr(name + ", " + how + ": " + what) + "," + difference(base, lines(t2)) + (has("exact") ? ",\"exact\":1" : "");
      auto more = [&](const std::string &x) { if (x.find("\"crash\"") != std::string::npos) j += ",\"crash_in\":\"more\""; else j += x; };
      if (has("boxes")) more(apart([&] { return family == "facets" ? mesh_boxes(t2) : boxes(t2); }));
      if (has("self")) more(apart([&] { return self(family == "letters" ? without_beziers(t2) : t2); }));
      if (has("modes")) more(apart([&] { return modes(t2); }));
      out.case_(j + often([&] { return check::analyze_text(t2, has("exact")); }));
    }
  }
  return 0;
}

// Two bodies as the arguments of a boolean, with all the tests at once: the second is the first one a little moved, or
// another one. Case: {"name", "brep", "brep2", "fuzz", "found": per operation [[status, numbers of the faulty sub-shapes
// of the first, -1, of the second]...], "api": per operation the statuses of BRepAlgoAPI_Check}.
static std::string found_in(const NCollection_List<BOPAlgo_CheckResult> &l, const Map &m1, const Map &m2) {
  std::vector<std::vector<int>> v;
  for (auto &x : l) { std::vector<int> a, b; for (auto &q : x.GetFaultyShapes1()) a.push_back(m1.FindIndex(q)); for (auto &q : x.GetFaultyShapes2()) b.push_back(m2.FindIndex(q)); std::sort(a.begin(), a.end()); std::sort(b.begin(), b.end()); a.insert(a.begin(), (int)x.GetCheckStatus()); a.push_back(-1); a.insert(a.end(), b.begin(), b.end()); v.push_back(a); }
  std::sort(v.begin(), v.end()); std::string j = "["; for (size_t i = 0; i < v.size(); ++i) { j += i ? ",[" : "["; for (size_t k = 0; k < v[i].size(); ++k) j += (k ? "," : "") + std::to_string(v[i][k]); j += "]"; } return j + "]";
}
static int two_bodies(int first, int count) {
  static TopoDS_Shape (*const kinds[])(Rng &) = {solid, plate, sheet, many_wires, small_pair, section, tangent, turned, seams};
  for (int k = first; k < first + count; ++k) {
    Rng r(445000 + 7919 * (uint64_t)k); std::string name = "two " + std::to_string(k);
    std::string made = apart([&]() -> std::string { try {
      TopoDS_Shape a = kinds[upto(r, 9)](r), b; if (a.IsNull()) return ""; double d = pick(r, {0, 1e-8, 1e-6, 1e-4, 0.5}); int how = upto(r, 4);
      if (how == 0) { gp_Trsf t; t.SetTranslation(gp_Vec(d, -d, 0)); b = BRepBuilderAPI_Transform(a, t, true).Shape(); }
      else if (how == 1) { gp_Trsf t; t.SetScale(P(0, 0, 0), 1 + d); b = BRepBuilderAPI_Transform(a, t, true).Shape(); }
      else if (how == 2) { TopExp_Explorer e(a, upto(r, 2) ? TopAbs_FACE : TopAbs_EDGE); if (!e.More()) return ""; b = e.Current(); }
      else b = kinds[upto(r, 9)](r);
      if (b.IsNull()) return ""; if (upto(r, 4) == 0) { std::string f = upto(r, 2) ? other_fault(r, b) : fault(r, b); }
      return check::brep_text(a) + "\x01" + check::brep_text(b); } catch (Standard_Failure &) { return ""; } });
    size_t at = made.find('\x01'); if (at == std::string::npos || made.find("\"crash\"") != std::string::npos) continue;
    std::string t1 = made.substr(0, at), t2 = made.substr(at + 1); if (t1.size() + t2.size() > 400000) continue; double fuzz = pick(r, {0, 0, 1e-5, 1e-3});
    std::string j = "{\"name\":" + check::jstr(name) + ",\"brep\":" + check::jstr(t1) + ",\"brep2\":" + check::jstr(t2) + ",\"fuzz\":" + oracle::num(fuzz);
    std::string answers = apart([&] {
      std::string f, g; for (int op = 0; op < 6; ++op) {
        TopoDS_Shape a = check::brep_read(t1), b = check::brep_read(t2); Map m1, m2; TopExp::MapShapes(a, m1); TopExp::MapShapes(b, m2);
        BOPAlgo_ArgumentAnalyzer x; x.SetShape1(a); x.SetShape2(b); x.OperationType() = op == 5 ? BOPAlgo_UNKNOWN : (BOPAlgo_Operation)op; x.SetFuzzyValue(fuzz);
        x.ArgumentTypeMode() = x.SelfInterMode() = x.SmallEdgeMode() = x.RebuildFaceMode() = x.MergeVertexMode() = x.MergeEdgeMode() = x.ContinuityMode() = x.CurveOnSurfaceMode() = true; x.Perform();
        f += (op ? "," : "") + found_in(x.GetCheckResult(), m1, m2);
        BRepAlgoAPI_Check c(a, b, op == 5 ? BOPAlgo_UNKNOWN : (BOPAlgo_Operation)op, true, op == 0); g += (op ? "," : "") + found_in(c.Result(), m1, m2); }
      return ",\"found\":[" + f + "],\"api\":[" + g + "]}"; });
    out.case_(j + answers);
  }
  return 0;
}

int main(int argc, char **argv) {
  out.begin("checks_again");
  if (argc == 4 && !strcmp(argv[1], "two")) { two_bodies(std::atoi(argv[2]), std::atoi(argv[3])); out.end(); return 0; }
  for (int from = 0, i = 1; i <= argc; ++i) if (i == argc || !strcmp(argv[i], ",")) { if (some_again(i - from, argv + from)) return 1; from = i; }
  out.end();
}
