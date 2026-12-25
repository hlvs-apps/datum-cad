// BRepOffsetAPI_MakeFilling on inputs that brepfill_filling.cpp does not have. The lines are the same.
// Kinds: 0 to 2 a face of a design taken away (plates with bores and bosses, rounded housings, crossed cylinders, lofts,
// tori, whole spheres), moved, mirrored, scaled from 1e-3 to 1e4, with its inner wires as constraints; 3 the same with an
// initial face; 4 closed outlines of many Bezier arcs, as of letters; 5 faces cut out of a thread; 6 contours that are
// flat, thin, crossing, doubled, on one line, or of one or two edges; 7 initial faces of every kind, closed ones too, with
// curves over their seams and poles; 8 settings at their ends.
#define FILLING_NO_MAIN
#include "brepfill_filling.cpp"
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GeomAPI_PointsToBSpline.hxx>
#include <GeomAPI_PointsToBSplineSurface.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_OffsetSurface.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_SurfaceOfLinearExtrusion.hxx>
#include <Geom_SurfaceOfRevolution.hxx>
#include <Geom_ToroidalSurface.hxx>

static TopoDS_Shape filletSome(const TopoDS_Shape &x, double q, int one, int of) {
  BRepFilletAPI_MakeFillet f(x);
  TopTools_IndexedMapOfShape es;
  TopExp::MapShapes(x, TopAbs_EDGE, es);
  for (int i = 1; i <= es.Extent(); ++i) if (i % of == one % of && !BRep_Tool::Degenerated(TopoDS::Edge(es(i)))) f.Add(q, TopoDS::Edge(es(i)));
  try { f.Build(); if (f.IsDone()) return f.Shape(); } catch (const Standard_Failure &) {}
  return x;
}

static TopoDS_Shape cyl(double x, double y, double z, const gp_Dir &d, double r, double h) { return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, y, z), d), r, h).Shape(); }

static TopoDS_Shape design(oracle::Rng &r) {
  double a = r.uniform(20, 60), b = r.uniform(20, 60), c = r.uniform(4, 20);
  TopoDS_Shape s = BRepPrimAPI_MakeBox(a, b, c).Shape();
  switch (r.next() % 9) {
    case 0: {  // a plate with bores, one of them over the border
      int n = 1 + (int)(r.next() % 4);
      for (int i = 0; i < n; ++i) s = BRepAlgoAPI_Cut(s, cyl(r.uniform(0, a), r.uniform(0.1, 0.9) * b, -1, gp_Dir(0, 0, 1), r.uniform(1, 5), c + 2)).Shape();
      return s;
    }
    case 1: return filletSome(s, r.uniform(0.05, 0.3) * c, 0, 1);  // a rounded housing: corners of spheres
    case 2: {  // a boss with a rounded foot
      double q = r.uniform(2, 5);
      s = BRepAlgoAPI_Fuse(s, cyl(a / 2, b / 2, c / 2, gp_Dir(0, 0, 1), q, c)).Shape();
      return filletSome(s, r.uniform(0.2, 1), (int)(r.next() % 3), 3);
    }
    case 3: {  // crossed cylinders: edges of splines
      TopoDS_Shape x = cyl(0, 0, -a, gp_Dir(0, 0, 1), c, 2 * a), y = cyl(-b, r.uniform(0, 0.5) * c, r.uniform(-1, 1), gp_Dir(1, 0, r.uniform(0, 0.4)), c * r.uniform(0.3, 0.9), 2 * b);
      return r.next() % 2 ? BRepAlgoAPI_Fuse(x, y).Shape() : BRepAlgoAPI_Cut(x, y).Shape();
    }
    case 4: {  // a loft
      BRepOffsetAPI_ThruSections t(Standard_True, r.next() % 2);
      for (int k = 0; k < 3; ++k) {
        BRepBuilderAPI_MakePolygon p;
        for (int i = 0; i < 4; ++i) { double w = M_PI / 2 * i + r.uniform(-0.2, 0.2) + 0.2 * k; p.Add(gp_Pnt(c * std::cos(w), c * std::sin(w), k * c)); }
        p.Close();
        t.AddWire(p.Wire());
      }
      return t.Shape();
    }
    case 5: {  // a torus cut by a box
      TopoDS_Shape t = BRepPrimAPI_MakeTorus(c, c * r.uniform(0.2, 0.7)).Shape();
      return BRepAlgoAPI_Cut(t, BRepPrimAPI_MakeBox(gp_Pnt(r.uniform(-0.5, 0.5) * c, r.uniform(-0.5, 0.5) * c, r.uniform(-0.3, 0.1) * c), 9 * c, 9 * c, 9 * c).Shape()).Shape();
    }
    case 6: {  // a sphere with a flat side or with bores
      TopoDS_Shape t = BRepPrimAPI_MakeSphere(c).Shape();
      if (r.next() % 2) return BRepAlgoAPI_Cut(t, cyl(r.uniform(-0.3, 0.3) * c, 0, -2 * c, gp_Dir(r.uniform(-0.3, 0.3), 0, 1), 0.3 * c, 5 * c)).Shape();
      return BRepAlgoAPI_Common(t, BRepPrimAPI_MakeBox(gp_Pnt(-0.7 * c, -0.8 * c, -0.5 * c), 1.3 * c, 1.7 * c, 1.2 * c).Shape()).Shape();
    }
    case 7: {  // ribs on a plate
      for (int i = 0; i < 3; ++i) s = BRepAlgoAPI_Fuse(s, BRepPrimAPI_MakeBox(gp_Pnt(a * (0.2 + 0.25 * i), r.uniform(0, 0.2) * b, c * 0.9), 2, b * 0.7, r.uniform(2, 9)).Shape()).Shape();
      return filletSome(s, 0.4, (int)(r.next() % 4), 4);
    }
    default: {  // a body of revolution of a spline
      NCollection_Array1<gp_Pnt> p(1, 5);
      for (int i = 0; i < 5; ++i) p(i + 1) = gp_Pnt(c * r.uniform(0.5, 1.5), 0, i * c * 0.5);
      TopoDS_Edge e = BRepBuilderAPI_MakeEdge(GeomAPI_PointsToBSpline(p).Curve());
      BRepBuilderAPI_MakePolygon q(p(5), gp_Pnt(0, 0, p(5).Z()), gp_Pnt(0, 0, 0), p(1));
      BRepBuilderAPI_MakeWire w(e);
      w.Add(q.Wire());
      return BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeFace(w.Wire()).Shape(), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), r.next() % 2 ? 2 * M_PI : r.uniform(0.4, 5)).Shape();
    }
  }
}

/// Moves, turns, mirrors and scales a body: as a location, or with new geometry.
static TopoDS_Shape place(oracle::Rng &r, TopoDS_Shape s) {
  if (r.next() % 3 == 0) {
    gp_Trsf m;
    m.SetMirror(gp_Ax2(gp_Pnt(r.uniform(-9, 9), 0, 1), gp_Dir(r.uniform(-1, 1), r.uniform(-1, 1), 1)));
    s = BRepBuilderAPI_Transform(s, m, r.next() % 2).Shape();
  }
  if (r.next() % 3 == 0) {
    gp_Trsf m;
    m.SetScale(gp_Pnt(0, 0, 0), std::pow(10., r.uniform(-4, 3)));
    s = BRepBuilderAPI_Transform(s, m, true).Shape();
  }
  if (r.next() % 2) s.Move(TopLoc_Location(ba::rigid(r)));
  if (r.next() % 4 == 0) s.Reverse();
  return s;
}

/// Adds the wires of `gone` with the faces beside them.
static bool rim(oracle::Rng &r, In &in, const TopoDS_Shape &s, const TopoDS_Face &gone) {
  NCollection_IndexedDataMap<TopoDS_Shape, NCollection_List<TopoDS_Shape>, TopTools_ShapeMapHasher> anc;
  TopExp::MapShapesAndAncestors(s, TopAbs_EDGE, TopAbs_FACE, anc);
  int same = (int)(r.next() % 4), wire = 0, n = 0;
  TopoDS_Wire outer = BRepTools::OuterWire(gone);
  std::vector<TopoDS_Wire> ws;
  if (!outer.IsNull()) ws.push_back(outer);
  for (TopExp_Explorer w(gone, TopAbs_WIRE); w.More(); w.Next()) if (!w.Current().IsSame(outer)) ws.push_back(TopoDS::Wire(w.Current()));
  bool innerToo = r.next() % 2, degen = r.next() % 6 == 0;
  for (const TopoDS_Wire &w : ws) {
    bool bound = wire++ == 0;
    if (!bound && !innerToo) break;
    for (TopExp_Explorer e(w, TopAbs_EDGE); e.More(); e.Next()) {
      const TopoDS_Edge &E = TopoDS::Edge(e.Current());
      if (BRep_Tool::Degenerated(E) && !degen) continue;
      if (++n > 24) return true;
      TopoDS_Face side;
      if (anc.Contains(E)) for (const TopoDS_Shape &f : anc.FindFromKey(E)) if (!f.IsSame(gone)) side = TopoDS::Face(f);
      int o = same == 0 ? 0 : same == 1 ? 1 : order(r, same == 2 ? 5 : 7);
      if (side.IsNull()) {
        // A seam: the same edge twice, on the lost face or alone.
        if (r.next() % 2) in.ops.push_back({0, (double)in.add(E), 0, (double)bound});
        else in.ops.push_back({1, (double)in.add(E), (double)in.add(gone), (double)o, (double)bound});
      } else if (r.next() % 9 == 0) in.ops.push_back({2, (double)in.add(side), (double)o});
      else if (r.next() % 9 == 0) in.ops.push_back({0, (double)in.add(E), (double)o, (double)bound});
      else in.ops.push_back({1, (double)in.add(E), (double)in.add(side), (double)o, (double)bound});
    }
  }
  return n > 0;
}

static void lostFace(oracle::Rng &r, In &in, bool init) {
  for (int tries = 0; tries < 5; ++tries) {
    TopoDS_Shape s;
    try { s = place(r, design(r)); } catch (const Standard_Failure &) { continue; }
    TopTools_IndexedMapOfShape faces;
    TopExp::MapShapes(s, TopAbs_FACE, faces);
    if (faces.IsEmpty()) continue;
    TopoDS_Face gone = TopoDS::Face(faces(1 + (int)(r.next() % faces.Extent())));
    in.add(s);
    if (init) in.ops.push_back({5, (double)in.add(gone)});
    if (!rim(r, in, s, gone)) { in = In(); continue; }
    if (r.next() % 4 == 0) {
      double u0, u1, v0, v1;
      BRepTools::UVBounds(gone, u0, u1, v0, v1);
      double u = r.uniform(u0, u1), v = r.uniform(v0, v1);
      if (r.next() % 2) in.ops.push_back({4, u, v, (double)in.add(gone), (double)order(r, 7)});
      else { gp_Pnt p = BRepAdaptor_Surface(gone, false).Value(u, v); in.ops.push_back({3, p.X(), p.Y(), p.Z()}); }
    }
    return;
  }
}

static void addEdges(oracle::Rng &r, In &in, const std::vector<TopoDS_Edge> &es) {
  for (const TopoDS_Edge &e : es) in.ops.push_back({0, (double)in.add(r.next() % 3 ? e : TopoDS::Edge(e.Reversed())), 0, 1});
}

/// A flat or slightly bent closed outline of lines, arcs and Bezier curves with common vertices.
static void letter(oracle::Rng &r, In &in) {
  int n = 5 + (int)(r.next() % 18);
  double size = std::pow(10., r.uniform(-1, 2)), bent = r.next() % 2 ? 0 : 0.05;
  std::vector<TopoDS_Vertex> v;
  gp_Trsf t = ba::rigid(r);
  auto at = [&](double k) {
    double w = 2 * M_PI * k / n, q = size * (1 + 0.35 * std::sin(3 * w) + 0.1 * r.uniform(-1, 1));
    return gp_Pnt(q * std::cos(w), q * std::sin(w), bent * size * r.uniform(-1, 1)).Transformed(t);
  };
  for (int i = 0; i < n; ++i) v.push_back(BRepBuilderAPI_MakeVertex(at(i)));
  std::vector<TopoDS_Edge> es;
  for (int i = 0; i < n; ++i) {
    TopoDS_Vertex a = v[i], b = v[(i + 1) % n];
    int kind = (int)(r.next() % 3);
    gp_Pnt pa = BRep_Tool::Pnt(a), pb = BRep_Tool::Pnt(b);
    TopoDS_Edge e;
    if (kind == 0) e = BRepBuilderAPI_MakeEdge(a, b);
    else {
      int np = kind == 1 ? 3 : 4;
      NCollection_Array1<gp_Pnt> p(1, np);
      p(1) = pa; p(np) = pb;
      for (int k = 2; k < np; ++k) p(k) = at(i + (k - 1.) / (np - 1));
      e = BRepBuilderAPI_MakeEdge(new Geom_BezierCurve(p), a, b);
    }
    if (!e.IsNull()) es.push_back(e);
  }
  if (r.next() % 2) for (size_t i = es.size(); i > 1; --i) std::swap(es[i - 1], es[r.next() % i]);
  addEdges(r, in, es);
}

/// A piece of a thread's flank or root, bounded by two helices and two straight lines, all on a cylinder or a cone; the
/// edges have only their curve on the surface, or one in space too.
static void thread(oracle::Rng &r, In &in) {
  double rad = r.uniform(1, 10), pitch = r.uniform(0.2, 3), turn = r.uniform(0.3, 7), h = pitch * r.uniform(0.2, 0.9);
  gp_Ax3 ax(gp_Pnt(r.uniform(-5, 5), 0, 0), gp_Dir(r.uniform(-1, 1), 0, 1));
  bool cone = r.next() % 2;
  auto surf = [&](double q) -> occ::handle<Geom_Surface> { if (cone) return new Geom_ConicalSurface(ax, r.uniform(-0.3, 0.3) + 0.4, q); return new Geom_CylindricalSurface(ax, q); };
  occ::handle<Geom_Surface> s = surf(rad);
  double u0 = r.uniform(0, 6), slope = pitch / (2 * M_PI);
  gp_Pnt2d p[4] = {gp_Pnt2d(u0, 0), gp_Pnt2d(u0 + turn, slope * turn), gp_Pnt2d(u0 + turn, slope * turn + h), gp_Pnt2d(u0, h)};
  BRep_Builder B;
  TopoDS_Face f;
  B.MakeFace(f, s, 1e-7);
  B.NaturalRestriction(f, true);
  TopoDS_Vertex v[4];
  for (int i = 0; i < 4; ++i) B.MakeVertex(v[i], s->Value(p[i].X(), p[i].Y()), 1e-7);
  bool with3d = r.next() % 2;
  int o = order(r, 7);
  for (int i = 0; i < 4; ++i) {
    gpl::Side d;
    gpl::line2d(d, p[i], p[(i + 1) % 4]);
    TopoDS_Edge e;
    B.MakeEdge(e);
    B.UpdateEdge(e, d.c2d, f, 1e-7);
    B.Range(e, d.f, d.l);
    B.Add(e, v[i].Oriented(TopAbs_FORWARD));
    B.Add(e, v[(i + 1) % 4].Oriented(TopAbs_REVERSED));
    if (with3d) BRepLib::BuildCurves3d(e);
    if (r.next() % 3 == 0) in.ops.push_back({0, (double)in.add(e), (double)(with3d ? 0 : o), 1});
    else in.ops.push_back({1, (double)in.add(e), (double)in.add(f), (double)o, 1});
  }
  if (r.next() % 4 == 0) in.ops.insert(in.ops.begin(), {5, (double)in.add(f)});
}

static TopoDS_Edge seg(const gp_Pnt &a, const gp_Pnt &b) { return BRepBuilderAPI_MakeEdge(a, b); }

static void odd(oracle::Rng &r, In &in) {
  std::vector<TopoDS_Edge> es;
  double q = std::pow(10., r.uniform(-2, 3));
  gp_Trsf t = ba::rigid(r);
  auto P = [&](double x, double y, double z) { return gp_Pnt(q * x, q * y, q * z).Transformed(t); };
  switch (r.next() % 10) {
    case 0: es = {seg(P(0, 0, 0), P(1, 0, 0)), seg(P(1, 0, 0), P(1, 1, 0)), seg(P(1, 1, 0), P(0, 1, 0)), seg(P(0, 1, 0), P(0, 0, 0))}; break;
    case 1: { double w = std::pow(10., r.uniform(-6, -2)); es = {seg(P(0, 0, 0), P(1, 0, 0)), seg(P(1, 0, 0), P(1, w, 0)), seg(P(1, w, 0), P(0, w, 0)), seg(P(0, w, 0), P(0, 0, 0))}; break; }
    case 2: es = {seg(P(0, 0, 0), P(1, 1, 0)), seg(P(1, 1, 0), P(1, 0, 0)), seg(P(1, 0, 0), P(0, 1, 0)), seg(P(0, 1, 0), P(0, 0, 0))}; break;
    case 3: { TopoDS_Edge e = seg(P(0, 0, 0), P(1, 0, 0)); es = {e, e, seg(P(1, 0, 0), P(0, 1, 0)), seg(P(0, 1, 0), P(0, 0, 0))}; break; }
    case 4: es = {seg(P(0, 0, 0), P(1, 0, 0)), seg(P(1, 0, 0), P(2, 0, 0)), seg(P(2, 0, 0), P(0, 0, 0))}; break;
    case 5: es = {BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(P(0, 0, 0), gp_Dir(1, 2, 3)), q))}; break;
    case 6: {
      occ::handle<Geom_TrimmedCurve> a = GC_MakeArcOfCircle(P(1, 0, 0), P(0, 1, r.uniform(-0.5, 0.5)), P(-1, 0, 0)).Value(), b = GC_MakeArcOfCircle(P(-1, 0, 0), P(0, -1, r.uniform(-0.5, 0.5)), P(1, 0, 0)).Value();
      es = {BRepBuilderAPI_MakeEdge(a), BRepBuilderAPI_MakeEdge(b)};
      break;
    }
    case 7: es = {seg(P(0, 0, 0), P(1, 0, 0))}; break;
    case 8: es = {seg(P(0, 0, 0), P(1, 0, 0)), seg(P(1, 0, 0), P(1, 0, 1)), seg(P(1, 0, 1), P(1, 1, 1)), seg(P(1, 1, 1), P(0, 1, 1)), seg(P(0, 1, 1), P(0, 1, 0)), seg(P(0, 1, 0), P(0, 0, 0))}; break;
    default: {
      // Two wires that do not touch.
      es = {seg(P(0, 0, 0), P(1, 0, 0)), seg(P(1, 0, 0), P(0, 1, 0)), seg(P(0, 1, 0), P(0, 0, 0)), seg(P(3, 0, 0), P(4, 0, 0)), seg(P(4, 0, 0), P(3, 1, 0)), seg(P(3, 1, 0), P(3, 0, 0))};
    }
  }
  addEdges(r, in, es);
  for (int k = (int)(r.next() % 4); k > 0; --k) {
    gp_Pnt p = P(r.uniform(0, 0.5), r.uniform(0, 0.5), r.uniform(-0.3, 0.3));
    for (int twice = r.next() % 5 == 0; twice >= 0; --twice) in.ops.push_back({3, p.X(), p.Y(), p.Z()});
  }
  if (r.next() % 5 == 0) in.ops.push_back({0, (double)in.add(seg(P(0.1, 0.1, 0), P(0.6, 0.4, 0.1))), 0, 0});
}

static occ::handle<Geom_Surface> anySurface(oracle::Rng &r, double q) {
  gp_Ax3 ax(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1));
  if (r.next() % 3 == 0) ax.YReverse();
  switch (r.next() % 9) {
    case 0: return new Geom_CylindricalSurface(ax, q);
    case 1: return new Geom_SphericalSurface(ax, q);
    case 2: return new Geom_ToroidalSurface(ax, 2 * q, 0.7 * q);
    case 3: return new Geom_ConicalSurface(ax, 0.4, q);
    case 4: case 5: {
      NCollection_Array1<gp_Pnt> p(1, 5);
      for (int i = 0; i < 5; ++i) p(i + 1) = gp_Pnt(q * r.uniform(0.8, 1.2), 0, q * (i - 2) * 0.6);
      occ::handle<Geom_Curve> c = GeomAPI_PointsToBSpline(p).Curve();
      if (r.next() % 2) return new Geom_SurfaceOfRevolution(c, gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)));
      return new Geom_SurfaceOfLinearExtrusion(c, gp_Dir(0.2, 1, 0.1));
    }
    case 6: return new Geom_OffsetSurface(new Geom_CylindricalSurface(ax, q), 0.2 * q);
    case 7: return new Geom_RectangularTrimmedSurface(new Geom_CylindricalSurface(ax, q), 0.5, r.uniform(2, 6.5), -2 * q, 2 * q);
    default: {
      NCollection_Array2<gp_Pnt> p(1, 5, 1, 5);
      for (int i = 0; i < 5; ++i) for (int j = 0; j < 5; ++j) p(i + 1, j + 1) = gp_Pnt(q * (i - 2) * 0.6, q * (j - 2) * 0.6, q * 0.2 * r.uniform(-1, 1));
      return GeomAPI_PointsToBSplineSurface(p).Surface();
    }
  }
}

/// A contour near a surface that is given as the initial one.
static void onSurface(oracle::Rng &r, In &in) {
  double q = std::pow(10., r.uniform(-1, 2));
  occ::handle<Geom_Surface> s = anySurface(r, q);
  double u0, u1, v0, v1;
  s->Bounds(u0, u1, v0, v1);
  auto cut = [&](double &a, double &b) { if (a < -1e5) a = -q; if (b > 1e5) b = q; };
  cut(u0, u1); cut(v0, v1);
  bool up = s->IsUPeriodic();
  // The middle lies on the seam, at a border or pole, or anywhere.
  double um = r.next() % 3 == 0 ? u0 : r.uniform(u0, u1), vm = r.next() % 5 == 0 ? v1 : r.uniform(0.7 * v0 + 0.3 * v1, 0.3 * v0 + 0.7 * v1);
  double du = r.uniform(0.05, 0.4) * (u1 - u0), dv = r.uniform(0.05, 0.25) * (v1 - v0);
  int n = 3 + (int)(r.next() % 4);
  std::vector<gp_Pnt> p;
  double off = r.next() % 3 ? 0 : 0.05 * q;
  auto at = [&](double k) {
    double w = 2 * M_PI * k / n, u = um + du * std::cos(w), v = std::min(std::max(vm + dv * std::sin(w), v0), v1);
    if (!up) u = std::min(std::max(u, u0), u1);
    return gpl::jitter(r, s->Value(u, v), off);
  };
  BRep_Builder B;
  TopoDS_Face f;
  B.MakeFace(f, s, 1e-7);
  B.NaturalRestriction(f, true);
  in.ops.push_back({5, (double)in.add(f)});
  for (int i = 0; i < n; ++i) p.push_back(at(i));
  for (int i = 0; i < n; ++i) {
    NCollection_Array1<gp_Pnt> x(1, 5);
    x(1) = p[i]; x(5) = p[(i + 1) % n];
    for (int k = 1; k < 4; ++k) x(k + 1) = at(i + k / 4.);
    TopoDS_Edge e = BRepBuilderAPI_MakeEdge(GeomAPI_PointsToBSpline(x).Curve());
    in.ops.push_back({0, (double)in.add(e), 0, 1});
  }
  if (r.next() % 3 == 0) { gp_Pnt m = at(0.3); in.ops.push_back({3, m.X(), m.Y(), m.Z()}); }
}

static std::string check(int c, bool build) {
  oracle::Rng r(0xc4ec4 + 104729 * (uint64_t)c);
  int kind = c % 9;
  In in;
  gpl::V set;
  try {
    if (kind <= 2) lostFace(r, in, false);
    else if (kind == 3) lostFace(r, in, true);
    else if (kind == 4) letter(r, in);
    else if (kind == 5) thread(r, in);
    else if (kind == 6) odd(r, in);
    else if (kind == 7) onSurface(r, in);
    else {
      if (r.next() % 2) lostFace(r, in, r.next() % 2); else strips(r, in, r.next() % 2, r.next() % 2, false);
      const double degrees[] = {1, 2, 3, 4, 5, 6, 9, 10}, npc[] = {0, 1, 2, 3, 10, 30, 60}, nit[] = {0, 1, 2, 4, 6}, tol[] = {0, 1e-9, 1e-7, 1e-5, 1e-3, 0.1, 10}, deg[] = {1, 2, 3, 5, 8, 12, 14, 17, 25}, seg[] = {0, 1, 2, 9, 40, 200};
      set = {3, 15, 2, 1e-5, 1e-4, 0.01, 0.1, 8, 9};
      for (int k = 1 + (int)(r.next() % 3); k > 0; --k) switch (r.next() % 7) {
        case 0: set[0] = degrees[r.next() % 8]; break;
        case 1: set[1] = npc[r.next() % 7]; break;
        case 2: set[2] = nit[r.next() % 5]; break;
        case 3: set[3] = tol[r.next() % 7]; break;
        case 4: set[4] = tol[r.next() % 7]; break;
        case 5: set[7] = deg[r.next() % 9]; break;
        default: set[8] = seg[r.next() % 6];
      }
    }
  } catch (const Standard_Failure &e) { if (std::getenv("GPL_TIME")) std::fprintf(stderr, "case %d: no input, %s\n", c, e.what()); return ""; }
  if (in.ops.empty()) return "";
  return finish(r, c, kind, in, build, set.empty() ? nullptr : &set);
}

int main(int argc, char **argv) { gpl::cases(argc > 1 ? std::atoi(argv[1]) : 270, argc > 2 ? std::atoi(argv[2]) : -1, [](int c) { return check(c, true); }, [](int c) { return check(c, false); }); }
