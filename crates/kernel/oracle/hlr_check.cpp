// Random and awkward drawings: hlr_check <family> <first seed> <last seed> [full|bodies]. One case on a line for each
// seed: the bodies as text, the view, and for every kind of line the number of edges and a sum over the text of the
// compound; with `full` the texts themselves, with `bodies` no drawing. OCCT crashes or does not end on some seeds, so run
// a few at a time. Families: plate housing solids splines sheets moved prims sweeps odd offsets parallels known groups, mesh
// and meshes for HLRBRep_PolyAlgo, design ramp sized touching lines seams (hlr_designs.hxx), file:<path> for a .brep file and
// parts:<path> for its solids as bodies of their own. at:<path> draws given bodies from given views, line <seed> (from 0)
// of a file with a name, the number of iso lines, the focus (0: none), the direction, the X axis, the origin, the scale
// and .brep files.
// The goldens hlr_check, hlr_check_few, hlr_check_faults and hlr_check_faulty hold cases of all of them, hlr_known the
// seeds 1 to 320 of known and hlr_known_few 39 91 134 156 190 193 277 of them, hlr_check_parallels those of the seeds 1 to
// 400 of parallels that have a parallel on a flat face, hlr_check_parallels_few some of these, and hlr_check_lost_outline
// seed 330. hlr_check_designs and hlr_check_designs_few hold cases of the families of hlr_designs.hxx, hlr_mesh_truth
// some of its seams with `full`.
#include "hlr_common.hxx"
#include <BRepAdaptor_Curve.hxx>
#include <BRepBuilderAPI_GTransform.hxx>
#include <BRepBuilderAPI_NurbsConvert.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepLib.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepOffsetAPI_MakeOffset.hxx>
#include <BRepOffsetAPI_MakePipeShell.hxx>
#include <BRepOffsetAPI_MakeThickSolid.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <Geom2d_Line.hxx>
#include <Geom2d_OffsetCurve.hxx>
#include <GeomAPI.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_BezierSurface.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Hyperbola.hxx>
#include <Geom_OffsetSurface.hxx>
#include <Geom_Parabola.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_SurfaceOfLinearExtrusion.hxx>
#include <Geom_SurfaceOfRevolution.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <GeomAPI_PointsToBSplineSurface.hxx>
#include <HLRAppli_ReflectLines.hxx>
#include <HLRBRep_Algo.hxx>
#include <HLRBRep_Data.hxx>
#include <HLRBRep_HLRToShape.hxx>
#include <HLRBRep_PolyAlgo.hxx>
#include <HLRBRep_PolyHLRToShape.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <Geom_Circle.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_OffsetCurve.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <cstring>
#include <fstream>
#include <functional>
#include <optional>
using namespace oracle;

namespace {
struct Rnd : Rng {
  using Rng::Rng;
  double u(double a, double b) { return uniform(a, b); }
  int i(int a, int b) { return a + int(next() % uint64_t(b - a + 1)); }
  bool one_in(int n) { return i(1, n) == 1; }
  // A number on a coarse grid: faces and axes then lie on each other often.
  double g(double a, double b, double step = 0.5) { return a + step * i(0, int((b - a) / step + 0.5)); }
  gp_Dir dir() {
    for (;;) {
      gp_Vec v(u(-1, 1), u(-1, 1), u(-1, 1));
      if (v.Magnitude() > 0.1 && v.Magnitude() < 1) return gp_Dir(v);
    }
  }
  gp_Dir axis() {
    switch (i(0, 5)) { case 0: return gp_Dir(1, 0, 0); case 1: return gp_Dir(0, 1, 0); case 2: return gp_Dir(0, 0, 1);
                       case 3: return gp_Dir(-1, 0, 0); case 4: return gp_Dir(0, -1, 0); default: return gp_Dir(0, 0, -1); }
  }
};
TopoDS_Shape cyl(gp_Pnt p, gp_Dir d, double r, double h) { return BRepPrimAPI_MakeCylinder(gp_Ax2(p, d), r, h); }
TopoDS_Shape cone(gp_Pnt p, gp_Dir d, double r1, double r2, double h) { return BRepPrimAPI_MakeCone(gp_Ax2(p, d), r1, r2, h); }
TopoDS_Shape block(double x, double y, double z, double dx, double dy, double dz) { return BRepPrimAPI_MakeBox(gp_Pnt(x, y, z), dx, dy, dz); }
TopoDS_Shape cut(const TopoDS_Shape& a, const TopoDS_Shape& b) { return BRepAlgoAPI_Cut(a, b); }
TopoDS_Shape fuse(const TopoDS_Shape& a, const TopoDS_Shape& b) { return BRepAlgoAPI_Fuse(a, b); }
TopoDS_Shape common(const TopoDS_Shape& a, const TopoDS_Shape& b) { return BRepAlgoAPI_Common(a, b); }
TopoDS_Shape unify(const TopoDS_Shape& s) { ShapeUpgrade_UnifySameDomain u(s, true, true, false); u.Build(); return u.Shape(); }
const gp_Dir Z(0, 0, 1);

// Rounds some of the edges; the shape as it was when that fails.
TopoDS_Shape round_some(Rnd& r, const TopoDS_Shape& s, double rad, int one_in, bool vertical) {
  try {
    BRepFilletAPI_MakeFillet f(s);
    NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> m;
    TopExp::MapShapes(s, TopAbs_EDGE, m);
    int n = 0;
    for (int i = 1; i <= m.Extent(); i++) {
      const TopoDS_Edge e = TopoDS::Edge(m(i));
      if (BRep_Tool::Degenerated(e)) continue;
      BRepAdaptor_Curve c(e);
      if (vertical && !(c.GetType() == GeomAbs_Line && c.Line().Direction().IsParallel(Z, 1e-6))) continue;
      if (r.one_in(one_in)) { f.Add(rad, e); n++; }
    }
    if (!n) return s;
    f.Build();
    if (f.IsDone() && !f.Shape().IsNull()) return f.Shape();
  } catch (const Standard_Failure&) {}
  return s;
}

TopoDS_Shape plate(Rnd& r) {
  const double w = r.g(20, 60), d = r.g(15, 40), t = r.g(2, 8);
  TopoDS_Shape s = block(-w / 2, -d / 2, 0, w, d, t);
  if (r.one_in(2)) s = round_some(r, s, r.g(1, 5), 1, true);
  const int bosses = r.i(0, 3), holes = r.i(1, 5), ribs = r.i(0, 2);
  for (int k = 0; k < ribs; k++) {
    const double rt = r.g(1, 3), h = r.g(2, 10);
    s = r.one_in(2) ? fuse(s, block(-w / 2, r.g(-d / 2, d / 2 - rt), t, w, rt, h)) : fuse(s, block(r.g(-w / 2, w / 2 - rt), -d / 2, t, rt, d, h));
  }
  for (int k = 0; k < bosses; k++) {
    const double rad = r.g(1.5, 5), h = r.g(2, 12), x = r.g(-w / 2 + rad, w / 2 - rad), y = r.g(-d / 2 + rad, d / 2 - rad);
    s = fuse(s, r.one_in(3) ? cone(gp_Pnt(x, y, t), Z, rad, rad * 0.6, h) : cyl(gp_Pnt(x, y, t), Z, rad, h));
    if (r.one_in(2)) s = cut(s, cyl(gp_Pnt(x, y, r.one_in(2) ? -1 : t), Z, rad / 2, h + t + 2));
  }
  for (int k = 0; k < holes; k++) {
    const double rad = r.g(0.5, 4), x = r.g(-w / 2, w / 2), y = r.g(-d / 2, d / 2);
    switch (r.i(0, 4)) {
      case 0: s = cut(s, cyl(gp_Pnt(x, y, -1), Z, rad, t + 30)); break;
      case 1: s = cut(s, fuse(cyl(gp_Pnt(x, y, -1), Z, rad, t + 2), cyl(gp_Pnt(x, y, t / 2), Z, rad * 1.7, t))); break;
      case 2: s = cut(s, fuse(cyl(gp_Pnt(x, y, -1), Z, rad, t + 2), cone(gp_Pnt(x, y, t - rad), Z, rad, rad * 2, rad))); break;
      case 3: s = cut(s, fuse(fuse(cyl(gp_Pnt(x, y, -1), Z, rad, t + 2), cyl(gp_Pnt(x + 6, y, -1), Z, rad, t + 2)), block(x, y - rad, -1, 6, 2 * rad, t + 2))); break;
      default: s = cut(s, cyl(gp_Pnt(x, -d / 2 - 1, t / 2), gp_Dir(0, 1, 0), r.one_in(4) ? t / 2 : t / 4, r.g(3, d + 2))); break;
    }
  }
  if (r.one_in(2)) s = unify(s);
  if (r.one_in(4)) s = round_some(r, s, 0.3, 4, false);
  return s;
}

TopoDS_Shape housing(Rnd& r) {
  const double w = r.g(20, 40), d = r.g(15, 30), h = r.g(8, 25), rad = r.g(1, 5), wall = r.g(0.5, 1.5, 0.25);
  TopoDS_Shape s = round_some(r, block(0, 0, 0, w, d, h), rad, 1, true);
  if (r.one_in(3)) {
    BRepFilletAPI_MakeFillet f(s);
    for (TopExp_Explorer e(s, TopAbs_EDGE); e.More(); e.Next()) {
      BRepAdaptor_Curve c(TopoDS::Edge(e.Current()));
      if (c.Value(c.FirstParameter()).Z() < 1e-6 && c.Value(c.LastParameter()).Z() < 1e-6) f.Add(rad * 0.5, TopoDS::Edge(e.Current()));
    }
    f.Build();
    if (f.IsDone()) s = f.Shape();
  }
  try {
    NCollection_List<TopoDS_Shape> open;
    for (TopExp_Explorer f(s, TopAbs_FACE); f.More(); f.Next()) {
      BRepAdaptor_Surface a(TopoDS::Face(f.Current()));
      if (a.GetType() == GeomAbs_Plane && a.Plane().Location().Z() > h - 1e-6 && a.Plane().Axis().Direction().IsParallel(Z, 1e-6)) open.Append(f.Current());
    }
    BRepOffsetAPI_MakeThickSolid t;
    t.MakeThickSolidByJoin(s, open, -wall, 1e-3);
    if (t.IsDone()) s = t.Shape();
  } catch (const Standard_Failure&) {}
  for (int k = r.i(0, 2); k > 0; k--) {
    const double x = r.g(4, w - 4), y = r.g(4, d - 4);
    s = fuse(s, cyl(gp_Pnt(x, y, wall / 2), Z, 2, h * 0.6));
    s = cut(s, cyl(gp_Pnt(x, y, wall), Z, 1, h));
  }
  for (int k = r.i(0, 2); k > 0; k--) s = cut(s, cyl(gp_Pnt(r.g(5, w - 5), -1, h / 2), gp_Dir(0, 1, 0), r.g(1, 3), r.one_in(2) ? 5 : d + 2));
  if (r.one_in(3)) s = cut(s, block(w / 2, -1, h * 0.7, w, d + 2, h));
  return s;
}

TopoDS_Shape prim(Rnd& r) {
  const gp_Pnt p(r.g(-6, 6), r.g(-6, 6), r.g(-6, 6));
  const gp_Dir d = r.one_in(3) ? r.dir() : r.axis();
  switch (r.i(0, 6)) {
    case 0: case 1: return block(p.X(), p.Y(), p.Z(), r.g(2, 10), r.g(2, 10), r.g(2, 10));
    case 2: case 3: return cyl(p, d, r.g(1, 5), r.g(2, 14));
    case 4: return r.one_in(2) ? cone(p, d, r.g(1, 5), 0, r.g(2, 10)) : cone(p, d, r.g(1, 3), r.g(3.5, 6), r.g(2, 10));
    case 5: return BRepPrimAPI_MakeSphere(gp_Ax2(p, d), r.g(2, 6));
    default: { const double b = r.g(1, 2.5); return BRepPrimAPI_MakeTorus(gp_Ax2(p, d), b + r.g(0.5, 4), b); }
  }
}
TopoDS_Shape solids(Rnd& r) {
  TopoDS_Shape s = prim(r);
  for (int k = r.i(1, 4); k > 0; k--) {
    const TopoDS_Shape t = prim(r);
    const TopoDS_Shape n = r.one_in(5) ? common(s, t) : r.one_in(2) ? fuse(s, t) : cut(s, t);
    if (!n.IsNull() && TopExp_Explorer(n, TopAbs_FACE).More()) s = n;
  }
  return r.one_in(4) ? unify(s) : s;
}

occ::handle<Geom_BSplineCurve> wavy(Rnd& r, double rx, double ry, int n, double z = 0) {
  occ::handle<NCollection_HArray1<gp_Pnt>> a = new NCollection_HArray1<gp_Pnt>(1, n);
  for (int i = 1; i <= n; i++) {
    const double t = 2 * M_PI * (i - 1) / n, k = r.u(0.6, 1.2);
    a->SetValue(i, gp_Pnt(rx * k * cos(t), ry * k * sin(t), z));
  }
  GeomAPI_Interpolate ip(a, true, 1e-7);
  ip.Perform();
  return ip.Curve();
}
TopoDS_Face face_of(const occ::handle<Geom_Curve>& c) { return BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(c)).Wire()); }

// A letter as a font has it: straight and Bezier pieces of degree 2, and a hole in it.
TopoDS_Shape letter(Rnd& r) {
  auto outline = [&](double k, bool back) {
    const double w = 6 * k, h = 8 * k, c = r.u(1.5, 3) * k;
    std::vector<gp_Pnt> p = {{-w + c, -h, 0}, {w - c, -h, 0}, {w, -h, 0}, {w, -h + c, 0}, {w, h - c, 0}, {w, h, 0}, {w - c, h, 0}, {-w + c, h, 0}, {-w, h, 0}, {-w, h - c, 0}, {-w, -h + c, 0}, {-w, -h, 0}};
    BRepBuilderAPI_MakeWire m;
    for (int i = 0; i < 12; i += 3) {
      m.Add(BRepBuilderAPI_MakeEdge(p[i], p[i + 1]));
      NCollection_Array1<gp_Pnt> q(1, 3);
      q(1) = p[i + 1]; q(2) = p[i + 2]; q(3) = p[(i + 3) % 12];
      m.Add(BRepBuilderAPI_MakeEdge(new Geom_BezierCurve(q)));
    }
    TopoDS_Wire o = m.Wire();
    if (back) o.Reverse();
    return o;
  };
  BRepBuilderAPI_MakeFace f(outline(1, false));
  if (!r.one_in(3)) f.Add(outline(0.5, true));
  return BRepPrimAPI_MakePrism(f.Face(), r.one_in(4) ? gp_Vec(1, 0.5, 2) : gp_Vec(0, 0, r.g(0.5, 6)));
}
TopoDS_Shape splines(Rnd& r) {
  switch (r.i(0, 7)) {
    case 0: return BRepPrimAPI_MakePrism(face_of(wavy(r, 10, 7, r.i(5, 12))), gp_Vec(r.g(-3, 3), r.g(-3, 3), r.g(4, 15)));
    case 1: {
      const int n = r.i(3, 7);
      occ::handle<NCollection_HArray1<gp_Pnt>> a = new NCollection_HArray1<gp_Pnt>(1, n);
      for (int i = 1; i <= n; i++) a->SetValue(i, gp_Pnt(r.u(2, 9), 0, 4 * (i - 1)));
      GeomAPI_Interpolate ip(a, false, 1e-7);
      ip.Perform();
      const gp_Pnt b = a->Value(1), e = a->Value(n);
      BRepBuilderAPI_MakeWire w;
      w.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(0, 0, b.Z()), b));
      w.Add(BRepBuilderAPI_MakeEdge(ip.Curve()));
      w.Add(BRepBuilderAPI_MakeEdge(e, gp_Pnt(0, 0, e.Z())));
      w.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(0, 0, e.Z()), gp_Pnt(0, 0, b.Z())));
      const TopoDS_Face f = BRepBuilderAPI_MakeFace(w.Wire());
      const gp_Ax1 ax(gp_Pnt(0, 0, 0), Z);
      return r.one_in(3) ? BRepPrimAPI_MakeRevol(f, ax, r.u(0.5, 5)).Shape() : BRepPrimAPI_MakeRevol(f, ax).Shape();
    }
    case 2: {
      BRepOffsetAPI_ThruSections t(true, r.one_in(3));
      const int n = r.i(2, 4), k = r.i(5, 9);
      for (int i = 0; i < n; i++) t.AddWire(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(wavy(r, r.u(4, 9), r.u(4, 9), k, 7 * i))));
      return t.Shape();
    }
    case 3: case 4: {
      const TopoDS_Shape l = letter(r);
      return r.one_in(2) ? l : r.one_in(2) ? fuse(block(-9, -10, -2, 18, 20, 2.5), l) : cut(block(-9, -10, -2, 18, 20, 3), l);
    }
    case 5: return BRepBuilderAPI_NurbsConvert(solids(r)).Shape();
    case 6: {
      const TopoDS_Shape p = BRepPrimAPI_MakePrism(face_of(wavy(r, 8, 8, r.i(5, 9))), gp_Vec(0, 0, 9));
      return r.one_in(2) ? cut(p, cyl(gp_Pnt(-20, 0, 5), gp_Dir(1, 0, 0), 3, 40)) : fuse(p, cyl(gp_Pnt(0, 0, 4), r.dir(), 2, 20));
    }
    default: {
      gp_GTrsf g;
      g.SetValue(1, 1, r.u(0.5, 2)); g.SetValue(2, 2, r.u(0.5, 2)); g.SetValue(1, 2, r.u(-0.5, 0.5));
      return BRepBuilderAPI_GTransform(prim(r), g, true).Shape();
    }
  }
}

// Faces alone and in open shells, on every kind of surface.
TopoDS_Shape sheets(Rnd& r) {
  const gp_Ax3 ax(gp_Pnt(r.g(-3, 3), 0, 0), r.one_in(2) ? Z : r.dir());
  auto trimmed = [&](const occ::handle<Geom_Surface>& s, double u1, double u2, double v1, double v2) { return TopoDS_Shape(BRepBuilderAPI_MakeFace(s, u1, u2, v1, v2, 1e-6).Face()); };
  auto patch = [&](int nu, int nv, double z) {
    NCollection_Array2<gp_Pnt> p(1, nu, 1, nv);
    for (int i = 1; i <= nu; i++)
      for (int j = 1; j <= nv; j++) p(i, j) = gp_Pnt(12.0 * (i - 1) / (nu - 1) - 6, 12.0 * (j - 1) / (nv - 1) - 6, r.u(-z, z));
    return p;
  };
  const double a = r.u(0, 3), b = a + r.u(0.5, 3.2);
  switch (r.i(0, 13)) {
    case 0: return trimmed(new Geom_CylindricalSurface(ax, 5), a, b, r.u(-4, 0), r.u(1, 9));
    case 1: return trimmed(new Geom_SphericalSurface(ax, 5), a, b, r.u(-1.5, 0), r.one_in(3) ? M_PI / 2 : r.u(0.2, 1.5));
    case 2: return trimmed(new Geom_ToroidalSurface(ax, 6, 2), a, b, r.u(0, 3), r.u(3.5, 6));
    case 3: return trimmed(new Geom_ConicalSurface(ax, 0.4, 3), a, b, r.u(-6, 0), r.u(1, 9));
    case 4: return BRepBuilderAPI_MakeFace(new Geom_BezierSurface(patch(r.i(2, 5), r.i(2, 5), 5)), 1e-6).Face();
    case 5: return BRepBuilderAPI_MakeFace(new Geom_BezierSurface(patch(2, 2, r.one_in(3) ? 0 : 4)), 1e-6).Face();
    case 6: return BRepBuilderAPI_MakeFace(GeomAPI_PointsToBSplineSurface(patch(r.i(4, 7), r.i(4, 7), 3), 3, 8, GeomAbs_C2, 1e-3).Surface(), 1e-6).Face();
    case 7: return trimmed(new Geom_OffsetSurface(new Geom_BezierSurface(patch(4, 4, 2)), 1.0), 0, 1, 0, 1);
    case 8: {
      occ::handle<Geom_Curve> c = r.one_in(2) ? occ::handle<Geom_Curve>(new Geom_Hyperbola(ax.Ax2(), 3, 2)) : occ::handle<Geom_Curve>(new Geom_Parabola(ax.Ax2(), 2));
      return trimmed(new Geom_SurfaceOfLinearExtrusion(c, r.dir()), -1.5, r.u(0.5, 1.5), 0, r.u(3, 9));
    }
    case 9: {
      occ::handle<Geom_Curve> c = new Geom_Parabola(gp_Ax2(gp_Pnt(6, 0, 0), gp_Dir(0, 1, 0), gp_Dir(1, 0, 0)), 2);
      return trimmed(new Geom_SurfaceOfRevolution(c, gp_Ax1(gp_Pnt(0, 0, 0), Z)), a, b, -4, r.u(1, 4));
    }
    case 10: {
      // An open box, its faces sewn; some turned round.
      BRep_Builder bb; TopoDS_Shell sh; bb.MakeShell(sh);
      const TopoDS_Shape s = solids(r);
      int k = 0;
      for (TopExp_Explorer f(s, TopAbs_FACE); f.More(); f.Next(), k++) if (!r.one_in(4)) bb.Add(sh, r.one_in(6) ? f.Current().Reversed() : f.Current());
      if (!TopExp_Explorer(sh, TopAbs_FACE).More()) return s;
      return sh;
    }
    case 11: {
      // The same face twice, once moved, and loose edges.
      const TopoDS_Shape f = trimmed(new Geom_CylindricalSurface(ax, 4), a, b, 0, 6);
      gp_Trsf t; t.SetTranslation(gp_Vec(r.g(-4, 4), r.g(-4, 4), r.g(-4, 4)));
      return hlr::compound({f, f.Moved(TopLoc_Location(t)), BRepBuilderAPI_MakeEdge(gp_Pnt(-9, -9, 3), gp_Pnt(9, 8, 2)).Shape(),
                            BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(0, 0, 2), r.dir()), 7)).Shape(), BRepBuilderAPI_MakeEdge(wavy(r, 8, 6, 6)).Shape()});
    }
    case 12: {
      // A flat face with holes, seen from any side.
      BRepBuilderAPI_MakeFace f(face_of(wavy(r, 10, 8, 8)));
      for (double x : {-3.0, 3.0}) { TopoDS_Wire w = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(x, 0, 0), Z), 1.5))); w.Reverse(); f.Add(w); }
      return hlr::compound({f.Face(), block(-4, -4, -6, 8, 8, 5)});
    }
    default: return trimmed(new Geom_ToroidalSurface(ax, 2, r.u(2.2, 5)), a, b, r.u(-2, 0), r.u(0.5, 2));
  }
}

TopoDS_Shape prims(Rnd& r) {
  const gp_Ax2 ax(gp_Pnt(r.g(-3, 3), r.g(-3, 3), 0), r.one_in(2) ? Z : r.dir());
  switch (r.i(0, 9)) {
    case 0: return BRepPrimAPI_MakeSphere(ax, 5, r.u(-1.5, 0), r.u(0.2, 1.5));
    case 1: return BRepPrimAPI_MakeSphere(ax, 5, -M_PI / 2, r.u(0.2, 1.5), r.u(0.5, 6));
    case 2: return BRepPrimAPI_MakeTorus(ax, 6, r.u(0.5, 5.9));
    case 3: return BRepPrimAPI_MakeTorus(ax, 6, 2, r.u(0, 2), r.u(2.5, 6), r.u(0.5, 6));
    case 4: return BRepPrimAPI_MakeTorus(ax, 6, 2, r.u(0.5, 6));
    case 5: return BRepPrimAPI_MakeCone(ax, r.one_in(2) ? 0 : r.u(1, 4), r.u(4.5, 8), r.u(1, 12), r.u(0.5, 6.2));
    case 6: return BRepPrimAPI_MakeCylinder(ax, r.u(0.01, 20), r.u(0.01, 20));
    case 7: return BRepPrimAPI_MakeWedge(r.u(2, 9), r.u(2, 9), r.u(2, 9), r.one_in(3) ? 0 : r.u(0, 5)).Shape();
    case 8: {
      // An oval turned about an axis in its plane.
      const TopoDS_Shape f = hlr::moved(BRepBuilderAPI_MakeFace(hlr::ring(0, 3, 1.5)), gp_Dir(1, 0, 0), 90, gp_Vec(r.u(3.1, 8), 0, 0));
      return BRepPrimAPI_MakeRevol(f, gp_Ax1(gp_Pnt(0, 0, 0), Z), r.one_in(2) ? 2 * M_PI : r.u(0.5, 6));
    }
    default: return BRepPrimAPI_MakeSphere(ax, r.u(0.5, 9));
  }
}

TopoDS_Shape sweeps(Rnd& r) {
  switch (r.i(0, 5)) {
    case 0: case 1: {
      const double rad = r.u(3, 8), pitch = r.u(1, 3), turns = r.u(0.7, 3.5), half = pitch * 0.4, depth = pitch * 0.5;
      occ::handle<Geom_CylindricalSurface> c = new Geom_CylindricalSurface(gp_Ax3(), rad);
      TopoDS_Edge e = BRepBuilderAPI_MakeEdge(new Geom2d_Line(gp_Pnt2d(0, 0), gp_Dir2d(2 * M_PI, pitch)), c, 0, turns * hypot(2 * M_PI, pitch));
      BRepLib::BuildCurve3d(e);
      BRepOffsetAPI_MakePipeShell p(BRepBuilderAPI_MakeWire(e).Wire());
      p.SetMode(gp_Dir(0, 0, 1));
      BRepBuilderAPI_MakePolygon v;
      v.Add(gp_Pnt(rad, 0, -half)); v.Add(gp_Pnt(rad + depth, 0, -half * 0.2)); v.Add(gp_Pnt(rad + depth, 0, half * 0.2)); v.Add(gp_Pnt(rad, 0, half));
      v.Close();
      p.Add(v.Wire());
      p.Build();
      p.MakeSolid();
      const TopoDS_Shape t = p.Shape();
      if (r.one_in(2)) return t;
      return r.one_in(2) ? fuse(cyl(gp_Pnt(0, 0, -pitch), Z, rad * 1.01, (turns + 2) * pitch), t) : cut(cyl(gp_Pnt(0, 0, 0), Z, rad + depth * 0.7, turns * pitch), t);
    }
    case 2: {
      // A pipe round corners.
      BRepBuilderAPI_MakeWire w;
      gp_Pnt a(0, 0, 0), b(0, 0, 10), c(5, 0, 15), d(12, r.g(-4, 4), 15);
      w.Add(BRepBuilderAPI_MakeEdge(a, b));
      w.Add(BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(b, gp_Vec(0, 0, 1), c).Value()));
      w.Add(BRepBuilderAPI_MakeEdge(c, d));
      return BRepOffsetAPI_MakePipe(w.Wire(), BRepBuilderAPI_MakeFace(hlr::ring(0, r.u(1, 3), 1))).Shape();
    }
    case 3: {
      BRepOffsetAPI_ThruSections t(true, r.one_in(2));
      const int n = r.i(3, 6), m = r.i(2, 4);
      const double tw = r.u(-0.7, 0.7);
      for (int i = 0; i < m; i++) {
        BRepBuilderAPI_MakePolygon p;
        for (int k = 0; k < n; k++) p.Add(gp_Pnt(6 * cos(2 * M_PI * k / n + i * tw), 6 * sin(2 * M_PI * k / n + i * tw), 6 * i));
        p.Close();
        t.AddWire(p.Wire());
      }
      return t.Shape();
    }
    case 4: {
      const int teeth = r.i(6, 16);
      TopoDS_Shape s = cyl(gp_Pnt(0, 0, 0), Z, 12, r.g(2, 8));
      for (int i = 0; i < teeth; i++) s = cut(s, hlr::moved(block(9, -1.2, -1, 5, 2.4, 10), Z, 360.0 * i / teeth));
      return cut(s, cyl(gp_Pnt(0, 0, -1), Z, 3, 12));
    }
    default: {
      occ::handle<Geom_BSplineCurve> c = hlr::spline({{0, 0, 0}, {r.u(2, 6), 3, 8}, {r.u(8, 12), r.u(-3, 3), 14}, {20, -6, r.u(10, 20)}}, false);
      gp_Pnt p; gp_Vec t; c->D1(c->FirstParameter(), p, t);
      const TopoDS_Wire w = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(p, gp_Dir(t)), r.u(0.5, 2.5))));
      return BRepOffsetAPI_MakePipe(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(c)), BRepBuilderAPI_MakeFace(w)).Shape();
    }
  }
}

TopoDS_Shape any(Rnd& r) {
  switch (r.i(0, 6)) { case 0: return plate(r); case 1: return housing(r); case 2: return splines(r); case 3: return prims(r);
                       case 4: return sweeps(r); case 5: return sheets(r); default: return solids(r); }
}
// A body mirrored, scaled, put somewhere by its location, turned inside out.
TopoDS_Shape moved(Rnd& r) {
  TopoDS_Shape s = any(r);
  for (int k = r.i(1, 2); k > 0; k--) {
    gp_Trsf t;
    switch (r.i(0, 5)) {
      case 0: t.SetMirror(gp_Ax2(gp_Pnt(1, 2, 3), r.one_in(2) ? r.axis() : r.dir())); s = BRepBuilderAPI_Transform(s, t, r.one_in(2)); break;
      case 1: t.SetMirror(gp_Pnt(1, 0, 2)); s = BRepBuilderAPI_Transform(s, t, r.one_in(2)); break;
      case 2: t.SetScale(gp_Pnt(0, 0, 0), std::pow(10, r.u(-2.5, 3))); s = BRepBuilderAPI_Transform(s, t, r.one_in(2)); break;
      case 3: t.SetRotation(gp_Ax1(gp_Pnt(3, 0, 0), r.dir()), r.u(-3, 3)); s = s.Moved(TopLoc_Location(t)); break;
      case 4: t.SetTranslation(gp_Vec(r.dir()) * std::pow(10, r.u(0, 5))); s = s.Moved(TopLoc_Location(t)); break;
      default: s = s.Reversed(); break;
    }
  }
  return s;
}

// What a drawing seldom gets: nothing at all, edges without vertices or without a curve in space, faces without a
// border or without an end, voids, inner edges, a body twice.
TopoDS_Shape odd(Rnd& r) {
  BRep_Builder b;
  const gp_Ax3 ax(gp_Pnt(1, 2, 3), r.dir());
  auto nothing = [&] { TopoDS_Compound c; b.MakeCompound(c); return c; };
  auto bare = [&](const occ::handle<Geom_Curve>& c) { TopoDS_Edge e; b.MakeEdge(e, c, 1e-7); return e; };
  auto bounded = [&](const occ::handle<Geom_Surface>& s) { TopoDS_Face f; b.MakeFace(f, s, 1e-7); return f; };
  switch (r.i(0, 19)) {
    case 0: return nothing();
    case 1: return hlr::compound({BRepBuilderAPI_MakeVertex(gp_Pnt(1, 2, 3)).Shape()});
    case 2: return hlr::compound({bare(new Geom_Circle(ax.Ax2(), 5)), block(0, 0, 0, 3, 3, 3)});
    case 3: { TopoDS_Edge e = bare(new Geom_Circle(ax.Ax2(), 5)); TopoDS_Wire w; b.MakeWire(w); b.Add(w, e); return hlr::compound({BRepBuilderAPI_MakeFace(gp_Pln(ax), w).Shape(), block(0, 0, 0, 3, 3, 3)}); }
    case 4: return hlr::compound({BRepBuilderAPI_MakeEdge(gp_Lin(gp_Pnt(0, 0, 0), r.dir())).Shape(), block(0, 0, 0, 3, 3, 3)});
    case 5: return hlr::compound({BRepBuilderAPI_MakeFace(gp_Pln(ax)).Shape(), block(0, 0, 0, 3, 3, 3)});
    case 6: { TopoDS_Face f = bounded(new Geom_SphericalSurface(ax, 5)); b.NaturalRestriction(f, true); return f; }
    case 7: { TopoDS_Face f = bounded(new Geom_ToroidalSurface(ax, 5, 2)); b.NaturalRestriction(f, true); return hlr::compound({f, block(0, 0, 0, 3, 3, 3)}); }
    case 8: return cut(block(-5, -5, -5, 10, 10, 10), r.one_in(2) ? block(-3, -3, -3, 5, 5, 5) : TopoDS_Shape(BRepPrimAPI_MakeSphere(3)));
    case 9: { TopoDS_Shape s = solids(r); return hlr::compound({s, s}); }
    case 10: {
      TopoDS_Shape s = block(0, 0, 0, 8, 6, 5);
      TopoDS_Face f = TopoDS::Face(TopExp_Explorer(s, TopAbs_FACE).Current());
      TopoDS_Wire w = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Pnt(0, 1, 1), gp_Pnt(0, 4, 3)));
      TopoDS_Shape g = f.EmptyCopied();
      for (TopoDS_Iterator i(f); i.More(); i.Next()) b.Add(g, i.Value());
      b.Add(g, w.Oriented(TopAbs_INTERNAL));
      return hlr::compound({g, block(1, 1, 1, 2, 2, 2)});
    }
    case 11: {
      // An edge that lies on a cylinder only.
      TopoDS_Edge e = BRepBuilderAPI_MakeEdge(new Geom2d_Line(gp_Pnt2d(0, 0), gp_Dir2d(1, 0.3)), new Geom_CylindricalSurface(ax, 4), 0, 9);
      return hlr::compound({e, block(0, 0, 0, 3, 3, 3)});
    }
    case 12: { gp_Trsf t; t.SetScale(gp_Pnt(0, 0, 0), std::pow(10, r.u(-7, 7))); return BRepBuilderAPI_Transform(solids(r), t, true); }
    case 13: { TopoDS_Shape s = solids(r); for (TopExp_Explorer f(s, TopAbs_FACE); f.More(); f.Next()) if (r.one_in(2)) const_cast<TopoDS_Shape&>(f.Current()).Reverse(); return s; }
    case 14: return BRepPrimAPI_MakeTorus(ax.Ax2(), 2, 3.0);
    case 15: return hlr::compound({nothing(), hlr::compound({solids(r)}), solids(r)});
    case 16: { TopoDS_Solid s; b.MakeSolid(s); TopoDS_Shell h; b.MakeShell(h); b.Add(s, h); return s; }
    case 17: {
      const double k = std::pow(10, r.u(-8, -3));
      return hlr::compound({block(0, 0, 0, 10, 10, 10), block(10 + k, 0, 0, 10, 10, 10), block(0, 0, 10 - k, 10, 10, k * 2)});
    }
    case 18: { TopoDS_Shape s = solids(r); return s.Oriented(r.one_in(2) ? TopAbs_INTERNAL : TopAbs_EXTERNAL); }
    default: {
      occ::handle<Geom_Curve> c = wavy(r, 8, 6, 7);
      const double l = c->LastParameter(), f = r.u(0.1, 0.9) * l;
      return hlr::compound({BRepBuilderAPI_MakeEdge(c, f, f + r.u(0.3, 0.95) * l).Shape(), BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeEdge(c, f, f + 0.6 * l).Edge(), gp_Vec(1, 1, 5)).Shape()});
    }
  }
}

// Offsets of curves and of surfaces, made one by one and by OCCT's own shells.
TopoDS_Shape offsets(Rnd& r) {
  auto trimmed = [&](const occ::handle<Geom_Surface>& s, double u1, double u2, double v1, double v2) { return TopoDS_Shape(BRepBuilderAPI_MakeFace(s, u1, u2, v1, v2, 1e-6).Face()); };
  auto open = [&](int n) {
    occ::handle<NCollection_HArray1<gp_Pnt>> a = new NCollection_HArray1<gp_Pnt>(1, n);
    for (int i = 1; i <= n; i++) a->SetValue(i, gp_Pnt(r.u(4, 9), 0, 4 * (i - 1)));
    GeomAPI_Interpolate ip(a, false, 1e-7);
    ip.Perform();
    return ip.Curve();
  };
  auto shell = [&](const TopoDS_Shape& s, double d) {
    NCollection_List<TopoDS_Shape> top;
    if (r.one_in(2))
      for (TopExp_Explorer f(s, TopAbs_FACE); f.More() && top.IsEmpty(); f.Next())
        if (BRepAdaptor_Surface(TopoDS::Face(f.Current())).GetType() == GeomAbs_Plane) top.Append(f.Current());
    BRepOffsetAPI_MakeThickSolid t;
    t.MakeThickSolidByJoin(s, top, d, 1e-3);
    return t.IsDone() && !t.Shape().IsNull() ? t.Shape() : s;
  };
  const double d = r.one_in(2) ? r.u(0.2, 1.2) : -r.u(0.2, 1.2);
  const gp_Ax1 z(gp_Pnt(0, 0, 0), Z);
  switch (r.i(0, 11)) {
    case 10: case 11: {
      // An outline made wider or narrower, as a wall or a plate.
      const TopoDS_Face f = r.one_in(2) ? face_of(wavy(r, 9, 7, r.i(5, 9))) : TopoDS::Face(BRepBuilderAPI_MakeFace(hlr::ring(0, 8, 4)).Shape());
      BRepOffsetAPI_MakeOffset o(f, GeomAbs_Arc);
      o.Perform(d);
      const TopoDS_Shape w = BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(TopoDS::Wire(TopExp_Explorer(o.Shape(), TopAbs_WIRE).Current())), gp_Vec(0, 0, 6));
      const TopoDS_Shape i = BRepPrimAPI_MakePrism(f, gp_Vec(0, 0, 6));
      return r.one_in(3) ? w : d > 0 ? cut(w, i) : cut(i, w);
    }
    case 0: return BRepPrimAPI_MakePrism(face_of(new Geom_OffsetCurve(wavy(r, 9, 7, r.i(5, 9)), d, Z)), gp_Vec(r.g(-2, 2), 0, r.g(3, 9)));
    case 1: return BRepPrimAPI_MakePrism(face_of(new Geom_OffsetCurve(new Geom_Ellipse(gp_Ax2(), 8, 4), d, Z)), gp_Vec(0, 0, r.g(3, 9)));
    case 2: return BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeEdge(new Geom_OffsetCurve(open(r.i(3, 6)), d, gp_Dir(0, 1, 0))).Edge(), z, r.one_in(2) ? 2 * M_PI : r.u(1, 5));
    case 3: return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeEdge(new Geom_OffsetCurve(open(r.i(3, 6)), d, gp_Dir(0, 1, 0))).Edge(), gp_Vec(1, 7, 1));
    case 4: { const auto c = open(r.i(3, 6)); return trimmed(new Geom_OffsetSurface(new Geom_SurfaceOfRevolution(c, z), d), 0, r.one_in(2) ? 2 * M_PI : r.u(1, 5), c->FirstParameter(), c->LastParameter()); }
    case 5: { const auto c = open(r.i(3, 6)); return trimmed(new Geom_OffsetSurface(new Geom_SurfaceOfLinearExtrusion(c, gp_Dir(0.1, 1, 0)), d), c->FirstParameter(), c->LastParameter(), 0, 8); }
    case 6: {
      NCollection_Array2<gp_Pnt> p(1, 5, 1, 5);
      for (int i = 1; i <= 5; i++) for (int j = 1; j <= 5; j++) p(i, j) = gp_Pnt(3 * i, 3 * j, r.u(-1.5, 1.5));
      const occ::handle<Geom_BSplineSurface> s = GeomAPI_PointsToBSplineSurface(p, 3, 8, GeomAbs_C2, 1e-3).Surface();
      double u1, u2, v1, v2; s->Bounds(u1, u2, v1, v2);
      return trimmed(new Geom_OffsetSurface(s, d), u1, u2, v1, v2);
    }
    case 7: return shell(BRepPrimAPI_MakePrism(face_of(wavy(r, 9, 7, r.i(5, 9))), gp_Vec(0, 0, 9)), d);
    case 8: return shell(hlr::turned_spline(), d);
    default: { BRepOffsetAPI_ThruSections t(true, false); t.AddWire(hlr::ring(0, 7, 4)); t.AddWire(hlr::ring(8, 5, 3)); t.AddWire(hlr::ring(20, 8, 5)); return shell(t.Shape(), d); }
  }
}

// A body of offsets, and on its flat faces the border curves that are parallels are stored as parallels. Without that
// OCCT approximates them there, and the port does not.
TopoDS_Shape parallels(Rnd& r) {
  const TopoDS_Shape s = offsets(r);
  for (TopExp_Explorer f(s, TopAbs_FACE); f.More(); f.Next()) {
    const TopoDS_Face face = TopoDS::Face(f.Current());
    const auto plane = occ::down_cast<Geom_Plane>(BRep_Tool::Surface(face));
    if (plane.IsNull()) continue;
    for (TopExp_Explorer e(face, TopAbs_EDGE); e.More(); e.Next()) {
      const TopoDS_Edge edge = TopoDS::Edge(e.Current());
      double a, b;
      const auto c = occ::down_cast<Geom_OffsetCurve>(BRep_Tool::Curve(edge, a, b));
      const gp_Dir n = plane->Pln().Axis().Direction();
      if (c.IsNull() || !c->Direction().IsParallel(n, 1e-9)) continue;
      const auto basis = GeomAPI::To2d(c->BasisCurve(), plane->Pln());
      BRep_Builder().UpdateEdge(edge, new Geom2d_OffsetCurve(basis, c->Direction() * n > 0 ? c->Offset() : -c->Offset()), face, 1e-6);
    }
  }
  return s;
}

// A body with its recipe: [operation, kind, sizes, origin, Z axis, X axis] for each part, so that a test can tell without
// a kernel which points lie in it. Operations: 0 add, 1 cut, 2 common; kinds: 0 box, 1 cylinder, 2 cone, 3 ball, 4 ring.
TopoDS_Shape recipe(Rnd& r, const gp_Vec& at, std::string& out) {
  TopoDS_Shape s;
  for (int k = r.i(1, 4); k > 0; k--) {
    const gp_Ax2 ax(gp_Pnt(r.g(-6, 6), r.g(-6, 6), r.g(-6, 6)).Translated(at), r.one_in(3) ? r.dir() : r.axis());
    const int kind = r.i(0, 4), op = s.IsNull() ? 0 : r.one_in(6) ? 2 : r.one_in(2) ? 1 : 0;
    double a = r.g(1, 6), b = r.g(2, 10), c = r.g(2, 10);
    TopoDS_Shape t;
    switch (kind) {
      case 0: a = r.g(2, 10); t = BRepPrimAPI_MakeBox(ax, a, b, c); break;
      case 1: t = BRepPrimAPI_MakeCylinder(ax, a, b); break;
      case 2: c = r.one_in(3) ? 0 : a * 0.5; t = BRepPrimAPI_MakeCone(ax, a, c, b); break;
      case 3: t = BRepPrimAPI_MakeSphere(ax, a); break;
      default: b = r.u(0.2, 0.8) * a; t = BRepPrimAPI_MakeTorus(ax, a, b); break;
    }
    const TopoDS_Shape n = s.IsNull() ? t : op == 0 ? fuse(s, t) : op == 1 ? cut(s, t) : common(s, t);
    if (n.IsNull() || !TopExp_Explorer(n, TopAbs_FACE).More()) continue;
    s = n;
    out += (out.empty() ? "" : ",") + arr({double(op), double(kind), a, b, c, ax.Location().X(), ax.Location().Y(), ax.Location().Z(), ax.Direction().X(), ax.Direction().Y(),
                                           ax.Direction().Z(), ax.XDirection().X(), ax.XDirection().Y(), ax.XDirection().Z()});
  }
  return s;
}

std::vector<hlr::Body> group(Rnd& r) {
  std::vector<hlr::Body> v;
  const int n = r.i(2, 4);
  TopoDS_Shape last;
  for (int k = 0; k < n; k++) {
    TopoDS_Shape s = !last.IsNull() && r.one_in(3) ? last : any(r);
    last = s;
    gp_Trsf t;
    if (!r.one_in(4)) t.SetTranslation(gp_Vec(r.g(-12, 12), r.g(-12, 12), r.g(-12, 12)));
    v.push_back(hlr::body("b" + std::to_string(k), s.Moved(TopLoc_Location(t))));
  }
  return v;
}

}  // namespace
#include "hlr_designs.hxx"
namespace {
struct Look { gp_Dir n, x; bool persp; double focus; gp_Pnt at; double scale; };
Look look(Rnd& r, const std::vector<hlr::Body>& on) {
  Look l{Z, gp_Dir(1, 0, 0), r.one_in(8), 0};
  switch (r.i(0, 5)) {
    case 0: l.n = r.axis(); break;
    case 1: { const double k[4] = {1, -1, sqrt(2.0), 0.5}; l.n = gp_Dir(k[r.i(0, 1)], k[r.i(0, 3)], k[r.i(0, 3)]); break; }
    case 2: { const gp_Vec v = gp_Vec(r.axis()) + gp_Vec(r.dir()) * std::pow(10, r.u(-9, -1)); l.n = gp_Dir(v); break; }
    case 3: {
      // Along an edge, or along the normal or a tangent of a face.
      std::vector<gp_Dir> d;
      for (const hlr::Body& b : on) {
        for (TopExp_Explorer e(b.shape, TopAbs_EDGE); e.More(); e.Next())
          if (!BRep_Tool::Degenerated(TopoDS::Edge(e.Current()))) {
            BRepAdaptor_Curve c(TopoDS::Edge(e.Current()));
            gp_Pnt p; gp_Vec t; c.D1(0.3 * c.FirstParameter() + 0.7 * c.LastParameter(), p, t);
            if (t.Magnitude() > 1e-9) d.push_back(gp_Dir(t));
          }
      }
      l.n = d.empty() ? r.dir() : d[r.i(0, int(d.size()) - 1)];
      break;
    }
    default: l.n = r.dir(); break;
  }
  const gp_Dir up = r.one_in(2) ? r.dir() : fabs(l.n.Z()) > 0.99 ? gp_Dir(0, 1, 0) : Z;
  l.x = r.one_in(2) || up.IsParallel(l.n, 1e-3) ? gp_Ax2(gp_Pnt(0, 0, 0), l.n).XDirection() : gp_Dir(gp_Vec(up).Crossed(gp_Vec(l.n)));
  l.focus = l.persp ? r.u(60, 500) : 0;
  l.at = gp_Pnt(0, 0, 0);
  l.scale = 1;
  return l;
}

uint64_t sum(const std::string& t) {
  uint64_t h = 0xcbf29ce484222325ull;
  for (unsigned char c : t) h = (h ^ c) * 0x100000001b3ull;
  return h;
}
std::string line_of(const TopoDS_Shape& s, bool full) {
  if (s.IsNull()) return "\"0\"";
  std::ostringstream o;
  BRepTools::Write(s, o, false, false, TopTools_FormatVersion_VERSION_3);
  if (full) return hlr::quoted(o.str());
  int n = 0;
  for (TopExp_Explorer e(s, TopAbs_EDGE); e.More(); e.Next()) n++;
  char b[60];
  std::snprintf(b, sizeof b, "\"%d %016llx\"", n, (unsigned long long)sum(o.str()));
  return b;
}
std::string with_mesh(const TopoDS_Shape& s) {
  std::ostringstream o;
  BRepTools::Write(s, o, true, false, TopTools_FormatVersion_VERSION_3);
  return o.str();
}
}  // namespace

int main(int argc, char** argv) {
  if (argc < 4) { std::cerr << "hlr_check <family> <first seed> <last seed> [full|bodies]\n"; return 2; }
  const std::string family = argv[1];
  const bool full = argc > 4 && !strcmp(argv[4], "full"), only = argc > 4 && !strcmp(argv[4], "bodies");
  const std::vector<std::pair<std::string, std::function<TopoDS_Shape(Rnd&)>>> families = {
    {"plate", plate}, {"housing", housing}, {"solids", solids}, {"splines", splines}, {"sheets", sheets},
    {"moved", moved}, {"prims", prims}, {"sweeps", sweeps}, {"odd", odd}, {"offsets", offsets}, {"parallels", parallels},
    {"design", design}, {"ramp", ramp}, {"sized", sized},
    {"mesh", [](Rnd& r) { return r.one_in(4) ? offsets(r) : r.one_in(6) ? odd(r) : any(r); }}};
  uint64_t base = sum(family);
  Out out;
  out.begin("hlr_check");
  for (long seed = atol(argv[2]); seed <= atol(argv[3]); seed++) {
    Rnd r(base * 31 + uint64_t(seed) * 7919);
    std::cerr << family << " " << seed << std::endl;
    std::vector<hlr::Body> on;
    std::string recipes, name;
    std::optional<Look> given;
    int given_iso = 0;
    try {
      if (family == "groups" || family == "meshes") on = group(r);
      else if (family == "touching") on = touching(r);
      else if (family == "lines") on = with_lines(r);
      else if (family == "seams") {
        gp_Dir n, x;
        on = seams(r, n, x);
        given = Look{n, x, false, 0, gp_Pnt(0, 0, 0), 1};
        name = "seams-" + std::to_string(seed);
      }
      else if (family.rfind("at:", 0) == 0) {
        std::ifstream l(family.substr(3));
        std::string t;
        for (long k = 0; k <= seed; k++) std::getline(l, t);
        if (t.empty()) break;
        std::istringstream i(t);
        double n[12];
        i >> name;
        for (double& x : n) i >> x;
        given = Look{gp_Dir(n[2], n[3], n[4]), gp_Dir(n[5], n[6], n[7]), n[1] > 0, n[1] > 0 ? n[1] : 0, gp_Pnt(n[8], n[9], n[10]), n[11]};
        given_iso = int(n[0]);
        for (std::string f; i >> f;) {
          TopoDS_Shape s;
          BRep_Builder bb;
          BRepTools::Read(s, f.c_str(), bb);
          on.push_back(hlr::body("b", s));
        }
      }
      else if (family.rfind("file:", 0) == 0 || family.rfind("parts:", 0) == 0) {
        const bool parts = family[0] == 'p';
        TopoDS_Shape f;
        BRep_Builder bb;
        BRepTools::Read(f, family.substr(parts ? 6 : 5).c_str(), bb);
        if (parts)
          for (TopExp_Explorer e(f, TopAbs_SOLID); e.More(); e.Next()) on.push_back(hlr::body("b", e.Current()));
        else if (!f.IsNull()) on.push_back(hlr::body("b0", f));
      }
      else if (family == "known") {
        // Behind each other along an axis, so that they never run into each other.
        const gp_Dir row = r.axis();
        for (int k = r.i(1, 3); k > 0; k--) {
          std::string of;
          on.push_back(hlr::body("b", recipe(r, gp_Vec(row) * (34.0 * k), of)));
          recipes += (recipes.empty() ? "[" : ",[") + of + "]";
        }
      }
      else for (const auto& f : families) if (f.first == family) on.push_back(hlr::body("b0", f.second(r)));
    } catch (const Standard_Failure&) { continue; }
    if (on.empty()) continue;
    const bool meshed = family == "mesh" || family == "meshes";
    if (meshed)
      for (hlr::Body& b : on) {
        BRepMesh_IncrementalMesh(b.shape, std::pow(10, r.u(-2, 0)), false, r.u(0.1, 0.8));
        b.text = with_mesh(b.shape);
        std::istringstream i(b.text);
        BRep_Builder bb;
        b.shape.Nullify();
        BRepTools::Read(b.shape, i, bb);
      }
    Look w = given ? *given : look(r, on);
    if (family == "odd" && r.one_in(2)) { w.at = gp_Pnt(r.u(-9, 9), r.u(-9, 9), r.u(-9, 9)); w.scale = r.u(0.1, 5); }
    const int iso = given ? given_iso : r.one_in(6) ? r.i(1, 4) : 0;
    std::string s = "{\"id\":" + str(given ? name : family + "-" + std::to_string(seed)) + ",\"bodies\":[";
    for (size_t k = 0; k < on.size(); k++) s += (k ? "," : "") + hlr::quoted(on[k].text);
    s += "],\"n\":" + arr({w.n.X(), w.n.Y(), w.n.Z()}) + ",\"x\":" + arr({w.x.X(), w.x.Y(), w.x.Z()}) + ",\"persp\":" + (w.persp ? "true" : "false")
      + ",\"focus\":" + num(w.focus) + ",\"iso\":" + num(iso)
      + ",\"at\":" + arr({w.at.X(), w.at.Y(), w.at.Z()}) + ",\"scale\":" + num(w.scale);
    if (!recipes.empty()) s += ",\"recipes\":[" + recipes + "]";
    if (only) {
      out.case_(s + "}");
      continue;
    }
    try {
      const gp_Ax2 ax(w.at, w.n, w.x);
      gp_Trsf t;
      t.SetTransformation(ax);
      gp_Trsf k;
      k.SetScale(gp_Pnt(0, 0, 0), w.scale);
      const HLRAlgo_Projector proj = w.scale != 1 ? HLRAlgo_Projector(k * t, w.persp, w.focus) : w.persp ? HLRAlgo_Projector(ax, w.focus) : HLRAlgo_Projector(ax);
      std::string lines;
      auto put = [&](const TopoDS_Shape& c) { lines += (lines.empty() ? "" : ",") + line_of(c, full); };
      if (meshed) {
        occ::handle<HLRBRep_PolyAlgo> a = new HLRBRep_PolyAlgo();
        for (const hlr::Body& b : on) a->Load(b.shape);
        a->Projector(proj);
        a->Update();
        HLRBRep_PolyHLRToShape t;
        t.Update(a);
        for (const TopoDS_Shape& c : {t.VCompound(), t.Rg1LineVCompound(), t.RgNLineVCompound(), t.OutLineVCompound(), t.HCompound(), t.Rg1LineHCompound(), t.RgNLineHCompound(), t.OutLineHCompound()}) put(c);
      } else {
        occ::handle<HLRBRep_Algo> a = new HLRBRep_Algo();
        for (const hlr::Body& b : on) a->Add(b.shape, iso);
        a->Projector(proj);
        a->Update();
        a->Hide();
        HLRBRep_HLRToShape t(a);
        const std::vector<TopoDS_Shape> of = on.size() == 1 ? std::vector<TopoDS_Shape>{TopoDS_Shape()} : std::vector<TopoDS_Shape>{TopoDS_Shape(), on[0].shape, on.back().shape};
        for (const TopoDS_Shape& o : of)
          for (int k = 1; k <= 5; k++)
            for (int m = 0; m < 4; m++) put(t.CompoundOfEdges(o, HLRBRep_TypeOfResultingEdge(k), m < 2, m % 2 == 1));
        if (r.one_in(5) && !w.persp && !given) {
          HLRAppli_ReflectLines rl(on[0].shape);
          rl.SetAxes(w.n.X(), w.n.Y(), w.n.Z(), 0, 0, 0, w.x.X(), w.x.Y(), w.x.Z());
          rl.Perform();
          s += ",\"reflect\":" + line_of(rl.GetResult(), full);
        }
      }
      s += ",\"lines\":[" + lines + "]";
    } catch (const Standard_Failure& f) { s += ",\"throws\":" + str(f.what()); }
    out.case_(s + "}");
    std::fflush(stdout);
  }
  out.end();
}
