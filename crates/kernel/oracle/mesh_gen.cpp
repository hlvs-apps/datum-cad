// Shapes for oracle/mesh_corpus.cpp that the bench does not have: surfaces and curves of every kind, edges and vertices
// inside of faces, holes, wires that are open or cross themselves, faces used twice, shapes far from the origin.
//
//   mesh_gen <folder>      writes <folder>/gen-<name>.brep
#include "oracle.hxx"

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepLib.hxx>
#include <BRepOffsetAPI_MakePipe.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Geom2d_Circle.hxx>
#include <Geom2d_Line.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_BezierSurface.hxx>
#include <Geom_Circle.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_Hyperbola.hxx>
#include <Geom_OffsetCurve.hxx>
#include <Geom_OffsetSurface.hxx>
#include <Geom_Parabola.hxx>
#include <Geom_Plane.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <Geom_SurfaceOfLinearExtrusion.hxx>
#include <Geom_SurfaceOfRevolution.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>
#include <gp_Elips.hxx>

#include <cmath>

using oracle::Rng;

static std::string folder;
static int written = 0;

static void put(const std::string& name, const TopoDS_Shape& s) {
  if (s.IsNull()) { std::fprintf(stderr, "%s: null\n", name.c_str()); return; }
  BRepTools::Write(s, (folder + "/gen-" + name + ".brep").c_str(), false, false, TopTools_FormatVersion_VERSION_3);
  ++written;
}

template <typename Make>
static void with(const std::string& name, const Make& make) {
  try { put(name, make()); } catch (const Standard_Failure& e) { std::fprintf(stderr, "%s: %s\n", name.c_str(), e.what()); }
}

static TopoDS_Shape all(const std::vector<TopoDS_Shape>& v) {
  TopoDS_Compound c;
  BRep_Builder b;
  b.MakeCompound(c);
  for (const TopoDS_Shape& s : v) b.Add(c, s);
  return c;
}

static TopLoc_Location place(Rng& r, double far) {
  gp_Trsf t, m;
  t.SetRotation(gp_Ax1(gp_Pnt(r.uniform(-5, 5), r.uniform(-5, 5), 1), gp_Dir(r.uniform(-1, 1), r.uniform(-1, 1), 1.1)), r.uniform(-3, 3));
  m.SetTranslation(gp_Vec(r.uniform(-far, far), r.uniform(-far, far), r.uniform(-far, far)));
  return TopLoc_Location(m * t);
}

static occ::handle<Geom_BezierSurface> bezier(Rng& r, int nu, int nv, double size, bool rational) {
  NCollection_Array2<gp_Pnt> p(1, nu, 1, nv);
  NCollection_Array2<double> w(1, nu, 1, nv);
  for (int i = 1; i <= nu; ++i)
    for (int j = 1; j <= nv; ++j) {
      p(i, j) = gp_Pnt(size * (i - 1) / (nu - 1) + r.uniform(-.1, .1) * size, size * (j - 1) / (nv - 1), r.uniform(-.3, .3) * size);
      w(i, j) = rational ? r.uniform(.5, 2) : 1;
    }
  return rational ? new Geom_BezierSurface(p, w) : new Geom_BezierSurface(p);
}

static occ::handle<Geom_BSplineSurface> bspline(Rng& r, int nu, int nv, int du, int dv, double size) {
  const auto knots = [](int n, int d, NCollection_Array1<double>& k, NCollection_Array1<int>& m) {
    for (int i = k.Lower(); i <= k.Upper(); ++i) { k(i) = i - 1; m(i) = i == k.Lower() || i == k.Upper() ? d + 1 : 1; }
    (void)n;
  };
  NCollection_Array2<gp_Pnt> p(1, nu, 1, nv);
  for (int i = 1; i <= nu; ++i)
    for (int j = 1; j <= nv; ++j) p(i, j) = gp_Pnt(size * i / nu, size * j / nv, r.uniform(-.2, .2) * size);
  NCollection_Array1<double> ku(1, nu - du + 1), kv(1, nv - dv + 1);
  NCollection_Array1<int> mu(1, nu - du + 1), mv(1, nv - dv + 1);
  knots(nu, du, ku, mu);
  knots(nv, dv, kv, mv);
  return new Geom_BSplineSurface(p, ku, kv, mu, mv, du, dv);
}

static occ::handle<Geom_Curve> spline(Rng& r, int n, int d, double size, bool in_plane) {
  NCollection_Array1<gp_Pnt> p(1, n);
  for (int i = 1; i <= n; ++i) p(i) = gp_Pnt(size * (1 + .3 * i / n) + r.uniform(0, .2) * size, in_plane ? 0 : r.uniform(-.2, .2) * size, size * i / n);
  NCollection_Array1<double> k(1, n - d + 1);
  NCollection_Array1<int> m(1, n - d + 1);
  for (int i = 1; i <= n - d + 1; ++i) { k(i) = i - 1; m(i) = i == 1 || i == n - d + 1 ? d + 1 : 1; }
  return new Geom_BSplineCurve(p, k, m, d);
}

static TopoDS_Face face(const occ::handle<Geom_Surface>& s) { return BRepBuilderAPI_MakeFace(s, 1e-7).Face(); }
static TopoDS_Face face(const occ::handle<Geom_Surface>& s, double u1, double u2, double v1, double v2) { return BRepBuilderAPI_MakeFace(s, u1, u2, v1, v2, 1e-7).Face(); }

static TopoDS_Wire polygon(const std::vector<gp_Pnt>& p, bool close = true) {
  BRepBuilderAPI_MakePolygon m;
  for (const gp_Pnt& q : p) m.Add(q);
  if (close) m.Close();
  return m.Wire();
}

static TopoDS_Wire ring(double x, double y, double z, double r) { return BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(x, y, z), gp::DZ()), r)).Edge()).Wire(); }

/// A circle in the parameters of a surface.
static TopoDS_Face trimmed(const occ::handle<Geom_Surface>& s, double u, double v, double r) {
  const TopoDS_Edge e = BRepBuilderAPI_MakeEdge(new Geom2d_Circle(gp_Ax2d(gp_Pnt2d(u, v), gp_Dir2d(1, 0)), r), s).Edge();
  const TopoDS_Face f = BRepBuilderAPI_MakeFace(s, BRepBuilderAPI_MakeWire(e).Wire(), true).Face();
  BRepLib::BuildCurves3d(f);
  return f;
}

int main(int argc, char** argv) {
  if (argc < 2) return 2;
  folder = argv[1];
  Rng r(20261225);
  BRep_Builder build;
  for (int k = 0; k < 12; ++k) {
    const std::string n = std::to_string(k);
    with("bezier-" + n, [&] { return face(bezier(r, 2 + k % 5, 3 + k % 3, 4 + k, k % 2)).Located(place(r, 10)); });
    with("bspline-" + n, [&] { return face(bspline(r, 5 + k % 4, 4 + k % 5, 1 + k % 4, 1 + (k + 2) % 3, 3 + 2 * k)).Located(place(r, 10)); });
    with("bspline-ring-" + n, [&] { return trimmed(bspline(r, 6, 6, 3, 2 + k % 2, 20), 1.2 + .05 * k, 1.5, .4 + .05 * k); });
    with("bezier-ring-" + n, [&] { return trimmed(bezier(r, 4, 4, 20, k % 2), .5, .45, .1 + .025 * k); });
    with("revolved-spline-" + n, [&] { return BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeEdge(spline(r, 4 + k % 5, 1 + k % 3, 5 + k, k % 2)).Edge(), gp::OZ(), k % 3 ? 1.1 + .4 * k : 2 * M_PI).Shape(); });
    with("extruded-spline-" + n, [&] { return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeEdge(spline(r, 4 + k % 6, 1 + k % 3, 5 + k, k % 2)).Edge(), gp_Vec(r.uniform(-2, 2), 5 + k, r.uniform(-1, 1))).Shape(); });
    with("offset-of-spline-" + n, [&] { return face(new Geom_OffsetSurface(bspline(r, 5, 5, 3, 3, 30), k % 2 ? -.8 : .5 + .1 * k), .1, 1.9, .2, 1.8); });
    with("cone-" + n, [&] { return BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(k, 1, 2), gp_Dir(.1 * k, .3, 1)), k % 3 ? 1 + k * .5 : 0, 2 + k % 5 * .7, 1 + 3 * k, k % 4 ? .5 + .5 * k : 2 * M_PI).Shape().Located(k % 2 ? place(r, 100) : TopLoc_Location()); });
    with("cylinder-" + n, [&] { return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(k, 1, 2), gp_Dir(.1 * k, .3, 1)), 1 + k * .7, 2 + 9 * k, k % 4 ? .5 + .5 * k : 2 * M_PI).Shape().Located(k % 2 ? place(r, 1000) : TopLoc_Location()); });
    with("sphere-" + n, [&] { return BRepPrimAPI_MakeSphere(gp_Ax2(gp_Pnt(k, 1, 2), gp_Dir(.1 * k, .3, 1)), 1 + k * .7, k % 2 ? -.2 - .1 * k : -M_PI / 2, k % 3 ? .3 + .1 * k : M_PI / 2, k % 4 ? .5 + .5 * k : 2 * M_PI).Shape(); });
    with("torus-" + n, [&] { return BRepPrimAPI_MakeTorus(gp_Ax2(gp_Pnt(k, 1, 2), gp_Dir(.1 * k, .3, 1)), 4 + k, 1 + .4 * k, k % 2 ? .3 * k : 0, k % 2 ? .3 * k + 2 : 2 * M_PI, k % 3 ? .5 + .4 * k : 2 * M_PI).Shape().Located(place(r, 30)); });
    with("spindle-" + n, [&] { return face(new Geom_ToroidalSurface(gp_Ax3(), 2 + .1 * k, 3), 0, k % 2 ? 2 * M_PI : 2, -1.5, 1.5); });
    // Plates with holes, some of which touch.
    with("plate-" + n, [&] {
      BRepBuilderAPI_MakeFace f(gp_Pln(gp_Pnt(0, 0, k), gp::DZ()), polygon({{0, 0, double(k)}, {40, 0, double(k)}, {40, 30, double(k)}, {0, 30, double(k)}}));
      for (int i = 0; i < 2 + 2 * k; ++i) f.Add(TopoDS::Wire(ring(4 + (i % 6) * 6.2, 4 + (i / 6) * 6.3, k, 1 + .1 * (i % 7)).Reversed()));
      return f.Shape();
    });
    // A polygon of random corners: star-shaped, or one that crosses itself.
    with("star-" + n, [&] {
      std::vector<gp_Pnt> p;
      const int m = 5 + 11 * k;
      for (int i = 0; i < m; ++i) {
        const double a = 2 * M_PI * (k % 4 == 3 ? 2 * i : i) / m, q = r.uniform(3, 12);
        p.push_back(gp_Pnt(q * std::cos(a), q * std::sin(a), 0));
      }
      return BRepBuilderAPI_MakeFace(gp_Pln(), polygon(p)).Shape();
    });
    with("rounded-" + n, [&] {
      const TopoDS_Shape s = BRepPrimAPI_MakeBox(6 + k, 9., 5.).Shape();
      BRepFilletAPI_MakeFillet f(s);
      int i = 0;
      for (TopExp_Explorer e(s, TopAbs_EDGE); e.More(); e.Next(), ++i) if (i % 2 == 0 && (i / 2) % 12 <= k) f.Add(.4 + .1 * k, TopoDS::Edge(e.Current()));
      return f.Shape();
    });
    with("far-" + n, [&] {
      gp_Trsf t;
      t.SetTranslation(gp_Vec(std::pow(10, k * .6), -std::pow(10, k * .5), 3));
      const gp_Pnt at(std::pow(10, k * .6), 0, 0);
      return all({BRepPrimAPI_MakeCylinder(gp_Ax2(at, gp_Dir(1, 2, 3)), 3, 5).Shape(), BRepPrimAPI_MakeSphere(2).Shape().Located(TopLoc_Location(t))});
    });
    with("small-" + n, [&] { const double s = std::pow(10, -.4 * k); return all({BRepPrimAPI_MakeCone(3 * s, s, 4 * s).Shape(), BRepPrimAPI_MakeTorus(gp_Ax2(gp_Pnt(9, 0, 0), gp::DZ()), 3 * s, s).Shape()}); });
    // Faces and edges in several places.
    with("copies-" + n, [&] {
      const TopoDS_Shape a = k % 2 ? BRepPrimAPI_MakeCone(1 + k, 1, 7).Shape() : BRepPrimAPI_MakeCylinder(1 + k, 3).Shape();
      const TopoDS_Shape e = BRepBuilderAPI_MakeEdge(gp_Circ(gp::XOY(), 2 + k)).Edge();
      const TopoDS_Shape one = all({a.Located(place(r, 20)), a.Located(place(r, 20)).Reversed(), e.Located(place(r, 5)), e});
      return all({one.Located(place(r, 9)), one});
    });
    // Edges on no face.
    with("wires-" + n, [&] {
      return all({BRepBuilderAPI_MakeEdge(spline(r, 7, 3, 5 + k, false)).Edge(), BRepBuilderAPI_MakeEdge(gp_Elips(gp::XOY(), 9 + k, 2), .1 * k, 3 + .2 * k).Edge(),
                  BRepBuilderAPI_MakeEdge(gp_Pnt(0, 0, k), gp_Pnt(1, 2, 3)).Edge(), polygon({{0, 0, 0}, {1, 0, 0}, {1, 1, 1}}, false)}).Located(place(r, 5));
    });
    // Vertices and edges inside of a face.
    with("inside-" + n, [&] {
      const occ::handle<Geom_Surface> s = k % 3 == 0 ? occ::handle<Geom_Surface>(new Geom_Plane(gp::XOY())) : k % 3 == 1 ? occ::handle<Geom_Surface>(bspline(r, 6, 6, 3, 3, 20)) : occ::handle<Geom_Surface>(new Geom_CylindricalSurface(gp_Ax3(), 5));
      const double hi = 2.9;
      TopoDS_Face f = face(s, .1, hi, .1, hi);
      const occ::handle<Geom2d_Line> line = new Geom2d_Line(gp_Pnt2d(.5, .5), gp_Dir2d(1, .1 * k));
      const TopoDS_Edge e = BRepBuilderAPI_MakeEdge(line, s, 0, 1.5).Edge();
      BRepLib::BuildCurves3d(e);
      build.Add(f, BRepBuilderAPI_MakeWire(e).Wire().Oriented(TopAbs_INTERNAL));
      for (int i = 0; i < k; ++i) {
        const double u = r.uniform(.3, 2.7), v = r.uniform(.3, 2.7);
        TopoDS_Vertex w;
        build.MakeVertex(w, s->Value(u, v), 1e-7);
        build.UpdateVertex(w, u, v, f, 1e-7);
        build.Add(f, w.Oriented(TopAbs_INTERNAL));
      }
      return f;
    });
    with("pipe-" + n, [&] {
      const TopoDS_Wire spine = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(spline(r, 5 + k % 3, 3, 20, k % 2)).Edge()).Wire();
      const occ::handle<Geom_Curve> c = BRep_Tool::Curve(TopoDS::Edge(TopExp_Explorer(spine, TopAbs_EDGE).Current()), *new double, *new double);
      gp_Pnt p;
      gp_Vec v;
      c->D1(c->FirstParameter(), p, v);
      return BRepOffsetAPI_MakePipe(spine, BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(p, v), .5 + .1 * k)).Edge()).Wire()).Face()).Shape();
    });
    with("loft-" + n, [&] {
      BRepOffsetAPI_ThruSections t(true, k % 2);
      t.AddWire(ring(0, 0, 0, 3 + .3 * k));
      t.AddWire(k % 3 ? ring(1, 0, 5, 2) : polygon({{-2, -2, 5}, {2, -2, 5}, {2, 2, 5}, {-2, 2, 5}}));
      t.AddWire(ring(0, 1, 9, 4));
      return t.Shape();
    });
  }
  // Extrusions and revolutions of every kind of curve.
  const std::vector<std::pair<std::string, occ::handle<Geom_Curve>>> curves = {
      {"ellipse", new Geom_Ellipse(gp_Ax2(gp_Pnt(9, 0, 0), gp_Dir(0, 1, 0)), 5, 2)},
      {"parabola", new Geom_TrimmedCurve(new Geom_Parabola(gp_Ax2(gp_Pnt(9, 0, 0), gp_Dir(0, 1, 0)), 1), -3, 4)},
      {"hyperbola", new Geom_TrimmedCurve(new Geom_Hyperbola(gp_Ax2(gp_Pnt(9, 0, 0), gp_Dir(0, 1, 0)), 3, 2), -1, 1.2)},
      {"offset", new Geom_OffsetCurve(new Geom_Ellipse(gp_Ax2(gp_Pnt(19, 0, 0), gp_Dir(0, 1, 0)), 5, 3), 1, gp_Dir(0, 1, 0))},
      {"spline", spline(r, 9, 3, 12, true)}};
  for (const auto& [name, c] : curves) {
    with("extruded-" + name, [&] { return face(new Geom_SurfaceOfLinearExtrusion(c, gp_Dir(.1, 1, .2)), c->FirstParameter(), c->LastParameter(), -3, 8); });
    with("revolved-" + name, [&] { return face(new Geom_SurfaceOfRevolution(c, gp::OZ()), .3, 4, c->FirstParameter(), c->LastParameter()); });
    with("extruded-solid-" + name, [&] { return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeEdge(c).Edge(), gp_Vec(0, 7, 1)).Shape(); });
    with("offset-of-extruded-" + name, [&] { return face(new Geom_OffsetSurface(new Geom_SurfaceOfLinearExtrusion(c, gp::DY()), .5), c->FirstParameter(), c->LastParameter(), 0, 5); });
  }
  with("trimmed-surface", [&] { return face(new Geom_RectangularTrimmedSurface(new Geom_CylindricalSurface(gp_Ax3(), 4), .5, 3., -1., 6.)); });
  with("open-wire", [&] {
    TopoDS_Face f = face(new Geom_Plane(gp::XOY()), 0, 10, 0, 10);
    build.Add(f, polygon({{2, 2, 0}, {5, 2, 0}, {5, 5, 0}}, false).Reversed());
    return f;
  });
  with("empty-wire", [&] {
    TopoDS_Face f = face(new Geom_Plane(gp::XOY()), 0, 10, 0, 10);
    TopoDS_Wire w;
    build.MakeWire(w);
    build.Add(f, w);
    return f;
  });
  with("infinite", [&] { return all({BRepBuilderAPI_MakeFace(gp_Pln()).Face(), BRepPrimAPI_MakeBox(1, 2, 3).Shape()}); });
  with("degenerated", [&] {
    // A sphere without its poles as edges, and a triangle on a plane without curves in its parameters.
    return all({BRepPrimAPI_MakeSphere(3).Shell(), BRepBuilderAPI_MakeFace(polygon({{0, 0, 9}, {4, 0, 9}, {0, 3, 9}})).Face()});
  });
  with("crossing-tubes", [&] {
    TopoDS_Shape s = BRepPrimAPI_MakeCylinder(3, 20).Shape();
    for (int i = 0; i < 4; ++i) s = BRepAlgoAPI_Fuse(s, BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 3 + 4 * i), gp_Dir(std::cos(i), std::sin(i), .2)), 1.5, 9).Shape()).Shape();
    return BRepAlgoAPI_Cut(s, BRepPrimAPI_MakeSphere(gp_Pnt(0, 0, 20), 4).Shape()).Shape();
  });
  std::printf("%d shapes\n", written);
  return 0;
}
