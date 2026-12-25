// Shapes for oracle/meshcheck.cpp whose topology or geometry is unusual: edges without a curve in space, faces without
// wires, infinite faces, surfaces made of other surfaces, edges and faces in several places, wires with odd edges.
//
//   meshcheck_odd <folder> [seed]     writes <folder>/<name>.brep, and <folder>/known.tsv as meshcheck_gen does
#include "oracle.hxx"

#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepLib.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeHalfSpace.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_BezierCurve.hxx>
#include <Geom2d_Circle.hxx>
#include <Geom2d_Ellipse.hxx>
#include <Geom2d_Line.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <GeomAPI_PointsToBSpline.hxx>
#include <GeomAPI_PointsToBSplineSurface.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_BezierSurface.hxx>
#include <Geom_Circle.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_Line.hxx>
#include <Geom_OffsetCurve.hxx>
#include <Geom_OffsetSurface.hxx>
#include <Geom_Parabola.hxx>
#include <Geom_Plane.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_SurfaceOfLinearExtrusion.hxx>
#include <Geom_SurfaceOfRevolution.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_CompSolid.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>
#include <gp_Elips.hxx>
#include <gp_Lin.hxx>
#include <gp_Pln.hxx>

#include <cmath>
#include <functional>

using oracle::Rng;

namespace {

std::string folder;
FILE* known = nullptr;
int written = 0;
const double PI = M_PI;

void with(const std::string& name, const std::function<TopoDS_Shape()>& make) {
  try {
    const TopoDS_Shape s = make();
    double size = 10;
    if (!s.IsNull()) {
      Bnd_Box box;
      BRepBndLib::Add(s, box, false);
      if (!box.IsVoid() && box.SquareExtent() < 1e12) size = std::sqrt(box.SquareExtent());
    }
    BRepTools::Write(s, (folder + "/" + name + ".brep").c_str(), false, false, TopTools_FormatVersion_VERSION_3);
    std::fprintf(known, "%s\t-1\t-1\t%.4g\n", name.c_str(), size);
    ++written;
  } catch (const Standard_Failure& e) {
    std::fprintf(stderr, "%s: %s\n", name.c_str(), e.what());
  }
}

TopoDS_Shape all(const std::vector<TopoDS_Shape>& v) {
  TopoDS_Compound c;
  BRep_Builder b;
  b.MakeCompound(c);
  for (const TopoDS_Shape& s : v) b.Add(c, s);
  return c;
}

TopLoc_Location place(Rng& r, double far) {
  gp_Trsf t, m;
  t.SetRotation(gp_Ax1(gp_Pnt(r.uniform(-5, 5), 1, 1), gp_Dir(r.uniform(-1, 1), r.uniform(-1, 1), 1.1)), r.uniform(-3, 3));
  m.SetTranslation(gp_Vec(r.uniform(-far, far), r.uniform(-far, far), r.uniform(-far, far)));
  return TopLoc_Location(m * t);
}

occ::handle<Geom2d_Curve> closed2d(Rng& r, int kind, double u, double v, double q) {
  if (kind == 0) return new Geom2d_Circle(gp_Ax2d(gp_Pnt2d(u, v), gp_Dir2d(1, 0)), q);
  if (kind == 1) return new Geom2d_Ellipse(gp_Ax2d(gp_Pnt2d(u, v), gp_Dir2d(1, .4)), q, .4 * q);
  // A closed spline.
  NCollection_Array1<gp_Pnt2d> p(1, 6);
  NCollection_Array1<double> k(1, 7);
  NCollection_Array1<int> m(1, 7);
  for (int i = 1; i <= 6; ++i) p(i) = gp_Pnt2d(u + q * r.uniform(.7, 1.3) * std::cos(PI * i / 3), v + q * r.uniform(.7, 1.3) * std::sin(PI * i / 3));
  for (int i = 1; i <= 7; ++i) { k(i) = i; m(i) = 1; }
  return new Geom2d_BSplineCurve(p, k, m, 3, true);
}

/// The face of a closed curve in the parameters of a surface. The edge has no curve in space unless `build`.
TopoDS_Face trimmed(const occ::handle<Geom_Surface>& s, const occ::handle<Geom2d_Curve>& c, bool build, const occ::handle<Geom2d_Curve>& hole = nullptr) {
  BRepBuilderAPI_MakeFace f(s, BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(c, s).Edge()).Wire(), true);
  if (!hole.IsNull()) f.Add(TopoDS::Wire(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(hole, s).Edge()).Wire().Reversed()));
  if (build) BRepLib::BuildCurves3d(f);
  return f;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) return 2;
  folder = argv[1];
  known = std::fopen((folder + "/known.tsv").c_str(), "w");
  Rng r(argc > 2 ? std::atoi(argv[2]) : 4242);
  BRep_Builder build;
  NCollection_Array2<gp_Pnt> grid(1, 6, 1, 6);
  for (int i = 1; i <= 6; ++i) for (int j = 1; j <= 6; ++j) grid(i, j) = gp_Pnt(3 * i, 3 * j, r.uniform(-1, 1));
  const occ::handle<Geom_BSplineSurface> net = GeomAPI_PointsToBSplineSurface(grid, 3, 5, GeomAbs_C2, 1e-3).Surface();
  NCollection_Array1<gp_Pnt> row(1, 6);
  for (int i = 1; i <= 6; ++i) row(i) = gp_Pnt(r.uniform(3, 6), 0, 2 * i);
  const occ::handle<Geom_BSplineCurve> spline = GeomAPI_PointsToBSpline(row, 3, 3).Curve();
  const std::vector<std::pair<std::string, occ::handle<Geom_Curve>>> curves = {
      {"line", new Geom_TrimmedCurve(new Geom_Line(gp_Pnt(4, 0, 0), gp_Dir(.2, 0, 1)), 0, 9)},
      {"circle", new Geom_Circle(gp_Ax2(gp_Pnt(8, 0, 0), gp_Dir(0, 1, 0)), 3)},
      {"arc", new Geom_TrimmedCurve(new Geom_Circle(gp_Ax2(gp_Pnt(8, 0, 0), gp_Dir(0, 1, 0)), 3), .5, 4)},
      {"arc-back", new Geom_TrimmedCurve(new Geom_Circle(gp_Ax2(gp_Pnt(8, 0, 0), gp_Dir(0, 1, 0)), 3), 1, 5, false)},
      {"ellipse", new Geom_Ellipse(gp_Ax2(gp_Pnt(8, 0, 0), gp_Dir(0, 1, 0)), 4, 1)},
      {"spline", spline},
      {"part-of-spline", new Geom_TrimmedCurve(spline, .1, .7)},
      {"offset-of-spline", new Geom_OffsetCurve(spline, .4, gp_Dir(0, 1, 0))},
      {"part-of-offset", new Geom_TrimmedCurve(new Geom_OffsetCurve(new Geom_Ellipse(gp_Ax2(gp_Pnt(12, 0, 0), gp_Dir(0, 1, 0)), 5, 3), .7, gp_Dir(0, 1, 0)), .3, 4)}};
  std::vector<std::pair<std::string, occ::handle<Geom_Surface>>> surfaces = {
      {"plane", new Geom_Plane(gp_Ax3(gp_Pnt(1, 2, 3), gp_Dir(1, 1, 1)))}, {"cylinder", new Geom_CylindricalSurface(gp_Ax3(), 5)},
      {"cone", new Geom_ConicalSurface(gp_Ax3(), .4, 5)}, {"sphere", new Geom_SphericalSurface(gp_Ax3(), 5)},
      {"torus", new Geom_ToroidalSurface(gp_Ax3(), 7, 2)}, {"net", net}, {"left-torus", new Geom_ToroidalSurface(gp_Ax3(gp_Ax2(gp_Pnt(3, 2, 1), gp_Dir(0, 1, 1))), 7, 2)}};
  for (const auto& [n, c] : curves) {
    surfaces.push_back({"extruded-" + n, new Geom_SurfaceOfLinearExtrusion(c, gp_Dir(.1, 1, .2))});
    surfaces.push_back({"revolved-" + n, new Geom_SurfaceOfRevolution(c, gp::OZ())});
  }
  const size_t simple = surfaces.size();
  for (size_t i = 0; i < simple; ++i) {
    surfaces.push_back({"offset-" + surfaces[i].first, new Geom_OffsetSurface(surfaces[i].second, i % 2 ? .3 : -.3)});
    double a, b, c, d;
    surfaces[i].second->Bounds(a, b, c, d);
    const auto part = [](double lo, double hi) { return std::abs(lo) > 1e50 || std::abs(hi) > 1e50 ? std::make_pair(-2., 3.) : std::make_pair(lo + .15 * (hi - lo), lo + .8 * (hi - lo)); };
    const auto [u1, u2] = part(a, b);
    const auto [v1, v2] = part(c, d);
    surfaces.push_back({"part-of-" + surfaces[i].first, new Geom_RectangularTrimmedSurface(surfaces[i].second, u1, u2, v1, v2)});
  }
  for (const auto& [name, s] : surfaces) {
    double a, b, c, d;
    s->Bounds(a, b, c, d);
    if (std::abs(a) > 1e50 || std::abs(b) > 1e50) a = -3, b = 4;
    if (std::abs(c) > 1e50 || std::abs(d) > 1e50) c = -3, d = 4;
    with("whole-" + name, [&] { return BRepBuilderAPI_MakeFace(s, a, b, c, d, 1e-6).Face(); });
    const double u = (a + b) / 2, v = (c + d) / 2, q = .3 * std::min(b - a, d - c);
    for (int kind = 0; kind < 3; ++kind) {
      with("bare-edge-" + std::to_string(kind) + "-" + name, [&] { return trimmed(s, closed2d(r, kind, u, v, q), false, closed2d(r, 0, u, v, .2 * q)); });
      with("trimmed-" + std::to_string(kind) + "-" + name, [&] { return trimmed(s, closed2d(r, kind, u, v, q), true, closed2d(r, 2, u, v, .2 * q)); });
    }
  }
  for (int k = 0; k < 8; ++k) {
    const std::string n = std::to_string(k);
    const occ::handle<Geom_Surface> s = surfaces[k].second;
    with("no-wire-" + n, [&] { TopoDS_Face f; build.MakeFace(f, s, 1e-7); return f; });
    with("bare-edge-beside-a-box-" + n, [&] { return all({BRepPrimAPI_MakeBox(gp_Pnt(20, 0, 0), 1, 2, 3).Shape(), trimmed(s, closed2d(r, 1 + k % 2, 1, 1, .5), false)}); });
    with("free-edge-of-surface-" + n, [&] { return BRepBuilderAPI_MakeEdge(closed2d(r, k % 3, 1, 1, .5), s).Edge(); });
    with("only-inner-edge-" + n, [&] {
      TopoDS_Face f;
      build.MakeFace(f, s, 1e-7);
      const TopoDS_Edge e = BRepBuilderAPI_MakeEdge(new Geom2d_Line(gp_Pnt2d(.5, .5), gp_Dir2d(1, .3)), s, 0, 1).Edge();
      BRepLib::BuildCurves3d(e);
      build.Add(f, BRepBuilderAPI_MakeWire(e).Wire().Oriented(k % 2 ? TopAbs_INTERNAL : TopAbs_EXTERNAL));
      return f;
    });
  }
  for (int k = 0; k < 6; ++k) {
    // A face on a plane whose edge has no curve in its parameters, and does not lie quite in the plane.
    const std::vector<occ::handle<Geom_Curve>> flat = {
        new Geom_Circle(gp::XOY(), 5), new Geom_Ellipse(gp::XOY(), 5, 2), new Geom_BezierCurve([] { NCollection_Array1<gp_Pnt> p(1, 5); p(1) = p(5) = gp_Pnt(0, 0, 0); p(2) = gp_Pnt(5, 0, 0); p(3) = gp_Pnt(5, 9, 0); p(4) = gp_Pnt(-3, 6, 0); return p; }()),
        new Geom_OffsetCurve(new Geom_Ellipse(gp::XOY(), 5, 3), 1, gp::DZ())};
    const double tilt = k ? std::pow(10., -15 + 2 * k) : 0;
    for (size_t c = 0; c < flat.size(); ++c) {
      with("tilted-" + std::to_string(k) + "-" + std::to_string(c), [&] {
        TopoDS_Face f;
        build.MakeFace(f, new Geom_Plane(gp_Ax3(gp_Pnt(0, 0, 0), gp_Dir(tilt, 0, 1), gp_Dir(1, .2, 0))), 1e-7);
        build.Add(f, BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(flat[c]).Edge()).Wire());
        return all({f, BRepPrimAPI_MakeBox(gp_Pnt(20, 0, 0), 1, 2, 3).Shape()});
      });
    }
  }
  with("half-space", [&] { return BRepPrimAPI_MakeHalfSpace(BRepBuilderAPI_MakeFace(gp_Pln(), -5, 5, -5, 5).Face(), gp_Pnt(0, 0, 1)).Solid(); });
  with("endless-plane", [&] { return BRepBuilderAPI_MakeFace(gp_Pln()).Face(); });
  with("endless-cylinder", [&] { return BRepBuilderAPI_MakeFace(new Geom_CylindricalSurface(gp_Ax3(), 5), 0, 2 * PI, 0, 2e100, 1e-7).Face(); });
  with("endless-line", [&] { return all({BRepBuilderAPI_MakeEdge(gp_Lin(gp_Pnt(1, 2, 3), gp::DX())).Edge(), BRepPrimAPI_MakeBox(1, 2, 3).Shape()}); });
  with("nothing", [&] { return all({}); });
  with("vertex", [&] { TopoDS_Vertex v; build.MakeVertex(v, gp_Pnt(1, 2, 3), 1e-7); return v; });
  with("empty-solid", [&] { TopoDS_Solid s; build.MakeSolid(s); return s; });
  for (int k = 0; k < 6; ++k) {
    const std::string n = std::to_string(k);
    const TopoDS_Shape a = k % 3 == 0 ? BRepPrimAPI_MakeCone(4, .7 + k, 6).Shape() : k % 3 == 1 ? BRepPrimAPI_MakeSphere(3).Shape() : BRepPrimAPI_MakeTorus(6, 2, 3).Shape();
    with("twice-" + n, [&] { return all({a, a.Reversed(), a}); });
    with("faces-in-places-" + n, [&] {
      // The faces and the edges of one body in many places, nested.
      std::vector<TopoDS_Shape> v;
      for (TopExp_Explorer f(a, TopAbs_FACE); f.More(); f.Next()) v.push_back(f.Current().Moved(place(r, 5)));
      for (TopExp_Explorer e(a, TopAbs_EDGE); e.More(); e.Next()) v.push_back(e.Current().Moved(place(r, 5)));
      const TopoDS_Shape one = all(v).Moved(place(r, 50));
      return all({one, one.Moved(place(r, 50)).Reversed(), a});
    });
    with("wire-moved-" + n, [&] {
      // A plane face that is moved as a whole, its wire back again.
      const TopLoc_Location l = place(r, 20);
      TopoDS_Face f;
      build.MakeFace(f, new Geom_Plane(gp::XOY()), 1e-7);
      const TopoDS_Shape w = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Elips(gp::XOY(), 5, 2 + .4 * k)).Edge()).Wire();
      build.Add(f, w.Moved(l).Moved(l.Inverted()));
      return f.Moved(l);
    });
    with("external-edges-" + n, [&] {
      TopoDS_Face f = BRepBuilderAPI_MakeFace(gp_Pln(), BRepBuilderAPI_MakePolygon(gp_Pnt(0, 0, 0), gp_Pnt(9, 0, 0), gp_Pnt(9, 9, 0), gp_Pnt(0, 9, 0), true).Wire()).Face();
      const TopoDS_Wire w = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(4, 4, 0), gp::DZ()), 2)).Edge()).Wire();
      build.Add(f, w.Oriented(k % 2 ? TopAbs_EXTERNAL : TopAbs_INTERNAL));
      if (k > 2) build.Add(f, BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Pnt(4, 4, 0), gp_Pnt(8, 8, 0)).Edge()).Wire().Oriented(TopAbs_INTERNAL));
      return f;
    });
    with("there-and-back-" + n, [&] {
      // A slit: one edge that the outer wire runs along twice.
      const gp_Pnt p[6] = {{0, 0, 0}, {9, 0, 0}, {9, 9, 0}, {0, 9, 0}, {0, 5, 0}, {4 + .5 * k, 5, 0}};
      std::vector<TopoDS_Vertex> v(6);
      for (int i = 0; i < 6; ++i) build.MakeVertex(v[i], p[i], 1e-7);
      const auto edge = [&](int i, int j) { return BRepBuilderAPI_MakeEdge(v[i], v[j]).Edge(); };
      const TopoDS_Edge slit = edge(4, 5);
      TopoDS_Wire w;
      build.MakeWire(w);
      for (const TopoDS_Shape& e : std::vector<TopoDS_Shape>{edge(0, 1), edge(1, 2), edge(2, 3), edge(3, 4), slit, slit.Reversed(), edge(4, 0)}) build.Add(w, e);
      w.Closed(true);
      return BRepBuilderAPI_MakeFace(gp_Pln(), w).Face();
    });
    with("shared-wall-" + n, [&] {
      // Two blocks that have one face in common, and three walls on one edge.
      const TopoDS_Shape one = BRepPrimAPI_MakeBox(3 + k, 4., 5.).Shape();
      TopoDS_CompSolid c;
      build.MakeCompSolid(c);
      build.Add(c, one);
      TopExp_Explorer f(one, TopAbs_FACE);
      build.Add(c, BRepPrimAPI_MakePrism(f.Current(), gp_Vec(-3, 0, 0)).Shape());
      TopExp_Explorer e(one, TopAbs_EDGE);
      return all({c, BRepPrimAPI_MakePrism(e.Current(), gp_Vec(-2, -2, -.5)).Shape(), BRepPrimAPI_MakePrism(e.Current(), gp_Vec(2, -3, .5)).Shape()});
    });
    with("wrong-order-" + n, [&] {
      // The edges of a wire in any order, one of them turned round or missing.
      std::vector<TopoDS_Edge> v;
      std::vector<gp_Pnt> p;
      for (int i = 0; i < 7; ++i) p.push_back(gp_Pnt(5 * std::cos(i * .9), 4 * std::sin(i * .9), 0));
      for (int i = 0; i < 7; ++i) v.push_back(BRepBuilderAPI_MakeEdge(p[i], p[(i + 1) % 7]).Edge());
      TopoDS_Wire w;
      build.MakeWire(w);
      for (int i = 0; i < 7; ++i) { const TopoDS_Edge e = v[(3 * i) % 7]; if (k == 4 && i == 2) continue; build.Add(w, k == 5 && i == 2 ? e.Reversed() : TopoDS_Shape(e)); }
      TopoDS_Face f;
      build.MakeFace(f, new Geom_Plane(gp::XOY()), 1e-7);
      build.Add(f, w);
      if (k % 2) f.Reverse();
      return f;
    });
    with("edge-in-places-" + n, [&] {
      // Edges that lie in a place of their own in the wire of a face on a plane.
      const TopoDS_Edge e = BRepBuilderAPI_MakeEdge(gp_Pnt(0, 0, 0), gp_Pnt(4, 0, 0)).Edge();
      TopoDS_Wire w;
      build.MakeWire(w);
      for (int i = 0; i < 4; ++i) {
        gp_Trsf t;
        t.SetRotation(gp_Ax1(gp_Pnt(2, 2, 0), gp::DZ()), i * PI / 2);
        build.Add(w, e.Moved(TopLoc_Location(t)));
      }
      TopoDS_Face f;
      build.MakeFace(f, new Geom_Plane(gp::XOY()), 1e-7);
      build.Add(f, w);
      return f.Moved(k ? place(r, 9) : TopLoc_Location());
    });
    with("huge-tolerance-" + n, [&] {
      const TopoDS_Shape s = BRepBuilderAPI_Copy(a).Shape();
      for (TopExp_Explorer f(s, TopAbs_FACE); f.More(); f.Next()) build.UpdateFace(TopoDS::Face(f.Current()), .1 * (k + 1));
      return s;
    });
    with("infinite-tolerance-" + n, [&] {
      const TopoDS_Shape s = BRepBuilderAPI_Copy(a).Shape();
      for (TopExp_Explorer f(s, TopAbs_EDGE); f.More(); f.Next()) build.UpdateEdge(TopoDS::Edge(f.Current()), 1. + 3 * k);
      for (TopExp_Explorer f(s, TopAbs_VERTEX); f.More(); f.Next()) build.UpdateVertex(TopoDS::Vertex(f.Current()), 1. + 3 * k);
      return s;
    });
  }
  std::fclose(known);
  std::printf("%d shapes\n", written);
  return 0;
}
