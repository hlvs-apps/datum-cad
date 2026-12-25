// Shapes for oracle/meshcheck.cpp: bodies whose volume and surface a formula gives, bodies like those that datum makes, and
// shapes that are hard to mesh.
//
//   meshcheck_gen <folder> [seed]     writes <folder>/<name>.brep, and <folder>/known.tsv: name, volume, surface, size
#include "oracle.hxx"

#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_NurbsConvert.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepLib.hxx>
#include <BRepOffsetAPI_MakePipe.hxx>
#include <BRepOffsetAPI_MakePipeShell.hxx>
#include <BRepOffsetAPI_MakeThickSolid.hxx>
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
#include <Bnd_Box.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_Circle.hxx>
#include <Geom2d_Line.hxx>
#include <GeomAPI_Interpolate.hxx>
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
#include <Geom_Plane.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_SurfaceOfLinearExtrusion.hxx>
#include <Geom_SurfaceOfRevolution.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <NCollection_HArray1.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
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

#include <cmath>
#include <functional>

using oracle::Rng;

namespace {

std::string folder;
FILE* known = nullptr;
int written = 0;

const double PI = M_PI;

struct Body {
  TopoDS_Shape s;
  double volume = -1, area = -1;  // -1: not known
};

void put(const std::string& name, const Body& b) {
  if (b.s.IsNull()) { std::fprintf(stderr, "%s: null\n", name.c_str()); return; }
  BRepTools::Write(b.s, (folder + "/" + name + ".brep").c_str(), false, false, TopTools_FormatVersion_VERSION_3);
  Bnd_Box box;
  BRepBndLib::AddOptimal(b.s, box, false, false);
  std::fprintf(known, "%s\t%.17g\t%.17g\t%.4g\n", name.c_str(), b.volume, b.area, std::sqrt(box.SquareExtent()));
  ++written;
}

void with(const std::string& name, const std::function<Body()>& make) {
  try { put(name, make()); } catch (const Standard_Failure& e) { std::fprintf(stderr, "%s: %s\n", name.c_str(), e.what()); }
}

/// A place in space: turned about any axis, moved, and scaled by `scale`; mirrored where it is negative.
gp_Trsf place(Rng& r, double far, double scale) {
  gp_Trsf turn, move, size;
  turn.SetRotation(gp_Ax1(gp::Origin(), gp_Dir(r.uniform(-1, 1), r.uniform(-1, 1), 1.1)), r.uniform(-3, 3));
  move.SetTranslation(gp_Vec(r.uniform(-far, far), r.uniform(-far, far), r.uniform(-far, far)));
  if (scale < 0) {
    gp_Trsf mirror;
    mirror.SetMirror(gp_Ax2(gp::Origin(), gp_Dir(r.uniform(-1, 1), .3, r.uniform(-1, 1))));
    size.SetScale(gp::Origin(), -scale);
    size = size * mirror;
  } else {
    size.SetScale(gp::Origin(), scale);
  }
  return move * turn * size;
}

Body placed(const Body& b, const gp_Trsf& t, bool copy) {
  const double s = std::abs(t.ScaleFactor());
  return {BRepBuilderAPI_Transform(b.s, t, copy).Shape(), b.volume < 0 ? -1 : b.volume * s * s * s, b.area < 0 ? -1 : b.area * s * s};
}

TopoDS_Wire wire(const std::vector<TopoDS_Edge>& e) {
  BRepBuilderAPI_MakeWire w;
  for (const TopoDS_Edge& x : e) w.Add(x);
  return w.Wire();
}

/// The enclosed area, its first moment about the y axis, and the length of a closed row of curves in the plane z = const.
/// Gauss's rule with 5 points on many parts of each span.
struct Moments { double area = 0, mx = 0, length = 0, length_x = 0; };
Moments moments(const std::vector<TopoDS_Edge>& edges, int first = 1, int second = 2) {
  static const double X[5] = {0, .5384693101056831, -.5384693101056831, .9061798459386640, -.9061798459386640};
  static const double W[5] = {.5688888888888889, .4786286704993665, .4786286704993665, .2369268850561891, .2369268850561891};
  Moments m;
  for (const TopoDS_Edge& e : edges) {
    double a, b;
    const occ::handle<Geom_Curve> c = BRep_Tool::Curve(e, a, b);
    const double sign = e.Orientation() == TopAbs_REVERSED ? -1 : 1;
    const int parts = 2000;
    for (int i = 0; i < parts; ++i) {
      const double lo = a + (b - a) * i / parts, half = (b - a) / parts / 2;
      for (int k = 0; k < 5; ++k) {
        gp_Pnt p;
        gp_Vec v;
        c->D1(lo + half * (1 + X[k]), p, v);
        const double x = p.Coord(first), dy = v.Coord(second), w = W[k] * half;
        m.area += sign * w * x * dy;
        m.mx += sign * w * x * x / 2 * dy;
        m.length += w * v.Magnitude();
        m.length_x += w * v.Magnitude() * x;
      }
    }
  }
  return m;
}

/// A closed smooth curve through points round the origin, in the plane of `at`.
TopoDS_Edge blob(Rng& r, int n, double size, double rough, const gp_Ax2& at) {
  occ::handle<NCollection_HArray1<gp_Pnt>> p = new NCollection_HArray1<gp_Pnt>(1, n);
  for (int i = 1; i <= n; ++i) {
    const double a = 2 * PI * i / n, q = size * (1 + r.uniform(-rough, rough));
    p->SetValue(i, at.Location().Translated(gp_Vec(at.XDirection()) * q * std::cos(a) + gp_Vec(at.YDirection()) * q * std::sin(a)));
  }
  GeomAPI_Interpolate f(p, true, 1e-9);
  f.Perform();
  return BRepBuilderAPI_MakeEdge(f.Curve()).Edge();
}

/// The outline of a letter: straight lines and quadratic Bezier curves round `x`, as fonts have them.
std::vector<TopoDS_Edge> letter(Rng& r, int n, double x, double y, double size, bool round) {
  std::vector<gp_Pnt> on, off;
  for (int i = 0; i < n; ++i) {
    const double a = 2 * PI * (i + r.uniform(-.2, .2)) / n, q = size * r.uniform(.7, 1.1);
    on.push_back(gp_Pnt(x + q * std::cos(a), y + 1.4 * q * std::sin(a), 0));
  }
  std::vector<TopoDS_Edge> e;
  for (int i = 0; i < n; ++i) {
    const gp_Pnt a = on[i], b = on[(i + 1) % n];
    if (!round && i % 3 == 0) { e.push_back(BRepBuilderAPI_MakeEdge(a, b)); continue; }
    NCollection_Array1<gp_Pnt> p(1, 3);
    p(1) = a;
    p(2) = gp_Pnt(x + 1.12 * ((a.X() + b.X()) / 2 - x), y + 1.12 * ((a.Y() + b.Y()) / 2 - y), 0);
    p(3) = b;
    e.push_back(BRepBuilderAPI_MakeEdge(new Geom_BezierCurve(p)));
  }
  return e;
}

TopoDS_Face flat(const std::vector<TopoDS_Edge>& outer, const std::vector<std::vector<TopoDS_Edge>>& holes = {}) {
  BRepBuilderAPI_MakeFace f(gp_Pln(gp::XOY()), wire(outer));
  for (const auto& h : holes) f.Add(TopoDS::Wire(wire(h).Reversed()));
  return f.Face();
}

/// The prism on a flat face, whose volume and surface follow from its outline.
Body prism(const std::vector<TopoDS_Edge>& outer, const std::vector<std::vector<TopoDS_Edge>>& holes, double h) {
  Moments m = moments(outer);
  double area = std::abs(m.area), length = m.length;
  for (const auto& w : holes) { const Moments k = moments(w); area -= std::abs(k.area); length += k.length; }
  return {BRepPrimAPI_MakePrism(flat(outer, holes), gp_Vec(0, 0, h)).Shape(), area * h, 2 * area + length * h};
}

std::vector<TopoDS_Edge> polygon(const std::vector<gp_Pnt>& p) {
  std::vector<TopoDS_Edge> e;
  for (size_t i = 0; i < p.size(); ++i) e.push_back(BRepBuilderAPI_MakeEdge(p[i], p[(i + 1) % p.size()]));
  return e;
}
std::vector<TopoDS_Edge> circle(double x, double y, double q) { return {BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(x, y, 0), gp::DZ()), q))}; }

TopoDS_Shape all(const std::vector<TopoDS_Shape>& v) {
  TopoDS_Compound c;
  BRep_Builder b;
  b.MakeCompound(c);
  for (const TopoDS_Shape& s : v) b.Add(c, s);
  return c;
}

/// A thread's ridge: a triangle or trapezoid swept along a helix.
TopoDS_Shape helix_ridge(double radius, double pitch, double turns, double depth, bool trapezoid) {
  const occ::handle<Geom_CylindricalSurface> cyl = new Geom_CylindricalSurface(gp_Ax3(), radius);
  const occ::handle<Geom2d_Line> line = new Geom2d_Line(gp_Pnt2d(0, 0), gp_Dir2d(2 * PI, pitch));
  const double length = turns * std::hypot(2 * PI, pitch);
  const TopoDS_Edge e = BRepBuilderAPI_MakeEdge(line, cyl, 0, length).Edge();
  BRepLib::BuildCurves3d(e);
  const TopoDS_Wire spine = BRepBuilderAPI_MakeWire(e).Wire();
  BRepBuilderAPI_MakePolygon p;
  const double w = .4 * pitch;
  p.Add(gp_Pnt(radius - .05 * depth, 0, -w));
  if (trapezoid) { p.Add(gp_Pnt(radius + depth, 0, -.3 * w)); p.Add(gp_Pnt(radius + depth, 0, .3 * w)); }
  else p.Add(gp_Pnt(radius + depth, 0, 0));
  p.Add(gp_Pnt(radius - .05 * depth, 0, w));
  p.Close();
  BRepOffsetAPI_MakePipeShell sweep(spine);
  sweep.SetMode(gp_Dir(0, 0, 1));
  sweep.Add(p.Wire());
  sweep.Build();
  sweep.MakeSolid();
  return sweep.Shape();
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) return 2;
  folder = argv[1];
  known = std::fopen((folder + "/known.tsv").c_str(), "w");
  Rng r(argc > 2 ? std::atoi(argv[2]) : 777001);
  BRep_Builder build;

  // ---- bodies with a formula, each in a place of its own: near, far, tiny, large, mirrored, turned inside out.
  const int ROUNDS = 14;
  for (int k = 0; k < ROUNDS; ++k) {
    const std::string n = std::to_string(k);
    const double scales[7] = {1, -1, 1e-2, 40, -3, 1e3, .3};
    const double scale = scales[k % 7], far = k % 3 == 0 ? 0 : k % 3 == 1 ? 50 : 2000;
    const auto shape = [&](const std::string& name, const std::function<Body()>& make) {
      with(name + "-" + n, [&] {
        Body b = placed(make(), place(r, far * std::abs(scale), scale), k % 2);
        if (k % 5 == 4) b.s.Reverse(), b.volume = -b.volume;
        return b;
      });
    };
    const double a = r.uniform(2, 9), b = r.uniform(1, 2), h = r.uniform(1, 30);
    shape("cylinder", [&] { return Body{BRepPrimAPI_MakeCylinder(a, h).Shape(), PI * a * a * h, 2 * PI * a * (a + h)}; });
    shape("cylinder-part", [&] {
      const double w = r.uniform(.3, 5.9);
      return Body{BRepPrimAPI_MakeCylinder(a, h, w).Shape(), w / 2 * a * a * h, w * a * a + w * a * h + 2 * a * h};
    });
    shape("cone", [&] {
      const double l = std::hypot(a - b, h);
      return Body{BRepPrimAPI_MakeCone(a, b, h).Shape(), PI * h / 3 * (a * a + a * b + b * b), PI * (a * a + b * b + (a + b) * l)};
    });
    shape("cone-tip", [&] { return Body{BRepPrimAPI_MakeCone(k % 2 ? 0 : a, k % 2 ? a : 0, h).Shape(), PI * h / 3 * a * a, PI * a * (a + std::hypot(a, h))}; });
    shape("cone-part", [&] {
      const double w = r.uniform(.5, 5.5);
      return Body{BRepPrimAPI_MakeCone(a, 0, h, w).Shape(), w / 2 * h / 3 * a * a, w / 2 * a * (a + std::hypot(a, h)) + a * h};
    });
    shape("sphere", [&] { return Body{BRepPrimAPI_MakeSphere(a).Shape(), 4 * PI / 3 * a * a * a, 4 * PI * a * a}; });
    shape("sphere-zone", [&] {
      const double v1 = -.7, v2 = r.uniform(-.4, 1.3), z1 = a * std::sin(v1), z2 = a * std::sin(v2);
      const auto f = [&](double z) { return PI * (a * a * z - z * z * z / 3); };
      const auto q = [&](double z) { return PI * (a * a - z * z); };
      return Body{BRepPrimAPI_MakeSphere(a, v1, v2, 2 * PI).Shape(), f(z2) - f(z1), q(z1) + q(z2) + 2 * PI * a * (z2 - z1)};
    });
    shape("torus", [&] { return Body{BRepPrimAPI_MakeTorus(a + 2, b).Shape(), 2 * PI * PI * (a + 2) * b * b, 4 * PI * PI * (a + 2) * b}; });
    shape("torus-part", [&] {
      const double w = r.uniform(.4, 6);
      return Body{BRepPrimAPI_MakeTorus(a + 2, b, w).Shape(), w * PI * (a + 2) * b * b, w * 2 * PI * (a + 2) * b + 2 * PI * b * b};
    });
    shape("ellipse-prism", [&] {
      const TopoDS_Edge e = BRepBuilderAPI_MakeEdge(gp_Elips(gp::XOY(), a, a * r.uniform(.05, .95)));
      return prism({e}, {}, h);
    });
    shape("blob-prism", [&] { return prism({blob(r, 5 + k, a, .25, gp::XOY())}, {}, h); });
    shape("blob-ring-prism", [&] { return prism({blob(r, 7 + k % 4, a, .2, gp::XOY())}, {{blob(r, 5, a / 3, .2, gp::XOY())}}, h / 6); });
    shape("text-prism", [&] {
      // An O with its hole, and letters without one.
      Body one = prism(letter(r, 8 + k, 0, 0, a, true), {letter(r, 6, 0, 0, a / 2, true)}, b);
      Body two = prism(letter(r, 5 + k % 5, 4 * a, 0, a, false), {}, b);
      return Body{all({one.s, two.s}), one.volume + two.volume, one.area + two.area};
    });
    shape("plate", [&] {
      // Bores in a grid, some of them very near to each other or to the border.
      std::vector<std::vector<TopoDS_Edge>> holes;
      const int m = 1 + k % 6;
      for (int i = 0; i < m * m; ++i) holes.push_back(circle(5 + 10 * (i % m), 5 + 10 * (i / m), i % 5 == 2 ? 4.9995 : r.uniform(.5, 4.9)));
      return prism(polygon({{0, 0, 0}, {10. * m, 0, 0}, {10. * m, 10. * m, 0}, {0, 10. * m, 0}}), holes, b);
    });
    shape("star", [&] {
      std::vector<gp_Pnt> p;
      const int m = 5 + 6 * k;
      for (int i = 0; i < m; ++i) { const double t = 2 * PI * i / m, q = r.uniform(.2, 1) * a; p.push_back(gp_Pnt(q * std::cos(t), q * std::sin(t), 0)); }
      return prism(polygon(p), {}, h);
    });
    shape("spline-ring", [&] {
      // A closed curve in the plane xz turned round the axis z: Pappus.
      const double off = 3 * a, w = k % 2 ? 2 * PI : r.uniform(.5, 5.5);
      const TopoDS_Edge e = blob(r, 6 + k % 5, a, .2, gp_Ax2(gp_Pnt(off, 0, 0), gp_Dir(0, -1, 0), gp_Dir(1, 0, 0)));
      const Moments m = moments({e}, 1, 3);
      const TopoDS_Face f = BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeWire(e).Wire(), true).Face();
      const double ends = k % 2 ? 0 : 2 * std::abs(m.area);
      return Body{BRepPrimAPI_MakeRevol(f, gp::OZ(), w).Shape(), w * std::abs(m.mx), w * m.length_x + ends};
    });
    shape("turned-profile", [&] {
      // Lines and arcs that touch the axis: a cone tip, a cylinder, a rounded shoulder, a dome with its pole.
      const double q = 2 * b;
      const gp_Pnt p0(0, 0, 0), p1(a, 0, a), p2(a, 0, a + h), p3(a + q, 0, a + h + q), p4(a + q, 0, a + 2 * h + q), p5(0, 0, a + 2 * h + q + (a + q));
      const std::vector<TopoDS_Edge> e = {
          BRepBuilderAPI_MakeEdge(p0, p1), BRepBuilderAPI_MakeEdge(p1, p2),
          BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(a + q, 0, a + h), gp_Dir(0, 1, 0), gp_Dir(-1, 0, 0)), q), p2, p3),
          BRepBuilderAPI_MakeEdge(p3, p4),
          BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(0, 0, a + 2 * h + q), gp_Dir(0, -1, 0), gp_Dir(1, 0, 0)), a + q), p4, p5),
          BRepBuilderAPI_MakeEdge(p5, p0)};
      const Moments m = moments(e, 1, 3);
      return Body{BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeFace(wire(e), true).Face(), gp::OZ()).Shape(), 2 * PI * std::abs(m.mx), 2 * PI * m.length_x};
    });
    shape("rounded-box", [&] {
      const double x = 10 + a, y = 8 + a, z = 5 + b, q = r.uniform(.2, 2.4);
      const TopoDS_Shape s = BRepPrimAPI_MakeBox(x, y, z).Shape();
      BRepFilletAPI_MakeFillet f(s);
      for (TopExp_Explorer e(s, TopAbs_EDGE); e.More(); e.Next()) f.Add(q, TopoDS::Edge(e.Current()));
      const double i = x - 2 * q, j = y - 2 * q, l = z - 2 * q;
      return Body{f.Shape(), i * j * l + 2 * q * (i * j + j * l + i * l) + PI * q * q * (i + j + l) + 4 * PI / 3 * q * q * q,
                  2 * (i * j + j * l + i * l) + 2 * PI * q * (i + j + l) + 4 * PI * q * q};
    });
    shape("ring-of-a-ball", [&] {
      // A ball with a bore through its middle: the volume depends on the height only.
      const double q = a * r.uniform(.1, .95), l = 2 * std::sqrt(a * a - q * q);
      const TopoDS_Shape s = BRepAlgoAPI_Cut(BRepPrimAPI_MakeSphere(a).Shape(), BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, -2 * a), gp::DZ()), q, 4 * a).Shape()).Shape();
      return Body{s, PI / 6 * l * l * l, 2 * PI * a * l + 2 * PI * q * l};
    });
    shape("two-cylinders", [&] {
      const gp_Ax2 x(gp_Pnt(-2 * a, 0, 0), gp::DX()), y(gp_Pnt(0, -2 * a, 0), gp::DY());
      const TopoDS_Shape s = BRepAlgoAPI_Common(BRepPrimAPI_MakeCylinder(x, a, 4 * a).Shape(), BRepPrimAPI_MakeCylinder(y, a, 4 * a).Shape()).Shape();
      return Body{s, 16. / 3 * a * a * a, 16 * a * a};
    });
    shape("boss-and-bore", [&] {
      // A plate with a boss, that has a stepped bore; and a bore whose wall is the wall of another cylinder.
      const double t = 3;
      TopoDS_Shape s = BRepAlgoAPI_Fuse(BRepPrimAPI_MakeBox(30, 20, t).Shape(), BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(10, 10, t), gp::DZ()), 6, h).Shape()).Shape();
      s = BRepAlgoAPI_Cut(s, BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(10, 10, -1), gp::DZ()), b, h + t + 2).Shape()).Shape();
      s = BRepAlgoAPI_Cut(s, BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(10, 10, t + h / 2), gp::DZ()), 4, h).Shape()).Shape();
      const double v = 600 * t + PI * 36 * h - PI * b * b * (t + h / 2) - PI * 16 * h / 2;
      const double f = 2 * 600 + 100 * t + 2 * PI * 6 * h + 2 * PI * b * (t + h / 2) + 2 * PI * 4 * h / 2 - 2 * PI * b * b;
      return Body{s, v, f};
    });
    shape("nurbs", [&] { return Body{BRepBuilderAPI_NurbsConvert(BRepPrimAPI_MakeCone(a, b, h).Shape()).Shape(), PI * h / 3 * (a * a + a * b + b * b), PI * (a * a + b * b + (a + b) * std::hypot(a - b, h))}; });
    shape("nurbs-ball", [&] { return Body{BRepBuilderAPI_NurbsConvert(BRepPrimAPI_MakeSphere(a).Shape()).Shape(), 4 * PI / 3 * a * a * a, 4 * PI * a * a}; });
    shape("nurbs-torus", [&] { return Body{BRepBuilderAPI_NurbsConvert(BRepPrimAPI_MakeTorus(a + 2, b).Shape()).Shape(), 2 * PI * PI * (a + 2) * b * b, 4 * PI * PI * (a + 2) * b}; });
  }

  // ---- bodies like those that datum makes, without a formula
  for (int k = 0; k < 6; ++k) {
    const std::string n = std::to_string(k);
    with("housing-" + n, [&] {
      const TopoDS_Shape s = BRepPrimAPI_MakeBox(40 + k, 30., 20.).Shape();
      BRepFilletAPI_MakeFillet f(s);
      int i = 0;
      for (TopExp_Explorer e(s, TopAbs_EDGE); e.More(); e.Next(), ++i) if (i % 2 == 0 && i % 7 != 5) f.Add(1.5 + .5 * k, TopoDS::Edge(e.Current()));
      const TopoDS_Shape outer = f.Shape();
      NCollection_List<TopoDS_Shape> open;
      double top = -1e9;
      TopoDS_Shape lid;
      for (TopExp_Explorer e(outer, TopAbs_FACE); e.More(); e.Next()) {
        const occ::handle<Geom_Plane> p = occ::down_cast<Geom_Plane>(BRep_Tool::Surface(TopoDS::Face(e.Current())));
        if (!p.IsNull() && std::abs(p->Axis().Direction().Z()) > .9 && p->Location().Z() > top) { top = p->Location().Z(); lid = e.Current(); }
      }
      open.Append(lid);
      BRepOffsetAPI_MakeThickSolid t;
      t.MakeThickSolidByJoin(outer, open, -1.2, 1e-3);
      TopoDS_Shape b = t.Shape();
      for (int j = 0; j < 4; ++j) {
        const gp_Ax2 at(gp_Pnt(6 + 26 * (j % 2), 6 + 17 * (j / 2), 0.5), gp::DZ());
        b = BRepAlgoAPI_Fuse(b, BRepPrimAPI_MakeCylinder(at, 3, 12).Shape()).Shape();
        b = BRepAlgoAPI_Cut(b, BRepPrimAPI_MakeCylinder(at, 1.25, 14).Shape()).Shape();
      }
      b = BRepAlgoAPI_Fuse(b, BRepPrimAPI_MakeBox(gp_Pnt(19, 1, 1), 1.5, 28, 8).Shape()).Shape();
      return Body{b};
    });
    with("thread-" + n, [&] { return Body{helix_ridge(4 + k, 1.25 + .25 * k, 2.3 + k, .7 + .1 * k, k % 2)}; });
    if (k < 3) with("bolt-" + n, [&] {
      const TopoDS_Shape core = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, -3), gp::DZ()), 4, 14).Shape();
      return Body{BRepAlgoAPI_Fuse(core, helix_ridge(4, 1.5, 4, .8, k % 2)).Shape()};
    });
    with("engraved-" + n, [&] {
      TopoDS_Shape s = BRepPrimAPI_MakeBox(60, 20, 4).Shape();
      for (int j = 0; j < 4; ++j) {
        std::vector<std::vector<TopoDS_Edge>> hole;
        if (j % 2) hole.push_back(letter(r, 5, 8 + 14 * j, 10, 2, true));
        gp_Trsf up;
        up.SetTranslation(gp_Vec(0, 0, 3));
        const TopoDS_Shape l = BRepPrimAPI_MakePrism(flat(letter(r, 6 + j + k, 8 + 14 * j, 10, 5, j % 3 != 0), hole), gp_Vec(0, 0, 3)).Shape().Moved(TopLoc_Location(up));
        s = k % 2 ? BRepAlgoAPI_Fuse(s, l).Shape() : BRepAlgoAPI_Cut(s, l).Shape();
      }
      return Body{s};
    });
    with("chamfered-" + n, [&] {
      const TopoDS_Shape s = BRepAlgoAPI_Cut(BRepPrimAPI_MakeCylinder(12, 9).Shape(), BRepPrimAPI_MakeCylinder(5 + .5 * k, 9).Shape()).Shape();
      BRepFilletAPI_MakeChamfer f(s);
      int i = 0;
      for (TopExp_Explorer e(s, TopAbs_EDGE); e.More(); e.Next(), ++i) if (occ::handle<Geom_Circle> c = occ::down_cast<Geom_Circle>(BRep_Tool::Curve(TopoDS::Edge(e.Current()), *new double, *new double)); !c.IsNull() && i % 2 == 0) { try { f.Add(.5 + .2 * k, TopoDS::Edge(e.Current())); } catch (const Standard_Failure&) {} }
      return Body{f.Shape()};
    });
    with("funnel-" + n, [&] {
      BRepOffsetAPI_ThruSections t(true, k % 3 == 2);
      t.AddWire(wire(polygon({{-9, -9, 0}, {9, -9, 0}, {9, 9, 0}, {-9, 9, 0}})));
      t.AddWire(wire({TopoDS::Edge(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(k, 1, 12), gp::DZ()), 4)).Edge())}));
      if (k > 2) t.AddWire(wire({blob(r, 7, 4, .1, gp_Ax2(gp_Pnt(k, 0, 20), gp::DZ()))}));
      return Body{t.Shape()};
    });
    with("bent-tube-" + n, [&] {
      NCollection_Array1<gp_Pnt> p(1, 5);
      for (int i = 1; i <= 5; ++i) p(i) = gp_Pnt(7 * i, r.uniform(-9, 9), r.uniform(-9, 9));
      const occ::handle<Geom_BezierCurve> c = new Geom_BezierCurve(p);
      gp_Pnt at;
      gp_Vec v;
      c->D1(0, at, v);
      const gp_Ax2 ax(at, v);
      BRepBuilderAPI_MakeFace f(gp_Pln(ax), BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(ax, 1.5)).Edge()).Wire());
      f.Add(TopoDS::Wire(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(ax, 1.1)).Edge()).Wire().Reversed()));
      return Body{BRepOffsetAPI_MakePipe(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(c).Edge()).Wire(), f.Face()).Shape()};
    });
    with("crossed-" + n, [&] {
      TopoDS_Shape s = BRepPrimAPI_MakeCylinder(5, 20).Shape();
      s = BRepAlgoAPI_Fuse(s, BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(-12, .3 * k, 9), gp_Dir(1, .1, 0)), 3, 1, 20).Shape()).Shape();
      s = BRepAlgoAPI_Cut(s, BRepPrimAPI_MakeSphere(gp_Pnt(3, 0, 18), 3 + .2 * k).Shape()).Shape();
      s = BRepAlgoAPI_Cut(s, BRepPrimAPI_MakeTorus(gp_Ax2(gp_Pnt(0, 0, 4), gp::DZ()), 5, 1).Shape()).Shape();
      return Body{s};
    });
    with("tangent-" + n, [&] {
      // A bore that touches the side of the block from inside, and a cylinder that stands on its edge.
      TopoDS_Shape s = BRepAlgoAPI_Cut(BRepPrimAPI_MakeBox(20, 10, 5).Shape(), BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(6, 3 + 1e-4 * k, -1), gp::DZ()), 3, 9).Shape()).Shape();
      s = BRepAlgoAPI_Fuse(s, BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(15, 5, 5), gp::DZ()), 5, 3).Shape()).Shape();
      return Body{s};
    });
  }

  // ---- faces that are hard
  const auto trimmed = [&](const occ::handle<Geom_Surface>& s, double u, double v, double q) {
    const TopoDS_Edge e = BRepBuilderAPI_MakeEdge(new Geom2d_Circle(gp_Ax2d(gp_Pnt2d(u, v), gp_Dir2d(1, 0)), q), s).Edge();
    const TopoDS_Face f = BRepBuilderAPI_MakeFace(s, BRepBuilderAPI_MakeWire(e).Wire(), true).Face();
    BRepLib::BuildCurves3d(f);
    return f;
  };
  const auto net = [&](int m, double rough, double size, int least, int most) {
    NCollection_Array2<gp_Pnt> p(1, m, 1, m);
    for (int i = 1; i <= m; ++i) for (int j = 1; j <= m; ++j) p(i, j) = gp_Pnt(size * i / m, size * j / m, size * rough * r.uniform(-1, 1));
    return GeomAPI_PointsToBSplineSurface(p, least, most, GeomAbs_C1, 1e-4 * size).Surface();
  };
  for (int k = 0; k < 10; ++k) {
    const std::string n = std::to_string(k);
    const double z = std::pow(10, k % 5 - 2);
    with("net-" + n, [&] { return Body{BRepBuilderAPI_MakeFace(net(5 + k, .1, 10 * z, 3, 3 + k % 5), 1e-6).Face()}; });
    with("net-cap-" + n, [&] { const occ::handle<Geom_BSplineSurface> s = net(6, .15, 10 * z, 3, 5); double a, b, c, d; s->Bounds(a, b, c, d); return Body{trimmed(s, (a + b) / 2, (c + d) / 2, (b - a) * (.1 + .035 * k))}; });
    with("low-continuity-" + n, [&] {
      // Edges and places without a tangent inside.
      NCollection_Array2<gp_Pnt> p(1, 7, 1, 5);
      for (int i = 1; i <= 7; ++i) for (int j = 1; j <= 5; ++j) p(i, j) = gp_Pnt(i * z, j * z, z * r.uniform(-.6, .6));
      NCollection_Array1<double> u(1, 3), v(1, 3);
      NCollection_Array1<int> mu(1, 3), mv(1, 3);
      u(1) = 0; u(2) = 1; u(3) = 3; mu(1) = 4; mu(2) = 3; mu(3) = 4;
      v(1) = 0; v(2) = 1; v(3) = 2; mv(1) = 3; mv(2) = 2; mv(3) = 3;
      return Body{BRepBuilderAPI_MakeFace(new Geom_BSplineSurface(p, u, v, mu, mv, 3, 2), 1e-6).Face()};
    });
    with("collapsed-" + n, [&] {
      // A spline surface whose one side is a single point.
      NCollection_Array2<gp_Pnt> p(1, 4, 1, 4);
      for (int i = 1; i <= 4; ++i) for (int j = 1; j <= 4; ++j) p(i, j) = gp_Pnt((i - 1) * (j - 1) * z, (j - 1) * 2 * z, (j - 1) * z * r.uniform(-.5, .5));
      return Body{BRepBuilderAPI_MakeFace(new Geom_BezierSurface(p), 1e-6).Face()};
    });
    with("over-the-seam-" + n, [&] {
      const occ::handle<Geom_Surface> s = k % 4 == 0 ? occ::handle<Geom_Surface>(new Geom_CylindricalSurface(gp_Ax3(), 4 * z)) : k % 4 == 1 ? occ::handle<Geom_Surface>(new Geom_ConicalSurface(gp_Ax3(), .3, 4 * z)) : k % 4 == 2 ? occ::handle<Geom_Surface>(new Geom_ToroidalSurface(gp_Ax3(), 5 * z, 2 * z)) : occ::handle<Geom_Surface>(new Geom_SphericalSurface(gp_Ax3(), 4 * z));
      return Body{trimmed(s, k % 2 ? 0 : 6.1, k % 3 == 0 ? .2 : 0, k % 4 == 3 ? 1 : .8)};
    });
    with("loose-" + n, [&] {
      // Edges whose curves have other parameters than their pcurves.
      const TopoDS_Shape s = BRepBuilderAPI_Copy(k % 2 ? BRepPrimAPI_MakeCone(4 * z, 2 * z, 7 * z).Shape() : BRepPrimAPI_MakeCylinder(4 * z, 7 * z).Shape()).Shape();
      for (TopExp_Explorer e(s, TopAbs_EDGE); e.More(); e.Next()) { build.SameParameter(TopoDS::Edge(e.Current()), false); if (k % 3 == 0) build.SameRange(TopoDS::Edge(e.Current()), false); }
      return Body{s};
    });
    with("coarse-tolerance-" + n, [&] {
      const TopoDS_Shape s = BRepBuilderAPI_Copy(BRepPrimAPI_MakeTorus(6 * z, 2 * z, .7 + .5 * k).Shape()).Shape();
      int i = 0;
      for (TopExp_Explorer e(s, TopAbs_EDGE); e.More(); e.Next(), ++i) if (i % 3 == 0) build.UpdateEdge(TopoDS::Edge(e.Current()), .05 * z);
      for (TopExp_Explorer e(s, TopAbs_VERTEX); e.More(); e.Next()) build.UpdateVertex(TopoDS::Vertex(e.Current()), .06 * z);
      return Body{s};
    });
    with("touching-holes-" + n, [&] {
      // Round holes that touch each other and the border in one point.
      BRepBuilderAPI_MakeFace f(gp_Pln(gp::XOY()), wire(polygon({{0, 0, 0}, {12 * z, 0, 0}, {12 * z, 6 * z, 0}, {0, 6 * z, 0}})));
      f.Add(TopoDS::Wire(wire(circle(3 * z, 3 * z, k % 2 ? 3 * z : 2 * z)).Reversed()));
      f.Add(TopoDS::Wire(wire(circle((k % 2 ? 8 : 6) * z, 3 * z, (k % 2 ? 2 : 1) * z)).Reversed()));
      return Body{f.Face()};
    });
    with("needle-" + n, [&] {
      // Faces thousands of times as long as wide.
      const double w = std::pow(10, -k % 5 - 1);
      return Body{all({BRepPrimAPI_MakeBox(100., w, 1.).Shape(), BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 5), gp::DX()), w, 300).Shape(), BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(0, 9, 5), gp::DX()), w, 2 * w, 100).Shape()})};
    });
    with("many-places-" + n, [&] {
      const TopoDS_Shape one = BRepPrimAPI_MakeCone(2 + k, 1, 3).Shape();
      std::vector<TopoDS_Shape> v;
      for (int i = 0; i < 4; ++i) v.push_back(one.Located(TopLoc_Location(place(r, 30, 1))));
      v[1].Reverse();
      const TopoDS_Shape c = all(v);
      return Body{all({c.Located(TopLoc_Location(place(r, 100, 1))), c, BRepBuilderAPI_MakeEdge(gp_Circ(gp::XOY(), 3)).Edge()})};
    });
    with("extruded-anything-" + n, [&] {
      // The curves lie anywhere, the direction is oblique.
      const TopoDS_Edge e = k % 3 == 0 ? BRepBuilderAPI_MakeEdge(gp_Elips(gp_Ax2(gp_Pnt(1, 2, 3), gp_Dir(.3, .2, 1)), 5 * z, z), .4 * k, .4 * k + 3).Edge()
                          : k % 3 == 1 ? blob(r, 5 + k, 4 * z, .3, gp_Ax2(gp_Pnt(100, 0, 0), gp_Dir(1, 1, 1))) : letter(r, 5, 0, 0, 3 * z, true)[0];
      return Body{BRepPrimAPI_MakePrism(e, gp_Vec(z * r.uniform(-2, 2), z * r.uniform(2, 5), z * 4)).Shape()};
    });
    with("revolved-anything-" + n, [&] {
      NCollection_Array1<gp_Pnt> p(1, 5);
      for (int i = 1; i <= 5; ++i) p(i) = gp_Pnt(k % 2 && (i == 1 || i == 5) ? 0 : z * r.uniform(1, 5), k % 3 == 2 ? z * r.uniform(-1, 1) : 0, i * z);
      NCollection_Array1<double> u(1, 3);
      NCollection_Array1<int> m(1, 3);
      u(1) = 0; u(2) = 1; u(3) = 2; m(1) = 4; m(2) = 1; m(3) = 4;
      return Body{BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeEdge(new Geom_BSplineCurve(p, u, m, 3)).Edge(), gp::OZ(), k < 5 ? 2 * PI : .6 * k - 2).Shape()};
    });
  }
  std::fclose(known);
  std::printf("%d shapes\n", written);
  return 0;
}
