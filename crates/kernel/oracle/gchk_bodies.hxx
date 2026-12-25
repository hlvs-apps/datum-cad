// Bodies as designs have them, each with a function that says without a kernel whether a point is inside: negative
// inside, and never farther from zero than the point is from the surface. Bodies without a formula have none.
#pragma once
#include "oracle.hxx"
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_NurbsConvert.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepLib.hxx>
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
#include <Geom2d_Line.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Plane.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <algorithm>
#include <functional>
#include <memory>

namespace gchk {
typedef std::function<double(const gp_Pnt&)> F;
struct Body {
  TopoDS_Shape s;
  F f;  ///< empty: no formula
};
inline oracle::Rng rng(1);
inline double real(double a, double b) { return rng.uniform(a, b); }
inline int whole(int a, int b) { return a + int(rng.next() % (b - a + 1)); }
inline bool yes(double p) { return real(0, 1) < p; }
inline gp_Ax2 at(double x, double y, double z) { return gp_Ax2(gp_Pnt(x, y, z), gp::DZ()); }

inline Body box(double x, double y, double z, double a, double b, double c) {
  return {BRepPrimAPI_MakeBox(gp_Pnt(x, y, z), a, b, c).Shape(), [=](const gp_Pnt& p) {
            return std::max({x - p.X(), p.X() - x - a, y - p.Y(), p.Y() - y - b, z - p.Z(), p.Z() - z - c}); }};
}
inline Body cyl(double x, double y, double z, double r, double h) {
  return {BRepPrimAPI_MakeCylinder(at(x, y, z), r, h).Shape(),
          [=](const gp_Pnt& p) { return std::max({std::hypot(p.X() - x, p.Y() - y) - r, z - p.Z(), p.Z() - z - h}); }};
}
inline Body cone(double x, double y, double z, double r, double q, double h) {
  const double s = h / std::hypot(h, r - q);
  return {BRepPrimAPI_MakeCone(at(x, y, z), r, q, h).Shape(), [=](const gp_Pnt& p) {
            return std::max({(std::hypot(p.X() - x, p.Y() - y) - r - (q - r) * (p.Z() - z) / h) * s, z - p.Z(), p.Z() - z - h}); }};
}
inline Body sphere(double x, double y, double z, double r) {
  return {BRepPrimAPI_MakeSphere(at(x, y, z), r).Shape(), [=](const gp_Pnt& p) { return p.Distance(gp_Pnt(x, y, z)) - r; }};
}
inline Body torus(double x, double y, double z, double r, double q) {
  return {BRepPrimAPI_MakeTorus(at(x, y, z), r, q).Shape(),
          [=](const gp_Pnt& p) { return std::hypot(std::hypot(p.X() - x, p.Y() - y) - r, p.Z() - z) - q; }};
}

/// A closed outline in the plane z = 0, and its distance function from many chords.
struct Outline {
  TopoDS_Wire w;
  std::shared_ptr<std::vector<gp_XY>> p = std::make_shared<std::vector<gp_XY>>();
  double chord = 0;  ///< how far the chords are off
  double d(double x, double y) const {
    double best = 1e300;
    bool in = false;
    const std::vector<gp_XY>& q = *p;
    for (std::size_t i = 0, j = q.size() - 1; i < q.size(); j = i++) {
      const gp_XY a = q[j], e = q[i] - a, v = gp_XY(x, y) - a;
      const double t = std::clamp(v.Dot(e) / std::max(e.SquareModulus(), 1e-300), 0., 1.);
      best = std::min(best, (v - e * t).SquareModulus());
      if ((q[i].Y() > y) != (q[j].Y() > y) && x < (q[j].X() - q[i].X()) * (y - q[i].Y()) / (q[j].Y() - q[i].Y()) + q[i].X()) in = !in;
    }
    best = std::max(0., std::sqrt(best) - chord);
    return in ? -best : best;
  }
};
inline void sample(Outline& o, const occ::handle<Geom_Curve>& c, double a, double b, int n) {
  for (int i = 0; i < n; ++i) {
    const gp_Pnt p = c->Value(a + (b - a) * i / n), m = c->Value(a + (b - a) * (i + 0.5) / n), q = c->Value(a + (b - a) * (i + 1) / n);
    o.p->push_back(gp_XY(p.X(), p.Y()));
    o.chord = std::max(o.chord, 2 * m.Distance(gp_Pnt((p.XYZ() + q.XYZ()) / 2)));
  }
}
/// A smooth closed spline round (x, y).
inline Outline blob(double x, double y, double size, bool one) {
  const int n = 5 + whole(0, 5);
  occ::handle<NCollection_HArray1<gp_Pnt>> p = new NCollection_HArray1<gp_Pnt>(1, n);
  for (int i = 0; i < n; ++i) {
    const double a = 2 * M_PI * i / n, d = size * real(0.7, 1.3);
    p->SetValue(i + 1, gp_Pnt(x + d * cos(a), y + d * sin(a), 0));
  }
  GeomAPI_Interpolate in(p, true, 1e-7);
  in.Perform();
  const occ::handle<Geom_BSplineCurve> c = in.Curve();
  Outline o;
  BRepBuilderAPI_MakeWire w;
  if (one) w.Add(BRepBuilderAPI_MakeEdge(c).Edge());
  else for (int i = c->FirstUKnotIndex(); i < c->LastUKnotIndex(); ++i) w.Add(BRepBuilderAPI_MakeEdge(c, c->Knot(i), c->Knot(i + 1)).Edge());
  o.w = w.Wire();
  sample(o, c, c->FirstParameter(), c->LastParameter(), 1500);
  return o;
}
/// A letter-like outline: lines and quadratic curves in turn, as fonts have them.
inline Outline glyph(double x, double y, double size) {
  const int n = 4 + whole(0, 5);
  std::vector<gp_Pnt> p;
  for (int i = 0; i < n; ++i) {
    const double a = 2 * M_PI * i / n, d = size * (whole(0, 1) ? 1.0 : real(0.45, 0.9));
    p.push_back(gp_Pnt(x + d * cos(a), y + d * sin(a), 0));
  }
  Outline o;
  BRepBuilderAPI_MakeWire w;
  TopoDS_Vertex first, last;
  for (int i = 0; i < n; ++i) {
    const gp_Pnt a = p[i], b = p[(i + 1) % n];
    occ::handle<Geom_Curve> c;
    if (whole(0, 1)) {
      NCollection_Array1<gp_Pnt> q(1, 2);
      q(1) = a, q(2) = b;
      w.Add(BRepBuilderAPI_MakeEdge(a, b).Edge());
      c = new Geom_BezierCurve(q);
      sample(o, c, 0, 1, 1);
    } else {
      const gp_Vec v(a, b);
      NCollection_Array1<gp_Pnt> q(1, 3);
      q(1) = a, q(2) = gp_Pnt((a.X() + b.X()) / 2 + v.Y() * 0.3, (a.Y() + b.Y()) / 2 - v.X() * 0.3, 0), q(3) = b;
      c = new Geom_BezierCurve(q);
      w.Add(BRepBuilderAPI_MakeEdge(c).Edge());
      sample(o, c, 0, 1, 250);
    }
  }
  o.w = w.Wire();
  return o;
}
/// A rectangle with round corners.
inline Outline slab(double x, double y, double a, double b, double r) {
  Outline o;
  BRepBuilderAPI_MakeWire w;
  const gp_Pnt c[] = {gp_Pnt(x + a - r, y + r, 0), gp_Pnt(x + a - r, y + b - r, 0), gp_Pnt(x + r, y + b - r, 0), gp_Pnt(x + r, y + r, 0)};
  gp_Pnt last(x + r, y, 0);
  const gp_Pnt start = last;
  for (int i = 0; i < 4; ++i) {
    const double t = -M_PI / 2 + i * M_PI / 2;
    const gp_Pnt p(c[i].X() + r * std::round(cos(t)), c[i].Y() + r * std::round(sin(t)), 0);
    const gp_Pnt q(c[i].X() + r * std::round(cos(t + M_PI / 2)), c[i].Y() + r * std::round(sin(t + M_PI / 2)), 0);
    if (last.Distance(p) > 1e-7) w.Add(BRepBuilderAPI_MakeEdge(last, p).Edge());
    w.Add(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(c[i], gp::DZ()), r), p, q).Edge());
    for (int k = 0; k <= 300; ++k) o.p->push_back(gp_XY(c[i].X() + r * cos(t + k * M_PI / 600), c[i].Y() + r * sin(t + k * M_PI / 600)));
    last = q;
  }
  if (last.Distance(start) > 1e-7) w.Add(BRepBuilderAPI_MakeEdge(last, start).Edge());
  o.chord = r * 1e-5;
  o.w = w.Wire();
  return o;
}
inline TopoDS_Face face(const std::vector<Outline>& o) {
  BRepBuilderAPI_MakeFace f(o[0].w);
  TopoDS_Face r = f.Face();
  if (o.size() > 1) {
    BRepBuilderAPI_MakeFace g(r);
    for (std::size_t i = 1; i < o.size(); ++i) {
      TopoDS_Wire w = o[i].w;  // Holes run the other way round.
      w.Reverse();
      g.Add(w);
    }
    r = g.Face();
  }
  return r;
}
/// The first outline without the others, pulled up from z to z + h.
inline Body up(const std::vector<Outline>& o, double z, double h) {
  gp_Trsf t;
  t.SetTranslation(gp_Vec(0, 0, z));
  const TopoDS_Shape f = BRepBuilderAPI_Transform(face(o), t).Shape();
  return {BRepPrimAPI_MakePrism(f, gp_Vec(0, 0, h)).Shape(), [=](const gp_Pnt& p) {
            double d = o[0].d(p.X(), p.Y());
            for (std::size_t i = 1; i < o.size(); ++i) d = std::max(d, -o[i].d(p.X(), p.Y()));
            return std::max({d, z - p.Z(), p.Z() - z - h}); }};
}
/// An outline (x: distance from the axis, y: height) turned about Z by `angle`.
inline Body turned(const Outline& o, double angle) {
  gp_Trsf t;
  t.SetRotation(gp_Ax1(gp::Origin(), gp::DX()), M_PI / 2);
  const TopoDS_Shape f = BRepBuilderAPI_Transform(BRepBuilderAPI_MakeFace(o.w).Face(), t).Shape();
  const bool all = angle > 2 * M_PI - 1e-9;
  TopoDS_Shape s = all ? BRepPrimAPI_MakeRevol(f, gp::OZ()).Shape() : BRepPrimAPI_MakeRevol(f, gp::OZ(), angle).Shape();
  return {s, [=](const gp_Pnt& p) {
            const double r = std::hypot(p.X(), p.Y()), d = o.d(r, p.Z());
            if (all) return d;
            double a = std::atan2(p.Y(), p.X());
            if (a < 0) a += 2 * M_PI;
            // The distance to the two ends, as far as they are near.
            const double e = std::min(std::abs(a), std::min(std::abs(a - angle), 2 * M_PI - a));
            const double g = r * std::sin(std::min(e, M_PI / 2));
            return a < angle ? std::max(d, -g) : std::max(d, g); }};
}
/// Every edge of a box rounded.
inline Body rounded(double x, double y, double z, double a, double b, double c, double r) {
  const TopoDS_Shape s = BRepPrimAPI_MakeBox(gp_Pnt(x, y, z), a, b, c).Shape();
  BRepFilletAPI_MakeFillet f(s);
  for (TopExp_Explorer e(s, TopAbs_EDGE); e.More(); e.Next()) f.Add(r, TopoDS::Edge(e.Current()));
  f.Build();
  return {f.Shape(), [=](const gp_Pnt& p) {
            const double q[] = {std::abs(p.X() - x - a / 2) - a / 2 + r, std::abs(p.Y() - y - b / 2) - b / 2 + r, std::abs(p.Z() - z - c / 2) - c / 2 + r};
            const double o = std::sqrt(std::pow(std::max(q[0], 0.), 2) + std::pow(std::max(q[1], 0.), 2) + std::pow(std::max(q[2], 0.), 2));
            return o + std::min(std::max({q[0], q[1], q[2]}), 0.) - r; }};
}

inline Body moved(const Body& b, const gp_Trsf& t, bool copy) {
  Body r;
  if (t.IsNegative() || std::abs(std::abs(t.ScaleFactor()) - 1) > 1e-12 || copy) r.s = BRepBuilderAPI_Transform(b.s, t, copy).Shape();
  else r.s = b.s.Moved(TopLoc_Location(t));
  if (b.f) {
    const gp_Trsf i = t.Inverted();
    const double k = std::abs(t.ScaleFactor());
    const F f = b.f;
    r.f = [=](const gp_Pnt& p) { return k * f(p.Transformed(i)); };
  }
  return r;
}
inline gp_Trsf shift(double x, double y, double z) {
  gp_Trsf t;
  t.SetTranslation(gp_Vec(x, y, z));
  return t;
}
inline gp_Trsf turn(int axis, double angle) {
  gp_Trsf t;
  t.SetRotation(gp_Ax1(gp::Origin(), axis == 0 ? gp::DX() : axis == 1 ? gp::DY() : gp::DZ()), angle);
  return t;
}
/// `op`: c common, f fuse, x cut
inline F both(char op, const F& a, const F& b) {
  if (!a || !b) return F();
  if (op == 'c') return [=](const gp_Pnt& p) { return std::max(a(p), b(p)); };
  if (op == 'f') return [=](const gp_Pnt& p) { return std::min(a(p), b(p)); };
  return [=](const gp_Pnt& p) { return std::max(a(p), -b(p)); };
}
inline Body join(char op, const Body& a, const Body& b) {
  TopoDS_Shape s;
  if (op == 'c') s = BRepAlgoAPI_Common(a.s, b.s).Shape();
  else if (op == 'f') s = BRepAlgoAPI_Fuse(a.s, b.s).Shape();
  else s = BRepAlgoAPI_Cut(a.s, b.s).Shape();
  return {s, both(op, a.f, b.f)};
}
inline Body unified(const Body& a) {
  ShapeUpgrade_UnifySameDomain u(a.s, true, true, false);
  u.Build();
  return {u.Shape(), a.f};
}

/// A screw thread: a profile swept along a helix. `r` is the radius of its foot.
inline TopoDS_Shape thread(double r, double pitch, double turns, double depth, bool inside) {
  const occ::handle<Geom_CylindricalSurface> c = new Geom_CylindricalSurface(gp_Ax3(), r);
  const double slope = pitch / (2 * M_PI), length = turns * 2 * M_PI * std::sqrt(1 + slope * slope);
  const occ::handle<Geom2d_Line> l = new Geom2d_Line(gp_Pnt2d(0, 0), gp_Dir2d(1, slope));
  TopoDS_Edge e = BRepBuilderAPI_MakeEdge(l, c, 0, length).Edge();
  BRepLib::BuildCurve3d(e);
  const double s = inside ? -1 : 1;
  BRepBuilderAPI_MakePolygon p(gp_Pnt(r - s * 0.05, 0, -0.42 * pitch), gp_Pnt(r - s * 0.05, 0, 0.42 * pitch), gp_Pnt(r + s * depth, 0, 0.08 * pitch), gp_Pnt(r + s * depth, 0, -0.08 * pitch), true);
  BRepOffsetAPI_MakePipeShell m(BRepBuilderAPI_MakeWire(e).Wire());
  m.SetMode(gp_Dir(gp::DZ()));
  m.Add(p.Wire());
  m.Build();
  m.MakeSolid();
  return m.Shape();
}
}  // namespace gchk
