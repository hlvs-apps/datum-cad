// `point_on`: the one exact point of an edge or a face that a point of the mesh stands for, when
// somebody measures from there: half way along a spline, where an edge goes through a cut, the
// foot of a perpendicular on a thread's flank.
//
// `near` comes from the mesh, so it lies within the mesh's tolerance of what is meant. It says
// which of several such points that is (an edge may go through a plane many times), and where the
// walk on the exact geometry starts. A walk that does not arrive is an error, never a guess.

#include "src/viewer.h"

#include "datum-occt/src/viewer.rs.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <BRep_Tool.hxx>
#include <GCPnts_AbscissaPoint.hxx>
#include <Poly_Triangulation.hxx>
#include <Precision.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>

namespace datum_occt {

namespace {

// A walk has arrived when its last step was shorter than this, mm.
const double ARRIVED = 1e-10;

gp_XYZ xyz(const std::array<double, 3>& v) { return {v[0], v[1], v[2]}; }

gp_XYZ value(const BRepAdaptor_Curve& c, double t) { return c.Value(t).XYZ(); }

// The parameters at which an edge is looked at: so close that between two of them it does not
// bend back.
std::vector<double> places(const BRepAdaptor_Curve& c) {
  const int spans = c.NbIntervals(GeomAbs_CN);
  TColStd_Array1OfReal ends(1, spans + 1);
  c.Intervals(ends, GeomAbs_CN);
  const int parts = std::max(16, 64 / spans);
  std::vector<double> out{ends(1)};
  for (int i = 1; i <= spans; ++i) {
    for (int k = 1; k <= parts; ++k) {
      out.push_back(ends(i) + (ends(i + 1) - ends(i)) * k / parts);
    }
  }
  return out;
}

// The place nearest to `near` at which `f(t)` is 0, if there is any.
template <typename F>
std::optional<gp_XYZ> root_near(const BRepAdaptor_Curve& c, const gp_XYZ& near, const F& f) {
  const std::vector<double> ts = places(c);
  double best = std::numeric_limits<double>::infinity();
  gp_XYZ out;
  const auto offer = [&](double t) {
    const gp_XYZ p = value(c, t);
    const double d = (p - near).SquareModulus();
    if (d < best) {
      best = d;
      out = p;
    }
  };
  double before = f(ts[0]);
  for (std::size_t i = 1; i < ts.size(); ++i) {
    const double after = f(ts[i]);
    if (before == 0.0) {
      offer(ts[i - 1]);
    }
    if (after == 0.0) {
      offer(ts[i]);
    } else if (before * after < 0.0) {
      double lo = ts[i - 1], hi = ts[i];
      for (int round = 0; round < 200; ++round) {
        const double mid = 0.5 * (lo + hi);
        if (!(mid > lo && mid < hi)) {
          break;
        }
        (f(mid) * before > 0.0 ? lo : hi) = mid;
      }
      offer(0.5 * (lo + hi));
    }
    before = after;
  }
  return std::isfinite(best) ? std::optional<gp_XYZ>(out) : std::nullopt;
}

gp_XYZ found(const std::optional<gp_XYZ>& p, const char* none) {
  if (!p) {
    throw std::runtime_error(none);
  }
  return *p;
}

double nearest_place(const BRepAdaptor_Curve& c, const gp_XYZ& near) {
  const std::vector<double> ts = places(c);
  return *std::min_element(ts.begin(), ts.end(), [&](double a, double b) {
    return (value(c, a) - near).SquareModulus() < (value(c, b) - near).SquareModulus();
  });
}

// Where two edges meet. They are walked towards each other from the places nearest to `near`.
gp_XYZ crossing(const BRepAdaptor_Curve& a, const BRepAdaptor_Curve& b, const gp_XYZ& near) {
  double s = nearest_place(a, near), t = nearest_place(b, near);
  for (int round = 0; round < 100; ++round) {
    gp_Pnt p, q;
    gp_Vec dp, dq;
    a.D1(s, p, dp);
    b.D1(t, q, dq);
    const gp_Vec r(p, q);
    const double aa = dp.Dot(dp), bb = dq.Dot(dq), ab = dp.Dot(dq);
    const double det = aa * bb - ab * ab;
    if (!(det > 1e-12 * aa * bb)) {
      throw std::runtime_error("the two edges run along each other there");
    }
    const double ds = (bb * dp.Dot(r) - ab * dq.Dot(r)) / det;
    const double dt = (ab * dp.Dot(r) - aa * dq.Dot(r)) / det;
    s = std::clamp(s + ds, a.FirstParameter(), a.LastParameter());
    t = std::clamp(t + dt, b.FirstParameter(), b.LastParameter());
    if (std::fabs(ds) * std::sqrt(aa) + std::fabs(dt) * std::sqrt(bb) < ARRIVED) {
      break;
    }
  }
  const gp_XYZ p = value(a, s), q = value(b, t);
  if (!((p - q).Modulus() < 1e-4)) {
    throw std::runtime_error("the two edges do not meet there, they pass each other");
  }
  return (p + q) * 0.5;
}

// The shares of the corners of `c` at its point nearest to `p` (Ericson, Real-Time Collision
// Detection, 5.1.5).
std::array<double, 3> on_triangle(const gp_XYZ& p, const std::array<gp_XYZ, 3>& c) {
  const gp_XYZ ab = c[1] - c[0], ac = c[2] - c[0];
  const gp_XYZ ap = p - c[0], bp = p - c[1], cp = p - c[2];
  const double d1 = ab * ap, d2 = ac * ap, d3 = ab * bp, d4 = ac * bp, d5 = ab * cp, d6 = ac * cp;
  if (d1 <= 0.0 && d2 <= 0.0) {
    return {1.0, 0.0, 0.0};
  }
  if (d3 >= 0.0 && d4 <= d3) {
    return {0.0, 1.0, 0.0};
  }
  const double vc = d1 * d4 - d3 * d2;
  if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
    const double v = d1 / (d1 - d3);
    return {1.0 - v, v, 0.0};
  }
  if (d6 >= 0.0 && d5 <= d6) {
    return {0.0, 0.0, 1.0};
  }
  const double vb = d5 * d2 - d1 * d6;
  if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
    const double w = d2 / (d2 - d6);
    return {1.0 - w, 0.0, w};
  }
  const double va = d3 * d6 - d5 * d4;
  if (va <= 0.0 && d4 - d3 >= 0.0 && d5 - d6 >= 0.0) {
    const double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
    return {0.0, 1.0 - w, w};
  }
  const double sum = va + vb + vc;
  return {va / sum, vb / sum, vc / sum};
}

// The parameters of `face` about where its mesh is nearest to `p`.
gp_XY start_on(const TopoDS_Face& face, const gp_XYZ& p) {
  const TopoDS_Shape copy = private_operand(face, "a point on a face");
  mesh_for_export(copy, 0.05);
  TopLoc_Location loc;
  const Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(TopoDS::Face(copy), loc);
  if (tri.IsNull() || !tri->HasUVNodes()) {
    throw std::runtime_error("the face could not be meshed");
  }
  double best = std::numeric_limits<double>::infinity();
  gp_XY out;
  for (int i = 1; i <= tri->NbTriangles(); ++i) {
    int n[3];
    tri->Triangle(i).Get(n[0], n[1], n[2]);
    std::array<gp_XYZ, 3> c;
    for (int k = 0; k < 3; ++k) {
      c[k] = tri->Node(n[k]).Transformed(loc.Transformation()).XYZ();
    }
    const std::array<double, 3> w = on_triangle(p, c);
    const double d = (c[0] * w[0] + c[1] * w[1] + c[2] * w[2] - p).SquareModulus();
    if (d < best) {
      best = d;
      out = tri->UVNode(n[0]).XY() * w[0] + tri->UVNode(n[1]).XY() * w[1] +
            tri->UVNode(n[2]).XY() * w[2];
    }
  }
  return out;
}

// What two conditions say at a place of a surface, and how they change along its parameters.
struct Conditions {
  std::array<double, 2> f;
  std::array<std::array<double, 2>, 2> d;
};

// Walk on the surface from `x` to where both conditions hold (Newton). `at(r, s)` gives them for
// the point and the derivatives of the surface.
struct SurfacePoint {
  gp_XYZ p, u, v, uu, vv, uv;
};
template <typename At>
gp_XYZ walk(const BRepAdaptor_Surface& s, gp_XY& x, const At& at) {
  for (int round = 0; round < 60; ++round) {
    gp_Pnt p;
    gp_Vec du, dv, duu, dvv, duv;
    s.D2(x.X(), x.Y(), p, du, dv, duu, dvv, duv);
    const Conditions c =
        at(SurfacePoint{p.XYZ(), du.XYZ(), dv.XYZ(), duu.XYZ(), dvv.XYZ(), duv.XYZ()});
    const double det = c.d[0][0] * c.d[1][1] - c.d[0][1] * c.d[1][0];
    const double size = std::hypot(c.d[0][0], c.d[0][1]) * std::hypot(c.d[1][0], c.d[1][1]);
    if (!(std::fabs(det) > 1e-12 * size)) {
      throw std::runtime_error("there is no single such point there, the surface only touches");
    }
    const double u = -(c.f[0] * c.d[1][1] - c.f[1] * c.d[0][1]) / det;
    const double v = -(c.f[1] * c.d[0][0] - c.f[0] * c.d[1][0]) / det;
    x.SetCoord(x.X() + u, x.Y() + v);
    if ((du * u + dv * v).Magnitude() < ARRIVED) {
      return s.Value(x.X(), x.Y()).XYZ();
    }
  }
  throw std::runtime_error("no such point was found there");
}

gp_XYZ on_edge(const OcctCtx& ctx, const TopoDS_Edge& edge, const PointRuleRaw& rule,
               const gp_XYZ& near) {
  if (BRep_Tool::Degenerated(edge)) {
    throw std::runtime_error("the edge is a single point");
  }
  const BRepAdaptor_Curve c(edge);
  switch (rule.kind) {
    case PointKindRaw::Middle: {
      const double from = c.FirstParameter();
      const double half = 0.5 * GCPnts_AbscissaPoint::Length(c, from, c.LastParameter());
      const GCPnts_AbscissaPoint there(c, half, from);
      if (!there.IsDone()) {
        throw std::runtime_error("the middle of the edge was not found");
      }
      return value(c, there.Parameter());
    }
    case PointKindRaw::Plane: {
      const gp_XYZ n = xyz(rule.normal);
      return found(root_near(c, near, [&](double t) { return value(c, t).Dot(n) - rule.offset; }),
                   "the edge does not go through the plane");
    }
    case PointKindRaw::Foot: {
      const gp_XYZ from = xyz(rule.from);
      const auto square = [&](double t) {
        gp_Pnt p;
        gp_Vec d;
        c.D1(t, p, d);
        return (p.XYZ() - from).Dot(d.XYZ());
      };
      return found(root_near(c, near, square), "no perpendicular from there meets the edge");
    }
    case PointKindRaw::Crossing: {
      const TopoDS_Shape other = sub_shape(ctx, rule.other);
      if (other.ShapeType() != TopAbs_EDGE || BRep_Tool::Degenerated(TopoDS::Edge(other))) {
        throw std::runtime_error("only two edges cross");
      }
      return crossing(c, BRepAdaptor_Curve(TopoDS::Edge(other)), near);
    }
    default:
      throw std::runtime_error("an edge has no such point");
  }
}

// Where the border of a face goes through the plane, nearest to `near`.
gp_XYZ border_on_plane(const TopoDS_Face& face, const gp_XYZ& n, double offset,
                       const gp_XYZ& near) {
  double best = std::numeric_limits<double>::infinity();
  gp_XYZ out;
  for (TopExp_Explorer e(face, TopAbs_EDGE); e.More(); e.Next()) {
    const TopoDS_Edge edge = TopoDS::Edge(e.Current());
    if (BRep_Tool::Degenerated(edge)) {
      continue;
    }
    const BRepAdaptor_Curve c(edge);
    const std::optional<gp_XYZ> p =
        root_near(c, near, [&](double t) { return value(c, t).Dot(n) - offset; });
    if (p && (*p - near).SquareModulus() < best) {
      best = (*p - near).SquareModulus();
      out = *p;
    }
  }
  if (!std::isfinite(best)) {
    throw std::runtime_error("the plane does not cut the face there");
  }
  return out;
}

gp_XYZ on_face(const TopoDS_Face& face, const PointRuleRaw& rule, const gp_XYZ& near) {
  const BRepAdaptor_Surface s(face, Standard_False);
  const gp_XYZ from = xyz(rule.from), n = xyz(rule.normal);
  gp_XY x = start_on(face, near);
  // On the plane, and square to the line in which it cuts the surface seen from `of`.
  const auto along_the_cut = [&](const gp_XYZ& of) {
    return [&, of](const SurfacePoint& p) {
      const gp_XYZ r = p.p - of;
      const gp_XYZ t = p.u.Crossed(p.v).Crossed(n);
      const gp_XYZ tu = (p.uu.Crossed(p.v) + p.u.Crossed(p.uv)).Crossed(n);
      const gp_XYZ tv = (p.uv.Crossed(p.v) + p.u.Crossed(p.vv)).Crossed(n);
      return Conditions{{p.p.Dot(n) - rule.offset, t.Dot(r)},
                        {{{p.u.Dot(n), p.v.Dot(n)}, {t.Dot(p.u) + tu.Dot(r), t.Dot(p.v) + tv.Dot(r)}}}};
    };
  };
  gp_XYZ out;
  switch (rule.kind) {
    case PointKindRaw::Plane:
      out = walk(s, x, along_the_cut(near));
      break;
    case PointKindRaw::FootOnPlane:
      out = walk(s, x, along_the_cut(from));
      break;
    case PointKindRaw::Foot:
      out = walk(s, x, [&](const SurfacePoint& p) {
        const gp_XYZ r = p.p - from;
        const double uv = p.uv.Dot(r) + p.u.Dot(p.v);
        return Conditions{{p.u.Dot(r), p.v.Dot(r)},
                          {{{p.uu.Dot(r) + p.u.Dot(p.u), uv}, {uv, p.vv.Dot(r) + p.v.Dot(p.v)}}}};
      });
      break;
    default:
      throw std::runtime_error("a face has no such point");
  }
  BRepTopAdaptor_FClass2d inside(face, Precision::Confusion());
  if (inside.Perform(gp_Pnt2d(x)) == TopAbs_OUT) {
    if (rule.kind == PointKindRaw::Plane) {
      // The triangles go a little beyond the border, so this is its very end.
      return border_on_plane(face, n, rule.offset, near);
    }
    throw std::runtime_error("the perpendicular from there meets the surface beside the face");
  }
  return out;
}

}  // namespace

PointRaw point_on(const OcctCtx& ctx, const SubShapeRaw& on, const PointRuleRaw& rule,
                  const std::array<double, 3>& near) {
  try {
    for (const std::array<double, 3>& v : {near, rule.from, rule.normal}) {
      if (!std::isfinite(xyz(v).Modulus())) {
        throw std::runtime_error("the point is not finite");
      }
    }
    const TopoDS_Shape shape = sub_shape(ctx, on);
    gp_XYZ p;
    switch (shape.ShapeType()) {
      case TopAbs_EDGE:
        p = on_edge(ctx, TopoDS::Edge(shape), rule, xyz(near));
        break;
      case TopAbs_FACE:
        p = on_face(TopoDS::Face(shape), rule, xyz(near));
        break;
      default:
        throw std::runtime_error("only an edge or a face can be asked for a point");
    }
    if (!std::isfinite(p.Modulus())) {
      throw std::runtime_error("no such point was found there");
    }
    return PointRaw{{p.X(), p.Y(), p.Z()}};
  } catch (...) {
    throw std::runtime_error(kernel_error("point_on"));
  }
}

}  // namespace datum_occt
