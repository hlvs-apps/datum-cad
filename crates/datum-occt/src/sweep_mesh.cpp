// Certified surface tessellation for insertion sweeps. The mesher proposes
// triangles; Bezier/B-spline convex-hull bounds certify them. Deflection alone
// is not a proof.
#include "src/shim.h"
#include <BRepAdaptor_Surface.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <Geom2dConvert.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <GeomConvert_BSplineSurfaceToBezierSurface.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_BezierSurface.hxx>
#include <Poly_PolygonOnTriangulation.hxx>
#include <Poly_Triangulation.hxx>
#include <Standard_Failure.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Vertex.hxx>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <gp_Cone.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Sphere.hxx>
#include <gp_Torus.hxx>
#include <map>
#include <stdexcept>
#include <vector>

namespace datum_occt {
namespace {
constexpr std::size_t max_triangles = 2000000;

double finite_bound(double value) {
  if (!std::isfinite(value))
    throw std::runtime_error(
        "swept_volume: non-finite surface bound cannot certify tolerance");
  return value;
}

struct Patch {
  double u0, u1, v0, v1;
  Handle(Geom_BezierSurface) surface;
};
std::vector<Patch> patches(const Handle(Geom_BSplineSurface) & spline) {
  if (spline->UDegree() > 6 || spline->VDegree() > 6)
    throw std::runtime_error(
        "swept_volume: spline degree exceeds the certification work limit (6)");
  GeomConvert_BSplineSurfaceToBezierSurface conversion(spline);
  const int nu = conversion.NbUPatches(), nv = conversion.NbVPatches();
  TColStd_Array1OfReal uk(1, nu + 1), vk(1, nv + 1);
  conversion.UKnots(uk);
  conversion.VKnots(vk);
  std::vector<Patch> result;
  for (int i = 1; i <= nu; ++i)
    for (int j = 1; j <= nv; ++j)
      result.push_back(
          {uk(i), uk(i + 1), vk(j), vk(j + 1), conversion.Patch(i, j)});
  return result;
}
struct ParamPoint {
  gp_Pnt2d uv;
  gp_Pnt p;
};
std::vector<ParamPoint> clip(const std::vector<ParamPoint> &polygon, int axis,
                             double value, bool greater) {
  std::vector<ParamPoint> out;
  if (polygon.empty())
    return out;
  auto coordinate = [axis](const ParamPoint &v) {
    return axis == 0 ? v.uv.X() : v.uv.Y();
  };
  auto inside = [&](const ParamPoint &v) {
    return greater ? coordinate(v) >= value : coordinate(v) <= value;
  };
  auto a = polygon.back();
  bool in_a = inside(a);
  for (const auto &b : polygon) {
    const bool in_b = inside(b);
    if (in_a != in_b) {
      const double t =
          (value - coordinate(a)) / (coordinate(b) - coordinate(a));
      out.push_back({gp_Pnt2d(a.uv.XY() + (b.uv.XY() - a.uv.XY()) * t),
                     gp_Pnt(a.p.XYZ() + (b.p.XYZ() - a.p.XYZ()) * t)});
    }
    if (in_b)
      out.push_back(b);
    a = b;
    in_a = in_b;
  }
  return out;
}
double factorial(int n) {
  double f = 1.;
  for (int i = 2; i <= n; ++i)
    f *= i;
  return f;
}
double multinomial(int n, int a, int b, int c) {
  return factorial(n) / (factorial(a) * factorial(b) * factorial(c));
}
struct Blossom {
  std::array<int, 3> count;
  std::vector<double> weights;
  double coefficient;
};
// Blossom weights for f(u(lambda)) in a triangular Bernstein basis. All
// operations are convex combinations, avoiding interpolation-matrix inversion.
std::vector<Blossom> blossoms(int degree, const double parameters[3]) {
  std::vector<Blossom> result;
  for (int a = 0; a <= degree; ++a)
    for (int b = 0; b <= degree - a; ++b) {
      const int c = degree - a - b;
      std::vector<double> weights(degree + 1);
      for (int basis = 0; basis <= degree; ++basis) {
        std::vector<double> values(degree + 1, 0.);
        values[basis] = 1.;
        int size = degree + 1;
        for (int k = 0; k < 3; ++k)
          for (int repeat = 0; repeat < (k == 0   ? a
                                         : k == 1 ? b
                                                  : c);
               ++repeat) {
            const double t = parameters[k];
            for (int j = 0; j < size - 1; ++j)
              values[j] = values[j] * (1. - t) + values[j + 1] * t;
            --size;
          }
        weights[basis] = values[0];
      }
      result.push_back({{a, b, c}, weights, multinomial(degree, a, b, c)});
    }
  return result;
}
// Restrict a tensor-product Bezier patch to a UV triangle exactly by blossom
// symmetrisation. Subtract the mesh triangle's affine map in that SAME
// triangular Bernstein basis. The largest residual control-point norm bounds
// every point, including the boundary. Unlike a UV bounding rectangle this
// never extrapolates across a thin triangle and never treats parameter speed as
// geometric curvature.
double patch_bound(const Patch &patch, const ParamPoint t[3]) {
  const int p = patch.surface->UDegree(), q = patch.surface->VDegree(),
            n = p + q;
  double us[3], vs[3];
  for (int i = 0; i < 3; ++i) {
    us[i] =
        std::clamp((t[i].uv.X() - patch.u0) / (patch.u1 - patch.u0), 0., 1.);
    vs[i] =
        std::clamp((t[i].uv.Y() - patch.v0) / (patch.v1 - patch.v0), 0., 1.);
  }
  const auto ub = blossoms(p, us), vb = blossoms(q, vs);
  std::vector<gp_XYZ> controls((n + 1) * (n + 1), gp_XYZ(0., 0., 0.));
  for (const auto &u : ub)
    for (const auto &v : vb) {
      const int a = u.count[0] + v.count[0], b = u.count[1] + v.count[1],
                c = u.count[2] + v.count[2];
      const double weight =
          u.coefficient * v.coefficient / multinomial(n, a, b, c);
      gp_XYZ point(0., 0., 0.);
      for (int i = 0; i <= p; ++i)
        for (int j = 0; j <= q; ++j)
          point += patch.surface->Pole(i + 1, j + 1).XYZ() *
                   (u.weights[i] * v.weights[j]);
      controls[a * (n + 1) + b] += point * weight;
    }
  double error = 0.;
  for (int a = 0; a <= n; ++a)
    for (int b = 0; b <= n - a; ++b) {
      const int c = n - a - b;
      const auto affine =
          (t[0].p.XYZ() * a + t[1].p.XYZ() * b + t[2].p.XYZ() * c) / n;
      error = std::max(
          error, finite_bound((controls[a * (n + 1) + b] - affine).Modulus()));
    }
  return error;
}
double triangle_bound(const std::vector<Patch> &pieces, const gp_Pnt2d uv[3],
                      const gp_Pnt p[3]) {
  double error = 0.;
  bool covered = false;
  double u0 = uv[0].X(), u1 = u0, v0 = uv[0].Y(), v1 = v0;
  for (int i = 1; i < 3; ++i) {
    u0 = std::min(u0, uv[i].X());
    u1 = std::max(u1, uv[i].X());
    v0 = std::min(v0, uv[i].Y());
    v1 = std::max(v1, uv[i].Y());
  }
  for (const auto &patch : pieces) {
    if (patch.u0 > u1 || patch.u1 < u0 || patch.v0 > v1 || patch.v1 < v0)
      continue;
    std::vector<ParamPoint> polygon = {
        {uv[0], p[0]}, {uv[1], p[1]}, {uv[2], p[2]}};
    polygon = clip(polygon, 0, patch.u0, true);
    polygon = clip(polygon, 0, patch.u1, false);
    polygon = clip(polygon, 1, patch.v0, true);
    polygon = clip(polygon, 1, patch.v1, false);
    for (std::size_t i = 1; i + 1 < polygon.size(); ++i) {
      const ParamPoint t[3] = {polygon[0], polygon[i], polygon[i + 1]};
      error = std::max(error, patch_bound(patch, t));
      covered = true;
    }
  }
  if (!covered)
    throw std::runtime_error(
        "swept_volume: UV triangle outside the surface domain");
  return error;
}

// Proof-only refinement: keep the exported triangles unchanged, but improve
// their UV correspondence. NURBS parameter speed can be highly non-uniform even
// on a nearly flat scan patch; comparing equal UV fractions overestimates its
// geometric error. Shared edge midpoints and a positive UV Jacobian keep this a
// continuous, one-to-one triangulation of the SAME face domain. Boundary points
// stay on the original UV polygon. Each physical child lies in its parent mesh
// triangle, so a convex-hull bound certifies both directions of the
// correspondence.
struct ProofVertex {
  gp_Pnt p;
  gp_Pnt2d uv;
};
using ProofTriangle = std::array<int, 3>;
using ProofEdge = std::pair<int, int>;
ProofEdge key(int a, int b) { return std::minmax(a, b); }
double orient(const gp_Pnt2d &a, const gp_Pnt2d &b, const gp_Pnt2d &c) {
  const auto u = b.XY() - a.XY(), v = c.XY() - a.XY();
  return u.X() * v.Y() - u.Y() * v.X();
}
gp_Pnt2d closest_uv(const BRepAdaptor_Surface &s, const ProofVertex &a,
                    const ProofVertex &b, bool boundary) {
  const gp_Pnt target((a.p.XYZ() + b.p.XYZ()) / 2.);
  const gp_XY edge = b.uv.XY() - a.uv.XY();
  gp_Pnt2d uv((a.uv.XY() + b.uv.XY()) / 2.);
  double t = 0.5;
  for (int n = 0; n < 12; ++n) {
    gp_Pnt p;
    gp_Vec u, v;
    s.D1(uv.X(), uv.Y(), p, u, v);
    const gp_Vec r(p, target);
    if (boundary) {
      const auto d = u * edge.X() + v * edge.Y();
      if (d.SquareMagnitude() < 1e-24)
        break;
      const double step = std::clamp(r.Dot(d) / d.SquareMagnitude(), -0.2, 0.2);
      t = std::clamp(t + step, 1e-6, 1. - 1e-6);
      uv = gp_Pnt2d(a.uv.XY() + edge * t);
      if (std::abs(step) < 1e-12)
        break;
    } else {
      const double aa = u.Dot(u), bb = u.Dot(v), cc = v.Dot(v),
                   det = aa * cc - bb * bb;
      if (det < 1e-24)
        break;
      double du = (r.Dot(u) * cc - r.Dot(v) * bb) / det,
             dv = (r.Dot(v) * aa - r.Dot(u) * bb) / det;
      const double scale =
          std::max(1., std::hypot(du, dv) / std::max(edge.Modulus(), 1e-12));
      du /= scale;
      dv /= scale;
      uv.SetX(std::clamp(uv.X() + du, s.FirstUParameter(), s.LastUParameter()));
      uv.SetY(std::clamp(uv.Y() + dv, s.FirstVParameter(), s.LastVParameter()));
      if (std::hypot(du, dv) < 1e-12)
        break;
    }
  }
  return uv;
}
double face_bound(const Handle(Geom_BSplineSurface) & spline,
                  const BRepAdaptor_Surface &surface,
                  const Handle(Poly_Triangulation) & tri,
                  const TopLoc_Location &loc, double budget) {
  const auto pieces = patches(spline);
  std::vector<ProofVertex> vertices;
  std::vector<ProofTriangle> cells;
  for (int i = 1; i <= tri->NbNodes(); ++i)
    vertices.push_back(
        {tri->Node(i).Transformed(loc.Transformation()), tri->UVNode(i)});
  for (int i = 1; i <= tri->NbTriangles(); ++i) {
    int a, b, c;
    tri->Triangle(i).Get(a, b, c);
    cells.push_back({a - 1, b - 1, c - 1});
  }
  double bound = 0., best = 1e100, proven_bound = 0.;
  for (int level = 0; level < 9; ++level) {
    bound = proven_bound;
    std::vector<ProofTriangle> pending;
    for (const auto &c : cells) {
      const gp_Pnt2d uv[3] = {vertices[c[0]].uv, vertices[c[1]].uv,
                              vertices[c[2]].uv};
      const gp_Pnt p[3] = {vertices[c[0]].p, vertices[c[1]].p,
                           vertices[c[2]].p};
      const double cell_bound = triangle_bound(pieces, uv, p);
      bound = std::max(bound, cell_bound);
      if (cell_bound <= budget)
        proven_bound = std::max(proven_bound, cell_bound);
      else
        pending.push_back(c);
    }
    best = std::min(best, bound);
    if (bound <= budget || level == 8 || cells.size() > 100000)
      return best;
    // Freeze certified cells. Edges against them become boundary constraints,
    // so refinement preserves both UV-domain and physical-triangle coverage.
    cells = std::move(pending);
    std::map<ProofEdge, int> counts, mids;
    for (const auto &c : cells)
      for (int i = 0; i < 3; ++i)
        ++counts[key(c[i], c[(i + 1) % 3])];
    const auto old_count = vertices.size();
    std::vector<gp_Pnt2d> mid_uv, ideal_uv;
    for (const auto &entry : counts) {
      const auto &a = vertices[entry.first.first];
      const auto &b = vertices[entry.first.second];
      mid_uv.emplace_back((a.uv.XY() + b.uv.XY()) / 2.);
      ideal_uv.push_back(closest_uv(surface, a, b, entry.second == 1));
      const gp_Pnt p((a.p.XYZ() + b.p.XYZ()) / 2.);
      mids[entry.first] = static_cast<int>(vertices.size());
      vertices.push_back({p, ideal_uv.back()});
    }
    std::vector<ProofTriangle> children;
    children.reserve(cells.size() * 4);
    for (const auto &c : cells) {
      const int a = mids.at(key(c[0], c[1])), b = mids.at(key(c[1], c[2])),
                d = mids.at(key(c[2], c[0]));
      children.push_back({c[0], a, d});
      children.push_back({a, c[1], b});
      children.push_back({d, b, c[2]});
      children.push_back({a, b, d});
    }
    bool valid = false;
    for (double damping = 1.; damping > 1e-6; damping *= 0.5) {
      for (std::size_t i = 0; i < mid_uv.size(); ++i)
        vertices[old_count + i].uv = gp_Pnt2d(
            mid_uv[i].XY() + (ideal_uv[i].XY() - mid_uv[i].XY()) * damping);
      valid = true;
      for (std::size_t i = 0; i < children.size(); ++i) {
        const auto &p = cells[i / 4];
        const auto &c = children[i];
        if (orient(vertices[p[0]].uv, vertices[p[1]].uv, vertices[p[2]].uv) *
                orient(vertices[c[0]].uv, vertices[c[1]].uv,
                       vertices[c[2]].uv) <=
            0.) {
          valid = false;
          break;
        }
      }
      if (valid)
        break;
    }
    if (!valid)
      return best;
    cells = std::move(children);
  }
  return bound;
}

std::pair<double, double> lipschitz(const Handle(Geom_BSplineSurface) & s) {
  double lu = 0., lv = 0.;
  const auto &uk = s->UKnotSequence();
  const auto &vk = s->VKnotSequence();
  const int pu = s->UDegree(), pv = s->VDegree();
  for (int i = 1; i < s->NbUPoles(); ++i)
    for (int j = 1; j <= s->NbVPoles(); ++j) {
      const double d = uk(i + pu + 1) - uk(i + 1);
      if (d > 0.)
        lu = std::max(lu, pu * s->Pole(i + 1, j).Distance(s->Pole(i, j)) / d);
    }
  for (int j = 1; j < s->NbVPoles(); ++j)
    for (int i = 1; i <= s->NbUPoles(); ++i) {
      const double d = vk(j + pv + 1) - vk(j + 1);
      if (d > 0.)
        lv = std::max(lv, pv * s->Pole(i, j + 1).Distance(s->Pole(i, j)) / d);
    }
  return {lu, lv};
}

// Bound the sliver between a curved trimming edge and its UV polygon. Positive
// rational weights also preserve this convex-hull bound. The surface Lipschitz
// constants convert UV displacement to mm. All edge segments are checked.
double trim_bound(const TopoDS_Face &face,
                  const Handle(Poly_Triangulation) & tri,
                  const TopLoc_Location &loc, double lu, double lv) {
  double result = 0.;
  const BRepAdaptor_Surface surface(face);
  for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next()) {
    const auto edge = TopoDS::Edge(ex.Current());
    if (BRep_Tool::Degenerated(edge))
      continue;
    const auto poly = BRep_Tool::PolygonOnTriangulation(edge, tri, loc);
    if (poly.IsNull() || !poly->HasParameters())
      throw std::runtime_error("swept_volume: missing trimming-edge "
                               "parameters; cannot certify tolerance");
    double first, last;
    const auto curve = BRep_Tool::CurveOnSurface(edge, face, first, last);
    if (curve.IsNull())
      throw std::runtime_error("swept_volume: missing UV trimming curve");
    const auto &nodes = poly->Nodes();
    const auto &params = poly->Parameters()->Array1();
    for (int k = nodes.Lower(); k < nodes.Upper(); ++k) {
      const auto a = tri->UVNode(nodes(k)), b = tri->UVNode(nodes(k + 1));
      const gp_XY ab = b.XY() - a.XY();
      const double ab2 = ab.SquareModulus();
      if (ab2 < 1e-30)
        continue;
      double t0 = std::min(params(k), params(k + 1)),
             t1 = std::max(params(k), params(k + 1));
      if (t1 - t0 < 1e-15)
        continue;
      Handle(Geom2d_TrimmedCurve) segment =
          new Geom2d_TrimmedCurve(curve, t0, t1);
      auto spline = Geom2dConvert::CurveToBSplineCurve(segment);
      gp_XY shift(0., 0.);
      const auto middle = curve->Value((t0 + t1) / 2.);
      if (surface.IsUPeriodic())
        shift.SetX(std::round(((a.X() + b.X()) / 2. - middle.X()) /
                              surface.UPeriod()) *
                   surface.UPeriod());
      if (surface.IsVPeriodic())
        shift.SetY(std::round(((a.Y() + b.Y()) / 2. - middle.Y()) /
                              surface.VPeriod()) *
                   surface.VPeriod());
      for (int i = 1; i <= spline->NbPoles(); ++i) {
        const gp_XY q = spline->Pole(i).XY() + shift;
        const double t = std::clamp((q - a.XY()).Dot(ab) / ab2, 0., 1.);
        const gp_XY delta = q - (a.XY() + ab * t);
        result = std::max(result, finite_bound(lu * std::abs(delta.X()) +
                                               lv * std::abs(delta.Y())));
      }
    }
  }
  return result;
}
} // namespace

double OcctCtx::certified_mesh(std::size_t h, double budget,
                               rust::Vec<double> &positions,
                               rust::Vec<std::uint32_t> &indices) {
  try {
    if (!std::isfinite(budget) || budget < 1e-9)
      throw std::runtime_error("swept_volume: surface error budget must be "
                               "finite and at least 0.000000001mm");
    const auto &shape = at(h);
    double deflection = budget / 2.;
    for (int attempt = 0; attempt < 6; ++attempt) {
      positions.clear();
      indices.clear();
      BRepTools::Clean(shape);
      triangulate(h, deflection, positions, indices);
      if (indices.size() / 3 > max_triangles)
        throw std::runtime_error(
            "swept_volume: certified mesh exceeds the 2000000-triangle work "
            "limit; increase tolerance");
      double bound = 0.;
      int face_index = 0, worst_face = 0;
      double worst_surface = 0., worst_trim = 0.;
      for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
        const auto face = TopoDS::Face(ex.Current());
        ++face_index;
        TopLoc_Location loc;
        const auto tri = BRep_Tool::Triangulation(face, loc);
        if (tri.IsNull() || !tri->HasUVNodes())
          throw std::runtime_error("swept_volume: an unmeshed face cannot be "
                                   "omitted from certification");
        BRepAdaptor_Surface adaptor(face);
        double error = 0., lu = 1., lv = 1., huu = 0., huv = 0., hvv = 0.;
        Handle(Geom_BSplineSurface) spline;
        if (adaptor.GetType() == GeomAbs_BSplineSurface) {
          spline = adaptor.BSpline();
          if (spline->IsURational() || spline->IsVRational() ||
              spline->IsUPeriodic() || spline->IsVPeriodic())
            throw std::runtime_error("swept_volume: rational/periodic spline "
                                     "certification is not supported");
          const auto lips = lipschitz(spline);
          lu = lips.first;
          lv = lips.second;
        } else if (adaptor.GetType() == GeomAbs_Cylinder) {
          lu = huu = adaptor.Cylinder().Radius();
        } else if (adaptor.GetType() == GeomAbs_Sphere) {
          lu = lv = huu = huv = hvv = adaptor.Sphere().Radius();
        } else if (adaptor.GetType() == GeomAbs_Cone) {
          const auto cone = adaptor.Cone();
          const double sine = std::sin(cone.SemiAngle());
          lu = huu = std::max(
              std::abs(cone.RefRadius() + sine * adaptor.FirstVParameter()),
              std::abs(cone.RefRadius() + sine * adaptor.LastVParameter()));
          huv = std::abs(sine);
        } else if (adaptor.GetType() == GeomAbs_Torus) {
          const auto torus = adaptor.Torus();
          lu = huu = torus.MajorRadius() + torus.MinorRadius();
          lv = huv = hvv = torus.MinorRadius();
        } else if (adaptor.GetType() != GeomAbs_Plane) {
          throw std::runtime_error(
              "swept_volume: unsupported surface for tolerance certification");
        }
        double topology_tolerance = BRep_Tool::Tolerance(face);
        for (TopExp_Explorer edges(face, TopAbs_EDGE); edges.More();
             edges.Next())
          topology_tolerance =
              std::max(topology_tolerance,
                       BRep_Tool::Tolerance(TopoDS::Edge(edges.Current())));
        for (TopExp_Explorer vertices(face, TopAbs_VERTEX); vertices.More();
             vertices.Next())
          topology_tolerance = std::max(
              topology_tolerance,
              BRep_Tool::Tolerance(TopoDS::Vertex(vertices.Current())));
        const double trim =
            trim_bound(face, tri, loc, lu, lv) + topology_tolerance;
        if (!spline.IsNull())
          error = face_bound(spline, adaptor, tri, loc,
                             std::max(budget * 0.05, budget - trim) * 0.99);
        for (int k = 1; spline.IsNull() && k <= tri->NbTriangles(); ++k) {
          int a, b, c;
          tri->Triangle(k).Get(a, b, c);
          const int ids[3] = {a, b, c};
          gp_Pnt2d uv[3];
          gp_Pnt p[3];
          double vertex_error = 0.;
          for (int j = 0; j < 3; ++j) {
            uv[j] = tri->UVNode(ids[j]);
            p[j] = tri->Node(ids[j]).Transformed(loc.Transformation());
            vertex_error = std::max(vertex_error,
                                    finite_bound(p[j].Distance(
                                        adaptor.Value(uv[j].X(), uv[j].Y()))));
          }
          double du = 0., dv = 0.;
          for (int j = 0; j < 3; ++j)
            for (int l = j + 1; l < 3; ++l) {
              du = std::max(du, std::abs(uv[j].X() - uv[l].X()));
              dv = std::max(dv, std::abs(uv[j].Y() - uv[l].Y()));
            }
          const double analytic = vertex_error + 0.5 * huu * du * du +
                                  huv * du * dv + 0.5 * hvv * dv * dv;
          error = std::max(error, finite_bound(analytic));
        }
        // Include both the surface interpolation and trimmed-domain
        // discrepancy, plus the source's declared topology tolerance. No
        // tolerance is enlarged.
        if (error + trim > bound) {
          worst_face = face_index;
          worst_surface = error;
          worst_trim = trim;
        }
        error += trim;
        if (!std::isfinite(error))
          throw std::runtime_error(
              "swept_volume: non-finite surface certificate");
        bound = std::max(bound, error);
      }
      if (std::getenv("DATUM_SWEEP_TRACE"))
        std::fprintf(stderr,
                     "certificate pass %d triangles %zu bound %.9g budget %.9g "
                     "face %d surface %.9g trim %.9g\n",
                     attempt, indices.size() / 3, bound, budget, worst_face,
                     worst_surface, worst_trim);
      if (bound <= budget)
        return bound;
      deflection *= std::clamp(budget / bound * 0.8, 0.4, 0.8);
    }
    throw std::runtime_error("swept_volume: could not certify the requested "
                             "surface tolerance within six refinements");
  } catch (const Standard_Failure &e) {
    throw std::runtime_error(std::string("swept_volume surface certificate: ") +
                             e.GetMessageString());
  }
}
} // namespace datum_occt
