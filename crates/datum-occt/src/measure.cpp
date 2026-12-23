// The volume and the area of a shape, integrated from knot to knot over a closed surface.
//
// `BRepGProp::VolumeProperties` integrates a face with ONE Gauss rule of at most 61 points along
// each boundary edge, however many spans its surface has. The wall of a sweep along a point path
// has a span per point: on banked rails 1200 mm long the volume is off by 0.5 to 300 mm^3, and by
// another amount once a boolean has trimmed the wall anew. The adaptive rules of OCCT do not
// end their pieces at the surface's knots along the boundary either, and what they return is no
// bound on their error: `VolumeProperties(…, Eps)` returns the largest error of one piece (20
// times too small on such a wall, 15000 times on a thread), `VolumePropertiesGK` an estimate (10
// times too small on a thread).
//
// Here every piece ends at the knots. The integrand is analytic on it, and a piece is halved until
// a Kronrod rule and the Gauss rule inside it agree. The error is the SUM of what the two still
// differ by, which is far more than the Kronrod value is really off: over the 3000 solids the
// examples build it is below 1e-9 of the volume (but for a sliver of 0.1 mm^3, 3e-8 mm^3). That
// takes a third of the CPU time of the fixed rule there (which integrates the moments of inertia as
// well), about as long as it on the STEP file of a printed machine, and twice as long on imported
// M5 threads.
//
// The faces of a solid meet at their edges only to within a tolerance, and the flux through a
// surface with gaps depends on the point it is taken about: by 0.15 mm^3 on a rail along a curved
// path, as soon as that point was the middle of the rail and a part beside it. So the gap between
// the boundary of each face and the edge itself is integrated too (`gap`), and at each corner the
// jump from where one boundary curve ends to where the next begins, with what is open between the
// two, the ends of their edges and the vertex (`corners`): a wall that only just touches a bend
// leaves vertices good to 0.03 mm. Both faces of an edge reach the same edge and the same
// vertices, so the surface is closed and its volume the same about every point. What still is open
// (a shell with a face missing) shows in the integral of the normal, which is 0 over a closed
// surface; it counts as error.
//
// A boolean takes most faces of its operands over as they are, and only wants to know whether the
// volume of its result is one they allow. `volume_from` answers that from the shares of the single
// faces (`FaceShare`): each is taken about a point of the face itself, so it can be moved to any
// other point, and serves in every shape the face is part of.

#include "src/measure.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepGProp.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <Geom2dAdaptor_Curve.hxx>
#include <Geom2d_Curve.hxx>
#include <Geom2d_Line.hxx>
#include <Geom_Surface.hxx>
#include <NCollection_IndexedDataMap.hxx>
#include <Poly_Triangulation.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Vertex.hxx>
#include <gp_Pnt.hxx>
#include <gp_Dir2d.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>
#include <gp_Vec2d.hxx>
#include <gp_XYZ.hxx>
#include <math.hxx>
#include <math_Vector.hxx>

namespace datum_occt {
namespace {

// The N-point Kronrod rule on [-1, 1] and the Gauss rule inside it: the nodes, their Kronrod
// weights and their Gauss weights (0 at the nodes only the Kronrod rule has).
template <int N>
struct Rule {
  std::array<double, N> node{}, kronrod{}, gauss{};
  Rule() {
    math_Vector x(1, N), k(1, N), gx(1, N / 2), g(1, N / 2);
    if (!math::KronrodPointsAndWeights(N, x, k) ||
        !math::OrderedGaussPointsAndWeights(N / 2, gx, g)) {
      throw std::runtime_error("the kernel has no Kronrod rule of this size");
    }
    for (int i = 0; i < N; ++i) {
      node[i] = x(i + 1);
      kronrod[i] = k(i + 1);
      gauss[i] = i % 2 == 1 ? g((i + 1) / 2) : 0.0;
    }
  }
};

// An integral with the size of what it added up, which says when a difference is rounding, and for
// a volume the integral of the normal beside it, with its error and the area it was taken over.
struct Sum {
  double value = 0.0, error = 0.0, size = 0.0;
  gp_XYZ normal{0.0, 0.0, 0.0};
  double normal_error = 0.0, area = 0.0;
  void add(const Sum& part, double sign = 1.0) {
    value += sign * part.value;
    error += part.error;
    size += part.size;
    normal += sign * part.normal;
    normal_error += part.normal_error;
    area += part.area;
  }
  Sum times(double by) const {
    const double size_by = std::fabs(by);
    return {by * value,  size_by * error,        size_by * size,
            by * normal, size_by * normal_error, size_by * area};
  }
};

// The point a volume is taken about, and how far the shape reaches from it.
struct About {
  gp_Pnt point;
  double reach = 0.0;
  // What a surface may lack or have too much, as volume, when its normal does not add up to 0.
  double open(const gp_XYZ& normal) const { return normal.Modulus() * reach / 3.0; }
};

// Two rules that agree to this part of the integrand's size agree.
constexpr double AGREE = 1e-11;
// The same for the integral of the normal, which only has to show a surface that is open.
constexpr double AGREE_NORMAL = 1e-10;
// A piece is halved at most this often.
constexpr int DEPTH = 6;
// The points one face may be evaluated at before its pieces are no longer halved. What the rules
// then differ by is in the error.
constexpr long POINTS = 20000000;

// The integral over one face, by Green's theorem: the integrand along one surface parameter (the
// INNER one) up to the boundary, and that along the boundary over the other (the OUTER one).
class FaceIntegral {
 public:
  // The area of the face, or with `about` the flux of (p - about) / 3 through it and through the
  // gap to its edges: its share of the solid's volume.
  FaceIntegral(const TopoDS_Face& face, const About* about)
      : surface_(face, Standard_True), about_(about) {
    inner_ = knots(true);
    outer_ = knots(false);
    if (inner_.size() > outer_.size()) {
      std::swap(inner_, outer_);  // the parameter with fewer spans inside
      v_inside_ = true;
    }
  }

  // Whether the pieces were halved as often as the rules asked for.
  bool settled() const { return points_ > POINTS / 2; }

  Sum over(const TopoDS_Face& face) {
    const TopoDS_Face forward = TopoDS::Face(face.Oriented(TopAbs_FORWARD));
    TopExp_Explorer edges(forward, TopAbs_EDGE);
    if (!edges.More()) {  // the whole of its surface
      Sum all;
      for (std::size_t k = 0; k + 1 < outer_.size(); ++k) {
        all.add(piece(outer_[k], outer_[k + 1], [&](double t) { return up_to(inner_.back(), t); }));
      }
      return all;
    }
    Sum out;
    Corners corners;
    for (; edges.More(); edges.Next()) {
      const TopoDS_Edge& edge = TopoDS::Edge(edges.Current());
      if (edge.Orientation() != TopAbs_FORWARD && edge.Orientation() != TopAbs_REVERSED) {
        continue;
      }
      const double sign = edge.Orientation() == TopAbs_FORWARD ? 1.0 : -1.0;
      double first = 0.0, last = 0.0;
      const Handle(Geom2d_Curve) on_face = BRep_Tool::CurveOnSurface(edge, forward, first, last);
      if (on_face.IsNull()) {
        throw std::runtime_error("a boundary edge has no curve on its face");
      }
      const Geom2dAdaptor_Curve curve(on_face, first, last);
      const std::vector<double> ends = breaks(curve);
      out.add(along(curve, ends), sign * turn());
      const TopoDS_Vertex from = TopExp::FirstVertex(edge, Standard_True);
      const TopoDS_Vertex to = TopExp::LastVertex(edge, Standard_True);
      const gp_Pnt2d start = curve.Value(sign > 0.0 ? first : last);
      const gp_Pnt2d stop = curve.Value(sign > 0.0 ? last : first);
      if (about_ != nullptr && !from.IsNull() && !to.IsNull()) {
        if (BRep_Tool::Degenerated(edge)) {
          out.add(fan(curve, ends, BRep_Tool::Pnt(from)), sign);
        } else {
          const BRepAdaptor_Curve line(edge);
          const gp_Pnt begin = line.Value(line.FirstParameter()), end = line.Value(line.LastParameter());
          out.add(gap(curve, ends, line), sign);
          out.add(triangle(on_surface(start), BRep_Tool::Pnt(from), sign > 0.0 ? begin : end));
          out.add(triangle(on_surface(stop), sign > 0.0 ? end : begin, BRep_Tool::Pnt(to)));
        }
      }
      for (const TopoDS_Vertex& v : {from, to}) {
        if (!v.IsNull() && !corners.Contains(v)) {
          corners.Add(v, {});
        }
      }
      if (!from.IsNull() && !to.IsNull()) {
        corners.ChangeFromKey(from).starts.push_back(start);
        corners.ChangeFromKey(to).stops.push_back(stop);
      }
    }
    for (Standard_Integer i = 1; i <= corners.Extent(); ++i) {
      out.add(jumps(BRep_Tool::Pnt(TopoDS::Vertex(corners.FindKey(i))),
                    corners.ChangeFromIndex(i)));
    }
    return out;
  }

 private:
  // Where the boundary curves that end at a vertex stop, and those from it start.
  struct Corner {
    std::vector<gp_Pnt2d> starts, stops;
  };
  // (Its order reaches the sum as rounding only, and is the order of the edges.)
  using Corners = NCollection_IndexedDataMap<TopoDS_Shape, Corner, TopTools_ShapeMapHasher>;

  BRepAdaptor_Surface surface_;
  const About* about_;
  long points_ = POINTS;  // how many more may be evaluated
  bool v_inside_ = false;
  std::vector<double> inner_, outer_;  // the knots of the two parameters

  // Along v, a boundary runs once round the face the other way than along u.
  double turn() const { return v_inside_ ? -1.0 : 1.0; }

  std::vector<double> knots(bool u) const {
    TColStd_Array1OfReal t(1, 1 + (u ? surface_.NbUIntervals(GeomAbs_CN)
                                     : surface_.NbVIntervals(GeomAbs_CN)));
    if (u) {
      surface_.UIntervals(t, GeomAbs_CN);
    } else {
      surface_.VIntervals(t, GeomAbs_CN);
    }
    return std::vector<double>(t.begin(), t.end());
  }

  // `f` over [mid - half, mid + half] by the Kronrod rule of N points, and whether the Gauss rule
  // inside it agrees. What they differ by is in the error (for the normal, what is left of it in
  // the sum over the shape is).
  template <int N, class F>
  bool by_rule(double mid, double half, const F& f, Sum& out) const {
    static const Rule<N> rule;
    Sum kronrod, gauss;
    for (int i = 0; i < N; ++i) {
      const Sum y = f(mid + half * rule.node[i]);
      kronrod.add(y.times(rule.kronrod[i]));
      if (i % 2 == 1) {
        gauss.add(y.times(rule.gauss[i]));
      }
    }
    const double differ = std::fabs(kronrod.value - gauss.value);
    kronrod.error += differ;
    kronrod.normal_error += (kronrod.normal - gauss.normal).Modulus();
    out = kronrod.times(half);
    return differ <= AGREE * kronrod.size &&
           (about_ == nullptr ||
            about_->open(kronrod.normal - gauss.normal) <= AGREE_NORMAL * kronrod.size);
  }

  // `f` over [lo, hi], no knot between them.
  template <class F>
  Sum piece(double lo, double hi, const F& f, int depth = 0) {
    const double mid = 0.5 * (lo + hi), half = 0.5 * (hi - lo);
    Sum out;
    if (depth == 0 && by_rule<7>(mid, half, f, out)) {
      return out;  // most pieces are short, or flat
    }
    if (!by_rule<15>(mid, half, f, out) && depth < DEPTH && points_ > 0) {
      out = piece(lo, mid, f, depth + 1);
      out.add(piece(mid, hi, f, depth + 1));
    }
    return out;
  }

  Sum integrand(double inner, double outer) {
    --points_;
    gp_Pnt p;
    gp_Vec du, dv;
    surface_.D1(v_inside_ ? outer : inner, v_inside_ ? inner : outer, p, du, dv);
    const gp_Vec normal = du.Crossed(dv);
    const double area = normal.Magnitude();
    if (about_ == nullptr) {
      return {area, 0.0, area};
    }
    const gp_Vec arm(about_->point, p);
    return {arm.Dot(normal) / 3.0, 0.0, arm.Magnitude() * area / 3.0, normal.XYZ(), 0.0, area};
  }

  // The integrand along the inner parameter, from its first knot to `end`, at the outer `t`.
  Sum up_to(double end, double t) {
    const auto at = [&](double s) { return integrand(s, t); };
    Sum out;
    double from = inner_.front();
    for (std::size_t k = 1; k < inner_.size() && inner_[k] < end; ++k) {
      out.add(piece(from, inner_[k], at));
      from = inner_[k];
    }
    if (from != end) {
      out.add(piece(from, end, at));
    }
    return out;
  }

  double inner_of(const gp_Pnt2d& p) const { return v_inside_ ? p.Y() : p.X(); }
  double outer_of(const gp_Pnt2d& p) const { return v_inside_ ? p.X() : p.Y(); }

  // Where a boundary curve has a knot of its own or crosses one of the surface.
  std::vector<double> breaks(const Geom2dAdaptor_Curve& curve) const {
    TColStd_Array1OfReal own(1, curve.NbIntervals(GeomAbs_CN) + 1);
    curve.Intervals(own, GeomAbs_CN);
    std::vector<double> out(own.begin(), own.end());
    const bool line = curve.GetType() == GeomAbs_Line;
    const int steps = line ? 1 : 16;
    for (Standard_Integer i = 1; i < own.Upper(); ++i) {
      double lo = own(i);
      gp_Pnt2d p = curve.Value(lo);
      for (int j = 1; j <= steps; ++j) {
        const double hi = own(i) + (own(i + 1) - own(i)) * j / steps;
        const gp_Pnt2d q = curve.Value(hi);
        // The knots between the two ends of a step.
        const auto cross = [&](const std::vector<double>& knots, const auto& of) {
          const double a = of(p), b = of(q);
          for (auto k = std::lower_bound(knots.begin(), knots.end(), std::min(a, b));
               k != knots.end() && *k <= std::max(a, b); ++k) {
            if (b == *k) {
              out.push_back(hi);
            } else if (a != *k) {
              double x = lo, y = hi;
              if (line) {
                x += (hi - lo) * (*k - a) / (b - a);
              }
              for (int halving = 0; halving < 50 && !line; ++halving) {
                const double mid = 0.5 * (x + y);
                ((of(curve.Value(mid)) > *k) == (a > *k) ? x : y) = mid;
              }
              out.push_back(x);
            }
          }
        };
        cross(inner_, [&](const gp_Pnt2d& at) { return inner_of(at); });
        cross(outer_, [&](const gp_Pnt2d& at) { return outer_of(at); });
        lo = hi;
        p = q;
      }
    }
    std::sort(out.begin(), out.end());
    return out;
  }

  // `f` along a curve from break to break.
  template <class F>
  Sum over_all(const std::vector<double>& ends, const F& f) {
    const double length = ends.back() - ends.front();
    Sum out;
    for (std::size_t k = 0; k + 1 < ends.size(); ++k) {
      if (ends[k + 1] - ends[k] > 1e-12 * length) {
        out.add(piece(ends[k], ends[k + 1], f));
      }
    }
    return out;
  }

  // `up_to` along one boundary curve over the outer parameter.
  Sum along(const Geom2dAdaptor_Curve& curve, const std::vector<double>& ends) {
    // A curve along the inner parameter has no share but its rounding.
    const double still =
        1e-14 * (outer_.back() - outer_.front()) / (ends.back() - ends.front());
    return over_all(ends, [&](double t) {
      gp_Pnt2d p;
      gp_Vec2d d;
      curve.D1(t, p, d);
      const double speed = v_inside_ ? d.X() : d.Y();
      return std::fabs(speed) <= still ? Sum() : up_to(inner_of(p), outer_of(p)).times(speed);
    });
  }

  // The flux through the gap between a boundary curve and the curve of its edge: the straight
  // lines from each point p of the one to the point q of the other at the same parameter.
  Sum gap(const Geom2dAdaptor_Curve& curve, std::vector<double> ends,
          const BRepAdaptor_Curve& line) {
    const double first = curve.FirstParameter(), last = curve.LastParameter();
    const double start = line.FirstParameter();
    const double rate = (line.LastParameter() - start) / (last - first);
    TColStd_Array1OfReal own(1, line.NbIntervals(GeomAbs_CN) + 1);
    line.Intervals(own, GeomAbs_CN);
    for (const double t : own) {
      ends.push_back(std::clamp(first + (t - start) / rate, first, last));
    }
    std::sort(ends.begin(), ends.end());
    return over_all(ends, [&](double t) {
      gp_Pnt2d uv;
      gp_Vec2d d;
      curve.D1(t, uv, d);
      gp_Pnt p, q;
      gp_Vec du, dv, dq;
      surface_.D1(uv.X(), uv.Y(), p, du, dv);
      line.D1(start + (t - first) * rate, q, dq);
      const gp_Vec dp = d.X() * du + d.Y() * dv;
      // The lines integrated in closed form.
      const gp_Vec normal = gp_Vec(p, q).Crossed(0.5 * (dp + rate * dq));
      const gp_Vec arm(about_->point, p);
      // Most gaps are nothing but the rounding of p and q, so that the rules need not agree on more
      // than 1e-2 * AGREE of these.
      const double size = 1e-2 * p.XYZ().Modulus() * arm.Magnitude() * dp.Magnitude() / 3.0;
      return Sum{arm.Dot(normal) / 3.0, 0.0, size, normal.XYZ()};
    });
  }

  gp_Pnt on_surface(const gp_Pnt2d& uv) const { return surface_.Value(uv.X(), uv.Y()); }

  // The flux through the triangle p, q, r.
  Sum triangle(const gp_Pnt& p, const gp_Pnt& q, const gp_Pnt& r) const {
    const gp_Vec normal = 0.5 * gp_Vec(p, q).Crossed(gp_Vec(q, r));
    return {gp_Vec(about_->point, p).Dot(normal) / 3.0, 0.0, 0.0, normal.XYZ()};
  }

  // The flux through the straight lines from a curve on the surface to the point `q`.
  Sum fan(const Geom2dAdaptor_Curve& curve, const std::vector<double>& ends, const gp_Pnt& q) {
    return over_all(ends, [&](double t) {
      gp_Pnt2d uv;
      gp_Vec2d d;
      curve.D1(t, uv, d);
      gp_Pnt p;
      gp_Vec du, dv;
      surface_.D1(uv.X(), uv.Y(), p, du, dv);
      const gp_Vec dp = d.X() * du + d.Y() * dv;
      const gp_Vec normal = gp_Vec(p, q).Crossed(0.5 * dp);
      const gp_Vec arm(about_->point, p);
      const double size = 1e-2 * p.XYZ().Modulus() * arm.Magnitude() * dp.Magnitude() / 3.0;
      return Sum{arm.Dot(normal) / 3.0, 0.0, size, normal.XYZ()};
    });
  }

  // How far apart two points of the boundary at one vertex are, in parts of the surface's
  // parameters; infinite where they are a turn of a closed surface apart: a boundary once round a
  // cylinder stops there from its start, and that is no jump.
  double apart(const gp_Pnt2d& a, const gp_Pnt2d& b) {
    double far = 0.0;
    for (const bool u : {true, false}) {
      const std::vector<double>& range = u != v_inside_ ? inner_ : outer_;
      const double jump = std::fabs(u ? a.X() - b.X() : a.Y() - b.Y());
      const double part = jump / (range.back() - range.front());
      if (part > 0.25) {
        double u0 = 0.0, u1 = 0.0, v0 = 0.0, v1 = 0.0;
        const Handle(Geom_Surface) all = BRep_Tool::Surface(surface_.Face());
        all->Bounds(u0, u1, v0, v1);
        const bool closed = u ? all->IsUClosed() || all->IsUPeriodic()
                              : all->IsVClosed() || all->IsVPeriodic();
        if (closed && jump > 0.5 * (u ? u1 - u0 : v1 - v0)) {
          return std::numeric_limits<double>::infinity();
        }
      }
      far = std::max(far, part);
    }
    return far;
  }

  // The jumps at the vertex `v` from where one boundary curve stops to where the next one starts,
  // the nearest two first: straight on the surface, which the boundary needs to be closed, and what
  // is open between that and the vertex.
  Sum jumps(const gp_Pnt& v, Corner& at) {
    Sum out;
    while (!at.starts.empty() && !at.stops.empty()) {
      double least = std::numeric_limits<double>::infinity();
      std::size_t from = 0, to = 0;
      for (std::size_t i = 0; i < at.stops.size(); ++i) {
        for (std::size_t j = 0; j < at.starts.size(); ++j) {
          const double far = apart(at.stops[i], at.starts[j]);
          if (far < least) {
            least = far;
            from = i;
            to = j;
          }
        }
      }
      if (!std::isfinite(least)) {
        break;
      }
      const gp_Pnt2d p = at.stops[from], q = at.starts[to];
      at.stops.erase(at.stops.begin() + from);
      at.starts.erase(at.starts.begin() + to);
      const double length = p.Distance(q);
      if (least <= 1e-9) {  // rounding
        const double jump = outer_of(q) - outer_of(p);
        if (jump != 0.0) {
          const gp_Pnt2d middle(0.5 * (p.XY() + q.XY()));
          out.add(up_to(inner_of(middle), outer_of(middle)).times(jump), turn());
        }
        continue;
      }
      const Geom2dAdaptor_Curve line(new Geom2d_Line(p, gp_Dir2d(q.XY() - p.XY())), 0.0, length);
      const std::vector<double> ends = breaks(line);
      out.add(along(line, ends), turn());
      if (about_ != nullptr) {
        out.add(fan(line, ends, v));
      }
    }
    return out;
  }
};

// The same of a face that has no surface, only triangles.
Sum over_triangles(const TopoDS_Face& face, const About* about) {
  TopLoc_Location place;
  const Handle(Poly_Triangulation) mesh = BRep_Tool::Triangulation(face, place);
  if (mesh.IsNull()) {
    throw std::runtime_error("a face has neither a surface nor triangles");
  }
  const gp_Trsf to = place.Transformation();
  Sum out;
  for (Standard_Integer k = 1; k <= mesh->NbTriangles(); ++k) {
    Standard_Integer a = 0, b = 0, c = 0;
    mesh->Triangle(k).Get(a, b, c);
    const gp_Pnt p = mesh->Node(a).Transformed(to);
    const gp_Vec normal = 0.5 * gp_Vec(p, mesh->Node(b).Transformed(to))
                                    .Crossed(gp_Vec(p, mesh->Node(c).Transformed(to)));
    const double area = normal.Magnitude();
    out.add(about == nullptr
                ? Sum{area, 0.0, area}
                : Sum{gp_Vec(about->point, p).Dot(normal) / 3.0, 0.0, 0.0, normal.XYZ()});
  }
  return out;
}

std::vector<TopoDS_Face> faces_of(TopExp_Explorer& ex) {
  std::vector<TopoDS_Face> faces;
  for (; ex.More(); ex.Next()) {
    faces.push_back(TopoDS::Face(ex.Current()));
  }
  return faces;
}

// The vertices of `faces`, each as often as a face has it.
std::vector<gp_Pnt> corners_of(const std::vector<TopoDS_Face>& faces) {
  std::vector<gp_Pnt> corners;
  for (const TopoDS_Face& face : faces) {
    for (TopExp_Explorer v(face, TopAbs_VERTEX); v.More(); v.Next()) {
      corners.push_back(BRep_Tool::Pnt(TopoDS::Vertex(v.Current())));
    }
  }
  return corners;
}

// Points round the boundary of `face`: its vertices do not tell the size of a disc.
std::vector<gp_Pnt> outline(const TopoDS_Face& face) {
  std::vector<gp_Pnt> points = corners_of({face});
  for (TopExp_Explorer e(face, TopAbs_EDGE); e.More(); e.Next()) {
    const TopoDS_Edge& edge = TopoDS::Edge(e.Current());
    if (!BRep_Tool::Degenerated(edge)) {
      const BRepAdaptor_Curve line(edge);
      const double first = line.FirstParameter(), last = line.LastParameter();
      for (const double part : {0.25, 0.5, 0.75}) {
        points.push_back(line.Value(first + part * (last - first)));
      }
    }
  }
  return points;
}

// The middle of `corners` and how far they reach from there.
About middle_of(const std::vector<gp_Pnt>& corners) {
  gp_XYZ middle(0.0, 0.0, 0.0);
  for (const gp_Pnt& corner : corners) {
    middle += corner.XYZ();
  }
  About about{gp_Pnt(corners.empty() ? middle : middle / static_cast<double>(corners.size()))};
  for (const gp_Pnt& corner : corners) {
    about.reach = std::max(about.reach, about.point.Distance(corner));
  }
  return about;
}

// Whether a face bounds a volume. It has material on both sides or on none otherwise.
bool bounds(const TopoDS_Face& face) {
  return face.Orientation() == TopAbs_FORWARD || face.Orientation() == TopAbs_REVERSED;
}

double side(const TopoDS_Face& face) { return face.Orientation() == TopAbs_REVERSED ? -1.0 : 1.0; }

// `faces` together: their area or, about the middle of their vertices, their volume. What is open
// counts by its distance from there.
Sum together(const std::vector<TopoDS_Face>& faces, bool volume) {
  const About about = volume ? middle_of(corners_of(faces)) : About{};
  const About* const taken = volume ? &about : nullptr;
  Sum out;
  for (const TopoDS_Face& face : faces) {
    if (volume && !bounds(face)) {
      continue;
    }
    TopLoc_Location place;
    out.add(BRep_Tool::Surface(face, place).IsNull() ? over_triangles(face, taken)
                                                     : FaceIntegral(face, taken).over(face),
            volume ? side(face) : 1.0);
  }
  out.error += about.open(out.normal);
  return out;
}

// `take` for the faces of each solid of `s`, and then for those outside a solid.
template <class Take>
void each_group(const TopoDS_Shape& s, const Take& take) {
  for (TopExp_Explorer solid(s, TopAbs_SOLID); solid.More(); solid.Next()) {
    TopExp_Explorer faces(solid.Current(), TopAbs_FACE);
    take(faces_of(faces));
  }
  TopExp_Explorer loose(s, TopAbs_FACE, TopAbs_SOLID);
  take(faces_of(loose));
}

Integral measure(const TopoDS_Shape& s, bool volume) {
  if (s.IsNull()) {
    return {};
  }
  try {
    Sum out;
    each_group(s, [&](const std::vector<TopoDS_Face>& faces) { out.add(together(faces, volume)); });
    if (std::isfinite(out.value) && std::isfinite(out.error)) {
      return {out.value, out.error};
    }
  } catch (...) {
    // A face there is no way to integrate from knot to knot, such as one whose edge has no curve
    // on it.
  }
  // The kernel's fixed rule, which does not say how far it is off.
  GProp_GProps props;
  if (volume) {
    BRepGProp::VolumeProperties(s, props);
  } else {
    BRepGProp::SurfaceProperties(s, props);
  }
  return {props.Mass(), std::numeric_limits<double>::infinity()};
}

// What two integrals over the same faces may be apart by beyond the difference of their rules: what
// the rules need not agree on, and rounding, in parts of the size of what was added up.
constexpr double LEFT_OUT = 2e-10;

}  // namespace

FaceShare face_share(const TopoDS_Face& face) {
  const About about = middle_of(outline(face));
  TopLoc_Location place;
  Sum sum;
  if (BRep_Tool::Surface(face, place).IsNull()) {
    sum = over_triangles(face, &about);
  } else {
    FaceIntegral integral(face, &about);
    sum = integral.over(TopoDS::Face(face.Oriented(TopAbs_FORWARD)));
    if (!integral.settled()) {
      sum.error = std::numeric_limits<double>::infinity();
    }
  }
  return {about.point.XYZ(), about.reach,      sum.value,        sum.error,
          sum.size,          sum.normal, sum.normal_error, sum.area};
}

FaceShare moved_share(FaceShare share, const gp_Trsf& by) {
  by.Transforms(share.at);
  share.normal.Multiply(by.HVectorialPart());
  return share;
}

Integral volume_from(const TopoDS_Shape& s, const FaceShareOf& share_of) {
  Integral out;
  each_group(s, [&](const std::vector<TopoDS_Face>& faces) {
    std::vector<std::pair<const FaceShare*, double>> parts;
    gp_XYZ middle(0.0, 0.0, 0.0);
    for (const TopoDS_Face& face : faces) {
      if (bounds(face)) {
        parts.emplace_back(&share_of(face), side(face));
        middle += parts.back().first->at;
      }
    }
    middle /= std::max<double>(1.0, static_cast<double>(parts.size()));
    gp_XYZ normal(0.0, 0.0, 0.0);
    double reach = 0.0;
    for (const auto& [share, sign] : parts) {
      const gp_XYZ arm = share->at - middle;
      const double far = arm.Modulus();
      out.value += sign * (share->value + arm.Dot(share->normal) / 3.0);
      out.error += share->error + far * share->normal_error / 3.0 +
                   LEFT_OUT * (share->size + far * share->area / 3.0);
      normal += sign * share->normal;
      reach = std::max(reach, far + share->reach);
    }
    // `volume_integral` takes what is open from another middle, at most twice as far away.
    out.error += 2.0 * normal.Modulus() * reach / 3.0;
  });
  return out;
}

Integral volume_integral(const TopoDS_Shape& s) { return measure(s, true); }

Integral area_integral(const TopoDS_Shape& s) { return measure(s, false); }

}  // namespace datum_occt
