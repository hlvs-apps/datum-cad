// The volume and the area of a shape, integrated from knot to knot.
//
// `BRepGProp::VolumeProperties` integrates a face with ONE Gauss rule of at most 61 points along
// each boundary edge, however many spans its surface has. The wall of a sweep along a point path
// has a span per point: on banked rails 1200 mm long the volume is off by 0.5 to 300 mm^3, and by
// another amount once a boolean has trimmed the wall anew. The adaptive rules of OCCT do not
// end their pieces at the surface's knots along the boundary either, and what they return is no
// bound on their error: `VolumeProperties(…, Eps)` returns the largest error of one piece (20
// times too small on such a wall), `VolumePropertiesGK` an estimate (10 times too small on a
// thread).
//
// Here every piece ends at the knots. The integrand is analytic on it, and a piece is halved until
// the 15-point Kronrod rule and the 7-point Gauss rule inside it agree. The error is the SUM of
// what the two still differ by, which is far more than the Kronrod value is really off. Over the
// 1500 solids the examples build, it stays below 1e-10 of the volume, in a quarter of the CPU
// time of the fixed rule (which integrates the moments of inertia as well).

#include "src/measure.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>

#include <BRepAdaptor_Surface.hxx>
#include <BRepGProp.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <Geom2dAdaptor_Curve.hxx>
#include <Geom2d_Curve.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Pnt.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Vec.hxx>
#include <gp_Vec2d.hxx>
#include <math.hxx>
#include <math_Vector.hxx>

namespace datum_occt {
namespace {

// The two rules on [-1, 1]: the nodes, their Kronrod weights and their Gauss weights (0 at the
// nodes only the Kronrod rule has).
struct Rule {
  static constexpr int N = 15;
  std::array<double, N> node{}, kronrod{}, gauss{};
  Rule() {
    math_Vector x(1, N), k(1, N), gx(1, N / 2), g(1, N / 2);
    if (!math::KronrodPointsAndWeights(N, x, k) ||
        !math::OrderedGaussPointsAndWeights(N / 2, gx, g)) {
      throw std::runtime_error("the kernel has no 15-point Kronrod rule");
    }
    for (int i = 0; i < N; ++i) {
      node[i] = x(i + 1);
      kronrod[i] = k(i + 1);
      gauss[i] = i % 2 == 1 ? g((i + 1) / 2) : 0.0;
    }
  }
};

// An integral with the size of what it added up, which says when a difference is rounding.
struct Sum {
  double value = 0.0, error = 0.0, size = 0.0;
  void add(const Sum& part, double sign = 1.0) {
    value += sign * part.value;
    error += part.error;
    size += part.size;
  }
};

// Two rules that agree to this part of the integrand's size agree.
constexpr double AGREE = 1e-12;
// A piece is halved at most this often.
constexpr int DEPTH = 6;
// The points one shape may be evaluated at: 90 times what the dearest solid of the examples (the
// track of `path_rail_drive`) takes, some 10 s. A shape that needs more is not integrated here.
constexpr long POINTS = 200000000;

// `f` over [lo, hi].
template <class F>
Sum piece(double lo, double hi, const F& f, int depth = 0) {
  static const Rule rule;
  const double mid = 0.5 * (lo + hi), half = 0.5 * (hi - lo);
  Sum kronrod;
  double gauss = 0.0;
  for (int i = 0; i < Rule::N; ++i) {
    const Sum y = f(mid + half * rule.node[i]);
    kronrod.value += rule.kronrod[i] * y.value;
    kronrod.error += rule.kronrod[i] * y.error;
    kronrod.size += rule.kronrod[i] * y.size;
    gauss += rule.gauss[i] * y.value;
  }
  const double differ = std::fabs(kronrod.value - gauss);
  if (differ > AGREE * kronrod.size && depth < DEPTH) {
    Sum out = piece(lo, mid, f, depth + 1);
    out.add(piece(mid, hi, f, depth + 1));
    return out;
  }
  const double width = std::fabs(half);
  return {half * kronrod.value, width * (kronrod.error + differ), width * kronrod.size};
}

// The integral over one face, by Green's theorem: the integrand along one surface parameter (the
// INNER one) up to the boundary, and that along the boundary over the other (the OUTER one).
class FaceIntegral {
 public:
  // The area of the face, or with `from` the flux of (p - from) / 3 through it: its share of the
  // solid's volume. `points`: how many more may be evaluated.
  FaceIntegral(const TopoDS_Face& face, const gp_Pnt* from, long& points)
      : surface_(face, Standard_True), from_(from), points_(points) {
    inner_ = knots(true);
    outer_ = knots(false);
    if (inner_.size() > outer_.size()) {
      std::swap(inner_, outer_);  // the parameter with fewer spans inside
      v_inside_ = true;
    }
  }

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
    for (; edges.More(); edges.Next()) {
      const TopoDS_Edge& edge = TopoDS::Edge(edges.Current());
      if (edge.Orientation() != TopAbs_FORWARD && edge.Orientation() != TopAbs_REVERSED) {
        continue;
      }
      double first = 0.0, last = 0.0;
      const Handle(Geom2d_Curve) curve = BRep_Tool::CurveOnSurface(edge, forward, first, last);
      if (curve.IsNull()) {
        throw std::runtime_error("a boundary edge has no curve on its face");
      }
      // Along v, a boundary runs once round the face the other way than along u.
      const bool forwards = (edge.Orientation() == TopAbs_FORWARD) != v_inside_;
      out.add(along(Geom2dAdaptor_Curve(curve, first, last)), forwards ? 1.0 : -1.0);
    }
    return out;
  }

 private:
  BRepAdaptor_Surface surface_;
  const gp_Pnt* from_;
  long& points_;
  bool v_inside_ = false;
  std::vector<double> inner_, outer_;  // the knots of the two parameters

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

  Sum integrand(double inner, double outer) {
    if (--points_ < 0) {
      throw std::runtime_error("the shape has too many surface pieces to integrate");
    }
    gp_Pnt p;
    gp_Vec du, dv;
    surface_.D1(v_inside_ ? outer : inner, v_inside_ ? inner : outer, p, du, dv);
    const gp_Vec normal = du.Crossed(dv);
    const double area = normal.Magnitude();
    if (from_ == nullptr) {
      return {area, 0.0, area};
    }
    const gp_Vec arm(*from_, p);
    return {arm.Dot(normal) / 3.0, 0.0, arm.Magnitude() * area / 3.0};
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
        const auto cross = [&](double before, double after, const auto& beyond) {
          if (after == 0.0) {
            out.push_back(hi);
          } else if (before * after < 0.0) {
            double x = lo, y = hi;
            if (line) {
              x += (hi - lo) * before / (before - after);
            }
            for (int halving = 0; halving < 50 && !line; ++halving) {
              const double mid = 0.5 * (x + y);
              (beyond(curve.Value(mid)) * before > 0.0 ? x : y) = mid;
            }
            out.push_back(x);
          }
        };
        for (const double knot : inner_) {
          cross(inner_of(p) - knot, inner_of(q) - knot,
                [&](const gp_Pnt2d& at) { return inner_of(at) - knot; });
        }
        for (const double knot : outer_) {
          cross(outer_of(p) - knot, outer_of(q) - knot,
                [&](const gp_Pnt2d& at) { return outer_of(at) - knot; });
        }
        lo = hi;
        p = q;
      }
    }
    std::sort(out.begin(), out.end());
    return out;
  }

  // `up_to` along one boundary curve over the outer parameter.
  Sum along(const Geom2dAdaptor_Curve& curve) {
    const std::vector<double> ends = breaks(curve);
    const double length = ends.back() - ends.front();
    // A curve along the inner parameter has no share but its rounding.
    const double still = 1e-14 * (outer_.back() - outer_.front()) / length;
    const auto at = [&](double t) {
      gp_Pnt2d p;
      gp_Vec2d d;
      curve.D1(t, p, d);
      const double speed = v_inside_ ? d.X() : d.Y();
      if (std::fabs(speed) <= still) {
        return Sum();
      }
      const Sum f = up_to(inner_of(p), outer_of(p));
      return Sum{f.value * speed, f.error * std::fabs(speed), f.size * std::fabs(speed)};
    };
    Sum out;
    for (std::size_t k = 0; k + 1 < ends.size(); ++k) {
      if (ends[k + 1] - ends[k] > 1e-12 * length) {
        out.add(piece(ends[k], ends[k + 1], at));
      }
    }
    return out;
  }
};

// The middle of the vertices of `s`: the closer the origin of the flux, the less the gaps between
// neighbouring faces (up to their tolerance) count.
gp_Pnt middle(const TopoDS_Shape& s) {
  gp_XYZ sum(0.0, 0.0, 0.0);
  int n = 0;
  for (TopExp_Explorer ex(s, TopAbs_VERTEX); ex.More(); ex.Next(), ++n) {
    sum += BRep_Tool::Pnt(TopoDS::Vertex(ex.Current())).XYZ();
  }
  return n > 0 ? gp_Pnt(sum / n) : gp_Pnt();
}

Integral measure(const TopoDS_Shape& s, bool volume) {
  if (s.IsNull()) {
    return {};
  }
  try {
    const gp_Pnt from = middle(s);
    long points = POINTS;
    Sum out;
    for (TopExp_Explorer ex(s, TopAbs_FACE); ex.More(); ex.Next()) {
      const TopoDS_Face& face = TopoDS::Face(ex.Current());
      const TopAbs_Orientation side = face.Orientation();
      if (volume && side != TopAbs_FORWARD && side != TopAbs_REVERSED) {
        continue;  // has material on both sides or on none
      }
      out.add(FaceIntegral(face, volume ? &from : nullptr, points).over(face),
              volume && side == TopAbs_REVERSED ? -1.0 : 1.0);
    }
    if (std::isfinite(out.value) && std::isfinite(out.error)) {
      return {out.value, out.error};
    }
  } catch (...) {
    // A face this rule has no way to integrate, without a surface (a bare triangulation) for one:
    // the kernel's adaptive rule, with the error it reports.
  }
  GProp_GProps props;
  const double off = volume ? BRepGProp::VolumeProperties(s, props, 1e-9)
                            : BRepGProp::SurfaceProperties(s, props, 1e-9);
  return {props.Mass(), std::fabs(off * props.Mass())};
}

}  // namespace

Integral volume_integral(const TopoDS_Shape& s) { return measure(s, true); }

Integral area_integral(const TopoDS_Shape& s) { return measure(s, false); }

}  // namespace datum_occt
