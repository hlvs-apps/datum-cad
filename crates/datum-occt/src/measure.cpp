// The volume and the area of a shape and their moments, integrated from knot to knot over a closed
// surface.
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
// A volume's integrand never has a kink inside a piece. An area's has one where the normal of the
// surface turns over between two knots: on a torus that crosses itself, for one, whose area can be
// 2e-5 of itself off with an error of 1e-12 mm^2, since the kink lies between the nodes of both
// rules. No face of a valid solid crosses itself. Where the normal only nearly vanishes (walls on
// ellipses 400 to 2000 times as long as they are wide) the area can be off by 100 times its error,
// but was within 1e-6 of itself wherever that error was (1500 walls).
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
// The centre of mass and the inertia are fluxes through the same closed surface, with the arm times
// itself and times its products: they are those of the volume that is returned with them, about
// whatever point they are taken. Each term has an error of its own. Over the examples the centre is
// known to 1e-9 mm; the fixed rule was up to 0.09 mm off on a body there (a coil spring), 0.34 mm on
// a face. That rule is off on FLAT faces, too, where the OUTLINE has many spans: by 0.5 % of the area
// on the ground end of that spring, by 12 % where an outline of one spline has 16 waves.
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

#include <Adaptor3d_Curve.hxx>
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
#include <Precision.hxx>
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
#include <gp_Mat.hxx>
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

// What is integrated: a volume or an area, and the point its moments are taken about (for a volume,
// the arm of the flux as well), with how far the shape reaches from it.
struct About {
  bool volume;
  gp_Pnt point;
  double reach = 0.0;
  // What the flux of the arm is divided by to be a volume, that of the arm times itself to be the
  // volume's first moment, and that of the arm times its products to be the second.
  double share(int order) const { return volume ? 3.0 + order : 1.0; }
  // What a surface may lack or have too much, as volume or moment, when its normal does not add up
  // to 0.
  double open(const gp_XYZ& normal, int order = 0) const {
    double out = normal.Modulus() * reach / share(order);
    for (int k = 0; k < order; ++k) {
      out *= reach;
    }
    return out;
  }
};

// The terms of an integral: the volume or area alone (1), or with its first moments x, y, z and its
// second ones xx, yy, zz, xy, yz, zx (10).
constexpr int MASS = 1, MOMENTS = 10;
constexpr int order_of(int term) { return term == 0 ? 0 : term < 4 ? 1 : 2; }

// The terms with the size of what each added up, which says when a difference is rounding, and for
// a volume the integral of the normal beside them.
template <int T>
struct Terms {
  std::array<double, T> value{}, error{}, size{};
  gp_XYZ normal{0.0, 0.0, 0.0};
  // Of the normal's integral, and the area it was taken over.
  double normal_error = 0.0, area = 0.0;
  void add(const Terms& part, double sign = 1.0) {
    for (int k = 0; k < T; ++k) {
      value[k] += sign * part.value[k];
      error[k] += part.error[k];
      size[k] += part.size[k];
    }
    normal += sign * part.normal;
    normal_error += part.normal_error;
    area += part.area;
  }
  Terms times(double by) const {
    Terms out;
    out.add(*this, by);
    for (int k = 0; k < T; ++k) {
      out.error[k] *= std::fabs(by);
      out.size[k] *= std::fabs(by);
    }
    out.normal_error *= std::fabs(by);
    out.area *= std::fabs(by);
    return out;
  }
  // What a piece of surface at `arm` from the point adds. `by` is its area or the flux of the arm
  // through it, and `size` that of what `by` was added up from.
  static Terms at(const About& about, const gp_XYZ& arm, double by, double size,
                  const gp_XYZ& normal) {
    Terms out;
    out.normal = normal;
    out.value[0] = by / about.share(0);
    out.size[0] = size / about.share(0);
    if constexpr (T > MASS) {
      const double x = arm.X(), y = arm.Y(), z = arm.Z(), far = arm.Modulus();
      const std::array<double, T> times{1.0, x, y, z, x * x, y * y, z * z, x * y, y * z, z * x};
      const std::array<double, 3> sizes{size, size * far, size * far * far};
      for (int k = 1; k < T; ++k) {
        out.value[k] = by * times[k] / about.share(order_of(k));
        out.size[k] = sizes[order_of(k)] / about.share(order_of(k));
      }
    }
    return out;
  }
};

// The terms of the triangle p, q, r. Exact: the middles of its sides are a rule for all that is of
// the second degree in the place.
template <int T>
Terms<T> triangle(const About& about, const gp_Pnt& p, const gp_Pnt& q, const gp_Pnt& r) {
  const gp_XYZ normal = 0.5 * gp_Vec(p, q).Crossed(gp_Vec(q, r)).XYZ();
  const gp_XYZ a = p.XYZ() - about.point.XYZ();
  const double by = about.volume ? a.Dot(normal) : normal.Modulus();
  if constexpr (T == MASS) {
    return Terms<T>::at(about, a, by, 0.0, normal);
  } else {
    const gp_XYZ b = q.XYZ() - about.point.XYZ(), c = r.XYZ() - about.point.XYZ();
    Terms<T> out;
    for (const gp_XYZ& side : {a + b, b + c, c + a}) {
      out.add(Terms<T>::at(about, 0.5 * side, by / 3.0, 0.0, normal / 3.0));
    }
    return out;
  }
}

// The error of what is not known.
constexpr double UNKNOWN = std::numeric_limits<double>::infinity();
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
template <int T>
class FaceIntegral {
 public:
  using Sum = Terms<T>;

  // The area of the face, or the flux through it and through the gap to its edges: its share of
  // the solid's volume.
  FaceIntegral(const TopoDS_Face& face, const About& about)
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
      if (about_.volume && !from.IsNull() && !to.IsNull()) {
        if (BRep_Tool::Degenerated(edge)) {
          out.add(fan(curve, ends, BRep_Tool::Pnt(from)), sign);
        } else {
          const BRepAdaptor_Curve line(edge);
          const gp_Pnt begin = line.Value(line.FirstParameter()), end = line.Value(line.LastParameter());
          out.add(gap(curve, ends, line), sign);
          out.add(triangle<T>(about_, on_surface(start), BRep_Tool::Pnt(from),
                              sign > 0.0 ? begin : end));
          out.add(triangle<T>(about_, on_surface(stop), sign > 0.0 ? end : begin,
                              BRep_Tool::Pnt(to)));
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
        corners.ChangeFromKey(to).pole |= BRep_Tool::Degenerated(edge);
      }
    }
    for (Standard_Integer i = 1; i <= corners.Extent(); ++i) {
      out.add(jumps(BRep_Tool::Pnt(TopoDS::Vertex(corners.FindKey(i))),
                    corners.ChangeFromIndex(i)));
    }
    return out;
  }

 private:
  // Where the boundary curves that end at a vertex stop, and those from it start; and whether an
  // edge without length is one of them, which lies at a pole of the surface.
  struct Corner {
    std::vector<gp_Pnt2d> starts, stops;
    bool pole = false;
  };
  // (Its order reaches the sum as rounding only, and is the order of the edges.)
  using Corners = NCollection_IndexedDataMap<TopoDS_Shape, Corner, TopTools_ShapeMapHasher>;

  BRepAdaptor_Surface surface_;
  const About& about_;
  long points_ = POINTS;  // how many more may be evaluated
  bool v_inside_ = false;
  std::vector<double> inner_, outer_;  // the knots of the two parameters

  // Along v, a boundary runs once round the face the other way than along u.
  double turn() const { return v_inside_ ? -1.0 : 1.0; }

  std::vector<double> knots(bool u) const {
    if (surface_.GetType() == (u ? GeomAbs_SurfaceOfExtrusion : GeomAbs_SurfaceOfRevolution)) {
      // The surface has the spans of the curve it is swept from, but only tells those of a spline,
      // not those of an offset from one: so the curve is asked.
      const double first = u ? surface_.FirstUParameter() : surface_.FirstVParameter();
      const double last = u ? surface_.LastUParameter() : surface_.LastVParameter();
      const Handle(Adaptor3d_Curve) from =
          surface_.BasisCurve()->Trim(first, last, Precision::PConfusion());
      TColStd_Array1OfReal t(1, 1 + from->NbIntervals(GeomAbs_CN));
      from->Intervals(t, GeomAbs_CN);
      return std::vector<double>(t.begin(), t.end());
    }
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
    kronrod.normal_error += (kronrod.normal - gauss.normal).Modulus();
    bool agree = !about_.volume ||
                 about_.open(kronrod.normal - gauss.normal) <= AGREE_NORMAL * kronrod.size[0];
    for (int k = 0; k < T; ++k) {
      const double differ = std::fabs(kronrod.value[k] - gauss.value[k]);
      kronrod.error[k] += differ;
      agree = agree && differ <= AGREE * kronrod.size[k];
    }
    out = kronrod.times(half);
    return agree;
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
    const gp_Vec normal = du.Crossed(dv), arm(about_.point, p);
    const double area = normal.Magnitude();
    Sum out = about_.volume ? Sum::at(about_, arm.XYZ(), arm.Dot(normal), arm.Magnitude() * area,
                                      normal.XYZ())
                            : Sum::at(about_, arm.XYZ(), area, area, gp_XYZ());
    out.area = area;
    return out;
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
      return across(p, d.X() * du + d.Y() * dv, q, rate * dq);
    });
  }

  // The flux through the straight line from the point p of one curve to the point q of another,
  // which move by dp and dq. Exact: by the Gauss rule of one point along the line for the volume,
  // of two for the moments.
  Sum across(const gp_Pnt& p, const gp_Vec& dp, const gp_Pnt& q, const gp_Vec& dq) const {
    const gp_Vec arm(about_.point, p), line(p, q);
    // Most gaps are nothing but the rounding of p and q, so that the rules need not agree on more
    // than 1e-2 * AGREE of these.
    const double size = 1e-2 * p.XYZ().Modulus() * arm.Magnitude() * dp.Magnitude();
    const auto at = [&](double s, double weight) {
      const gp_Vec normal = line.Crossed(weight * ((1.0 - s) * dp + s * dq));
      return Sum::at(about_, (arm + s * line).XYZ(), arm.Dot(normal), weight * size, normal.XYZ());
    };
    if constexpr (T == MASS) {
      return at(0.5, 1.0);
    } else {
      const double off = 0.5 / std::sqrt(3.0);
      Sum out = at(0.5 - off, 0.5);
      out.add(at(0.5 + off, 0.5));
      return out;
    }
  }

  gp_Pnt on_surface(const gp_Pnt2d& uv) const { return surface_.Value(uv.X(), uv.Y()); }

  // The flux through the straight lines from a curve on the surface to the point `q`.
  Sum fan(const Geom2dAdaptor_Curve& curve, const std::vector<double>& ends, const gp_Pnt& q) {
    return over_all(ends, [&](double t) {
      gp_Pnt2d uv;
      gp_Vec2d d;
      curve.D1(t, uv, d);
      gp_Pnt p;
      gp_Vec du, dv;
      surface_.D1(uv.X(), uv.Y(), p, du, dv);
      return across(p, d.X() * du + d.Y() * dv, q, gp_Vec());
    });
  }

  // Whether the surface is one point all the way from `a` to `b`, like at the tip of a cone.
  bool at_a_pole(const gp_Pnt2d& a, const gp_Pnt2d& b) const {
    for (const double part : {0.2, 0.5, 0.7}) {
      const gp_Pnt2d between(a.XY() + part * (b.XY() - a.XY()));
      if (on_surface(between).Distance(on_surface(a)) > Precision::Confusion()) {
        return false;
      }
    }
    return true;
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
          double far = apart(at.stops[i], at.starts[j]);
          if (!std::isfinite(far) && !at.pole && at_a_pole(at.stops[i], at.starts[j])) {
            far = 1.0;  // the edge that should lie there is missing
          }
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
      if (about_.volume) {
        out.add(fan(line, ends, v));
      }
    }
    // What is left is a turn apart, without the seam that would close the boundary, or has nothing
    // to go to at all. What the missing edge adds is not known.
    if (!at.starts.empty() || !at.stops.empty()) {
      out.error.fill(UNKNOWN);
    }
    return out;
  }
};

// The same of a face that has no surface, only triangles.
template <int T>
Terms<T> over_triangles(const TopoDS_Face& face, const About& about) {
  TopLoc_Location place;
  const Handle(Poly_Triangulation) mesh = BRep_Tool::Triangulation(face, place);
  if (mesh.IsNull()) {
    throw std::runtime_error("a face has neither a surface nor triangles");
  }
  const gp_Trsf to = place.Transformation();
  Terms<T> out;
  for (Standard_Integer k = 1; k <= mesh->NbTriangles(); ++k) {
    Standard_Integer a = 0, b = 0, c = 0;
    mesh->Triangle(k).Get(a, b, c);
    out.add(triangle<T>(about, mesh->Node(a).Transformed(to), mesh->Node(b).Transformed(to),
                        mesh->Node(c).Transformed(to)));
  }
  return out;
}

std::vector<TopoDS_Face> faces_of(TopExp_Explorer ex) {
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
About middle_of(bool volume, const std::vector<gp_Pnt>& corners) {
  gp_XYZ middle(0.0, 0.0, 0.0);
  for (const gp_Pnt& corner : corners) {
    middle += corner.XYZ();
  }
  About about{volume,
              gp_Pnt(corners.empty() ? middle : middle / static_cast<double>(corners.size()))};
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

// The integral over some faces, and the point its moments are taken about.
template <int T>
struct Part {
  About about;
  Terms<T> sum;
};

// `faces` together: their area or their volume, about the middle of their vertices. What is open
// counts by its distance from there.
template <int T>
Part<T> together(const std::vector<TopoDS_Face>& faces, bool volume) {
  const bool about_middle = volume || T > MASS;
  Part<T> out{middle_of(volume, about_middle ? corners_of(faces) : std::vector<gp_Pnt>()), {}};
  const About& about = out.about;
  for (const TopoDS_Face& face : faces) {
    if (volume && !bounds(face)) {
      continue;
    }
    TopLoc_Location place;
    out.sum.add(BRep_Tool::Surface(face, place).IsNull()
                    ? over_triangles<T>(face, about)
                    : FaceIntegral<T>(face, about).over(face),
                volume ? side(face) : 1.0);
  }
  for (int k = 0; k < T; ++k) {
    out.sum.error[k] += about.open(out.sum.normal, order_of(k));
  }
  return out;
}

// `take` for the faces of each solid of `s`, and then for those outside a solid.
template <class Take>
void each_group(const TopoDS_Shape& s, const Take& take) {
  for (TopExp_Explorer solid(s, TopAbs_SOLID); solid.More(); solid.Next()) {
    take(faces_of(TopExp_Explorer(solid.Current(), TopAbs_FACE)));
  }
  take(faces_of(TopExp_Explorer(s, TopAbs_FACE, TopAbs_SOLID)));
}

// Every solid of `s` about its own middle, and the faces outside them together. None where a face
// cannot be integrated from knot to knot, such as one whose edge has no curve on it.
template <int T>
std::vector<Part<T>> parts(const TopoDS_Shape& s, bool volume) {
  std::vector<Part<T>> out;
  try {
    each_group(s, [&](const std::vector<TopoDS_Face>& faces) {
      out.push_back(together<T>(faces, volume));
    });
  } catch (...) {
    return {};
  }
  for (const Part<T>& part : out) {
    for (int k = 0; k < T; ++k) {
      if (!std::isfinite(part.sum.value[k]) || !std::isfinite(part.sum.error[k])) {
        return {};
      }
    }
  }
  return out;
}

// The kernel's fixed rule, which does not say how far it is off.
GProp_GProps by_fixed_rule(const TopoDS_Shape& s, bool volume) {
  GProp_GProps props;
  if (volume) {
    BRepGProp::VolumeProperties(s, props);
  } else {
    BRepGProp::SurfaceProperties(s, props);
  }
  return props;
}

Integral measure(const TopoDS_Shape& s, bool volume) {
  if (s.IsNull()) {
    return {};
  }
  Integral out;
  const std::vector<Part<MASS>> all = parts<MASS>(s, volume);
  for (const Part<MASS>& part : all) {
    out.value += part.sum.value[0];
    out.error += part.sum.error[0];
  }
  return all.empty() ? Integral{by_fixed_rule(s, volume).Mass(), UNKNOWN} : out;
}

MassProperties properties(const TopoDS_Shape& s, bool volume) {
  MassProperties out;
  out.centre_error = out.inertia_error = UNKNOWN;
  if (s.IsNull()) {
    return out;
  }
  const std::vector<Part<MOMENTS>> all = parts<MOMENTS>(s, volume);
  if (all.empty()) {
    const GProp_GProps props = by_fixed_rule(s, volume);
    out.mass = {props.Mass(), UNKNOWN};
    out.centre = props.CentreOfMass().XYZ();
    out.inertia = props.MatrixOfInertia();
    return out;
  }
  gp_XYZ first(0.0, 0.0, 0.0);
  for (const Part<MOMENTS>& part : all) {
    const auto& v = part.sum.value;
    out.mass.value += v[0];
    out.mass.error += part.sum.error[0];
    first += v[0] * part.about.point.XYZ() + gp_XYZ(v[1], v[2], v[3]);
  }
  if (!(std::fabs(out.mass.value) > out.mass.error)) {
    out.centre = all.front().about.point.XYZ();
    return out;  // nothing that has a middle
  }
  out.centre = first / out.mass.value;
  // Every part moved to there (Steiner), so that far parts do not cancel.
  double first_error = 0.0, second_error = 0.0;
  gp_Mat second(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  for (const Part<MOMENTS>& part : all) {
    const auto& v = part.sum.value;
    const auto& e = part.sum.error;
    const gp_XYZ to = part.about.point.XYZ() - out.centre, own(v[1], v[2], v[3]);
    const double far = to.Modulus();
    const double e1 = gp_XYZ(e[1], e[2], e[3]).Modulus();
    const auto entry = [&](int i, int j) {
      return own.Coord(i) * to.Coord(j) + to.Coord(i) * own.Coord(j) +
             v[0] * to.Coord(i) * to.Coord(j);
    };
    const double xy = v[7] + entry(1, 2), yz = v[8] + entry(2, 3), zx = v[9] + entry(3, 1);
    second += gp_Mat(v[4] + entry(1, 1), xy, zx, xy, v[5] + entry(2, 2), yz, zx, yz,
                     v[6] + entry(3, 3));
    first_error += e1 + e[0] * far;
    second_error += *std::max_element(e.begin() + 4, e.end()) + 2.0 * e1 * far + e[0] * far * far;
  }
  out.centre_error = first_error / (std::fabs(out.mass.value) - out.mass.error);
  const double trace = second.Value(1, 1) + second.Value(2, 2) + second.Value(3, 3);
  out.inertia = gp_Mat(trace, 0.0, 0.0, 0.0, trace, 0.0, 0.0, 0.0, trace) - second;
  out.inertia_error =
      2.0 * second_error + std::fabs(out.mass.value) * out.centre_error * out.centre_error;
  return out;
}

// What two integrals over the same faces may be apart by beyond the difference of their rules: what
// the rules need not agree on, and rounding, in parts of the size of what was added up.
constexpr double LEFT_OUT = 2e-10;

}  // namespace

FaceShare face_share(const TopoDS_Face& face) {
  const About about = middle_of(true, outline(face));
  TopLoc_Location place;
  Terms<MASS> sum;
  if (BRep_Tool::Surface(face, place).IsNull()) {
    sum = over_triangles<MASS>(face, about);
  } else {
    FaceIntegral<MASS> integral(face, about);
    sum = integral.over(TopoDS::Face(face.Oriented(TopAbs_FORWARD)));
    if (!integral.settled()) {
      sum.error[0] = UNKNOWN;
    }
  }
  return {about.point.XYZ(), about.reach, sum.value[0],     sum.error[0],
          sum.size[0],       sum.normal,  sum.normal_error, sum.area};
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

MassProperties volume_properties(const TopoDS_Shape& s) { return properties(s, true); }

MassProperties area_properties(const TopoDS_Shape& s) { return properties(s, false); }

}  // namespace datum_occt
