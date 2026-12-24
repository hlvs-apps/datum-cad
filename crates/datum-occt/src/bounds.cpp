// Boxes that are proven to hold a vertex, an edge, a face, or a piece of one.
//
// Two shapes whose boxes are apart need no measurement, if the boxes ENCLOSE them. BRepBndLib's do not
// for every geometry: a surface of extrusion or revolution, an offset or other surface is a 33x33 grid
// of samples; a B-spline or Bezier curve a sampled polygon grown by 1.5x a sag estimate; a partial
// torus takes cos 45 deg as 0.71 — an extruded ellipse's wall was 0.47 mm outside its box. So a box is
// built here from geometry whose bound is PROVEN, and any other geometry has none:
// - a vertex: its point;
// - an edge: its 3D curve over the edge's range (what BRepExtrema measures of it) — a line
//   segment, a circle or ellipse arc (BndLib: the exact extrema of each coordinate), a B-spline or
//   Bezier curve (`spline_box`);
// - a face: its surface over the face's UV bounds (BRepTools::UVBounds — the rectangle
//   BRepExtrema's point / curve / surface extrema search, and the box of the face's pcurves) —
//   a plane (the four corners), a cylinder or cone (BndLib: the two boundary arcs, the surface
//   being linear in v between them), a sphere (BndLib: the axis extremes inside the patch and
//   the boundary arcs), a torus (`torus_box`), a B-spline or Bezier surface (`spline_box`), a surface
//   of linear extrusion (its basis curve's box swept over the v range) or of revolution (`ring_box`
//   round its basis curve's box);
// each grown by the tolerance.
//
// One box around the wall of a long curved track also holds everything that stands on the track. So a
// curve or face is halved into `Pieces` where it matters, each with a box by the same rules, until all
// of them are clear of the other shape.

#include "src/bounds.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <BndLib.hxx>
#include <BndLib_Add3dCurve.hxx>
#include <Bnd_Box.hxx>
#include <ElSLib.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_BezierSurface.hxx>
#include <Geom_Line.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <Geom_SurfaceOfLinearExtrusion.hxx>
#include <Geom_SurfaceOfRevolution.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Vertex.hxx>
#include <gp.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax2.hxx>
#include <gp_Ax3.hxx>
#include <gp_Circ.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <gp_Torus.hxx>
#include <gp_Vec.hxx>
#include <gp_XYZ.hxx>

namespace datum_occt {

bool free_form(const TopoDS_Shape& x) {
  if (x.ShapeType() == TopAbs_FACE) {
    return BRepAdaptor_Surface(TopoDS::Face(x), Standard_False).GetType() > GeomAbs_Torus;
  }
  return x.ShapeType() == TopAbs_EDGE &&
         BRepAdaptor_Curve(TopoDS::Edge(x)).GetType() > GeomAbs_Parabola;
}

// How much a polynomial of degree `p` bounded by M on an interval of length `span` can grow at
// a distance `d` outside it: |q| <= M T_p(1 + 2d / span), T_p the Chebyshev polynomial
// (cosh(p acosh x) for x >= 1) — the extremal growth of a polynomial bounded on an interval.
// A face's UV bounds or an edge's range may overshoot the end knots by rounding (1e-13); the
// B-spline is then evaluated on its end span's polynomial extended that far.
static double extension_growth(int p, double d, double span) {
  if (!(d > 0.0)) {
    return 1.0;
  }
  if (!(span > 0.0) || p < 0) {
    return HUGE_VAL;
  }
  const double x = 1.0 + 2.0 * d / span;
  return std::cosh(static_cast<double>(p) * std::acosh(x)) * (1.0 + 1.0e-12);
}

// The poles `[first, last]` (1-based) of a NON-periodic B-spline of degree `p` with `n` poles
// and flat knots `flat` (t_1..t_n+p+1) whose convex hull holds its points over the part of
// `[u1, u2]` inside [t_p+1, t_n+1] — on the span [t_k, t_k+1] (k = p+1..n) only the basis
// functions k-p..k are non-zero — and in `grow` (>= 1) the `extension_growth` of the part
// outside: at most one end span beyond the end knots (else `false`).
static bool spline_span_poles(const TColStd_Array1OfReal& flat, int p, int n, double u1,
                              double u2, int& first, int& last, double& grow) {
  const int lo = flat.Lower();  // t_k = flat(lo + k - 1)
  if (p < 1 || n < p + 1 || flat.Length() != n + p + 1 || !(u1 <= u2)) {
    return false;
  }
  const double t_first = flat(lo + p), t_last = flat(lo + n);
  // The end spans whose polynomials an overshoot extends: [t_p+1, t_p+2] and [t_n, t_n+1].
  const double head = flat(lo + p + 1) - t_first, tail = t_last - flat(lo + n - 1);
  const double d1 = t_first - u1, d2 = u2 - t_last;
  if (!(d1 <= head) || !(d2 <= tail)) {
    return false;  // further out than one end span (or a degenerate one)
  }
  grow = std::max(extension_growth(p, d1, head), extension_growth(p, d2, tail));
  const double a = std::min(std::max(u1, t_first), t_last);
  const double b = std::max(std::min(u2, t_last), t_first);
  int k1 = p + 1;  // the last span starting at or before a
  while (k1 < n && flat(lo + k1) <= a) {
    ++k1;
  }
  int k2 = n;  // the first span ending at or after b
  while (k2 > p + 1 && flat(lo + k2 - 1) >= b) {
    --k2;
  }
  first = std::max(1, std::min(k1, k2) - p);
  last = std::min(n, std::max(k1, k2));
  return std::isfinite(grow);
}

// The box of points with weights (all 1 when not rational), grown for an extension: a point in
// their hull has |S - c| <= h per coordinate (c the box centre, h its half-widths); a point of
// an extended polynomial piece whose X - c W and W - wmid were so bounded on the piece (W the
// weight sum, between wlo and whi) has |S - c| <= h whi g / (wmid - whalf g), `g` its growth.
struct PoleBox {
  double lo[3] = {HUGE_VAL, HUGE_VAL, HUGE_VAL};
  double hi[3] = {-HUGE_VAL, -HUGE_VAL, -HUGE_VAL};
  double wlo = HUGE_VAL, whi = -HUGE_VAL;
  void add(const gp_Pnt& p, double w) {
    for (int k = 0; k < 3; ++k) {
      lo[k] = std::min(lo[k], p.Coord(k + 1));
      hi[k] = std::max(hi[k], p.Coord(k + 1));
    }
    wlo = std::min(wlo, w);
    whi = std::max(whi, w);
  }
  // Into `out`, grown by `g`; `false` when the weights leave no positive bound.
  bool put(double g, Bnd_Box& out) const {
    if (!(wlo > 0.0) || !(whi >= wlo) || !(g >= 1.0) || !std::isfinite(g)) {
      return false;
    }
    double factor = 1.0;
    if (g > 1.0) {
      const double wmid = 0.5 * (wlo + whi), whalf = 0.5 * (whi - wlo);
      const double denominator = wmid - whalf * g;
      if (!(denominator > 0.0)) {
        return false;
      }
      factor = whi * g / denominator;
    }
    double b[6];
    for (int k = 0; k < 3; ++k) {
      const double c = 0.5 * (lo[k] + hi[k]), h = 0.5 * (hi[k] - lo[k]) * factor;
      b[k] = c - h;
      b[k + 3] = c + h;
    }
    out.Update(b[0], b[1], b[2], b[3], b[4], b[5]);
    return true;
  }
};

// A pole times its weight, and the weight.
using Pole = std::array<double, 4>;

// The most poles a span has in one direction (`Geom_BSplineSurface::MaxDegree()` + 1).
static constexpr int MOST_POLES = 26;

// One direction of a spline over a range of its parameter.
struct Reach {
  int first = 1, last = 1;  // the poles whose hull holds it there
  double grow = 1.0;        // see `spline_span_poles`
  // The range lies in ONE span, the one the last pole starts: then poles of just this part are made
  // (`part_poles`).
  bool one_span = false;
  const TColStd_Array1OfReal* flat = nullptr;
  int degree = 0;
  double from = 0.0, to = 0.0;
};

static bool reach_of(const TColStd_Array1OfReal& flat, bool periodic, int degree, int poles, double from,
                     double to, Reach& r) {
  r = Reach();
  r.flat = &flat;
  r.degree = degree;
  r.from = from;
  r.to = to;
  if (periodic) {  // all its points lie in the hull of all poles
    r.last = poles;
    return true;
  }
  if (!spline_span_poles(flat, degree, poles, from, to, r.first, r.last, r.grow)) {
    return false;
  }
  r.one_span = r.last - r.first == degree && degree < MOST_POLES &&
               flat(flat.Lower() + r.last - 1) < flat(flat.Lower() + r.last);
  return true;
}

// The Bezier poles that the spline has on the range of `r` alone, in place of its poles there (every
// `stride`th of `poles`): the blossom of the span's polynomial at `degree - j` times the start and `j`
// times the end, by de Boor's steps. They hold the polynomial on the range, also where that overshoots
// the span.
static void part_poles(const Reach& r, Pole* poles, int stride) {
  const int p = r.degree;
  const auto knot = [&](int i) { return (*r.flat)(r.flat->Lower() + i - 1); };
  std::array<Pole, MOST_POLES> given, d;
  for (int m = 0; m <= p; ++m) {
    given[m] = poles[m * stride];
  }
  for (int j = 0; j <= p; ++j) {
    d = given;
    for (int step = 1; step <= p; ++step) {
      const double x = step <= p - j ? r.from : r.to;
      for (int m = p; m >= step; --m) {
        const int i = r.first + m;
        const double t = (x - knot(i)) / (knot(i + p + 1 - step) - knot(i));
        for (int c = 0; c < 4; ++c) {
          d[m][c] = (1.0 - t) * d[m - 1][c] + t * d[m][c];
        }
      }
    }
    poles[j * stride] = d[p];
  }
}

// The box of a spline over the ranges of `u` and `v` (a curve: the one pole of a `Reach()`) added to
// `out`: a span lies in the hull of its poles, `at(i, j)` with their weights (none may be negative).
template <class At>
static bool spline_box(const Reach& u, const Reach& v, const At& at, Bnd_Box& out) {
  const int rows = u.last - u.first + 1, columns = v.last - v.first + 1;
  std::vector<Pole> poles;
  poles.reserve(static_cast<std::size_t>(rows) * static_cast<std::size_t>(columns));
  for (int i = u.first; i <= u.last; ++i) {
    for (int j = v.first; j <= v.last; ++j) {
      const std::pair<gp_Pnt, double> pole = at(i, j);
      const double w = pole.second;
      poles.push_back({pole.first.X() * w, pole.first.Y() * w, pole.first.Z() * w, w});
    }
  }
  if (u.one_span) {
    for (int j = 0; j < columns; ++j) {
      part_poles(u, poles.data() + j, columns);
    }
  }
  if (v.one_span) {
    for (int i = 0; i < rows; ++i) {
      part_poles(v, poles.data() + i * columns, 1);
    }
  }
  PoleBox box;
  for (const Pole& q : poles) {
    if (!(q[3] > 0.0)) {
      return false;
    }
    box.add(gp_Pnt(q[0] / q[3], q[1] / q[3], q[2] / q[3]), q[3]);
  }
  // (An extension in u, for each v inside, grows the bound by one factor, then in v by the other.)
  return box.put((u.one_span ? 1.0 : u.grow) * (v.one_span ? 1.0 : v.grow), out);
}

// The flat knots of a Bezier curve or surface of degree `p` over [from, to].
static TColStd_Array1OfReal bezier_knots(int p, double from, double to) {
  TColStd_Array1OfReal flat(1, 2 * p + 2);
  for (int i = 1; i <= p + 1; ++i) {
    flat(i) = from;
    flat(p + 1 + i) = to;
  }
  return flat;
}

// The box of curve `c` over `[u1, u2]` added to `out` when the geometry's bound is proven
// (see above); `false` for any other curve or range.
static bool sound_curve_box(const Adaptor3d_Curve& c, double u1, double u2, Bnd_Box& out) {
  if (!std::isfinite(u1) || !std::isfinite(u2) || !(u1 <= u2)) {
    return false;
  }
  Reach u;
  switch (c.GetType()) {
    case GeomAbs_Line:
      BndLib::Add(c.Line(), u1, u2, 0.0, out);
      return true;
    case GeomAbs_Circle:
      BndLib::Add(c.Circle(), u1, u2, 0.0, out);
      return true;
    case GeomAbs_Ellipse:
      BndLib::Add(c.Ellipse(), u1, u2, 0.0, out);
      return true;
    case GeomAbs_BSplineCurve: {
      const Handle(Geom_BSplineCurve) bs = c.BSpline();
      return !bs.IsNull() &&
             reach_of(bs->KnotSequence(), bs->IsPeriodic(), bs->Degree(), bs->NbPoles(), u1, u2, u) &&
             spline_box(u, Reach(),
                        [&](int i, int) { return std::make_pair(bs->Pole(i), bs->Weight(i)); }, out);
    }
    case GeomAbs_BezierCurve: {
      const Handle(Geom_BezierCurve) bz = c.Bezier();
      if (bz.IsNull()) {
        return false;
      }
      const TColStd_Array1OfReal flat =
          bezier_knots(bz->Degree(), bz->FirstParameter(), bz->LastParameter());
      return reach_of(flat, false, bz->Degree(), bz->NbPoles(), u1, u2, u) &&
             spline_box(u, Reach(),
                        [&](int i, int) { return std::make_pair(bz->Pole(i), bz->Weight(i)); }, out);
    }
    default:
      return false;
  }
}

// The box of all points at the angles [u1, u2] about the main direction of `frame`, at the distances
// [rmin, rmax] from it and the heights [zmin, zmax] along it. At a fixed angle the point is affine in
// distance and height, so it lies in the hull of the four of their ends — on the four circles of those
// radii and heights (BndLib's exact arc boxes).
static void ring_box(const gp_Ax3& frame, double u1, double u2, double rmin, double rmax, double zmin,
                     double zmax, Bnd_Box& out) {
  gp_Ax2 at = frame.Ax2();  // X and Y of the frame, a right-handed main direction
  for (double r : {rmin, rmax}) {
    for (double z : {zmin, zmax}) {
      at.SetLocation(frame.Location().Translated(gp_Vec(frame.Direction()) * z));
      BndLib::Add(gp_Circ(at, r), u1, u2, 0.0, out);
    }
  }
}

// The box of a torus over `[u1, u2] x [v1, v2]`: P(u, v) = O + r(v) e(u) + z(v) Z with
// r(v) = R + rho cos v, z(v) = rho sin v and e(u) = cos u X + sin u Y, so the `ring_box` of the exact
// ranges of r and z. `false` for a torus whose r(v) turns negative (a self-crossing one).
static bool torus_box(const gp_Torus& t, double u1, double u2, double v1, double v2,
                      Bnd_Box& out) {
  if (!(v1 <= v2)) {
    return false;
  }
  double cmin = 1.0, cmax = -1.0, smin = 1.0, smax = -1.0;
  if (v2 - v1 >= 2.0 * M_PI) {
    cmin = smin = -1.0;
    cmax = smax = 1.0;
  } else {
    auto take = [&](double c, double s) {
      cmin = std::min(cmin, c);
      cmax = std::max(cmax, c);
      smin = std::min(smin, s);
      smax = std::max(smax, s);
    };
    take(std::cos(v1), std::sin(v1));
    take(std::cos(v2), std::sin(v2));
    // The extremes of cos and sin inside the range: the multiples of pi/2.
    const double q = 0.5 * M_PI;
    for (double k = std::ceil(v1 / q); k * q <= v2; k += 1.0) {
      const long m = ((static_cast<long>(k) % 4) + 4) % 4;
      take(m == 0 ? 1.0 : (m == 2 ? -1.0 : 0.0), m == 1 ? 1.0 : (m == 3 ? -1.0 : 0.0));
    }
  }
  if (std::fabs(v1) > 1.0e6 || std::fabs(v2) > 1.0e6) {
    return false;  // no angle range
  }
  const double rho = t.MinorRadius();
  const double rmin = t.MajorRadius() + rho * cmin, rmax = t.MajorRadius() + rho * cmax;
  if (!(rmin >= 0.0) || !std::isfinite(rmax)) {
    return false;
  }
  ring_box(t.Position(), u1, u2, rmin, rmax, rho * smin, rho * smax, out);
  return true;
}

// The box of surface `s` over `[u1, u2] x [v1, v2]` added to `out` when the surface's bound is proven
// (see above); `false` otherwise.
static bool sound_surface_box(const GeomAdaptor_Surface& s, double u1, double u2, double v1, double v2,
                              Bnd_Box& out) {
  for (double x : {u1, u2, v1, v2}) {
    if (!std::isfinite(x) || Precision::IsInfinite(x)) {
      return false;
    }
  }
  if (!(u1 <= u2) || !(v1 <= v2)) {
    return false;
  }
  Reach u, v;
  switch (s.GetType()) {
    case GeomAbs_Plane: {
      const gp_Pln pln = s.Plane();
      for (double x : {u1, u2}) {
        for (double y : {v1, v2}) {
          out.Add(ElSLib::Value(x, y, pln));
        }
      }
      return true;
    }
    case GeomAbs_Cylinder:
      BndLib::Add(s.Cylinder(), u1, u2, v1, v2, 0.0, out);
      return true;
    case GeomAbs_Cone:
      BndLib::Add(s.Cone(), u1, u2, v1, v2, 0.0, out);
      return true;
    case GeomAbs_Sphere:
      BndLib::Add(s.Sphere(), u1, u2, v1, v2, 0.0, out);
      return true;
    case GeomAbs_Torus:
      return torus_box(s.Torus(), u1, u2, v1, v2, out);
    case GeomAbs_BSplineSurface: {
      const Handle(Geom_BSplineSurface) bs = s.BSpline();
      // (`SetUNotPeriodic` leaves weights of 0 on a surface without weights.)
      const bool rational = !bs.IsNull() && (bs->IsURational() || bs->IsVRational());
      return !bs.IsNull() &&
             reach_of(bs->UKnotSequence(), bs->IsUPeriodic(), bs->UDegree(), bs->NbUPoles(), u1, u2,
                      u) &&
             reach_of(bs->VKnotSequence(), bs->IsVPeriodic(), bs->VDegree(), bs->NbVPoles(), v1, v2,
                      v) &&
             spline_box(
                 u, v,
                 [&](int i, int j) {
                   return std::make_pair(bs->Pole(i, j), rational ? bs->Weight(i, j) : 1.0);
                 },
                 out);
    }
    case GeomAbs_BezierSurface: {
      const Handle(Geom_BezierSurface) bz = s.Bezier();
      if (bz.IsNull()) {
        return false;
      }
      double bu1 = 0.0, bu2 = 0.0, bv1 = 0.0, bv2 = 0.0;
      bz->Bounds(bu1, bu2, bv1, bv2);
      const TColStd_Array1OfReal flat_u = bezier_knots(bz->UDegree(), bu1, bu2);
      const TColStd_Array1OfReal flat_v = bezier_knots(bz->VDegree(), bv1, bv2);
      return reach_of(flat_u, false, bz->UDegree(), bz->NbUPoles(), u1, u2, u) &&
             reach_of(flat_v, false, bz->VDegree(), bz->NbVPoles(), v1, v2, v) &&
             spline_box(
                 u, v, [&](int i, int j) { return std::make_pair(bz->Pole(i, j), bz->Weight(i, j)); },
                 out);
    }
    case GeomAbs_SurfaceOfExtrusion: {
      // P(u, v) = C(u) + v D: the curve's box moved along the v range.
      Bnd_Box cb;
      if (!sound_curve_box(*s.BasisCurve(), u1, u2, cb) || cb.IsVoid()) {
        return false;
      }
      double x0, y0, z0, x1, y1, z1;
      cb.Get(x0, y0, z0, x1, y1, z1);
      const gp_XYZ d = s.Direction().XYZ();
      for (double y : {v1, v2}) {
        out.Add(gp_Pnt(gp_XYZ(x0, y0, z0) + d * y));
        out.Add(gp_Pnt(gp_XYZ(x1, y1, z1) + d * y));
      }
      return true;
    }
    case GeomAbs_SurfaceOfRevolution: {
      // P(u, v) = C(v) turned by u about the axis: every point keeps its height along the axis and
      // its distance from it. C(v) lies in a ball round the middle of its box, so its height,
      // distance and angle differ from those of the middle by no more than the ball's.
      Bnd_Box cb;
      if (!sound_curve_box(*s.BasisCurve(), v1, v2, cb) || cb.IsVoid() || cb.IsOpen()) {
        return false;
      }
      const gp_Ax1 axis = s.AxeOfRevolution();
      const gp_XYZ low = cb.CornerMin().XYZ(), high = cb.CornerMax().XYZ();
      const gp_Vec arm(axis.Location(), gp_Pnt((low + high) / 2.0));
      const double ball = 0.5 * (high - low).Modulus() * (1.0 + 1e-12);
      const double z = arm.Dot(axis.Direction());
      const gp_Vec out_of_axis = arm - gp_Vec(axis.Direction()) * z;
      const double r = out_of_axis.Magnitude();
      const bool beside = r > ball && r > Precision::Confusion();  // else at any angle
      const gp_Ax3 frame = beside ? gp_Ax3(axis.Location(), axis.Direction(), gp_Dir(out_of_axis))
                                  : gp_Ax3(axis.Location(), axis.Direction());
      const double turn = beside ? std::asin(ball / r) * (1.0 + 1e-12) : 2.0 * M_PI;
      const bool whole = u2 - u1 + 2.0 * turn >= 2.0 * M_PI;
      ring_box(frame, whole ? 0.0 : u1 - turn, whole ? 2.0 * M_PI : u2 + turn, std::max(0.0, r - ball),
               r + ball, z - ball, z + ball, out);
      return true;
    }
    default:
      return false;
  }
}

// The bounds of `box`, if it has any, into `r`.
static bool ends_of(const Bnd_Box& box, BoxEnds& r) {
  if (box.IsVoid() || box.IsOpen()) {
    return false;
  }
  box.Get(r[0], r[1], r[2], r[3], r[4], r[5]);  // with BndLib's gap, if any
  return std::all_of(r.begin(), r.end(), [](double x) { return std::isfinite(x); });
}

bool sound_atom_box(const TopoDS_Shape& x, int kind, BoxEnds& r) {
  Bnd_Box box;
  double tolerance = 0.0;
  if (kind == 0) {
    const TopoDS_Vertex& v = TopoDS::Vertex(x);
    box.Add(BRep_Tool::Pnt(v));
    tolerance = BRep_Tool::Tolerance(v);
  } else if (kind == 1) {
    const TopoDS_Edge& e = TopoDS::Edge(x);
    double from = 0.0, to = 0.0;
    const Handle(Geom_Curve) curve = BRep_Tool::Curve(e, from, to);
    if (curve.IsNull() ||  // (it is only a curve on a surface)
        !sound_curve_box(GeomAdaptor_Curve(curve), from, to, box)) {
      return false;
    }
    tolerance = BRep_Tool::Tolerance(e);
  } else {
    const TopoDS_Face& f = TopoDS::Face(x);
    double u1 = 0.0, u2 = 0.0, v1 = 0.0, v2 = 0.0;
    BRepTools::UVBounds(f, u1, u2, v1, v2);
    if (!sound_surface_box(GeomAdaptor_Surface(BRep_Tool::Surface(f)), u1, u2, v1, v2, box)) {
      return false;
    }
    tolerance = BRep_Tool::Tolerance(f);
  }
  if (!ends_of(box, r) || !std::isfinite(tolerance)) {
    return false;
  }
  for (int k = 0; k < 3; ++k) {
    r[k] -= tolerance;
    r[k + 3] += tolerance;
  }
  return true;
}

double box_distance(const BoxEnds& a, const BoxEnds& b) {
  double s = 0.0;
  for (int k = 0; k < 3; ++k) {
    const double g = std::max({0.0, a[k] - b[k + 3], b[k] - a[k + 3]});
    s += g * g;
  }
  return std::sqrt(s);
}

bool boxes_near(const BoxEnds& a, const BoxEnds& b, double eps) {
  for (int k = 0; k < 3; ++k) {
    if (a[k] - b[k + 3] > eps || b[k] - a[k + 3] > eps) {
      return false;
    }
  }
  return true;
}

// ---- pieces ----------------------------------------------------------------------------------

// Two pieces this small (mm) that are near each other say that the two shapes are too.
static constexpr double LEAST_PIECE = 1e-3;

double diagonal(const BoxEnds& b) {
  return std::sqrt(std::pow(b[3] - b[0], 2) + std::pow(b[4] - b[1], 2) + std::pow(b[5] - b[2], 2));
}

// `c` without what trims it, and cut open where it closes when it is a periodic spline and [from, to]
// lies within one turn: then its spans can be told apart.
static Handle(Geom_Curve) opened(Handle(Geom_Curve) c, double from, double to) {
  while (const auto trimmed = Handle(Geom_TrimmedCurve)::DownCast(c)) {
    c = trimmed->BasisCurve();
  }
  const auto spline = Handle(Geom_BSplineCurve)::DownCast(c);
  if (spline.IsNull() || !spline->IsPeriodic() ||
      from < spline->FirstParameter() - Precision::PConfusion() ||
      to > spline->LastParameter() + Precision::PConfusion()) {
    return c;
  }
  const auto open = Handle(Geom_BSplineCurve)::DownCast(spline->Copy());
  open->SetNotPeriodic();
  return open;
}

// The same for a surface, over [lo[0], hi[0]] x [lo[1], hi[1]].
static Handle(Geom_Surface) opened(Handle(Geom_Surface) s, const std::array<double, 2>& lo,
                                   const std::array<double, 2>& hi) {
  while (const auto trimmed = Handle(Geom_RectangularTrimmedSurface)::DownCast(s)) {
    s = trimmed->BasisSurface();
  }
  if (const auto extruded = Handle(Geom_SurfaceOfLinearExtrusion)::DownCast(s)) {
    return new Geom_SurfaceOfLinearExtrusion(opened(extruded->BasisCurve(), lo[0], hi[0]),
                                             extruded->Direction());
  }
  if (const auto turned = Handle(Geom_SurfaceOfRevolution)::DownCast(s)) {
    return new Geom_SurfaceOfRevolution(opened(turned->BasisCurve(), lo[1], hi[1]), turned->Axis());
  }
  const auto spline = Handle(Geom_BSplineSurface)::DownCast(s);
  if (spline.IsNull() || !(spline->IsUPeriodic() || spline->IsVPeriodic())) {
    return s;
  }
  double u1 = 0.0, u2 = 0.0, v1 = 0.0, v2 = 0.0;
  spline->Bounds(u1, u2, v1, v2);
  const double hair = Precision::PConfusion();
  const auto open = Handle(Geom_BSplineSurface)::DownCast(spline->Copy());
  if (spline->IsUPeriodic() && lo[0] >= u1 - hair && hi[0] <= u2 + hair) {
    open->SetUNotPeriodic();
  }
  if (spline->IsVPeriodic() && lo[1] >= v1 - hair && hi[1] <= v2 + hair) {
    open->SetVNotPeriodic();
  }
  return open;
}

Pieces::Pieces(const TopoDS_Shape& atom, int kind) {
  Piece whole;
  try {
    if (read(atom, kind, whole) && bound(whole)) {
      pieces_.push_back(whole);
    }
  } catch (const Standard_Failure&) {
    // It has no pieces.
  }
}

// The geometry of the atom, and its parameters into `whole`.
bool Pieces::read(const TopoDS_Shape& atom, int kind, Piece& whole) {
  dim_ = kind;
  if (kind == 0) {
    const gp_Pnt at = BRep_Tool::Pnt(TopoDS::Vertex(atom));
    curve_.Load(new Geom_Line(at, gp::DZ()), 0.0, 0.0);  // the point at 0
    return true;
  }
  if (kind == 1) {
    const Handle(Geom_Curve) curve =
        BRep_Tool::Curve(TopoDS::Edge(atom), whole.lo[0], whole.hi[0]);
    if (curve.IsNull()) {
      return false;  // it is only a curve on a surface
    }
    curve_.Load(opened(curve, whole.lo[0], whole.hi[0]));
    return true;
  }
  const TopoDS_Face& face = TopoDS::Face(atom);
  BRepTools::UVBounds(face, whole.lo[0], whole.hi[0], whole.lo[1], whole.hi[1]);
  surface_.Load(opened(BRep_Tool::Surface(face), whole.lo, whole.hi));
  return true;
}

// The knots inside the whole of it, along each parameter. (Its spans have been read: `bound`.)
void Pieces::read_knots() {
  for (int k = 0; k < dim_; ++k) {
    TColStd_Array1OfReal ends(1, 1 + (dim_ == 1 ? curve_.NbIntervals(GeomAbs_CN)
                                      : k == 0  ? surface_.NbUIntervals(GeomAbs_CN)
                                                : surface_.NbVIntervals(GeomAbs_CN)));
    if (dim_ == 1) {
      curve_.Intervals(ends, GeomAbs_CN);
    } else if (k == 0) {
      surface_.UIntervals(ends, GeomAbs_CN);
    } else {
      surface_.VIntervals(ends, GeomAbs_CN);
    }
    const Piece& whole = pieces_.front();
    const double hair = 1e-9 * (whole.hi[k] - whole.lo[k]);
    for (const double t : ends) {
      if (t > whole.lo[k] + hair && t < whole.hi[k] - hair) {
        knots_[k].push_back(t);
      }
    }
  }
}

// (What the kernel cannot read has no proven box.)
bool Pieces::bound(Piece& p) const {
  try {
    Bnd_Box box;
    return (dim_ == 1 ? sound_curve_box(curve_, p.lo[0], p.hi[0], box)
                      : sound_surface_box(surface_, p.lo[0], p.hi[0], p.lo[1], p.hi[1], box)) &&
           ends_of(box, p.box);
  } catch (const Standard_Failure&) {
    return false;
  }
}

// Halve piece `i` in the direction that leaves the smaller boxes: at the middle one of the knots in it,
// so that the pieces soon lie in one span, or in the middle.
bool Pieces::halve(int i) {
  const Piece whole = pieces_[static_cast<std::size_t>(i)];
  if (whole.half != -1) {
    return whole.half >= 0;
  }
  if (i == 0) {
    read_knots();
  }
  std::array<Piece, 2> best;
  double least = HUGE_VAL;
  for (int k = 0; k < dim_; ++k) {
    const auto from = std::upper_bound(knots_[k].begin(), knots_[k].end(), whole.lo[k]);
    const auto to = std::lower_bound(from, knots_[k].end(), whole.hi[k]);
    const double cut = from < to ? *(from + (to - from) / 2) : 0.5 * (whole.lo[k] + whole.hi[k]);
    if (!(cut > whole.lo[k] && cut < whole.hi[k])) {
      continue;
    }
    std::array<Piece, 2> halves{whole, whole};
    halves[0].hi[k] = halves[1].lo[k] = cut;
    if (!bound(halves[0]) || !bound(halves[1])) {
      continue;
    }
    const double sum = diagonal(halves[0].box) + diagonal(halves[1].box);
    if (sum < least) {
      least = sum;
      best = halves;
    }
  }
  if (!std::isfinite(least)) {  // a point, or shorter than numbers tell apart
    pieces_[static_cast<std::size_t>(i)].half = -2;
    return false;
  }
  pieces_[static_cast<std::size_t>(i)].half = static_cast<int>(pieces_.size());
  pieces_.insert(pieces_.end(), best.begin(), best.end());
  return true;
}

bool Pieces::apart(Pieces& a, Pieces& b, double gap, int most, int& looks) {
  looks = 0;
  if (a.pieces_.empty() || b.pieces_.empty()) {
    return false;
  }
  const auto box = [](const Pieces& s, int i) -> const BoxEnds& {
    return s.pieces_[static_cast<std::size_t>(i)].box;
  };
  std::vector<std::pair<int, int>> open{{0, 0}};  // that may be nearer than `gap`, the nearest last
  while (!open.empty()) {
    const auto [i, j] = open.back();
    open.pop_back();
    ++looks;
    if (!boxes_near(box(a, i), box(b, j), gap)) {
      continue;
    }
    const double size_a = diagonal(box(a, i)), size_b = diagonal(box(b, j));
    if (looks >= most || std::max(size_a, size_b) < LEAST_PIECE) {
      return false;
    }
    // The larger one is halved, and its nearer half looked at first: two that touch soon show it.
    bool of_a = size_a >= size_b;
    if (!(of_a ? a.halve(i) : b.halve(j))) {
      of_a = !of_a;
      if (!(of_a ? a.halve(i) : b.halve(j))) {
        return false;
      }
    }
    const int half = of_a ? a.pieces_[static_cast<std::size_t>(i)].half
                          : b.pieces_[static_cast<std::size_t>(j)].half;
    const auto pair = [&](int h) { return of_a ? std::pair{h, j} : std::pair{i, h}; };
    const auto far = [&](int h) {
      return box_distance(box(a, pair(h).first), box(b, pair(h).second));
    };
    const int nearer = far(half + 1) < far(half) ? half + 1 : half;
    open.push_back(pair(half + half + 1 - nearer));
    open.push_back(pair(nearer));
  }
  return true;
}

double Pieces::outside(int most) {
  constexpr int STEPS = 8;
  double worst = pieces_.empty() ? HUGE_VAL : 0.0;
  for (std::size_t i = 0; i < pieces_.size(); ++i) {
    if (pieces_.size() < static_cast<std::size_t>(most)) {
      halve(static_cast<int>(i));
    }
    const Piece p = pieces_[i];
    const auto at = [&](int k, int step) { return p.lo[k] + (p.hi[k] - p.lo[k]) * step / STEPS; };
    for (int j = 0; j <= STEPS; ++j) {
      for (int k = 0; k <= (dim_ == 2 ? STEPS : 0); ++k) {
        const gp_Pnt s = dim_ == 2 ? surface_.Value(at(0, j), at(1, k)) : curve_.Value(at(0, j));
        worst = std::max(worst, box_distance(p.box, {s.X(), s.Y(), s.Z(), s.X(), s.Y(), s.Z()}));
      }
    }
  }
  return worst;
}

// ---- long shapes -----------------------------------------------------------------------------

static thread_local std::uint64_t t_piece_looks = 0;

std::uint64_t piece_looks() { return t_piece_looks; }

LongShapes::Known& LongShapes::known(const Atom& x) {
  const auto it = known_.find(x.id);
  if (it != known_.end()) {
    return it->second;
  }
  Known k;
  try {
    k.free_form = free_form(x.shape);
  } catch (const Standard_Failure&) {
    // An edge without a curve is left to the kernel.
  }
  return known_.emplace(x.id, std::move(k)).first->second;
}

LongShapes::Known& LongShapes::cut(const Atom& x) {
  Known& k = known(x);
  if (!k.pieces) {
    k.pieces.emplace(x.shape, x.kind);
    if (tolerances_) {
      for (const TopAbs_ShapeEnum type : {TopAbs_FACE, TopAbs_EDGE, TopAbs_VERTEX}) {
        k.tolerance = std::max(k.tolerance, BRep_Tool::MaxTolerance(x.shape, type));
      }
    }
  }
  return k;
}

bool LongShapes::apart(const Atom& a, const Atom& b, double gap) {
  // (The kernel measures a corner against an edge as fast as this.)
  if (a.kind + b.kind < 2 || !known(a.size >= b.size ? a : b).free_form) {
    return false;
  }
  left_ += 4;
  if (left_ < 16) {  // too few to find anything
    return false;
  }
  const int each = a.kind + b.kind == 4 ? 512 : 128;
  Known &one = cut(a), &other = cut(b);
  int looks = 0;
  const bool apart = Pieces::apart(*one.pieces, *other.pieces, gap + one.tolerance + other.tolerance,
                                   std::min(each, left_), looks);
  t_piece_looks += static_cast<std::uint64_t>(looks);
  left_ += (apart ? each : 0) - looks;
  return apart;
}

}  // namespace datum_occt
