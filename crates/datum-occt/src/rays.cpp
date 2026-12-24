// Where a ray crosses the faces of a shape.
//
// OCCT's `IntCurvesFace_Intersector` solves planes, cylinders, cones, spheres and tori in closed
// form, and these faces are left to it. On every other surface it looks for crossings on a mesh of
// some 40 x 40 points laid over the whole face, and what falls between them is lost without a
// word: an opening 2 mm long in a spline wall 100 mm long is reported on one side only, or not at
// all (issue #53).
//
// Here a free-form surface is taken as what it is, polynomials. Each span of it is a Bezier patch,
// which lies within the hull of its poles. Seen along the ray, the ray is a point, and a crossing
// is a place where the patch covers it. A piece of a patch is
//  - left out when the hull of its poles is clear of the ray,
//  - solved when it provably covers the ray at most once: its derivative turns and stretches too
//    little over the piece for two places to coincide. Newton's steps then lead to the crossing
//    from anywhere on it, or to its border when there is none,
//  - halved otherwise.
// So no crossing is lost, however narrow the opening it leads into. One on the border of two pieces
// is found from both and counted once.
//
// What is left is a ray that touches a face or runs along it: pieces that hug the ray and cannot
// be told apart by halving. Such a ray is cast again a few 1e-6 mm to the side, at ALL the faces
// of the shape, so that what it enters it also leaves. One that stays undecided is an error.
//
// An offset surface is no polynomial: it is followed by one within 1e-6 mm, and each crossing found
// on that is then settled on the surface itself.
//
// Where a surface closes in a tip, the top of an offset dome, it can leave a hole there that only
// the tolerance of the tip's vertex closes. A ray through such a hole is cast beside it too.

#include "src/rays.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <string>

#include <BRepAdaptor_Surface.hxx>
#include <BRepTools.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <BRep_Tool.hxx>
#include <ElCLib.hxx>
#include <GeomAPI_ProjectPointOnCurve.hxx>
#include <GeomAdaptor_Surface.hxx>
#include <GeomConvert.hxx>
#include <GeomConvert_ApproxSurface.hxx>
#include <GeomConvert_BSplineSurfaceToBezierSurface.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_BezierSurface.hxx>
#include <Geom_Circle.hxx>
#include <Geom_Conic.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_Line.hxx>
#include <Geom_OffsetCurve.hxx>
#include <Geom_OffsetSurface.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <Geom_SurfaceOfLinearExtrusion.hxx>
#include <Geom_SurfaceOfRevolution.hxx>
#include <Geom_SweptSurface.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <IntCurvesFace_Intersector.hxx>
#include <Precision.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Vertex.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax2.hxx>
#include <gp_Lin.hxx>
#include <gp_Pnt.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Vec.hxx>
#include <gp_XYZ.hxx>

namespace datum_occt {
namespace {

// A ray closer (mm) to the border of a surface than this meets it, as `Precision::Confusion`.
constexpr double TOUCH = 1e-7;
// How exactly (mm) a crossing lies on the ray.
constexpr double ON_RAY = 1e-9;
// How far (mm) the polynomials may be from a surface that is none (an offset surface).
constexpr double MOST_OFF = 1e-6;
// A side of a patch this close (mm) to the vertex of a degenerated edge is drawn together in it. (A
// STEP reader leaves the vertex a tolerance smaller than the hole.)
constexpr double DRAWN_TOGETHER = 1e-4;
// The pieces of ONE patch looked at for one ray before it counts as undecided. (3 to 9 on average
// on a thread, a helical gear, a loft, a thickened patch and a revolved spline, 2000 rays at each;
// the most was 133.)
constexpr int MOST_PIECES = 20000;
// A ray that cannot be decided is moved to the side this often, a little farther each time.
constexpr int MOST_SHIFTS = 6;
// How far ahead inside or outside must be before `RayCaster::side` believes it, and the most
// directions it looks in for that. (One direction can meet an edge that two faces both count.)
constexpr int CLEAR_LEAD = 3;
constexpr int MOST_LOOKS = 12;
// The most poles a patch has in one direction (`Geom_BSplineSurface::MaxDegree()` + 1).
constexpr int MOST_POLES = 26;

[[noreturn]] void refuse(const std::string& why) { throw std::runtime_error("ray_hits: " + why); }

// A ray and two directions square to it. Along it, a point is (a, b) beside the ray, at t.
struct Sight {
  gp_XYZ o, d, a, b;

  explicit Sight(const gp_Lin& ray) {
    const gp_Ax2 frame(ray.Location(), ray.Direction());
    o = ray.Location().XYZ();
    d = ray.Direction().XYZ();
    a = frame.XDirection().XYZ();
    b = frame.YDirection().XYZ();
  }
};

struct Seen {
  double a, b, t;
};

struct Range {
  double lo = std::numeric_limits<double>::infinity();
  double hi = -std::numeric_limits<double>::infinity();

  void add(double x) {
    lo = std::min(lo, x);
    hi = std::max(hi, x);
  }
  double middle() const { return 0.5 * (lo + hi); }
  double reach() const { return 0.5 * (hi - lo); }
  double most() const { return std::max(-lo, hi); }
  bool clear_of(double gap) const { return lo > gap || hi < -gap; }
};

struct Box {
  std::array<double, 3> lo, hi;

  Box() {
    lo.fill(std::numeric_limits<double>::infinity());
    hi.fill(-std::numeric_limits<double>::infinity());
  }
  void add(const gp_XYZ& p) {
    for (int k = 0; k < 3; ++k) {
      lo[k] = std::min(lo[k], p.Coord(k + 1));
      hi[k] = std::max(hi[k], p.Coord(k + 1));
    }
  }
  void add(const Box& other) {
    for (int k = 0; k < 3; ++k) {
      lo[k] = std::min(lo[k], other.lo[k]);
      hi[k] = std::max(hi[k], other.hi[k]);
    }
  }
  // Whether the ray comes within `gap` of the box.
  bool met(const Sight& ray, double gap) const {
    double from = -gap, to = std::numeric_limits<double>::infinity();
    for (int k = 0; k < 3; ++k) {
      const double o = ray.o.Coord(k + 1), d = ray.d.Coord(k + 1);
      const double near = lo[k] - gap - o, far = hi[k] + gap - o;
      if (std::abs(d) < 1e-15) {
        if (near > 0.0 || far < 0.0) {
          return false;
        }
        continue;
      }
      from = std::max(from, std::min(near / d, far / d));
      to = std::min(to, std::max(near / d, far / d));
    }
    return from <= to + gap;
  }
};

// One polynomial piece of a surface over [u0, u1] x [v0, v1].
struct Patch {
  double u0, u1, v0, v1;
  int nu, nv;         // its poles in either direction
  std::size_t poles;  // where they begin: (x w, y w, z w, w), v running fastest
  double least_w, most_w;
  Box box;
};

// The value and the derivatives of a patch seen along the ray.
struct Local {
  Seen at, du, dv;
};

void bernstein(int degree, double x, double* out) {
  out[0] = 1.0;
  for (int n = 1; n <= degree; ++n) {
    double carry = 0.0;
    for (int i = 0; i < n; ++i) {
      const double here = out[i];
      out[i] = carry + (1.0 - x) * here;
      carry = x * here;
    }
    out[n] = carry;
  }
}

void bernstein_slopes(int degree, double x, double* out) {
  double lower[MOST_POLES];
  bernstein(degree - 1, x, lower);
  for (int i = 0; i <= degree; ++i) {
    out[i] = degree * ((i > 0 ? lower[i - 1] : 0.0) - (i < degree ? lower[i] : 0.0));
  }
}

// How much farther off a border may be than what crosses it, where the two directions (ua, ub) and
// (va, vb) along the surface meet at a narrow angle seen along the ray. `det` is their product.
double slant(double ua, double ub, double va, double vb, double det) {
  return std::hypot(ua, ub) * std::hypot(va, vb) / std::abs(det);
}

// A crossing: where on the ray, and through which side of the surface. One the ray only passes, a
// little beside the border of the surface, is `beside` > 0: a real one of the same surface can be
// this far from it along the ray.
struct Crossing {
  double t;
  bool outward;
  double beside;
};

// A face on a free-form surface.
class SplineFace {
 public:
  explicit SplineFace(const TopoDS_Face& face) : face_(face) {
    read_surface();
    grow_tree();
    read_tolerances();
    read_tips();
  }

  // How far a ray has to move to be told from one that only touches this face.
  double shift() const { return 20.0 * off_; }

  // Whether the polynomials have the parameters the edges of the face are drawn in.
  bool own_parameters() const { return written_ == Written::Same; }

  // Whether they cover the face as its edges are drawn, but for whole turns on a surface that closes on
  // itself.
  bool drawn() const {
    Range u, v;
    for (const Patch& p : patches_) {
      u.add(p.u0);
      u.add(p.u1);
      v.add(p.v0);
      v.add(p.v1);
    }
    return (surface_->IsUPeriodic() ||
            (u.lo <= face_u0_ + TOUCH && u.hi >= face_u1_ - TOUCH)) &&
           (surface_->IsVPeriodic() || (v.lo <= face_v0_ + TOUCH && v.hi >= face_v1_ - TOUCH));
  }

  // How long a turn is, along u and v: 0 where the surface does not close on itself.
  std::array<double, 2> turns() const {
    return {surface_->IsUPeriodic() ? surface_->UPeriod() : 0.0,
            surface_->IsVPeriodic() ? surface_->VPeriod() : 0.0};
  }

  // The parameters the edges are drawn in at (u, v) of the polynomials. (Between two knots, where the two
  // are the same, they are never a turn apart.)
  std::array<double, 2> parameters(double u, double v) const {
    const gp_Pnt2d at = in_face_parameters(exact_->Value(u, v), u, v);
    const auto near = [](double x, double to, double turn) {
      return turn > 0.0 ? x - turn * std::round((x - to) / turn) : x;
    };
    const std::array<double, 2> turn = turns();
    return {near(at.X(), u, turn[0]), near(at.Y(), v, turn[1])};
  }

  // The polynomials the face is read as.
  std::vector<BezierPatch> patches() const {
    std::vector<BezierPatch> out;
    for (const Patch& p : patches_) {
      BezierPatch& to = out.emplace_back(BezierPatch{p.u0, p.u1, p.v0, p.v1, p.nu, p.nv, {}});
      for (int k = 0; k < p.nu * p.nv; ++k) {
        const std::array<double, 4>& pole = poles_[p.poles + k];
        to.poles.push_back({pole[0] / pole[3], pole[1] / pole[3], pole[2] / pole[3], pole[3]});
      }
    }
    return out;
  }

  // Adds where `ray` crosses the face; false when it cannot be told. `aside` grows to how far it
  // must move at least, where that is known.
  bool cross(const Sight& ray, std::vector<double>& out, double& aside) {
    for (const Tip& tip : tips_) {
      const gp_XYZ to = tip.at - ray.o;
      if (std::hypot(to * ray.a, to * ray.b) <= tip.open + off_ && to * ray.d >= -tip.open) {
        aside = std::max(aside, 3.0 * tip.open);
        return false;
      }
    }
    found_.clear();
    std::vector<int>& open = open_;
    open.assign(1, 0);
    while (!open.empty()) {
      const Node& node = tree_[open.back()];
      open.pop_back();
      if (!node.box.met(ray, off_)) {
        continue;
      }
      if (node.patch < 0) {
        open.push_back(node.right);
        open.push_back(node.left);
      } else if (!cross_patch(patches_[node.patch], ray)) {
        return false;
      }
    }
    // What passes beside a border counts, as the next face goes on there. Where the surface itself
    // does, round a seam or a tip, it is crossed on the other side, and that is the one.
    const auto crossed_beyond = [&](const Crossing& at) {
      return at.beside > 0.0 && std::any_of(found_.begin(), found_.end(), [&](const Crossing& x) {
               return x.beside == 0.0 && std::abs(x.t - at.t) <= at.beside;
             });
    };
    sure_.clear();
    std::copy_if(found_.begin(), found_.end(), std::back_inserter(sure_),
                 [&](const Crossing& at) { return !crossed_beyond(at); });
    found_.swap(sure_);
    std::sort(found_.begin(), found_.end(),
              [](const Crossing& x, const Crossing& y) { return x.t < y.t; });
    // Crossings at one place: the same one seen from two patches, or the two sides of a crease the
    // ray only touches.
    for (std::size_t i = 0; i < found_.size();) {
      int turns = 1;
      std::size_t j = i + 1;
      for (; j < found_.size() && found_[j].t - found_[j - 1].t <= TOUCH; ++j) {
        turns += found_[j].outward != found_[j - 1].outward ? 1 : 0;
      }
      if (turns % 2 == 1 && found_[i].t >= 0.0) {
        out.push_back(found_[i].t);
      }
      i = j;
    }
    return true;
  }

 private:
  struct Node {
    Box box;
    int patch = -1;  // of a leaf
    int left = 0, right = 0;
  };
  // A tip the surface does not quite close: how far from its vertex the hole reaches.
  struct Tip {
    gp_XYZ at;
    double open;
  };
  // How a place on the polynomials is written in the parameters of the face's surface.
  enum class Written { Same, Extruded, Revolved };

  TopoDS_Face face_;
  Handle(Geom_Surface) surface_;       // the face's
  Handle(Geom_Surface) exact_;         // what a crossing is settled on: `surface_` or its splines
  Written written_ = Written::Same;
  double u0_ = 0.0, u1_ = 0.0, v0_ = 0.0, v1_ = 0.0;  // where `exact_` ends
  double face_u0_ = 0.0, face_u1_ = 0.0, face_v0_ = 0.0, face_v1_ = 0.0;  // where the face does
  double off_ = TOUCH;  // how far the polynomials may be from the surface
  std::vector<std::array<double, 4>> poles_;
  std::vector<Patch> patches_;
  std::vector<Node> tree_;
  std::vector<Tip> tips_;
  double tight_ = TOUCH, loose_ = TOUCH, widest_edge_ = 0.0;
  std::unique_ptr<BRepTopAdaptor_FClass2d> tight_side_, loose_side_;

  // Kept from ray to ray so that they need not grow each time.
  std::vector<Crossing> found_, sure_;
  std::vector<int> open_;
  std::vector<Seen> nets_;
  std::vector<std::array<double, 4>> parts_;

  void read_surface() {
    surface_ = whole(BRep_Tool::Surface(face_));
    BRepTools::UVBounds(face_, face_u0_, face_u1_, face_v0_, face_v1_);
    if (auto splines = Handle(Geom_BSplineSurface)::DownCast(surface_)) {
      return take(covered(splines));
    }
    if (auto bezier = Handle(Geom_BezierSurface)::DownCast(surface_)) {
      return take(GeomConvert::SurfaceToBSplineSurface(bezier));
    }
    // The part of the surface the face covers, and a little more where there is more.
    BRepTools::UVBounds(face_, u0_, u1_, v0_, v1_);
    double su0, su1, sv0, sv1;
    surface_->Bounds(su0, su1, sv0, sv1);
    widen(u0_, u1_, su0, su1, surface_->IsUPeriodic());
    widen(v0_, v1_, sv0, sv1, surface_->IsVPeriodic());
    if (auto swept = Handle(Geom_SweptSurface)::DownCast(surface_)) {
      Handle(Geom_Curve) basis = swept->BasisCurve();
      while (auto t = Handle(Geom_TrimmedCurve)::DownCast(basis)) {
        basis = t->BasisCurve();
      }
      if (basis->IsKind(STANDARD_TYPE(Geom_BSplineCurve)) ||
          basis->IsKind(STANDARD_TYPE(Geom_BezierCurve)) ||
          basis->IsKind(STANDARD_TYPE(Geom_Line)) || basis->IsKind(STANDARD_TYPE(Geom_Conic))) {
        // These have an exact rational form, in parameters of its own.
        written_ = swept->IsKind(STANDARD_TYPE(Geom_SurfaceOfRevolution)) ? Written::Revolved
                                                                          : Written::Extruded;
        return take(GeomConvert::SurfaceToBSplineSurface(
            new Geom_RectangularTrimmedSurface(surface_, u0_, u1_, v0_, v1_)));
      }
    }
    approximate();
  }

  // A curve and a surface without the trims in them, at any depth. Their parameters stay. OCCT
  // leaves a trim inside an offset surface when it joins the two faces at a seam (and writes it to
  // STEP): the face then reaches past the trim, and the surface no longer says that it closes.
  static Handle(Geom_Curve) whole(Handle(Geom_Curve) curve) {
    while (auto trimmed = Handle(Geom_TrimmedCurve)::DownCast(curve)) {
      curve = trimmed->BasisCurve();
    }
    if (auto offset = Handle(Geom_OffsetCurve)::DownCast(curve)) {
      const Handle(Geom_Curve) basis = whole(offset->BasisCurve());
      if (basis != offset->BasisCurve()) {
        return new Geom_OffsetCurve(basis, offset->Offset(), offset->Direction(), Standard_True);
      }
    }
    return curve;
  }

  static Handle(Geom_Surface) whole(Handle(Geom_Surface) surface) {
    while (auto trimmed = Handle(Geom_RectangularTrimmedSurface)::DownCast(surface)) {
      surface = trimmed->BasisSurface();
    }
    if (auto offset = Handle(Geom_OffsetSurface)::DownCast(surface)) {
      const Handle(Geom_Surface) basis = whole(offset->BasisSurface());
      if (basis != offset->BasisSurface()) {
        return new Geom_OffsetSurface(basis, offset->Offset(), Standard_True);
      }
    } else if (auto turned = Handle(Geom_SurfaceOfRevolution)::DownCast(surface)) {
      const Handle(Geom_Curve) basis = whole(turned->BasisCurve());
      if (basis != turned->BasisCurve()) {
        return new Geom_SurfaceOfRevolution(basis, turned->Axis());
      }
    } else if (auto drawn = Handle(Geom_SurfaceOfLinearExtrusion)::DownCast(surface)) {
      const Handle(Geom_Curve) basis = whole(drawn->BasisCurve());
      if (basis != drawn->BasisCurve()) {
        return new Geom_SurfaceOfLinearExtrusion(basis, drawn->Direction());
      }
    }
    return surface;
  }

  // The spans of `splines` the face lies on: a small face cut from a large imported surface does not
  // pay for all of it, face after face. Cut at knots the surface has, so not a number changes.
  Handle(Geom_BSplineSurface) covered(const Handle(Geom_BSplineSurface)& splines) const {
    if (splines->IsUPeriodic() || splines->IsVPeriodic()) {
      return splines;
    }
    double su0, su1, sv0, sv1, u0, u1, v0, v1;
    splines->Bounds(su0, su1, sv0, sv1);
    BRepTools::UVBounds(face_, u0, u1, v0, v1);
    if (!(u0 < u1 && v0 < v1)) {
      return splines;
    }
    widen(u0, u1, su0, su1, false);
    widen(v0, v1, sv0, sv1, false);
    double from_u = su0, to_u = su1, from_v = sv0, to_v = sv1;
    for (int i = splines->FirstUKnotIndex(); i <= splines->LastUKnotIndex(); ++i) {
      const double k = splines->UKnot(i);
      from_u = k <= u0 ? k : from_u;
      to_u = k >= u1 ? std::min(to_u, k) : to_u;
    }
    for (int i = splines->FirstVKnotIndex(); i <= splines->LastVKnotIndex(); ++i) {
      const double k = splines->VKnot(i);
      from_v = k <= v0 ? k : from_v;
      to_v = k >= v1 ? std::min(to_v, k) : to_v;
    }
    if (!(from_u < to_u && from_v < to_v) ||
        (from_u == su0 && to_u == su1 && from_v == sv0 && to_v == sv1)) {
      return splines;
    }
    Handle(Geom_BSplineSurface) part = Handle(Geom_BSplineSurface)::DownCast(splines->Copy());
    part->Segment(from_u, to_u, from_v, to_v);
    return part;
  }

  static void widen(double& from, double& to, double least, double most, bool periodic) {
    const double more = 0.01 * (to - from);
    from -= more;
    to += more;
    if (periodic) {
      if (to - from >= most - least) {
        to = from + (most - least);  // (one turn, from where the face's own parameters begin)
      }
    } else {
      from = std::max(from, least);
      to = std::min(to, most);
    }
  }

  void take(const Handle(Geom_BSplineSurface)& from) {
    Handle(Geom_BSplineSurface) splines = Handle(Geom_BSplineSurface)::DownCast(from->Copy());
    splines->Bounds(u0_, u1_, v0_, v1_);
    if (splines->IsUPeriodic() || splines->IsVPeriodic() ||
        std::min(splines->UMultiplicity(1), splines->UMultiplicity(splines->NbUKnots())) <=
            splines->UDegree() ||
        std::min(splines->VMultiplicity(1), splines->VMultiplicity(splines->NbVKnots())) <=
            splines->VDegree()) {
      splines->Segment(u0_, u1_, v0_, v1_);  // (exact: only knots go in)
    }
    exact_ = splines;
    add_patches(splines);
  }

  // The surface as polynomials within `MOST_OFF` of it, each over a part where it is smooth.
  void approximate() {
    exact_ = surface_;
    const GeomAdaptor_Surface smooth(surface_, u0_, u1_, v0_, v1_);
    TColStd_Array1OfReal us(1, smooth.NbUIntervals(GeomAbs_CN) + 1);
    TColStd_Array1OfReal vs(1, smooth.NbVIntervals(GeomAbs_CN) + 1);
    smooth.UIntervals(us, GeomAbs_CN);
    smooth.VIntervals(vs, GeomAbs_CN);
    for (int i = 1; i < us.Length(); ++i) {
      for (int j = 1; j < vs.Length(); ++j) {
        approximate(us(i), us(i + 1), vs(j), vs(j + 1), 0);
      }
    }
  }

  // How far OCCT moves the range `from` to `to` when it trims a surface that closes on itself
  // after `least` to `most`: into the first turn, a start within 1e-9 of the seam onto it.
  static double turns(double from, double to, double least, double most, bool periodic) {
    if (!periodic) {
      return 0.0;
    }
    double a = from, b = to;
    ElCLib::AdjustPeriodic(least, most, std::min(0.5 * (to - from), Precision::PConfusion()), a, b);
    return a - from;
  }

  void approximate(double u0, double u1, double v0, double v1, int halvings) {
    // A face may lie across the seam of a surface that closes on itself. OCCT trims such a surface
    // within its first turn only: it moves the range there without a word, or (an offset surface)
    // refuses it. So the range is moved here, and the patches are moved back to the face's.
    double su0, su1, sv0, sv1;
    surface_->Bounds(su0, su1, sv0, sv1);
    const double pu = turns(u0, u1, su0, su1, surface_->IsUPeriodic());
    const double pv = turns(v0, v1, sv0, sv1, surface_->IsVPeriodic());
    // (Not asked to keep the slopes too: at a tip there are none along the side drawn together.)
    const GeomConvert_ApproxSurface fit(
        new Geom_RectangularTrimmedSurface(surface_, u0 + pu, u1 + pu, v0 + pv, v1 + pv),
        0.1 * MOST_OFF, GeomAbs_C0, GeomAbs_C0, 9, 9, 16, 1);
    if (fit.HasResult() && fit.MaxError() <= MOST_OFF) {
      off_ = std::max(off_, fit.MaxError());
      double fu0, fu1, fv0, fv1;
      fit.Surface()->Bounds(fu0, fu1, fv0, fv1);
      return add_patches(fit.Surface(), u0 - fu0, v0 - fv0);
    }
    if (halvings == 4) {
      refuse("a face lies on a surface that no spline follows to 1e-6 mm");
    }
    const double u = 0.5 * (u0 + u1), v = 0.5 * (v0 + v1);
    approximate(u0, u, v0, v, halvings + 1);
    approximate(u0, u, v, v1, halvings + 1);
    approximate(u, u1, v0, v, halvings + 1);
    approximate(u, u1, v, v1, halvings + 1);
  }

  // `splines` as patches, whose parameters are the face's after moving by `du` and `dv`.
  void add_patches(const Handle(Geom_BSplineSurface)& splines, double du = 0.0, double dv = 0.0) {
    GeomConvert_BSplineSurfaceToBezierSurface spans(splines);
    TColStd_Array1OfReal us(1, spans.NbUPatches() + 1), vs(1, spans.NbVPatches() + 1);
    spans.UKnots(us);
    spans.VKnots(vs);
    for (int i = 1; i <= spans.NbUPatches(); ++i) {
      for (int j = 1; j <= spans.NbVPatches(); ++j) {
        const Handle(Geom_BezierSurface) span = spans.Patch(i, j);
        Patch patch{us(i) + du,
                    us(i + 1) + du,
                    vs(j) + dv,
                    vs(j + 1) + dv,
                    span->NbUPoles(),
                    span->NbVPoles(),
                    poles_.size(),
                    std::numeric_limits<double>::infinity(),
                    0.0,
                    Box()};
        for (int k = 1; k <= patch.nu; ++k) {
          for (int l = 1; l <= patch.nv; ++l) {
            const gp_XYZ p = span->Pole(k, l).XYZ();
            const double w = span->Weight(k, l);
            if (!(w > 0.0)) {
              refuse("a face lies on a spline surface with a weight that is not positive");
            }
            poles_.push_back({p.X() * w, p.Y() * w, p.Z() * w, w});
            patch.least_w = std::min(patch.least_w, w);
            patch.most_w = std::max(patch.most_w, w);
            patch.box.add(p);
          }
        }
        patches_.push_back(patch);
      }
    }
  }

  // The patches in a tree of boxes.
  void grow_tree() {
    if (patches_.empty()) {
      refuse("a face lies on a surface without extent");
    }
    std::vector<int> order(patches_.size());
    for (std::size_t i = 0; i < order.size(); ++i) {
      order[i] = static_cast<int>(i);
    }
    tree_.reserve(2 * order.size());
    grow(order, 0, order.size());
  }

  int grow(std::vector<int>& order, std::size_t from, std::size_t to) {
    const int at = static_cast<int>(tree_.size());
    tree_.emplace_back();
    Box all;
    for (std::size_t i = from; i < to; ++i) {
      all.add(patches_[order[i]].box);
    }
    tree_[at].box = all;
    if (to - from == 1) {
      tree_[at].patch = order[from];
      return at;
    }
    int axis = 0;
    for (int k = 1; k < 3; ++k) {
      axis = all.hi[k] - all.lo[k] > all.hi[axis] - all.lo[axis] ? k : axis;
    }
    const auto middle = [&](int i) { return patches_[i].box.lo[axis] + patches_[i].box.hi[axis]; };
    const std::size_t half = from + (to - from) / 2;
    std::sort(order.begin() + from, order.begin() + to, [&](int x, int y) {
      return middle(x) != middle(y) ? middle(x) < middle(y) : x < y;
    });
    const int left = grow(order, from, half);
    const int right = grow(order, half, to);
    tree_[at].left = left;
    tree_[at].right = right;
    return at;
  }

  // Finds where `ray` crosses one patch; false when it cannot be told.
  bool cross_patch(const Patch& patch, const Sight& ray) {
    const int n = patch.nu * patch.nv;
    nets_.resize(n);
    parts_.assign(1, {patch.u0, patch.u1, patch.v0, patch.v1});
    const double oa = ray.o * ray.a, ob = ray.o * ray.b, ot = ray.o * ray.d;
    for (int k = 0; k < n; ++k) {
      const std::array<double, 4>& p = poles_[patch.poles + k];
      const gp_XYZ at(p[0], p[1], p[2]);
      nets_[k] = {at * ray.a - oa * p[3], at * ray.b - ob * p[3], at * ray.d - ot * p[3]};
    }
    for (int looked = 0; !parts_.empty(); ++looked) {
      if (looked == MOST_PIECES) {
        return false;
      }
      const std::array<double, 4> part = parts_.back();
      Seen* net = nets_.data() + (parts_.size() - 1) * n;
      double x = 0.5, y = 0.5;
      const Verdict verdict = judge(patch, net, x, y);
      if (verdict == Verdict::Unsure) {
        return false;
      }
      if (verdict == Verdict::Solved &&
          !settle(ray, part[0] + x * (part[1] - part[0]), part[2] + y * (part[3] - part[2]))) {
        return false;
      }
      if (verdict != Verdict::HalveU && verdict != Verdict::HalveV) {
        parts_.pop_back();
        nets_.resize(parts_.size() * n);
        continue;
      }
      const int along = verdict == Verdict::HalveU ? 0 : 2;
      const double middle = 0.5 * (part[along] + part[along + 1]);
      if (!(part[along] < middle && middle < part[along + 1])) {
        return false;
      }
      parts_.back()[along] = middle;
      parts_.push_back(part);
      parts_.back()[along + 1] = middle;
      nets_.resize(parts_.size() * n);
      Seen* far = nets_.data() + (parts_.size() - 2) * n;
      halve(patch, along == 0, far, far + n);
    }
    return true;
  }

  enum class Verdict { Clear, Solved, HalveU, HalveV, Unsure };

  // What the poles `net` of a piece say. `Solved`: its one crossing is at (x, y) in [0, 1]^2.
  Verdict judge(const Patch& patch, const Seen* net, double& x, double& y) const {
    const int nu = patch.nu, nv = patch.nv, n = nu * nv;
    const double near = off_ * patch.most_w;
    Range a, b, t;
    for (int k = 0; k < n; ++k) {
      a.add(net[k].a);
      b.add(net[k].b);
      t.add(net[k].t);
    }
    if (a.clear_of(near) || b.clear_of(near) || t.hi < -near) {
      return Verdict::Clear;
    }
    // The derivative along u, and along v: the middle of what it can be, and how far off that.
    Range ua, ub, va, vb;
    for (int k = 0; k < n - nv; ++k) {
      ua.add(net[k + nv].a - net[k].a);
      ub.add(net[k + nv].b - net[k].b);
    }
    for (int k = 0; k < n; ++k) {
      if ((k + 1) % nv != 0) {
        va.add(net[k + 1].a - net[k].a);
        vb.add(net[k + 1].b - net[k].b);
      }
    }
    const double p = nu - 1, q = nv - 1;
    const double ga = p * ua.middle(), gb = p * ub.middle(), ha = q * va.middle(),
                 hb = q * vb.middle();
    // The same poles seen square to the piece's own two directions: tighter on a slanted piece.
    Range along_u, along_v;
    for (int k = 0; k < n; ++k) {
      along_u.add(net[k].a * gb - net[k].b * ga);
      along_v.add(net[k].a * hb - net[k].b * ha);
    }
    if (along_u.clear_of(near * std::hypot(ga, gb)) || along_v.clear_of(near * std::hypot(ha, hb))) {
      return Verdict::Clear;
    }
    const double det = ga * hb - gb * ha;
    if (std::abs(det) > 1e-9 * std::hypot(ga, gb) * std::hypot(ha, hb)) {
      // With the middle derivative undone, the derivative stays this close to one that keeps
      // every place where it is; under 1 no two places coincide.
      const double w00 = std::abs(hb / det), w01 = std::abs(ha / det), w10 = std::abs(gb / det),
                   w11 = std::abs(ga / det);
      const double ra = p * ua.reach() + q * va.reach(), rb = p * ub.reach() + q * vb.reach();
      if (std::max(w00 * ra + w01 * rb, w10 * ra + w11 * rb) <= 0.3 &&
          solve(patch, net, near, x, y)) {
        return x < 0.0 ? Verdict::Clear : Verdict::Solved;
      }
    }
    if (std::max(a.most(), b.most()) <= off_ * patch.least_w) {
      return Verdict::Unsure;  // all of it on the ray
    }
    // Halved along the direction it bends in: a wall that is straight one way stays whole that way.
    // Where it is twisted more than bent, along its longer side.
    double bend_u = 0.0, bend_v = 0.0, twist = 0.0;
    const auto turns = [&](double& most, const Seen& from, const Seen& to, const Seen& before,
                           const Seen& after) {
      most = std::max({most, std::abs(to.a - from.a - (after.a - before.a)),
                       std::abs(to.b - from.b - (after.b - before.b))});
    };
    for (int k = 0; k < n; ++k) {
      const bool more_v = (k + 1) % nv != 0;
      if (k + 2 * nv < n) {
        turns(bend_u, net[k], net[k + nv], net[k + nv], net[k + 2 * nv]);
      }
      if (more_v && (k + 2) % nv != 0) {
        turns(bend_v, net[k], net[k + 1], net[k + 1], net[k + 2]);
      }
      if (more_v && k + nv < n) {
        turns(twist, net[k], net[k + 1], net[k + nv], net[k + nv + 1]);
      }
    }
    bend_u *= p * (p - 1.0);
    bend_v *= q * (q - 1.0);
    if (std::max(bend_u, bend_v) <= p * q * twist) {
      bend_u = std::hypot(ga, gb);
      bend_v = std::hypot(ha, hb);
    }
    return bend_u >= bend_v ? Verdict::HalveU : Verdict::HalveV;
  }

  // Newton's steps to the one place of a piece the ray can cross, kept on the piece. Each shrinks
  // the distance to it, from anywhere: with the derivative within r = 0.3 of the middle one, to
  // 2 r / (1 - r) = 0.86 of it at most. `x` < 0: the piece ends before the ray. False: they did
  // not come to rest.
  static bool solve(const Patch& patch, const Seen* net, double near, double& x, double& y) {
    x = y = 0.5;
    for (int step = 0; step < 50; ++step) {
      const Local here = local(patch, net, x, y);
      const double det = here.du.a * here.dv.b - here.du.b * here.dv.a;
      const double nx =
          std::clamp(x - (here.at.a * here.dv.b - here.at.b * here.dv.a) / det, 0.0, 1.0);
      const double ny =
          std::clamp(y - (here.du.a * here.at.b - here.du.b * here.at.a) / det, 0.0, 1.0);
      const double off = std::hypot(here.at.a, here.at.b);
      if (off <= 1e-3 * ON_RAY * patch.least_w) {
        return true;
      }
      const bool rests = std::max(std::abs(nx - x), std::abs(ny - y)) <= 1e-12;
      // On the border: a crossing `near` beside it may still belong here (`settle` tells).
      if (rests &&
          off <= 2.0 * near * slant(here.du.a, here.du.b, here.dv.a, here.dv.b, det)) {
        return true;
      }
      if (rests) {
        x = -1.0;
        return true;
      }
      x = nx;
      y = ny;
    }
    return false;
  }

  static Local local(const Patch& patch, const Seen* net, double x, double y) {
    double bu[MOST_POLES], su[MOST_POLES], bv[MOST_POLES], sv[MOST_POLES];
    bernstein(patch.nu - 1, x, bu);
    bernstein_slopes(patch.nu - 1, x, su);
    bernstein(patch.nv - 1, y, bv);
    bernstein_slopes(patch.nv - 1, y, sv);
    Local out{{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}};
    for (int i = 0; i < patch.nu; ++i) {
      double a = 0.0, b = 0.0, da = 0.0, db = 0.0;
      for (int j = 0; j < patch.nv; ++j) {
        const Seen& pole = net[i * patch.nv + j];
        a += bv[j] * pole.a;
        b += bv[j] * pole.b;
        da += sv[j] * pole.a;
        db += sv[j] * pole.b;
      }
      out.at.a += bu[i] * a;
      out.at.b += bu[i] * b;
      out.du.a += su[i] * a;
      out.du.b += su[i] * b;
      out.dv.a += bu[i] * da;
      out.dv.b += bu[i] * db;
    }
    return out;
  }

  // The poles of the two halves of a piece: `whole` becomes the far one.
  static void halve(const Patch& patch, bool along_u, Seen* whole, Seen* near) {
    const int rows = along_u ? patch.nv : patch.nu, length = along_u ? patch.nu : patch.nv;
    const int step = along_u ? patch.nv : 1, next = along_u ? 1 : patch.nv;
    for (int r = 0; r < rows; ++r) {
      Seen* row = whole + r * next;
      Seen* to = near + r * next;
      for (int level = 0; level < length; ++level) {
        to[level * step] = row[0];
        for (int k = 0; k + level + 1 < length; ++k) {
          Seen& pole = row[k * step];
          const Seen& after = row[(k + 1) * step];
          pole = {0.5 * (pole.a + after.a), 0.5 * (pole.b + after.b), 0.5 * (pole.t + after.t)};
        }
      }
    }
  }

  // Settles the crossing near (u, v) on the surface itself and keeps it when it is on the face;
  // false when it cannot be told.
  bool settle(const Sight& ray, double u, double v) {
    gp_Pnt p;
    gp_Vec du, dv;
    double off = 0.0, det = 0.0, reach = TOUCH;
    for (int step = 0; step < 30; ++step) {
      exact_->D1(u, v, p, du, dv);
      const gp_XYZ to = p.XYZ() - ray.o;
      const double a = to * ray.a, b = to * ray.b;
      const double ua = du.XYZ() * ray.a, ub = du.XYZ() * ray.b, va = dv.XYZ() * ray.a,
                   vb = dv.XYZ() * ray.b;
      off = std::hypot(a, b);
      det = ua * vb - ub * va;
      if (off <= 1e-3 * ON_RAY || det == 0.0) {
        break;
      }
      reach = TOUCH * slant(ua, ub, va, vb, det);
      const double nu = std::clamp(u - (a * vb - b * va) / det, u0_, u1_);
      const double nv = std::clamp(v - (ua * b - ub * a) / det, v0_, v1_);
      if (nu == u && nv == v) {
        break;
      }
      u = nu;
      v = nv;
    }
    const bool border = u == u0_ || u == u1_ || v == v0_ || v == v1_;
    if (det == 0.0 || (off > ON_RAY && !border)) {
      return false;
    }
    if (off <= reach && on_face(p, u, v)) {
      // (The flatter the ray meets the surface, the farther.)
      const double flat = du.Crossed(dv).Magnitude() / std::abs(det);
      const double beside = off > ON_RAY ? TOUCH + 2.0 * off * flat : 0.0;
      found_.push_back({(p.XYZ() - ray.o) * ray.d, det > 0.0, beside});
    }
    return true;
  }

  // How far beside its edges the face still reaches, as `IntCurvesFace_Intersector` takes it.
  void read_tolerances() {
    double tightest = BRep_Tool::Tolerance(face_);
    widest_edge_ = tightest;
    for (TopExp_Explorer edge(face_, TopAbs_EDGE); edge.More(); edge.Next()) {
      const double one = BRep_Tool::Tolerance(TopoDS::Edge(edge.Current()));
      tightest = std::min(tightest, one);
      widest_edge_ = std::max(widest_edge_, one);
    }
    const BRepAdaptor_Surface surface(face_);
    const auto in_parameters = [&](double off) {
      return std::max({surface.UResolution(off), surface.VResolution(off), TOUCH});
    };
    tight_ = in_parameters(tightest);
    loose_ = in_parameters(widest_edge_);
  }

  // The tips of the face that are open. A degenerated edge stands for a side of the surface drawn
  // together in its vertex: all poles of that side lie close to it.
  void read_tips() {
    for (TopExp_Explorer edge(face_, TopAbs_EDGE); edge.More(); edge.Next()) {
      if (!BRep_Tool::Degenerated(TopoDS::Edge(edge.Current()))) {
        continue;
      }
      const TopoDS_Vertex vertex = TopExp::FirstVertex(TopoDS::Edge(edge.Current()));
      const double close = std::max(BRep_Tool::Tolerance(vertex), DRAWN_TOGETHER);
      Tip tip{BRep_Tool::Pnt(vertex).XYZ(), 0.0};
      for (const Patch& patch : patches_) {
        for (int side = 0; side < 4; ++side) {
          const double far = farthest(patch, side, tip.at);
          tip.open = far <= close ? std::max(tip.open, far) : tip.open;
        }
      }
      if (tip.open > off_) {
        tips_.push_back(tip);
      }
    }
  }

  // How far from `at` the poles along one side of a patch reach (0: u0, 1: u1, 2: v0, 3: v1).
  double farthest(const Patch& patch, int side, const gp_XYZ& at) const {
    const int step = side < 2 ? 1 : patch.nv, count = side < 2 ? patch.nv : patch.nu;
    const int from = side == 1 ? (patch.nu - 1) * patch.nv : side == 3 ? patch.nv - 1 : 0;
    double far = 0.0;
    for (int k = 0; k < count; ++k) {
      const std::array<double, 4>& p = poles_[patch.poles + from + k * step];
      far = std::max(far, (gp_XYZ(p[0], p[1], p[2]) / p[3] - at).Modulus());
    }
    return far;
  }

  // Where `at` lies on the face. On a surface that closes on itself a point has a parameter in every
  // turn. The face is drawn in one of them, or across two, and need not say itself that its surface
  // closes (one with a trim in it does not), so every turn within the face's bounds is asked.
  TopAbs_State side_of(BRepTopAdaptor_FClass2d& face, const gp_Pnt2d& at) const {
    double su0, su1, sv0, sv1;
    surface_->Bounds(su0, su1, sv0, sv1);
    const auto places = [](double from, double to, double least, double most, bool periodic,
                           double here) {
      std::vector<double> out{here};
      if (periodic) {
        const double turn = most - least, more = 0.01 * (to - from);
        out.clear();
        for (double k = std::ceil((from - more - here) / turn); here + k * turn <= to + more; ++k) {
          out.push_back(here + k * turn);
        }
      }
      return out;
    };
    TopAbs_State best = TopAbs_OUT;
    for (const double u :
         places(face_u0_, face_u1_, su0, su1, surface_->IsUPeriodic(), at.X())) {
      for (const double v :
           places(face_v0_, face_v1_, sv0, sv1, surface_->IsVPeriodic(), at.Y())) {
        const TopAbs_State side = face.Perform(gp_Pnt2d(u, v), Standard_False);
        if (side == TopAbs_IN) {
          return side;
        }
        best = side == TopAbs_ON ? side : best;
      }
    }
    return best;
  }

  // Whether the point `p` at (u, v) of `exact_` lies on the face, its edges included.
 public:
  bool on_face(const gp_Pnt& p, double u, double v) {
    const gp_Pnt2d at = in_face_parameters(p, u, v);
    if (!tight_side_) {
      tight_side_ = std::make_unique<BRepTopAdaptor_FClass2d>(face_, tight_);
    }
    TopAbs_State side = side_of(*tight_side_, at);
    if (side != TopAbs_OUT || loose_ <= tight_) {
      return side == TopAbs_IN || side == TopAbs_ON;
    }
    if (!loose_side_) {
      loose_side_ = std::make_unique<BRepTopAdaptor_FClass2d>(face_, loose_);
    }
    side = side_of(*loose_side_, at);
    if (side != TopAbs_ON) {
      return side == TopAbs_IN;
    }
    for (TopExp_Explorer edge(face_, TopAbs_EDGE); edge.More(); edge.Next()) {
      double from, to;
      const Handle(Geom_Curve) curve = BRep_Tool::Curve(TopoDS::Edge(edge.Current()), from, to);
      if (curve.IsNull()) {
        continue;
      }
      const GeomAPI_ProjectPointOnCurve foot(p, curve, from, to);
      if (foot.NbPoints() > 0 && foot.LowerDistance() <= widest_edge_) {
        return true;
      }
    }
    return false;
  }

 private:
  gp_Pnt2d in_face_parameters(const gp_Pnt& p, double u, double v) const {
    if (written_ == Written::Extruded) {
      const auto swept = Handle(Geom_SurfaceOfLinearExtrusion)::DownCast(surface_);
      const gp_Pnt from = exact_->Value(u, v0_).Translated(gp_Vec(swept->Direction()) * -v0_);
      return gp_Pnt2d(parameter_on(swept->BasisCurve(), from, u), v);
    }
    if (written_ == Written::Revolved) {
      const auto turned = Handle(Geom_SurfaceOfRevolution)::DownCast(surface_);
      const gp_Ax1 axis = turned->Axis();
      const gp_Pnt from = exact_->Value(u0_, v).Rotated(axis, -u0_);
      const double along = parameter_on(turned->BasisCurve(), from, v);
      const gp_Vec z(axis.Direction());
      const gp_Vec r0 = z.Crossed(gp_Vec(axis.Location(), from)), r1 =
          z.Crossed(gp_Vec(axis.Location(), p));
      const double angle = std::atan2(z.Dot(r0.Crossed(r1)), r0.Dot(r1));
      return gp_Pnt2d(angle, along);
    }
    return gp_Pnt2d(u, v);
  }

  // The parameter at which `curve` passes `p`: `guess` where the splines kept it.
  static double parameter_on(const Handle(Geom_Curve)& curve, const gp_Pnt& p, double guess) {
    if (curve->Value(guess).Distance(p) <= ON_RAY) {
      return guess;
    }
    if (const auto ellipse = Handle(Geom_Ellipse)::DownCast(curve)) {
      return ElCLib::Parameter(ellipse->Elips(), p);
    }
    if (const auto circle = Handle(Geom_Circle)::DownCast(curve)) {
      return ElCLib::Parameter(circle->Circ(), p);
    }
    const GeomAPI_ProjectPointOnCurve foot(p, curve);
    if (foot.NbPoints() == 0 || foot.LowerDistance() > TOUCH) {
      refuse("a crossing does not lie on the curve its face was swept from");
    }
    return foot.LowerDistanceParameter();
  }
};

}  // namespace

struct RayCaster::Faces {
  TopoDS_Shape shape;
  std::vector<Handle(IntCurvesFace_Intersector)> closed_form;
  std::vector<std::unique_ptr<SplineFace>> splines;
  double shift = 0.0;

  // False when some face cannot tell (`aside`: see `SplineFace::cross`).
  bool cross(const gp_Lin& ray, std::vector<double>& out, double& aside) {
    const Sight sight(ray);
    for (const auto& face : splines) {
      if (!face->cross(sight, out, aside)) {
        return false;
      }
    }
    for (const auto& face : closed_form) {
      face->Perform(ray, 0.0, 1e100);
      if (!face->IsDone()) {
        refuse("the intersection failed");
      }
      for (int k = 1; k <= face->NbPnt(); ++k) {
        out.push_back(face->WParameter(k));
      }
    }
    return true;
  }
};

namespace {

bool closed_form(const TopoDS_Face& face) {
  return BRepAdaptor_Surface(face, Standard_False).GetType() <= GeomAbs_Torus;
}

}  // namespace

bool has_free_form_face(const TopoDS_Shape& s) {
  for (TopExp_Explorer ex(s, TopAbs_FACE); ex.More(); ex.Next()) {
    if (!closed_form(TopoDS::Face(ex.Current()))) {
      return true;
    }
  }
  return false;
}

RayCaster::RayCaster(const TopoDS_Shape& s) : faces_(std::make_unique<Faces>()) {
  faces_->shape = s;
  for (TopExp_Explorer ex(s, TopAbs_FACE); ex.More(); ex.Next()) {
    const TopoDS_Face face = TopoDS::Face(ex.Current());
    if (closed_form(face)) {
      faces_->closed_form.push_back(new IntCurvesFace_Intersector(face, TOUCH));
    } else {
      faces_->splines.push_back(std::make_unique<SplineFace>(face));
      faces_->shift = std::max(faces_->shift, faces_->splines.back()->shift());
    }
  }
}

RayCaster::~RayCaster() = default;

bool RayCaster::casts_at(const TopoDS_Shape& s) const { return faces_->shape.IsSame(s); }

std::vector<double> RayCaster::crossings(const gp_Lin& ray) {
  std::vector<double> out;
  const Sight sight(ray);
  double shift = faces_->shift;
  for (int k = 0; k <= MOST_SHIFTS; ++k) {
    // (Turned by the golden angle each time, so that no two shifts are in line.)
    const double far = k * shift, angle = 1.0 + 2.399963229728653 * k;
    const gp_XYZ aside = sight.a * (far * std::cos(angle)) + sight.b * (far * std::sin(angle));
    out.clear();
    if (faces_->cross(k == 0 ? ray : gp_Lin(ray.Location().XYZ() + aside, ray.Direction()), out,
                      shift)) {
      std::sort(out.begin(), out.end());
      return out;
    }
  }
  refuse("a ray runs along a face, and its crossings cannot be told");
}

TopAbs_State RayCaster::side(const gp_Pnt& p, double tol, TopAbs_State guess) {
  int lead = guess == TopAbs_IN ? 1 : guess == TopAbs_OUT ? -1 : 0;
  for (int k = 0; k < MOST_LOOKS; ++k) {
    // (Spread over the sphere by the golden angle, none of them along an axis or a diagonal.)
    const double z = 1.0 - (2.0 * ((5 * k) % MOST_LOOKS) + 1.0) / MOST_LOOKS;
    const double r = std::sqrt(1.0 - z * z), angle = 0.7390851332151607 + 2.399963229728653 * k;
    std::vector<double> met =
        crossings(gp_Lin(p, gp_Dir(r * std::cos(angle), r * std::sin(angle), z)));
    if (!met.empty() && met.front() <= tol) {
      return TopAbs_ON;
    }
    met.erase(std::unique(met.begin(), met.end(),
                          [](double before, double t) { return t - before <= TOUCH; }),
              met.end());
    lead += met.size() % 2 == 1 ? 1 : -1;
    if (std::abs(lead) >= CLEAR_LEAD) {
      return lead > 0 ? TopAbs_IN : TopAbs_OUT;
    }
  }
  refuse("whether a point lies inside cannot be told: what is seen from it does not agree");
}

struct FreeFormFace::Read {
  SplineFace face;
};

FreeFormFace::FreeFormFace(const TopoDS_Face& face) : read_(new Read{SplineFace(face)}) {}

FreeFormFace::~FreeFormFace() = default;

std::vector<BezierPatch> FreeFormFace::patches() const { return read_->face.patches(); }

bool FreeFormFace::drawn() const { return read_->face.drawn(); }

std::array<double, 2> FreeFormFace::turns() const { return read_->face.turns(); }

bool FreeFormFace::own_parameters() const { return read_->face.own_parameters(); }

std::array<double, 2> FreeFormFace::parameters(double u, double v) const {
  return read_->face.parameters(u, v);
}

bool FreeFormFace::holds(const gp_Pnt& p, double u, double v) {
  return read_->face.on_face(p, u, v);
}

}  // namespace datum_occt
