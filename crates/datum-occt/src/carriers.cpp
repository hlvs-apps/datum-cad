// How far apart the whole surfaces are that two faces or edges lie on.
//
// A shaft in its bore, a ball in its socket and a ring in its groove have the same gap everywhere. A
// search that cuts faces into pieces until a pair of them is apart by more than what was found finds
// no pair to leave out there: a disc of 300 mm with 0.02 mm of play takes millions of looks
// (crossings.cpp). But such surfaces run beside each other, and their distance is a formula.
//
// Two that are turned about one axis are nearest within a half plane through it, where each is a line,
// a circle or a point. Two that run along one direction are nearest square to it. The faces are parts
// of these surfaces, so they are no nearer. An axis that is off by rounding is allowed for.

#include "src/carriers.h"

#include <algorithm>
#include <cmath>

#include <BRepAdaptor_Surface.hxx>
#include <BRep_Tool.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <Geom_Curve.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Circ.hxx>
#include <gp_Cone.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Lin.hxx>
#include <gp_Pln.hxx>
#include <gp_Sphere.hxx>
#include <gp_Torus.hxx>
#include <gp_XY.hxx>

namespace datum_occt {
namespace {

// Axes that are further apart than this (mm), over the length of the parts, are two.
constexpr double ONE_AXIS = 1e-6;

// The farthest corner of `box` from `p`.
double reach(const std::array<double, 6>& box, const gp_Pnt& p) {
  double sum = 0.0;
  for (int c = 0; c < 3; ++c) {
    const double x = p.Coord(c + 1);
    sum += std::pow(std::max(std::fabs(box[c] - x), std::fabs(box[c + 3] - x)), 2);
  }
  return std::sqrt(sum);
}

double beside(const gp_Pnt& p, const gp_Pnt& on, const gp_Dir& axis) {
  return (p.XYZ() - on.XYZ()).Crossed(axis.XYZ()).Modulus();
}

double turned(const gp_Dir& a, const gp_Dir& b) { return a.XYZ().Crossed(b.XYZ()).Modulus(); }

// Two circles in one plane, their middles this far from each other.
double circles(double middles, double r, double s) {
  return std::max({0.0, middles - r - s, std::fabs(r - s) - middles});
}

}  // namespace

struct Carrier::Trace {
  gp_XY at;            // a place on the line; the middle of the circle; the point
  gp_XY way{0.0, 0.0};  // of a line, of length 1
  double radius = -1.0;  // of a circle; a point has 0

  double to(const Trace& o) const {
    const gp_XY between = o.at - at;
    if (radius >= 0.0 && o.radius >= 0.0) {
      return circles(between.Modulus(), radius, o.radius);
    }
    if (radius < 0.0 && o.radius < 0.0) {
      // (Two lines that lean to each other meet somewhere.)
      return std::fabs(way.Crossed(o.way)) > 1e-12 ? 0.0 : std::fabs(way.Crossed(between));
    }
    const double off = std::fabs((radius < 0.0 ? way : o.way).Crossed(between));
    return std::max(0.0, off - std::max(radius, o.radius));
  }
};

Carrier::Carrier(const TopoDS_Shape& part) {
  if (part.ShapeType() == TopAbs_EDGE) {
    double from = 0.0, to = 0.0;
    const Handle(Geom_Curve) curve = BRep_Tool::Curve(TopoDS::Edge(part), from, to);
    if (curve.IsNull()) {
      return;
    }
    const GeomAdaptor_Curve line(curve);
    if (line.GetType() == GeomAbs_Line) {
      kind_ = Kind::Line;
      at_ = line.Line().Location();
      dir_ = line.Line().Direction();
    } else if (line.GetType() == GeomAbs_Circle) {
      kind_ = Kind::Circle;
      at_ = line.Circle().Location();
      dir_ = line.Circle().Axis().Direction();
      radius_ = line.Circle().Radius();
    }
    return;
  }
  const BRepAdaptor_Surface face(TopoDS::Face(part), Standard_True);
  switch (face.GetType()) {
    case GeomAbs_Plane:
      kind_ = Kind::Plane;
      at_ = face.Plane().Location();
      dir_ = face.Plane().Axis().Direction();
      break;
    case GeomAbs_Cylinder:
      kind_ = Kind::Cylinder;
      at_ = face.Cylinder().Location();
      dir_ = face.Cylinder().Axis().Direction();
      radius_ = face.Cylinder().Radius();
      break;
    case GeomAbs_Cone: {
      const gp_Cone cone = face.Cone();
      const double lean = cone.SemiAngle();
      const double ends[] = {cone.RefRadius() + face.FirstVParameter() * std::sin(lean),
                             cone.RefRadius() + face.LastVParameter() * std::sin(lean)};
      // (One that reaches over its tip is two.)
      if (!(std::min(ends[0], ends[1]) >= -1e-9)) {
        return;
      }
      kind_ = Kind::Cone;
      at_ = cone.Apex();
      dir_ = lean < 0.0 ? cone.Axis().Direction().Reversed() : cone.Axis().Direction();
      lean_ = std::fabs(lean);
      break;
    }
    case GeomAbs_Sphere:
      kind_ = Kind::Sphere;
      at_ = face.Sphere().Location();
      radius_ = face.Sphere().Radius();
      break;
    case GeomAbs_Torus:
      // (One whose tube reaches over the axis is two circles in a half plane.)
      if (face.Torus().MinorRadius() < face.Torus().MajorRadius()) {
        kind_ = Kind::Torus;
        at_ = face.Torus().Location();
        dir_ = face.Torus().Axis().Direction();
        radius_ = face.Torus().MinorRadius();
        ring_ = face.Torus().MajorRadius();
      }
      break;
    default:
      break;
  }
}

bool Carrier::has_axis() const {
  return kind_ == Kind::Cylinder || kind_ == Kind::Cone || kind_ == Kind::Torus ||
         kind_ == Kind::Circle;
}

// In the half plane: how far from the axis, and how high along it.
Carrier::Trace Carrier::about(const gp_Pnt& on, const gp_Dir& axis) const {
  const double high = (at_.XYZ() - on.XYZ()).Dot(axis.XYZ());
  switch (kind_) {
    case Kind::Plane:
      return {{0.0, high}, {1.0, 0.0}};
    case Kind::Cylinder:
      return {{radius_, high}, {0.0, 1.0}};
    case Kind::Cone:
      return {{0.0, high},
              {std::sin(lean_), dir_.XYZ().Dot(axis.XYZ()) < 0.0 ? -std::cos(lean_) : std::cos(lean_)}};
    case Kind::Sphere:
      return {{0.0, high}, {0.0, 0.0}, radius_};
    case Kind::Torus:
      return {{ring_, high}, {0.0, 0.0}, radius_};
    default:
      return {{radius_, high}, {0.0, 0.0}, 0.0};  // a circle about the axis
  }
}

double Carrier::about_one_axis(const Carrier& a, double reach_a, const Carrier& b, double reach_b) {
  const auto turns = [](const Carrier& c) {
    return c.has_axis() || c.kind_ == Kind::Sphere || c.kind_ == Kind::Plane;
  };
  if (!turns(a) || !turns(b)) {
    return 0.0;
  }
  // A ball turns about any line through its middle, a plane about any that is square to it.
  gp_Pnt on = a.at_;
  gp_Dir axis = a.dir_;
  if (!a.has_axis()) {
    if (b.has_axis()) {
      on = b.at_;
      axis = b.dir_;
    } else if (a.kind_ == Kind::Sphere) {
      const gp_XYZ between = b.at_.XYZ() - a.at_.XYZ();
      if (b.kind_ == Kind::Plane) {
        axis = b.dir_;
      } else if (between.Modulus() > 1e-9) {
        axis = gp_Dir(between);
      }
    } else if (b.kind_ == Kind::Sphere) {
      on = b.at_;
    }
  }
  double off = 0.0;
  for (const Carrier* c : {&a, &b}) {
    const double far = c == &a ? reach_a : reach_b;
    off += c->kind_ == Kind::Plane ? 0.0 : beside(c->at_, on, axis);
    off += c->kind_ == Kind::Sphere ? 0.0 : turned(c->dir_, axis) * far;
  }
  return off > ONE_AXIS ? 0.0 : std::max(0.0, a.about(on, axis).to(b.about(on, axis)) - off);
}

double Carrier::along_one_line(const Carrier& a, const Carrier& b, double reach_b) {
  const auto runs = [](const Carrier& c) {
    return c.kind_ == Kind::Cylinder || c.kind_ == Kind::Line;
  };
  if (!runs(a) || !runs(b)) {
    return 0.0;
  }
  const double off = turned(a.dir_, b.dir_) * reach_b;
  return off > ONE_AXIS ? 0.0
                        : std::max(0.0, circles(beside(b.at_, a.at_, a.dir_), a.radius_, b.radius_) - off);
}

double Carrier::apart(const Carrier& a, const std::array<double, 6>& box_a, const Carrier& b,
                      const std::array<double, 6>& box_b) {
  if (a.kind_ == Kind::Other || b.kind_ == Kind::Other) {
    return 0.0;
  }
  const double reach_a = reach(box_a, a.at_), reach_b = reach(box_b, b.at_);
  const double least = std::max(about_one_axis(a, reach_a, b, reach_b), along_one_line(a, b, reach_b));
  return std::isfinite(least) ? least : 0.0;
}

bool Carrier::in_one_plane(const Carrier& a, const Carrier& b) {
  const Carrier &circle = a.kind_ == Kind::Circle ? a : b, &plane = a.kind_ == Kind::Circle ? b : a;
  return circle.kind_ == Kind::Circle && plane.kind_ == Kind::Plane &&
         turned(circle.dir_, plane.dir_) * circle.radius_ <= 1e-7 &&
         std::fabs((circle.at_.XYZ() - plane.at_.XYZ()).Dot(plane.dir_.XYZ())) <= 1e-7;
}

}  // namespace datum_occt
