// How far apart the whole surfaces are that two faces or edges lie on (see carriers.cpp).
#pragma once

#include <array>

#include <TopoDS_Shape.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>

namespace datum_occt {

// The plane, cylinder, cone, sphere or torus a face lies on, or the straight line or circle of an edge.
class Carrier {
 public:
  // (`part` is a face or an edge. Of any other surface or curve nothing is known.)
  explicit Carrier(const TopoDS_Shape& part);

  // No place of `a` is nearer to one of `b` than this (mm), both parts within their boxes (xmin, ymin,
  // zmin, xmax, ymax, zmax). 0 where the two do not run beside each other: about one axis, or along one
  // direction.
  static double apart(const Carrier& a, const std::array<double, 6>& box_a, const Carrier& b,
                      const std::array<double, 6>& box_b);

  // Whether the one is a circle and the other a plane, and the circle lies in it.
  static bool in_one_plane(const Carrier& a, const Carrier& b);

 private:
  enum class Kind { Other, Plane, Cylinder, Cone, Sphere, Torus, Line, Circle };

  // What it is in a half plane through an axis, or across a direction: a point, a circle or a line.
  struct Trace;

  bool has_axis() const;
  static double about_one_axis(const Carrier& a, double reach_a, const Carrier& b, double reach_b);
  static double along_one_line(const Carrier& a, const Carrier& b, double reach_b);
  Trace about(const gp_Pnt& on, const gp_Dir& axis) const;

  Kind kind_ = Kind::Other;
  gp_Pnt at_;  // on the axis: the centre, or the tip of a cone; of a plane or a line a place on it
  gp_Dir dir_;
  double radius_ = 0.0;  // of a torus: that of its tube
  double ring_ = 0.0;    // of a torus: that of the ring in the middle of its tube
  double lean_ = 0.0;    // of a cone: the angle between the axis and its surface, which widens along `dir_`
};

}  // namespace datum_occt
