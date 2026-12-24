// Which triangles of a closed surface may have something else at them than the body on the one side and
// nothing on the other (see doubts.cpp).
#pragma once

#include <array>
#include <functional>
#include <optional>
#include <vector>

#include <gp_XYZ.hxx>

#include "src/boxes.h"

namespace datum_occt {

// A triangle, and how it faces.
struct Flat {
  std::array<gp_XYZ, 3> at;
  gp_XYZ normal;  // of length 1, or 0 where it is a line
};

class Doubts {
 public:
  // How often the surface goes round the places before triangle i (where its normal points to), beside
  // `p`, which lies in it. Nothing where that is not told.
  using Before = std::function<std::optional<int>(int i, const gp_XYZ& p)>;

  // `flats`: the triangles of the surface, in the order of the tree `boxes`. `right`: what `before` is
  // for a triangle with the body behind it, 0, or for one with the body before it, -1.
  Doubts(const std::vector<Flat>& flats, const Boxes& boxes, int right, const Before& before);

  // Whether a triangle in doubt is above a place within `room` of `p`, or may be. Where none is, the
  // surface does not go round `p`, or once and the right way.
  bool above(const gp_XYZ& p, double room) const;

 private:
  // A rectangle around a triangle as it is seen along `UP`.
  struct Cover {
    explicit Cover(const std::array<gp_XYZ, 3>& t);
    gp_XYZ middle, x, y;  // `x`, `y`: its directions, of length 1
    double half_x = 0.0, half_y = 0.0;
  };
  bool everywhere_ = false;  // so many are in doubt that nobody looks
  std::vector<Cover> covers_;
  opencascade::handle<BVH_BoxSet<double, 3>> boxes_;
};

}  // namespace datum_occt
