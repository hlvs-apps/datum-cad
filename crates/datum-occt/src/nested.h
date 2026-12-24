// How closed surfaces made of triangles stand to one another (see nested.cpp).
#pragma once

#include <array>
#include <cstddef>
#include <memory>
#include <optional>
#include <vector>

#include <BVH_BoxSet.hxx>
#include <BVH_Types.hxx>
#include <gp_XYZ.hxx>

#include "src/doubts.h"

class TopoDS_Shape;

namespace datum_occt {

enum class Stand {
  Apart,    // nothing is inside both; they may touch
  Inside,   // the first is inside the second, where it may touch the wall
  Around,   // the second is inside the first
  Unclear,  // they run through one another, or lie on one another
};

// A closed surface whose triangles all face the same way, outwards or inwards.
class ClosedMesh {
 public:
  using Triangle = std::array<std::size_t, 3>;

  // Triangles by their places in `corners`. It keeps neither: both have to stay.
  ClosedMesh(const std::vector<gp_XYZ>& corners, const std::vector<Triangle>& triangles);

  // What it bounds (mm^3): negative where it faces inwards.
  double volume() const { return volume_; }

  // Whether nothing is between its triangles, a sheet with a front and a back.
  bool is_flat() const;

  // Whether it runs through itself: then some places are in it twice, or in it the wrong way round, and
  // nobody knows what is in the body.
  bool runs_through_itself() const;

  // How this one stands to `other`; `touching`: whether a corner or the middle of a triangle of one
  // lies on the other.
  Stand to(const ClosedMesh& other, bool& touching) const;

 private:
  // Where corners and triangles of this one lie, seen from another.
  struct Places {
    bool in = false, out = false;         // some are inside of it, or outside, and not on it
    bool along = false, against = false;  // some are on it, with their inside where its is, or not
    bool on = false;                      // some are on it, whichever way
  };
  Places places_in(const ClosedMesh& other) const;
  bool runs_through(const ClosedMesh& other) const;
  std::optional<int> turns_above(const gp_XYZ& p, int on) const;
  int turns_round(const gp_XYZ& p) const;
  bool is_double(const gp_XYZ& p) const;
  bool is_double_around(const gp_XYZ& middle, const gp_XYZ& along) const;
  bool is_double_at(const std::array<gp_XYZ, 3>& a, const std::array<gp_XYZ, 3>& b, const gp_XYZ& na,
                    const gp_XYZ& nb, const std::array<double, 3>& da,
                    const std::array<double, 3>& db) const;
  std::vector<int> close_to(const gp_XYZ& p) const;
  std::array<gp_XYZ, 3> at(int triangle) const;
  const opencascade::handle<BVH_Tree<double, 3>>& tree() const;

  const std::vector<gp_XYZ>& corners_;
  const std::vector<Triangle>& triangles_;
  double volume_ = 0.0, area_ = 0.0;
  BVH_Vec3d low_, high_;
  // The triangles by their boxes, made when first asked for.
  mutable opencascade::handle<BVH_BoxSet<double, 3>> boxes_;
  // Where it may run through itself, made once `asked_` places say that it is worth it.
  mutable std::unique_ptr<Doubts> doubts_;
  mutable std::size_t asked_ = 0;
};

// The same of a closed shape whose faces are triangles, with what it is made of.
class ClosedFacets {
 public:
  // Null where a face is none.
  static std::unique_ptr<ClosedFacets> of(const TopoDS_Shape& closed);
  const ClosedMesh& mesh() const { return *mesh_; }
  // Three for each triangle.
  const std::vector<gp_XYZ>& corners() const { return corners_; }

 private:
  std::vector<gp_XYZ> corners_;
  std::vector<ClosedMesh::Triangle> triangles_;
  std::unique_ptr<ClosedMesh> mesh_;
};

// Whether `closed`, a closed shape whose faces are triangles, is a surface that runs through itself. (Not
// told, and false, where a face is no triangle.)
bool runs_through_itself(const TopoDS_Shape& closed);

}  // namespace datum_occt
