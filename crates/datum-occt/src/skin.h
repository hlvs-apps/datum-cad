// The triangles a solid's surface is cut into, for the measurements that take no boolean
// (overlap.cpp, shared_box.cpp).
#pragma once

#include <array>
#include <vector>

#include <Geom_Surface.hxx>
#include <gp_XY.hxx>
#include <gp_XYZ.hxx>

namespace datum_occt {

// No surface is known better than this (mm): the kernel joins what is closer than 1e-7.
constexpr double LEAST_REST = 1e-6;

// One triangle, counterclockwise seen from outside, and the face above it.
struct Patch {
  std::array<gp_XYZ, 3> at;
  // How far the face lies outside the middle of edge 0-1, 1-2 and 2-0.
  std::array<double, 3> bulge{0.0, 0.0, 0.0};
  double own = LEAST_REST;   // how far the solid may be from the face
  double rest = LEAST_REST;  // how far it may be from the quadratic through these
  double lean = 0.0;         // the same, where a line meets it askew: times 1 / cos
  int face = -1;  // of a curved face: its surface in `Skin::surfaces`, and where on it the
  std::array<gp_XY, 3> uv;  // corners lie
};

// The closed surface of one solid, or of faces that make none, where its TShape stands.
struct Skin {
  std::vector<Patch> patches;
  std::vector<Handle(Geom_Surface)> surfaces;
  double open = 0.0;  // the area (mm^2) by which it does not close
  double off = 0.0;   // how far (mm^3) its volume is from the kernel's beyond both errors
  bool usable = false;
  bool sheet = false;  // it is open
};

}  // namespace datum_occt
