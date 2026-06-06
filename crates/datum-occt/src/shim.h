// C++ shim exposing a minimal, exception-safe OpenCascade surface to Rust via cxx.
//
// An `OcctCtx` owns an arena of `TopoDS_Shape`s; Rust names results by their
// `size_t` index, so no kernel pointer crosses the FFI. Every method validates
// its inputs and translates OCCT's `Standard_Failure` into a `std::runtime_error`
// (which cxx converts into a Rust `Err`), so an OCCT failure can never abort the
// process or cross the boundary as undefined behavior.
#pragma once

#include <cstddef>
#include <memory>
#include <vector>

#include "rust/cxx.h"

#include <TopoDS_Shape.hxx>

namespace datum_occt {

struct OcctCtx {
  // The shape arena. A handle is an index into this vector.
  std::vector<TopoDS_Shape> shapes;

  // Primitives.
  std::size_t cylinder(double diameter, double height);
  std::size_t box3(double dx, double dy, double dz);
  // A gear (or any prismatic solid): extrude a closed 2D profile polygon (given as
  // flat [x0,y0,x1,y1,...] in the z=0 plane) by `height` along +Z. A non-zero
  // `twist` (radians, total over the height) produces a HELICAL solid by lofting
  // progressively rotated copies of the profile; zero twist is a straight prism.
  std::size_t gear_prism(rust::Slice<const double> pts, double height, double twist);

  // Sketch-driven solids (M9b): each decodes the flat-f64 opcode stream produced by
  // `datum_core::sketch::Sketch::encode()` into an EXACT b-rep wire (arcs and
  // splines stay curves), builds a face, and sweeps it. `plane`: 0 = XY (u->X,
  // v->Y), 1 = XZ (u->X = radius, v->Z). See `build_wire` in shim.cpp.
  //
  // Extrude the profile (plane=0) by `height` along +Z; a non-zero `twist`
  // (radians, total over the height) lofts progressively-rotated copies (a twisted
  // prism); zero twist is a straight prism.
  std::size_t extrude(rust::Slice<const double> ops, int plane, double height,
                      double twist);
  // Revolve the profile (plane=1) about the +Z axis through the origin by `angle`
  // radians. Post-build validity check rejects a self-intersecting solid (e.g. an
  // exact spline that dips below the axis).
  std::size_t revolve(rust::Slice<const double> ops, int plane, double angle);
  // Loft (skin a solid) through several XY profiles. `ops_concat` is the
  // concatenation of each section's opcode stream; `lengths[i]` is the number of
  // doubles in section i's stream; `zs[i]` is the z-height section i is placed at.
  std::size_t loft(rust::Slice<const double> ops_concat,
                   rust::Slice<const std::size_t> lengths,
                   rust::Slice<const double> zs);

  // Booleans.
  std::size_t cut(std::size_t a, std::size_t b);
  std::size_t fuse(std::size_t a, std::size_t b);

  // Placement.
  std::size_t translate(std::size_t h, double dx, double dy, double dz);
  // Rotate a copy of `h` about the global Z axis (through the origin) by `angle`
  // radians. Used to PHASE a meshing gear (seat a tooth into the mate's gap).
  std::size_t rotate_z(std::size_t h, double angle);

  // Assembly.
  std::size_t compound(rust::Slice<const std::size_t> parts);

  // Measurement (M2 detail checkers).
  // Minimal distance between two solids (0 when touching/overlapping).
  double distance(std::size_t a, std::size_t b);
  // Volume of the boolean intersection (common part) of two solids.
  double common_volume(std::size_t a, std::size_t b);
  // Volume of a single solid (M5 mass objective). Finite and non-negative.
  double volume(std::size_t h);

  // Export.
  void write_step(std::size_t h, rust::Str path);
  std::size_t write_stl(std::size_t h, rust::Str path, double deflection);

  // Bounds-checked arena access (throws std::runtime_error if out of range).
  const TopoDS_Shape& at(std::size_t h) const;
};

std::unique_ptr<OcctCtx> new_ctx();

} // namespace datum_occt
