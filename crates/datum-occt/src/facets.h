// The triangles of a mesh part (see facets.cpp).
#pragma once

#include <array>
#include <cstddef>

#include <TopoDS_Face.hxx>
#include <gp_XYZ.hxx>

#include "rust/cxx.h"

namespace datum_occt {

struct OcctCtx;

// The corners of a flat face with three straight edges (a facet of an STL), counterclockwise seen
// from outside. False for any other face.
bool facet(const TopoDS_Face& face, std::array<gp_XYZ, 3>& at);

// The corners of every face of `h` that belongs to no solid, nine numbers a triangle. None for a
// part that has no mesh in it: all solid, or with a sheet that is not made of triangles.
rust::Vec<double> mesh_triangles(const OcctCtx& ctx, std::size_t h);

// Whether every face of `h` belongs to a solid of it: no loose sheet, no free shell.
bool all_solid(const OcctCtx& ctx, std::size_t h);

}  // namespace datum_occt
