// The triangles of a shape that is written as a mesh (see meshed.cpp).
#pragma once

#include <cstddef>

class TopoDS_Shape;

namespace datum_occt {

struct OcctCtx;

// How many faces of `shape`, which has been meshed, got no triangles and leave a gap.
std::size_t faces_without_triangles(const TopoDS_Shape& shape);

// The same of shape `h` once those faces that are smaller than `area` (mm^2) have lost theirs: for the
// tests, as no part is known that the mesher does this to.
std::size_t missing_without_small_faces(const OcctCtx& ctx, std::size_t h, double deflection,
                                        double area);

// How many triangles the faces of `shape` have.
std::size_t triangle_count(const TopoDS_Shape& shape);

// The same of a shape that has been meshed and is to be written. Throws when there is none,
// or when a face got none: the mesh would have a hole there.
std::size_t triangles_of(const TopoDS_Shape& shape);

}  // namespace datum_occt
