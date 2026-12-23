// The triangles of a shape that is written as a mesh (see meshed.cpp).
#pragma once

#include <cstddef>

class TopoDS_Shape;

namespace datum_occt {

// How many faces of `shape`, which has been meshed, got no triangles, slivers aside.
std::size_t faces_without_triangles(const TopoDS_Shape& shape);

// How many triangles the faces of `shape`, which has been meshed, have. Throws when there is none,
// or when a face got none: the mesh would have a hole there.
std::size_t triangles_of(const TopoDS_Shape& shape);

}  // namespace datum_occt
