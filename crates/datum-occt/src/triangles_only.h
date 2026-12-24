// Shapes with faces that have no surface, only triangles (see triangles_only.cpp).
#pragma once

#include <vector>

#include <TopoDS_Shape.hxx>

namespace datum_occt {

// Whether a face of `shape` has no surface, only triangles (from a STEP file that holds nothing
// else). The kernel calls every such shape invalid, right or wrong.
bool has_faces_of_triangles_only(const TopoDS_Shape& shape);

// Throws (E0418) when `shape` has such a face. `what` names the question the kernel cannot answer.
void require_surfaces(const char* what, const TopoDS_Shape& shape);

// The same for the operands of a boolean, but only where a body with such a face comes near a body of
// another operand: two that are apart are right as they are.
void require_surfaces_where_they_meet(const char* what, const std::vector<TopoDS_Shape>& operands);

}  // namespace datum_occt
