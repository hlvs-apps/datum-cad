// Surfaces for bodies that a STEP file holds as triangles only (see facets.cpp).
#pragma once

#include <map>

#include <TopoDS_Shape.hxx>

namespace datum_occt {

// Gives what one file holds its surfaces. The copies of a body stay copies of one body.
class Facets {
 public:
  // `read` with plane faces in the place of every face that has triangles and no surface. A solid
  // stays one where its triangles close; else its faces are a surface without a solid, as an STL is.
  // A shape without such a face is returned as it is.
  TopoDS_Shape of(const TopoDS_Shape& read);

 private:
  // By the body as it was read.
  std::map<TopoDS_Shape, TopoDS_Shape, bool (*)(const TopoDS_Shape&, const TopoDS_Shape&)> made_{
      [](const TopoDS_Shape& a, const TopoDS_Shape& b) { return a.TShape() < b.TShape(); }};
};

}  // namespace datum_occt
