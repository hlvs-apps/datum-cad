// The triangles of a shape that is written as a mesh.
//
// The kernel's mesher leaves a face it cannot mesh without triangles, and its STL writer passes over
// such a face. Neither says a word.

#include "src/meshed.h"

#include <stdexcept>
#include <string>

#include <BRep_Tool.hxx>
#include <Poly_Triangulation.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Shape.hxx>

#include "src/measure.h"

namespace datum_occt {

namespace {

std::size_t triangles_on(const TopoDS_Shape& face) {
  TopLoc_Location at;
  const Handle(Poly_Triangulation)& mesh = BRep_Tool::Triangulation(TopoDS::Face(face), at);
  return mesh.IsNull() ? 0 : static_cast<std::size_t>(mesh->NbTriangles());
}

}  // namespace

std::size_t faces_without_triangles(const TopoDS_Shape& shape) {
  // A face smaller than this (mm^2) is no hole anybody could see: a sliver between two edges that
  // meet within their tolerance.
  constexpr double kSliver = 1.0e-4;
  std::size_t bare = 0;
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
    if (triangles_on(ex.Current()) == 0 && !(area_integral(ex.Current()).value < kSliver)) {
      ++bare;
    }
  }
  return bare;
}

std::size_t triangles_of(const TopoDS_Shape& shape) {
  std::size_t triangles = 0, faces = 0;
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
    triangles += triangles_on(ex.Current());
    ++faces;
  }
  if (triangles == 0) {
    throw std::runtime_error("the shape has no triangles, so there is nothing to write");
  }
  if (const std::size_t bare = faces_without_triangles(shape); bare > 0) {
    throw std::runtime_error("the kernel could not mesh " + std::to_string(bare) + " of " +
                             std::to_string(faces) + " faces: the mesh would have holes there");
  }
  return triangles;
}

}  // namespace datum_occt
