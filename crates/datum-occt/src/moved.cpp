// A moved copy of a shape.
//
// The kernel's `BRepBuilderAPI_Transform` moves surfaces and curves and leaves triangles behind:
// mostly they are only a mesh of the surface, made again when it is needed. The faces of a STEP file
// that holds nothing but triangles have no surface. Their triangles are the shape, and it would stay
// where it was. (Its switch for triangles copies the meshes of every other face too, and then what a
// shape is depends on whether somebody has meshed it before.)

#include "src/moved.h"

#include <BRepBuilderAPI_Transform.hxx>
#include <BRepTools_Modifier.hxx>
#include <BRepTools_TrsfModification.hxx>
#include <BRep_Tool.hxx>
#include <Poly_Polygon3D.hxx>
#include <Poly_PolygonOnTriangulation.hxx>
#include <Poly_Triangulation.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Trsf.hxx>

namespace datum_occt {
namespace {

// Moves what has geometry as the kernel does, and the triangles of the faces that have nothing else.
class MovedWithTriangles : public BRepTools_TrsfModification {
 public:
  explicit MovedWithTriangles(const gp_Trsf& by) : BRepTools_TrsfModification(by) {
    IsCopyMesh() = Standard_True;
  }

  Standard_Boolean NewTriangulation(const TopoDS_Face& face,
                                    Handle(Poly_Triangulation)& triangles) override {
    return !BRep_Tool::IsGeometric(face) &&
           BRepTools_TrsfModification::NewTriangulation(face, triangles);
  }

  Standard_Boolean NewPolygon(const TopoDS_Edge& edge, Handle(Poly_Polygon3D)& line) override {
    return !BRep_Tool::IsGeometric(edge) && BRepTools_TrsfModification::NewPolygon(edge, line);
  }

  Standard_Boolean NewPolygonOnTriangulation(const TopoDS_Edge& edge, const TopoDS_Face& face,
                                             Handle(Poly_PolygonOnTriangulation)& line) override {
    return !BRep_Tool::IsGeometric(face) &&
           BRepTools_TrsfModification::NewPolygonOnTriangulation(edge, face, line);
  }
};

}  // namespace

bool has_faces_of_triangles_only(const TopoDS_Shape& shape) {
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
    if (!BRep_Tool::IsGeometric(TopoDS::Face(ex.Current()))) {
      return true;
    }
  }
  return false;
}

TopoDS_Shape moved_copy(const TopoDS_Shape& shape, const gp_Trsf& by) {
  if (shape.IsNull() || !has_faces_of_triangles_only(shape)) {
    return BRepBuilderAPI_Transform(shape, by, /*theCopyGeom=*/Standard_True).Shape();
  }
  const Handle(BRepTools_Modification) move = new MovedWithTriangles(by);
  const BRepTools_Modifier made(shape, move);
  return made.ModifiedShape(shape);
}

}  // namespace datum_occt
