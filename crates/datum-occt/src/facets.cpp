// The triangles of a mesh part. An STL comes in as faces that belong to no solid, each a flat
// triangle: its corners are the part's surface, exactly, and a boolean cannot take it.

#include "src/facets.h"

#include <stdexcept>
#include <utility>

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRep_Tool.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Ax3.hxx>

#include "src/shim.h"
#include "src/viewer.h"

namespace datum_occt {

bool facet(const TopoDS_Face& face, std::array<gp_XYZ, 3>& at) {
  const BRepAdaptor_Surface surface(face, Standard_False);
  if (surface.GetType() != GeomAbs_Plane) {
    return false;
  }
  int n = 0;
  for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next(), ++n) {
    const TopoDS_Edge& edge = TopoDS::Edge(ex.Current());
    if (n == 3 || BRep_Tool::Degenerated(edge) ||
        BRepAdaptor_Curve(edge).GetType() != GeomAbs_Line) {
      return false;
    }
    at[n] = BRep_Tool::Pnt(TopExp::FirstVertex(edge, Standard_True)).XYZ();
  }
  if (n != 3) {
    return false;
  }
  const gp_Ax3 plane = surface.Plane().Position();
  gp_XYZ out = plane.XDirection().XYZ().Crossed(plane.YDirection().XYZ());
  if (face.Orientation() == TopAbs_REVERSED) {
    out.Reverse();
  }
  if ((at[1] - at[0]).Crossed(at[2] - at[0]).Dot(out) < 0.0) {
    std::swap(at[1], at[2]);
  }
  return true;
}

rust::Vec<double> mesh_triangles(const OcctCtx& ctx, std::size_t h) {
  try {
    rust::Vec<double> out;
    std::array<gp_XYZ, 3> at;
    for (TopExp_Explorer ex(ctx.at(h), TopAbs_FACE, TopAbs_SOLID); ex.More(); ex.Next()) {
      if (!facet(TopoDS::Face(ex.Current()), at)) {
        return {};
      }
      for (const gp_XYZ& p : at) {
        for (int k = 1; k <= 3; ++k) {
          out.push_back(p.Coord(k));
        }
      }
    }
    return out;
  } catch (...) {
    throw std::runtime_error(kernel_error("mesh_triangles"));
  }
}

bool all_solid(const OcctCtx& ctx, std::size_t h) {
  try {
    return !TopExp_Explorer(ctx.at(h), TopAbs_FACE, TopAbs_SOLID).More();
  } catch (...) {
    throw std::runtime_error(kernel_error("all_solid"));
  }
}

}  // namespace datum_occt
