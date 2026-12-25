// The triangles of a mesh part. An STL comes in as faces that belong to no solid, each a flat
// triangle: its corners are the part's surface, exactly, and a boolean cannot take it.

#include "src/mesh_part.h"

#include <array>
#include <stdexcept>

#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <gp_XYZ.hxx>

#include "src/overlap.h"
#include "src/shim.h"
#include "src/viewer.h"

namespace datum_occt {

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
