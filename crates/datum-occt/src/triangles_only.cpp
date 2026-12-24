// What the kernel cannot be asked about a face that has no surface, only triangles.
//
// A STEP file may hold a body as nothing but triangles. The kernel measures and moves it by them. But
// its booleans, distances and rays look at surfaces and edges, and such a face has neither: they pass
// over it without a word. A body wholly inside another then shares nothing with it, and the distance of
// a group to something is that of its other members. So nobody asks the kernel: where the answer needs
// the surface of such a face, it is an error, and a check INDETERMINATE.

#include "src/triangles_only.h"

#include <stdexcept>
#include <string>

#include <BRepBndLib.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>

namespace datum_occt {
namespace {

[[noreturn]] void refuse(const char* what) {
  throw std::runtime_error(
      "E0418: " + std::string(what) +
      ": a body has faces that are only triangles, without a surface (a tessellated STEP), and the "
      "geometry kernel cannot compute with them. Import the part as a STEP with exact surfaces");
}

// A solid, or a face outside any solid.
struct Body {
  Bnd_Box box;
  bool triangles_only;
};

std::vector<Body> bodies_of(const TopoDS_Shape& shape) {
  std::vector<Body> out;
  const auto add = [&](const TopoDS_Shape& body) {
    Bnd_Box box;
    BRepBndLib::Add(body, box);
    out.push_back({box, has_faces_of_triangles_only(body)});
  };
  for (TopExp_Explorer ex(shape, TopAbs_SOLID); ex.More(); ex.Next()) {
    add(ex.Current());
  }
  // (Together: they may be the skin of one body, and another one may be inside it.)
  Bnd_Box box;
  bool any = false, triangles_only = false;
  for (TopExp_Explorer ex(shape, TopAbs_FACE, TopAbs_SOLID); ex.More(); ex.Next()) {
    BRepBndLib::Add(ex.Current(), box);
    any = true;
    triangles_only = triangles_only || has_faces_of_triangles_only(ex.Current());
  }
  if (any) {
    out.push_back({box, triangles_only});
  }
  return out;
}

}  // namespace

bool has_faces_of_triangles_only(const TopoDS_Shape& shape) {
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
    if (!BRep_Tool::IsGeometric(TopoDS::Face(ex.Current()))) {
      return true;
    }
  }
  return false;
}

void require_surfaces(const char* what, const TopoDS_Shape& shape) {
  if (has_faces_of_triangles_only(shape)) {
    refuse(what);
  }
}

void require_surfaces_where_they_meet(const char* what,
                                      const std::vector<TopoDS_Shape>& operands) {
  bool any = false;
  for (const TopoDS_Shape& operand : operands) {
    any = any || has_faces_of_triangles_only(operand);
  }
  if (!any) {
    return;
  }
  std::vector<std::vector<Body>> bodies;
  for (const TopoDS_Shape& operand : operands) {
    bodies.push_back(bodies_of(operand));
  }
  for (std::size_t i = 0; i < bodies.size(); ++i) {
    for (std::size_t j = i + 1; j < bodies.size(); ++j) {
      for (const Body& a : bodies[i]) {
        for (const Body& b : bodies[j]) {
          if ((a.triangles_only || b.triangles_only) && !a.box.IsOut(b.box)) {
            refuse(what);
          }
        }
      }
    }
  }
}

}  // namespace datum_occt
