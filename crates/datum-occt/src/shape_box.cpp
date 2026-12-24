// The box of a shape, one that holds it.
//
// `BRepBndLib::Add` does not always hold all of a face, and everything that skips what lies outside a
// box then skips too much: a pair of solids that collide, a face that a boolean has to cut, a point in
// a region. Of a torus it takes eight points of the small circle for the whole of it, so the box of a
// ring that stands askew ends up to 8 % of its thickness too soon; that of a round edge larger than what
// is left of the end face (a pin rounded by more than half its radius) up to a third of it. Surfaces of
// revolution, of extrusion and offset ones are a grid of samples.
//
// Nor may a box be much too large: what stands in the box of a body is measured against the body, which
// takes long. So the proven box of such a face (bounds.cpp) is that of pieces of it, as small as they have
// to be.

#include "src/shape_box.h"

#include <algorithm>
#include <stdexcept>

#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Face.hxx>

#include "src/bounds.h"
#include "src/sheet.h"

namespace datum_occt {

namespace {

// Whether the kernel's own box of a face with this surface can be too small.
bool sampled(const TopoDS_Face& face) {
  const GeomAbs_SurfaceType type = BRepAdaptor_Surface(face, Standard_False).GetType();
  return type >= GeomAbs_Torus && type != GeomAbs_BezierSurface && type != GeomAbs_BSplineSurface;
}

// Adds a box that holds such a face, no larger than it has to be. False where nobody can say.
bool add_held(const TopoDS_Face& face, Bnd_Box& box) {
  BoxEnds held;
  if (!tight_face_box(face, held)) {
    try {
      held = sheet::Sheet(face).box();
    } catch (const std::exception&) {
      return false;
    } catch (const Standard_Failure&) {
      return false;
    }
  }
  Bnd_Box more;
  more.Update(held[0], held[1], held[2], held[3], held[4], held[5]);
  // (Its edges and corners may lie beside it.)
  more.Enlarge(std::max(BRep_Tool::MaxTolerance(face, TopAbs_EDGE),
                        BRep_Tool::MaxTolerance(face, TopAbs_VERTEX)));
  box.Add(more);
  return true;
}

}  // namespace

void add_missing(const TopoDS_Shape& f, Bnd_Box& box) {
  if (sampled(TopoDS::Face(f))) {
    add_held(TopoDS::Face(f), box);
  }
}

void add_box(const TopoDS_Shape& s, Bnd_Box& box, Standard_Boolean of_triangles) {
  // What the kernel samples it also makes larger by a guess: its box is not asked for there.
  BRep_Builder builder;
  TopoDS_Compound rest;
  builder.MakeCompound(rest);
  bool any = false;
  for (TopExp_Explorer ex(s, TopAbs_FACE); ex.More(); ex.Next()) {
    const TopoDS_Face& face = TopoDS::Face(ex.Current());
    if (sampled(face) && add_held(face, box)) {
      any = true;
    } else {
      builder.Add(rest, face);
    }
  }
  if (!any) {
    BRepBndLib::Add(s, box, of_triangles);
    return;
  }
  for (TopExp_Explorer ex(s, TopAbs_EDGE, TopAbs_FACE); ex.More(); ex.Next()) {
    builder.Add(rest, ex.Current());
  }
  for (TopExp_Explorer ex(s, TopAbs_VERTEX, TopAbs_EDGE); ex.More(); ex.Next()) {
    builder.Add(rest, ex.Current());
  }
  if (rest.NbChildren() > 0) {
    BRepBndLib::Add(rest, box, of_triangles);
  }
}

}  // namespace datum_occt
