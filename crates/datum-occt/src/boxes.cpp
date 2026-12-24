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

#include "src/boxes.h"

#include <stdexcept>

#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>

#include "src/bounds.h"
#include "src/sheet.h"

namespace datum_occt {

void add_missing(const TopoDS_Shape& f, Bnd_Box& box) {
  const TopoDS_Face& face = TopoDS::Face(f);
  const GeomAbs_SurfaceType type = BRepAdaptor_Surface(face, Standard_False).GetType();
  if (type < GeomAbs_Torus || type == GeomAbs_BezierSurface || type == GeomAbs_BSplineSurface) {
    return;
  }
  BoxEnds held;
  if (!tight_face_box(face, held)) {
    try {
      held = sheet::Sheet(face).box();
    } catch (const std::exception&) {
      return;  // nobody can say
    } catch (const Standard_Failure&) {
      return;
    }
  }
  Bnd_Box more;
  more.Update(held[0], held[1], held[2], held[3], held[4], held[5]);
  box.Add(more);
}

void add_box(const TopoDS_Shape& s, Bnd_Box& box, Standard_Boolean of_triangles) {
  BRepBndLib::Add(s, box, of_triangles);
  for (TopExp_Explorer ex(s, TopAbs_FACE); ex.More(); ex.Next()) {
    add_missing(ex.Current(), box);
  }
}

}  // namespace datum_occt
