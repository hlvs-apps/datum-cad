// The box of a shape, one that holds it.
//
// `BRepBndLib::Add` does not always hold all of a face, and everything that skips what lies outside a
// box then skips too much: a pair of solids that collide, a face that a boolean has to cut, a point in
// a region. Of a torus it takes eight points of the small circle for the whole of it, so the box of a
// ring that stands askew ends up to 8 % of its thickness too soon; that of a round edge larger than what
// is left of the end face (a pin rounded by more than half its radius) up to a third of it. Surfaces of
// revolution, of extrusion and offset ones are a grid of samples.

#include "src/boxes.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>

#include "src/sheet.h"

namespace datum_occt {

// ---- defined in shim.cpp ---------------------------------------------------------------
bool sound_atom_box(const TopoDS_Shape& x, int kind, std::array<double, 6>& r);

namespace {

// The least and largest of a cos t + b sin t for t in [from, to].
struct Swing {
  double lo, hi;
  Swing(double a, double b, double from, double to) {
    const auto at = [&](double t) { return a * std::cos(t) + b * std::sin(t); };
    lo = std::min(at(from), at(to));
    hi = std::max(at(from), at(to));
    const double size = std::hypot(a, b), top = std::atan2(b, a);
    const auto met = [&](double t) {
      return t + 2.0 * M_PI * std::ceil((from - t) / (2.0 * M_PI)) <= to;
    };
    hi = met(top) ? size : hi;
    lo = met(top + M_PI) ? -size : lo;
  }
};

}  // namespace

void add_torus(const gp_Torus& t, double u1, double u2, double v1, double v2, Bnd_Box& box) {
  const gp_Ax3& frame = t.Position();
  const double major = t.MajorRadius(), minor = t.MinorRadius();
  double lo[3], hi[3];
  for (int k = 0; k < 3; ++k) {
    // Along this axis P(u, v) is (major + minor cos v) h(u) + minor sin v z, h(u) = x cos u + y sin u:
    // for a fixed v the furthest where h is.
    const double z = frame.Direction().Coord(k + 1), at = frame.Location().Coord(k + 1);
    const Swing h(frame.XDirection().Coord(k + 1), frame.YDirection().Coord(k + 1), u1, u2);
    lo[k] = HUGE_VAL;
    hi[k] = -HUGE_VAL;
    for (const double x : {h.lo, h.hi}) {
      const Swing of(minor * x, minor * z, v1, v2);
      lo[k] = std::min(lo[k], at + major * x + of.lo);
      hi[k] = std::max(hi[k], at + major * x + of.hi);
    }
  }
  box.Update(lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]);
}

void add_missing(const TopoDS_Shape& f, Bnd_Box& box) {
  const TopoDS_Face& face = TopoDS::Face(f);
  const GeomAbs_SurfaceType type = BRepAdaptor_Surface(face, Standard_False).GetType();
  if (type < GeomAbs_Torus || type == GeomAbs_BezierSurface || type == GeomAbs_BSplineSurface) {
    return;
  }
  std::array<double, 6> held;
  if (!sound_atom_box(face, 2, held)) {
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
