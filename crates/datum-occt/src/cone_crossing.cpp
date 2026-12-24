// Where a cone crosses another cone, without the pieces of the crossing that have no length.
//
// OCCT writes that crossing as curves over the angle about the first cone. It cuts them at the
// angles at which a line of that cone runs parallel to the other one, for there they go to
// infinity. Two cones that are parallel along a single line (two chamfers of 45 degrees, square to
// each other) have that angle twice, or a curve begins at it. Rounding takes the two angles apart
// by a last digit, and OCCT makes a curve of what lies between them. `IntersectionWithAnArc` then
// walks along it in hundredths of its length. A hundredth of a last digit does not change a
// number, so it walks for ever, and the boolean never comes back.
//
// Such a piece is one angle, and the curves next to it end there. So it is left out, as OCCT itself
// leaves it out where a cylinder crosses something.
//
// The constructor below is that of OCCT 7.9 but for this. The kernel's libraries call it instead of
// the one in `libTKGeomBase`: on ELF systems a function of the program goes before that of a shared
// library. macOS ties each library to the one it was linked with, so nothing changes there.
// `cone_crossings_end` tells which it is.

#include "src/cone_crossing.h"

#include <cmath>
#include <limits>

#include <Adaptor3d_TopolTool.hxx>
#include <GeomAdaptor_Surface.hxx>
#include <Geom_ConicalSurface.hxx>
#include <IntAna_IntQuadQuad.hxx>
#include <IntAna_Quadric.hxx>
#include <IntPatch_Intersection.hxx>
#include <Standard_Version.hxx>
#include <gp_Cone.hxx>

namespace {

thread_local bool t_called = false;

}  // namespace

// Written for this kernel. Another one is left as it is, and may have been repaired itself.
#define DATUM_OWN_CONE_CROSSING (OCC_VERSION_MAJOR == 7 && OCC_VERSION_MINOR == 9)

#if DATUM_OWN_CONE_CROSSING

namespace {

// Whether a walk in hundredths of its length gets from one end of a curve to the other.
bool has_length(const IntAna_Curve& curve) {
  double first = 0.0, last = 0.0;
  curve.Domain(first, last);  // angles from 0 up
  return (last - first) * 0.01 >= std::nextafter(last, std::numeric_limits<double>::max()) - last;
}

}  // namespace

IntAna_IntQuadQuad::IntAna_IntQuadQuad(const gp_Cone& cone, const IntAna_Quadric& quadric,
                                       const Standard_Real tolerance) {
  t_called = true;
  myNbMaxCurves = 12;
  myEpsilon = 0.00000001;
  myEpsilonCoeffPolyNull = 0.00000001;
  Perform(cone, quadric, tolerance);
  Standard_Integer kept = 0;
  for (Standard_Integer i = 0; done && i < NbCurves; ++i) {
    if (has_length(TheCurve[i])) {
      if (kept < i) {
        TheCurve[kept] = TheCurve[i];
      }
      ++kept;
    }
  }
  if (done && kept < NbCurves) {
    NbCurves = kept;
    InternalSetNextAndPrevious();
  }
}

#endif

namespace datum_occt {

bool cone_crossings_end() {
  if (!DATUM_OWN_CONE_CROSSING) {
    return true;
  }
  // Two cones square to each other, crossed by the library that walks along the curves.
  const auto cone = [](const gp_Dir& axis) {
    const Handle(GeomAdaptor_Surface) surface = new GeomAdaptor_Surface(
        new Geom_ConicalSurface(gp_Ax3(gp_Pnt(), axis), 0.5, 2.0), 0.0, 2.0 * M_PI, 0.0, 1.0);
    return surface;
  };
  const Handle(GeomAdaptor_Surface) a = cone(gp::DZ()), b = cone(gp::DX());
  t_called = false;
  IntPatch_Intersection crossing;
  crossing.Perform(a, new Adaptor3d_TopolTool(a), b, new Adaptor3d_TopolTool(b), 1e-7, 1e-7);
  return t_called;
}

}  // namespace datum_occt
