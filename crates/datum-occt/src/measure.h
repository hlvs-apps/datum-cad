// The volume and the area of a shape, integrated from knot to knot (see measure.cpp).
#pragma once

#include <functional>

#include <gp_XYZ.hxx>

class TopoDS_Face;
class TopoDS_Shape;
class gp_Trsf;

namespace datum_occt {

// An integral over the faces of a shape, and how far it may be off (infinite: not known).
struct Integral {
  double value = 0.0;
  double error = 0.0;
};

// The volume (mm^3) the faces of `s` bound: negative for an inside-out solid, 0 for a null shape.
// The small gaps between faces at their edges are closed, so that it does not depend on where the
// shape stands or what stands beside it. A surface that is open has no volume: its error says so.
// Reads only the shape, so that a batch measures one shape on several threads. Throws like the
// kernel does.
Integral volume_integral(const TopoDS_Shape& s);

// The area (mm^2) of the faces of `s`, like `volume_integral`.
Integral area_integral(const TopoDS_Shape& s);

// What one face adds to a volume, whatever shape it is part of: the flux of (p - at) / 3 through
// its forward side, `at` being a point of the face, with what is needed to take it about another
// point.
struct FaceShare {
  gp_XYZ at;
  double reach = 0.0;  // of the face from there
  double value = 0.0, error = 0.0, size = 0.0;
  gp_XYZ normal;  // its integral over the face
  double normal_error = 0.0, area = 0.0;
};
FaceShare face_share(const TopoDS_Face& face);
// The share of the face moved by `by`, a rotation and a translation.
FaceShare moved_share(FaceShare share, const gp_Trsf& by);

using FaceShareOf = std::function<const FaceShare&(const TopoDS_Face&)>;

// `volume_integral` of `s` from the shares of its faces, without a point of a surface evaluated.
// `volume_integral` lies within twice the error of it, and is itself off by no more than the error:
// the two integrate the same functions with the same rules, only about other points.
Integral volume_from(const TopoDS_Shape& s, const FaceShareOf& share_of);

}  // namespace datum_occt
