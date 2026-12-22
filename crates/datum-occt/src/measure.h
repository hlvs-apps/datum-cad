// The volume and the area of a shape and their moments, integrated from knot to knot (see
// measure.cpp).
#pragma once

#include <gp_Mat.hxx>
#include <gp_XYZ.hxx>

class TopoDS_Shape;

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

// The area (mm^2) of the faces of `s`, like `volume_integral`. Not known where the boundary of a face
// lacks an edge.
Integral area_integral(const TopoDS_Shape& s);

// A volume (mm^3) or an area (mm^2), its centre of mass, and its inertia about there at unit density
// (mm^5 or mm^4; negative with the volume of an inside-out solid), with how far each may be off.
struct MassProperties {
  Integral mass;
  gp_XYZ centre{0.0, 0.0, 0.0};
  double centre_error = 0.0;
  gp_Mat inertia{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  double inertia_error = 0.0;  // of each entry
};

// The same integrals over the same closed surface, with their moments. A shape without volume (or
// area) has no centre: its error is infinite.
MassProperties volume_properties(const TopoDS_Shape& s);
MassProperties area_properties(const TopoDS_Shape& s);

}  // namespace datum_occt
