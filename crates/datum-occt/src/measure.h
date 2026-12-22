// The volume and the area of a shape, integrated from knot to knot (see measure.cpp).
#pragma once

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

// The area (mm^2) of the faces of `s`, like `volume_integral`.
Integral area_integral(const TopoDS_Shape& s);

}  // namespace datum_occt
