// What the kernel's STEP writer can write of a shape (see step_file.cpp).
#pragma once

#include <Geom_BSplineCurve.hxx>
#include <Standard_Handle.hxx>
#include <TopTools_DataMapOfShapeShape.hxx>

class Geom_Curve;
class TopoDS_Shape;

namespace datum_occt {

// `curve` between two parameters as a spline of the same parameter, and how far (mm) the two are
// apart, measured. Throws when that is over 1e-4 mm.
struct Splined {
  Handle(Geom_BSplineCurve) curve;
  double off = 0.0;
};
Splined spline_of(const Handle(Geom_Curve)& curve, double first, double last);

// The shapes of one STEP file as the kernel's writer can write them: where a face or an edge lies
// on geometry it has no word for, on splines within 1e-4 mm of it. A shape without such geometry
// is returned as it is, and copies of one shape stay copies of one. Never changes the shape it is
// given. Throws when a spline does not come that close.
class StepShapes {
 public:
  TopoDS_Shape writable(const TopoDS_Shape& shape);

 private:
  TopTools_DataMapOfShapeShape made_;
};

}  // namespace datum_occt
