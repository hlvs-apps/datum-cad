// TESTS: splines that are made from numbers: the boxes of bounds.cpp against samples of them, and how far
// chords.cpp says that they lie beside their chords.

#include "src/bounds.h"
#include "src/chords.h"
#include "src/shim.h"

#include <stdexcept>
#include <string>

#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_BezierSurface.hxx>
#include <Geom_OffsetCurve.hxx>
#include <Geom_SurfaceOfLinearExtrusion.hxx>
#include <Geom_SurfaceOfRevolution.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
#include <TColStd_Array1OfInteger.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TColStd_Array2OfReal.hxx>
#include <TColgp_Array1OfPnt.hxx>
#include <TColgp_Array2OfPnt.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <gp.hxx>
#include <gp_Pnt.hxx>

namespace datum_occt {

// The knots of a spline of `poles` poles over [0, 1] with single ones at `inner`.
struct Knots {
  int degree;
  TColStd_Array1OfReal at;
  TColStd_Array1OfInteger times;

  Knots(int poles, rust::Slice<const double> inner)
      : degree(poles - 1 - static_cast<int>(inner.size())),
        at(1, static_cast<int>(inner.size()) + 2),
        times(1, static_cast<int>(inner.size()) + 2) {
    times.Init(1);
    times.ChangeFirst() = times.ChangeLast() = degree + 1;
    at.ChangeFirst() = 0.0;
    at.ChangeLast() = 1.0;
    for (std::size_t i = 0; i < inner.size(); ++i) {
      at(static_cast<int>(i) + 2) = inner[i];
    }
  }
};

// The curve of the poles `at` with their weights; a Bezier one without knots inside.
static Handle(Geom_Curve) curve_of(const TColgp_Array1OfPnt& at, const TColStd_Array1OfReal& weights,
                                   rust::Slice<const double> inner) {
  if (inner.empty()) {
    return new Geom_BezierCurve(at, weights);
  }
  const Knots u(at.Length(), inner);
  return new Geom_BSplineCurve(at, weights, u.at, u.times, u.degree);
}

double beside_chord(rust::Slice<const double> poles, rust::Slice<const double> inner, double from,
                    double to, double aside) {
  if (poles.size() < 8 || poles.size() % 4 != 0) {
    throw std::runtime_error("beside_chord: not the numbers of a spline");
  }
  const int n = static_cast<int>(poles.size() / 4);
  try {
    TColgp_Array1OfPnt at(1, n);
    TColStd_Array1OfReal weights(1, n);
    for (int i = 0; i < n; ++i) {
      const double* p = &poles[4 * static_cast<std::size_t>(i)];
      at(i + 1) = gp_Pnt(p[0], p[1], p[2]);
      weights(i + 1) = p[3];
    }
    Handle(Geom_Curve) curve = curve_of(at, weights, inner);
    if (aside != 0.0) {
      curve = new Geom_OffsetCurve(curve, aside, gp::DZ());
    }
    return Chords(curve, 0.0, 1.0).off(from, to);
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("beside_chord: ") + e.GetMessageString());
  }
}

double spline_outside(rust::Slice<const double> poles, std::size_t columns,
                      rust::Slice<const double> inner_u, rust::Slice<const double> inner_v,
                      rust::Slice<const double> part, std::uint8_t form, std::int32_t most) {
  if (columns == 0 || part.size() != 4 || poles.size() % (4 * columns) != 0) {
    throw std::runtime_error("spline_outside: not the numbers of a spline");
  }
  const int nv = static_cast<int>(columns);
  const int nu = static_cast<int>(poles.size() / (4 * columns));
  try {
    TColgp_Array2OfPnt at(1, nu, 1, nv);
    TColStd_Array2OfReal weights(1, nu, 1, nv);
    for (int i = 0; i < nu; ++i) {
      for (int j = 0; j < nv; ++j) {
        const double* p = &poles[4 * (static_cast<std::size_t>(i) * columns + static_cast<std::size_t>(j))];
        at(i + 1, j + 1) = gp_Pnt(p[0], p[1], p[2]);
        weights(i + 1, j + 1) = p[3];
      }
    }
    const Knots u(nu, inner_u);
    const bool bezier = inner_u.empty() && inner_v.empty();
    Handle(Geom_Surface) surface;
    if (nv == 1) {
      const TColgp_Array1OfPnt row(at(1, 1), 1, nu);
      const TColStd_Array1OfReal weight(weights(1, 1), 1, nu);
      const Handle(Geom_Curve) curve = curve_of(row, weight, inner_u);
      if (form == 0) {
        return Pieces(BRepBuilderAPI_MakeEdge(curve, part[0], part[1]).Edge(), 1).outside(most);
      }
      if (form == 1) {
        surface = new Geom_SurfaceOfLinearExtrusion(curve, gp::DZ());
      } else {
        surface = new Geom_SurfaceOfRevolution(curve, gp::OZ());
      }
    } else if (bezier) {
      surface = new Geom_BezierSurface(at, weights);
    } else {
      const Knots v(nv, inner_v);
      surface = new Geom_BSplineSurface(at, weights, u.at, v.at, u.times, v.times, u.degree, v.degree);
    }
    const TopoDS_Face face =
        BRepBuilderAPI_MakeFace(surface, part[0], part[1], part[2], part[3], Precision::Confusion()).Face();
    return Pieces(face, 2).outside(most);
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("spline_outside: ") + e.GetMessageString());
  }
}

}  // namespace datum_occt
