// The value that OCCT's splines write into themselves when they are first used.
//
// A B-spline or a Bezier curve or surface is asked again and again how far its parameter may move
// for a point to stay within a tolerance (`Resolution`). It works the factor out at the first
// question and keeps it, without a lock. Two threads that ask for the first time at once both write
// it. Nobody has seen a wrong result, but nothing rules one out. So the first question is asked
// here, on the one thread that made or read the shape.
//
// The factor depends on the poles, the weights and the knots alone, and OCCT forgets it where it
// changes those. (Not for a Bezier or a curve in the plane that is moved. OCCT moves copies of
// those, and a copy starts without the factor.) So the shapes that are built are the same.

#include "src/splines.h"

#include "src/shim.h"

#include <sstream>
#include <string>
#include <unordered_set>

#include <BRep_CurveRepresentation.hxx>
#include <BRep_ListIteratorOfListOfCurveRepresentation.hxx>
#include <BRep_TEdge.hxx>
#include <BRep_TFace.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_BezierCurve.hxx>
#include <Geom2d_OffsetCurve.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_BezierSurface.hxx>
#include <Geom_OffsetCurve.hxx>
#include <Geom_OffsetSurface.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <Geom_SweptSurface.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopoDS_Shape.hxx>

namespace datum_occt {
namespace {

// Calls `visit` with the spline a curve or a surface is made of, if it is made of one: itself, or
// what it trims, offsets or sweeps.
template <typename Visit>
void spline_of(Handle(Geom2d_Curve) c, const Visit& visit) {
  while (!c.IsNull()) {
    if (const auto b = Handle(Geom2d_BSplineCurve)::DownCast(c)) return visit(*b);
    if (const auto z = Handle(Geom2d_BezierCurve)::DownCast(c)) return visit(*z);
    if (const auto t = Handle(Geom2d_TrimmedCurve)::DownCast(c)) {
      c = t->BasisCurve();
    } else if (const auto o = Handle(Geom2d_OffsetCurve)::DownCast(c)) {
      c = o->BasisCurve();
    } else {
      return;
    }
  }
}

template <typename Visit>
void spline_of(Handle(Geom_Curve) c, const Visit& visit) {
  while (!c.IsNull()) {
    if (const auto b = Handle(Geom_BSplineCurve)::DownCast(c)) return visit(*b);
    if (const auto z = Handle(Geom_BezierCurve)::DownCast(c)) return visit(*z);
    if (const auto t = Handle(Geom_TrimmedCurve)::DownCast(c)) {
      c = t->BasisCurve();
    } else if (const auto o = Handle(Geom_OffsetCurve)::DownCast(c)) {
      c = o->BasisCurve();
    } else {
      return;
    }
  }
}

template <typename Visit>
void spline_of(Handle(Geom_Surface) s, const Visit& visit) {
  while (!s.IsNull()) {
    if (const auto b = Handle(Geom_BSplineSurface)::DownCast(s)) return visit(*b);
    if (const auto z = Handle(Geom_BezierSurface)::DownCast(s)) return visit(*z);
    if (const auto w = Handle(Geom_SweptSurface)::DownCast(s)) {
      return spline_of(w->BasisCurve(), visit);
    }
    if (const auto t = Handle(Geom_RectangularTrimmedSurface)::DownCast(s)) {
      s = t->BasisSurface();
    } else if (const auto o = Handle(Geom_OffsetSurface)::DownCast(s)) {
      s = o->BasisSurface();
    } else {
      return;
    }
  }
}

// Calls `visit` with the splines of every face and every edge below `s`, the curves on surfaces
// among them.
template <typename Visit>
void each_spline(const TopoDS_Shape& s, const Visit& visit, std::unordered_set<const TopoDS_TShape*>& seen) {
  if (s.IsNull() || !seen.insert(s.TShape().get()).second) {
    return;
  }
  if (const auto face = Handle(BRep_TFace)::DownCast(s.TShape())) {
    spline_of(face->Surface(), visit);
  } else if (const auto edge = Handle(BRep_TEdge)::DownCast(s.TShape())) {
    for (BRep_ListIteratorOfListOfCurveRepresentation it(edge->Curves()); it.More(); it.Next()) {
      const BRep_CurveRepresentation& c = *it.Value();
      if (c.IsCurve3D()) {
        spline_of(c.Curve3D(), visit);
      } else if (c.IsCurveOnSurface()) {
        spline_of(c.PCurve(), visit);
        if (c.IsCurveOnClosedSurface()) {
          spline_of(c.PCurve2(), visit);
        }
      }
    }
    return;  // below an edge there are only vertices
  }
  for (TopoDS_Iterator it(s); it.More(); it.Next()) {
    each_spline(it.Value(), visit, seen);
  }
}

struct Settle {
  void operator()(Geom2d_BSplineCurve& c) const { of_curve(c); }
  void operator()(Geom2d_BezierCurve& c) const { of_curve(c); }
  void operator()(Geom_BSplineCurve& c) const { of_curve(c); }
  void operator()(Geom_BezierCurve& c) const { of_curve(c); }
  void operator()(Geom_BSplineSurface& s) const { of_surface(s); }
  void operator()(Geom_BezierSurface& s) const { of_surface(s); }

 private:
  template <typename Curve>
  static void of_curve(Curve& c) {
    Standard_Real u = 0.0;
    c.Resolution(1.0, u);
  }
  template <typename Surface>
  static void of_surface(Surface& s) {
    Standard_Real u = 0.0, v = 0.0;
    s.Resolution(1.0, u, v);
  }
};

}  // namespace

void settle_splines(const TopoDS_Shape& s) {
  std::unordered_set<const TopoDS_TShape*> seen;
  each_spline(s, Settle(), seen);
}

rust::Vec<std::size_t> spline_counts(const OcctCtx& ctx, std::size_t h) {
  std::size_t unsettled = 0;
  std::unordered_set<const Standard_Transient*> splines;
  std::unordered_set<const TopoDS_TShape*> seen;
  each_spline(
      ctx.at(h),
      [&](const auto& spline) {
        if (!splines.insert(&spline).second) {
          return;
        }
        // Whether it is there is private: only the class's own dump tells it.
        std::ostringstream dump;
        spline.DumpJson(dump);
        unsettled += dump.str().find("\"maxderivinvok\": 0") != std::string::npos ? 1 : 0;
      },
      seen);
  return {splines.size(), unsettled};
}

}  // namespace datum_occt
