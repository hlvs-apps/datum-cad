// What the kernel's STEP writer can write of a shape.
//
// `GeomToStep` knows lines, conics, Bezier and B-spline curves, and surfaces that are made of them
// (planes to tori, extruded, turned, trimmed and offset ones). It has no word for an offset CURVE,
// though STEP has one, nor for a surface extruded or turned from it. It leaves out a face it cannot
// write, or an outline inside it, and calls the file written. The offset of an ellipse or of a
// spline is such a curve: the walls of its extrusion were missing in the file, and so was the solid.
//
// So the shape is written with a spline in the place of each such curve and surface. The spline has
// the parameter of the curve, so that every edge keeps its line on every face. How far the two are
// apart is measured, not taken from the kernel, whose own figure says nothing about a spline that
// joins two pieces more smoothly than the curve does.

#include "src/step_file.h"

#include "src/shim.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <initializer_list>
#include <set>
#include <stdexcept>
#include <vector>

#include <BRepTools.hxx>
#include <BRepTools_Modification.hxx>
#include <BRepTools_Modifier.hxx>
#include <BRep_CurveRepresentation.hxx>
#include <BRep_GCurve.hxx>
#include <BRep_ListIteratorOfListOfCurveRepresentation.hxx>
#include <BRep_TEdge.hxx>
#include <BRep_Tool.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_BezierCurve.hxx>
#include <Geom2d_Conic.hxx>
#include <Geom2d_Curve.hxx>
#include <Geom2d_Line.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <GeomAdaptor_Surface.hxx>
#include <GeomConvert_ApproxCurve.hxx>
#include <GeomConvert_ApproxSurface.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_BezierSurface.hxx>
#include <Geom_Conic.hxx>
#include <Geom_Curve.hxx>
#include <Geom_ElementarySurface.hxx>
#include <Geom_Line.hxx>
#include <Geom_OffsetSurface.hxx>
#include <Geom_Plane.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <Geom_Surface.hxx>
#include <Geom_SurfaceOfLinearExtrusion.hxx>
#include <Geom_SurfaceOfRevolution.hxx>
#include <Geom_SweptSurface.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <ShapeBuild_ReShape.hxx>
#include <ShapeCustom.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Vertex.hxx>
#include <gp_Pnt.hxx>

namespace datum_occt {
namespace {

// How close (mm) a spline is asked to come, how close is good enough to ask no further, and how
// close it has to be.
constexpr double kAsked = 1.0e-6;
constexpr double kGood = 1.0e-5;
constexpr double kWithin = 1.0e-4;

// Whether `GeomToStep_MakeCurve` has a word for `curve`.
bool writes(const Handle(Geom_Curve)& curve) {
  if (const auto trimmed = Handle(Geom_TrimmedCurve)::DownCast(curve)) {
    return writes(trimmed->BasisCurve());
  }
  return curve->IsKind(STANDARD_TYPE(Geom_Line)) || curve->IsKind(STANDARD_TYPE(Geom_Conic)) ||
         curve->IsKind(STANDARD_TYPE(Geom_BSplineCurve)) ||
         curve->IsKind(STANDARD_TYPE(Geom_BezierCurve));
}

// Whether it has one for `line`, a curve on a surface.
bool writes(const Handle(Geom2d_Curve)& line) {
  if (const auto trimmed = Handle(Geom2d_TrimmedCurve)::DownCast(line)) {
    return writes(trimmed->BasisCurve());
  }
  return line->IsKind(STANDARD_TYPE(Geom2d_Line)) || line->IsKind(STANDARD_TYPE(Geom2d_Conic)) ||
         line->IsKind(STANDARD_TYPE(Geom2d_BSplineCurve)) ||
         line->IsKind(STANDARD_TYPE(Geom2d_BezierCurve));
}

// Whether `GeomToStep_MakeSurface` has a word for `surface`.
bool writes(const Handle(Geom_Surface)& surface) {
  if (const auto trimmed = Handle(Geom_RectangularTrimmedSurface)::DownCast(surface)) {
    return writes(trimmed->BasisSurface());
  }
  if (const auto offset = Handle(Geom_OffsetSurface)::DownCast(surface)) {
    return writes(offset->BasisSurface());
  }
  if (const auto swept = Handle(Geom_SweptSurface)::DownCast(surface)) {
    return writes(swept->BasisCurve());
  }
  return surface->IsKind(STANDARD_TYPE(Geom_ElementarySurface)) ||
         surface->IsKind(STANDARD_TYPE(Geom_BSplineSurface)) ||
         surface->IsKind(STANDARD_TYPE(Geom_BezierSurface));
}

[[noreturn]] void too_far(const char* what, double off) {
  char text[200];
  std::snprintf(text, sizeof text,
                "a STEP file has no word for %s of this shape, and the spline in its place stays "
                "%.6f mm away from it (at most %.4f mm are allowed)",
                what, off, kWithin);
  throw std::runtime_error(text);
}

// The parameters a curve and its spline are compared at: `inside` in every piece between two of
// `ends`, and the ends themselves.
std::vector<double> compared_at(std::set<double> ends, double first, double last, int inside) {
  ends.insert(first);
  ends.insert(last);
  std::vector<double> at;
  double from = first;
  for (const double to : ends) {
    if (to < first || to > last) {
      continue;
    }
    for (int k = 1; k <= inside; ++k) {
      at.push_back(from + (to - from) * k / (inside + 1));
    }
    at.push_back(to);
    from = to;
  }
  return at;
}

template <class Intervals>
void add_intervals(std::set<double>& ends, int count, Intervals intervals) {
  TColStd_Array1OfReal at(1, count + 1);
  intervals(at);
  ends.insert(at.begin(), at.end());
}

double farthest(const GeomAdaptor_Curve& curve, const Geom_BSplineCurve& spline) {
  std::set<double> ends;
  for (int k = 1; k <= spline.NbKnots(); ++k) {
    ends.insert(spline.Knot(k));
  }
  add_intervals(ends, curve.NbIntervals(GeomAbs_C2),
                [&](TColStd_Array1OfReal& at) { curve.Intervals(at, GeomAbs_C2); });
  double off = 0.0;
  for (const double t : compared_at(ends, curve.FirstParameter(), curve.LastParameter(), 11)) {
    off = std::max(off, curve.Value(t).Distance(spline.Value(t)));
  }
  return off;
}

double farthest(const GeomAdaptor_Surface& surface, const Geom_BSplineSurface& spline) {
  std::set<double> u, v;
  for (int k = 1; k <= spline.NbUKnots(); ++k) {
    u.insert(spline.UKnot(k));
  }
  for (int k = 1; k <= spline.NbVKnots(); ++k) {
    v.insert(spline.VKnot(k));
  }
  add_intervals(u, surface.NbUIntervals(GeomAbs_C2),
                [&](TColStd_Array1OfReal& at) { surface.UIntervals(at, GeomAbs_C2); });
  add_intervals(v, surface.NbVIntervals(GeomAbs_C2),
                [&](TColStd_Array1OfReal& at) { surface.VIntervals(at, GeomAbs_C2); });
  const auto us = compared_at(u, surface.FirstUParameter(), surface.LastUParameter(), 4);
  const auto vs = compared_at(v, surface.FirstVParameter(), surface.LastVParameter(), 4);
  double off = 0.0;
  for (const double a : us) {
    for (const double b : vs) {
      off = std::max(off, surface.Value(a, b).Distance(spline.Value(a, b)));
    }
  }
  return off;
}

struct SplinedSurface {
  Handle(Geom_Surface) surface;
  double off = 0.0;
};

// `surface` over the parameters of a face, on splines. One that is swept from a curve stays swept,
// from the spline of it, and lies as far off as that.
SplinedSurface on_splines(const Handle(Geom_Surface)& surface, double u0, double u1, double v0,
                          double v1) {
  if (const auto trimmed = Handle(Geom_RectangularTrimmedSurface)::DownCast(surface)) {
    return on_splines(trimmed->BasisSurface(), u0, u1, v0, v1);
  }
  if (const auto extruded = Handle(Geom_SurfaceOfLinearExtrusion)::DownCast(surface)) {
    const Splined basis = spline_of(extruded->BasisCurve(), u0, u1);
    return {new Geom_SurfaceOfLinearExtrusion(basis.curve, extruded->Direction()), basis.off};
  }
  if (const auto turned = Handle(Geom_SurfaceOfRevolution)::DownCast(surface)) {
    const Splined basis = spline_of(turned->BasisCurve(), v0, v1);
    return {new Geom_SurfaceOfRevolution(basis.curve, turned->Axis()), basis.off};
  }
  double a, b, c, d;
  surface->Bounds(a, b, c, d);
  if (!surface->IsUPeriodic()) {
    u0 = std::max(u0, a);
    u1 = std::min(u1, b);
  }
  if (!surface->IsVPeriodic()) {
    v0 = std::max(v0, c);
    v1 = std::min(v1, d);
  }
  const Handle(GeomAdaptor_Surface) part = new GeomAdaptor_Surface(surface, u0, u1, v0, v1);
  const int pieces = part->NbUIntervals(GeomAbs_C2) * part->NbVIntervals(GeomAbs_C2);
  SplinedSurface best{nullptr, INFINITY};
  for (const GeomAbs_Shape smooth : {GeomAbs_C1, GeomAbs_C0}) {
    GeomConvert_ApproxSurface made(part, kAsked, smooth, smooth, 8, 8, 200 + 8 * pieces, 1);
    if (!made.HasResult()) {
      continue;
    }
    const double off = farthest(*part, *made.Surface());
    if (off < best.off) {
      best = {made.Surface(), off};
    }
    if (best.off <= kGood) {
      break;
    }
  }
  if (!(best.off <= kWithin)) {
    too_far("a surface", best.off);
  }
  return best;
}

// Whether the lines of `edge` on its faces are written, and the surfaces they lie on.
bool writes_lines_of(const TopoDS_Edge& edge) {
  const Handle(BRep_TEdge) held = Handle(BRep_TEdge)::DownCast(edge.TShape());
  for (BRep_ListIteratorOfListOfCurveRepresentation it(held->Curves()); it.More(); it.Next()) {
    const Handle(BRep_CurveRepresentation)& line = it.Value();
    if (line->IsCurveOnSurface() &&
        (!writes(line->Surface()) || !writes(line->PCurve()) ||
         (line->IsCurveOnClosedSurface() && !writes(line->PCurve2())))) {
      return false;
    }
  }
  return true;
}

bool is_plane(const Handle(Geom_Surface)& surface) {
  if (const auto trimmed = Handle(Geom_RectangularTrimmedSurface)::DownCast(surface)) {
    return is_plane(trimmed->BasisSurface());
  }
  return surface->IsKind(STANDARD_TYPE(Geom_Plane));
}

// Puts splines in the place of what the writer has no word for, and leaves the rest alone.
class OnSplines : public BRepTools_Modification {
 public:
  Standard_Boolean NewSurface(const TopoDS_Face& face, Handle(Geom_Surface)& surface,
                              TopLoc_Location& at, Standard_Real& tolerance,
                              Standard_Boolean& turn_wires, Standard_Boolean& turn_face) override {
    surface = BRep_Tool::Surface(face, at);
    if (surface.IsNull() || writes(surface)) {
      return Standard_False;
    }
    double u0, u1, v0, v1;
    BRepTools::UVBounds(face, u0, u1, v0, v1);
    const SplinedSurface made = on_splines(surface, u0, u1, v0, v1);
    surface = made.surface;
    tolerance = BRep_Tool::Tolerance(face) + made.off;
    turn_wires = Standard_False;
    turn_face = Standard_False;
    return Standard_True;
  }

  // An edge is made anew also where only a line of it on a face is: the new line would be added to
  // the edge of the shape itself.
  Standard_Boolean NewCurve(const TopoDS_Edge& edge, Handle(Geom_Curve)& curve,
                            TopLoc_Location& at, Standard_Real& tolerance) override {
    double first, last;
    curve = BRep_Tool::Curve(edge, at, first, last);
    const bool written = curve.IsNull() || writes(curve);
    if (written && writes_lines_of(edge)) {
      return Standard_False;
    }
    tolerance = BRep_Tool::Tolerance(edge) + kAsked;
    if (!written) {
      const Splined made = spline_of(curve, first, last);
      curve = made.curve;
      tolerance = BRep_Tool::Tolerance(edge) + std::max(made.off, kAsked);
    } else if (!curve.IsNull()) {
      curve = Handle(Geom_Curve)::DownCast(curve->Copy());
    }
    return Standard_True;
  }

  Standard_Boolean NewPoint(const TopoDS_Vertex&, gp_Pnt&, Standard_Real&) override {
    return Standard_False;
  }

  Standard_Boolean NewCurve2d(const TopoDS_Edge& edge, const TopoDS_Face& face,
                              const TopoDS_Edge& new_edge, const TopoDS_Face&,
                              Handle(Geom2d_Curve)& line, Standard_Real& tolerance) override {
    TopLoc_Location at;
    const Handle(Geom_Surface)& surface = BRep_Tool::Surface(face, at);
    if (surface.IsNull() || (writes(surface) && edge.IsSame(new_edge))) {
      return Standard_False;
    }
    // On a plane the kernel works a line out where the edge has none: from its curve, which is
    // written. That is where the offset lines are, below and above an extruded offset.
    double first, last;
    Standard_Boolean stored = Standard_False;
    line = BRep_Tool::CurveOnSurface(edge, face, first, last, &stored);
    if (line.IsNull() || !stored || (!writes(line) && is_plane(surface))) {
      return Standard_False;
    }
    line = Handle(Geom2d_Curve)::DownCast(line->Copy());
    tolerance = BRep_Tool::Tolerance(edge);
    return Standard_True;
  }

  Standard_Boolean NewParameter(const TopoDS_Vertex&, const TopoDS_Edge&, Standard_Real&,
                                Standard_Real&) override {
    return Standard_False;
  }

  GeomAbs_Shape Continuity(const TopoDS_Edge& edge, const TopoDS_Face& one,
                           const TopoDS_Face& other, const TopoDS_Edge&, const TopoDS_Face&,
                           const TopoDS_Face&) override {
    return BRep_Tool::Continuity(edge, one, other);
  }
};

bool writes_all_of(const TopoDS_Shape& shape) {
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
    TopLoc_Location at;
    const Handle(Geom_Surface)& surface = BRep_Tool::Surface(TopoDS::Face(ex.Current()), at);
    if (!surface.IsNull() && !writes(surface)) {
      return false;
    }
  }
  for (TopExp_Explorer ex(shape, TopAbs_EDGE); ex.More(); ex.Next()) {
    const TopoDS_Edge& edge = TopoDS::Edge(ex.Current());
    TopLoc_Location at;
    double first, last;
    const Handle(Geom_Curve)& curve = BRep_Tool::Curve(edge, at, first, last);
    if ((!curve.IsNull() && !writes(curve)) || !writes_lines_of(edge)) {
      return false;
    }
  }
  return true;
}

}  // namespace

Splined spline_of(const Handle(Geom_Curve)& curve, double first, double last) {
  if (!curve->IsPeriodic()) {
    first = std::max(first, curve->FirstParameter());
    last = std::min(last, curve->LastParameter());
  }
  const Handle(GeomAdaptor_Curve) part = new GeomAdaptor_Curve(curve, first, last);
  // The offset of a curve is one step less smooth than the curve, and an approximation that asks for
  // more than there is misses it at every joint.
  const int pieces = part->NbIntervals(GeomAbs_C2);
  struct Try {
    GeomAbs_Shape smooth;
    int segments;
  };
  Splined best{nullptr, INFINITY};
  for (const Try t : {Try{GeomAbs_C2, 200}, Try{GeomAbs_C1, 200 + 8 * pieces},
                      Try{GeomAbs_C0, 200 + 8 * pieces}}) {
    GeomConvert_ApproxCurve made(part, kAsked, t.smooth, t.segments, 8);
    if (!made.HasResult()) {
      continue;
    }
    const double off = farthest(*part, *made.Curve());
    if (off < best.off) {
      best = {made.Curve(), off};
    }
    if (best.off <= kGood) {
      break;
    }
  }
  if (!(best.off <= kWithin)) {
    too_far("a curve", best.off);
  }
  return best;
}

// Counted like the file is (`datum_core::step_count`): a solid of triangles only is written without
// its shells, and a face of them has no outline.
//
// What bounds nothing is no part of the count, and the kernel leaves it out by design. Where a
// cylinder touches a face from within, a boolean draws the line of contact into the face: an outline
// of an INTERNAL edge, with the face on both sides of it. (A shell or a face can be INTERNAL too.)
rust::Vec<std::uint64_t> OcctCtx::step_contents(std::size_t h) const {
  const TopoDS_Shape& shape = at(h);
  std::uint64_t solids = 0, shells = 0, faces = 0, outlines = 0;
  const auto bounds = [](const TopoDS_Shape& s) {
    return s.Orientation() == TopAbs_FORWARD || s.Orientation() == TopAbs_REVERSED;
  };
  const auto has_surface = [](const TopoDS_Shape& face) {
    return BRep_Tool::IsGeometric(TopoDS::Face(face));
  };
  const auto has = [](const TopoDS_Shape& s, TopAbs_ShapeEnum kind, const auto& such) {
    TopExp_Explorer it(s, kind);
    while (it.More() && !such(it.Current())) {
      it.Next();
    }
    return it.More();
  };
  for (TopExp_Explorer solid(shape, TopAbs_SOLID); solid.More(); solid.Next()) {
    ++solids;
    if (has(solid.Current(), TopAbs_FACE, has_surface)) {
      for (TopExp_Explorer it(solid.Current(), TopAbs_SHELL); it.More(); it.Next()) {
        shells += has(it.Current(), TopAbs_FACE, bounds) ? 1 : 0;
      }
    }
  }
  const auto edge_bounds = [&](const TopoDS_Shape& edge) {
    return bounds(edge) && !BRep_Tool::Degenerated(TopoDS::Edge(edge));
  };
  for (TopExp_Explorer face(shape, TopAbs_FACE); face.More(); face.Next()) {
    if (!bounds(face.Current())) {
      continue;
    }
    ++faces;
    if (has_surface(face.Current())) {
      for (TopExp_Explorer it(face.Current(), TopAbs_WIRE); it.More(); it.Next()) {
        outlines += has(it.Current(), TopAbs_EDGE, edge_bounds) ? 1 : 0;
      }
    }
  }
  rust::Vec<std::uint64_t> out;
  for (const std::uint64_t n : {solids, shells, faces, outlines}) {
    out.push_back(n);
  }
  return out;
}

TopoDS_Shape StepShapes::writable(const TopoDS_Shape& shape) {
  if (shape.IsNull() || writes_all_of(shape)) {
    return shape;
  }
  TopoDS_Shape known;
  if (made_.Find(shape.Located(TopLoc_Location()), known)) {
    return known.Located(shape.Location()).Oriented(shape.Orientation());
  }
  BRepTools_Modifier modifier;
  return ShapeCustom::ApplyModifier(shape, new OnSplines, made_, modifier);
}

}  // namespace datum_occt
