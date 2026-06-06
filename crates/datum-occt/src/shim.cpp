// Implementation of the OCCT shim. See shim.h.
//
// Every public method wraps its OCCT calls in a try/catch that turns a
// Standard_Failure into a std::runtime_error, so cxx surfaces it as a Rust Err.
// Input dimensions are validated *before* calling OCCT (OCCT would otherwise
// throw or, worse, build a degenerate shape), so untrusted parametric input
// can never crash the kernel.

#include "src/shim.h"

#include <cmath>
#include <mutex>
#include <stdexcept>
#include <string>

#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepGProp.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GProp_GProps.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <Message.hxx>
#include <Message_Messenger.hxx>
#include <Message_PrinterOStream.hxx>
#include <OSD.hxx>
#include <Poly_Triangulation.hxx>
#include <Precision.hxx>
#include <STEPControl_StepModelType.hxx>
#include <STEPControl_Writer.hxx>
#include <Standard_Failure.hxx>
#include <StlAPI_Writer.hxx>
#include <TColgp_Array1OfPnt.hxx>
#include <TColgp_HArray1OfPnt.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>

namespace datum_occt {

static std::string to_std(rust::Str s) { return std::string(s.data(), s.size()); }

const TopoDS_Shape& OcctCtx::at(std::size_t h) const {
  if (h >= shapes.size()) {
    throw std::runtime_error("geometry handle out of range");
  }
  return shapes[h];
}

std::size_t OcctCtx::cylinder(double diameter, double height) {
  try {
    // `!(x > 0.0)` rejects NaN and non-positive values, but +Infinity passes it
    // (Infinity > 0 is true) and would make OCCT build a radius-Infinity solid
    // that hangs later booleans/measurements. Require explicit finiteness.
    if (!std::isfinite(diameter) || !std::isfinite(height) || diameter <= 0.0 ||
        height <= 0.0) {
      throw std::runtime_error(
          "cylinder: diameter and height must be positive and finite");
    }
    gp_Ax2 axis(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0));
    TopoDS_Shape s =
        BRepPrimAPI_MakeCylinder(axis, diameter / 2.0, height).Shape();
    shapes.push_back(s);
    return shapes.size() - 1;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT cylinder: ") +
                             e.GetMessageString());
  } catch (...) {
    throw std::runtime_error("OCCT cylinder: unknown C++ exception");
  }
}

std::size_t OcctCtx::box3(double dx, double dy, double dz) {
  try {
    // As in cylinder(): require finiteness so +Infinity cannot slip past a bare
    // `> 0` guard and build a degenerate, kernel-hanging solid.
    if (!std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(dz) ||
        dx <= 0.0 || dy <= 0.0 || dz <= 0.0) {
      throw std::runtime_error("box: all extents must be positive and finite");
    }
    TopoDS_Shape s = BRepPrimAPI_MakeBox(dx, dy, dz).Shape();
    shapes.push_back(s);
    return shapes.size() - 1;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT box: ") + e.GetMessageString());
  } catch (...) {
    throw std::runtime_error("OCCT box: unknown C++ exception");
  }
}

std::size_t OcctCtx::gear_prism(rust::Slice<const double> pts, double height,
                                double twist) {
  try {
    if (pts.size() < 6 || (pts.size() % 2) != 0) {
      throw std::runtime_error(
          "gear_prism: profile needs at least 3 (x, y) points");
    }
    if (!std::isfinite(height) || height <= 0.0 || !std::isfinite(twist)) {
      throw std::runtime_error(
          "gear_prism: height must be positive and finite, twist finite");
    }
    // Build the closed profile polygon as a wire in the z = 0 plane.
    BRepBuilderAPI_MakePolygon poly;
    const std::size_t npts = pts.size() / 2;
    for (std::size_t i = 0; i < npts; ++i) {
      const double x = pts[2 * i];
      const double y = pts[2 * i + 1];
      if (!std::isfinite(x) || !std::isfinite(y)) {
        throw std::runtime_error("gear_prism: non-finite profile point");
      }
      poly.Add(gp_Pnt(x, y, 0.0));
    }
    poly.Close();
    if (!poly.IsDone()) {
      throw std::runtime_error("gear_prism: could not build the profile wire");
    }
    const TopoDS_Wire base = poly.Wire();

    TopoDS_Shape solid;
    if (std::fabs(twist) < 1e-9) {
      // Spur gear: a straight prism of the profile face along +Z.
      BRepBuilderAPI_MakeFace face(base, /*OnlyPlane=*/true);
      if (!face.IsDone()) {
        throw std::runtime_error("gear_prism: could not build the profile face");
      }
      solid =
          BRepPrimAPI_MakePrism(face.Face(), gp_Vec(0.0, 0.0, height)).Shape();
    } else {
      // Helical gear: loft progressively rotated + raised copies of the profile.
      int sections = static_cast<int>(std::ceil(std::fabs(twist) / 0.12));
      if (sections < 2) sections = 2;
      // Bound the loft work: ~one section per 7° of twist is plenty smooth, and a
      // hard cap keeps a large-twist / many-tooth gear from a runaway ThruSections.
      // (The caller also limits the helix angle, so a sane gear stays well under 64.)
      if (sections > 64) sections = 64;
      BRepOffsetAPI_ThruSections loft(/*isSolid=*/Standard_True,
                                      /*ruled=*/Standard_True);
      const gp_Ax1 zaxis(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0));
      for (int i = 0; i <= sections; ++i) {
        const double f = static_cast<double>(i) / static_cast<double>(sections);
        gp_Trsf rot;
        rot.SetRotation(zaxis, twist * f);
        gp_Trsf rise;
        rise.SetTranslation(gp_Vec(0.0, 0.0, height * f));
        const TopoDS_Shape w =
            BRepBuilderAPI_Transform(base, rise * rot, true).Shape();
        loft.AddWire(TopoDS::Wire(w));
      }
      loft.Build();
      if (!loft.IsDone()) {
        throw std::runtime_error("gear_prism: helical loft failed");
      }
      solid = loft.Shape();
    }
    if (solid.IsNull()) {
      throw std::runtime_error("gear_prism: produced a null solid");
    }
    shapes.push_back(solid);
    return shapes.size() - 1;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT gear_prism: ") +
                             e.GetMessageString());
  } catch (const std::exception& e) {
    // Preserve gear_prism's own validation messages (a std::runtime_error is not a
    // Standard_Failure, so without this it would be masked as "unknown").
    throw std::runtime_error(std::string("gear_prism: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT gear_prism: unknown C++ exception");
  }
}

// --- Sketch opcode decode (M9b) ----------------------------------------------
//
// The flat-f64 opcode stream mirrors `datum_core::sketch::Sketch::encode()`. Stable
// wire values (hard-coded here AND in sketch.rs `pub mod opcode`; do NOT renumber):
namespace {
constexpr double OP_START = 0.0;
constexpr double OP_LINE = 1.0;
constexpr double OP_ARC = 2.0;
constexpr double OP_SPLINE = 3.0;
constexpr double OP_CIRCLE = 4.0;
constexpr double OP_CLOSE = 5.0;

// Embed a sketch (u, v) point into 3D per the plane convention. plane 0 = XY
// (extrude/loft: u->X, v->Y, Z=0); plane 1 = XZ (revolve: u->X = radius, v->Z,
// Y=0). Any other plane is rejected by the caller before this is reached.
gp_Pnt embed(double u, double v, int plane) {
  if (plane == 1) {
    return gp_Pnt(u, 0.0, v); // XZ: radius along +X, height along +Z
  }
  return gp_Pnt(u, v, 0.0); // XY (default)
}

// Require a finite double; throw a clean message otherwise (never let a NaN/Inf
// reach OCCT — it can build a degenerate shape that FAULTS later).
double finite_or_throw(double x, const char* what) {
  if (!std::isfinite(x)) {
    throw std::runtime_error(std::string("sketch wire: non-finite ") + what);
  }
  return x;
}
} // namespace

// Build an EXACT b-rep wire from the opcode stream. See the namespace constants
// above for the format. Every guard from the M9b spec is enforced here; on any
// problem it throws a std::runtime_error (turned into a Rust Err by the callers'
// three-tier catch). `plane` selects the embedding.
static TopoDS_Wire build_wire(rust::Slice<const double> ops, int plane) {
  if (plane != 0 && plane != 1) {
    throw std::runtime_error("sketch wire: unknown embedding plane");
  }
  const std::size_t n = ops.size();
  if (n < 1) {
    throw std::runtime_error("sketch wire: empty opcode stream");
  }

  // A CIRCLE stream is EXACTLY [CIRCLE, cx, cy, r] (4 doubles, NO CLOSE): one
  // closed gp_Circ edge, no spurious closing line.
  if (ops[0] == OP_CIRCLE) {
    if (n != 4) {
      throw std::runtime_error(
          "sketch wire: a circle stream must be exactly [CIRCLE, cx, cy, r]");
    }
    const double cx = finite_or_throw(ops[1], "circle centre x");
    const double cy = finite_or_throw(ops[2], "circle centre y");
    const double r = finite_or_throw(ops[3], "circle radius");
    if (r <= 0.0) {
      throw std::runtime_error("sketch wire: circle radius must be positive");
    }
    // The circle's axis normal is +Z in XY, +Y in XZ (so the disc faces the
    // sweep/revolve direction consistently with the embedded points).
    const gp_Pnt center = embed(cx, cy, plane);
    const gp_Dir normal =
        (plane == 1) ? gp_Dir(0.0, 1.0, 0.0) : gp_Dir(0.0, 0.0, 1.0);
    const gp_Circ circ(gp_Ax2(center, normal), r);
    BRepBuilderAPI_MakeEdge mk(circ);
    if (!mk.IsDone()) {
      throw std::runtime_error("sketch wire: could not build the circle edge");
    }
    BRepBuilderAPI_MakeWire mkw(mk.Edge());
    if (!mkw.IsDone()) {
      throw std::runtime_error("sketch wire: could not build the circle wire");
    }
    return mkw.Wire();
  }

  // Otherwise it is a PATH stream: [START, x, y, (seg)*, CLOSE].
  if (ops[0] != OP_START) {
    throw std::runtime_error("sketch wire: a path must begin with START");
  }
  if (n < 3) {
    throw std::runtime_error("sketch wire: a path needs a START point");
  }

  BRepBuilderAPI_MakeWire mkw;
  std::size_t i = 0;
  // Read START point.
  const double sx = finite_or_throw(ops[1], "start x");
  const double sy = finite_or_throw(ops[2], "start y");
  const gp_Pnt start = embed(sx, sy, plane);
  gp_Pnt cur = start;
  i = 3;

  bool closed = false;
  while (i < n) {
    const double op = ops[i];
    if (op == OP_LINE) {
      if (i + 3 > n) {
        throw std::runtime_error("sketch wire: truncated LINE opcode");
      }
      const double x = finite_or_throw(ops[i + 1], "line x");
      const double y = finite_or_throw(ops[i + 2], "line y");
      const gp_Pnt next = embed(x, y, plane);
      BRepBuilderAPI_MakeEdge mke(cur, next);
      if (mke.IsDone()) {
        mkw.Add(mke.Edge());
      } else if (cur.Distance(next) > Precision::Confusion()) {
        throw std::runtime_error("sketch wire: degenerate LINE edge");
      }
      cur = next;
      i += 3;
    } else if (op == OP_ARC) {
      if (i + 5 > n) {
        throw std::runtime_error("sketch wire: truncated ARC opcode");
      }
      const double mx = finite_or_throw(ops[i + 1], "arc mid x");
      const double my = finite_or_throw(ops[i + 2], "arc mid y");
      const double ex = finite_or_throw(ops[i + 3], "arc end x");
      const double ey = finite_or_throw(ops[i + 4], "arc end y");
      const gp_Pnt mid = embed(mx, my, plane);
      const gp_Pnt end = embed(ex, ey, plane);
      // 3-point arc through cur -> mid -> end. GC_MakeArcOfCircle FAILS (not
      // throws) on collinear points; fall back to a straight edge to end (the
      // language layer already hard-rejects collinear arcs — belt + suspenders).
      GC_MakeArcOfCircle mkarc(cur, mid, end);
      if (mkarc.IsDone()) {
        BRepBuilderAPI_MakeEdge mke(mkarc.Value());
        if (!mke.IsDone()) {
          throw std::runtime_error("sketch wire: could not build the arc edge");
        }
        mkw.Add(mke.Edge());
      } else {
        BRepBuilderAPI_MakeEdge mke(cur, end);
        if (mke.IsDone()) {
          mkw.Add(mke.Edge());
        } else if (cur.Distance(end) > Precision::Confusion()) {
          throw std::runtime_error("sketch wire: degenerate ARC fallback edge");
        }
      }
      cur = end;
      i += 5;
    } else if (op == OP_SPLINE) {
      if (i + 2 > n) {
        throw std::runtime_error("sketch wire: truncated SPLINE header");
      }
      const double cnt_d = ops[i + 1];
      if (!std::isfinite(cnt_d) || cnt_d < 1.0) {
        throw std::runtime_error("sketch wire: SPLINE needs >= 1 point");
      }
      const std::size_t cnt = static_cast<std::size_t>(cnt_d);
      // Header + cnt*(x,y) must not run past the buffer. OVERFLOW-SAFE divide form:
      // the naive `i + 2 + cnt * 2 > n` overflows when cnt is huge (cnt * 2 wraps to
      // a small size_t and bypasses the guard, then the loop reads out of bounds and
      // FAULTS past the FFI). `n - i - 2` is safe because the opcode read above
      // already ensured `i + 2 <= n`.
      if (cnt > (n - i - 2) / 2) {
        throw std::runtime_error("sketch wire: SPLINE point count runs past the buffer");
      }
      // Collect points: prepend the current point, then each (x, y), DEDUPING
      // consecutive points within Precision::Confusion (GeomAPI_Interpolate
      // THROWS on coincident points). Hot index sites use .at() so any slip past the
      // bounds check above is a catchable C++ exception, never a release-mode OOB
      // deref (SIGSEGV).
      std::vector<gp_Pnt> pts;
      pts.push_back(cur);
      for (std::size_t k = 0; k < cnt; ++k) {
        const double x = finite_or_throw(ops.at(i + 2 + 2 * k), "spline x");
        const double y = finite_or_throw(ops.at(i + 2 + 2 * k + 1), "spline y");
        const gp_Pnt p = embed(x, y, plane);
        if (p.Distance(pts.back()) > Precision::Confusion()) {
          pts.push_back(p);
        }
      }
      const gp_Pnt spline_end = embed(
          finite_or_throw(ops.at(i + 2 + 2 * (cnt - 1)), "spline end x"),
          finite_or_throw(ops.at(i + 2 + 2 * (cnt - 1) + 1), "spline end y"), plane);
      if (pts.size() >= 3) {
        Handle(TColgp_HArray1OfPnt) harr =
            new TColgp_HArray1OfPnt(1, static_cast<Standard_Integer>(pts.size()));
        for (std::size_t k = 0; k < pts.size(); ++k) {
          harr->SetValue(static_cast<Standard_Integer>(k + 1), pts[k]);
        }
        GeomAPI_Interpolate interp(harr, /*PeriodicFlag=*/Standard_False,
                                   Precision::Confusion());
        interp.Perform();
        if (!interp.IsDone()) {
          throw std::runtime_error("sketch wire: spline interpolation failed");
        }
        BRepBuilderAPI_MakeEdge mke(interp.Curve());
        if (!mke.IsDone()) {
          throw std::runtime_error("sketch wire: could not build the spline edge");
        }
        mkw.Add(mke.Edge());
      } else {
        // < 2 distinct points beyond the start: a straight line to the end.
        BRepBuilderAPI_MakeEdge mke(cur, spline_end);
        if (mke.IsDone()) {
          mkw.Add(mke.Edge());
        } else if (cur.Distance(spline_end) > Precision::Confusion()) {
          throw std::runtime_error("sketch wire: degenerate SPLINE fallback edge");
        }
      }
      cur = spline_end;
      i += 2 + cnt * 2;
    } else if (op == OP_CLOSE) {
      if (i + 1 != n) {
        throw std::runtime_error("sketch wire: CLOSE must be the final opcode");
      }
      // Auto-close: a line from the last point back to the start, IF they differ.
      if (cur.Distance(start) > Precision::Confusion()) {
        BRepBuilderAPI_MakeEdge mke(cur, start);
        if (!mke.IsDone()) {
          throw std::runtime_error("sketch wire: could not build the closing edge");
        }
        mkw.Add(mke.Edge());
      }
      closed = true;
      i += 1;
    } else {
      throw std::runtime_error("sketch wire: unknown opcode in stream");
    }
  }
  if (!closed) {
    throw std::runtime_error("sketch wire: a path stream must end in CLOSE");
  }
  // A non-contiguous / self-intersecting wire FAILS (does not throw) — reject it.
  if (!mkw.IsDone()) {
    throw std::runtime_error(
        "sketch wire: the profile does not form a single contiguous closed loop");
  }
  return mkw.Wire();
}

std::size_t OcctCtx::extrude(rust::Slice<const double> ops, int plane,
                             double height, double twist) {
  try {
    if (!std::isfinite(height) || height <= 0.0 || !std::isfinite(twist)) {
      throw std::runtime_error(
          "extrude: height must be positive and finite, twist finite");
    }
    const TopoDS_Wire base = build_wire(ops, plane);
    BRepBuilderAPI_MakeFace mkface(base, /*OnlyPlane=*/true);
    if (!mkface.IsDone()) {
      throw std::runtime_error("extrude: could not build the profile face");
    }
    const TopoDS_Face face = mkface.Face();

    TopoDS_Shape solid;
    if (std::fabs(twist) < 1e-9) {
      // Straight prism along +Z.
      solid = BRepPrimAPI_MakePrism(face, gp_Vec(0.0, 0.0, height)).Shape();
    } else {
      // Twisted prism: loft progressively rotated + raised copies of the WIRE
      // about +Z (the same helical path the gear loft uses).
      int sections = static_cast<int>(std::ceil(std::fabs(twist) / 0.12));
      if (sections < 2) sections = 2;
      if (sections > 64) sections = 64;
      BRepOffsetAPI_ThruSections loft(/*isSolid=*/Standard_True,
                                      /*ruled=*/Standard_True);
      const gp_Ax1 zaxis(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0));
      for (int s = 0; s <= sections; ++s) {
        const double f = static_cast<double>(s) / static_cast<double>(sections);
        gp_Trsf rot;
        rot.SetRotation(zaxis, twist * f);
        gp_Trsf rise;
        rise.SetTranslation(gp_Vec(0.0, 0.0, height * f));
        const TopoDS_Shape w =
            BRepBuilderAPI_Transform(base, rise * rot, true).Shape();
        loft.AddWire(TopoDS::Wire(w));
      }
      loft.Build();
      if (!loft.IsDone()) {
        throw std::runtime_error("extrude: twisted loft failed");
      }
      solid = loft.Shape();
    }
    if (solid.IsNull()) {
      throw std::runtime_error("extrude: produced a null solid");
    }
    shapes.push_back(solid);
    return shapes.size() - 1;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT extrude: ") + e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("extrude: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT extrude: unknown C++ exception");
  }
}

std::size_t OcctCtx::revolve(rust::Slice<const double> ops, int plane,
                             double angle) {
  try {
    if (!std::isfinite(angle) || angle <= 0.0) {
      throw std::runtime_error("revolve: angle must be positive and finite");
    }
    const TopoDS_Wire base = build_wire(ops, plane);
    BRepBuilderAPI_MakeFace mkface(base, /*OnlyPlane=*/true);
    if (!mkface.IsDone()) {
      throw std::runtime_error("revolve: could not build the profile face");
    }
    const gp_Ax1 axis(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0));
    BRepPrimAPI_MakeRevol mkrev(mkface.Face(), axis, angle);
    if (!mkrev.IsDone()) {
      throw std::runtime_error("revolve: revolution failed");
    }
    const TopoDS_Shape solid = mkrev.Shape();
    if (solid.IsNull()) {
      throw std::runtime_error("revolve: produced a null solid");
    }
    // Post-build validity check: catches the exact-spline-dips-below-axis case the
    // tessellated guard could miss (a self-intersecting solid of revolution).
    BRepCheck_Analyzer analyzer(solid);
    if (!analyzer.IsValid()) {
      throw std::runtime_error(
          "revolve: the swept solid is invalid (the profile likely crosses the "
          "axis of revolution)");
    }
    shapes.push_back(solid);
    return shapes.size() - 1;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT revolve: ") + e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("revolve: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT revolve: unknown C++ exception");
  }
}

std::size_t OcctCtx::loft(rust::Slice<const double> ops_concat,
                          rust::Slice<const std::size_t> lengths,
                          rust::Slice<const double> zs) {
  try {
    if (lengths.size() < 2) {
      throw std::runtime_error("loft: needs at least 2 sections");
    }
    if (zs.size() != lengths.size()) {
      throw std::runtime_error("loft: zs and lengths must have equal length");
    }
    BRepOffsetAPI_ThruSections loft(/*isSolid=*/Standard_True,
                                    /*ruled=*/Standard_False);
    std::size_t offset = 0;
    for (std::size_t s = 0; s < lengths.size(); ++s) {
      const std::size_t len = lengths[s];
      // OVERFLOW-SAFE subtraction form: the naive `offset + len > size()` could wrap
      // for a huge `len`. `offset <= ops_concat.size()` holds by induction (offset
      // only ever advances by a previously-validated len), so `size() - offset` is
      // safe and never wraps.
      if (len > ops_concat.size() - offset) {
        throw std::runtime_error("loft: a section stream runs past the buffer");
      }
      const double z = zs[s];
      if (!std::isfinite(z)) {
        throw std::runtime_error("loft: a section z is non-finite");
      }
      // The sub-stream for this section. rust::Slice has no constructor here, so
      // copy the section's doubles into a local vector and view it as a slice.
      std::vector<double> sub(ops_concat.data() + offset,
                              ops_concat.data() + offset + len);
      rust::Slice<const double> sub_slice(sub.data(), sub.size());
      TopoDS_Wire wire = build_wire(sub_slice, /*plane=*/0); // XY
      // Translate the wire to its z-height.
      if (std::fabs(z) > 0.0) {
        gp_Trsf rise;
        rise.SetTranslation(gp_Vec(0.0, 0.0, z));
        const TopoDS_Shape w = BRepBuilderAPI_Transform(wire, rise, true).Shape();
        wire = TopoDS::Wire(w);
      }
      loft.AddWire(wire);
      offset += len;
    }
    loft.Build();
    if (!loft.IsDone()) {
      throw std::runtime_error("loft: ThruSections build failed");
    }
    const TopoDS_Shape solid = loft.Shape();
    if (solid.IsNull()) {
      throw std::runtime_error("loft: produced a null solid");
    }
    shapes.push_back(solid);
    return shapes.size() - 1;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT loft: ") + e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("loft: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT loft: unknown C++ exception");
  }
}

std::size_t OcctCtx::cut(std::size_t a, std::size_t b) {
  try {
    // Mirror the M9b sketch-op discipline: construct the algo as a named local,
    // explicitly Build(), check IsDone(), and reject a null result BEFORE it can
    // cross the FFI. A degenerate/empty boolean otherwise hands Rust a bad shape
    // that FAULTS in a later measurement (SIGSEGV past the FFI).
    BRepAlgoAPI_Cut algo(at(a), at(b));
    algo.Build();
    if (!algo.IsDone()) {
      throw std::runtime_error("cut: boolean did not complete (IsDone false)");
    }
    const TopoDS_Shape& s = algo.Shape();
    if (s.IsNull()) {
      throw std::runtime_error("cut: produced a null shape");
    }
    shapes.push_back(s);
    return shapes.size() - 1;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT cut: ") + e.GetMessageString());
  } catch (const std::exception& e) {
    // Preserve cut's own validation messages (a std::runtime_error is not a
    // Standard_Failure, so without this it would be masked as "unknown").
    throw std::runtime_error(std::string("cut: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT cut: unknown C++ exception");
  }
}

std::size_t OcctCtx::fuse(std::size_t a, std::size_t b) {
  try {
    // Same discipline as cut(): named algo, explicit Build(), IsDone()/IsNull
    // guards before the result crosses the FFI.
    BRepAlgoAPI_Fuse algo(at(a), at(b));
    algo.Build();
    if (!algo.IsDone()) {
      throw std::runtime_error("fuse: boolean did not complete (IsDone false)");
    }
    const TopoDS_Shape& s = algo.Shape();
    if (s.IsNull()) {
      throw std::runtime_error("fuse: produced a null shape");
    }
    shapes.push_back(s);
    return shapes.size() - 1;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT fuse: ") + e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("fuse: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT fuse: unknown C++ exception");
  }
}

std::size_t OcctCtx::translate(std::size_t h, double dx, double dy, double dz) {
  try {
    // A non-finite offset would position the shape at a NaN/Infinity coordinate;
    // OCCT builds it without complaint, but a later BRepExtrema/boolean on that
    // shape FAULTS (SIGSEGV) deep inside the kernel — an OS signal that bypasses
    // every C++ catch. Reject it here, before it reaches OCCT, so it surfaces as
    // a clean Err instead of killing the process.
    if (!std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(dz)) {
      throw std::runtime_error("translate: offset must be finite");
    }
    gp_Trsf t;
    t.SetTranslation(gp_Vec(dx, dy, dz));
    // copy = true so the original shape in the arena is untouched.
    TopoDS_Shape s = BRepBuilderAPI_Transform(at(h), t, true).Shape();
    shapes.push_back(s);
    return shapes.size() - 1;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT translate: ") +
                             e.GetMessageString());
  } catch (...) {
    throw std::runtime_error("OCCT translate: unknown C++ exception");
  }
}

std::size_t OcctCtx::rotate_z(std::size_t h, double angle) {
  try {
    if (!std::isfinite(angle)) {
      throw std::runtime_error("rotate_z: angle must be finite");
    }
    gp_Trsf t;
    t.SetRotation(gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0)), angle);
    TopoDS_Shape s = BRepBuilderAPI_Transform(at(h), t, true).Shape();
    shapes.push_back(s);
    return shapes.size() - 1;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT rotate_z: ") +
                             e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("rotate_z: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT rotate_z: unknown C++ exception");
  }
}

std::size_t OcctCtx::compound(rust::Slice<const std::size_t> parts) {
  try {
    if (parts.empty()) {
      throw std::runtime_error("compound: needs at least one part");
    }
    TopoDS_Compound comp;
    BRep_Builder builder;
    builder.MakeCompound(comp);
    for (std::size_t i = 0; i < parts.size(); ++i) {
      builder.Add(comp, at(parts[i]));
    }
    shapes.push_back(comp);
    return shapes.size() - 1;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT compound: ") +
                             e.GetMessageString());
  } catch (...) {
    throw std::runtime_error("OCCT compound: unknown C++ exception");
  }
}

double OcctCtx::distance(std::size_t a, std::size_t b) {
  try {
    // BRepExtrema_DistShapeShape computes the minimal distance between two
    // shapes; Value() is 0 when they touch or overlap.
    BRepExtrema_DistShapeShape dss(at(a), at(b));
    if (!dss.IsDone()) {
      throw std::runtime_error("distance computation did not converge");
    }
    return dss.Value();
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT distance: ") +
                             e.GetMessageString());
  } catch (...) {
    throw std::runtime_error("OCCT distance: unknown C++ exception");
  }
}

double OcctCtx::common_volume(std::size_t a, std::size_t b) {
  try {
    // Boolean intersection (common part), then measure its volume. A failed or
    // empty intersection has zero volume (no interference).
    BRepAlgoAPI_Common common(at(a), at(b));
    common.Build();
    if (!common.IsDone()) {
      throw std::runtime_error("common (intersection) boolean failed");
    }
    const TopoDS_Shape& result = common.Shape();
    if (result.IsNull()) {
      return 0.0;
    }
    GProp_GProps props;
    BRepGProp::VolumeProperties(result, props);
    double vol = props.Mass();
    // Volume can come back marginally negative on a degenerate/empty result due
    // to orientation; clamp to zero so callers see a clean non-negative measure.
    return vol > 0.0 ? vol : 0.0;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT common_volume: ") +
                             e.GetMessageString());
  } catch (...) {
    throw std::runtime_error("OCCT common_volume: unknown C++ exception");
  }
}

double OcctCtx::volume(std::size_t h) {
  try {
    // Volume of a single solid via the same GProp machinery common_volume uses
    // (BRepGProp::VolumeProperties + GProp_GProps::Mass). A null shape has no
    // volume.
    const TopoDS_Shape& shape = at(h);
    if (shape.IsNull()) {
      return 0.0;
    }
    GProp_GProps props;
    BRepGProp::VolumeProperties(shape, props);
    double vol = props.Mass();
    // Orientation/degeneracy can make the measure come back marginally negative;
    // clamp to a clean non-negative measure (callers expect >= 0). Guard NaN/Inf
    // BEFORE it crosses the FFI as a "successful" non-finite number: a non-finite
    // volume would corrupt the optimizer's mass objective. A non-finite measure is
    // a measurement failure, surfaced as a Rust Err.
    if (!std::isfinite(vol)) {
      throw std::runtime_error("volume: measured a non-finite value");
    }
    return vol > 0.0 ? vol : 0.0;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT volume: ") + e.GetMessageString());
  } catch (...) {
    throw std::runtime_error("OCCT volume: unknown C++ exception");
  }
}

void OcctCtx::write_step(std::size_t h, rust::Str path) {
  try {
    STEPControl_Writer writer;
    if (writer.Transfer(at(h), STEPControl_AsIs) != IFSelect_RetDone) {
      throw std::runtime_error("STEP transfer failed");
    }
    if (writer.Write(to_std(path).c_str()) != IFSelect_RetDone) {
      throw std::runtime_error("STEP write failed");
    }
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT STEP export: ") +
                             e.GetMessageString());
  } catch (...) {
    throw std::runtime_error("OCCT STEP export: unknown C++ exception");
  }
}

std::size_t OcctCtx::write_stl(std::size_t h, rust::Str path, double deflection) {
  try {
    // Require finiteness (a bare `> 0` lets +Infinity through, which makes the
    // mesher misbehave) as well as positivity.
    if (!std::isfinite(deflection) || deflection <= 0.0) {
      throw std::runtime_error("STL: linear deflection must be positive and finite");
    }
    const TopoDS_Shape& shape = at(h);
    // Mesh the shape in place (adds triangulations to its faces).
    BRepMesh_IncrementalMesh mesher(shape, deflection);
    mesher.Perform();
    StlAPI_Writer writer; // ASCII mode by default
    if (!writer.Write(shape, to_std(path).c_str())) {
      throw std::runtime_error("STL write failed");
    }
    // Count triangles across all meshed faces.
    std::size_t triangles = 0;
    for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
      TopLoc_Location loc;
      Handle(Poly_Triangulation) tri =
          BRep_Tool::Triangulation(TopoDS::Face(ex.Current()), loc);
      if (!tri.IsNull()) {
        triangles += static_cast<std::size_t>(tri->NbTriangles());
      }
    }
    return triangles;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT STL export: ") +
                             e.GetMessageString());
  } catch (...) {
    throw std::runtime_error("OCCT STL export: unknown C++ exception");
  }
}

std::unique_ptr<OcctCtx> new_ctx() {
  // OCCT keeps PROCESS-GLOBAL singletons that are not thread-safe to touch
  // concurrently: chiefly `Message::DefaultMessenger()` (mutated below) but also
  // internal allocator/registry state warmed on first use. Rust's test harness
  // runs `#[test]`s on parallel threads, each building its own `OcctBackend` and
  // hence calling `new_ctx()` at once — a data race that intermittently corrupted
  // the messenger's printer list and crashed/failed a run. We serialize context
  // creation under a process-wide mutex so these global touches are never
  // concurrent, and silence OCCT's console chatter exactly ONCE (a thread-safe
  // local static) rather than on every construction.
  static std::mutex ctx_init_mutex;
  std::lock_guard<std::mutex> guard(ctx_init_mutex);

  static const bool messenger_silenced = [] {
    // Silence OCCT's console chatter (e.g. STEP transfer statistics) so the
    // CLI's stdout stays clean and machine-parseable. Done once per process.
    Message::DefaultMessenger()->RemovePrinters(
        STANDARD_TYPE(Message_PrinterOStream));
    // Secondary defense: ask OCCT to route recoverable low-level CPU faults
    // (e.g. SIGFPE on a degenerate arithmetic path inside a boolean/extrema
    // algorithm) through Standard_Failure so the per-method `catch` turns them
    // into a Rust Err instead of an uncatchable signal. Platform-dependent and
    // does NOT cover hangs or hard SIGSEGVs, so input validation (finiteness /
    // positivity, above) remains the authoritative defense. `Standard_False` =
    // do not also set the floating-point exception mask.
    OSD::SetSignal(Standard_False);
    return true;
  }();
  (void)messenger_silenced;

  return std::make_unique<OcctCtx>();
}

} // namespace datum_occt
