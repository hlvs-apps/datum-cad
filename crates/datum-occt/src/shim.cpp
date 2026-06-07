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
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepGProp.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <Message.hxx>
#include <Message_Messenger.hxx>
#include <Message_PrinterOStream.hxx>
#include <OSD.hxx>
#include <Poly_Triangulation.hxx>
#include <STEPControl_StepModelType.hxx>
#include <STEPControl_Writer.hxx>
#include <Standard_Failure.hxx>
#include <StlAPI_Writer.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax2.hxx>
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

std::size_t OcctCtx::revolve(double width, double height, double angle) {
  try {
    // As in cylinder()/box3(): require finiteness so +Infinity cannot slip past a
    // bare `> 0` guard and build a degenerate, kernel-hanging solid. The angle must
    // be in (0, 2*pi]: a non-positive angle revolves nothing, and beyond 2*pi the
    // section would self-overlap (the kernel produces a non-manifold/invalid solid).
    if (!std::isfinite(width) || !std::isfinite(height) || width <= 0.0 ||
        height <= 0.0) {
      throw std::runtime_error(
          "revolve: width and height must be positive and finite");
    }
    if (!std::isfinite(angle) || angle <= 0.0 || angle > 2.0 * M_PI + 1e-9) {
      throw std::runtime_error(
          "revolve: angle must be in (0, 2*pi] and finite");
    }
    // The rectangular section in the X-Z half-plane (y = 0), inner edge on the Z
    // axis: a closed polygon (0,0) -> (width,0) -> (width,height) -> (0,height).
    BRepBuilderAPI_MakePolygon poly;
    poly.Add(gp_Pnt(0.0, 0.0, 0.0));
    poly.Add(gp_Pnt(width, 0.0, 0.0));
    poly.Add(gp_Pnt(width, 0.0, height));
    poly.Add(gp_Pnt(0.0, 0.0, height));
    poly.Close();
    if (!poly.IsDone()) {
      throw std::runtime_error("revolve: could not build the section wire");
    }
    BRepBuilderAPI_MakeFace face(poly.Wire(), /*OnlyPlane=*/true);
    if (!face.IsDone()) {
      throw std::runtime_error("revolve: could not build the section face");
    }
    // Revolve the section about the global Z axis through the origin.
    const gp_Ax1 zaxis(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0));
    BRepPrimAPI_MakeRevol revol(face.Face(), zaxis, angle);
    revol.Build();
    if (!revol.IsDone()) {
      throw std::runtime_error("revolve: revolution failed");
    }
    TopoDS_Shape solid = revol.Shape();
    if (solid.IsNull()) {
      throw std::runtime_error("revolve: produced a null solid");
    }
    shapes.push_back(solid);
    return shapes.size() - 1;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT revolve: ") +
                             e.GetMessageString());
  } catch (const std::exception& e) {
    // Preserve revolve's own validation messages (a std::runtime_error is not a
    // Standard_Failure, so without this it would be masked as "unknown").
    throw std::runtime_error(std::string("revolve: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT revolve: unknown C++ exception");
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

std::size_t OcctCtx::cut(std::size_t a, std::size_t b) {
  try {
    TopoDS_Shape s = BRepAlgoAPI_Cut(at(a), at(b)).Shape();
    shapes.push_back(s);
    return shapes.size() - 1;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT cut: ") + e.GetMessageString());
  } catch (...) {
    throw std::runtime_error("OCCT cut: unknown C++ exception");
  }
}

std::size_t OcctCtx::fuse(std::size_t a, std::size_t b) {
  try {
    TopoDS_Shape s = BRepAlgoAPI_Fuse(at(a), at(b)).Shape();
    shapes.push_back(s);
    return shapes.size() - 1;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT fuse: ") + e.GetMessageString());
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

std::size_t OcctCtx::fillet(std::size_t h, double radius) {
  try {
    // A non-finite radius would make BRepFilletAPI build a degenerate round (or
    // FAULT deep in the kernel); a non-positive radius rounds nothing/inverts.
    // Reject both at the boundary so they surface as a clean Err, never a crash.
    if (!std::isfinite(radius) || radius <= 0.0) {
      throw std::runtime_error("fillet: radius must be positive and finite");
    }
    const TopoDS_Shape& solid = at(h);
    if (solid.IsNull()) {
      throw std::runtime_error("fillet: base solid is null");
    }
    BRepFilletAPI_MakeFillet mk(solid);
    // Add EVERY edge of the solid at the uniform radius.
    std::size_t edges = 0;
    for (TopExp_Explorer ex(solid, TopAbs_EDGE); ex.More(); ex.Next()) {
      mk.Add(radius, TopoDS::Edge(ex.Current()));
      ++edges;
    }
    if (edges == 0) {
      throw std::runtime_error("fillet: the solid has no edges to round");
    }
    mk.Build();
    // REQUIRE success: a radius too large for the smallest edge makes the fillet
    // fail to converge. Surface that as an Err (mapped to E0430 upstream), never a
    // half-built / invalid shape.
    if (!mk.IsDone()) {
      throw std::runtime_error(
          "fillet: the operation failed (the radius is likely too large for the "
          "smallest edge)");
    }
    TopoDS_Shape result = mk.Shape();
    if (result.IsNull()) {
      throw std::runtime_error("fillet: produced a null solid");
    }
    shapes.push_back(result);
    return shapes.size() - 1;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT fillet: ") + e.GetMessageString());
  } catch (const std::exception& e) {
    // Preserve fillet's own validation messages (a std::runtime_error is not a
    // Standard_Failure, so without this it would be masked as "unknown").
    throw std::runtime_error(std::string("fillet: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT fillet: unknown C++ exception");
  }
}

std::size_t OcctCtx::chamfer(std::size_t h, double distance) {
  try {
    // A non-finite distance would make BRepFilletAPI build a degenerate bevel (or
    // FAULT deep in the kernel); a non-positive distance bevels nothing/inverts.
    // Reject both at the boundary so they surface as a clean Err, never a crash.
    if (!std::isfinite(distance) || distance <= 0.0) {
      throw std::runtime_error("chamfer: distance must be positive and finite");
    }
    const TopoDS_Shape& solid = at(h);
    if (solid.IsNull()) {
      throw std::runtime_error("chamfer: base solid is null");
    }
    BRepFilletAPI_MakeChamfer mk(solid);
    // Add EVERY edge of the solid at the uniform setback distance. The single-arg
    // Add(dist, edge) applies a symmetric chamfer (the same setback on both faces
    // adjacent to the edge).
    std::size_t edges = 0;
    for (TopExp_Explorer ex(solid, TopAbs_EDGE); ex.More(); ex.Next()) {
      mk.Add(distance, TopoDS::Edge(ex.Current()));
      ++edges;
    }
    if (edges == 0) {
      throw std::runtime_error("chamfer: the solid has no edges to bevel");
    }
    mk.Build();
    // REQUIRE success: a distance too large for the smallest edge makes the chamfer
    // fail to converge. Surface that as an Err (mapped to E0433 upstream), never a
    // half-built / invalid shape.
    if (!mk.IsDone()) {
      throw std::runtime_error(
          "chamfer: the operation failed (the distance is likely too large for the "
          "smallest edge)");
    }
    TopoDS_Shape result = mk.Shape();
    if (result.IsNull()) {
      throw std::runtime_error("chamfer: produced a null solid");
    }
    shapes.push_back(result);
    return shapes.size() - 1;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT chamfer: ") + e.GetMessageString());
  } catch (const std::exception& e) {
    // Preserve chamfer's own validation messages (a std::runtime_error is not a
    // Standard_Failure, so without this it would be masked as "unknown").
    throw std::runtime_error(std::string("chamfer: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT chamfer: unknown C++ exception");
  }
}

std::size_t OcctCtx::profile(rust::Slice<const double> pts) {
  try {
    // The polygon is interleaved [x0, y0, x1, y1, …] in the z = 0 plane, CCW, with
    // the first point NOT repeated. A closed planar wire needs at least 3 vertices.
    if (pts.size() < 6 || (pts.size() % 2) != 0) {
      throw std::runtime_error(
          "profile: polygon needs at least 3 (x, y) points");
    }
    BRepBuilderAPI_MakePolygon poly;
    const std::size_t npts = pts.size() / 2;
    for (std::size_t i = 0; i < npts; ++i) {
      const double x = pts[2 * i];
      const double y = pts[2 * i + 1];
      // A non-finite vertex would build a degenerate wire (or FAULT deep in the
      // kernel on a later operation). Reject it at the boundary, like translate.
      if (!std::isfinite(x) || !std::isfinite(y)) {
        throw std::runtime_error("profile: non-finite polygon point");
      }
      poly.Add(gp_Pnt(x, y, 0.0));
    }
    poly.Close();
    if (!poly.IsDone()) {
      throw std::runtime_error("profile: could not build the section wire");
    }
    // OnlyPlane = true: the wire lies in z = 0, so the face is the planar region it
    // bounds. REQUIRE success before returning (a self-touching wire fails here).
    BRepBuilderAPI_MakeFace face(poly.Wire(), /*OnlyPlane=*/true);
    if (!face.IsDone()) {
      throw std::runtime_error("profile: could not build the section face");
    }
    TopoDS_Shape result = face.Face();
    if (result.IsNull()) {
      throw std::runtime_error("profile: produced a null face");
    }
    shapes.push_back(result);
    return shapes.size() - 1;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT profile: ") + e.GetMessageString());
  } catch (const std::exception& e) {
    // Preserve profile's own validation messages (a std::runtime_error is not a
    // Standard_Failure, so without this it would be masked as "unknown").
    throw std::runtime_error(std::string("profile: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT profile: unknown C++ exception");
  }
}

std::size_t OcctCtx::extrude(std::size_t h, double height) {
  try {
    // A non-finite/non-positive height extrudes nothing (a zero-volume prism) — the
    // lowerer already rejects it (E0441), but the boundary guards too so a direct
    // caller cannot build a degenerate prism / FAULT the kernel.
    if (!std::isfinite(height) || height <= 0.0) {
      throw std::runtime_error("extrude: height must be positive and finite");
    }
    const TopoDS_Shape& face = at(h);
    if (face.IsNull()) {
      throw std::runtime_error("extrude: profile face is null");
    }
    // Prism the profile face straight along +Z by `height`.
    BRepPrimAPI_MakePrism mk(face, gp_Vec(0.0, 0.0, height));
    mk.Build();
    if (!mk.IsDone()) {
      throw std::runtime_error("extrude: the prism operation failed");
    }
    TopoDS_Shape solid = mk.Shape();
    if (solid.IsNull()) {
      throw std::runtime_error("extrude: produced a null solid");
    }
    shapes.push_back(solid);
    return shapes.size() - 1;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT extrude: ") + e.GetMessageString());
  } catch (const std::exception& e) {
    // Preserve extrude's own validation messages (a std::runtime_error is not a
    // Standard_Failure, so without this it would be masked as "unknown").
    throw std::runtime_error(std::string("extrude: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT extrude: unknown C++ exception");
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
