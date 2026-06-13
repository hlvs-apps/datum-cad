// Implementation of the OCCT shim. See shim.h.
//
// Every public method wraps its OCCT calls in a try/catch that turns a
// Standard_Failure into a std::runtime_error, so cxx surfaces it as a Rust Err.
// Input dimensions are validated *before* calling OCCT (OCCT would otherwise
// throw or, worse, build a degenerate shape), so untrusted parametric input
// can never crash the kernel.

#include "src/shim.h"
// The cxx-generated bridge header — for the shared `ImportResult` struct returned by
// the free-function import readers (Pillar 5). Included here (not in shim.h) so the
// struct's definition is visible to their implementations below.
#include "datum-occt/src/lib.rs.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <mutex>
#include <stdexcept>
#include <string>

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepClass3d.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepOffset_Mode.hxx>
#include <BRepOffsetAPI_MakeOffset.hxx>
#include <BRepOffsetAPI_MakeOffsetShape.hxx>
#include <BRepOffsetAPI_MakePipeShell.hxx>
#include <BRepOffsetAPI_MakeThickSolid.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepGProp.hxx>
#include <BRepGProp_Face.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepTools.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GCPnts_UniformAbscissa.hxx>
#include <GeomAbs_CurveType.hxx>
#include <GProp_GProps.hxx>
#include <GeomAbs_JoinType.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <GeomAPI_PointsToBSpline.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <HLRAlgo_Projector.hxx>
#include <HLRBRep_Algo.hxx>
#include <HLRBRep_HLRToShape.hxx>
#include <ShapeAnalysis_FreeBounds.hxx>
#include <TColgp_Array1OfPnt.hxx>
#include <TopTools_HSequenceOfShape.hxx>
#include <gp_Circ.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <Message.hxx>
#include <Message_Messenger.hxx>
#include <Message_PrinterOStream.hxx>
#include <OSD.hxx>
#include <Poly_Triangulation.hxx>
#include <RWStl.hxx>
#include <STEPControl_Reader.hxx>
#include <StlAPI_Reader.hxx>
#include <STEPControl_StepModelType.hxx>
#include <STEPControl_Writer.hxx>
#include <Standard_Failure.hxx>
#include <StlAPI_Writer.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <TopTools_ListOfShape.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax2.hxx>
#include <gp_Ax3.hxx>
#include <gp_Cylinder.hxx>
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
    // Build the boolean difference and REQUIRE it to report success before reading
    // the result: an un-checked .Shape() on a failed BRepAlgoAPI_Cut hands back a
    // null or half-built shape that a later op silently consumes (a no-silent-failure
    // violation). Surface a failed/null difference as a clean Err instead.
    BRepAlgoAPI_Cut op(at(a), at(b));
    op.Build();
    if (!op.IsDone()) {
      throw std::runtime_error("cut: the boolean difference failed");
    }
    TopoDS_Shape s = op.Shape();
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

std::size_t OcctCtx::rotate(std::size_t h, double ax, double ay, double az,
                            double angle) {
  try {
    if (!std::isfinite(ax) || !std::isfinite(ay) || !std::isfinite(az) ||
        !std::isfinite(angle)) {
      throw std::runtime_error("rotate: axis and angle must be finite");
    }
    // gp_Dir normalizes internally and throws on a near-zero direction; guard
    // first so a zero axis surfaces as a clean, descriptive error.
    double len = std::sqrt(ax * ax + ay * ay + az * az);
    if (len < 1e-12) {
      throw std::runtime_error("rotate: axis direction must be non-zero");
    }
    gp_Trsf t;
    t.SetRotation(gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(ax, ay, az)), angle);
    TopoDS_Shape s = BRepBuilderAPI_Transform(at(h), t, true).Shape();
    if (s.IsNull()) {
      throw std::runtime_error("rotate: the rotation produced a null shape");
    }
    shapes.push_back(s);
    return shapes.size() - 1;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT rotate: ") +
                             e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("rotate: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT rotate: unknown C++ exception");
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

std::size_t OcctCtx::prism_solid(std::size_t h, double dx, double dy, double dz) {
  try {
    // A non-finite vector would position the swept face at a NaN/Infinity coordinate
    // and FAULT a later kernel op; a near-zero vector sweeps NOTHING (a zero-volume
    // degenerate result). Reject both here, before OCCT, so they surface as clean
    // Errs, never a crash.
    if (!std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(dz)) {
      throw std::runtime_error("prism_solid: the sweep vector must be finite");
    }
    const double len = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (len < 1e-9) {
      throw std::runtime_error(
          "prism_solid: the sweep vector is degenerate (zero length sweeps nothing)");
    }
    const TopoDS_Shape& solid = at(h);
    if (solid.IsNull()) {
      throw std::runtime_error("prism_solid: base solid is null");
    }
    const gp_Vec vec(dx, dy, dz);
    // BRepPrimAPI_MakePrism / BRepSweep refuses to sweep a SOLID directly ("Solids are
    // not Processed" — sweeping a 3D region is a 4D object). The swept CHANNEL the
    // insert traces is instead assembled as the boolean UNION of:
    //   - the original solid (the start cap),
    //   - a copy translated by the vector (the end cap), and
    //   - the prism of EVERY boundary face (each face prism is a valid solid — the
    //     side walls between the two caps).
    // The union is the exact volume the insert sweeps out along the axis, and it is
    // robust for ANY sweep length (the caps overlap the walls so the fuses close).
    //
    // Collect the boundary faces: a TopoDS_Solid's outer shell (so an interior void is
    // not swept), else every face of the shape (a shell/face/compound import).
    TopoDS_Shape boundary = solid;
    if (solid.ShapeType() == TopAbs_SOLID) {
      const TopoDS_Shell outer = BRepClass3d::OuterShell(TopoDS::Solid(solid));
      if (!outer.IsNull()) {
        boundary = outer;
      }
    }
    // End cap: a copy of the original solid translated to the vector tip.
    gp_Trsf t;
    t.SetTranslation(vec);
    TopoDS_Shape end_cap = BRepBuilderAPI_Transform(solid, t, true).Shape();
    if (end_cap.IsNull()) {
      throw std::runtime_error("prism_solid: the swept end cap is null");
    }
    // Accumulate the union, starting from the two caps, then fusing each face's prism.
    BRepAlgoAPI_Fuse caps(solid, end_cap);
    caps.Build();
    if (!caps.IsDone()) {
      throw std::runtime_error(
          "prism_solid: could not union the swept end caps");
    }
    TopoDS_Shape result = caps.Shape();
    if (result.IsNull()) {
      throw std::runtime_error("prism_solid: the swept end caps are null");
    }
    std::size_t face_count = 0;
    for (TopExp_Explorer ex(boundary, TopAbs_FACE); ex.More(); ex.Next()) {
      const TopoDS_Face face = TopoDS::Face(ex.Current());
      // Prism a single boundary FACE into a wall solid (a face IS processable, and a
      // face prism is a closed solid).
      BRepPrimAPI_MakePrism wall_mk(face, vec);
      wall_mk.Build();
      if (!wall_mk.IsDone()) {
        throw std::runtime_error("prism_solid: a side-wall prism failed");
      }
      const TopoDS_Shape wall = wall_mk.Shape();
      if (wall.IsNull()) {
        continue;  // a degenerate (zero-area) face contributes no wall.
      }
      BRepAlgoAPI_Fuse acc(result, wall);
      acc.Build();
      if (!acc.IsDone()) {
        throw std::runtime_error(
            "prism_solid: could not union a swept side wall");
      }
      result = acc.Shape();
      if (result.IsNull()) {
        throw std::runtime_error("prism_solid: a side-wall union produced a null shape");
      }
      ++face_count;
    }
    if (face_count == 0) {
      throw std::runtime_error("prism_solid: the solid has no boundary faces to sweep");
    }
    // A swept solid can self-intersect along this axis (the insert overlaps its own
    // path) — the kernel reports IsDone() but the B-rep is INVALID. Require validity,
    // never a silently-broken shape a later boolean/measure would fault on.
    if (!BRepCheck_Analyzer(result).IsValid()) {
      throw std::runtime_error(
          "prism_solid: the swept solid is invalid (the insert may self-intersect "
          "along this axis)");
    }
    // A valid prism of a non-degenerate solid has positive volume; a zero/negative
    // measure means the sweep collapsed (caught here, not handed downstream).
    GProp_GProps props;
    BRepGProp::VolumeProperties(result, props);
    const double vol = props.Mass();
    if (!std::isfinite(vol) || !(vol > 0.0)) {
      throw std::runtime_error(
          "prism_solid: the swept solid has no positive volume");
    }
    shapes.push_back(result);
    return shapes.size() - 1;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT prism_solid: ") +
                             e.GetMessageString());
  } catch (const std::exception& e) {
    // Preserve prism_solid's own validation messages (a std::runtime_error is not a
    // Standard_Failure, so without this it would be masked as "unknown").
    throw std::runtime_error(std::string("prism_solid: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT prism_solid: unknown C++ exception");
  }
}

std::size_t OcctCtx::swept_outline(std::size_t h, double dx, double dy,
                                   double dz, double length, double clearance) {
  try {
    // The EXACT swept silhouette of a solid along the insertion axis `d`: the shadow
    // (orthographic projection) of the solid onto the plane perpendicular to `d`,
    // grown by `clearance`, then extruded along `d` by `length`. For a CYLINDER this
    // is a ROUND tunnel (NOT a bounding box); for a polyhedral spool it is the exact
    // square. ONE projection + ONE prism — no loop of booleans, so it is fast.
    if (!std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(dz)) {
      throw std::runtime_error("swept_outline: the sweep direction must be finite");
    }
    const double dlen = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (dlen < 1e-9) {
      throw std::runtime_error(
          "swept_outline: the sweep direction is degenerate (zero length)");
    }
    if (!std::isfinite(length) || length <= 0.0) {
      throw std::runtime_error("swept_outline: the sweep length must be positive and finite");
    }
    if (!std::isfinite(clearance) || clearance < 0.0) {
      throw std::runtime_error("swept_outline: the clearance must be non-negative and finite");
    }
    const double nx = dx / dlen, ny = dy / dlen, nz = dz / dlen;
    const TopoDS_Shape& solid = at(h);
    if (solid.IsNull()) {
      throw std::runtime_error("swept_outline: base solid is null");
    }

    // HLRBRep_Algo is NOT thread-safe: it touches OCCT process-global state (the
    // hidden-line projector registry / internal data race), so two `swept_outline`
    // calls on parallel threads (the test harness, a multi-channel assembly) fault
    // with an empty Standard_Failure. Serialize the projection under a process-wide
    // mutex — exactly the pattern `new_ctx()` uses for the global messenger. The op
    // is ~tens of ms, so this contention is negligible.
    static std::mutex hlr_mutex;
    std::lock_guard<std::mutex> hlr_guard(hlr_mutex);

    // (1) HLR-project the shape along `d` onto the plane (through the origin)
    // perpendicular to `d`. EXACT HLR (HLRBRep_Algo) keeps true curves — a cylinder's
    // side silhouette projects to a true circular arc, not a polygon.
    Handle(HLRBRep_Algo) algo = new HLRBRep_Algo();
    algo->Add(solid);
    HLRAlgo_Projector projector(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(nx, ny, nz)));
    algo->Projector(projector);
    algo->Update();
    algo->Hide();
    HLRBRep_HLRToShape toShape(algo);

    // The projected OUTER BOUNDARY is the UNION of the VISIBLE sharp-edge contour
    // (VCompound — present for a polyhedral insert) AND the smooth SILHOUETTE
    // (OutLineVCompound — present for a curved insert like a cylinder). Collect edges
    // from BOTH; either may be empty depending on the geometry.
    Handle(TopTools_HSequenceOfShape) edges = new TopTools_HSequenceOfShape();
    const TopoDS_Shape sharp = toShape.VCompound();
    const TopoDS_Shape outline = toShape.OutLineVCompound();
    for (TopExp_Explorer ex(sharp, TopAbs_EDGE); ex.More(); ex.Next()) {
      edges->Append(ex.Current());
    }
    for (TopExp_Explorer ex(outline, TopAbs_EDGE); ex.More(); ex.Next()) {
      edges->Append(ex.Current());
    }
    if (edges->IsEmpty()) {
      throw std::runtime_error(
          "swept_outline: the projection produced no silhouette edges");
    }

    // (2) Assemble the collected edges into closed WIRES.
    Handle(TopTools_HSequenceOfShape) wires;
    ShapeAnalysis_FreeBounds::ConnectEdgesToWires(edges, /*toler=*/1.0e-6,
                                                  /*shared=*/Standard_False, wires);
    if (wires.IsNull() || wires->IsEmpty()) {
      throw std::runtime_error(
          "swept_outline: could not assemble the silhouette into a closed wire");
    }

    // Pick the OUTER wire = the candidate enclosing the LARGEST area (its planar face's
    // surface mass). Inner wires (holes) are ignored for v1 — a part with a through-hole
    // still only needs its outer silhouette to clear a straight channel.
    TopoDS_Wire outer;
    double best_area = -1.0;
    for (Standard_Integer i = 1; i <= wires->Length(); ++i) {
      const TopoDS_Shape ws = wires->Value(i);
      if (ws.IsNull() || ws.ShapeType() != TopAbs_WIRE) {
        continue;
      }
      const TopoDS_Wire w = TopoDS::Wire(ws);
      BRepBuilderAPI_MakeFace mf(w, /*OnlyPlane=*/Standard_True);
      if (!mf.IsDone()) {
        continue;  // a non-closed candidate is not a face; skip it.
      }
      GProp_GProps props;
      BRepGProp::SurfaceProperties(mf.Face(), props);
      const double area = std::abs(props.Mass());
      if (area > best_area) {
        best_area = area;
        outer = w;
      }
    }
    if (outer.IsNull() || !(best_area > 0.0)) {
      throw std::runtime_error(
          "swept_outline: no closed outer silhouette wire with positive area");
    }

    // (3) Grow the outer wire OUTWARD by `clearance` (a 2D offset on the projection
    // plane). clearance == 0 => use the wire directly.
    TopoDS_Wire grown = outer;
    if (clearance > 0.0) {
      BRepOffsetAPI_MakeOffset off(outer, GeomAbs_Arc);
      off.Perform(clearance);
      if (!off.IsDone()) {
        throw std::runtime_error(
            "swept_outline: the 2D clearance offset of the silhouette failed");
      }
      const TopoDS_Shape grown_shape = off.Shape();
      if (grown_shape.IsNull()) {
        throw std::runtime_error("swept_outline: the grown silhouette wire is null");
      }
      // The offset of a single wire is a wire (or a compound containing one); take the
      // single wire. A positive offset of a convex-ish silhouette grows OUTWARD; if the
      // offset emitted several wires (rare for a simple silhouette), pick the largest by
      // face area, mirroring the outer-wire selection above.
      if (grown_shape.ShapeType() == TopAbs_WIRE) {
        grown = TopoDS::Wire(grown_shape);
      } else {
        double g_best = -1.0;
        for (TopExp_Explorer ex(grown_shape, TopAbs_WIRE); ex.More(); ex.Next()) {
          const TopoDS_Wire gw = TopoDS::Wire(ex.Current());
          BRepBuilderAPI_MakeFace mf(gw, /*OnlyPlane=*/Standard_True);
          if (!mf.IsDone()) {
            continue;
          }
          GProp_GProps props;
          BRepGProp::SurfaceProperties(mf.Face(), props);
          const double area = std::abs(props.Mass());
          if (area > g_best) {
            g_best = area;
            grown = gw;
          }
        }
        if (g_best <= 0.0) {
          throw std::runtime_error(
              "swept_outline: the grown silhouette had no usable outer wire");
        }
      }
      // VERIFY the offset actually GREW the silhouette OUTWARD. BRepOffsetAPI_MakeOffset's
      // sign depends on the wire's orientation (which HLR / free-bound assembly does not
      // canonicalize), so a positive `clearance` could offset INWARD or no-op while still
      // yielding a valid positive-volume cutter — silently dropping the running clearance
      // the author asked for (the bare insert would then "fit" its channel exactly, and
      // the build-time check, which sweeps the bare insert, would still PASS). Require the
      // grown silhouette's area to strictly exceed the original outer area, or reject.
      BRepBuilderAPI_MakeFace grown_mf(grown, /*OnlyPlane=*/Standard_True);
      if (!grown_mf.IsDone()) {
        throw std::runtime_error(
            "swept_outline: could not measure the grown silhouette for the clearance check");
      }
      GProp_GProps grown_props;
      BRepGProp::SurfaceProperties(grown_mf.Face(), grown_props);
      const double grown_area = std::abs(grown_props.Mass());
      if (!(grown_area > best_area * (1.0 + 1.0e-6))) {
        throw std::runtime_error(
            "swept_outline: the clearance offset did not grow the insert silhouette "
            "outward (the requested running clearance would be lost) — reduce the "
            "clearance or supply a simpler (STEP) solid");
      }
    }

    // (4) Build a planar FACE from the grown wire (it lies on the projection plane).
    BRepBuilderAPI_MakeFace face_mk(grown, /*OnlyPlane=*/Standard_True);
    if (!face_mk.IsDone()) {
      throw std::runtime_error(
          "swept_outline: could not build a planar face from the grown silhouette");
    }
    TopoDS_Face face = face_mk.Face();
    if (face.IsNull()) {
      throw std::runtime_error("swept_outline: the silhouette face is null");
    }

    // (5) POSITION the face at the insert's DEEP end and PRISM along the axis by
    // `length`, then map the cutter back into WORLD space.
    //
    // CRITICAL: HLRBRep_HLRToShape returns the projected silhouette in the projector's
    // 2D VIEW coordinates — laid out in the global XY plane (Z = 0), NOT in the world
    // plane ⊥ `d`. So we build/extrude the cutter in that LOCAL view frame (extrude
    // along the local +Z), then transform it back to world with the inverse of the
    // view frame's transformation. (Extruding the XY-plane face along world `d`, as a
    // naive reading suggests, yields a ZERO-volume in-plane sweep for any d ≠ +Z — the
    // bug this replaces.)
    //
    // The view frame is the same gp_Ax2 the projector used: origin at (0,0,0), main
    // (Z) direction `d`. A point in view coords maps to world by the INVERSE of the
    // "to-local" transformation of that frame.
    const gp_Ax3 view_frame(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(nx, ny, nz)));

    // The insert's extent along `d` (its deep end `dmin`) decides where the cutter
    // starts: translate the face to local Z = dmin so the prism STARTS at the insert's
    // deep end and sweeps outward by `length` — over-running past the entry into empty
    // space cuts nothing, but the deep end (the far wall side) is never breached.
    Bnd_Box box;
    BRepBndLib::Add(solid, box);
    if (box.IsVoid()) {
      throw std::runtime_error("swept_outline: the insert has an empty bounding box");
    }
    Standard_Real xmin, ymin, zmin, xmax, ymax, zmax;
    box.Get(xmin, ymin, zmin, xmax, ymax, zmax);
    const double xs[2] = {xmin, xmax};
    const double ys[2] = {ymin, ymax};
    const double zs[2] = {zmin, zmax};
    double dmin = 0.0;
    bool first = true;
    for (int i = 0; i < 2; ++i) {
      for (int j = 0; j < 2; ++j) {
        for (int k = 0; k < 2; ++k) {
          const double p = xs[i] * nx + ys[j] * ny + zs[k] * nz;
          if (first || p < dmin) dmin = p;
          first = false;
        }
      }
    }
    // Shift the silhouette face along the LOCAL +Z (the d-axis in view coords) to dmin.
    gp_Trsf seat;
    seat.SetTranslation(gp_Vec(0.0, 0.0, dmin));
    TopoDS_Shape seated_face = BRepBuilderAPI_Transform(face, seat, true).Shape();
    if (seated_face.IsNull()) {
      throw std::runtime_error("swept_outline: could not position the silhouette face");
    }
    // Prism along the LOCAL +Z by `length` (the silhouette lies in the local XY plane).
    BRepPrimAPI_MakePrism prism_mk(seated_face, gp_Vec(0.0, 0.0, length));
    prism_mk.Build();
    if (!prism_mk.IsDone()) {
      throw std::runtime_error("swept_outline: the silhouette prism failed");
    }
    TopoDS_Shape local_result = prism_mk.Shape();
    if (local_result.IsNull()) {
      throw std::runtime_error("swept_outline: the swept silhouette is null");
    }
    // Map the cutter from the view frame back to WORLD coordinates: SetTransformation
    // builds the world→local map of `view_frame`; we want local→world, so invert it.
    gp_Trsf to_world;
    to_world.SetTransformation(view_frame);
    to_world.Invert();
    TopoDS_Shape result =
        BRepBuilderAPI_Transform(local_result, to_world, true).Shape();
    if (result.IsNull()) {
      throw std::runtime_error("swept_outline: could not map the cutter into world space");
    }
    if (!BRepCheck_Analyzer(result).IsValid()) {
      throw std::runtime_error(
          "swept_outline: the swept silhouette is an invalid solid");
    }
    GProp_GProps vprops;
    BRepGProp::VolumeProperties(result, vprops);
    const double vol = vprops.Mass();
    if (!std::isfinite(vol) || !(vol > 0.0)) {
      throw std::runtime_error(
          "swept_outline: the swept silhouette has no positive volume");
    }
    shapes.push_back(result);
    return shapes.size() - 1;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT swept_outline: ") +
                             e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("swept_outline: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT swept_outline: unknown C++ exception");
  }
}

rust::Vec<double> OcctCtx::project_hlr(std::size_t h, double dx, double dy,
                                       double dz, double ux, double uy,
                                       double uz) {
  try {
    // HLR-project the solid along the view direction `d` and read back BOTH its
    // VISIBLE and its HIDDEN edges as flat 2D segments [x1,y1,x2,y2,kind, …] (kind
    // = 0.0 Visible, 1.0 Hidden). The hidden edges are drawn dashed upstream, so a
    // bore occluded behind material in an edge-on view still shows. The projection
    // machinery MIRRORS `swept_outline` (same guards, same HLR setup, same mutex);
    // only the read-back diverges — here we walk the projected edges directly into
    // segments instead of assembling a wire/prism.
    if (!std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(dz)) {
      throw std::runtime_error("project_hlr: the view direction must be finite");
    }
    const double dlen = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (dlen < 1e-9) {
      throw std::runtime_error(
          "project_hlr: the view direction is degenerate (zero length)");
    }
    const double nx = dx / dlen, ny = dy / dlen, nz = dz / dlen;
    const TopoDS_Shape& solid = at(h);
    if (solid.IsNull()) {
      throw std::runtime_error("project_hlr: base solid is null");
    }

    // HLRBRep_Algo is NOT thread-safe: it touches OCCT process-global state, so two
    // HLR calls on parallel threads (the test harness) fault with an empty
    // Standard_Failure. Serialize the projection under a process-wide mutex — the
    // SAME pattern `swept_outline` uses. The op is ~tens of ms, so this is negligible.
    static std::mutex hlr_mutex;
    std::lock_guard<std::mutex> hlr_guard(hlr_mutex);

    // EXACT HLR-project the shape along `d` onto the plane (through the origin)
    // perpendicular to `d`. HLR keeps true curves — a cylinder's side silhouette
    // projects to a true circular arc (which we then tessellate deterministically).
    Handle(HLRBRep_Algo) algo = new HLRBRep_Algo();
    algo->Add(solid);
    // Orient the projector with the per-view page-UP `(ux,uy,uz)`: the page-X axis is
    // Vx = up × dir, so gp_Ax2(origin, dir, Vx) lays out page-X = Vx and page-up =
    // dir × Vx = up (when up ⊥ dir). This makes every view's 2D orientation consistent
    // (third-angle alignment). Guard: if up is ~parallel to dir (Vx ~zero), fall back to
    // the default single-arg frame so gp_Ax2 never throws.
    const double vx = uy * nz - uz * ny;
    const double vy = uz * nx - ux * nz;
    const double vz = ux * ny - uy * nx;
    const double vlen = std::sqrt(vx * vx + vy * vy + vz * vz);
    const gp_Ax2 view_ax2 =
        vlen < 1e-9
            ? gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(nx, ny, nz))
            : gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(nx, ny, nz), gp_Dir(vx, vy, vz));
    HLRAlgo_Projector projector(view_ax2);
    algo->Projector(projector);
    algo->Update();
    algo->Hide();
    HLRBRep_HLRToShape toShape(algo);

    // The FIXED tessellation point count for a curved projected edge. A guaranteed
    // count (NOT a deflection) makes the segment count reproducible across parts /
    // OCCT versions — the determinism constant for curved drawing edges. A line is
    // emitted as its exact two endpoints (no tessellation), so this only governs arcs.
    static const Standard_Integer DRAW_ARC_POINTS = 32;

    rust::Vec<double> out;

    // Walk one projected compound, emitting every drawing edge as flat segments
    // [x1,y1,x2,y2,kind] into `out`. Shared by the VISIBLE and HIDDEN read-backs so
    // both follow the SAME straight-vs-curved tessellation (DRY). CRITICAL:
    // HLRBRep_HLRToShape lays the projected edges out in the global XY plane with
    // Z≈0 — visible AND hidden alike — so each vertex's (X, Y) IS the 2D drawing
    // coordinate; read X(),Y() DIRECTLY, do NOT transform (see the swept_outline
    // note ~880-886). A null/empty compound contributes nothing.
    auto emit_compound = [&](const TopoDS_Shape& comp, double kind) {
      if (comp.IsNull()) {
        return;
      }
      for (TopExp_Explorer ex(comp, TopAbs_EDGE); ex.More(); ex.Next()) {
        const TopoDS_Edge edge = TopoDS::Edge(ex.Current());
        if (edge.IsNull()) {
          continue;
        }
        // A defensive curve adaptor: a degenerate/null projected edge is SKIPPED
        // (mirrors swept_outline's skip-on-bad-candidate), never fatal.
        BRepAdaptor_Curve ac;
        try {
          ac = BRepAdaptor_Curve(edge);
        } catch (const Standard_Failure&) {
          continue;  // an unbuildable curve adaptor is not a drawable edge; skip it.
        }
        if (ac.GetType() == GeomAbs_Line) {
          // A straight edge → ONE exact segment from its two endpoints (the projected
          // Z≈0, so X,Y are the page coords).
          TopoDS_Vertex v1, v2;
          TopExp::Vertices(edge, v1, v2);
          if (v1.IsNull() || v2.IsNull()) {
            continue;
          }
          const gp_Pnt p1 = BRep_Tool::Pnt(v1);
          const gp_Pnt p2 = BRep_Tool::Pnt(v2);
          out.push_back(p1.X());
          out.push_back(p1.Y());
          out.push_back(p2.X());
          out.push_back(p2.Y());
          out.push_back(kind);
        } else {
          // A curved edge → tessellate into a FIXED point count and emit a segment
          // between each consecutive sampled point. GCPnts_UniformAbscissa gives a
          // guaranteed point count independent of parameterization (cross-kernel
          // stable). A degenerate sample (< 2 points) is skipped.
          GCPnts_UniformAbscissa ua(ac, DRAW_ARC_POINTS);
          if (!ua.IsDone() || ua.NbPoints() < 2) {
            continue;
          }
          for (Standard_Integer i = 1; i < ua.NbPoints(); ++i) {
            const gp_Pnt a = ac.Value(ua.Parameter(i));
            const gp_Pnt b = ac.Value(ua.Parameter(i + 1));
            out.push_back(a.X());
            out.push_back(a.Y());
            out.push_back(b.X());
            out.push_back(b.Y());
            out.push_back(kind);
          }
        }
      }
    };

    // The VISIBLE drawing edges are the UNION of the sharp-edge contour (VCompound)
    // AND the smooth silhouette (OutLineVCompound); tagged 0.0 (Visible).
    emit_compound(toShape.VCompound(), /*kind=*/0.0);
    emit_compound(toShape.OutLineVCompound(), /*kind=*/0.0);
    // The HIDDEN drawing edges are the matching occluded pair (HCompound /
    // OutLineHCompound); tagged 1.0 (Hidden). These are empty for a face-on view of
    // a box but non-empty for an oblique/iso view (the back corner's hidden edges)
    // or any edge-on view of a bored part — either way, the same walk handles them.
    emit_compound(toShape.HCompound(), /*kind=*/1.0);
    emit_compound(toShape.OutLineHCompound(), /*kind=*/1.0);

    // An edge-free projection returns an EMPTY Vec (NOT a throw) — the all-views-empty
    // case is handled upstream as E0470. The segments are in raw TopExp order; the
    // Rust wrapper (canonicalize_segments) is the single ordering authority.
    return out;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT project_hlr: ") +
                             e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("project_hlr: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT project_hlr: unknown C++ exception");
  }
}

rust::Vec<double> OcctCtx::project_faces(std::size_t h, double dx, double dy,
                                         double dz, double ux, double uy,
                                         double uz) {
  try {
    // Project the solid's FRONT-FACING faces to 2D colored polygons for the
    // painter's-algorithm fills of `datum draw --color`. UNLIKE project_hlr (which
    // HLR-projects pre-flattened edges), this walks the REAL 3D outer wire of each
    // kernel face and AFFINELY transforms every point into the projector frame
    // (X,Y = page coords, Z = depth = (P-origin)·d). No HLRBRep_Algo is touched, so —
    // confirmed in the M11 OCCT review (amendment G) — NO hlr_mutex is needed: TopExp /
    // BRepGProp_Face / BRepTools / projector.Transform are all re-entrant.
    if (!std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(dz)) {
      throw std::runtime_error("project_faces: the view direction must be finite");
    }
    const double dlen = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (dlen < 1e-9) {
      throw std::runtime_error(
          "project_faces: the view direction is degenerate (zero length)");
    }
    const double nx = dx / dlen, ny = dy / dlen, nz = dz / dlen;
    const TopoDS_Shape& solid = at(h);
    if (solid.IsNull()) {
      throw std::runtime_error("project_faces: base solid is null");
    }

    // The view direction as a gp_Dir, reused for the projector frame and the
    // (world-space) back-face dot product (amendment C: compare the normal to `d`
    // directly, do NOT transform the normal).
    const gp_Dir view_dir(nx, ny, nz);
    // Orient the projector with the per-view page-UP `(ux,uy,uz)`: the page-X axis is
    // Vx = up × dir, so gp_Ax2(origin, dir, Vx) lays out page-X = Vx and page-up = up
    // (when up ⊥ dir) — the SAME orientation project_hlr uses, so the fills register with
    // the edges. Guard: if up is ~parallel to dir (Vx ~zero), fall back to the default
    // single-arg frame so gp_Ax2 never throws.
    const double vx = uy * nz - uz * ny;
    const double vy = uz * nx - ux * nz;
    const double vz = ux * ny - uy * nx;
    const double vlen = std::sqrt(vx * vx + vy * vy + vz * vz);
    const gp_Ax2 view_ax2 =
        vlen < 1e-9 ? gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), view_dir)
                    : gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), view_dir, gp_Dir(vx, vy, vz));
    // The AFFINE projector (amendment H: use Transform, never Project — the latter
    // applies perspective). gp_Pnt -> X,Y page coords, Z = signed depth along `d`.
    HLRAlgo_Projector projector(view_ax2);

    // The FIXED tessellation point count for a curved boundary edge — the SAME
    // determinism constant project_hlr uses (a guaranteed count, not a deflection, so
    // the polygon vertex count is reproducible across parts / OCCT versions).
    static const Standard_Integer DRAW_ARC_POINTS = 32;
    // Back-face / edge-on cull threshold (amendment A): a grazing face with
    // |n·d| < eps is edge-on and skipped; the kept-vs-culled SIGN is pinned by the box
    // face-count tests (front view keeps 1, iso keeps 3).
    static const double CULL_EPS = 1e-9;
    // A degenerate-normal magnitude floor (amendment E).
    static const double NORMAL_TOL = 1e-12;

    rust::Vec<double> out;

    // Iterate faces in a STABLE order: TopExp::MapShapes gives an index `i` per build
    // that is reproducible (the stable color/sort key). TopoDS::Face(map(i)) carries the
    // solid-cumulated orientation, so BRepGProp_Face::Normal is already TRUE-OUTWARD.
    TopTools_IndexedMapOfShape map;
    TopExp::MapShapes(solid, TopAbs_FACE, map);
    for (Standard_Integer i = 1; i <= map.Extent(); ++i) {
      // A bad single face is SKIPPED (continue), never fatal — mirrors swept_outline's
      // skip-on-bad-candidate. The 3-arm catch covers OCCT, std, and anything else.
      try {
        const TopoDS_Face face = TopoDS::Face(map(i));
        if (face.IsNull()) {
          continue;
        }

        // (1) OUTWARD NORMAL at the face UV-mid (amendment C): BRepGProp_Face is
        // orientation-aware (it flips on TopAbs_REVERSED), and the mapped face already
        // carries solid-cumulated orientation — so the normal is the TRUE outward
        // normal; do NOT manually flip on REVERSED (that would double-flip).
        BRepGProp_Face gprop(face);
        Standard_Real u1, u2, v1, v2;
        gprop.Bounds(u1, u2, v1, v2);
        gp_Pnt center;
        gp_Vec vnor;
        gprop.Normal(0.5 * (u1 + u2), 0.5 * (v1 + v2), center, vnor);
        const double nmag = vnor.Magnitude();
        if (nmag <= NORMAL_TOL) {
          continue;  // a degenerate normal is not a cull-able face; skip it.
        }
        vnor.Normalize();
        // The back-face test in WORLD space (amendment C): n·d. The SIGN that keeps the
        // FRONT face (and culls the back + the edge-on grazing faces) is pinned by the
        // box tests: a FRONT view (d=(0,-1,0)) keeps EXACTLY 1 face, an ISO view
        // (d=(1,1,1)) keeps EXACTLY 3. Keep when n·d > eps (front-facing toward `d`);
        // cull back-facing (n·d < -eps) and edge-on (|n·d| <= eps).
        const double nd = vnor.Dot(gp_Vec(view_dir));
        if (nd <= CULL_EPS) {
          continue;
        }

        // (2) OUTER POLYGON (amendment D — the critical one): walk the OUTER wire with
        // the 2-arg BRepTools_WireExplorer(wire, face); each ordered edge contributes
        // its ordered start vertex (a line) or a uniform-abscissa sampling (a curve).
        // EVERY collected 3D point is run through projector.Transform to get its page
        // X,Y — these are REAL 3D edges (unlike project_hlr's pre-projected ones), so
        // forgetting the Transform would read raw 3D coords.
        const TopoDS_Wire ow = BRepTools::OuterWire(face);
        if (ow.IsNull()) {
          continue;
        }
        std::vector<double> poly;  // flat [x0,y0,x1,y1,...] page coords.
        for (BRepTools_WireExplorer we(ow, face); we.More(); we.Next()) {
          const TopoDS_Edge edge = we.Current();
          BRepAdaptor_Curve ac;
          try {
            ac = BRepAdaptor_Curve(edge);
          } catch (const Standard_Failure&) {
            continue;  // an unbuildable curve adaptor contributes no point; skip it.
          }
          if (ac.GetType() == GeomAbs_Line) {
            // A straight edge contributes its ORDERED start vertex (the WireExplorer
            // hands them in wire order, so the ring closes without duplicating).
            const TopoDS_Vertex sv = we.CurrentVertex();
            if (sv.IsNull()) {
              continue;
            }
            gp_Pnt p = BRep_Tool::Pnt(sv);
            projector.Transform(p);
            poly.push_back(p.X());
            poly.push_back(p.Y());
          } else {
            // A curved edge is sampled into a FIXED point count over its parameter
            // range; each sample is transformed to page coords. The wire order is
            // preserved by sampling First->Last (a degenerate < 2-point sample is
            // skipped, as in project_hlr).
            GCPnts_UniformAbscissa ua(ac, DRAW_ARC_POINTS);
            if (!ua.IsDone() || ua.NbPoints() < 2) {
              continue;
            }
            // Drop the LAST sample of each curved edge: the WireExplorer's next edge
            // starts at this same vertex, so emitting it here would duplicate it (the
            // ring is built from each edge's [first, last) run).
            for (Standard_Integer k = 1; k < ua.NbPoints(); ++k) {
              gp_Pnt p = ac.Value(ua.Parameter(k));
              projector.Transform(p);
              poly.push_back(p.X());
              poly.push_back(p.Y());
            }
          }
        }
        const std::size_t npts = poly.size() / 2;
        if (npts < 3) {
          continue;  // not a polygon (amendment E).
        }
        // Projected shoelace area ~0 => a degenerate (edge-on / collapsed) polygon
        // (amendment E, belt-and-suspenders with the Rust-side drop in
        // canonicalize_faces). A signed area near zero is dropped.
        double area2 = 0.0;
        for (std::size_t k = 0; k < npts; ++k) {
          const double x0 = poly[2 * k];
          const double y0 = poly[2 * k + 1];
          const std::size_t kn = (k + 1) % npts;
          const double x1 = poly[2 * kn];
          const double y1 = poly[2 * kn + 1];
          area2 += x0 * y1 - x1 * y0;
        }
        if (std::fabs(area2) < 1e-9) {
          continue;
        }

        // (3) DEPTH: the projected Z of the face CENTER (amendment B: larger = nearer;
        // the Rust/canonicalize side does the painter's sort). `center` came from the
        // BRepGProp_Face normal eval at the UV mid.
        gp_Pnt depth_pnt = center;
        projector.Transform(depth_pnt);
        const double depth = depth_pnt.Z();

        // (4) EMIT the per-face record: [ stable_index i, depth, n_pts, x0,y0, ... ].
        out.push_back(static_cast<double>(i));
        out.push_back(depth);
        out.push_back(static_cast<double>(npts));
        for (double v : poly) {
          out.push_back(v);
        }
      } catch (const Standard_Failure&) {
        continue;  // a bad face is skipped, never fatal.
      } catch (const std::exception&) {
        continue;
      } catch (...) {
        continue;
      }
    }

    // An empty result (no front faces — impossible for a closed solid, but be safe)
    // returns an empty Vec. The records are in raw map order (stable index i); the Rust
    // wrapper (canonicalize_faces) is the single ordering authority.
    return out;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT project_faces: ") +
                             e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("project_faces: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT project_faces: unknown C++ exception");
  }
}

std::size_t OcctCtx::offset_shape(std::size_t h, double dist) {
  try {
    // A non-finite/non-positive offset cannot grow the solid OUTWARD: it would offset
    // nothing, inward, or to a NaN coordinate. Reject here so it surfaces as a clean
    // Err, never a crash or a silent no-op.
    if (!std::isfinite(dist) || dist <= 0.0) {
      throw std::runtime_error(
          "offset_shape: the offset distance must be positive and finite");
    }
    const TopoDS_Shape& solid = at(h);
    if (solid.IsNull()) {
      throw std::runtime_error("offset_shape: base solid is null");
    }
    // OCCT 7.9 outward 3D skin offset: empty constructor + PerformByJoin with a
    // POSITIVE offset (outside the solid), BRepOffset_Skin mode, arc joins. (The
    // PerformBySimple path skips intersection computation and is less robust on real
    // imported solids; PerformByJoin is the documented general path.)
    BRepOffsetAPI_MakeOffsetShape mk;
    mk.PerformByJoin(solid, dist, /*Tol=*/1.0e-3, BRepOffset_Skin,
                     /*Intersection=*/Standard_False, /*SelfInter=*/Standard_False,
                     GeomAbs_Arc);
    mk.Build();
    if (!mk.IsDone()) {
      throw std::runtime_error(
          "offset_shape: the outward offset failed (the geometry may be too complex "
          "to offset; reduce the clearance or supply a simpler (STEP) solid)");
    }
    TopoDS_Shape result = mk.Shape();
    if (result.IsNull()) {
      throw std::runtime_error("offset_shape: produced a null solid");
    }
    // The result must be a single VALID solid: an offset that "turns inside out" or
    // self-intersects reports IsDone() but yields a broken B-rep — caught here, never
    // handed downstream.
    if (!BRepCheck_Analyzer(result).IsValid()) {
      throw std::runtime_error(
          "offset_shape: the outward offset produced an invalid solid (the geometry "
          "may be too complex to offset; reduce the clearance or supply a simpler "
          "(STEP) solid)");
    }
    // VOLUME-SANITY GUARD (mirrors `shell`): an outward offset MUST ADD material. If
    // the kernel silently no-op'd or collapsed the solid, IsDone() is still true but
    // the volume did NOT grow. Require the output volume STRICTLY GREATER than the
    // input within tolerance; otherwise reject (never a silent wrong shape).
    GProp_GProps in_props;
    BRepGProp::VolumeProperties(solid, in_props);
    GProp_GProps out_props;
    BRepGProp::VolumeProperties(result, out_props);
    const double in_vol = in_props.Mass();
    const double out_vol = out_props.Mass();
    if (!std::isfinite(out_vol)) {
      throw std::runtime_error(
          "offset_shape: the offset solid has a non-finite volume");
    }
    if (!(out_vol > in_vol * (1.0 + 1.0e-6))) {
      throw std::runtime_error(
          "offset_shape: the outward offset removed/did not add material — the "
          "geometry may be too complex to offset; reduce the clearance or supply a "
          "simpler (STEP) solid");
    }
    shapes.push_back(result);
    return shapes.size() - 1;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT offset_shape: ") +
                             e.GetMessageString());
  } catch (const std::exception& e) {
    // Preserve offset_shape's own validation messages (a std::runtime_error is not a
    // Standard_Failure, so without this it would be masked as "unknown").
    throw std::runtime_error(std::string("offset_shape: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT offset_shape: unknown C++ exception");
  }
}

std::size_t OcctCtx::shell(std::size_t h, rust::Slice<const double> open_faces,
                           double thickness) {
  try {
    // A non-finite/non-positive thickness offsets nothing (or inverts the wall) —
    // the lowerer already rejects it (E0437), but the boundary guards too so a
    // direct caller cannot FAULT the kernel.
    if (!std::isfinite(thickness) || thickness <= 0.0) {
      throw std::runtime_error("shell: thickness must be positive and finite");
    }
    // Each open face is 6 doubles: [px, py, pz, nx, ny, nz]. The centroid locates
    // the face; the normal is carried for parity with datum-core but the centroid
    // alone uniquely identifies a box face.
    if (open_faces.empty() || (open_faces.size() % 6) != 0) {
      throw std::runtime_error(
          "shell: open-face keys must be a non-empty multiple of 6 doubles");
    }
    const std::size_t nkeys = open_faces.size() / 6;
    for (std::size_t i = 0; i < open_faces.size(); ++i) {
      if (!std::isfinite(open_faces[i])) {
        throw std::runtime_error("shell: non-finite open-face key");
      }
    }
    const TopoDS_Shape& solid = at(h);
    if (solid.IsNull()) {
      throw std::runtime_error("shell: base solid is null");
    }
    // For each resolved key, select the kernel face whose own centroid is NEAREST.
    // This is a pure, TopExp-ORDER-INDEPENDENT lookup: the deterministic SELECTION
    // (which tag -> which centroid) already happened in datum-core; the shim only
    // resolves a centroid to its concrete face. Matching the nearest of the box's 6
    // well-separated face centroids is unambiguous (a face-size epsilon guards it).
    //
    // The strict-`<` tie-break (keep the first TopExp hit on an EXACT distance tie) is
    // safe ONLY because the box's 6 face centroids are well-separated: each resolved
    // key lands at distance ~0 on exactly one of them and far from the rest, so a tie
    // can never occur (the 1e-3 mm miss check below proves the closest is unique).
    // CAVEAT for whoever extends the construction-tag catalog to NON-box primitives
    // (e.g. a cone, where two centroids could coincide): the canonical ordering would
    // then have to be enforced HERE in the matcher too, not only in the datum-core
    // selector — otherwise TopExp order could leak back in on a tie.
    TopTools_ListOfShape faces_to_remove;
    for (std::size_t k = 0; k < nkeys; ++k) {
      const double px = open_faces[6 * k + 0];
      const double py = open_faces[6 * k + 1];
      const double pz = open_faces[6 * k + 2];
      const gp_Pnt target(px, py, pz);
      TopoDS_Face best;
      double best_dist = 0.0;
      bool found = false;
      for (TopExp_Explorer ex(solid, TopAbs_FACE); ex.More(); ex.Next()) {
        const TopoDS_Face face = TopoDS::Face(ex.Current());
        GProp_GProps props;
        BRepGProp::SurfaceProperties(face, props);
        const gp_Pnt c = props.CentreOfMass();
        const double d = c.Distance(target);
        if (!found || d < best_dist) {
          best = face;
          best_dist = d;
          found = true;
        }
      }
      if (!found) {
        throw std::runtime_error("shell: the solid has no faces to open");
      }
      // The match must be CLOSE: a resolved centroid that lands far from every
      // kernel face means the upstream resolution disagrees with this geometry
      // (a programming error, never a silent wrong pick). 1e-3 mm is far below any
      // real feature yet well above kernel centroid jitter.
      if (best_dist > 1e-3) {
        throw std::runtime_error(
            "shell: a resolved open face did not match any face of the solid");
      }
      faces_to_remove.Append(best);
    }
    // Hollow inward: a NEGATIVE offset keeps the outer wall and removes material to
    // leave a `thickness` shell, with `faces_to_remove` left open (no wall there).
    BRepOffsetAPI_MakeThickSolid mk;
    mk.MakeThickSolidByJoin(solid, faces_to_remove, -thickness,
                            /*Tol=*/1.0e-3);
    mk.Build();
    // REQUIRE success: a thickness too large for the wall makes the offset fail.
    // Surface that as an Err (mapped to E0437 upstream), never a half-built shape.
    if (!mk.IsDone()) {
      throw std::runtime_error(
          "shell: the operation failed (the thickness is likely too large for the "
          "wall)");
    }
    TopoDS_Shape result = mk.Shape();
    if (result.IsNull()) {
      throw std::runtime_error("shell: produced a null solid");
    }
    // VERIFY the shell actually HOLLOWED the solid: a thickness too large for the
    // wall makes MakeThickSolidByJoin return IsDone() == true but with the solid
    // EFFECTIVELY UNCHANGED (it cannot offset, so it hands back the input volume) —
    // a SILENT no-op the kernel does not flag. Require the result to have STRICTLY
    // LESS volume than the input (material was removed); otherwise the wall is too
    // thick and we reject it (mapped to E0437 upstream), never a silent wrong shape.
    GProp_GProps in_props;
    BRepGProp::VolumeProperties(solid, in_props);
    GProp_GProps out_props;
    BRepGProp::VolumeProperties(result, out_props);
    const double in_vol = in_props.Mass();
    const double out_vol = out_props.Mass();
    if (!(out_vol > 0.0) || out_vol >= in_vol * (1.0 - 1.0e-6)) {
      throw std::runtime_error(
          "shell: the wall is too thick — the solid could not be hollowed (the "
          "result removed no material)");
    }
    shapes.push_back(result);
    return shapes.size() - 1;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT shell: ") + e.GetMessageString());
  } catch (const std::exception& e) {
    // Preserve shell's own validation messages (a std::runtime_error is not a
    // Standard_Failure, so without this it would be masked as "unknown").
    throw std::runtime_error(std::string("shell: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT shell: unknown C++ exception");
  }
}

// Select, for each resolved [midpoint, length] edge key, the kernel edge of `solid`
// whose own midpoint is NEAREST, and append it to `selected`. This is a pure,
// TopExp-ORDER-INDEPENDENT lookup: the deterministic SELECTION (which tag -> which
// midpoints) already happened in datum-core; the shim only resolves a midpoint to its
// concrete edge. The box's 12 edge midpoints are well-separated, so the nearest match
// is unambiguous (a 1e-3 mm epsilon guards a mismatch). Throws if a key matches no
// edge within tolerance (the upstream resolution disagrees with this geometry — a
// programming error, never a silent wrong pick).
//
// As in the shell face matcher, the strict-`<` tie-break is safe ONLY because the box's
// 12 edge midpoints are well-separated (no two coincide). If the catalog grows to a
// primitive whose edge midpoints could tie, the canonical ordering must be enforced
// HERE too, not just in the datum-core selector, so TopExp order can never leak in.
static void select_edges_by_keys(const TopoDS_Shape& solid,
                                 rust::Slice<const double> edges,
                                 TopTools_ListOfShape& selected) {
  // Each edge key is 4 doubles: [px, py, pz, length]. The midpoint locates the edge.
  if (edges.empty() || (edges.size() % 4) != 0) {
    throw std::runtime_error(
        "fillet/chamfer_edges: edge keys must be a non-empty multiple of 4 doubles");
  }
  for (std::size_t i = 0; i < edges.size(); ++i) {
    if (!std::isfinite(edges[i])) {
      throw std::runtime_error("fillet/chamfer_edges: non-finite edge key");
    }
  }
  const std::size_t nkeys = edges.size() / 4;
  for (std::size_t k = 0; k < nkeys; ++k) {
    const gp_Pnt target(edges[4 * k + 0], edges[4 * k + 1], edges[4 * k + 2]);
    TopoDS_Edge best;
    double best_dist = 0.0;
    bool found = false;
    for (TopExp_Explorer ex(solid, TopAbs_EDGE); ex.More(); ex.Next()) {
      const TopoDS_Edge edge = TopoDS::Edge(ex.Current());
      GProp_GProps props;
      BRepGProp::LinearProperties(edge, props);
      const gp_Pnt c = props.CentreOfMass();
      const double d = c.Distance(target);
      if (!found || d < best_dist) {
        best = edge;
        best_dist = d;
        found = true;
      }
    }
    if (!found) {
      throw std::runtime_error("fillet/chamfer_edges: the solid has no edges");
    }
    // The match must be CLOSE: a resolved midpoint that lands far from every kernel
    // edge means the upstream resolution disagrees with this geometry. 1e-3 mm is far
    // below any real feature yet well above kernel jitter.
    if (best_dist > 1e-3) {
      throw std::runtime_error(
          "fillet/chamfer_edges: a resolved edge did not match any edge of the solid");
    }
    selected.Append(best);
  }
}

std::size_t OcctCtx::fillet_edges(std::size_t h, rust::Slice<const double> edges,
                                  double radius) {
  try {
    if (!std::isfinite(radius) || radius <= 0.0) {
      throw std::runtime_error("fillet_edges: radius must be positive and finite");
    }
    const TopoDS_Shape& solid = at(h);
    if (solid.IsNull()) {
      throw std::runtime_error("fillet_edges: base solid is null");
    }
    TopTools_ListOfShape selected;
    select_edges_by_keys(solid, edges, selected);
    // Add ONLY the selected edges to the SAME BRepFilletAPI_MakeFillet the all-edges
    // fillet uses — a subset, the smallest kernel delta.
    BRepFilletAPI_MakeFillet mk(solid);
    for (TopTools_ListOfShape::Iterator it(selected); it.More(); it.Next()) {
      mk.Add(radius, TopoDS::Edge(it.Value()));
    }
    mk.Build();
    // REQUIRE success: a radius too large for the smallest SELECTED edge makes the
    // fillet fail to converge. Surface that as an Err (mapped to E0436 upstream),
    // never a half-built / invalid shape.
    if (!mk.IsDone()) {
      throw std::runtime_error(
          "fillet_edges: the operation failed (the radius is likely too large for "
          "the smallest selected edge)");
    }
    TopoDS_Shape result = mk.Shape();
    if (result.IsNull()) {
      throw std::runtime_error("fillet_edges: produced a null solid");
    }
    shapes.push_back(result);
    return shapes.size() - 1;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT fillet_edges: ") +
                             e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("fillet_edges: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT fillet_edges: unknown C++ exception");
  }
}

std::size_t OcctCtx::chamfer_edges(std::size_t h, rust::Slice<const double> edges,
                                   double distance) {
  try {
    if (!std::isfinite(distance) || distance <= 0.0) {
      throw std::runtime_error("chamfer_edges: distance must be positive and finite");
    }
    const TopoDS_Shape& solid = at(h);
    if (solid.IsNull()) {
      throw std::runtime_error("chamfer_edges: base solid is null");
    }
    TopTools_ListOfShape selected;
    select_edges_by_keys(solid, edges, selected);
    // Add ONLY the selected edges to the SAME BRepFilletAPI_MakeChamfer the all-edges
    // chamfer uses. Add(dist, edge) is the symmetric chamfer (same setback on both
    // adjacent faces).
    BRepFilletAPI_MakeChamfer mk(solid);
    for (TopTools_ListOfShape::Iterator it(selected); it.More(); it.Next()) {
      mk.Add(distance, TopoDS::Edge(it.Value()));
    }
    mk.Build();
    if (!mk.IsDone()) {
      throw std::runtime_error(
          "chamfer_edges: the operation failed (the distance is likely too large for "
          "the smallest selected edge)");
    }
    TopoDS_Shape result = mk.Shape();
    if (result.IsNull()) {
      throw std::runtime_error("chamfer_edges: produced a null solid");
    }
    shapes.push_back(result);
    return shapes.size() - 1;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT chamfer_edges: ") +
                             e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("chamfer_edges: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT chamfer_edges: unknown C++ exception");
  }
}

std::size_t OcctCtx::sweep(std::size_t h, std::size_t kind, double radius,
                           double angle, rust::Slice<const double> path_pts) {
  try {
    // Build the spine as an EXACT curve the lowerer parameterized: a true arc edge
    // (kind 0) or a B-spline interpolated through the §3 fixed-resolution samples
    // (kind 1, a helix). A true arc spine sweeps a true torus segment; a polyline
    // spine would mis-measure on its kinks.
    TopoDS_Edge spine_edge;
    if (kind == 0) {
      // ARC: a circular arc of `radius` swept through `angle` (rad) in the X-Z plane,
      // origin -> (r(1-cos a), 0, r sin a), centre (radius, 0, 0). Build it from three
      // points (start, mid, end) — robust and exactly on the circle.
      if (!std::isfinite(radius) || radius <= 0.0 || !std::isfinite(angle) ||
          angle <= 0.0) {
        throw std::runtime_error("sweep: degenerate arc parameters");
      }
      const gp_Pnt p0(0.0, 0.0, 0.0);
      const gp_Pnt pm(radius * (1.0 - std::cos(angle * 0.5)), 0.0,
                      radius * std::sin(angle * 0.5));
      const gp_Pnt p1(radius * (1.0 - std::cos(angle)), 0.0,
                      radius * std::sin(angle));
      GC_MakeArcOfCircle mkarc(p0, pm, p1);
      if (!mkarc.IsDone()) {
        throw std::runtime_error("sweep: could not build the arc spine");
      }
      BRepBuilderAPI_MakeEdge mke(mkarc.Value());
      if (!mke.IsDone()) {
        throw std::runtime_error("sweep: could not build the arc edge");
      }
      spine_edge = mke.Edge();
    } else {
      // HELIX (or any sampled spine): interpolate a smooth C2 B-spline through the
      // sample points. The sampling is exact + deterministic (computed in datum-core);
      // the B-spline gives a smooth frame so MakePipeShell measures correctly.
      if (path_pts.size() < 6 || (path_pts.size() % 3) != 0) {
        throw std::runtime_error("sweep: path needs at least two (x, y, z) points");
      }
      const std::size_t npts = path_pts.size() / 3;
      TColgp_Array1OfPnt pts(1, static_cast<Standard_Integer>(npts));
      for (std::size_t i = 0; i < npts; ++i) {
        const double x = path_pts[3 * i];
        const double y = path_pts[3 * i + 1];
        const double z = path_pts[3 * i + 2];
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
          throw std::runtime_error("sweep: non-finite path point");
        }
        pts.SetValue(static_cast<Standard_Integer>(i + 1), gp_Pnt(x, y, z));
      }
      GeomAPI_PointsToBSpline fit(pts);
      Handle(Geom_BSplineCurve) curve = fit.Curve();
      if (curve.IsNull()) {
        throw std::runtime_error("sweep: could not fit the path spline");
      }
      BRepBuilderAPI_MakeEdge mke(curve);
      if (!mke.IsDone()) {
        throw std::runtime_error("sweep: could not build the path edge");
      }
      spine_edge = mke.Edge();
    }
    BRepBuilderAPI_MakeWire wire(spine_edge);
    if (!wire.IsDone()) {
      throw std::runtime_error("sweep: could not build the path wire");
    }
    // The profile is a planar FACE; MakePipeShell wants the section as a WIRE. Take
    // the face's outer wire (the profile boundary).
    const TopoDS_Shape& face = at(h);
    if (face.IsNull() || face.ShapeType() != TopAbs_FACE) {
      throw std::runtime_error("sweep: profile is not a face");
    }
    TopExp_Explorer wexp(face, TopAbs_WIRE);
    if (!wexp.More()) {
      throw std::runtime_error("sweep: profile face has no wire");
    }
    const TopoDS_Wire section = TopoDS::Wire(wexp.Current());
    // Sweep the section along the spine. SetMode(IsFrenet) gives a smooth frame that
    // tracks the curve (so a circular spine sweeps a true torus segment). MakeSolid
    // caps the ends into a solid. REQUIRE IsDone() at every stage — a
    // self-intersecting sweep (a bend tighter than the section) fails here, never a
    // half-built shape.
    BRepOffsetAPI_MakePipeShell mk(wire.Wire());
    mk.SetMode(/*IsFrenet=*/Standard_True);
    mk.Add(section);
    mk.Build();
    if (!mk.IsDone()) {
      throw std::runtime_error(
          "sweep: the pipe operation failed (the path likely bends tighter than the "
          "section)");
    }
    if (!mk.MakeSolid()) {
      throw std::runtime_error("sweep: could not cap the swept shell into a solid");
    }
    TopoDS_Shape solid = mk.Shape();
    if (solid.IsNull()) {
      throw std::runtime_error("sweep: produced a null solid");
    }
    shapes.push_back(solid);
    return shapes.size() - 1;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT sweep: ") + e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("sweep: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT sweep: unknown C++ exception");
  }
}

std::size_t OcctCtx::loft(rust::Slice<const std::size_t> sections) {
  try {
    // A loft needs >= 2 sections to blend. The lowerer already rejects a <2-section
    // loft (E0442), but the boundary re-guards so a direct caller cannot FAULT the
    // kernel.
    if (sections.size() < 2) {
      throw std::runtime_error("loft: needs at least two sections");
    }
    BRepOffsetAPI_ThruSections mk(/*isSolid=*/Standard_True, /*ruled=*/Standard_False);
    for (std::size_t i = 0; i < sections.size(); ++i) {
      const TopoDS_Shape& face = at(sections[i]);
      if (face.IsNull() || face.ShapeType() != TopAbs_FACE) {
        throw std::runtime_error("loft: a section is not a face");
      }
      // ThruSections blends WIRES; take each placed face's outer boundary wire.
      TopExp_Explorer wexp(face, TopAbs_WIRE);
      if (!wexp.More()) {
        throw std::runtime_error("loft: a section face has no wire");
      }
      mk.AddWire(TopoDS::Wire(wexp.Current()));
    }
    mk.Build();
    if (!mk.IsDone()) {
      throw std::runtime_error(
          "loft: the operation failed (the sections are likely incompatible)");
    }
    TopoDS_Shape solid = mk.Shape();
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
    // A non-finite measurement (NaN/Inf) must NOT clamp to "zero overlap": `NaN > 0.0`
    // is false, so the clamp below would report NO interference — a caller (the channel
    // verifier, the discharge engine) would read that as a clean clear. Surface it as an
    // error so it becomes Indeterminate, never a silent false pass.
    if (!std::isfinite(vol)) {
      throw std::runtime_error("common_volume: non-finite intersection measurement");
    }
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

double OcctCtx::bounding_extent(std::size_t h, double dx, double dy, double dz) {
  try {
    // A non-finite/zero direction has no projection axis; reject before OCCT so it
    // surfaces as a clean Err (like `volume` / `distance`), never a crash or a
    // fabricated number across the FFI.
    if (!std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(dz)) {
      throw std::runtime_error("bounding_extent: the direction must be finite");
    }
    const double len = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (len < 1e-12) {
      throw std::runtime_error(
          "bounding_extent: the direction must be non-zero");
    }
    const TopoDS_Shape& shape = at(h);
    if (shape.IsNull()) {
      throw std::runtime_error("bounding_extent: shape is null");
    }
    Bnd_Box box;
    BRepBndLib::Add(shape, box);
    if (box.IsVoid()) {
      throw std::runtime_error(
          "bounding_extent: the shape has an empty bounding box");
    }
    Standard_Real xmin, ymin, zmin, xmax, ymax, zmax;
    box.Get(xmin, ymin, zmin, xmax, ymax, zmax);
    // Normalize the direction and project all 8 box corners onto it; the extent is
    // (max projection - min projection). For an axis-aligned direction this is just
    // the box side length, but the projection handles ANY unit direction (the sweep
    // axis need not be a global axis).
    const double nx = dx / len, ny = dy / len, nz = dz / len;
    const double xs[2] = {xmin, xmax};
    const double ys[2] = {ymin, ymax};
    const double zs[2] = {zmin, zmax};
    double pmin = 0.0, pmax = 0.0;
    bool first = true;
    for (int i = 0; i < 2; ++i) {
      for (int j = 0; j < 2; ++j) {
        for (int k = 0; k < 2; ++k) {
          const double p = xs[i] * nx + ys[j] * ny + zs[k] * nz;
          if (first || p < pmin) pmin = p;
          if (first || p > pmax) pmax = p;
          first = false;
        }
      }
    }
    const double extent = pmax - pmin;
    if (!std::isfinite(extent)) {
      throw std::runtime_error(
          "bounding_extent: measured a non-finite extent");
    }
    return extent;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT bounding_extent: ") +
                             e.GetMessageString());
  } catch (const std::exception& e) {
    // Preserve bounding_extent's own validation messages (a std::runtime_error is not
    // a Standard_Failure, so without this it would be masked as "unknown").
    throw std::runtime_error(std::string("bounding_extent: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT bounding_extent: unknown C++ exception");
  }
}

// A DETERMINISTIC FNV-1a (64-bit) hash of a file's BYTES, rendered as 16-char
// lowercase hex — IDENTICAL to datum-core's `fnv1a_hex` (same offset basis / prime /
// formatting), so the recorded hash is stable and reproducible across both sides.
// Throws std::runtime_error if the file cannot be opened/read (mapped to E0445/E0446
// upstream). Pinning the bytes into the build is the determinism rule (Pillar 5 §4.2).
static std::string hash_file_bytes(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    throw std::runtime_error("could not open asset for hashing");
  }
  std::uint64_t hash = 0xcbf29ce484222325ULL;
  char buf[65536];
  while (in) {
    in.read(buf, sizeof(buf));
    std::streamsize n = in.gcount();
    for (std::streamsize i = 0; i < n; ++i) {
      hash ^= static_cast<std::uint8_t>(buf[i]);
      hash *= 0x100000001b3ULL;
    }
  }
  if (in.bad()) {
    throw std::runtime_error("I/O error while hashing asset bytes");
  }
  char hex[17];
  std::snprintf(hex, sizeof(hex), "%016llx", static_cast<unsigned long long>(hash));
  return std::string(hex, 16);
}

ImportResult import_step(OcctCtx& ctx, rust::Str path) {
  try {
    const std::string p = to_std(path);
    // Hash the BYTES first (also validates the file is openable) — the content
    // hash pins the exact asset that is built (Pillar 5 §4.2).
    std::string hash = hash_file_bytes(p);
    STEPControl_Reader reader;
    // ReadFile -> gate on IFSelect_RetDone: a missing/unreadable/malformed STEP
    // never proceeds (throws -> a Rust Err), never a half/null shape.
    if (reader.ReadFile(p.c_str()) != IFSelect_RetDone) {
      throw std::runtime_error("STEP read failed (file missing or malformed)");
    }
    // TransferRoots returns the number of transferred roots; zero means no solid.
    if (reader.TransferRoots() < 1) {
      throw std::runtime_error("STEP transfer produced no solid");
    }
    TopoDS_Shape shape = reader.OneShape();
    if (shape.IsNull()) {
      throw std::runtime_error("STEP read produced a null shape");
    }
    ImportResult r;
    r.handle = ctx.shapes.size();
    r.hash = rust::String(hash);
    ctx.shapes.push_back(shape);
    return r;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT STEP import: ") +
                             e.GetMessageString());
  } catch (const std::exception&) {
    throw; // already a std::runtime_error with a clear message
  } catch (...) {
    throw std::runtime_error("OCCT STEP import: unknown C++ exception");
  }
}

ImportResult import_stl(OcctCtx& ctx, rust::Str path) {
  try {
    const std::string p = to_std(path);
    std::string hash = hash_file_bytes(p);
    // StlAPI_Reader reads the mesh into a TopoDS_Shape (a shell of triangle faces),
    // which is measurable (bbox/volume) and exportable. A missing/unreadable/
    // malformed file leaves the shape null, which we reject (-> a Rust Err).
    TopoDS_Shape shape;
    StlAPI_Reader reader;
    if (!reader.Read(shape, p.c_str()) || shape.IsNull()) {
      throw std::runtime_error("STL read failed (file missing, malformed, or empty)");
    }
    ImportResult r;
    r.handle = ctx.shapes.size();
    r.hash = rust::String(hash);
    ctx.shapes.push_back(shape);
    return r;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT STL import: ") +
                             e.GetMessageString());
  } catch (const std::exception&) {
    throw;
  } catch (...) {
    throw std::runtime_error("OCCT STL import: unknown C++ exception");
  }
}

// A resolved mate-feature candidate: its measured diameter (mm), axial depth (mm), the
// face area (the §3 DOMINANCE term — the largest feature wins), and a canonical geometric
// key (centroid, the ε-tie-break term so the SAME part always names the SAME feature, never
// TopExp order).
struct MateCandidate {
  double diameter;
  double depth;
  double area;
  double cx, cy, cz; // centroid, the canonical tie-break key
};

// A strict canonical ordering of two within-ε-area candidates by centroid (z, then y,
// then x), mirroring datum-core's §3 face tie-break. Returns true if `a` sorts BEFORE
// `b`. Two candidates whose centroids agree on all three axes are canonically EQUAL
// (an unbreakable tie — the E0451 ambiguity case).
static bool canonical_before(const MateCandidate& a, const MateCandidate& b) {
  if (a.cz != b.cz) return a.cz < b.cz;
  if (a.cy != b.cy) return a.cy < b.cy;
  return a.cx < b.cx;
}

// Whether two candidates are canonically INDISTINGUISHABLE: same centroid on all three
// axes (so neither `canonical_before(a,b)` nor `canonical_before(b,a)` holds). A pair
// that is within the area ε-band AND canonically equal is a genuine, unbreakable
// ambiguity (E0451) — including two identical-diameter twins at the SAME location.
static bool canonical_equal(const MateCandidate& a, const MateCandidate& b) {
  return a.cz == b.cz && a.cy == b.cy && a.cx == b.cx;
}

MateResult measure_mate(OcctCtx& ctx, std::size_t h, std::uint8_t mate_code) {
  try {
    const TopoDS_Shape& solid = ctx.at(h);
    if (solid.IsNull()) {
      throw std::runtime_error("E0450: the imported solid is null");
    }
    // Gather the candidate analytic faces matching the requested mate kind:
    //   0 (outer) / 1 (bore): CYLINDRICAL faces (we tell outer from bore by orientation);
    //   2 (face):             PLANAR faces (the seating flat).
    // The DETERMINISTIC §3 rule picks the candidate of MAXIMUM AREA (the dominant
    // feature), breaking an exact-area tie by the canonical centroid key — never TopExp
    // order. A second candidate within ε of the max area is an AMBIGUOUS mate (E0451).
    std::vector<MateCandidate> candidates;
    for (TopExp_Explorer ex(solid, TopAbs_FACE); ex.More(); ex.Next()) {
      const TopoDS_Face face = TopoDS::Face(ex.Current());
      BRepAdaptor_Surface surf(face);
      const GeomAbs_SurfaceType st = surf.GetType();
      GProp_GProps aprops;
      BRepGProp::SurfaceProperties(face, aprops);
      const double area = aprops.Mass();
      const gp_Pnt c = aprops.CentreOfMass();
      if ((mate_code == 0 || mate_code == 1) && st == GeomAbs_Cylinder) {
        const gp_Cylinder cyl = surf.Cylinder();
        const double diameter = 2.0 * cyl.Radius();
        // The cylinder's axial extent (depth) from the face's parametric V-range.
        const double depth = std::fabs(surf.LastVParameter() - surf.FirstVParameter());
        // Outer vs bore: a cylindrical face's surface normal points OUTWARD from the
        // material on an outer boss and INWARD on a bore. Use the face orientation: a
        // FORWARD cylinder is convex/outer, a REVERSED one is concave/inner. (We keep
        // BOTH and let the area+orientation filter below select.)
        const bool is_outer = (face.Orientation() == TopAbs_FORWARD);
        const bool want_outer = (mate_code == 0);
        if (is_outer == want_outer) {
          candidates.push_back({diameter, depth, area, c.X(), c.Y(), c.Z()});
        }
      } else if (mate_code == 2 && st == GeomAbs_Plane) {
        // A planar seating face: its characteristic "diameter" is the inscribed-circle
        // diameter of its bbox footprint (the smaller of its two in-plane extents),
        // measured from the face's UV parameter range.
        const double du = std::fabs(surf.LastUParameter() - surf.FirstUParameter());
        const double dv = std::fabs(surf.LastVParameter() - surf.FirstVParameter());
        const double diameter = std::min(du, dv);
        candidates.push_back({diameter, 0.0, area, c.X(), c.Y(), c.Z()});
      }
    }
    if (candidates.empty()) {
      // No analytic feature of the requested kind: a zero-match mate (E0450), OR — when
      // the solid has NO analytic faces at all (an STL mesh of planar facets has many
      // tiny planes but no cylinder) — the STL-no-clean-feature case (E0448). Detect the
      // latter: a cylinder/bore request on a solid with zero cylindrical faces but many
      // facet planes is the STL case.
      std::size_t cyl_faces = 0, plane_faces = 0, total_faces = 0;
      for (TopExp_Explorer ex(solid, TopAbs_FACE); ex.More(); ex.Next()) {
        ++total_faces;
        BRepAdaptor_Surface surf(TopoDS::Face(ex.Current()));
        if (surf.GetType() == GeomAbs_Cylinder) ++cyl_faces;
        else if (surf.GetType() == GeomAbs_Plane) ++plane_faces;
      }
      if ((mate_code == 0 || mate_code == 1) && cyl_faces == 0 && plane_faces > 12) {
        throw std::runtime_error(
            "E0448: the imported solid has no analytic cylindrical mate feature (a facet "
            "mesh / STL has no clean cylindrical face to name)");
      }
      throw std::runtime_error(
          "E0450: no mate feature of the requested kind on the imported solid");
    }
    // Pick the dominant feature. The §3 rule is area-dominance, but kernel area has
    // JITTER across OCCT versions, so a pure max-area pick (or one that only tie-breaks
    // on EXACT float-equal area) could let the larger-by-a-hair candidate win and flip
    // across versions. Instead: find the max area, define an ε-band around it, and WITHIN
    // that band ALWAYS apply the canonical centroid tie-break — so two candidates whose
    // areas differ only by jitter are ordered by their stable centroids, not by the jitter.
    // ε-band on area: a relative 0.1% tolerance, well above kernel jitter yet far below a
    // meaningful feature difference.
    double max_area = candidates[0].area;
    for (std::size_t i = 1; i < candidates.size(); ++i) {
      if (candidates[i].area > max_area) max_area = candidates[i].area;
    }
    const double eps = max_area * 1e-3;
    // The winner is the candidate within ε of the max area that sorts FIRST canonically.
    std::size_t best = 0;
    bool best_set = false;
    for (std::size_t i = 0; i < candidates.size(); ++i) {
      if (std::fabs(candidates[i].area - max_area) > eps) continue; // outside the band
      if (!best_set || canonical_before(candidates[i], candidates[best])) {
        best = i;
        best_set = true;
      }
    }
    // AMBIGUITY (E0451): another candidate is within ε of the max area AND canonically
    // EQUAL to the winner (same centroid on all three axes) — an unbreakable tie, so we
    // cannot deterministically name one over the other. This now also catches identical
    // same-diameter twins that coincide; distinct competitors (different centroid) are
    // resolved by the canonical tie-break above, never a silent jitter-dependent pick.
    for (std::size_t i = 0; i < candidates.size(); ++i) {
      if (i == best) continue;
      if (std::fabs(candidates[i].area - max_area) <= eps &&
          canonical_equal(candidates[i], candidates[best])) {
        throw std::runtime_error(
            "E0451: the mate feature is ambiguous — two equally-dominant features at the "
            "same location (the part has no single distinguishable mating envelope)");
      }
    }
    MateResult r;
    r.diameter = candidates[best].diameter;
    r.depth = candidates[best].depth;
    if (!std::isfinite(r.diameter) || r.diameter <= 0.0) {
      throw std::runtime_error(
          "E0450: the resolved mate feature has no positive measurable diameter");
    }
    return r;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("E0450: OCCT measure_mate: ") +
                             e.GetMessageString());
  } catch (const std::exception&) {
    throw; // already a std::runtime_error with an E-code-tagged message
  } catch (...) {
    throw std::runtime_error("E0450: OCCT measure_mate: unknown C++ exception");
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
