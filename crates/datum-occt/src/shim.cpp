// Implementation of the OCCT shim. See shim.h.
//
// Every public method wraps its OCCT calls in a try/catch that turns a
// Standard_Failure into a std::runtime_error, so cxx surfaces it as a Rust Err.
// Input dimensions are validated *before* calling OCCT (OCCT would otherwise
// throw or, worse, build a degenerate shape), so untrusted parametric input
// can never crash the kernel.

#include "src/shim.h"

#include <stdexcept>
#include <string>

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <Message.hxx>
#include <Message_Messenger.hxx>
#include <Message_PrinterOStream.hxx>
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
    if (!(diameter > 0.0) || !(height > 0.0)) {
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
  }
}

std::size_t OcctCtx::box3(double dx, double dy, double dz) {
  try {
    if (!(dx > 0.0) || !(dy > 0.0) || !(dz > 0.0)) {
      throw std::runtime_error("box: all extents must be positive and finite");
    }
    TopoDS_Shape s = BRepPrimAPI_MakeBox(dx, dy, dz).Shape();
    shapes.push_back(s);
    return shapes.size() - 1;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT box: ") + e.GetMessageString());
  }
}

std::size_t OcctCtx::cut(std::size_t a, std::size_t b) {
  try {
    TopoDS_Shape s = BRepAlgoAPI_Cut(at(a), at(b)).Shape();
    shapes.push_back(s);
    return shapes.size() - 1;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT cut: ") + e.GetMessageString());
  }
}

std::size_t OcctCtx::fuse(std::size_t a, std::size_t b) {
  try {
    TopoDS_Shape s = BRepAlgoAPI_Fuse(at(a), at(b)).Shape();
    shapes.push_back(s);
    return shapes.size() - 1;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT fuse: ") + e.GetMessageString());
  }
}

std::size_t OcctCtx::translate(std::size_t h, double dx, double dy, double dz) {
  try {
    gp_Trsf t;
    t.SetTranslation(gp_Vec(dx, dy, dz));
    // copy = true so the original shape in the arena is untouched.
    TopoDS_Shape s = BRepBuilderAPI_Transform(at(h), t, true).Shape();
    shapes.push_back(s);
    return shapes.size() - 1;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT translate: ") +
                             e.GetMessageString());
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
  }
}

std::size_t OcctCtx::write_stl(std::size_t h, rust::Str path, double deflection) {
  try {
    if (!(deflection > 0.0)) {
      throw std::runtime_error("STL: linear deflection must be positive");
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
  }
}

std::unique_ptr<OcctCtx> new_ctx() {
  // Silence OCCT's console chatter (e.g. STEP transfer statistics) so the CLI's
  // stdout stays clean and machine-parseable.
  Message::DefaultMessenger()->RemovePrinters(
      STANDARD_TYPE(Message_PrinterOStream));
  return std::make_unique<OcctCtx>();
}

} // namespace datum_occt
