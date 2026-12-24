// Whether the solids of a STEP file are solids once they are read.
//
// A file may call triangles a solid that do not close, or that run through one another. Its faces
// stay, as a surface (facets.cpp). But who asks for the solids of a file, the members of an assembly or
// a part by its name, looks for solids, and would leave out the rest without a word. What stands in a
// file is a body of the design, or an error that names it.

#include "src/step_solids.h"

#include <limits>
#include <stdexcept>
#include <string>

#include <Interface_InterfaceModel.hxx>
#include <STEPControl_Reader.hxx>
#include <StepBasic_Product.hxx>
#include <StepBasic_ProductDefinition.hxx>
#include <StepBasic_ProductDefinitionFormation.hxx>
#include <TCollection_HAsciiString.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS_Shape.hxx>
#include <TransferBRep.hxx>
#include <Transfer_TransientProcess.hxx>
#include <XSControl_TransferReader.hxx>
#include <XSControl_WorkSession.hxx>

#include "src/facets.h"

namespace datum_occt {
namespace {

// The name of the product that `body` belongs to, in quotes: of those that hold it the one with the
// fewest bodies.
std::string product_of(const TopoDS_Shape& body, const STEPControl_Reader& reader) {
  const Handle(Transfer_TransientProcess) made = reader.WS()->TransferReader()->TransientProcess();
  const Handle(Interface_InterfaceModel) model = reader.WS()->Model();
  std::string name;
  std::size_t fewest = std::numeric_limits<std::size_t>::max();
  for (int i = 1; i <= model->NbEntities(); ++i) {
    const auto product = Handle(StepBasic_ProductDefinition)::DownCast(model->Value(i));
    if (product.IsNull() || product->Formation().IsNull() ||
        product->Formation()->OfProduct().IsNull()) {
      continue;
    }
    const TopoDS_Shape shape = TransferBRep::ShapeResult(made, product);
    std::size_t bodies = 0;
    bool holds = false;
    for (TopExp_Explorer ex(shape, body.ShapeType()); ex.More(); ex.Next()) {
      ++bodies;
      holds = holds || ex.Current().IsPartner(body);
    }
    const Handle(TCollection_HAsciiString) called = product->Formation()->OfProduct()->Name();
    if (holds && bodies < fewest && !called.IsNull()) {
      fewest = bodies;
      name = called->ToCString();
    }
  }
  return name.empty() ? "a product without a name" : "`" + name + "`";
}

// Throws where a body in `read` is among those that `facets` lost: `gone`, only where nothing is left.
void require(const TopoDS_Shape& read, const Facets& facets, const STEPControl_Reader& reader,
             const char* code, bool gone) {
  for (const Facets::Lost& lost : facets.lost()) {
    if (gone && !lost.gone) {
      continue;
    }
    for (TopExp_Explorer ex(read, lost.body.ShapeType()); ex.More(); ex.Next()) {
      if (ex.Current().IsPartner(lost.body)) {
        throw std::runtime_error(std::string(code) + "the body of " +
                                 product_of(lost.body, reader) +
                                 (lost.gone ? " is nothing: " : " is no solid: ") + lost.why);
      }
    }
  }
}

}  // namespace

void require_bodies(const TopoDS_Shape& read, const Facets& facets,
                    const STEPControl_Reader& reader, const char* code) {
  require(read, facets, reader, code, /*gone=*/true);
}

void require_solids(const TopoDS_Shape& read, const Facets& facets,
                    const STEPControl_Reader& reader, const char* code) {
  require(read, facets, reader, code, /*gone=*/false);
}

void require_no_surface(const TopoDS_Shape& read, const STEPControl_Reader& reader,
                        const char* code) {
  const TopExp_Explorer loose(read, TopAbs_FACE, TopAbs_SOLID);
  if (loose.More() && TopExp_Explorer(read, TopAbs_SOLID).More()) {
    throw std::runtime_error(std::string(code) + product_of(loose.Current(), reader) +
                             " has a surface that is no part of a solid, and it would be left out");
  }
}

}  // namespace datum_occt
