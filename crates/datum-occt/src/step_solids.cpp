// Whether the solids of a STEP file are solids once they are read.
//
// A file may call triangles a solid that do not close, or that run through one another. Its faces
// stay, as a surface (facets.cpp). But who asks for the solids of a file, the members of an assembly or
// a part by its name, looks for solids, and would leave out the rest without a word. What a file calls a
// solid is a body of the design, or an error that names it. What it calls a surface may be left over
// from the construction, as in many a supplier's file: it is left out, and named.

#include "src/step_solids.h"

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <Interface_InterfaceModel.hxx>
#include <STEPControl_Reader.hxx>
#include <StepBasic_Product.hxx>
#include <StepBasic_ProductDefinition.hxx>
#include <StepBasic_ProductDefinitionFormation.hxx>
#include <TCollection_HAsciiString.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_DataMapOfShapeInteger.hxx>
#include <TopoDS_Shape.hxx>
#include <TransferBRep.hxx>
#include <Transfer_TransientProcess.hxx>
#include <XSControl_TransferReader.hxx>
#include <XSControl_WorkSession.hxx>

#include "src/facets.h"

namespace datum_occt {
namespace {

// `shape` where it stands in no assembly.
TopoDS_Shape alone(const TopoDS_Shape& shape) {
  return shape.Located(TopLoc_Location()).Oriented(TopAbs_FORWARD);
}

// The names of the products that `bodies`, all of one kind, belong to, in quotes: of those that hold a
// body the one with the fewest of that kind.
std::vector<std::string> products_of(const std::vector<TopoDS_Shape>& bodies,
                                     const STEPControl_Reader& reader) {
  const Handle(Transfer_TransientProcess) made = reader.WS()->TransferReader()->TransientProcess();
  const Handle(Interface_InterfaceModel) model = reader.WS()->Model();
  struct Product {
    std::string name = "a product without a name";
    std::size_t fewest = std::numeric_limits<std::size_t>::max();
  };
  std::vector<Product> found(bodies.size());
  TopTools_DataMapOfShapeInteger number;
  for (std::size_t k = 0; k < bodies.size(); ++k) {
    number.Bind(alone(bodies[k]), static_cast<int>(k));
  }
  for (int i = 1; !bodies.empty() && i <= model->NbEntities(); ++i) {
    const auto product = Handle(StepBasic_ProductDefinition)::DownCast(model->Value(i));
    if (product.IsNull() || product->Formation().IsNull() ||
        product->Formation()->OfProduct().IsNull()) {
      continue;
    }
    const TopoDS_Shape shape = TransferBRep::ShapeResult(made, product);
    std::size_t all = 0;
    std::vector<int> held;
    for (TopExp_Explorer ex(shape, bodies.front().ShapeType()); ex.More(); ex.Next()) {
      ++all;
      if (const int* k = number.Seek(alone(ex.Current()))) {
        held.push_back(*k);
      }
    }
    const Handle(TCollection_HAsciiString) called = product->Formation()->OfProduct()->Name();
    for (const int k : held) {
      Product& of = found[static_cast<std::size_t>(k)];
      if (all < of.fewest && !called.IsNull() && !called->IsEmpty()) {
        of = {"`" + std::string(called->ToCString()) + "`", all};
      }
    }
  }
  std::vector<std::string> names;
  for (const TopoDS_Shape& body : bodies) {
    names.push_back(found[static_cast<std::size_t>(number.Find(alone(body)))].name);
  }
  return names;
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
                                 products_of({lost.body}, reader).front() +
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

std::vector<std::string> products_with_surfaces(const TopoDS_Shape& read,
                                                const STEPControl_Reader& reader) {
  std::vector<TopoDS_Shape> loose;
  for (TopExp_Explorer ex(read, TopAbs_FACE, TopAbs_SOLID); ex.More(); ex.Next()) {
    loose.push_back(ex.Current());
  }
  std::vector<std::string> names;
  for (const std::string& name : products_of(loose, reader)) {
    if (std::find(names.begin(), names.end(), name) == names.end()) {
      names.push_back(name);
    }
  }
  return names;
}

}  // namespace datum_occt
