// What STEPConstruct makes of a product, a link in an assembly, units, colours and the header, as the text of a file.
// One case for each schema with each unit: {"schema":1..5,"unit":1..11,"output":TEXT}.
#include <cstdio>
#include <sstream>
#include <string>

#include <APIHeaderSection_MakeHeader.hxx>
#include <Quantity_Color.hxx>
#include <STEPConstruct_Assembly.hxx>
#include <STEPConstruct_ContextTool.hxx>
#include <STEPConstruct_Part.hxx>
#include <STEPConstruct_RenderingProperties.hxx>
#include <STEPConstruct_Styles.hxx>
#include <STEPConstruct_UnitContext.hxx>
#include <STEPControl_Controller.hxx>
#include <STEPControl_Reader.hxx>
#include <STEPEdit.hxx>
#include <StepBasic_ApplicationContext.hxx>
#include <StepBasic_ApplicationProtocolDefinition.hxx>
#include <StepBasic_ProductRelatedProductCategory.hxx>
#include <StepData_Protocol.hxx>
#include <StepData_StepModel.hxx>
#include <StepData_StepWriter.hxx>
#include <StepGeom_Axis2Placement3d.hxx>
#include <StepGeom_CartesianTransformationOperator3d.hxx>
#include <StepGeom_GeomRepContextAndGlobUnitAssCtxAndGlobUncertaintyAssCtx.hxx>
#include <StepRepr_NextAssemblyUsageOccurrence.hxx>
#include <StepShape_ContextDependentShapeRepresentation.hxx>
#include <StepShape_ShapeDefinitionRepresentation.hxx>
#include <StepShape_ShapeRepresentation.hxx>
#include <StepRepr_RepresentationItem.hxx>
#include <StepVisual_Colour.hxx>
#include <StepVisual_SurfaceStyleRenderingWithProperties.hxx>
#include <TCollection_HAsciiString.hxx>

static std::string json(const std::string& bytes) {
  std::string out = "\"";
  for (const char c : bytes) {
    if (c == '\n') {
      out += "\\n";
      continue;
    }
    if (c == '"' || c == '\\') out += '\\';
    out += c;
  }
  return out + "\"";
}

static Handle(TCollection_HAsciiString) text(const char* s) { return new TCollection_HAsciiString(s); }

int main() {
  STEPControl_Reader keep;
  const Handle(StepData_Protocol) protocol = Handle(StepData_Protocol)::DownCast(STEPEdit::Protocol());
  std::printf("{\"oracle\":\"step_construct\",\"occt\":\"8.0.2\",\"cases\":[");
  const char* sep = "\n";
  int links = 0;
  for (const int schema : {1, 2, 4, 5}) {
    for (const int unit : {1, 2, 4, 5, 6, 7, 8, 9, 10, 11}) {
      Handle(StepData_StepModel) model = new StepData_StepModel;
      model->SetProtocol(protocol);
      model->InternalParameters.WriteSchema = static_cast<DESTEP_Parameters::WriteMode_StepSchema>(schema);
      model->InternalParameters.WriteUnit = static_cast<UnitsMethods_LengthUnit>(unit);
      APIHeaderSection_MakeHeader header;
      header.SetTimeStamp(text("2026-12-25T12:00:00"));
      header.Apply(model);

      STEPConstruct_ContextTool context(model);
      context.AddAPD();
      model->AddWithRefs(context.GetAPD());
      StepData_Factors factors;
      factors.InitializeFactors(unit == 2 ? 1. : 25.4, 1., 1.);
      STEPConstruct_UnitContext units;
      units.Init(1.e-7 * unit, model, factors);

      STEPConstruct_Part parts[2];
      context.SetLevel(2);
      context.NextIndex();
      for (int i = 0; i < 2; ++i) {
        Handle(StepShape_ShapeRepresentation) sr = new StepShape_ShapeRepresentation;
        sr->Init(text("rep"), nullptr, units.Value());
        sr->SetItems(new NCollection_HArray1<Handle(StepRepr_RepresentationItem)>(1, 0));
        parts[i].MakeSDR(sr, i == 0 ? context.GetProductName() : text("other"), context.GetAPD()->Application(), model);
        const auto roots = context.GetRootsForPart(parts[i]);
        for (int k = 1; k <= roots->Length(); ++k) model->AddWithRefs(roots->Value(k));
      }
      STEPConstruct_Assembly link;
      link.Init(parts[0].SDRValue(), parts[1].SDRValue(), nullptr, nullptr);
      link.MakeRelationship();
      ++links;
      link.GetNAUO()->SetId(text(std::to_string(1).c_str()));
      const auto roots = context.GetRootsForAssemblyLink(link);
      for (int k = 1; k <= roots->Length(); ++k) model->AddWithRefs(roots->Value(k));

      for (int k = 0; k <= 8; ++k) {
        // Some named colours, some that are nearly one, some between.
        const double near = unit * 1.e-5;
        const double a = (k & 1) ? 1. - near : near, b = (k & 2) ? 1. : 0., c = (k & 4) ? 1. : (k == 8 ? 0.1 * schema : 0.);
        const Quantity_Color color(a, b, c, Quantity_TOC_RGB);
        STEPConstruct_RenderingProperties p(color, 0.125 * k);
        if (k % 4 == 1) p.SetAmbientReflectance(0.25);
        if (k % 4 == 2) p.SetAmbientAndDiffuseReflectance(0.25, 0.5);
        if (k % 4 == 3) p.SetAmbientDiffuseAndSpecularReflectance(0.25, 0.5, 0.75, 32., Quantity_Color(0.5, 0.25, 0.1, Quantity_TOC_sRGB));
        const Handle(StepVisual_SurfaceStyleRenderingWithProperties) made = p.CreateRenderingProperties();
        model->AddWithRefs(made);
        // Once more, from what was read out of the first one.
        STEPConstruct_RenderingProperties again(made);
        model->AddWithRefs(again.CreateRenderingProperties());
      }
      StepData_StepWriter writer(model);
      writer.SendModel(protocol);
      std::ostringstream all;
      writer.Print(all);
      std::printf("%s{\"schema\":%d,\"unit\":%d,\"output\":%s}", sep, schema, unit, json(all.str()).c_str());
      sep = ",\n";
    }
  }
  std::printf("\n]}\n");
}
