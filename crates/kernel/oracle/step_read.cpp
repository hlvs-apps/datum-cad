// What STEPControl_Reader makes of files: step_read [NAME=VALUE ...] FILE...
// {"input":TEXT,"options":"NAME=VALUE ...","log":[...],"brep":[TEXT,...]}: the roots, whether each gave a shape, the messages
// of the transfer ("12 W text", 0 for a null entity), and the shapes with their triangulations. With files=1 the name stands
// for the input. each=N transfers all entities of a kind instead of the roots.
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <DESTEP_Parameters.hxx>
#include <Interface_Check.hxx>
#include <Interface_Static.hxx>
#include <Message.hxx>
#include <Message_Messenger.hxx>
#include <OSD.hxx>
#include <STEPControl_Reader.hxx>
#include <StepData_StepModel.hxx>
#include <NCollection_Sequence.hxx>
#include <StepBasic_ProductDefinition.hxx>
#include <StepGeom_BoundedCurve.hxx>
#include <StepGeom_BoundedSurface.hxx>
#include <StepRepr_MappedItem.hxx>
#include <StepRepr_NextAssemblyUsageOccurrence.hxx>
#include <StepRepr_Representation.hxx>
#include <StepRepr_ShapeRepresentationRelationship.hxx>
#include <StepShape_ContextDependentShapeRepresentation.hxx>
#include <StepShape_FaceSurface.hxx>
#include <StepShape_GeometricSet.hxx>
#include <StepShape_ShapeDefinitionRepresentation.hxx>
#include <StepShape_ShellBasedSurfaceModel.hxx>
#include <StepShape_SolidModel.hxx>
#include <StepVisual_TessellatedItem.hxx>
#include <Transfer_Binder.hxx>
#include <Transfer_TransientProcess.hxx>
#include <XSControl_TransferReader.hxx>
#include <XSControl_WorkSession.hxx>

#include "oracle.hxx"
#include "step_common.hxx"

static bool set(DESTEP_Parameters& p, const std::string& name, const double v) {
  const int i = static_cast<int>(v);
  if (name == "nonmanifold") p.ReadNonmanifold = i != 0;
  else if (name == "ideas") p.ReadIdeas = i != 0;
  else if (name == "all_shapes") p.ReadAllShapes = i != 0;
  else if (name == "tessellated") p.ReadTessellated = static_cast<DESTEP_Parameters::RWMode_Tessellated>(i);
  else if (name == "product_mode") p.ReadProductMode = i != 0;
  else if (name == "assembly_level") p.ReadAssemblyLevel = static_cast<DESTEP_Parameters::ReadMode_AssemblyLevel>(i);
  else if (name == "shape_repr") p.ReadShapeRepr = static_cast<DESTEP_Parameters::ReadMode_ShapeRepr>(i);
  else if (name == "relationship") p.ReadRelationship = i != 0;
  else if (name == "shape_aspect") p.ReadShapeAspect = i != 0;
  else if (name == "constr") p.ReadConstrRelation = i != 0;
  else if (name == "root_trsf") p.ReadRootTransformation = i != 0;
  else if (name == "surfacecurve") p.ReadSurfaceCurveMode = static_cast<DESTEP_Parameters::ReadMode_SurfaceCurve>(i);
  else if (name == "max_forced") p.ReadMaxPrecisionMode = static_cast<DESTEP_Parameters::ReadMode_MaxPrecision>(i);
  else if (name == "max_precision") p.ReadMaxPrecisionVal = v;
  else if (name == "angle") p.AngleUnit = static_cast<DESTEP_Parameters::AngleUnitMode>(i);
  else if (name == "context") p.ReadProductContext = static_cast<DESTEP_Parameters::ReadMode_ProductContext>(i);
  else if (name == "precision") { p.ReadPrecisionMode = DESTEP_Parameters::ReadMode_Precision_User; p.ReadPrecisionVal = v; }
  else return false;
  return true;
}

// The entities that each=N stands for.
static bool belongs(const Handle(Standard_Transient)& e, const int which) {
  switch (which) {
    case 1: return e->IsKind(STANDARD_TYPE(StepShape_ShapeDefinitionRepresentation));
    case 2: return e->IsKind(STANDARD_TYPE(StepShape_ContextDependentShapeRepresentation));
    case 3: return e->IsKind(STANDARD_TYPE(StepRepr_ShapeRepresentationRelationship));
    case 4: return e->IsKind(STANDARD_TYPE(StepRepr_NextAssemblyUsageOccurrence));
    case 5: return e->IsKind(STANDARD_TYPE(StepShape_SolidModel)) || e->IsKind(STANDARD_TYPE(StepRepr_MappedItem))
                   || e->IsKind(STANDARD_TYPE(StepShape_ShellBasedSurfaceModel)) || e->IsKind(STANDARD_TYPE(StepShape_GeometricSet))
                   || e->IsKind(STANDARD_TYPE(StepVisual_TessellatedItem));
    case 6: return e->IsKind(STANDARD_TYPE(StepShape_FaceSurface));
    case 7: return e->IsKind(STANDARD_TYPE(StepBasic_ProductDefinition));
    case 8: return e->IsKind(STANDARD_TYPE(StepGeom_BoundedCurve)) || e->IsKind(STANDARD_TYPE(StepGeom_BoundedSurface));
    default: return e->IsKind(STANDARD_TYPE(StepRepr_Representation));
  }
}

int main(int argc, char** argv) {
  Message::DefaultMessenger()->ChangePrinters().Clear();
  std::printf("{\"oracle\":\"step_read\",\"occt\":\"8.0.2\",\"cases\":[");
  STEPControl_Reader keep;
  DESTEP_Parameters params;
  params.InitFromStatic();
  std::string options;
  bool only_names = false, raw = false;
  int each = 0;
  double unit = 0.;
  const char* sep = "";
  for (int n = 1; n < argc; ++n) {
    if (const char* eq = std::strchr(argv[n], '=')) {
      const std::string name(argv[n], static_cast<size_t>(eq - argv[n]));
      if (name == "files") only_names = std::atoi(eq + 1) != 0;
      else if (name == "raw") raw = std::atoi(eq + 1) != 0;
      else if (name == "each") each = std::atoi(eq + 1);
      else if (name == "unit") unit = std::atof(eq + 1);
      else if (!set(params, name, std::atof(eq + 1))) { std::fprintf(stderr, "%s?\n", argv[n]); return 2; }
      if (name != "files") options += (options.empty() ? "" : " ") + std::string(argv[n]);
      continue;
    }
    std::ifstream in(argv[n]);
    std::stringstream text;
    text << in.rdbuf();
    std::istringstream again(text.str());
    STEPControl_Reader reader;
    std::string log;
    const auto say = [&](const std::string& s) { log += (log.empty() ? "" : ",") + step::json(s); };
    std::vector<std::string> breps;
    if (reader.ReadStream("in", params, again) != IFSelect_RetDone) {
      say("not read");
    } else {
      if (raw) reader.SetShapeProcessFlags(ShapeProcess::OperationsFlags());
      if (unit != 0.) reader.SetSystemLengthUnit(unit);
      const occ::handle<Interface_InterfaceModel> model = reader.WS()->Model();
      std::vector<Handle(Standard_Transient)> what_to_transfer;
      if (each == 0) {
        for (int i = 1; i <= reader.NbRootsForTransfer(); ++i) what_to_transfer.push_back(reader.RootForTransfer(i));
        NCollection_Sequence<TCollection_AsciiString> names[3];
        reader.FileUnits(names[0], names[1], names[2]);
        std::string units = "units";
        for (const auto& list : names) for (const auto& n : list) units += std::string(" ") + n.ToCString();
        say(units);
      } else {
        for (int i = 1; i <= model->NbEntities(); ++i)
          if (belongs(model->Value(i), each)) what_to_transfer.push_back(model->Value(i));
      }
      for (const Handle(Standard_Transient)& start : what_to_transfer) {
        const int before = reader.NbShapes();
        std::string what = "none";
        try {
          if (reader.TransferEntity(start)) what = "done";
        } catch (const Standard_Failure&) {
          what = "raised";
        }
        const TopoDS_Shape s = reader.NbShapes() > before ? reader.Shape(reader.NbShapes()) : TopoDS_Shape();
        say("root " + std::to_string(model->Number(start)) + " " + what + (s.IsNull() ? " null" : ""));
        std::ostringstream brep;
        if (!s.IsNull()) BRepTools::Write(s, brep, true, true, TopTools_FormatVersion_CURRENT);
        breps.push_back(brep.str());
      }
      const occ::handle<Transfer_TransientProcess> tp = reader.WS()->TransferReader()->TransientProcess();
      for (int i = 1; i <= tp->NbMapped(); ++i) {
        const occ::handle<Transfer_Binder> b = tp->MapItem(i);
        if (b.IsNull()) continue;
        const occ::handle<Interface_Check> c = b->Check();
        const std::string number = std::to_string(model->Number(tp->Mapped(i)));
        for (int k = 1; k <= c->NbFails(); ++k) say(number + " F " + c->CFail(k));
        for (int k = 1; k <= c->NbWarnings(); ++k) say(number + " W " + c->CWarning(k));
      }
    }
    std::printf("%s\n{\"input\":%s,\"options\":\"%s\",\"log\":[%s],\"brep\":[", sep,
                step::json(only_names ? argv[n] : text.str()).c_str(), options.c_str(), log.c_str());
    for (size_t i = 0; i < breps.size(); ++i) std::printf("%s%s", i ? "," : "", step::json(breps[i]).c_str());
    std::printf("]}");
    std::fflush(stdout);
    sep = ",";
  }
  std::printf("\n]}\n");
}
