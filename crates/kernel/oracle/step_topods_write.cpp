// The classes of TopoDSToStep that STEPControl_Writer does not reach, and STEPControl_ActorWrite in every mode.
// {"name":N,"input":BREP,"tessellated":0..2,"made":{CLASS:TEXT,..},"recognized":[BOOL,..],"transferred":[TEXT,..]}: TEXT is
// a file with what the class made, or null. The two lists have an entry for each STEPControl_StepModelType.
#include <APIHeaderSection_MakeHeader.hxx>
#include <BRepAlgoAPI_BuilderAlgo.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_NurbsConvert.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeWedge.hxx>
#include <BRep_Tool.hxx>
#include <DESTEP_Parameters.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_OffsetSurface.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <STEPControl_ActorWrite.hxx>
#include <STEPControl_Writer.hxx>
#include <StepData_Factors.hxx>
#include <StepShape_BrepWithVoids.hxx>
#include <StepShape_FacetedBrep.hxx>
#include <StepShape_FacetedBrepAndBrepWithVoids.hxx>
#include <StepShape_GeometricCurveSet.hxx>
#include <StepShape_ManifoldSolidBrep.hxx>
#include <StepShape_ShellBasedSurfaceModel.hxx>
#include <StepVisual_TessellatedItem.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_CompSolid.hxx>
#include <TopoDSToStep_FacetedTool.hxx>
#include <TopoDSToStep_MakeBrepWithVoids.hxx>
#include <TopoDSToStep_MakeFacetedBrep.hxx>
#include <TopoDSToStep_MakeFacetedBrepAndBrepWithVoids.hxx>
#include <TopoDSToStep_MakeGeometricCurveSet.hxx>
#include <TopoDSToStep_MakeManifoldSolidBrep.hxx>
#include <TopoDSToStep_MakeShellBasedSurfaceModel.hxx>
#include <TransferBRep_ShapeMapper.hxx>
#include <Transfer_FinderProcess.hxx>
#include <Transfer_SimpleBinderOfTransient.hxx>

#include "heal_common.hxx"
#include "step_common.hxx"

struct Session {
  occ::handle<StepData_StepModel> model = new StepData_StepModel;
  occ::handle<Transfer_FinderProcess> fp = new Transfer_FinderProcess;
  StepData_Factors factors;
  explicit Session(int tessellated) {
    model->SetProtocol(STEPEdit::Protocol());
    model->InternalParameters.InitFromStatic();
    model->InternalParameters.WriteSchema = DESTEP_Parameters::WriteMode_StepSchema_AP242DIS;
    model->InternalParameters.WriteTessellated = DESTEP_Parameters::RWMode_Tessellated(tessellated);
    model->SetLocalLengthUnit(1.);
    fp->SetModel(model);
  }
  std::string text(const occ::handle<Standard_Transient> &a, const occ::handle<Standard_Transient> &b) {
    if (a.IsNull() && b.IsNull()) return "null";
    if (!a.IsNull()) model->AddWithRefs(a);
    if (!b.IsNull()) model->AddWithRefs(b);
    return step::json(step::text(model));
  }
};

template <class Maker, class Shape> static std::string made(const Shape &s, int tessellated) {
  Session t(tessellated);
  try {
    Maker m(s, t.fp, t.factors);
    if (!m.IsDone()) return "null";
    if constexpr (std::is_same_v<Maker, TopoDSToStep_MakeGeometricCurveSet>) return t.text(m.Value(), nullptr);
    else return t.text(m.Value(), m.TessellatedValue());
  } catch (const Standard_Failure &e) {
    return step::json(std::string("EXCEPTION ") + e.what());
  }
}

static std::string transferred(const TopoDS_Shape &s, int mode, int tessellated) {
  Session t(tessellated);
  const occ::handle<STEPControl_ActorWrite> actor = new STEPControl_ActorWrite;
  actor->SetShapeFixParameters(DESTEP_Parameters::GetDefaultShapeFixParameters());
  ShapeProcess::OperationsFlags flags;
  flags.set(ShapeProcess::Operation::SplitCommonVertex);
  flags.set(ShapeProcess::Operation::DirectFaces);
  actor->SetShapeProcessFlags(flags);
  actor->SetMode(STEPControl_StepModelType(mode));
  const occ::handle<Transfer_Binder> all = actor->Transfer(new TransferBRep_ShapeMapper(s), t.fp);
  for (occ::handle<Transfer_Binder> b = all; !b.IsNull(); b = b->NextResult())
    if (const auto one = occ::down_cast<Transfer_SimpleBinderOfTransient>(b); !one.IsNull()) t.model->AddWithRefs(one->Result());
  return step::json(step::text(t.model));
}

int main() {
  STEPControl_Writer keep;
  BRep_Builder B;
  std::vector<std::pair<std::string, TopoDS_Shape>> shapes;
  const TopoDS_Shape cube = BRepPrimAPI_MakeBox(gp_Pnt(1, 1, 1), 2, 2, 2).Shape();
  const TopoDS_Shape hollow = BRepAlgoAPI_Cut(cube, BRepPrimAPI_MakeBox(gp_Pnt(1.5, 1.5, 1.5), 1, 1, 1).Shape()).Shape();
  shapes.push_back({"cube", cube});
  shapes.push_back({"wedge", BRepPrimAPI_MakeWedge(4, 3, 2, 1, 0.5, 2, 1.5).Shape()});
  shapes.push_back({"hollow", hollow});
  shapes.push_back({"round hole", BRepAlgoAPI_Cut(cube, BRepPrimAPI_MakeSphere(gp_Pnt(2, 2, 2), 0.5).Shape()).Shape()});
  shapes.push_back({"rod", BRepPrimAPI_MakeCylinder(1, 2).Shape()});
  shapes.push_back({"splines", BRepBuilderAPI_NurbsConvert(cube).Shape()});
  {
    TopoDS_Shell shell;
    B.MakeShell(shell);
    int i = 0;
    for (TopExp_Explorer e(cube, TopAbs_FACE); e.More() && i < 4; e.Next(), ++i) B.Add(shell, e.Current());
    shapes.push_back({"open", BRepBuilderAPI_MakeSolid(shell).Shape()});
    TopoDS_Solid two;
    B.MakeSolid(two);
    B.Add(two, shell);
    B.Add(two, TopExp_Explorer(BRepPrimAPI_MakeBox(gp_Pnt(1.5, 1.5, 1.5), 1, 1, 1).Shape(), TopAbs_SHELL).Current());
    shapes.push_back({"two open", two});
  }
  {
    // An edge without a curve in space.
    const TopoDS_Shape s = heal::read(heal::text(cube));
    for (TopExp_Explorer e(s, TopAbs_EDGE); e.More(); e.Next()) B.UpdateEdge(TopoDS::Edge(e.Current()), occ::handle<Geom_Curve>(), 1e-7);
    shapes.push_back({"no curves", s});
  }
  {
    // Surfaces of left-handed axes, which the healing turns over before they get this far.
    gp_Ax3 left(gp_Pnt(1, 2, 3), gp_Dir(1, 2, 2));
    left.YReverse();
    TopoDS_Shell shell;
    B.MakeShell(shell);
    const occ::handle<Geom_Surface> spindle = new Geom_ToroidalSurface(left, 3, 5), offset = new Geom_OffsetSurface(spindle, 0.5), rod = new Geom_CylindricalSurface(left, 2),
                                    cone = new Geom_ConicalSurface(left, 0.3, 2), against = new Geom_ConicalSurface(left, -0.3, 2);
    for (const occ::handle<Geom_Surface> &s : {spindle, offset, rod, cone, against}) B.Add(shell, BRepBuilderAPI_MakeFace(s, 0, 1, -1, 1, 1e-7).Shape());
    shapes.push_back({"left", shell});
  }
  shapes.push_back({"vertex",BRepBuilderAPI_MakeVertex(gp_Pnt(1, 2, 3)).Shape()});
  shapes.push_back({"wire", TopExp_Explorer(cube, TopAbs_WIRE).Current()});
  shapes.push_back({"face", TopExp_Explorer(cube, TopAbs_FACE).Current()});
  shapes.push_back({"shell", TopExp_Explorer(cube, TopAbs_SHELL).Current()});
  {
    TopoDS_Compound c;
    B.MakeCompound(c);
    B.Add(c, cube);
    B.Add(c, TopExp_Explorer(hollow, TopAbs_FACE).Current());
    shapes.push_back({"compound", c});
  }
  oracle::Out out;
  out.begin("step_topods_write");
  for (const auto &[name, shape] : shapes)
    for (const int tessellated : {0, 1, 2}) {
      const TopoDS_Shape meshed = heal::read(heal::text(shape));
      if (tessellated != 0) BRepMesh_IncrementalMesh(meshed, 0.5, false, 0.9);
      std::ostringstream brep;
      brep.imbue(std::locale(std::locale::classic(), new heal::AllDigits));
      BRepTools::Write(meshed, brep, true, false, TopTools_FormatVersion_VERSION_3);
      const TopoDS_Shape s = heal::read(brep.str());
      std::string json = "{\"name\":" + step::json(name) + ",\"input\":" + step::json(brep.str()) + ",\"tessellated\":" + std::to_string(tessellated) + ",\"made\":{";
      json += "\"GeometricCurveSet\":" + made<TopoDSToStep_MakeGeometricCurveSet>(s, tessellated);
      auto add = [&](const char *what, const std::string &text) { json += std::string(",\n\"") + what + "\":" + text; };
      if (TopExp_Explorer e(s, TopAbs_SHELL); e.More()) {
        const TopoDS_Shell shell = TopoDS::Shell(e.Current());
        add("ManifoldSolidBrep of shell", made<TopoDSToStep_MakeManifoldSolidBrep>(shell, tessellated));
        add("FacetedBrep of shell", made<TopoDSToStep_MakeFacetedBrep>(shell, tessellated));
        add("ShellBasedSurfaceModel of shell", made<TopoDSToStep_MakeShellBasedSurfaceModel>(shell, tessellated));
      }
      if (TopExp_Explorer e(s, TopAbs_SOLID); e.More()) {
        const TopoDS_Solid solid = TopoDS::Solid(e.Current());
        add("ManifoldSolidBrep", made<TopoDSToStep_MakeManifoldSolidBrep>(solid, tessellated));
        add("BrepWithVoids", made<TopoDSToStep_MakeBrepWithVoids>(solid, tessellated));
        add("FacetedBrepAndBrepWithVoids", made<TopoDSToStep_MakeFacetedBrepAndBrepWithVoids>(solid, tessellated));
        add("ShellBasedSurfaceModel", made<TopoDSToStep_MakeShellBasedSurfaceModel>(solid, tessellated));
      }
      add("faceted", std::to_string(int(TopoDSToStep_FacetedTool::CheckTopoDSShape(s))));
      json += "},\"recognized\":[";
      const occ::handle<STEPControl_ActorWrite> actor = new STEPControl_ActorWrite;
      for (int mode = 0; mode < 8; ++mode) {
        actor->SetMode(STEPControl_StepModelType(mode));
        json += (mode ? "," : "") + std::string(actor->Recognize(new TransferBRep_ShapeMapper(s)) ? "true" : "false");
      }
      json += "],\"transferred\":[";
      // Mode 3 follows a null handle.
      for (int mode = 0; mode < 8; ++mode) json += (mode ? ",\n" : "") + (mode == 3 ? std::string("null") : transferred(s, mode, tessellated));
      out.case_(json + "]}");
    }
  out.end();
}
