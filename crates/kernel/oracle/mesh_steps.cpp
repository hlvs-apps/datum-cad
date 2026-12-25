// The steps of BRepMesh on their own, as datum's viewer runs them: a model of all faces up to the points on the edges, and
// then each face in a model of its own that is built by hand.
//
//   mesh_steps <file.brep> ...
#include "oracle.hxx"

#include <BRepMeshData_Model.hxx>
#include <BRepMesh_EdgeDiscret.hxx>
#include <BRepMesh_MeshAlgoFactory.hxx>
#include <BRepMesh_ModelHealer.hxx>
#include <BRepMesh_ModelPreProcessor.hxx>
#include <BRepMesh_ShapeVisitor.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <IMeshData_Curve.hxx>
#include <IMeshData_Edge.hxx>
#include <IMeshData_Face.hxx>
#include <IMeshData_PCurve.hxx>
#include <IMeshData_Wire.hxx>
#include <IMeshTools_MeshAlgo.hxx>
#include <Poly_Triangulation.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Wire.hxx>

#include <algorithm>
#include <cstring>

struct Hash {
  uint64_t h = 0xcbf29ce484222325ull;
  void put(uint64_t v) { for (int i = 0; i < 8; ++i) h = (h ^ (v >> 8 * i & 255)) * 0x100000001b3ull; }
  void put(double v) { uint64_t u; std::memcpy(&u, &v, 8); put(u); }
  std::string text() const { char b[20]; std::snprintf(b, sizeof b, "\"%016llx\"", static_cast<unsigned long long>(h)); return b; }
};

int main(int argc, char** argv) {
  oracle::Out o;
  o.begin("mesh_steps");
  for (int a = 1; a < argc; ++a) {
    TopoDS_Shape s;
    BRep_Builder build;
    BRepTools::Read(s, argv[a], build);
    IMeshTools_Parameters params;
    params.Deflection = params.DeflectionInterior = .02;
    params.Angle = params.AngleInterior = .5;
    params.ControlSurfaceDeflection = params.EnableControlSurfaceDeflectionAllSurfaces = true;
    params.MinSize = .002;
    const occ::handle<BRepMeshData_Model> model = new BRepMeshData_Model(s);
    BRepMesh_ShapeVisitor visitor(model);
    for (TopExp_Explorer f(s, TopAbs_FACE); f.More(); f.Next()) {
      for (TopExp_Explorer e(f.Current(), TopAbs_EDGE); e.More(); e.Next()) visitor.Visit(TopoDS::Edge(e.Current()));
      visitor.Visit(TopoDS::Face(f.Current().Oriented(TopAbs_FORWARD)));
    }
    BRepMesh_EdgeDiscret().Perform(model, params, Message_ProgressRange());
    BRepMesh_ModelHealer().Perform(model, params, Message_ProgressRange());
    BRepMesh_ModelPreProcessor().Perform(model, params, Message_ProgressRange());
    std::string faces;
    for (int k = 0; k < model->FacesNb(); ++k) {
      const IMeshData::IFaceHandle& from = model->GetFace(k);
      const occ::handle<BRepMeshData_Model> one = new BRepMeshData_Model(from->GetFace());
      const IMeshData::IFaceHandle face = one->AddFace(from->GetFace());
      std::vector<const IMeshData_Edge*> known;
      for (int w = 0; w < from->WiresNb(); ++w) {
        TopoDS_Wire none;
        build.MakeWire(none);
        const IMeshData::IWireHandle& in = from->GetWire(w);
        const IMeshData::IWireHandle& wire = face->AddWire(none, in->EdgesNb());
        wire->SetStatus(static_cast<IMeshData_Status>(in->GetStatusMask()));
        for (int i = 0; i < in->EdgesNb(); ++i) {
          const IMeshData_Edge* edge = in->GetEdge(i);
          size_t at = std::find(known.begin(), known.end(), edge) - known.begin();
          if (at == known.size()) {
            known.push_back(edge);
            TopoDS_Edge empty;
            build.MakeEdge(empty);
            const IMeshData::IEdgeHandle to = one->AddEdge(empty);
            for (int p = 0; p < edge->GetCurve()->ParametersNb(); ++p) to->GetCurve()->AddPoint(edge->GetCurve()->GetPoint(p), p);
            for (int c = 0; c < edge->PCurvesNb(); ++c) {
              const IMeshData::IPCurveHandle& side = edge->GetPCurve(c);
              if (side->GetFace() != from.get()) continue;
              const IMeshData::IPCurveHandle& copy = to->AddPCurve(face.get(), side->GetOrientation());
              for (int p = 0; p < side->ParametersNb(); ++p) copy->AddPoint(side->GetPoint(p), p);
            }
          }
          wire->AddEdge(one->GetEdge(int(at)).get(), in->GetEdgeOrientation(i));
        }
      }
      face->SetDeflection(from->GetDeflection());
      if (!from->IsSet(IMeshData_Failure)) {
        BRepMesh_MeshAlgoFactory().GetAlgo(face->GetSurface()->GetType(), params)->Perform(face, params, Message_ProgressRange());
      }
      Hash h;
      h.put(uint64_t(from->GetStatusMask()));
      h.put(uint64_t(face->GetStatusMask()));
      h.put(face->GetDeflection());
      for (int e = 0; e < one->EdgesNb(); ++e) {
        for (int c = 0; c < one->GetEdge(e)->PCurvesNb(); ++c) {
          for (int p = 0; p < one->GetEdge(e)->GetPCurve(c)->ParametersNb(); ++p) h.put(uint64_t(one->GetEdge(e)->GetPCurve(c)->GetIndex(p)));
        }
      }
      TopLoc_Location l;
      const occ::handle<Poly_Triangulation> t = BRep_Tool::Triangulation(face->GetFace(), l);
      if (!t.IsNull()) {
        for (int i = 1; i <= t->NbNodes(); ++i) { h.put(t->Node(i).X()); h.put(t->Node(i).Y()); h.put(t->Node(i).Z()); }
        for (int i = 1; i <= t->NbTriangles(); ++i) for (int c = 1; c <= 3; ++c) h.put(uint64_t(t->Triangle(i).Value(c)));
      }
      faces += (k ? "," : "") + h.text();
    }
    const std::string f = argv[a];
    const size_t from = f.find_last_of('/') + 1;
    o.case_("{\"file\":" + oracle::str(f.substr(from, f.size() - from - 5)) + ",\"faces\":[" + faces + "]}");
  }
  o.end();
  return 0;
}
