// Implementation of the OCCT shim. See shim.h.
//
// Every public method wraps its OCCT calls in a try/catch that turns a
// Standard_Failure into a std::runtime_error, so cxx surfaces it as a Rust Err.
// Input dimensions are validated *before* calling OCCT (OCCT would otherwise
// throw or, worse, build a degenerate shape), so untrusted parametric input
// can never crash the kernel.

#include "src/shim.h"
#include "src/boolean.h"
#include "src/bounds.h"
#include "src/chords.h"
#include "src/facets.h"
#include "src/lost_lines.h"
#include "src/meshed.h"
#include "src/near_filler.h"
#include "src/nested.h"
#include "src/shape_box.h"
#include "src/splines.h"
#include "src/step_file.h"
#include "src/step_solids.h"
#include "src/triangle_bodies.h"
#include "src/viewer.h"
// The cxx-generated bridge header — for the shared `ImportResult` struct returned by
// the free-function import readers (Pillar 5). Included here (not in shim.h) so the
// struct's definition is visible to their implementations below.
#include "datum-occt/src/lib.rs.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <array>
#include <map>
#include <set>
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <thread>
#include <string>
#include <utility>

#include <pthread.h>

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BOPTools_AlgoTools.hxx>
#include <BinTools.hxx>
#include <StepRepr_RepresentationItem.hxx>
#include <StepRepr_RepresentationContext.hxx>
#include <StepVisual_StyledItem.hxx>
#include <StepVisual_MechanicalDesignGeometricPresentationRepresentation.hxx>
#include <StepVisual_PresentationStyleAssignment.hxx>
#include <StepVisual_Colour.hxx>
#include <Transfer_FinderProcess.hxx>
#include <XSControl_TransferWriter.hxx>
#include <STEPConstruct.hxx>
#include <StepData_StepModel.hxx>
#include <STEPConstruct_Styles.hxx>
#include <STEPCAFControl_Reader.hxx>
#include <TCollection_AsciiString.hxx>
#include <TDF_LabelMap.hxx>
#include <TDF_LabelSequence.hxx>
#include <cctype>
#include <functional>
#include <BRep_CurveOnClosedSurface.hxx>
#include <BRep_CurveOnSurface.hxx>
#include <Geom2d_OffsetCurve.hxx>
#include <Geom2d_Conic.hxx>
#include <Geom_Conic.hxx>
#include <Geom_Line.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <Geom_OffsetSurface.hxx>
#include <Geom_SurfaceOfLinearExtrusion.hxx>
#include <Geom_SurfaceOfRevolution.hxx>
#include <Geom_ElementarySurface.hxx>
#include <BRep_ListIteratorOfListOfPointRepresentation.hxx>
#include <BRep_ListIteratorOfListOfCurveRepresentation.hxx>
#include <BRep_PointRepresentation.hxx>
#include <BRep_CurveRepresentation.hxx>
#include <BRep_TVertex.hxx>
#include <BRep_TEdge.hxx>
#include <BRep_TFace.hxx>
#include <type_traits>
#include <gp_Mat.hxx>
#include <TopLoc_Datum3D.hxx>
#include <BinTools_LocationSet.hxx>
#include <BinTools_ShapeSet.hxx>
#include <sstream>
#include <STEPConstruct_ExternRefs.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <Precision.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <BOPAlgo_ArgumentAnalyzer.hxx>
#include <Standard_Version.hxx>
#include <BRepClass3d.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <Geom2d_Curve.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <gp_Pnt2d.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepExtrema_DistanceSS.hxx>
#include <BRepExtrema_SeqOfSolution.hxx>
#include <Extrema_ExtCS.hxx>
#include <Extrema_ExtPS.hxx>
#include <Extrema_ExtSS.hxx>
#include <Extrema_POnCurv.hxx>
#include <Extrema_POnSurf.hxx>
#include <OSD_Parallel.hxx>
#include <OSD_ThreadPool.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepLProp_SLProps.hxx>
#include <Geom_Surface.hxx>
#include <ShapeAnalysis_Curve.hxx>
#include <ShapeAnalysis_Surface.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <ChFiDS_ErrorStatus.hxx>
#include <BRepFilletAPI_MakeFillet2d.hxx>
#include <ChFi2d_ConstructionError.hxx>
#include <gp_Pln.hxx>
#include <vector>
#include <tuple>
#include <BRepOffset_Mode.hxx>
#include <BRepOffsetAPI_MakeOffset.hxx>
#include <BRepOffsetAPI_MakeOffsetShape.hxx>
#include <GeomConvert.hxx>
#include <Geom2dConvert.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_BezierCurve.hxx>
#include <Geom2d_Circle.hxx>
#include <Geom2d_Ellipse.hxx>
#include <Geom2d_Hyperbola.hxx>
#include <Geom2d_Parabola.hxx>
#include <Geom_SweptSurface.hxx>
#include <ShapeFix_Edge.hxx>
#include <TColgp_Array1OfPnt2d.hxx>
#include <TColgp_Array2OfPnt.hxx>
#include <TColStd_Array2OfReal.hxx>
#include <gp_Ax22d.hxx>
#include <BRepOffsetAPI_MakePipeShell.hxx>
#include <BRepOffsetAPI_MakeThickSolid.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <ShapeFix_ShapeTolerance.hxx>
#include <gp_Lin.hxx>
#include <BRepAlgoAPI_BooleanOperation.hxx>
#include <BRepAlgoAPI_Section.hxx>
#include <BRepAlgoAPI_Splitter.hxx>
#include <BOPAlgo_Builder.hxx>
#include <BOPTools_AlgoTools3D.hxx>
#include <IntCurvesFace_Intersector.hxx>
#include <IntTools_Context.hxx>
#include <TopTools_DataMapOfShapeListOfShape.hxx>
#include <TopTools_DataMapOfShapeShape.hxx>
#include <TopTools_MapOfShape.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepGProp.hxx>
#include <BRepIntCurveSurface_Inter.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <Geom_Curve.hxx>
#include <BRepLib.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom2d_Line.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <gp_Lin2d.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <IMeshTools_Parameters.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <BndLib.hxx>
#include <ElSLib.hxx>
#include <gp_Cone.hxx>
#include <gp_Elips.hxx>
#include <gp_Sphere.hxx>
#include <gp_Torus.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GCPnts_AbscissaPoint.hxx>
#include <GCPnts_QuasiUniformDeflection.hxx>
#include <GCPnts_UniformAbscissa.hxx>
#include <GeomAbs_CurveType.hxx>
#include <GProp_GProps.hxx>
#include <GeomAbs_JoinType.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <GeomAdaptor_Surface.hxx>
#include <GeomLib_IsPlanarSurface.hxx>
#include <Poly_PolygonOnTriangulation.hxx>
#include <GeomAPI.hxx>
#include <Geom2dAPI_InterCurveCurve.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <GeomAPI_PointsToBSpline.hxx>
#include <TColgp_HArray1OfPnt.hxx>
#include <TColStd_HArray1OfReal.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepTools.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <BRepGProp_Face.hxx>
#include <TopTools_ListIteratorOfListOfShape.hxx>
#include <gp_XY.hxx>
#include <math_Jacobi.hxx>
#include <math_Matrix.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <Geom_OffsetCurve.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_Circle.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_Hyperbola.hxx>
#include <Geom_Parabola.hxx>
#include <Geom_Plane.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <Geom_BezierSurface.hxx>
#include <Geom_BSplineSurface.hxx>
#include <BRepTools_WireExplorer.hxx>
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
#include <ShapeBuild.hxx>
#include <Standard_ErrorHandler.hxx>
#include <Poly_Triangulation.hxx>
#include <Quantity_Color.hxx>
#include <RWStl.hxx>
#include <STEPControl_Reader.hxx>
#include <StlAPI_Reader.hxx>
#include <STEPControl_StepModelType.hxx>
#include <STEPControl_Writer.hxx>
// Assembled multi-body STEP (XCAF): named products + colours.
#include <APIHeaderSection_MakeHeader.hxx>
#include <STEPCAFControl_Controller.hxx>
#include <STEPCAFControl_Writer.hxx>
#include <STEPControl_Controller.hxx>
#include <StepBasic_Product.hxx>
#include <StepRepr_NextAssemblyUsageOccurrence.hxx>
#include <StepData_StepModel.hxx>
#include <XSControl_WorkSession.hxx>
#include <Interface_CheckIterator.hxx>
#include <Interface_Check.hxx>
#include <TCollection_ExtendedString.hxx>
#include <TCollection_HAsciiString.hxx>
#include <TDataStd_Name.hxx>
#include <TDocStd_Document.hxx>
#include <XCAFApp_Application.hxx>
#include <XCAFDoc_ColorTool.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <Standard_Failure.hxx>
#include <StlAPI_Writer.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopExp.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopoDS_TShape.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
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
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>

namespace datum_occt {

static std::string to_std(rust::Str s) { return std::string(s.data(), s.size()); }

// OCCT's DATA-EXCHANGE layer (STEP reader/writer, the XCAF application) is not safe to
// drive from several threads at once: the STEP controller registry is a lazily-built
// process-global (`STEPControl_Controller::Init()` -> `XSControl_Controller::Record`,
// an unlocked check-then-insert — two threads building their first reader/writer at
// once corrupt it; that was the ~3-8 % segfault of the parallel `cargo test` run), the
// read/write ACTORS live on that shared controller, and the XCAF application keeps one
// process-wide document list. `new_ctx()` warms the registries once (under its own
// mutex), and every STEP / XCAF entry point below additionally runs under this one
// process-wide lock. `datum export` writes its mechanism assemblies' global STEPs from
// worker threads (a backend each): the lock serializes their transfers, so only their
// planning (every member lowered at its pose) runs in parallel.
static std::mutex& exchange_mutex() {
  static std::mutex m;
  return m;
}

// A fresh XCAF document of the process-wide application, CLOSED when it goes out of scope
// however the scope is left: an exception between `NewDocument` and `app->Close(doc)` used
// to skip the close and leak the document — and every shape it holds — for the life of the
// process (the application keeps it in its session). Declare it AFTER the
// `exchange_mutex()` lock, so it closes while the lock is still held.
class XcafDocument {
 public:
  XcafDocument() : app_(XCAFApp_Application::GetApplication()) {
    app_->NewDocument("MDTV-XCAF", doc_);
    if (doc_.IsNull()) {
      throw std::runtime_error("could not create an XCAF document");
    }
  }
  ~XcafDocument() {
    // A destructor must not throw (it may run while an exception unwinds); closing a
    // document that was opened has no failure the caller could act on.
    try {
      app_->Close(doc_);
    } catch (...) {
    }
  }
  XcafDocument(const XcafDocument&) = delete;
  XcafDocument& operator=(const XcafDocument&) = delete;
  const Handle(TDocStd_Document)& get() const { return doc_; }

 private:
  Handle(XCAFApp_Application) app_;
  Handle(TDocStd_Document) doc_;
};

// The XCAF documents open in the process-wide application (the leak check of the tests).
std::size_t xcaf_open_documents() {
  std::lock_guard<std::mutex> exchange_guard(exchange_mutex());
  return static_cast<std::size_t>(XCAFApp_Application::GetApplication()->NbDocuments());
}

// The bounds of a STEP file's product tree. A product may be instanced many times, and
// every instance expands its whole sub-tree again: 30 levels that each instance the next
// twice are 2^30 instances, so an untrusted file could keep an import busy for hours —
// OCCT's own STEP transfer expands every instance (each level past ~20 doubles a transfer
// already taking a quarter of a second), so the file is bounded BEFORE it is transferred
// (`check_step_instance_tree`), and the walks over the transferred XCAF tree
// (`inspect_step`, `import_step_product`) count their steps again as a backstop. A tree
// deeper than the walks follow, or with more instances than the budget, is an error —
// never a silently incomplete body list or a product reported absent that lies deeper.
constexpr int kXcafMaxDepth = 64;
// Instances of products a STEP file may expand to; `datum inspect` lists (and measures)
// each as its own body.
constexpr std::size_t kXcafInstanceBudget = 100000;

[[noreturn]] static void step_tree_too_deep() {
  throw std::runtime_error("the STEP product tree is deeper than " +
                           std::to_string(kXcafMaxDepth) + " levels; not read");
}

[[noreturn]] static void step_tree_too_large() {
  throw std::runtime_error("the STEP product tree expands to more than " +
                           std::to_string(kXcafInstanceBudget) +
                           " instances (shared products instanced again and again); not read");
}

struct XcafWalkBounds {
  std::size_t steps = 0;
  // One step of the walk at `depth`: a label entered or a body listed.
  void step(int depth) {
    if (depth > kXcafMaxDepth) {
      step_tree_too_deep();
    }
    if (++steps > kXcafInstanceBudget) {
      step_tree_too_large();
    }
  }
};

// Bound a READ but not yet transferred STEP model (every STEP reader calls this between
// `ReadFile` and the transfer): count the product instances its assembly structure — the
// NEXT_ASSEMBLY_USAGE_OCCURRENCE links, parent product definition -> child — expands to,
// each product definition counted once and its sub-tree size memoized (linear in the
// file, however often a product is instanced). Throws past `kXcafInstanceBudget`
// instances, past `kXcafMaxDepth` levels, or on a product that contains itself. (Shapes
// nested through MAPPED_ITEMs inside one product's representation are not links of this
// graph; the walks' own bounds still stop those.)
static void check_step_instance_tree(const Handle(Interface_InterfaceModel)& model) {
  if (model.IsNull()) {
    return;
  }
  // Entity numbers, file order: the instanced children of each product definition (one
  // entry per link) and the definitions some link instances.
  std::map<Standard_Integer, std::vector<Standard_Integer>> children;
  std::set<Standard_Integer> instanced;
  for (Standard_Integer i = 1; i <= model->NbEntities(); ++i) {
    Handle(StepRepr_NextAssemblyUsageOccurrence) link =
        Handle(StepRepr_NextAssemblyUsageOccurrence)::DownCast(model->Value(i));
    if (link.IsNull()) {
      continue;
    }
    const Standard_Integer parent = model->Number(link->RelatingProductDefinition());
    const Standard_Integer child = model->Number(link->RelatedProductDefinition());
    if (parent == 0 || child == 0) {
      continue;  // a dangling reference: the transfer reports it
    }
    children[parent].push_back(child);
    instanced.insert(child);
  }
  // size[pd]: the instances under ONE instance of `pd`, itself included (saturated just past
  // the budget). `open`: the definitions on the current path (a cycle is a product that
  // contains itself).
  std::map<Standard_Integer, std::size_t> size;
  std::set<Standard_Integer> open;
  std::function<std::size_t(Standard_Integer, int)> count = [&](Standard_Integer pd,
                                                                int depth) -> std::size_t {
    if (depth > kXcafMaxDepth) {
      step_tree_too_deep();
    }
    const auto known = size.find(pd);
    if (known != size.end()) {
      return known->second;
    }
    if (!open.insert(pd).second) {
      throw std::runtime_error("a product of the STEP file contains itself; not read");
    }
    std::size_t total = 1;
    const auto kids = children.find(pd);
    if (kids != children.end()) {
      for (Standard_Integer c : kids->second) {
        total += count(c, depth + 1);
        if (total > kXcafInstanceBudget) {
          total = kXcafInstanceBudget + 1;
          break;
        }
      }
    }
    open.erase(pd);
    size[pd] = total;
    return total;
  };
  std::size_t total = 0;
  for (const auto& entry : children) {
    if (instanced.count(entry.first) == 0) {  // a root: no link instances it
      total += count(entry.first, 0);
      if (total > kXcafInstanceBudget) {
        step_tree_too_large();
      }
    }
  }
  // A definition no root reaches lies on a cycle: counting from it finds the cycle.
  for (const auto& entry : children) {
    if (size.count(entry.first) == 0) {
      count(entry.first, 0);
    }
  }
}

// HIDDEN-LINE REMOVAL (HLRBRep_Algo / HLRBRep_HLRToShape) is not safe to run on two
// threads at once: rebuilding the projected edges goes through `BRepLib_MakeEdge2d`,
// which builds on the process-global `BRepLib::Plane()`, and HLR keeps other shared
// state. EVERY HLR op (`swept_outline`, `project_hlr`) takes this ONE lock — each used
// to declare its own function-local mutex, which serialized an op only against itself,
// so a swept outline and a projection still ran HLR concurrently (the intermittent
// SIGSEGV in `HLRBRep::MakeEdge -> BRepLib_MakeEdge2d -> Geom_Surface::Value`).
static std::mutex& hlr_mutex() {
  static std::mutex m;
  return m;
}

// FILLETS and CHAMFERS (ChFi3d) are not re-entrant: the blend functions keep their
// per-evaluation scratch in function-local statics (`BlendFunc_ConstRad::ComputeValues`
// / `BlendFunc_EvolRad`: the guide point and derivative vectors, read back by other
// members), and `ChFi3d_Builder::StoreData` re-`Load`s one static `GeomAdaptor_Curve`
// for every stripe. Two rounds on two threads would compute with each other's scratch
// — wrong geometry or a fault. Every fillet / chamfer op runs under this lock.
static std::mutex& blend_mutex() {
  static std::mutex m;
  return m;
}

// ---- the shape ARENA ------------------------------------------------------------
// A handle is `(generation << 32) | slot`. Slots are allocated in increasing order; a
// slot's generation is the arena EPOCH current when it was filled, and the epoch only
// advances on `arena_truncate`. So before the first truncate every handle is the bare
// slot index (generation 0) — the historical numbering — and after a truncate a reused
// slot gets a NEW generation, which makes every handle to the released shape STALE
// (`at` refuses it) instead of silently naming the shape that now lives in its slot.
static const unsigned HANDLE_SLOT_BITS = 32;
static const std::size_t HANDLE_SLOT_MASK = 0xFFFFFFFFull;
static_assert(sizeof(std::size_t) >= 8, "the arena handle encoding needs a 64-bit size_t");
static const std::size_t NOT_MOVED = ~static_cast<std::size_t>(0);  // no handle

// A volume that is not measured (yet, or at all).
static const Integral NOT_MEASURED = {std::numeric_limits<double>::quiet_NaN(), 0.0};

// A checked boolean's result, its volume (`NOT_MEASURED` when that failed or was not needed), the
// shares of its faces in it (null when not needed) and where its faces come from.
struct CheckedBoolean {
  TopoDS_Shape shape;
  Integral volume = NOT_MEASURED;
  std::shared_ptr<const ShapeShares> shares;
  FaceHist hist;
};

// `volume`'s measure of a shape (defined with it).
static Integral volume_of(const TopoDS_Shape& shape);

// Whether a face or an edge of `s` holds triangles or polygons (defined with the content keys).
// The exact bytes of a shape leave them out.
static bool carries_mesh(const TopoDS_Shape& s);

std::size_t OcctCtx::push(const TopoDS_Shape& s, FaceHist hist) {
  if (shapes.size() >= HANDLE_SLOT_MASK) {
    throw std::runtime_error("the shape arena is full (2^32 shapes)");
  }
  // Any thread may read the shape from here on. The splines of an arena shape are settled, so
  // those of its pieces, of a compound of such shapes and of a placed one are too.
  if (hist.kind != FaceHist::Piece && hist.kind != FaceHist::Shared &&
      !(hist.kind == FaceHist::Same && s.IsPartner(at(hist.of)))) {
    settle_splines(s);
  }
  shapes.push_back(s);
  gens.push_back(epoch);
  volumes.push_back(NOT_MEASURED);
  shares.push_back(nullptr);
  moved_from.push_back({NOT_MOVED, gp_Trsf()});
  hists.push_back(std::move(hist));
  return (static_cast<std::size_t>(epoch) << HANDLE_SLOT_BITS) | (shapes.size() - 1);
}

std::size_t OcctCtx::push_moved(const TopoDS_Shape& s, std::size_t from, const gp_Trsf& by,
                                FaceHist hist) {
  const std::size_t h = push(s, std::move(hist));
  moved_from.back() = {from, by};
  return h;
}

std::size_t OcctCtx::push(CheckedBoolean b) {
  const std::size_t h = push(b.shape, std::move(b.hist));
  volumes.back() = b.volume;
  shares.back() = std::move(b.shares);
  return h;
}

const TopoDS_Shape& OcctCtx::at(std::size_t h) const {
  const std::size_t slot = h & HANDLE_SLOT_MASK;
  const std::size_t gen = h >> HANDLE_SLOT_BITS;
  if (slot >= shapes.size() && gen >= epoch) {
    throw std::runtime_error("geometry handle out of range");
  }
  if (slot >= shapes.size() || gens[slot] != gen) {
    throw std::runtime_error(
        "geometry handle is stale: its shape was released by an arena truncate");
  }
  return shapes[slot];
}

std::size_t OcctCtx::arena_len() const { return shapes.size(); }

std::uint64_t OcctCtx::arena_epoch() const { return epoch; }

bool OcctCtx::arena_mark_live(std::size_t len, std::uint64_t mark_epoch) const {
  return mark_epoch <= epoch && len <= shapes.size() && (len == 0 || gens[len - 1] <= mark_epoch);
}

void OcctCtx::arena_truncate(std::size_t len, std::uint64_t mark_epoch) {
  // A mark is (len, epoch) taken by the caller. It is STALE when an earlier truncate
  // already released part of the prefix it names: then the slot just below `len` was
  // refilled in a later epoch (or the arena is now shorter than `len`). Truncating to a
  // stale mark would release shapes created after the mark's region was given up, so
  // it is refused, never guessed.
  if (mark_epoch > epoch || len > shapes.size() ||
      (len > 0 && gens[len - 1] > mark_epoch)) {
    throw std::runtime_error(
        "arena_truncate: the mark is stale (an earlier truncate already released part of "
        "the arena it names)");
  }
  if (len == shapes.size()) {
    return;  // nothing allocated since the mark: no handle becomes stale
  }
  if (epoch == 0xFFFFFFFFu) {
    throw std::runtime_error("arena_truncate: the arena generation counter is exhausted");
  }
  // Dropping the TopoDS_Shape values releases the kernel's reference-counted B-rep
  // data (TShape, geometry, triangulations) of every shape created since the mark.
  shapes.resize(len);
  gens.resize(len);
  volumes.resize(len);
  shares.resize(len);
  moved_from.resize(len);
  hists.resize(len);
  ++epoch;
}

std::unique_ptr<ShapeBundle> OcctCtx::arena_export(std::size_t len, std::uint64_t mark_epoch,
                                                   rust::Vec<std::size_t>& handles) {
  // The same staleness rule as `arena_truncate` (checked BEFORE anything moves).
  if (mark_epoch > epoch || len > shapes.size() ||
      (len > 0 && gens[len - 1] > mark_epoch)) {
    throw std::runtime_error(
        "arena_export: the mark is stale (an earlier truncate already released part of "
        "the arena it names)");
  }
  try {
    auto bundle = std::make_unique<ShapeBundle>();
    bundle->shapes.reserve(shapes.size() - len);
    bundle->hists.reserve(shapes.size() - len);
    // An operand named by its position in the bundle; one that stays behind has none.
    const auto in_bundle = [&](std::size_t& operand) {
      const std::size_t slot = operand & HANDLE_SLOT_MASK;
      if (slot < len) {
        return false;
      }
      operand = slot - len;
      return true;
    };
    for (std::size_t slot = len; slot < shapes.size(); ++slot) {
      handles.push_back((static_cast<std::size_t>(gens[slot]) << HANDLE_SLOT_BITS) | slot);
      bundle->shapes.push_back(shapes[slot]);
      FaceHist hist = std::move(hists[slot]);
      const bool has_of = hist.kind == FaceHist::Same || hist.kind == FaceHist::Piece;
      bool whole = !has_of || in_bundle(hist.of);
      if (hist.sources) {
        for (std::size_t& operand : hist.sources->operands) {
          whole = in_bundle(operand) && whole;
        }
      }
      bundle->hists.push_back(whole ? std::move(hist) : FaceHist());
    }
    // The arena lets go of every exported shape: the bundle holds the only references
    // this context had (its kept memo shapes are deep copies sharing no TShape with them).
    arena_truncate(len, mark_epoch);
    return bundle;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT arena_export: ") + e.GetMessageString());
  } catch (const std::exception&) {
    throw;
  } catch (...) {
    throw std::runtime_error("OCCT arena_export: unknown C++ exception");
  }
}

rust::Vec<std::size_t> OcctCtx::arena_import(std::unique_ptr<ShapeBundle> bundle) {
  try {
    rust::Vec<std::size_t> out;
    if (!bundle) {
      throw std::runtime_error("arena_import: no bundle");
    }
    if (bundle->shapes.size() > HANDLE_SLOT_MASK - shapes.size()) {
      throw std::runtime_error("the shape arena is full (2^32 shapes)");
    }
    out.reserve(bundle->shapes.size());
    for (std::size_t i = 0; i < bundle->shapes.size(); ++i) {
      FaceHist hist = i < bundle->hists.size() ? std::move(bundle->hists[i]) : FaceHist();
      // The operands precede their result, so they are in this arena already.
      if (hist.kind == FaceHist::Same || hist.kind == FaceHist::Piece) {
        hist.of = out[hist.of];
      }
      if (hist.sources) {
        for (std::size_t& operand : hist.sources->operands) {
          operand = out[operand];
        }
      }
      out.push_back(push(bundle->shapes[i], std::move(hist)));
    }
    return out;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT arena_import: ") + e.GetMessageString());
  } catch (const std::exception&) {
    throw;
  } catch (...) {
    throw std::runtime_error("OCCT arena_import: unknown C++ exception");
  }
}

// ---- face HISTORY -----------------------------------------------------------------
// Which operand face each face of an operation's result was taken over from (`FaceHist`).

struct FaceIndex {
  TopTools_IndexedMapOfShape faces;
  explicit FaceIndex(const TopoDS_Shape& s) { TopExp::MapShapes(s, TopAbs_FACE, faces); }
};

// One operand of a recorded operation: its arena handle and the shape the operation was
// GIVEN (the arena shape, or a private copy of it, which has the same face order).
using HistOperand = std::pair<std::size_t, TopoDS_Shape>;

// Gives every face of `result` its source: for each operand face in (operand, face) order,
// the faces `images(face, take)` passes to `take`. A face two operands lie on (coplanar faces
// merged by a fuse) keeps the first one, so the table does not depend on the kernel's own
// order. A failure to read the history never fails the operation: the faces are then unknown.
template <class Images>
static FaceHist face_table(const TopoDS_Shape& result, const std::vector<HistOperand>& operands,
                           Images images) {
  try {
    FaceHist hist;
    hist.kind = FaceHist::Table;
    hist.sources = std::make_unique<FaceHist::Sources>();
    FaceHist::Sources& src = *hist.sources;
    TopTools_IndexedMapOfShape made;
    TopExp::MapShapes(result, TopAbs_FACE, made);
    src.faces.assign(static_cast<std::size_t>(made.Extent()), 0);
    std::uint32_t code = 1;
    for (const HistOperand& operand : operands) {
      src.operands.push_back(operand.first);
      src.starts.push_back(code - 1);
      TopTools_IndexedMapOfShape faces;
      TopExp::MapShapes(operand.second, TopAbs_FACE, faces);
      for (Standard_Integer i = 1; i <= faces.Extent(); ++i, ++code) {
        images(faces(i), [&](const TopoDS_Shape& face) {
          const Standard_Integer at = made.FindIndex(face);
          if (at > 0 && src.faces[static_cast<std::size_t>(at - 1)] == 0) {
            src.faces[static_cast<std::size_t>(at - 1)] = code;
          }
        });
      }
    }
    return hist;
  } catch (const Standard_Failure&) {
    return FaceHist();
  } catch (const std::exception&) {
    return FaceHist();
  }
}

// The history of a finished BRepBuilderAPI_MakeShape-like builder (a boolean, a blend, a
// shell): a face is taken over where the builder calls it modified, or where it is still
// there as it was. Every other face of `result` was made by the operation.
template <class Builder>
static FaceHist builder_faces(Builder& op, const TopoDS_Shape& result,
                              const std::vector<HistOperand>& operands) {
  return face_table(result, operands, [&](const TopoDS_Shape& face, const auto& take) {
    take(face);
    for (TopTools_ListOfShape::Iterator it(op.Modified(face)); it.More(); it.Next()) {
      take(it.Value());
    }
  });
}

std::size_t OcctCtx::face_total(std::size_t h) const {
  try {
    TopTools_IndexedMapOfShape faces;
    TopExp::MapShapes(at(h), TopAbs_FACE, faces);
    return static_cast<std::size_t>(faces.Extent());
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT face_total: ") + e.GetMessageString());
  }
}

std::uint8_t OcctCtx::face_history(std::size_t h, rust::Vec<std::size_t>& operands,
                                   rust::Vec<std::uint32_t>& faces) const {
  try {
    const TopoDS_Shape& shape = at(h);
    const FaceHist& hist = hists[h & HANDLE_SLOT_MASK];
    const std::uint32_t none = 0xFFFFFFFFu;
    if (hist.kind == FaceHist::Same) {
      operands.push_back(hist.of);
    }
    if (hist.kind == FaceHist::Piece) {
      const TopoDS_Shape& whole = at(hist.of);
      std::shared_ptr<const FaceIndex>& index = hists[hist.of & HANDLE_SLOT_MASK].index;
      if (!index) {
        index = std::make_shared<const FaceIndex>(whole);
      }
      operands.push_back(hist.of);
      const FaceIndex own(shape);
      faces.reserve(2 * static_cast<std::size_t>(own.faces.Extent()));
      for (Standard_Integer i = 1; i <= own.faces.Extent(); ++i) {
        const Standard_Integer k = index->faces.FindIndex(own.faces(i));
        faces.push_back(k > 0 ? 0 : none);
        faces.push_back(k > 0 ? static_cast<std::uint32_t>(k - 1) : none);
      }
      return FaceHist::Table;
    }
    if (!hist.sources) {
      return hist.kind;
    }
    FaceHist looked_up;
    if (hist.kind == FaceHist::Shared) {
      std::vector<HistOperand> parts;
      for (const std::size_t operand : hist.sources->operands) {
        parts.emplace_back(operand, at(operand));
      }
      looked_up = face_table(shape, parts,
                             [](const TopoDS_Shape& face, const auto& take) { take(face); });
    }
    const FaceHist::Sources* src =
        hist.kind == FaceHist::Shared ? looked_up.sources.get() : hist.sources.get();
    if (src == nullptr) {
      return FaceHist::Unknown;
    }
    for (const std::size_t operand : src->operands) {
      operands.push_back(operand);
    }
    faces.reserve(2 * src->faces.size());
    for (const std::uint32_t code : src->faces) {
      if (code == 0) {
        faces.push_back(none);
        faces.push_back(none);
        continue;
      }
      const auto next = std::upper_bound(src->starts.begin(), src->starts.end(), code - 1);
      const std::size_t operand = static_cast<std::size_t>(next - src->starts.begin()) - 1;
      faces.push_back(static_cast<std::uint32_t>(operand));
      faces.push_back(code - 1 - src->starts[operand]);
    }
    return FaceHist::Table;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT face_history: ") + e.GetMessageString());
  } catch (const std::exception&) {
    throw;
  } catch (...) {
    throw std::runtime_error("OCCT face_history: unknown C++ exception");
  }
}

// ---- the geometry MEMO (P2) ------------------------------------------------------
// Every TShape of `s` (the root and all its sub-shapes), by identity. Membership tests
// only — the set's pointer order never reaches a result.
static void memo_collect_tshapes(const TopoDS_Shape& s,
                                 std::set<const TopoDS_TShape*>& out) {
  if (!out.insert(s.TShape().get()).second) {
    return;  // a shared sub-shape: already walked
  }
  for (TopoDS_Iterator it(s, Standard_False, Standard_False); it.More(); it.Next()) {
    memo_collect_tshapes(it.Value(), out);
  }
}

// Whether `s` (or any sub-shape) is one of the TShapes in `src`.
static bool memo_shares_tshape(const TopoDS_Shape& s,
                               const std::set<const TopoDS_TShape*>& src,
                               std::set<const TopoDS_TShape*>& seen) {
  const TopoDS_TShape* t = s.TShape().get();
  if (src.count(t) != 0) {
    return true;
  }
  if (!seen.insert(t).second) {
    return false;
  }
  for (TopoDS_Iterator it(s, Standard_False, Standard_False); it.More(); it.Next()) {
    if (memo_shares_tshape(it.Value(), src, seen)) {
      return true;
    }
  }
  return false;
}

// The private working copy of a blend's / shell's input (BRepBuilderAPI_Copy: geometry
// copied, no triangulation). BRepFilletAPI_MakeFillet / _MakeChamfer and
// BRepOffsetAPI_MakeThickSolid raise tolerances and add pcurves on the shape they are
// given, and the input is an ARENA shape other constructions share: run on it, they would
// change what those constructions write — and differently on a run that reads the blend
// back from the geometry cache (and never runs it) than on one that builds it. On this copy
// the arena shape stays exactly as built. The copy has the source's sub-shape order,
// geometry and tolerances, so the result is the one the source would give.
TopoDS_Shape private_operand(const TopoDS_Shape& s, const char* what) {
  BRepBuilderAPI_Copy copier(s, /*copyGeom=*/Standard_True, /*copyMesh=*/Standard_False);
  if (!copier.IsDone() || copier.Shape().IsNull()) {
    throw std::runtime_error(std::string(what) + ": could not copy the input solid");
  }
  return copier.Shape();
}

// A deep copy (BRepBuilderAPI_Copy: geometry copied, no triangulation) that shares NO
// TShape with its source, so a destructive boolean, a mesh or a tolerance fix applied to
// one copy can never reach another — each instance behaves exactly like an independent
// build. The copier returns a GEOMETRY-FREE part (an empty compound — e.g. a cut that
// removed everything) unchanged, i.e. SHARED; such a shape is refused (the lowering then
// simply rebuilds it), so the no-sharing contract is verified, never assumed.
static TopoDS_Shape memo_deep_copy(const TopoDS_Shape& s, const char* what) {
  if (s.IsNull()) {
    throw std::runtime_error(std::string(what) + ": the shape is null");
  }
  BRepBuilderAPI_Copy copier(s, /*copyGeom=*/Standard_True, /*copyMesh=*/Standard_False);
  if (!copier.IsDone()) {
    throw std::runtime_error(std::string(what) + ": the deep copy failed");
  }
  TopoDS_Shape out = copier.Shape();
  if (out.IsNull()) {
    throw std::runtime_error(std::string(what) + ": the deep copy is null");
  }
  std::set<const TopoDS_TShape*> src;
  memo_collect_tshapes(s, src);
  std::set<const TopoDS_TShape*> seen;
  if (memo_shares_tshape(out, src, seen)) {
    throw std::runtime_error(std::string(what) +
                             ": the copy would share topology with its source (a "
                             "geometry-free part); not memoized");
  }
  return out;
}

std::size_t OcctCtx::memo_keep(std::size_t h) {
  try {
    memo_shapes.push_back(memo_deep_copy(at(h), "memo_keep"));
    memo_from.push_back(h);
    return memo_shapes.size() - 1;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT memo_keep: ") + e.GetMessageString());
  } catch (const std::exception&) {
    throw;  // already a clear std::runtime_error (e.g. a stale arena handle)
  } catch (...) {
    throw std::runtime_error("OCCT memo_keep: unknown C++ exception");
  }
}

std::size_t OcctCtx::memo_instance(std::size_t slot) {
  try {
    if (slot >= memo_shapes.size()) {
      throw std::runtime_error("memo_instance: memo slot out of range");
    }
    return push_moved(memo_deep_copy(memo_shapes[slot], "memo_instance"), memo_from[slot],
                      gp_Trsf());
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT memo_instance: ") + e.GetMessageString());
  } catch (const std::exception&) {
    throw;
  } catch (...) {
    throw std::runtime_error("OCCT memo_instance: unknown C++ exception");
  }
}

// The persistent geometry cache (src/geom_cache.rs): a shape as bytes and back, EXACTLY.
//
// The topology and geometry are OCCT's classic binary BRep (BinTools_ShapeSet: doubles as
// written, the TShape sharing, the flags, no mesh). Its one lossy part is the LOCATIONS: the
// reader rebuilds every elementary gp_Trsf with SetValues, which re-orthogonalizes the
// matrix and turns a translation into a "compound" transform — a moved member read back
// transforms its points through a matrix whose zeros may come out as -0. So a table of the
// exact transforms (scale, form, matrix, translation, by bit pattern) precedes the BRep, and
// the reader swaps exact datums in before any shape is read (ExactShapeSet::ReadGeometry,
// the hook between the location and geometry sections). A composed location is rebuilt
// from its exact datums the way TopLoc composes it and must reproduce the recorded
// cumulative transform bit for bit.
//
// Only a shape whose bytes read back to one that writes the SAME bytes again counts, so a shape
// served by the cache is the shape that was built: the same downstream booleans, the same STEP /
// STL bytes. `brep_bytes` finds that out before it returns them, `brep_load` with `check` when it
// reads them.
namespace {

struct TrsfFields {  // the layout of gp_Trsf's (private) members
  Standard_Real scale;
  gp_TrsfForm shape;
  gp_Mat matrix;
  gp_XYZ loc;
};
static_assert(sizeof(TrsfFields) == sizeof(gp_Trsf), "gp_Trsf has the expected layout");
static_assert(std::is_trivially_copyable<gp_Trsf>::value, "gp_Trsf is trivially copyable");

const char GEOM_BYTES_MAGIC[] = "DATUM-BREP 1\n";

void put_u64(std::string& out, std::uint64_t v) {
  for (int i = 0; i < 8; ++i) {
    out.push_back(static_cast<char>((v >> (8 * i)) & 0xffu));
  }
}

void put_f64(std::string& out, double d) {
  std::uint64_t v;
  std::memcpy(&v, &d, sizeof v);
  put_u64(out, v);
}

bool get_u64(const char*& p, const char* end, std::uint64_t& v) {
  if (end - p < 8) {
    return false;
  }
  v = 0;
  for (int i = 0; i < 8; ++i) {
    v |= static_cast<std::uint64_t>(static_cast<unsigned char>(p[i])) << (8 * i);
  }
  p += 8;
  return true;
}

bool get_f64(const char*& p, const char* end, double& d) {
  std::uint64_t v;
  if (!get_u64(p, end, v)) {
    return false;
  }
  std::memcpy(&d, &v, sizeof d);
  return true;
}

void put_trsf(std::string& out, const gp_Trsf& t) {
  TrsfFields f;
  std::memcpy(static_cast<void*>(&f), static_cast<const void*>(&t), sizeof f);
  put_f64(out, f.scale);
  put_u64(out, static_cast<std::uint64_t>(static_cast<int>(f.shape)));
  for (int i = 1; i <= 3; ++i) {
    for (int j = 1; j <= 3; ++j) {
      put_f64(out, f.matrix.Value(i, j));
    }
  }
  put_f64(out, f.loc.X());
  put_f64(out, f.loc.Y());
  put_f64(out, f.loc.Z());
}

bool get_trsf(const char*& p, const char* end, gp_Trsf& t) {
  TrsfFields f;
  std::memcpy(static_cast<void*>(&f), static_cast<const void*>(&t), sizeof f);
  std::uint64_t form = 0;
  double m[9], x, y, z;
  if (!get_f64(p, end, f.scale) || !get_u64(p, end, form) || form > 16) {
    return false;
  }
  for (double& v : m) {
    if (!get_f64(p, end, v)) {
      return false;
    }
  }
  if (!get_f64(p, end, x) || !get_f64(p, end, y) || !get_f64(p, end, z)) {
    return false;
  }
  f.shape = static_cast<gp_TrsfForm>(static_cast<int>(form));
  f.matrix = gp_Mat(m[0], m[1], m[2], m[3], m[4], m[5], m[6], m[7], m[8]);
  f.loc = gp_XYZ(x, y, z);
  std::memcpy(static_cast<void*>(&t), static_cast<const void*>(&f), sizeof f);
  return true;
}

bool same_trsf(const gp_Trsf& a, const gp_Trsf& b) {
  std::string x, y;
  put_trsf(x, a);
  put_trsf(y, b);
  return x == y;
}

// A location of the set that is ONE datum to the power 1 (written as its transform).
bool elementary(const TopLoc_Location& l) {
  return !l.IsIdentity() && l.FirstPower() == 1 && l.NextLocation().IsIdentity();
}

// The classic binary shape set, with the exact transforms swapped in after the location
// section is read (see above). `exact[i]` is location i+1's transform: its datum's for an
// elementary one, its cumulative one (checked) for a composed one.
class ExactShapeSet : public BinTools_ShapeSet {
 public:
  std::vector<std::pair<bool, gp_Trsf>> exact;
  bool exact_ok = true;

  void ReadGeometry(Standard_IStream& is, const Message_ProgressRange& range) override {
    swap_in_exact_locations();
    BinTools_ShapeSet::ReadGeometry(is, range);
  }

 private:
  TopLoc_Location rebuild(const TopLoc_Location& l,
                          const std::map<const TopLoc_Datum3D*, Handle(TopLoc_Datum3D)>& datums) {
    if (l.IsIdentity()) {
      return l;
    }
    auto it = datums.find(l.FirstDatum().get());
    if (it == datums.end()) {
      exact_ok = false;
      return TopLoc_Location();
    }
    // <l> = NextLocation() * FirstDatum() ^ FirstPower()
    return rebuild(l.NextLocation(), datums) * TopLoc_Location(it->second).Powered(l.FirstPower());
  }

  void swap_in_exact_locations() {
    BinTools_LocationSet& set = ChangeLocations();
    const Standard_Integer n = set.NbLocations();
    if (n < 0 || static_cast<std::size_t>(n) != exact.size()) {
      exact_ok = false;
      return;
    }
    std::vector<TopLoc_Location> lossy;
    lossy.reserve(exact.size());
    for (Standard_Integer i = 1; i <= n; ++i) {
      lossy.push_back(set.Location(i));
    }
    std::map<const TopLoc_Datum3D*, Handle(TopLoc_Datum3D)> datums;
    for (std::size_t i = 0; i < lossy.size(); ++i) {
      if (exact[i].first != elementary(lossy[i])) {
        exact_ok = false;
        return;
      }
      if (exact[i].first) {
        datums[lossy[i].FirstDatum().get()] = new TopLoc_Datum3D(exact[i].second);
      }
    }
    set.Clear();
    for (std::size_t i = 0; i < lossy.size(); ++i) {
      const TopLoc_Location l = rebuild(lossy[i], datums);
      if (!exact_ok || set.Add(l) != static_cast<Standard_Integer>(i + 1) ||
          (!exact[i].first && !same_trsf(l.Transformation(), exact[i].second))) {
        exact_ok = false;
        return;
      }
    }
  }
};

// The exact FRAMES of the analytic geometry (the other lossy part of the BRep reader): a
// plane / cylinder / cone / sphere / torus's gp_Ax3, a line's gp_Ax1, a circle / ellipse's
// gp_Ax2, their 2D counterparts and the direction / axis of a swept surface are rebuilt by
// the reader from normalized directions and cross products, so a zero can come back as -0.
// Written: every such object reachable from the shape (faces' surfaces, edges' curves and
// pcurves, vertices' point representations; basis curves / surfaces recursively), each
// once, in a fixed traversal order, as its raw frame bits. Read: the same traversal over
// the read shape (the same topology and sharing) sets each frame back exactly.
template <class T>
void put_raw(std::string& out, const T& v) {
  static_assert(std::is_trivially_copyable<T>::value && sizeof(T) % 8 == 0, "raw frame");
  const char* b = reinterpret_cast<const char*>(&v);
  out.append(b, sizeof(T));
}

struct UvPair {
  gp_Pnt2d a, b;
};

class GeomFrames {
 public:
  explicit GeomFrames(std::string* out) : out_(out) {}
  GeomFrames(const char* p, const char* end) : p_(p), end_(end) {}

  bool ok = true;
  bool consumed() const { return p_ == end_; }

  void shape(const TopoDS_Shape& s) {
    TopTools_IndexedMapOfShape faces, edges, vertices;
    TopExp::MapShapes(s, TopAbs_FACE, faces);
    TopExp::MapShapes(s, TopAbs_EDGE, edges);
    TopExp::MapShapes(s, TopAbs_VERTEX, vertices);
    for (Standard_Integer i = 1; i <= faces.Extent(); ++i) {
      Handle(BRep_TFace) tf = Handle(BRep_TFace)::DownCast(faces(i).TShape());
      if (!tf.IsNull()) {
        surface(tf->Surface());
      }
    }
    for (Standard_Integer i = 1; i <= edges.Extent(); ++i) {
      Handle(BRep_TEdge) te = Handle(BRep_TEdge)::DownCast(edges(i).TShape());
      if (te.IsNull() || !first(te.get())) {
        continue;
      }
      for (BRep_ListIteratorOfListOfCurveRepresentation it(te->Curves()); it.More(); it.Next()) {
        const Handle(BRep_CurveRepresentation)& cr = it.Value();
        if (cr->IsCurve3D()) {
          curve(cr->Curve3D());
        }
        if (cr->IsCurveOnSurface()) {
          curve2d(cr->PCurve());
          if (cr->IsCurveOnClosedSurface()) {
            curve2d(cr->PCurve2());
          }
          surface(cr->Surface());
          // The reader recomputes a pcurve's end UV points from the pcurve itself; the
          // stored ones (kept by the algorithm that made the edge) are set back exactly.
          if (Handle(BRep_CurveOnSurface) cos = Handle(BRep_CurveOnSurface)::DownCast(cr)) {
            UvPair uv;
            cos->UVPoints(uv.a, uv.b);
            if (frame('u', uv)) cos->SetUVPoints(uv.a, uv.b);
          }
          if (Handle(BRep_CurveOnClosedSurface) cc =
                  Handle(BRep_CurveOnClosedSurface)::DownCast(cr)) {
            UvPair uv;
            cc->UVPoints2(uv.a, uv.b);
            if (frame('v', uv)) cc->SetUVPoints2(uv.a, uv.b);
          }
        }
        if (cr->IsRegularity()) {
          surface(cr->Surface());
          surface(cr->Surface2());
        }
      }
    }
    for (Standard_Integer i = 1; i <= vertices.Extent(); ++i) {
      Handle(BRep_TVertex) tv = Handle(BRep_TVertex)::DownCast(vertices(i).TShape());
      if (tv.IsNull()) {
        continue;
      }
      for (BRep_ListIteratorOfListOfPointRepresentation it(tv->Points()); it.More(); it.Next()) {
        const Handle(BRep_PointRepresentation)& pr = it.Value();
        if (pr->IsPointOnCurve()) {
          curve(pr->Curve());
        }
        if (pr->IsPointOnCurveOnSurface()) {
          curve2d(pr->PCurve());
          surface(pr->Surface());
        }
        if (pr->IsPointOnSurface()) {
          surface(pr->Surface());
        }
      }
    }
  }

 private:
  std::string* out_ = nullptr;
  const char* p_ = nullptr;
  const char* end_ = nullptr;
  std::set<const Standard_Transient*> seen_;

  bool first(const Standard_Transient* t) { return t != nullptr && seen_.insert(t).second; }

  // Write mode: record `v` (returns false: nothing to set). Read mode: read it back
  // (returns true: the caller sets it), or flag the stream as foreign.
  template <class T>
  bool frame(char tag, T& v) {
    static_assert(std::is_trivially_copyable<T>::value && sizeof(T) % 8 == 0, "raw frame");
    if (out_ != nullptr) {
      out_->push_back(tag);
      put_raw(*out_, v);
      return false;
    }
    if (!ok || end_ - p_ < static_cast<std::ptrdiff_t>(1 + sizeof(T)) || *p_ != tag) {
      ok = false;
      return false;
    }
    std::memcpy(static_cast<void*>(&v), p_ + 1, sizeof(T));
    p_ += 1 + sizeof(T);
    return true;
  }

  void surface(const Handle(Geom_Surface)& s) {
    if (s.IsNull() || !first(s.get())) {
      return;
    }
    if (Handle(Geom_ElementarySurface) e = Handle(Geom_ElementarySurface)::DownCast(s)) {
      gp_Ax3 a = e->Position();
      if (frame('S', a)) e->SetPosition(a);
    } else if (Handle(Geom_SurfaceOfRevolution) r = Handle(Geom_SurfaceOfRevolution)::DownCast(s)) {
      gp_Ax1 a = r->Axis();
      if (frame('R', a)) r->SetAxis(a);
      curve(r->BasisCurve());
    } else if (Handle(Geom_SurfaceOfLinearExtrusion) x =
                   Handle(Geom_SurfaceOfLinearExtrusion)::DownCast(s)) {
      gp_Dir d = x->Direction();
      if (frame('X', d)) x->SetDirection(d);
      curve(x->BasisCurve());
    } else if (Handle(Geom_OffsetSurface) o = Handle(Geom_OffsetSurface)::DownCast(s)) {
      surface(o->BasisSurface());
    } else if (Handle(Geom_RectangularTrimmedSurface) t =
                   Handle(Geom_RectangularTrimmedSurface)::DownCast(s)) {
      surface(t->BasisSurface());
    }
  }

  void curve(const Handle(Geom_Curve)& c) {
    if (c.IsNull() || !first(c.get())) {
      return;
    }
    if (Handle(Geom_Line) l = Handle(Geom_Line)::DownCast(c)) {
      gp_Ax1 a = l->Position();
      if (frame('L', a)) l->SetPosition(a);
    } else if (Handle(Geom_Conic) k = Handle(Geom_Conic)::DownCast(c)) {
      gp_Ax2 a = k->Position();
      if (frame('C', a)) k->SetPosition(a);
    } else if (Handle(Geom_OffsetCurve) o = Handle(Geom_OffsetCurve)::DownCast(c)) {
      gp_Dir d = o->Direction();
      if (frame('O', d)) o->SetDirection(d);
      curve(o->BasisCurve());
    } else if (Handle(Geom_TrimmedCurve) t = Handle(Geom_TrimmedCurve)::DownCast(c)) {
      curve(t->BasisCurve());
    }
  }

  void curve2d(const Handle(Geom2d_Curve)& c) {
    if (c.IsNull() || !first(c.get())) {
      return;
    }
    if (Handle(Geom2d_Line) l = Handle(Geom2d_Line)::DownCast(c)) {
      gp_Ax2d a = l->Position();
      if (frame('l', a)) l->SetPosition(a);
    } else if (Handle(Geom2d_Conic) k = Handle(Geom2d_Conic)::DownCast(c)) {
      gp_Ax22d a = k->Position();
      if (frame('c', a)) k->SetAxis(a);
    } else if (Handle(Geom2d_OffsetCurve) o = Handle(Geom2d_OffsetCurve)::DownCast(c)) {
      curve2d(o->BasisCurve());
    } else if (Handle(Geom2d_TrimmedCurve) t = Handle(Geom2d_TrimmedCurve)::DownCast(c)) {
      curve2d(t->BasisCurve());
    }
  }
};

std::string exact_brep_write(const TopoDS_Shape& shape) {
  BinTools_ShapeSet set;
  set.SetWithTriangles(Standard_False);
  set.SetFormatNb(BinTools_FormatVersion_VERSION_3);
  set.Add(shape);
  std::string out(GEOM_BYTES_MAGIC);
  const BinTools_LocationSet& locs = set.Locations();
  put_u64(out, static_cast<std::uint64_t>(locs.NbLocations()));
  for (Standard_Integer i = 1; i <= locs.NbLocations(); ++i) {
    const TopLoc_Location& l = locs.Location(i);
    const bool elem = elementary(l);
    out.push_back(elem ? '\1' : '\2');
    put_trsf(out, elem ? l.FirstDatum()->Transformation() : l.Transformation());
  }
  std::string frames;
  GeomFrames(&frames).shape(shape);
  put_u64(out, static_cast<std::uint64_t>(frames.size()));
  out += frames;
  std::ostringstream os(std::ios::out | std::ios::binary);
  set.Write(os);
  set.Write(shape, os);
  if (!os) {
    throw std::runtime_error("writing the shape failed");
  }
  out += os.str();
  return out;
}

bool exact_brep_read(const std::string& bytes, TopoDS_Shape& shape) {
  const std::size_t magic = sizeof(GEOM_BYTES_MAGIC) - 1;
  if (bytes.compare(0, magic, GEOM_BYTES_MAGIC) != 0) {
    return false;
  }
  const char* p = bytes.data() + magic;
  const char* end = bytes.data() + bytes.size();
  std::uint64_t n = 0;
  if (!get_u64(p, end, n) || n > bytes.size()) {
    return false;
  }
  ExactShapeSet set;
  set.exact.reserve(static_cast<std::size_t>(n));
  for (std::uint64_t i = 0; i < n; ++i) {
    if (p == end) {
      return false;
    }
    const char kind = *p++;
    gp_Trsf t;
    if ((kind != '\1' && kind != '\2') || !get_trsf(p, end, t)) {
      return false;
    }
    set.exact.emplace_back(kind == '\1', t);
  }
  std::uint64_t frames_len = 0;
  if (!get_u64(p, end, frames_len) || frames_len > static_cast<std::uint64_t>(end - p)) {
    return false;
  }
  const char* frames = p;
  p += frames_len;
  const std::string rest(p, end);
  std::istringstream is(rest, std::ios::in | std::ios::binary);
  set.Read(is);
  if (!set.exact_ok || !is) {
    return false;
  }
  set.ReadSubs(shape, is, set.NbShapes());
  if (shape.IsNull()) {
    return false;
  }
  GeomFrames patch(frames, frames + frames_len);
  patch.shape(shape);
  return patch.ok && patch.consumed();
}

// Reads `bytes` to a shape that writes the same bytes again; throws when there is none.
TopoDS_Shape exact_shape(const std::string& bytes) {
  TopoDS_Shape s;
  if (!exact_brep_read(bytes, s)) {
    throw std::runtime_error("the shape does not read back");
  }
  if (exact_brep_write(s) != bytes) {
    throw std::runtime_error("the shape does not read back exactly");
  }
  return s;
}

// The exact bytes of `s` when they read back EXACTLY; throws otherwise.
std::string read_back_bytes(const TopoDS_Shape& s) {
  const std::string bytes = exact_brep_write(s);
  exact_shape(bytes);
  return bytes;
}

// `bytes` onto a vector of the bridge, at once.
void append(rust::Vec<std::uint8_t>& to, const std::string& bytes) {
  append_bytes(to, rust::Slice<const std::uint8_t>(
                       reinterpret_cast<const std::uint8_t*>(bytes.data()), bytes.size()));
}

}  // namespace

rust::Vec<std::uint8_t> OcctCtx::brep_write(std::size_t h) const {
  try {
    rust::Vec<std::uint8_t> out;
    append(out, exact_brep_write(at(h)));
    return out;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT brep_write: ") + e.GetMessageString());
  } catch (const std::exception&) {
    throw;
  } catch (...) {
    throw std::runtime_error("OCCT brep_write: unknown C++ exception");
  }
}

rust::Vec<std::uint8_t> OcctCtx::brep_bytes(std::size_t h) const {
  try {
    rust::Vec<std::uint8_t> out;
    append(out, read_back_bytes(at(h)));
    return out;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT brep_bytes: ") + e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("brep_bytes: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT brep_bytes: unknown C++ exception");
  }
}

bool OcctCtx::has_mesh(std::size_t h) const { return carries_mesh(at(h)); }

std::size_t OcctCtx::brep_load(rust::Slice<const std::uint8_t> bytes, bool check) {
  try {
    const std::string data(reinterpret_cast<const char*>(bytes.data()), bytes.size());
    if (check) {
      return push(exact_shape(data));
    }
    TopoDS_Shape s;
    if (!exact_brep_read(data, s)) {
      throw std::runtime_error("brep_load: the bytes are not a shape written by brep_bytes");
    }
    return push(s);
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT brep_load: ") + e.GetMessageString());
  } catch (const std::exception&) {
    throw;
  } catch (...) {
    throw std::runtime_error("OCCT brep_load: unknown C++ exception");
  }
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
    return push(s, FaceHist::made());
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT cylinder: ") +
                             e.GetMessageString());
  } catch (const std::exception&) {
    throw;  // already a clear std::runtime_error (e.g. a stale arena handle)
  } catch (...) {
    throw std::runtime_error("OCCT cylinder: unknown C++ exception");
  }
}

std::size_t OcctCtx::cone(double base_r, double top_r, double height) {
  try {
    // As in cylinder(): require finiteness so +Infinity cannot slip past a bare
    // `> 0` guard and build a degenerate, kernel-hanging solid. A radius may be
    // ZERO (one end of the frustum tapers to a point — a true cone), but not
    // both (a zero-radius zero-radius "cone" is a line); the lowerer (E0469)
    // already rejects equal/both-zero radii, but the boundary re-guards so a
    // direct caller cannot build a degenerate solid / FAULT the kernel.
    if (!std::isfinite(base_r) || !std::isfinite(top_r) ||
        !std::isfinite(height) || base_r < 0.0 || top_r < 0.0 || height <= 0.0 ||
        (base_r == 0.0 && top_r == 0.0)) {
      throw std::runtime_error(
          "cone: radii must be non-negative and finite (not both zero) and "
          "height must be positive and finite");
    }
    gp_Ax2 axis(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0));
    TopoDS_Shape s =
        BRepPrimAPI_MakeCone(axis, base_r, top_r, height).Shape();
    return push(s, FaceHist::made());
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT cone: ") + e.GetMessageString());
  } catch (const std::exception& e) {
    // Preserve cone's own validation messages (a std::runtime_error is not a
    // Standard_Failure, so without this it would be masked as "unknown").
    throw std::runtime_error(std::string("cone: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT cone: unknown C++ exception");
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
    return push(s, FaceHist::made());
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT box: ") + e.GetMessageString());
  } catch (const std::exception&) {
    throw;  // already a clear std::runtime_error (e.g. a stale arena handle)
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
    return push(solid, FaceHist::made());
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

// ---- W3 modeling vocabulary: sphere, general revolve ---------------------------------

// The volume (mm^3) of `s`, signed for an inside-out solid.
static double signed_volume(const TopoDS_Shape& s) { return volume_integral(s).value; }

// The area (mm^2) of a face built from a wire, which may run either way round.
static double wire_area(const TopoDS_Face& f) { return std::fabs(area_integral(f).value); }

// Require `solid` to be a VALID solid of finite, positive volume, turning an inside-out
// result (negative volume — the sweep/revolve direction ran against the face normal)
// right side out (the caller prefixes its op name to the error). Returns the (possibly
// reversed) shape.
static TopoDS_Shape require_valid_positive_solid(TopoDS_Shape solid) {
  if (solid.IsNull()) {
    throw std::runtime_error("produced a null solid");
  }
  if (!BRepCheck_Analyzer(solid).IsValid()) {
    throw std::runtime_error("produced an invalid solid");
  }
  double vol = signed_volume(solid);
  if (!std::isfinite(vol)) {
    throw std::runtime_error("the result has a non-finite volume");
  }
  if (vol < 0.0) {
    solid.Reverse();
    vol = -vol;
  }
  if (!(vol > 1e-9)) {
    throw std::runtime_error("the result encloses no volume");
  }
  if (solid.ShapeType() == TopAbs_SOLID && solid.Orientation() == TopAbs_REVERSED) {
    // An inside-out SHELL is turned, not the solid around it: a boolean that finds a solid
    // flagged reversed inside a compound takes it for its complement (a pattern of helix sweeps
    // fused with a body lost their overlap).
    BRep_Builder builder;
    TopoDS_Solid turned;
    builder.MakeSolid(turned);
    for (TopoDS_Iterator shell(solid); shell.More(); shell.Next()) {
      builder.Add(turned, shell.Value());
    }
    return turned;
  }
  return solid;
}

// Require `s` to be a planar profile FACE lying in the z = 0 plane — the convention every
// profile op (`profile`, `offset_profile`, `fillet_profile`) produces. Every boundary
// edge must sit on z = 0 (its tight box), which also pins the plane itself.
static TopoDS_Face planar_z0_face(const TopoDS_Shape& s) {
  if (s.IsNull() || s.ShapeType() != TopAbs_FACE) {
    throw std::runtime_error("the profile is not a face");
  }
  const TopoDS_Face face = TopoDS::Face(s);
  BRepAdaptor_Surface surf(face);
  if (surf.GetType() != GeomAbs_Plane) {
    throw std::runtime_error("the profile is not planar");
  }
  const gp_Dir n = surf.Plane().Axis().Direction();
  bool any_edge = false;
  for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next()) {
    if (BRep_Tool::Degenerated(TopoDS::Edge(ex.Current()))) {
      continue;
    }
    Bnd_Box b;
    BRepBndLib::AddOptimal(ex.Current(), b, Standard_False, Standard_False);
    if (b.IsVoid()) {
      continue;
    }
    double x0, y0, z0, x1, y1, z1;
    b.Get(x0, y0, z0, x1, y1, z1);
    if (std::fabs(z0) > 1e-7 || std::fabs(z1) > 1e-7) {
      throw std::runtime_error("the profile does not lie in the z = 0 plane");
    }
    any_edge = true;
  }
  if (!any_edge || std::fabs(std::fabs(n.Z()) - 1.0) > 1e-9) {
    throw std::runtime_error("the profile does not lie in the z = 0 plane");
  }
  return face;
}

// The exact extent of a planar face along the world X axis, from its boundary edges (a
// linear function over a planar region is extreme on the boundary). Tight boxes of the
// edges — exact for lines and circular arcs — not the face's UV rectangle, which can be
// far larger than the face when its plane's UV axes are rotated.
static void face_boundary_x_range(const TopoDS_Face& face, double& xmin, double& xmax) {
  Bnd_Box b;
  for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next()) {
    if (!BRep_Tool::Degenerated(TopoDS::Edge(ex.Current()))) {
      BRepBndLib::AddOptimal(ex.Current(), b, Standard_False, Standard_False);
    }
  }
  if (b.IsVoid()) {
    throw std::runtime_error("the profile has no boundary");
  }
  double y0, z0, y1, z1;
  b.Get(xmin, y0, z0, xmax, y1, z1);
}

std::size_t OcctCtx::sphere(double diameter) {
  try {
    if (!std::isfinite(diameter) || diameter <= 0.0) {
      throw std::runtime_error("the diameter must be positive and finite");
    }
    TopoDS_Shape s = BRepPrimAPI_MakeSphere(gp_Pnt(0.0, 0.0, 0.0), diameter / 2.0).Shape();
    return push(require_valid_positive_solid(s), FaceHist::made());
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT sphere: ") + e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("sphere: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT sphere: unknown C++ exception");
  }
}

// How far (mm) a profile may reach across its revolve axis and still count as ON it.
static const double REVOLVE_AXIS_TOL = 1e-6;

std::size_t OcctCtx::revolve_profile(std::size_t h, double ax, double ay, double dx,
                                     double dy, double angle) {
  try {
    if (!std::isfinite(ax) || !std::isfinite(ay) || !std::isfinite(dx) ||
        !std::isfinite(dy)) {
      throw std::runtime_error("the axis point and direction must be finite");
    }
    const double dl = std::hypot(dx, dy);
    if (!(dl > 1e-12)) {
      throw std::runtime_error("the axis direction must be non-zero");
    }
    if (!std::isfinite(angle) || angle <= 0.0 || angle > 2.0 * M_PI + 1e-9) {
      throw std::runtime_error("the angle must be in (0, 2*pi] and finite");
    }
    const TopoDS_Face face = planar_z0_face(at(h));
    // Re-seat the profile so its revolve axis is the global +Z axis: the axis point goes
    // to the origin, the axis direction d to +Z, d's right-hand perpendicular (dy, -dx)
    // to +X (the radial direction), the section normal +Z to -Y. A profile drawn as
    // (x = radius, y = height) about the axis (0,0)+(0,1) thus lands in the X-Z
    // half-plane exactly as the rectangular `revolve` section does.
    const double ux = dx / dl;
    const double uy = dy / dl;
    const gp_Ax3 from(gp_Pnt(ax, ay, 0.0), gp_Dir(0.0, 0.0, 1.0), gp_Dir(uy, -ux, 0.0));
    const gp_Ax3 to(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, -1.0, 0.0), gp_Dir(1.0, 0.0, 0.0));
    gp_Trsf t;
    t.SetDisplacement(from, to);
    BRepBuilderAPI_Transform xf(face, t, /*Copy=*/Standard_True);
    if (!xf.IsDone()) {
      throw std::runtime_error("could not place the profile on the axis");
    }
    const TopoDS_Face placed = TopoDS::Face(xf.Shape());
    // A revolved profile must lie on ONE side of its axis (it may touch it): a profile
    // spanning both sides would sweep through itself (a self-intersecting solid).
    double rmin = 0.0, rmax = 0.0;
    face_boundary_x_range(placed, rmin, rmax);
    if (rmin < -REVOLVE_AXIS_TOL && rmax > REVOLVE_AXIS_TOL) {
      char buf[192];
      std::snprintf(buf, sizeof(buf),
                    "the profile crosses the revolve axis (it reaches %.6g mm on one side "
                    "and %.6g mm on the other); a revolved profile must lie on one side "
                    "of its axis",
                    -rmin, rmax);
      throw std::runtime_error(buf);
    }
    const gp_Ax1 zaxis(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0));
    // A profile drawn on the far side of its axis (the -X half-plane after re-seating) is
    // turned half a revolution about the axis, so every revolution — partial ones in
    // particular — starts in the +X half-plane and turns counter-clockwise from there.
    TopoDS_Face section = placed;
    if (rmax <= REVOLVE_AXIS_TOL) {
      gp_Trsf half;
      half.SetRotation(zaxis, M_PI);
      section = TopoDS::Face(BRepBuilderAPI_Transform(placed, half, Standard_True).Shape());
    }
    const bool full = angle >= 2.0 * M_PI - 1e-12;
    BRepPrimAPI_MakeRevol revol(section, zaxis, full ? 2.0 * M_PI : angle);
    revol.Build();
    if (!revol.IsDone()) {
      throw std::runtime_error("the revolution failed");
    }
    return push(require_valid_positive_solid(revol.Shape()), FaceHist::made());
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT revolve_profile: ") + e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("revolve_profile: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT revolve_profile: unknown C++ exception");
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
      // The sections are copies, so each corner goes to its own image. OCCT's check would start each section at the
      // corner nearest to the start of the one before: from a third of a tooth per section on that is another
      // corner, and the teeth come out up to 1.5 % too large.
      loft.CheckCompatibility(Standard_False);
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
    return push(solid, FaceHist::made());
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

// ---- checked booleans ------------------------------------------------------------------------
// Every boolean of solids goes through `boolean_of`. It does two things OCCT does not:
//
//  * `imprint_crossings` draws a section line into a twisted wall that OCCT's surface
//    intersection loses (see there), before the boolean;
//  * `require_faces` compares the result with its operands, after the boolean, and throws
//    `WrongBoolean` (E0417) when they contradict each other. `IsDone()` says only that the
//    algorithm ran: a lost section line leaves faces unsplit, and the builder then drops the
//    solids it cannot close, without an error and mostly without a warning.

// What a boolean of `objects` and `tools` keeps.
enum class BooleanKind { Cut, Fuse, Common };

// The kernel returned a solid that contradicts its operands. `what()` starts with the E-code,
// and the bridge finds it behind whatever the callers put in front.
struct WrongBoolean : std::runtime_error {
  using std::runtime_error::runtime_error;
};

// How far (mm) a point must lie from a solid's surface before its side counts: the largest
// deviation datum accepts in a shape. Closer points have no side (walls that coincide).
static const double BOOLEAN_SIDE_TOL = 1e-3;

// How far (mm) from a face that lies on another one a point is taken to tell what lies there.
static const double BESIDE = 5e-3;

// The relative error allowed on a volume bound.
static const double BOOLEAN_VOLUME_REL = 1e-6;

// TESTS: `false` runs this thread's booleans without the lines drawn before (`imprint_crossings`) or
// after a wrong one (`LineSearch`), so that the kernel fails as it does on its own and `require_faces`
// has something to find.
static thread_local bool t_draw_lines = true;

void set_imprint_crossings(bool on) { t_draw_lines = on; }

void set_crossing_looks(std::size_t most) { set_most_looks(most); }

// The corners of `face` when its surface is ONE bilinear patch (what a loft between two
// polygons makes of a wall): S(0,0), S(1,0), S(1,1), S(0,1).
static bool bilinear_corners(const TopoDS_Face& face, std::array<gp_Pnt, 4>& p) {
  TopLoc_Location loc;
  const Handle(Geom_BSplineSurface) s =
      Handle(Geom_BSplineSurface)::DownCast(BRep_Tool::Surface(face, loc));
  if (s.IsNull() || s->UDegree() != 1 || s->VDegree() != 1 || s->NbUPoles() != 2 ||
      s->NbVPoles() != 2 || s->IsURational() || s->IsVRational()) {
    return false;
  }
  p = {s->Pole(1, 1), s->Pole(2, 1), s->Pole(2, 2), s->Pole(1, 2)};
  if (!loc.IsIdentity()) {
    for (gp_Pnt& q : p) {
      q.Transform(loc.Transformation());
    }
  }
  return true;
}

// The plane through four corners, when they lie in one (within the kernel's confusion).
static bool corner_plane(const std::array<gp_Pnt, 4>& p, gp_Pln& plane) {
  const gp_Vec n = gp_Vec(p[0], p[2]).Crossed(gp_Vec(p[1], p[3]));
  if (!(n.Magnitude() > 1e-12)) {
    return false;
  }
  const gp_XYZ mid = (p[0].XYZ() + p[1].XYZ() + p[2].XYZ() + p[3].XYZ()) / 4.0;
  plane = gp_Pln(gp_Pnt(mid), gp_Dir(n));
  for (const gp_Pnt& q : p) {
    if (plane.Distance(q) > Precision::Confusion()) {
      return false;
    }
  }
  return true;
}

// The section lines between a TWISTED wall of one operand and a FLAT wall of another that
// share a ruling, as edges of the twisted wall. `out[k]` gets the edges of operand k.
//
// A loft between two polygons has bilinear walls. Where two lofts overlap end to end, the end
// edge of a wall S of one lies in the flat wall F of the other. S turns about that edge as it
// leaves it, so S and F meet in the edge AND in a second line that branches off from it, where
// S passes from one side of F to the other. OCCT's surface intersection (IntTools_FaceFace)
// returns the edge and loses the branch, whichever operand comes first and with any fuzzy
// value. Without the branch neither wall is split.
//
// The branch is known exactly. The distance from S(u,v) to the plane of F is bilinear in u, v;
// it is zero along the shared ruling v = 0, hence v (c + d u), hence zero again along the
// straight ruling u = -c/d. With that line drawn into S, each half of S stays on one side of F,
// and the kernel has only edges that lie in a face to find, which it does reliably.
static bool crossing_edges(const std::vector<TopoDS_Shape>& shapes,
                           std::vector<TopTools_ListOfShape>& out) {
  struct Twisted {
    std::size_t operand;
    std::array<gp_Pnt, 4> p;
    double tol;
  };
  std::vector<Twisted> twisted;
  for (std::size_t k = 0; k < shapes.size(); ++k) {
    TopTools_IndexedMapOfShape faces;
    TopExp::MapShapes(shapes[k], TopAbs_FACE, faces);
    for (int i = 1; i <= faces.Extent(); ++i) {
      const TopoDS_Face& face = TopoDS::Face(faces(i));
      Twisted t{k, {}, BRep_Tool::Tolerance(face)};
      gp_Pln plane;
      if (bilinear_corners(face, t.p) && !corner_plane(t.p, plane)) {
        twisted.push_back(t);
      }
    }
  }
  out.assign(shapes.size(), TopTools_ListOfShape());
  if (twisted.empty()) {
    return false;
  }
  bool any = false;
  for (std::size_t k = 0; k < shapes.size(); ++k) {
    TopTools_IndexedMapOfShape faces;
    TopExp::MapShapes(shapes[k], TopAbs_FACE, faces);
    for (int i = 1; i <= faces.Extent(); ++i) {
      const TopoDS_Face& face = TopoDS::Face(faces(i));
      gp_Pln plane;
      std::array<gp_Pnt, 4> corners;
      if (bilinear_corners(face, corners)) {
        if (!corner_plane(corners, plane)) {
          continue;
        }
      } else {
        const BRepAdaptor_Surface surface(face, Standard_False);
        if (surface.GetType() != GeomAbs_Plane) {
          continue;
        }
        plane = surface.Plane();
      }
      Bnd_Box box;  // of the flat wall, made when the first branch asks
      for (const Twisted& t : twisted) {
        if (t.operand == k) {
          continue;
        }
        const double on = t.tol + BRep_Tool::Tolerance(face) + Precision::Confusion();
        double d[4];
        for (int c = 0; c < 4; ++c) {
          d[c] = gp_Vec(plane.Location(), t.p[c]).Dot(gp_Vec(plane.Axis().Direction()));
        }
        for (int c = 0; c < 4; ++c) {
          // The ruling a-b lies in the plane; c2 is opposite b, c3 opposite a.
          const int a = c, b = (c + 1) % 4, c2 = (c + 2) % 4, c3 = (c + 3) % 4;
          if (std::fabs(d[a]) > on || std::fabs(d[b]) > on || std::fabs(d[c2]) <= on ||
              std::fabs(d[c3]) <= on || (d[c2] > 0.0) == (d[c3] > 0.0)) {
            continue;
          }
          const double u = d[c3] / (d[c3] - d[c2]);
          const gp_Pnt from(t.p[a].XYZ() * (1.0 - u) + t.p[b].XYZ() * u);
          const gp_Pnt to(t.p[c3].XYZ() * (1.0 - u) + t.p[c2].XYZ() * u);
          if (from.Distance(to) <= on) {
            continue;
          }
          if (box.IsVoid()) {
            add_box(face, box);
          }
          Bnd_Box line;
          line.Add(from);
          line.Add(to);
          if (box.IsOut(line)) {
            continue;  // the branch runs past the flat wall
          }
          const TopoDS_Edge edge = BRepBuilderAPI_MakeEdge(from, to).Edge();
          // The shared ruling may miss the plane by the tolerances: so does the branch.
          BRep_Builder().UpdateEdge(edge, on);
          out[t.operand].Append(edge);
          any = true;
        }
      }
    }
  }
  return any;
}

// `shape` with its flat bilinear walls on planes: a copy, or `shape` itself when it has none.
// The wall keeps its edges and only its surface changes. A plane and a twisted wall meet
// through the kernel's exact plane intersection; two bilinear patches go through its general
// one, which traces pieces of the shared edge more than once and then misplaces faces.
static TopoDS_Shape flat_walls_on_planes(const TopoDS_Shape& shape) {
  bool any = false;
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More() && !any; ex.Next()) {
    std::array<gp_Pnt, 4> corners;
    gp_Pln plane;
    any = bilinear_corners(TopoDS::Face(ex.Current()), corners) && corner_plane(corners, plane);
  }
  if (!any) {
    return shape;
  }
  const TopoDS_Shape copy = BRepBuilderAPI_Copy(shape).Shape();
  BRep_Builder builder;
  TopTools_IndexedMapOfShape faces;
  TopExp::MapShapes(copy, TopAbs_FACE, faces);
  for (int i = 1; i <= faces.Extent(); ++i) {
    const TopoDS_Face& face = TopoDS::Face(faces(i));
    std::array<gp_Pnt, 4> corners;
    gp_Pln plane;
    if (!bilinear_corners(face, corners) || !corner_plane(corners, plane)) {
      continue;
    }
    bool degenerated = false;
    for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next()) {
      degenerated = degenerated || BRep_Tool::Degenerated(TopoDS::Edge(ex.Current()));
    }
    if (degenerated) {
      continue;  // an edge that only its curve on the patch describes
    }
    for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next()) {
      const TopoDS_Edge& edge = TopoDS::Edge(ex.Current());
      builder.UpdateEdge(edge, Handle(Geom2d_Curve)(), face, BRep_Tool::Tolerance(edge));
    }
    TopLoc_Location loc;
    BRep_Tool::Surface(face, loc);
    if (!loc.IsIdentity()) {
      plane.Transform(loc.Transformation().Inverted());
    }
    builder.UpdateFace(face, new Geom_Plane(plane), loc, BRep_Tool::Tolerance(face));
  }
  return copy;
}

// `shapes` with the lines of `crossing_edges` drawn into their walls, and their flat walls on
// planes; the shapes themselves when no wall crosses another like that (nearly always: only
// lofts have twisted walls).
static std::vector<TopoDS_Shape> imprint_crossings(const std::vector<TopoDS_Shape>& shapes) {
  std::vector<TopTools_ListOfShape> edges;
  if (!t_draw_lines || !crossing_edges(shapes, edges)) {
    return shapes;
  }
  std::vector<TopoDS_Shape> out;
  out.reserve(shapes.size());
  for (std::size_t k = 0; k < shapes.size(); ++k) {
    out.push_back(flat_walls_on_planes(shapes[k]));
    if (edges[k].IsEmpty()) {
      continue;
    }
    BRepAlgoAPI_Splitter split;
    TopTools_ListOfShape arguments;
    arguments.Append(out[k]);
    split.SetArguments(arguments);
    split.SetTools(edges[k]);
    split.SetNonDestructive(Standard_True);
    split.Build();
    if (!split.IsDone() || split.Shape().IsNull()) {
      continue;  // the boolean gets the operand without the lines, and is checked
    }
    TopTools_IndexedMapOfShape before, after;
    TopExp::MapShapes(out[k], TopAbs_SOLID, before);
    TopExp::MapShapes(split.Shape(), TopAbs_SOLID, after);
    if (before.Extent() == after.Extent()) {
      out[k] = split.Shape();
    }
  }
  return out;
}

// The rays that are cast at `solid`, where that stands at the origin. Reading its faces takes a while, and
// a body is asked about in many places, so the last few of this thread are kept, the latest first.
static std::shared_ptr<RayCaster> caster_at_origin(const TopoDS_Shape& solid) {
  static thread_local std::vector<std::shared_ptr<RayCaster>> kept;
  const TopoDS_Shape own = solid.Located(TopLoc_Location());
  const auto known = std::find_if(kept.begin(), kept.end(),
                                  [&](const auto& caster) { return caster->casts_at(own); });
  if (known != kept.end()) {
    std::rotate(kept.begin(), known, known + 1);
  } else {
    kept.insert(kept.begin(), std::make_shared<RayCaster>(own));
    if (kept.size() > 4) {
      kept.pop_back();
    }
  }
  return kept.front();
}

// On which side of one solid points lie. The kernel's classifier searches a free-form face on a coarse mesh
// and can miss an opening; rays do not (`rays.h`), so for a solid with such a face they have to agree.
class SolidSide {
 public:
  // (Where a face cannot be read for the rays, the classifier has to do; with `strict` that throws.)
  explicit SolidSide(const TopoDS_Shape& s, bool strict = false)
      : classifier_(s), to_origin_(s.Location().Transformation().Inverted()) {
    TopExp_Explorer solid(s, TopAbs_SOLID);
    if (!solid.More() || !has_free_form_face(s)) {
      return;
    }
    solid.Next();
    if (solid.More()) {
      return;
    }
    try {
      caster_ = caster_at_origin(s);
    } catch (const std::runtime_error&) {
      if (strict) {
        throw;
      }
    }
  }

  // The side of `p`, `ON` within `tol` of the surface. Throws where what the rays see does not agree.
  TopAbs_State of(const gp_Pnt& p, double tol) {
    classifier_.Perform(p, tol);
    const TopAbs_State state = classifier_.State();
    return caster_ != nullptr && (state == TopAbs_IN || state == TopAbs_OUT)
               ? caster_->side(p.Transformed(to_origin_), tol, state)
               : state;
  }

  // Whether it has a free-form face, and then where `ray` crosses its surface (`RayCaster`).
  bool free_form() const { return caster_ != nullptr; }
  std::vector<double> crossings(const gp_Lin& ray) const {
    return caster_->crossings(ray.Transformed(to_origin_));
  }

 private:
  BRepClass3d_SolidClassifier classifier_;
  gp_Trsf to_origin_;
  std::shared_ptr<RayCaster> caster_;
};

// How often a boolean on this thread asked the kernel's classifier for the side of a point
// (`BooleanOperand::certain`; tests).
static thread_local std::uint64_t t_boolean_witnesses = 0;

std::uint64_t boolean_witnesses() { return t_boolean_witnesses; }

// One operand of a checked boolean: its solids, and on which side of them a point lies.
//
// The check asks this for a point of every face, so `side` has to cost little beside the
// boolean itself. It counts how often a ray from the point crosses the solid's surface, and of
// six rays it takes the one that meets the fewest faces, weighted by what a crossing costs: a
// plane is nearly free, a thread flank takes milliseconds. A ray that meets an edge or runs
// along a face says nothing, and the next one is taken. One ray can still be wrong, so a
// contradiction counts only when `certain` confirms it by other means.
struct BooleanOperand {
  struct Wall {
    TopoDS_Face face;
    Bnd_Box box;
    double cost;
    bool free_form;  // then a `RayCaster` crosses it: OCCT looks for its crossings on a coarse mesh
    std::unique_ptr<IntCurvesFace_Intersector> crossing;  // made when a ray meets the box
    std::unique_ptr<RayCaster> caster;
  };
  struct Solid {
    TopoDS_Shape shape;
    Bnd_Box box;
    std::vector<Wall> walls;  // filled when a point asks
    std::unique_ptr<SolidSide> asked;  // made when one is needed
  };
  std::vector<Solid> solids;

  explicit BooleanOperand(const TopoDS_Shape& s) {
    for (TopExp_Explorer ex(s, TopAbs_SOLID); ex.More(); ex.Next()) {
      Solid solid;
      solid.shape = ex.Current();
      add_box(solid.shape, solid.box);
      solids.push_back(std::move(solid));
    }
  }

  bool meets(const Bnd_Box& box) const {
    for (const Solid& s : solids) {
      if (!s.box.IsOut(box)) {
        return true;
      }
    }
    return false;
  }

  // Whether two of the solids share volume (a `union` of overlapping parts). The kernel does
  // not split the solids of ONE operand against each other, so it has no answer for these.
  bool overlaps_itself() const {
    if (solids.size() > 64) {
      return false;  // only words an error message: not worth thousands of pairs
    }
    for (std::size_t i = 0; i < solids.size(); ++i) {
      for (std::size_t j = i + 1; j < solids.size(); ++j) {
        if (solids[i].box.IsOut(solids[j].box)) {
          continue;
        }
        SolidCommon common;
        TopTools_ListOfShape objects, tools;
        objects.Append(solids[i].shape);
        tools.Append(solids[j].shape);
        common.SetArguments(objects);
        common.SetTools(tools);
        common.SetNonDestructive(Standard_True);
        common.Build();
        if (common.IsDone() && !common.Shape().IsNull() && volume_of(common.Shape()).value > 1e-6) {
          return true;
        }
      }
    }
    return false;
  }

  // Where the classifier of the kernel puts `p`; `ON`, which says nothing, where that is in doubt.
  static TopAbs_State classified(Solid& s, const gp_Pnt& p) {
    if (!s.asked) {
      s.asked = std::make_unique<SolidSide>(s.shape);
    }
    try {
      return s.asked->of(p, BOOLEAN_SIDE_TOL);
    } catch (const std::runtime_error&) {
      return TopAbs_ON;
    }
  }

  static TopAbs_State side(Solid& s, const gp_Pnt& p) {
    if (s.box.IsOut(p)) {
      return TopAbs_OUT;
    }
    if (s.walls.empty()) {
      for (TopExp_Explorer ex(s.shape, TopAbs_FACE); ex.More(); ex.Next()) {
        Wall w{TopoDS::Face(ex.Current()), Bnd_Box(), 1.0, false, nullptr, nullptr};
        add_box(w.face, w.box);
        w.free_form = has_free_form_face(w.face);
        w.cost = w.free_form                                                                ? 400.0
                 : BRepAdaptor_Surface(w.face, Standard_False).GetType() == GeomAbs_Plane ? 1.0
                                                                                           : 4.0;
        s.walls.push_back(std::move(w));
      }
    }
    // The axes, each turned a little off so that no ray runs along a wall of a square part.
    static const double DIRECTIONS[6][3] = {{1, 0.0137, 0.0071},  {-1, 0.0113, -0.0059},
                                            {0.0089, 1, 0.0151},  {-0.0067, -1, 0.0127},
                                            {0.0109, 0.0061, 1},  {0.0149, -0.0083, -1}};
    struct Ray {
      double cost = 0.0;
      gp_Lin line;
      std::vector<Wall*> walls;
    };
    std::array<Ray, 6> rays;
    for (int k = 0; k < 6; ++k) {
      rays[k].line = gp_Lin(p, gp_Dir(DIRECTIONS[k][0], DIRECTIONS[k][1], DIRECTIONS[k][2]));
      for (Wall& w : s.walls) {
        if (!w.box.IsOut(rays[k].line) && ahead(w.box, rays[k].line)) {
          rays[k].walls.push_back(&w);
          rays[k].cost += w.cost;
        }
      }
      if (rays[k].walls.empty()) {
        return TopAbs_OUT;  // nothing between the point and the open
      }
    }
    std::stable_sort(rays.begin(), rays.end(),
                     [](const Ray& a, const Ray& b) { return a.cost < b.cost; });
    for (Ray& ray : rays) {
      int crossings = 0;
      bool clean = true;
      std::vector<double> free_form;  // where it crosses those walls, which say nothing of edges
      for (Wall* w : ray.walls) {
        if (w->free_form) {
          try {
            if (!w->caster) {
              w->caster = std::make_unique<RayCaster>(w->face);
            }
            for (const double t : w->caster->crossings(ray.line)) {
              if (t <= BOOLEAN_SIDE_TOL) {
                return TopAbs_ON;
              }
              free_form.push_back(t);
            }
          } catch (const std::runtime_error&) {
            clean = false;  // it runs along the wall
            break;
          }
          continue;
        }
        if (!w->crossing) {
          w->crossing = std::make_unique<IntCurvesFace_Intersector>(w->face, Precision::Confusion());
        }
        try {
          w->crossing->Perform(ray.line, 0.0, RealLast());
          clean = w->crossing->IsDone() && !w->crossing->IsParallel();
        } catch (const Standard_Failure&) {
          clean = false;  // (its own search for a point on a curve can find none)
        }
        for (int i = 1; clean && i <= w->crossing->NbPnt(); ++i) {
          if (w->crossing->WParameter(i) <= BOOLEAN_SIDE_TOL) {
            return TopAbs_ON;
          }
          clean = w->crossing->State(i) == TopAbs_IN &&
                  w->crossing->Transition(i) != IntCurveSurface_Tangent;
          ++crossings;
        }
        if (!clean) {
          break;
        }
      }
      // An edge between two of them is crossed twice.
      std::sort(free_form.begin(), free_form.end());
      for (std::size_t k = 1; clean && k < free_form.size(); ++k) {
        clean = free_form[k] - free_form[k - 1] > 1e-5;
      }
      crossings += static_cast<int>(free_form.size());
      if (clean) {
        return crossings % 2 == 1 ? TopAbs_IN : TopAbs_OUT;
      }
    }
    return classified(s, p);
  }

  // Whether `box` reaches in front of the start of `line`.
  static bool ahead(const Bnd_Box& box, const gp_Lin& line) {
    if (box.IsOpen()) {
      return true;
    }
    double q[6];
    box.Get(q[0], q[1], q[2], q[3], q[4], q[5]);
    const gp_XYZ& o = line.Location().XYZ();
    const gp_XYZ& d = line.Direction().XYZ();
    double far = 0.0;  // the box's furthest reach along the line
    for (int k = 1; k <= 3; ++k) {
      far += std::max(d.Coord(k) * (q[k - 1] - o.Coord(k)), d.Coord(k) * (q[k + 2] - o.Coord(k)));
    }
    return far >= 0.0;
  }

  // Where `p` lies: IN one of the solids, ON a surface, or OUT of all of them.
  TopAbs_State side(const gp_Pnt& p) {
    bool on = false;
    for (Solid& s : solids) {
      const TopAbs_State state = side(s, p);
      if (state == TopAbs_IN) {
        return TopAbs_IN;
      }
      on = on || state != TopAbs_OUT;
    }
    return on ? TopAbs_ON : TopAbs_OUT;
  }

  // Whether the surface of a solid is too close to `p` for `certain` to hold, whatever the state.
  bool touches(const gp_Pnt& p) const {
    try {
      const TopoDS_Vertex v = BRepBuilderAPI_MakeVertex(p).Vertex();
      for (const Solid& s : solids) {
        for (TopExp_Explorer ex(s.shape, TopAbs_SHELL); ex.More(); ex.Next()) {
          const BRepExtrema_DistShapeShape distance(v, ex.Current());
          if (distance.IsDone() && distance.Value() <= BOOLEAN_SIDE_TOL) {
            return true;
          }
        }
      }
    } catch (const Standard_Failure&) {
      // `certain` meets it again, if it comes to that
    }
    return false;
  }

  // Whether `side(p) == state` holds beyond doubt. The surface of every solid has to be further
  // from `p` than BOOLEAN_SIDE_TOL, and two witnesses have to agree about each:
  //
  //  * The kernel's classifier, asked for eight points around `p` that are nearer to it than the
  //    surface and so on the same side. It misjudges a point whose ray meets an edge, and all
  //    points behind that edge with it, so six of the eight decide.
  //  * The outward normal at the nearest point of the surface, when that lies within a face. Rays
  //    skip a face by its box, and the kernel's box of a revolved or extruded spline can end
  //    short of the surface: then every ray misses the bulge, and only the normal knows.
  bool certain(const gp_Pnt& p, TopAbs_State state) {
    const TopoDS_Vertex v = BRepBuilderAPI_MakeVertex(p).Vertex();
    bool inside = false;
    for (Solid& s : solids) {
      double room = std::numeric_limits<double>::infinity();
      double outward = 0.0;  // > 0: `p` lies in front of the nearest face, < 0: behind it
      for (TopExp_Explorer ex(s.shape, TopAbs_SHELL); ex.More(); ex.Next()) {
        BRepExtrema_DistShapeShape distance(v, ex.Current());
        if (!distance.IsDone() || distance.NbSolution() < 1) {
          return false;
        }
        if (distance.Value() >= room) {
          continue;
        }
        room = distance.Value();
        outward = 0.0;
        if (distance.SupportTypeShape2(1) == BRepExtrema_IsInFace) {
          double a = 0.0, b = 0.0;
          distance.ParOnFaceS2(1, a, b);
          gp_Pnt foot;
          gp_Vec normal;
          BRepGProp_Face(TopoDS::Face(distance.SupportOnShape2(1))).Normal(a, b, foot, normal);
          outward = gp_Vec(foot, p).Dot(normal);
        }
      }
      if (!(room > BOOLEAN_SIDE_TOL)) {
        return false;
      }
      int in = 0, out = 0;
      ++t_boolean_witnesses;
      // (Half as far as the surface: closer to it than BOOLEAN_SIDE_TOL a point counts as on it.)
      for (int k = 0; k < 8; ++k) {
        const gp_Vec d((k & 1) ? 0.53 : -0.47, (k & 2) ? 0.31 : -0.37, (k & 4) ? 0.71 : -0.67);
        const TopAbs_State at = classified(s, p.Translated(d.Normalized() * (0.5 * room)));
        in += at == TopAbs_IN ? 1 : 0;
        out += at == TopAbs_OUT ? 1 : 0;
      }
      if ((in < 6 && out < 6) || (outward > 0.0 && in >= 6) || (outward < 0.0 && out >= 6)) {
        return false;
      }
      inside = inside || in >= 6;
    }
    return inside == (state == TopAbs_IN);
  }
};

// Throw `WrongBoolean` when the faces of `result` contradict the operands `shapes` (the first
// against the rest) of the boolean `op` that made it.
//
// The kernel splits every operand face where it meets the other operands, and puts each piece
// into the result or leaves it out. Which of the two is right follows from where the piece
// lies: outside the others (fuse keeps it, common drops it) or inside one or all of them (the
// reverse), and for cut accordingly. One interior point of each piece tells. A piece whose box
// meets no other operand is outside without a measurement, so a lost operand is found whatever
// its size. A point within BOOLEAN_SIDE_TOL of another operand's surface says nothing: the two points
// beside it, one on either side of the piece, are added to `beside` (`require_points`). A
// contradiction counts only when it is `certain`. Nor does a piece say anything that lies in or
// on another solid of its own operand.
//
// This covers the bounding box: a result that does not reach as far as its operands misses the
// pieces out there, and it holds no face that is not such a piece.
static void require_faces(BooleanKind kind, const char* name, BRepAlgoAPI_BuilderAlgo& op,
                          const std::vector<TopoDS_Shape>& shapes,
                          std::vector<BooleanOperand>& operands, std::vector<gp_Pnt>& beside) {
  const TopoDS_Shape& result = op.Shape();
  TopTools_MapOfShape in_result;
  for (TopExp_Explorer ex(result, TopAbs_FACE); ex.More(); ex.Next()) {
    in_result.Add(ex.Current());
  }
  const TopTools_DataMapOfShapeListOfShape& images = op.Builder()->Images();
  const TopTools_DataMapOfShapeShape& same = op.Builder()->ShapesSD();
  const Handle(IntTools_Context) context = new IntTools_Context();
  const bool common = kind == BooleanKind::Common;

  // A piece of solid `own` of operand `k`.
  const auto check = [&](const TopoDS_Face& piece, std::size_t k, std::size_t own) {
    const TopoDS_Shape* twin = same.Seek(piece);
    const bool kept = in_result.Contains(piece) || (twin != nullptr && in_result.Contains(*twin));
    const auto wanted = [&](bool inside_any, bool inside_all) {
      return common                              ? inside_all
             : kind == BooleanKind::Cut && k > 0 ? inside_any
                                                 : !inside_any;
    };
    Bnd_Box box;
    add_box(piece, box);
    std::vector<std::size_t> near;
    for (std::size_t j = 0; j < operands.size(); ++j) {
      if (j != k && operands[j].meets(box)) {
        near.push_back(j);
      }
    }
    if (near.empty() && kept == wanted(false, false)) {
      return;
    }
    gp_Pnt p;
    gp_Pnt2d uv;
    if (BOPTools_AlgoTools3D::PointInFace(piece, p, uv, context) != 0) {
      return;  // too thin to hold a point
    }
    const auto look_beside = [&] {
      gp_Pnt foot;
      gp_Vec normal;
      BRepGProp_Face(piece).Normal(uv.X(), uv.Y(), foot, normal);
      if (normal.Magnitude() > 0.0) {
        for (const double way : {-1.0, 1.0}) {
          beside.push_back(p.Translated(normal.Normalized() * (way * BESIDE)));
        }
      }
    };
    bool inside_any = false, inside_all = near.size() + 1 == operands.size();
    std::vector<TopAbs_State> sides;
    for (const std::size_t j : near) {
      sides.push_back(operands[j].side(p));
      if (sides.back() == TopAbs_ON) {
        return look_beside();
      }
      inside_any = inside_any || sides.back() == TopAbs_IN;
      inside_all = inside_all && sides.back() == TopAbs_IN;
    }
    if (kept == wanted(inside_any, inside_all)) {
      return;
    }
    // One operand in doubt is enough. The usual doubt is a face that lies on another one, and it is
    // found in no time; the witnesses for a body with threads take a second.
    for (std::size_t j = 0; j < operands.size(); ++j) {
      if (j != k && operands[j].touches(p)) {
        return look_beside();
      }
    }
    for (std::size_t j = 0; j < operands.size(); ++j) {
      const auto at = std::find(near.begin(), near.end(), j);
      const TopAbs_State state = at == near.end() ? TopAbs_OUT : sides[at - near.begin()];
      if (j != k && !operands[j].certain(p, state)) {
        return;
      }
    }
    std::vector<BooleanOperand::Solid>& siblings = operands[k].solids;
    for (std::size_t s = 0; s < siblings.size(); ++s) {
      if (s != own && !siblings[s].box.IsOut(p) &&
          BooleanOperand::classified(siblings[s], p) != TopAbs_OUT) {
        return;
      }
    }
    std::string hint;
    for (std::size_t j = 0; j < operands.size() && hint.empty(); ++j) {
      if (operands[j].overlaps_itself()) {
        hint = ". Operand " + std::to_string(j + 1) +
               " is a group of solids that overlap each other, which the kernel cannot use: weld "
               "them with `fuse` first";
      }
    }
    char buf[320];
    std::snprintf(buf, sizeof(buf),
                  "E0417: %s: the geometry kernel returned a wrong solid: a face of operand %zu "
                  "near (%.3f, %.3f, %.3f) mm lies %s, so it %s",
                  name, k + 1, p.X(), p.Y(), p.Z(),
                  (common ? inside_all : inside_any) ? "inside the other operands"
                                                     : "outside the other operands",
                  kept ? "must not bound the result, and it does"
                       : "must bound the result, and it is missing");
    throw WrongBoolean(buf + hint);
  };
  for (std::size_t k = 0; k < shapes.size(); ++k) {
    TopTools_MapOfShape done;  // a face two touching solids share is looked at once
    for (std::size_t own = 0; own < operands[k].solids.size(); ++own) {
      for (TopExp_Explorer ex(operands[k].solids[own].shape, TopAbs_FACE); ex.More(); ex.Next()) {
        if (!done.Add(ex.Current())) {
          continue;
        }
        if (const TopTools_ListOfShape* split = images.Seek(ex.Current())) {
          for (TopTools_ListIteratorOfListOfShape it(*split); it.More(); it.Next()) {
            check(TopoDS::Face(it.Value()), k, own);
          }
        } else {
          check(TopoDS::Face(ex.Current()), k, own);
        }
      }
    }
  }
}

// What the two operands of a boolean share, measured without one when somebody asks (`Overlap`), and once.
class SharedByTwo {
 public:
  // `given`: that is measured already.
  explicit SharedByTwo(const LineSearch& lines, const Overlap* given = nullptr)
      : lines_(lines), a_(lines.operands().front()), b_(lines.operands().back()), given_(given) {}

  const Overlap& measured() {
    return given_ != nullptr ? *given_ : own_ ? *own_ : own_.emplace(a_, b_, skins_, lines_.facing());
  }

  // Whether a point was found that lies in both for certain.
  bool in_both() const { return in_both_; }
  void found_in_both() { in_both_ = true; }

 private:
  const LineSearch& lines_;
  TopoDS_Shape a_, b_;
  const Overlap* given_;
  Skins skins_;
  std::optional<Overlap> own_;
  bool in_both_ = false;
};

// What a point says of a boolean. (Nothing: it lies close to a surface.)
enum class PointSays { Right, Wrong, Nothing };

// Whether `result`, a boolean of the `operands`, is wrong at the point `p`: it lies in it though it must not,
// or the other way round, or in two solids of it at once.
static PointSays says(BooleanKind kind, std::vector<BooleanOperand>& operands, BooleanOperand& result,
                      const gp_Pnt& p) {
  std::vector<TopAbs_State> sides;
  for (BooleanOperand& operand : operands) {
    sides.push_back(operand.side(p));
    if (sides.back() != TopAbs_IN && sides.back() != TopAbs_OUT) {
      return PointSays::Nothing;
    }
  }
  const auto in = [](TopAbs_State side) { return side == TopAbs_IN; };
  const bool wanted = kind == BooleanKind::Common ? std::all_of(sides.begin(), sides.end(), in)
                      : kind == BooleanKind::Cut
                          ? in(sides.front()) && std::none_of(sides.begin() + 1, sides.end(), in)
                          : std::any_of(sides.begin(), sides.end(), in);
  int times = 0;  // that it holds the point
  for (BooleanOperand::Solid& solid : result.solids) {
    const TopAbs_State side = BooleanOperand::side(solid, p);
    if (side != TopAbs_IN && side != TopAbs_OUT) {
      return PointSays::Nothing;
    }
    times += in(side) ? 1 : 0;
  }
  if (times == (wanted ? 1 : 0)) {
    return PointSays::Right;
  }
  for (std::size_t k = 0; k < operands.size(); ++k) {
    // (Of overlapping solids in one operand the kernel makes what it likes.)
    if (!operands[k].certain(p, sides[k]) || (times > 1 && operands[k].overlaps_itself())) {
      return PointSays::Nothing;
    }
  }
  return result.certain(p, times > 0 ? TopAbs_IN : TopAbs_OUT) ? PointSays::Wrong
                                                                 : PointSays::Nothing;
}

// Throw `WrongBoolean` when one of the `points` contradicts the result of the boolean `op`. They lie
// beside a face that runs along another, where the kernel can take the one for the other or keep both, and
// beside lines that end at the edge of a face, where it can lose a part of one. Returns whether all of the
// first `count` say that it is right.
static bool require_points(BooleanKind kind, const char* name, BRepAlgoAPI_BuilderAlgo& op,
                           std::vector<BooleanOperand>& operands, const std::vector<gp_Pnt>& points,
                           std::size_t count, SharedByTwo* shared) {
  if (points.empty()) {
    return true;
  }
  BooleanOperand result(op.Shape());
  bool right = true;
  for (std::size_t k = 0; k < points.size(); ++k) {
    const gp_Pnt& p = points[k];
    PointSays said = PointSays::Nothing;
    try {
      said = says(kind, operands, result, p);
    } catch (const Standard_Failure&) {
      // The kernel cannot tell the side.
    }
    right = right && (k >= count || said == PointSays::Right);
    if (said == PointSays::Wrong) {
      if (shared != nullptr && operands[0].side(p) == TopAbs_IN && operands[1].side(p) == TopAbs_IN) {
        shared->found_in_both();
      }
      char buf[320];
      std::snprintf(buf, sizeof(buf),
                    "E0417: %s: the geometry kernel returned a wrong solid: it does not hold what it "
                    "must near (%.3f, %.3f, %.3f) mm",
                    name, p.X(), p.Y(), p.Z());
      throw WrongBoolean(buf);
    }
  }
  return right;
}

// Throws unless `result`, a boolean of the two operands of `lines` that shows nothing wrong, has the volume
// it must have by what the two share when measured without a boolean: for one that is not
// `LineSearch::settled`, where something may be wrong that did not show. (Where the measurement says nothing,
// and all that is open are places by the edge of a face, nothing speaks against it.)
static void require_told(BooleanKind kind, const char* name, const LineSearch& lines,
                         SharedByTwo& shared, const TopoDS_Shape& result) {
  const Overlap& seen = shared.measured();
  if (!seen.told() && lines.complete() && !lines.drawn()) {
    return;
  }
  const Integral made = volume_integral(result);
  double both = made.value, error = made.error;
  if (kind != BooleanKind::Common) {
    const Integral a = volume_integral(lines.operands()[0]), b = volume_integral(lines.operands()[1]);
    both = kind == BooleanKind::Cut ? a.value - made.value : a.value + b.value - made.value;
    error += a.error + b.error;
  }
  if (!seen.told() || !std::isfinite(error)) {
    throw WrongBoolean(std::string("E0417: ") + name +
                       ": the geometry kernel's solid could not be checked: not every place where "
                       "the faces come close could be told, and its volume does not settle it");
  }
  if (std::fabs(both - seen.measured().value) > seen.measured().error + error + 1e-6) {
    char buf[320];
    std::snprintf(buf, sizeof(buf),
                  "E0417: %s: the geometry kernel returned a wrong solid: by its volume the operands "
                  "share %.6g mm^3, and measured without a boolean %.6g mm^3",
                  name, both, seen.measured().value);
    throw WrongBoolean(buf);
  }
}

// What lies open between the faces that meet at an edge, where they end beside each other. The kernel can lay
// an edge onto the wrong part of one of the surfaces, half a turn of a ring away, and raise the tolerance of
// the edge until it holds that: then it finds nothing wrong, and the faces bound nothing. (Where two surfaces
// nearly lie in one another nobody knows where they cross, and the edge can lie 1 mm beside where both
// end. That opens nothing.)
struct Open {
  double away = 0.0;    // how far (mm) the way from the one end to the other leads from the first face
  double volume = 0.0;  // how much material (mm³) may be missing or too much there
  gp_Pnt at;            // where the edge begins

  // `sides`: each face at the edge, and the edge as it stands in it.
  explicit Open(const std::vector<std::pair<TopoDS_Face, TopoDS_Edge>>& sides) {
    constexpr int N = 32;
    std::vector<BRepAdaptor_Curve> ends;
    for (const auto& [face, edge] : sides) {
      ends.emplace_back(edge, face);
    }
    const double from = ends.front().FirstParameter(), step = (ends.front().LastParameter() - from) / N;
    ShapeAnalysis_Surface surface(BRep_Tool::Surface(sides.front().first));
    at = BRepAdaptor_Curve(sides.front().second).Value(from);
    gp_Pnt last = ends.front().Value(from);
    for (int k = 0; k <= N; ++k) {
      const gp_Pnt here = ends.front().Value(from + k * step);
      double far = 0.0, off = 0.0;
      for (std::size_t j = 1; j < ends.size(); ++j) {
        const gp_Pnt there = ends[j].Value(from + k * step);
        if (here.Distance(there) > std::max(far, BOOLEAN_SIDE_TOL)) {
          far = here.Distance(there);
          surface.ValueOfUV(gp_Pnt((here.XYZ() + there.XYZ()) * 0.5), Precision::Confusion());
          off = surface.Gap();
        }
      }
      away = std::max(away, off);
      volume += 2.0 / 3.0 * off * far * here.Distance(last);
      last = here;
    }
  }
};

// Every edge of `s` but for those in `given` whose tolerance can hide such a gap.
static std::vector<Open> open_edges(const TopoDS_Shape& s, const TopTools_IndexedMapOfShape& given) {
  NCollection_IndexedDataMap<TopoDS_Shape, std::vector<std::pair<TopoDS_Face, TopoDS_Edge>>,
                             TopTools_ShapeMapHasher>
      loose;
  for (TopExp_Explorer face(s, TopAbs_FACE); face.More(); face.Next()) {
    for (TopExp_Explorer ex(face.Current(), TopAbs_EDGE); ex.More(); ex.Next()) {
      const TopoDS_Edge& edge = TopoDS::Edge(ex.Current());
      if (BRep_Tool::Tolerance(edge) > BOOLEAN_SIDE_TOL && !BRep_Tool::Degenerated(edge) &&
          !given.Contains(edge)) {
        if (!loose.Contains(edge)) {
          loose.Add(edge, {});
        }
        loose.ChangeFromKey(edge).emplace_back(TopoDS::Face(face.Current()), edge);
      }
    }
  }
  std::vector<Open> out;
  for (int k = 1; k <= loose.Extent(); ++k) {
    out.emplace_back(loose(k));
  }
  return out;
}

// Throw `WrongBoolean` when the faces of `result`, a boolean of the `operands`, end far beside each other at
// an edge that it made.
static void require_ends(const char* name, const std::vector<TopoDS_Shape>& operands,
                         const TopoDS_Shape& result) {
  constexpr double FAR = 0.1;  // (mm)
  TopTools_IndexedMapOfShape given;
  for (const TopoDS_Shape& s : operands) {
    TopExp::MapShapes(s, TopAbs_EDGE, given);
  }
  for (const Open& open : open_edges(result, given)) {
    if (open.away > FAR) {
      char buf[320];
      std::snprintf(buf, sizeof(buf),
                    "E0417: %s: the geometry kernel returned a wrong solid: two faces end beside each other "
                    "near (%.3f, %.3f, %.3f) mm",
                    name, open.at.X(), open.at.Y(), open.at.Z());
      throw WrongBoolean(buf);
    }
  }
}

// What is wrong with the shape of the boolean `op` of the operands of `lines`: a face contradicts them
// (`require_faces`) or a point beside one (`require_points`), a line is lost in which two of their faces
// cross, or a piece of a face, two faces do not meet at an edge (`require_ends`), or its volume is not what the
// two of them allow (`require_told`). Where a
// line is lost, neither face was split, so a piece of each lies on both sides of the other, and one
// point of it does not show that. Null when nothing is wrong. Operands that are not solids are only looked
// through for lines. `shared`: of two operands.
static std::exception_ptr what_is_wrong(BooleanKind kind, const char* name,
                                        BRepAlgoAPI_BuilderAlgo& op, LineSearch& lines,
                                        SharedByTwo* shared) {
  const std::optional<LineSearch::Fault> fault = lines.fault(op, kind == BooleanKind::Common);
  try {
    std::vector<BooleanOperand> given;
    for (const TopoDS_Shape& s : lines.operands()) {
      given.emplace_back(s);
    }
    bool settled = lines.settled();
    if (std::none_of(given.begin(), given.end(), [](const auto& s) { return s.solids.empty(); })) {
      std::vector<gp_Pnt> beside = lines.beside_edges();
      const std::size_t at_lines = beside.size();
      require_faces(kind, name, op, lines.operands(), given, beside);
      if (!fault) {
        const bool right = require_points(kind, name, op, given, beside, at_lines, shared);
        settled = settled || (lines.complete() && !lines.drawn() && right);
      }
    }
    if (fault) {
      char buf[320];
      std::snprintf(buf, sizeof(buf),
                    "E0417: %s: the geometry kernel returned a wrong solid: %s near (%.3f, %.3f, "
                    "%.3f) mm",
                    name, fault->what, fault->at.X(), fault->at.Y(), fault->at.Z());
      throw WrongBoolean(buf);
    }
    require_ends(name, lines.operands(), op.Shape());
    if (shared != nullptr && !settled) {
      require_told(kind, name, lines, *shared, op.Shape());
    }
  } catch (const WrongBoolean&) {
    return std::current_exception();
  }
  return nullptr;
}

// Whether the faces of `faces` bound a volume (defined with `edge_balance`).
static bool bounds_volume(const TopoDS_Shape& faces);

// Whether the faces of `s` outside its solids leave a surface open: a sheet in an imported file, or
// what a cut leaves of a mesh. The surface of a mesh itself is closed.
static bool has_open_surface(const TopoDS_Shape& s) {
  BRep_Builder builder;
  TopoDS_Compound loose;
  builder.MakeCompound(loose);
  for (TopExp_Explorer ex(s, TopAbs_FACE, TopAbs_SOLID); ex.More(); ex.Next()) {
    builder.Add(loose, ex.Current());
  }
  return loose.NbChildren() > 0 && !bounds_volume(loose);
}

// Whether the volume of `s` is no measure of its material: an open surface encloses nothing and
// counts by where the volume is taken about, and two solids whose boxes meet may count material
// twice.
static bool bounds_nothing(const TopoDS_Shape& s) {
  if (has_open_surface(s)) {
    return true;
  }
  std::vector<Bnd_Box> boxes;
  for (TopExp_Explorer ex(s, TopAbs_SOLID); ex.More(); ex.Next()) {
    Bnd_Box box;
    add_box(ex.Current(), box);
    for (const Bnd_Box& other : boxes) {
      if (!other.IsOut(box)) {
        return true;
      }
    }
    boxes.push_back(box);
  }
  return false;
}

// What the volumes of a boolean's operands allow for its result: a - b <= v <= a for cut, the
// largest <= v <= the sum for fuse, and 0 <= v <= the smallest for common, `tol` more or less.
struct VolumeRange {
  double low = 0.0, high = 0.0, tol = 0.0;
  VolumeRange(BooleanKind kind, const std::vector<Integral>& volumes) {
    double sum = 0.0, largest = 0.0, smallest = std::numeric_limits<double>::infinity();
    for (const Integral& m : volumes) {
      sum += m.value;
      largest = std::max(largest, m.value);
      smallest = std::min(smallest, m.value);
    }
    const double first = volumes.front().value;
    low = kind == BooleanKind::Cut    ? std::max(0.0, first - (sum - first))
          : kind == BooleanKind::Fuse ? largest
                                      : 0.0;
    high = kind == BooleanKind::Cut    ? first
           : kind == BooleanKind::Fuse ? sum
                                       : smallest;
    tol = BOOLEAN_VOLUME_REL * sum;
  }
  // How far `v` lies outside (negative: inside).
  double outside(double v) const { return std::max(low - v, v - high) - tol; }
};

// Compare the volume `v` of a boolean's result with what the volumes of its operands allow
// (`VolumeRange`). Throws `WrongBoolean` when it lies further outside than the integrals may be
// off, and an error of its own when they are not known closely enough to say. A volume that could
// not be measured (NaN), is not positive (an inside-out operand) or is none of the material
// (`bounds_nothing`) bounds nothing.
static void require_volume(BooleanKind kind, const char* name, const std::vector<Integral>& volumes,
                           const Integral& v) {
  double off = v.error;
  for (const Integral& m : volumes) {
    if (!(m.value > 0.0)) {
      return;
    }
    off += m.error;
  }
  if (std::isnan(v.value)) {
    return;
  }
  const VolumeRange allowed(kind, volumes);
  const auto [low, high, tol] = allowed;
  const double outside = allowed.outside(v.value);
  char buf[360];
  if (outside > off) {
    std::snprintf(buf, sizeof(buf),
                  "E0417: %s: the geometry kernel returned a wrong solid: its volume is %.6g "
                  "mm^3, and the operands allow only %.6g to %.6g mm^3",
                  name, v.value, low, high);
    throw WrongBoolean(buf);
  }
  if (outside <= 0.0 && off <= tol) {
    return;
  }
  char known[64] = "cannot be integrated with a known error";
  if (std::isfinite(off)) {
    std::snprintf(known, sizeof(known), "is known only to within %.2g mm^3", off);
  }
  std::snprintf(buf, sizeof(buf),
                "%s: the result cannot be compared with its operands: its volume, %.6g mm^3 of "
                "the %.6g to %.6g mm^3 they allow, %s",
                name, v.value, low, high, known);
  throw std::runtime_error(buf);
}

// Whether `require_volume` passes the measured volumes, whatever they are within their bounds:
// `v` of the result, `volumes` of the operands. (A volume and its own error lie within twice and
// once the error of the bounds, `volume_from`.)
static bool volume_allowed(BooleanKind kind, const std::vector<Integral>& volumes,
                           const Integral& v) {
  double off = v.error;
  for (const Integral& m : volumes) {
    off += m.error;
    if (!(m.value > 2.0 * m.error)) {
      return false;
    }
  }
  if (!std::isfinite(off) || !std::isfinite(v.value)) {
    return false;
  }
  const VolumeRange allowed(kind, volumes);
  return allowed.outside(v.value) + 4.0 * off <= 0.0 && 2.0 * off <= allowed.tol;
}

// The volumes the tests give as numbers, the operands' first and the result's last, and the kind (0
// cut, 1 fuse, 2 common).
struct GivenVolumes {
  BooleanKind kind;
  std::vector<Integral> operands;
  Integral result;
  GivenVolumes(std::uint8_t k, rust::Slice<const double> values, rust::Slice<const double> errors)
      : kind(k == 0   ? BooleanKind::Cut
             : k == 1 ? BooleanKind::Fuse
                      : BooleanKind::Common) {
    for (std::size_t i = 0; i < values.size() && i < errors.size(); ++i) {
      operands.push_back({values[i], errors[i]});
    }
    if (operands.size() < 2) {
      throw std::runtime_error("a boolean has an operand and a result");
    }
    result = operands.back();
    operands.pop_back();
  }
};

void check_boolean_volume(std::uint8_t kind, rust::Slice<const double> values,
                          rust::Slice<const double> errors) {
  const GivenVolumes given(kind, values, errors);
  require_volume(given.kind, "check", given.operands, given.result);
}

bool boolean_volume_allowed(std::uint8_t kind, rust::Slice<const double> values,
                            rust::Slice<const double> errors) {
  const GivenVolumes given(kind, values, errors);
  return volume_allowed(given.kind, given.operands, given.result);
}

// The shares of faces (`FaceShare`), to begin with those of a boolean's operands. Any other is
// computed when it is asked for, once.
class FaceShares {
 public:
  FaceShares(const std::vector<TopoDS_Shape>& operands,
             const std::vector<std::shared_ptr<const ShapeShares>>& known) {
    for (std::size_t k = 0; k < operands.size(); ++k) {
      upright_ = upright_ && known[k]->upright;
      const FaceIndex index(operands[k]);
      for (Standard_Integer i = 1; i <= index.faces.Extent(); ++i) {
        shares_.Bind(index.faces(i), known[k]->faces[static_cast<std::size_t>(i - 1)]);
      }
    }
  }

  // Whether every solid of the operands has a positive volume, beyond doubt.
  bool upright() const { return upright_; }

  const FaceShare& of(const TopoDS_Face& face) {
    const FaceShare* share = shares_.Seek(face);
    return share != nullptr ? *share : *shares_.Bound(face, face_share(face));
  }

  // The volume the faces of `s` bound.
  Integral volume(const TopoDS_Shape& s) {
    return volume_from(s, [&](const TopoDS_Face& face) -> const FaceShare& { return of(face); });
  }

 private:
  NCollection_DataMap<TopoDS_Shape, FaceShare, TopTools_ShapeMapHasher> shares_;
  bool upright_ = true;
};

// One boolean of the operands of `lines` (made from `operands`), not checked but for what the kernel says
// of it.
//
// `shares`: of the operands' faces, and room for those of the result. With them the kernel is not
// asked what they answer (`SolidBoolean`), nor, when every solid of the operands has a positive
// volume, whether one is inside out: that takes a point classifier, which meshes all curved faces
// of the solid first, and is the only thing `CheckInverted` switches (see `SolidFacts`).
static std::unique_ptr<SolidBoolean> boolean_made(
    BooleanKind kind, const char* name, const std::vector<TopoDS_Shape>& operands,
    const LineSearch& lines, FaceShares* shares) {
  const std::vector<TopoDS_Shape>& shapes = lines.operands();
  std::unique_ptr<SolidBoolean> made;
  if (shares != nullptr) {
    made = std::make_unique<SolidBoolean>([&](const TopoDS_Shape& shell) {
      try {
        const Integral volume = shares->volume(shell);
        return volume.value > 2.0 * volume.error;
      } catch (...) {
        return false;  // a face there is no share of
      }
    });
  } else {
    made = std::make_unique<SolidBoolean>();
  }
  SolidBoolean& op = *made;
  op.SetOperation(kind == BooleanKind::Cut    ? BOPAlgo_CUT
                  : kind == BooleanKind::Fuse ? BOPAlgo_FUSE
                                              : BOPAlgo_COMMON);
  TopTools_ListOfShape objects, tools;
  objects.Append(shapes.front());
  for (std::size_t k = 1; k < shapes.size(); ++k) {
    tools.Append(shapes[k]);
  }
  op.SetArguments(objects);
  op.SetTools(tools);
  op.SetNonDestructive(Standard_True);
  op.SetCheckInverted(shares == nullptr || !shares->upright() ||
                      !std::equal(shapes.begin(), shapes.end(), operands.begin(),
                                              [](const TopoDS_Shape& a, const TopoDS_Shape& b) {
                                                return a.IsEqual(b);
                                              }));
  op.Build();
  if (!op.IsDone()) {
    throw std::runtime_error(std::string(name) +
                             (kind == BooleanKind::Cut    ? ": the boolean difference failed"
                              : kind == BooleanKind::Fuse ? ": the boolean union failed"
                                                          : ": the boolean intersection failed"));
  }
  if (op.Shape().IsNull()) {
    throw std::runtime_error(std::string(name) + ": produced a null shape");
  }
  return made;
}

// One boolean of solids: the first operand against the rest. Non-destructive (no tolerance of
// an operand bumped in place): a shape's later uses — another boolean on a shared tool, a memo
// copy, the geometry cache — see it exactly as built. Throws when the kernel reports a
// failure, returns no shape, or returns a wrong one (`WrongBoolean`); an un-checked `.Shape()`
// would hand a null or half-built shape to the next operation. A wrong one is made again with lines
// drawn into the operands (`LineSearch`) before it counts, one of many operands with one after the other:
// what two share can be measured. Reads only its operands, so
// `booleans` and `cut_measures` run it on many pairs at once. With `hist`, records where the
// result's faces come from, `handles` naming the operands in the arena; that history is
// unknown when an operand's walls had to be split first.
static TopoDS_Shape boolean_of(BooleanKind kind, const char* name,
                               const std::vector<TopoDS_Shape>& operands,
                               const std::vector<std::size_t>* handles = nullptr,
                               FaceHist* hist = nullptr, FaceShares* shares = nullptr,
                               bool* searched = nullptr) {
  const std::vector<TopoDS_Shape> shapes = imprint_crossings(operands);
  LineSearch lines(shapes);
  if (searched != nullptr) {
    *searched = lines.complete();
  }
  const auto in_turn = [&] {
    TopoDS_Shape so_far = operands.front();
    bool all = true;
    for (std::size_t k = 1; k < operands.size(); ++k) {
      bool one = false;
      so_far = boolean_of(kind, name, {so_far, operands[k]}, nullptr, nullptr, nullptr, &one);
      all = all && one;
    }
    if (searched != nullptr) {
      *searched = all;
    }
    return so_far;
  };
  if (!lines.complete() && operands.size() > 2) {
    return in_turn();
  }
  SharedByTwo two(lines);
  SharedByTwo* const shared = operands.size() == 2 ? &two : nullptr;
  std::unique_ptr<SolidBoolean> made = boolean_made(kind, name, operands, lines, shares);
  const std::exception_ptr wrong = what_is_wrong(kind, name, *made, lines, shared);
  for (std::exception_ptr still = wrong; still;) {
    if (t_draw_lines && operands.size() > 2 && lines.cross()) {
      return in_turn();
    }
    if (!t_draw_lines || !lines.draw()) {
      std::rethrow_exception(wrong);
    }
    try {
      made = boolean_made(kind, name, operands, lines, shares);
      still = what_is_wrong(kind, name, *made, lines, shared);
    } catch (...) {
      std::rethrow_exception(wrong);  // the kernel gives up on these operands
    }
  }
  if (lines.drawn()) {
    return lines.without_lines(*made, made->Shape());
  }
  const TopoDS_Shape result = made->Shape();
  if (hist != nullptr && handles != nullptr && handles->size() == operands.size()) {
    bool imprinted = false;
    std::vector<HistOperand> given;
    given.reserve(operands.size());
    for (std::size_t k = 0; k < operands.size(); ++k) {
      imprinted = imprinted || !lines.operands()[k].IsSame(operands[k]);
      given.emplace_back((*handles)[k], operands[k]);
    }
    *hist = imprinted ? FaceHist() : builder_faces(*made, result, given);
  }
  return result;
}

// `shape`'s faces with the share `of` gives each, and the volume they give.
template <class Of>
static std::shared_ptr<const ShapeShares> shares_with(const TopoDS_Shape& shape, const Of& of) {
  auto out = std::make_shared<ShapeShares>();
  const FaceIndex index(shape);
  out->faces.reserve(static_cast<std::size_t>(index.faces.Extent()));
  for (Standard_Integer i = 1; i <= index.faces.Extent(); ++i) {
    out->faces.push_back(of(TopoDS::Face(index.faces(i))));
  }
  const auto known = [&](const TopoDS_Face& face) -> const FaceShare& {
    return out->faces.at(static_cast<std::size_t>(index.faces.FindIndex(face)) - 1);
  };
  out->volume = volume_from(shape, known);
  out->upright = true;
  for (TopExp_Explorer ex(shape, TopAbs_SOLID); ex.More() && out->upright; ex.Next()) {
    const Integral solid = volume_from(ex.Current(), known);
    out->upright = solid.value > 2.0 * solid.error;
  }
  return out;
}

// What a checked boolean does about the volume of its result.
enum class VolumeOf {
  Result,  // measures it
  Check,   // only bounds it, where that is enough to check it
};

// The boolean of the shapes `handles` of `ctx`, its faces and its volume checked. Keeps
// nothing: the batches run it on many pairs at once. Throws on any failure.
static CheckedBoolean checked_boolean(const OcctCtx& ctx, BooleanKind kind, const char* name,
                                      const std::vector<std::size_t>& handles,
                                      VolumeOf wanted = VolumeOf::Result) {
  std::vector<TopoDS_Shape> operands;
  operands.reserve(handles.size());
  for (const std::size_t h : handles) {
    operands.push_back(ctx.at(h));  // in order: the first stale handle is the one reported
  }
  const bool bounded = std::none_of(operands.begin(), operands.end(), bounds_nothing);
  std::vector<std::shared_ptr<const ShapeShares>> known;
  std::unique_ptr<FaceShares> shares;
  if (bounded) {
    try {
      for (const std::size_t h : handles) {
        known.push_back(wanted == VolumeOf::Check ? ctx.shares_of(h) : ctx.known_shares(h));
      }
      if (std::all_of(known.begin(), known.end(), [](const auto& s) { return s != nullptr; })) {
        shares = std::make_unique<FaceShares>(operands, known);
      }
    } catch (...) {
      // A face there is no share of: the kernel answers everything, and the volume is measured.
    }
  }
  CheckedBoolean out;
  bool searched = false;
  try {
    out.shape = boolean_of(kind, name, operands, &handles, &out.hist, shares.get(), &searched);
  } catch (const WrongBoolean& wrong) {
    throw WrongBoolean(wrong.what() + triangle_remedy(operands));
  }
  const auto measured = [](auto&& volume) {
    try {
      return volume();
    } catch (...) {
      return NOT_MEASURED;  // whoever asks for it gets the error
    }
  };
  if (std::none_of(operands.begin(), operands.end(), has_open_surface) &&
      has_open_surface(out.shape)) {
    const bool mesh = std::any_of(operands.begin(), operands.end(), [](const TopoDS_Shape& s) {
      return TopExp_Explorer(s, TopAbs_FACE, TopAbs_SOLID).More();
    });
    throw WrongBoolean("E0417: " + std::string(name) +
                       ": the geometry kernel returned a wrong solid: an open surface" +
                       (mesh ? ". An operand is the surface of a mesh (an STL has no solid), which "
                               "the kernel cuts and does not close: import that part as STEP"
                             : ""));
  }
  require_shared(kind == BooleanKind::Cut    ? Makes::Difference
                 : kind == BooleanKind::Fuse ? Makes::Union
                                             : Makes::Intersection,
                 name, operands, out.shape, searched);
  if (wanted == VolumeOf::Check && !bounded) {
    return out;
  }
  if (shares) {
    try {
      out.shares = shares_with(out.shape, [&](const TopoDS_Face& face) { return shares->of(face); });
      std::vector<Integral> volumes;
      for (const std::shared_ptr<const ShapeShares>& operand : known) {
        volumes.push_back(operand->volume);
      }
      if (wanted == VolumeOf::Check && volume_allowed(kind, volumes, out.shares->volume)) {
        return out;
      }
    } catch (...) {
      out.shares = nullptr;
    }
  }
  out.volume = measured([&] { return volume_of(out.shape); });
  if (bounded) {
    std::vector<Integral> volumes;
    volumes.reserve(handles.size());
    for (const std::size_t h : handles) {
      volumes.push_back(measured([&] { return ctx.bound_volume(h); }));
    }
    require_volume(kind, name, volumes, out.volume);
  }
  return out;
}

// What a boolean is called in its messages.
static const char* name_of(BooleanKind kind) {
  return kind == BooleanKind::Cut ? "cut" : kind == BooleanKind::Fuse ? "fuse" : "intersect";
}

// The message of a boolean for the exception being handled (call it only from a catch clause).
static std::string boolean_error(BooleanKind kind) {
  const std::string name = name_of(kind);
  try {
    throw;
  } catch (const Standard_Failure& e) {
    return "OCCT " + name + ": " + e.GetMessageString();
  } catch (const std::exception& e) {
    // The boolean's own validation messages (a std::runtime_error is not a Standard_Failure, so
    // without this they would be masked as "unknown").
    return name + ": " + e.what();
  } catch (...) {
    return "OCCT " + name + ": unknown C++ exception";
  }
}

// `checked_boolean` into the arena.
static std::size_t push_boolean(OcctCtx& ctx, BooleanKind kind, std::vector<std::size_t> parts,
                                VolumeOf wanted = VolumeOf::Result) {
  try {
    if (parts.size() < 2) {
      throw std::runtime_error("a boolean needs at least two parts");
    }
    return ctx.push(checked_boolean(ctx, kind, name_of(kind), parts, wanted));
  } catch (...) {
    throw std::runtime_error(boolean_error(kind));
  }
}

std::size_t OcctCtx::cut(std::size_t a, std::size_t b) {
  return push_boolean(*this, BooleanKind::Cut, {a, b});
}

std::size_t OcctCtx::fuse(std::size_t a, std::size_t b) {
  return push_boolean(*this, BooleanKind::Fuse, {a, b});
}

// One n-ary boolean union of every part: a single General Fuse over all operands, so each
// pair of overlapping faces is intersected once. Folding binary fuses instead re-intersects
// the growing accumulator (every thread flank of every earlier operand) against each later
// one — quadratic in the operand count. BOPAlgo_BOP's FUSE is symmetric in its arguments
// (BuildSolid keeps the faces that bound exactly one split solid of the General Fuse), so
// operands that overlap one another inside the tool group are fine. It is only as correct
// as its operands' declared tolerances: a swept face that lies further from its edges than
// it claims makes ANY boolean — binary or n-ary — drop material, which is why every sweep
// declares its real approximation error (`declare_pipe_error`).
std::size_t OcctCtx::fuse_many(rust::Slice<const std::size_t> parts) {
  return push_boolean(*this, BooleanKind::Fuse, {parts.begin(), parts.end()});
}

std::size_t OcctCtx::intersect(std::size_t a, std::size_t b) {
  return push_boolean(*this, BooleanKind::Common, {a, b});
}

// A boolean by its number at the bridge (`BooleanOp` in datum-core).
static BooleanKind boolean_kind(std::uint8_t op) {
  switch (op) {
    case 0:
      return BooleanKind::Cut;
    case 1:
      return BooleanKind::Common;
    case 2:
      return BooleanKind::Fuse;
    default:
      throw std::runtime_error("booleans: an unknown operation");
  }
}

std::size_t OcctCtx::construct(std::uint8_t op, rust::Slice<const std::size_t> parts) {
  return push_boolean(*this, boolean_kind(op), {parts.begin(), parts.end()}, VolumeOf::Check);
}

std::size_t OcctCtx::trim_surface(std::size_t h, double u0, double u1, double v0, double v1) {
  try {
    const TopoDS_Face face = TopoDS::Face(at(h));
    if (!(0 <= u0 && u0 < u1 && u1 <= 1 && 0 <= v0 && v0 < v1 && v1 <= 1)) {
      throw std::runtime_error("trim_surface needs increasing bounds between zero and one");
    }
    double a, b, c, d;
    BRepTools::UVBounds(face, a, b, c, d);
    BRepBuilderAPI_MakeFace cut(BRep_Tool::Surface(face),
        a + u0*(b-a), a + u1*(b-a), c + v0*(d-c), c + v1*(d-c), Precision::Confusion());
    if (!cut.IsDone() || !BRepCheck_Analyzer(cut.Face()).IsValid()) {
      throw std::runtime_error("could not construct a valid face within the requested surface bounds");
    }
    TopoDS_Face result = cut.Face();
    result.Orientation(face.Orientation());
    return push(result, FaceHist::same(h));
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT trim_surface: ") + e.GetMessageString());
  }
}

std::size_t OcctCtx::mirror(std::size_t h, double nx, double ny, double nz) {
  try {
    if (!std::isfinite(nx) || !std::isfinite(ny) || !std::isfinite(nz)) {
      throw std::runtime_error("mirror: the plane normal must be finite");
    }
    if (std::sqrt(nx * nx + ny * ny + nz * nz) < 1e-12) {
      throw std::runtime_error("mirror: the plane normal must be non-zero");
    }
    gp_Trsf t;
    t.SetMirror(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(nx, ny, nz)));
    // copy = true: the reflected geometry is rebuilt (BRepTools_TrsfModification),
    // so the arena original is untouched and the result owns its own surfaces.
    TopoDS_Shape s = BRepBuilderAPI_Transform(at(h), t, /*copy=*/true).Shape();
    if (s.IsNull()) {
      throw std::runtime_error("mirror: the reflection produced a null shape");
    }
    // A reflection reverses handedness: REQUIRE the result to be a proper solid
    // (positive volume, valid topology) — re-orient an inside-out one, reject an
    // invalid one, never hand a negative-volume shape to a later boolean.
    if (signed_volume(s) < 0.0) {
      s.Reverse();
    }
    if (!BRepCheck_Analyzer(s).IsValid()) {
      throw std::runtime_error("mirror: the reflected shape is not a valid solid");
    }
    return push_moved(s, h, t, FaceHist::same(h));
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT mirror: ") + e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("mirror: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT mirror: unknown C++ exception");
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
    return push_moved(s, h, t, FaceHist::same(h));
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT translate: ") +
                             e.GetMessageString());
  } catch (const std::exception&) {
    throw;  // already a clear std::runtime_error (e.g. a stale arena handle)
  } catch (...) {
    throw std::runtime_error("OCCT translate: unknown C++ exception");
  }
}

// `locate`'s rigid motion: rotated by `angle` about the axis (ax, ay, az) through the
// origin, then translated by (dx, dy, dz). Throws (the messages `locate` reports) for a
// non-finite argument or a zero axis with a non-zero angle.
static gp_Trsf locate_trsf(double ax, double ay, double az, double angle, double dx,
                           double dy, double dz) {
  if (!std::isfinite(ax) || !std::isfinite(ay) || !std::isfinite(az) ||
      !std::isfinite(angle) || !std::isfinite(dx) || !std::isfinite(dy) ||
      !std::isfinite(dz)) {
    throw std::runtime_error("locate: arguments must be finite");
  }
  gp_Trsf r;
  if (angle != 0.0) {
    double len = std::sqrt(ax * ax + ay * ay + az * az);
    if (len < 1e-12) {
      throw std::runtime_error("locate: the rotation axis must be non-zero");
    }
    r.SetRotation(gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(ax, ay, az)), angle);
  }
  gp_Trsf t;
  t.SetTranslation(gp_Vec(dx, dy, dz));
  // First the rotation, then the translation: t * r.
  return t.Multiplied(r);
}

// `shape` moved by `m` WITHOUT copying its geometry (a location on the shared TShape) —
// `locate`'s result.
static TopoDS_Shape locate_moved(const TopoDS_Shape& shape, const gp_Trsf& m) {
  TopoDS_Shape s = shape.Moved(TopLoc_Location(m));
  if (s.IsNull()) {
    throw std::runtime_error("locate: the move produced a null shape");
  }
  return s;
}

std::size_t OcctCtx::locate(std::size_t h, double ax, double ay, double az,
                            double angle, double dx, double dy, double dz) {
  try {
    const gp_Trsf m = locate_trsf(ax, ay, az, angle, dx, dy, dz);
    TopoDS_Shape s = locate_moved(at(h), m);
    return push_moved(s, h, m, FaceHist::same(h));
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT locate: ") + e.GetMessageString());
  } catch (const std::exception&) {
    throw;
  } catch (...) {
    throw std::runtime_error("OCCT locate: unknown C++ exception");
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
    return push_moved(s, h, t, FaceHist::same(h));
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
    return push_moved(s, h, t, FaceHist::same(h));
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
  std::lock_guard<std::mutex> blend_guard(blend_mutex());  // ChFi3d is not re-entrant
  try {
    // A non-finite radius would make BRepFilletAPI build a degenerate round (or
    // FAULT deep in the kernel); a non-positive radius rounds nothing/inverts.
    // Reject both at the boundary so they surface as a clean Err, never a crash.
    if (!std::isfinite(radius) || radius <= 0.0) {
      throw std::runtime_error("fillet: radius must be positive and finite");
    }
    if (at(h).IsNull()) {
      throw std::runtime_error("fillet: base solid is null");
    }
    const TopoDS_Shape solid = private_operand(at(h), "fillet");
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
    return push(result, builder_faces(mk, result, {{h, solid}}));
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
  std::lock_guard<std::mutex> blend_guard(blend_mutex());  // ChFi3d is not re-entrant
  try {
    // A non-finite distance would make BRepFilletAPI build a degenerate bevel (or
    // FAULT deep in the kernel); a non-positive distance bevels nothing/inverts.
    // Reject both at the boundary so they surface as a clean Err, never a crash.
    if (!std::isfinite(distance) || distance <= 0.0) {
      throw std::runtime_error("chamfer: distance must be positive and finite");
    }
    if (at(h).IsNull()) {
      throw std::runtime_error("chamfer: base solid is null");
    }
    const TopoDS_Shape solid = private_operand(at(h), "chamfer");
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
    return push(result, builder_faces(mk, result, {{h, solid}}));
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
    return push(result, FaceHist::made());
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

// One closed loop in the z = 0 plane with exact edges. Per vertex 7 numbers, [x, y, kind, ax, ay,
// bx, by]: the edge to the next vertex is a line (kind 0), the circular arc through a (1), the
// quadratic Bezier curve with the control point a (2) or the cubic one with a and b (3).
static const std::size_t OUTLINE_RECORD = 7;

//
// `corners` are the vertices of the face so far: loops that touch in a corner share it, else the
// kernel takes the face for one whose loops cross.
static TopoDS_Wire outline_wire(const double* pts, std::size_t n,
                                std::vector<TopoDS_Vertex>& corners) {
  if (n < 2) {
    throw std::runtime_error("an outline needs at least 2 vertices");
  }
  for (std::size_t i = 0; i < OUTLINE_RECORD * n; ++i) {
    if (!std::isfinite(pts[i])) {
      throw std::runtime_error("non-finite outline value");
    }
  }
  const auto point = [&](std::size_t i, std::size_t k) {
    return gp_Pnt(pts[OUTLINE_RECORD * i + k], pts[OUTLINE_RECORD * i + k + 1], 0.0);
  };
  std::vector<TopoDS_Vertex> verts;
  verts.reserve(n);
  for (std::size_t i = 0; i < n; ++i) {
    const gp_Pnt p = point(i, 0);
    const auto known = std::find_if(corners.begin(), corners.end(), [&](const TopoDS_Vertex& v) {
      return BRep_Tool::Pnt(v).Distance(p) <= Precision::Confusion();
    });
    verts.push_back(known != corners.end() ? *known : BRepBuilderAPI_MakeVertex(p).Vertex());
  }
  corners.insert(corners.end(), verts.begin(), verts.end());
  BRepBuilderAPI_MakeWire wire;
  for (std::size_t i = 0; i < n; ++i) {
    const std::size_t j = (i + 1) % n;
    const gp_Pnt p = point(i, 0), q = point(j, 0), a = point(i, 3), b = point(i, 5);
    if (p.Distance(q) <= Precision::Confusion()) {
      throw std::runtime_error("two consecutive outline vertices coincide");
    }
    const double kind = pts[OUTLINE_RECORD * i + 2];
    Handle(Geom_Curve) curve;
    if (kind == 1.0) {
      GC_MakeArcOfCircle arc(p, a, q);
      if (!arc.IsDone()) {
        throw std::runtime_error("an outline arc is degenerate (its three points are collinear)");
      }
      curve = arc.Value();
    } else if (kind == 2.0 || kind == 3.0) {
      TColgp_Array1OfPnt poles(1, kind == 2.0 ? 3 : 4);
      poles.SetValue(1, p);
      poles.SetValue(2, a);
      if (kind == 3.0) {
        poles.SetValue(3, b);
      }
      poles.SetValue(poles.Upper(), q);
      curve = new Geom_BezierCurve(poles);
    }
    BRepBuilderAPI_MakeEdge mk = curve.IsNull()
                                     ? BRepBuilderAPI_MakeEdge(verts[i], verts[j])
                                     : BRepBuilderAPI_MakeEdge(curve, verts[i], verts[j]);
    if (!mk.IsDone()) {
      throw std::runtime_error("could not build an outline edge");
    }
    wire.Add(mk.Edge());
    if (!wire.IsDone()) {
      throw std::runtime_error("the outline edges do not chain into one wire");
    }
  }
  const TopoDS_Wire w = wire.Wire();
  if (!BRep_Tool::IsClosed(w)) {
    throw std::runtime_error("the outline wire is not closed");
  }
  return w;
}

// The face of `mk`, a valid one with an area.
static TopoDS_Face outline_face(BRepBuilderAPI_MakeFace& mk) {
  if (!mk.IsDone()) {
    throw std::runtime_error("could not build the outline face");
  }
  const TopoDS_Face f = mk.Face();
  if (f.IsNull() || !BRepCheck_Analyzer(f).IsValid()) {
    throw std::runtime_error("the outline face is not valid");
  }
  if (!(area_integral(f).value > 0.0)) {
    throw std::runtime_error("the outline face has no area");
  }
  return f;
}

std::size_t OcctCtx::profile_outline(rust::Slice<const double> pts) {
  try {
    std::vector<TopoDS_Vertex> corners;
    BRepBuilderAPI_MakeFace mk(outline_wire(pts.data(), pts.size() / OUTLINE_RECORD, corners),
                               /*OnlyPlane=*/true);
    return push(outline_face(mk), FaceHist::made());
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT profile_outline: ") + e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("profile_outline: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT profile_outline: unknown C++ exception");
  }
}

std::size_t OcctCtx::profile_area(rust::Slice<const double> pts,
                                  rust::Slice<const std::size_t> loops) {
  try {
    std::size_t from = 0;
    std::vector<TopoDS_Vertex> corners;
    const auto next = [&](std::size_t n) {
      if (n > pts.size() / OUTLINE_RECORD - from) {
        throw std::runtime_error("a loop is longer than its vertices");
      }
      const TopoDS_Wire w = outline_wire(pts.data() + OUTLINE_RECORD * from, n, corners);
      from += n;
      return w;
    };
    if (loops.empty()) {
      throw std::runtime_error("an area needs an outer loop");
    }
    BRepBuilderAPI_MakeFace mk(gp_Pln(gp::XOY()), next(loops[0]), /*Inside=*/true);
    for (std::size_t i = 1; i < loops.size() && mk.IsDone(); ++i) {
      mk.Add(next(loops[i]));
    }
    return push(outline_face(mk), FaceHist::made());
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT profile_area: ") + e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("profile_area: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT profile_area: unknown C++ exception");
  }
}

void OcctCtx::face_surface_types(std::size_t h, rust::Vec<std::uint8_t>& out) {
  try {
    const TopoDS_Shape& shape = at(h);
    if (shape.IsNull()) {
      throw std::runtime_error("the shape is null");
    }
    TopTools_IndexedMapOfShape faces;
    TopExp::MapShapes(shape, TopAbs_FACE, faces);
    for (Standard_Integer i = 1; i <= faces.Extent(); ++i) {
      const BRepAdaptor_Surface surf(TopoDS::Face(faces(i)));
      out.push_back(static_cast<std::uint8_t>(surf.GetType()));
    }
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT face_surface_types: ") + e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("face_surface_types: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT face_surface_types: unknown C++ exception");
  }
}

namespace {

// The tangent of edge `e` at its vertex `v` (the curve's first derivative there).
gp_Vec profile_edge_tangent_at(const TopoDS_Edge& e, const TopoDS_Vertex& v) {
  const double p = BRep_Tool::Parameter(v, e);
  BRepAdaptor_Curve c(e);
  gp_Pnt pt;
  gp_Vec d1;
  c.D1(p, pt, d1);
  return d1;
}

}  // namespace

// Validate a profile-op result face and normalize it to the shared section
// convention: a VALID planar face in z = 0 with exactly ONE wire, its normal facing
// +Z (so a +Z prism of it has positive volume, like a primitive section), and a
// positive area. Throws (-> a Rust Err) otherwise; returns the arena handle.
std::size_t OcctCtx::finish_profile_face(TopoDS_Face face, const char* what) {
  if (face.IsNull()) {
    throw std::runtime_error(std::string(what) + ": produced a null face");
  }
  int wires = 0;
  for (TopExp_Explorer ex(face, TopAbs_WIRE); ex.More(); ex.Next()) {
    ++wires;
  }
  if (wires != 1) {
    throw std::runtime_error(std::string(what) + ": the result is not a single closed outline (" +
                             std::to_string(wires) + " loops)");
  }
  BRepAdaptor_Surface surf(face);
  if (surf.GetType() != GeomAbs_Plane) {
    throw std::runtime_error(std::string(what) + ": the result face is not planar");
  }
  gp_Dir n = surf.Plane().Axis().Direction();
  if (face.Orientation() == TopAbs_REVERSED) {
    n.Reverse();
  }
  if (std::fabs(std::fabs(n.Z()) - 1.0) > 1e-9) {
    throw std::runtime_error(std::string(what) + ": the result face left the section plane");
  }
  if (n.Z() < 0.0) {
    face.Reverse();
  }
  if (!BRepCheck_Analyzer(face).IsValid()) {
    throw std::runtime_error(std::string(what) + ": the result face is invalid (self-intersecting)");
  }
  if (!(wire_area(face) > 1e-9)) {
    throw std::runtime_error(std::string(what) + ": the result has no area");
  }
  return push(face, FaceHist::made());
}

// Fill the wire on the exact sketch plane.
static TopoDS_Face closed_profile_face(const TopoDS_Wire& wire) {
  BRepBuilderAPI_MakeFace face(gp_Pln(gp::XOY()), wire, true);
  if (!face.IsDone()) throw std::runtime_error("could not fill the closed profile");
  return face.Face();
}

// Open-uniform knots with full multiplicity at both ends, normalized to [0,1].
static void patch_knots(int degree, TColStd_Array1OfReal& knots, TColStd_Array1OfInteger& mults) {
  for (int i = 1; i <= knots.Length(); ++i) {
    knots(i) = static_cast<double>(i - 1) / (knots.Length() - 1);
    mults(i) = (i == 1 || i == knots.Length()) ? degree + 1 : 1;
  }
}

std::size_t OcctCtx::surface_patch(std::size_t cols, rust::Slice<const double> coords) {
  try {
    if (cols < 2 || cols > 64 || coords.size() % (3 * cols) != 0 ||
        coords.size() < 6 * cols || coords.size() > 3 * cols * 64) {
      throw std::runtime_error("invalid control net dimensions");
    }
    const int nu = static_cast<int>(cols);
    const int nv = static_cast<int>(coords.size() / (3 * cols));
    TColgp_Array2OfPnt poles(1, nu, 1, nv);
    for (int v = 1; v <= nv; ++v) {
      for (int u = 1; u <= nu; ++u) {
        const auto i = 3 * ((v - 1) * nu + (u - 1));
        if (!std::isfinite(coords[i]) || !std::isfinite(coords[i + 1]) || !std::isfinite(coords[i + 2])) {
          throw std::runtime_error("non-finite control point");
        }
        poles(u, v) = gp_Pnt(coords[i], coords[i + 1], coords[i + 2]);
      }
    }
    const int du = std::min(3, nu - 1), dv = std::min(3, nv - 1);
    TColStd_Array1OfReal uk(1, nu - du + 1), vk(1, nv - dv + 1);
    TColStd_Array1OfInteger um(1, uk.Length()), vm(1, vk.Length());
    patch_knots(du, uk, um);
    patch_knots(dv, vk, vm);
    Handle(Geom_BSplineSurface) surface = new Geom_BSplineSurface(poles, uk, vk, um, vm, du, dv);
    BRepBuilderAPI_MakeFace make(surface, Precision::Confusion());
    if (!make.IsDone() || !BRepCheck_Analyzer(make.Face()).IsValid()) {
      throw std::runtime_error("the control net produces an invalid face");
    }
    const double area = area_integral(make.Face()).value;
    if (!std::isfinite(area) || area <= Precision::SquareConfusion()) {
      throw std::runtime_error("the control net produces a zero-area or unmeasurable face");
    }
    return push(make.Face(), FaceHist::made());
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT surface_patch: ") + e.GetMessageString());
  }
}

std::size_t OcctCtx::profile_ellipse(double rx, double ry) {
  try {
    if (!(rx > 0 && ry > 0 && std::isfinite(rx) && std::isfinite(ry))) {
      throw std::runtime_error("ellipse radii must be positive and finite");
    }
    // OCCT stores the major radius first; keep the seam at +X for both aspect ratios.
    gp_Ax2 axes(gp::Origin(), gp::DZ(), rx >= ry ? gp::DX() : gp::DY());
    Handle(Geom_Ellipse) curve = new Geom_Ellipse(axes, std::max(rx, ry), std::min(rx, ry));
    const double first = rx >= ry ? 0.0 : -M_PI / 2;
    BRepBuilderAPI_MakeEdge edge(curve, first, first + curve->Period());
    BRepBuilderAPI_MakeWire wire(edge.Edge());
    return finish_profile_face(closed_profile_face(wire.Wire()), "ellipse_profile");
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT ellipse_profile: ") + e.GetMessageString());
  }
}

std::size_t OcctCtx::profile_spline(rust::Slice<const double> pts) {
  try {
    if (pts.size() < 6 || pts.size() > 2048 || pts.size() % 2 != 0) {
      throw std::runtime_error("spline_profile needs 3 to 1024 landmarks");
    }
    const int count = static_cast<int>(pts.size() / 2);
    Handle(TColgp_HArray1OfPnt) points = new TColgp_HArray1OfPnt(1, count);
    for (int i = 0; i < count; ++i) {
      if (!std::isfinite(pts[2 * i]) || !std::isfinite(pts[2 * i + 1])) {
        throw std::runtime_error("non-finite spline_profile landmark");
      }
      points->SetValue(i + 1, gp_Pnt(pts[2 * i], pts[2 * i + 1], 0));
    }
    GeomAPI_Interpolate interp(points, /*PeriodicFlag=*/true, Precision::Confusion());
    interp.Perform();
    if (!interp.IsDone()) throw std::runtime_error("could not interpolate spline_profile landmarks");
    const auto curve = interp.Curve();
    Geom2dAPI_InterCurveCurve crossings(GeomAPI::To2d(curve, gp_Pln(gp::XOY())),
                                        Precision::Confusion());
    if (!crossings.Intersector().IsDone() || crossings.NbSegments()) {
      throw std::runtime_error("could not establish a simple spline_profile (crossing or tangency)");
    }
    // A closed curve meets itself at the endpoints of its parameter interval. Allow
    // only that one pair; a third branch passing through the same point still fails.
    for (int i = 1; i <= crossings.NbPoints(); ++i) {
      const auto& hit = crossings.Intersector().Point(i);
      const double a = std::min(hit.ParamOnFirst(), hit.ParamOnSecond());
      const double b = std::max(hit.ParamOnFirst(), hit.ParamOnSecond());
      if (std::abs(a - curve->FirstParameter()) > Precision::PConfusion() ||
          std::abs(b - curve->LastParameter()) > Precision::PConfusion()) {
        throw std::runtime_error("spline_profile crosses itself between landmarks");
      }
    }
    // Keep exact curve segments separated at the interpolation knots. This exposes
    // the polynomial spans to OCCT's mass integrator and section correspondence.
    BRepBuilderAPI_MakeWire wire;
    for (int i = curve->FirstUKnotIndex(); i < curve->LastUKnotIndex(); ++i) {
      BRepBuilderAPI_MakeEdge edge(curve, curve->Knot(i), curve->Knot(i + 1));
      if (!edge.IsDone()) throw std::runtime_error("could not build a spline_profile span");
      wire.Add(edge.Edge());
      if (!wire.IsDone()) throw std::runtime_error("could not join the spline_profile spans");
    }
    return finish_profile_face(closed_profile_face(wire.Wire()), "spline_profile");
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT spline_profile: ") + e.GetMessageString());
  }
}

std::size_t OcctCtx::offset_profile(std::size_t h, double distance) {
  try {
    if (!std::isfinite(distance) || distance == 0.0) {
      throw std::runtime_error("the offset distance must be finite and non-zero");
    }
    const TopoDS_Shape& s = at(h);
    if (s.IsNull() || s.ShapeType() != TopAbs_FACE) {
      throw std::runtime_error("the profile is not a face");
    }
    // GeomAbs_Arc: convex corners of an outward offset become exact round arcs (the
    // "grow with a clearance" shape), not mitred spikes.
    BRepOffsetAPI_MakeOffset mk(TopoDS::Face(s), GeomAbs_Arc);
    mk.Perform(distance);
    if (!mk.IsDone()) {
      throw std::runtime_error("the offset could not be computed (the outline collapses)");
    }
    const TopoDS_Shape res = mk.Shape();
    std::vector<TopoDS_Wire> wires;
    if (!res.IsNull()) {
      for (TopExp_Explorer ex(res, TopAbs_WIRE); ex.More(); ex.Next()) {
        wires.push_back(TopoDS::Wire(ex.Current()));
      }
    }
    if (wires.empty()) {
      throw std::runtime_error("the outline collapses to nothing");
    }
    if (wires.size() > 1) {
      throw std::runtime_error("the outline splits into " + std::to_string(wires.size()) +
                               " separate loops");
    }
    if (!BRep_Tool::IsClosed(wires[0])) {
      throw std::runtime_error("the offset outline is not closed");
    }
    BRepBuilderAPI_MakeFace mf(wires[0], /*OnlyPlane=*/true);
    if (!mf.IsDone()) {
      throw std::runtime_error("could not build the offset face");
    }
    return finish_profile_face(mf.Face(), "offset_profile");
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT offset_profile: ") + e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("offset_profile: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT offset_profile: unknown C++ exception");
  }
}

std::size_t OcctCtx::fillet_profile(std::size_t h, double radius,
                                    rust::Slice<const double> corners) {
  try {
    const TopoDS_Shape& s = at(h);
    if (s.IsNull() || s.ShapeType() != TopAbs_FACE) {
      throw std::runtime_error("the profile is not a face");
    }
    if ((corners.size() % 3) != 0) {
      throw std::runtime_error("corners must be (x, y, r) triples");
    }
    const TopoDS_Face face = TopoDS::Face(s);
    BRepFilletAPI_MakeFillet2d mk(face);
    if (mk.Status() != ChFi2d_Ready) {
      throw std::runtime_error("the profile face cannot be filleted (not a planar face)");
    }
    char buf[160];
    int added = 0;
    if (corners.size() > 0) {
      TopTools_IndexedMapOfShape verts;
      TopExp::MapShapes(face, TopAbs_VERTEX, verts);
      for (std::size_t i = 0; i < corners.size(); i += 3) {
        const double x = corners[i], y = corners[i + 1], r = corners[i + 2];
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(r) || r <= 0.0) {
          throw std::runtime_error("a corner radius must be positive and finite");
        }
        int found = 0;
        TopoDS_Vertex hit;
        for (int k = 1; k <= verts.Extent(); ++k) {
          const TopoDS_Vertex& v = TopoDS::Vertex(verts(k));
          const gp_Pnt p = BRep_Tool::Pnt(v);
          if (std::hypot(p.X() - x, p.Y() - y) <= 1e-6) {
            ++found;
            hit = v;
          }
        }
        if (found != 1) {
          std::snprintf(buf, sizeof buf, "(%.4f, %.4f) is not a single vertex of the profile", x, y);
          throw std::runtime_error(buf);
        }
        mk.AddFillet(hit, r);
        if (mk.Status() != ChFi2d_IsDone) {
          std::snprintf(buf, sizeof buf, "the radius %.4fmm does not fit at the corner (%.4f, %.4f)",
                        r, x, y);
          throw std::runtime_error(buf);
        }
        ++added;
      }
    } else {
      if (!std::isfinite(radius) || radius <= 0.0) {
        throw std::runtime_error("the fillet radius must be positive and finite");
      }
      TopTools_IndexedDataMapOfShapeListOfShape v2e;
      TopExp::MapShapesAndAncestors(face, TopAbs_VERTEX, TopAbs_EDGE, v2e);
      for (int k = 1; k <= v2e.Extent(); ++k) {
        const TopoDS_Vertex& v = TopoDS::Vertex(v2e.FindKey(k));
        const TopTools_ListOfShape& edges = v2e(k);
        if (edges.Extent() != 2) {
          continue;
        }
        const TopoDS_Edge e1 = TopoDS::Edge(edges.First());
        const TopoDS_Edge e2 = TopoDS::Edge(edges.Last());
        if (e1.IsSame(e2)) {
          continue;  // a closed edge's own seam vertex: no corner
        }
        const gp_Vec t1 = profile_edge_tangent_at(e1, v);
        const gp_Vec t2 = profile_edge_tangent_at(e2, v);
        const double m = t1.Magnitude() * t2.Magnitude();
        if (m <= 0.0 || (t1 ^ t2).Magnitude() / m < 1e-6) {
          continue;  // a tangent (G1) vertex — already smooth, nothing to round
        }
        mk.AddFillet(v, radius);
        if (mk.Status() != ChFi2d_IsDone) {
          const gp_Pnt p = BRep_Tool::Pnt(v);
          std::snprintf(buf, sizeof buf, "the radius %.4fmm does not fit at the corner (%.4f, %.4f)",
                        radius, p.X(), p.Y());
          throw std::runtime_error(buf);
        }
        ++added;
      }
      if (added == 0) {
        throw std::runtime_error("the profile has no sharp corner to round");
      }
    }
    mk.Build();
    if (!mk.IsDone()) {
      throw std::runtime_error("the rounded outline could not be built");
    }
    const TopoDS_Shape res = mk.Shape();
    if (res.IsNull() || res.ShapeType() != TopAbs_FACE) {
      throw std::runtime_error("the rounded outline is not a face");
    }
    return finish_profile_face(TopoDS::Face(res), "fillet_profile");
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT fillet_profile: ") + e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("fillet_profile: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT fillet_profile: unknown C++ exception");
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
    return push(solid, FaceHist::made());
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
    const TopoDS_Shape& input = at(h);
    if (input.IsNull()) {
      throw std::runtime_error("prism_solid: base solid is null");
    }
    // Sweep a COPY (geometry copied, no mesh): BRepPrimAPI_MakePrism builds each side wall
    // ON its base face's edges and adds the wall surfaces' pcurves to them, so prisms of the
    // input's own faces would modify the input solid in place — and a geometry-cache hit
    // that skips this build would then see a different input than a cold build.
    BRepBuilderAPI_Copy copier(input, /*copyGeom=*/Standard_True, /*copyMesh=*/Standard_False);
    if (!copier.IsDone() || copier.Shape().IsNull()) {
      throw std::runtime_error("prism_solid: copying the base solid failed");
    }
    const TopoDS_Shape solid = copier.Shape();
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
    // Every fuse is non-destructive: a wall prism SHARES its base face with `solid`, so a
    // destructive fuse would bump the tolerances of the input solid itself in place (and a
    // geometry-cache hit that skips this build would then see a different solid).
    TopoDS_Shape result = boolean_of(BooleanKind::Fuse, "prism_solid", {solid, end_cap});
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
      result = boolean_of(BooleanKind::Fuse, "prism_solid", {result, wall});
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
    const double vol = signed_volume(result);
    if (!std::isfinite(vol) || !(vol > 0.0)) {
      throw std::runtime_error(
          "prism_solid: the swept solid has no positive volume");
    }
    return push(result);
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

// Replace every edge of `w` whose 3D curve is a Geom_OffsetCurve (BRepOffsetAPI_MakeOffset
// emits them for the offset of a B-spline segment) by a B-spline (`spline_of`), keeping the
// edge order. OCCT's STEP writer has no word for an offset curve, so every part a cutter
// built on them carves would be written with such splines, each time anew. Lines and arcs are
// kept as they are.
static TopoDS_Wire offset_curves_to_bsplines(const TopoDS_Wire& w) {
  bool any = false;
  BRepBuilderAPI_MakeWire mkw;
  for (BRepTools_WireExplorer ex(w); ex.More(); ex.Next()) {
    const TopoDS_Edge& e = ex.Current();
    Standard_Real f = 0.0, l = 0.0;
    TopLoc_Location loc;
    Handle(Geom_Curve) c = BRep_Tool::Curve(e, loc, f, l);
    Handle(Geom_Curve) basis = c;
    Handle(Geom_TrimmedCurve) tc = Handle(Geom_TrimmedCurve)::DownCast(c);
    if (!tc.IsNull()) {
      basis = tc->BasisCurve();
    }
    if (c.IsNull() || !basis->IsKind(STANDARD_TYPE(Geom_OffsetCurve))) {
      mkw.Add(e);
      continue;
    }
    any = true;
    if (!loc.IsIdentity()) {
      c = Handle(Geom_Curve)::DownCast(c->Transformed(loc.Transformation()));
    }
    const Handle(Geom_BSplineCurve) bs = spline_of(c, f, l).curve;
    if (e.Orientation() == TopAbs_REVERSED) {
      bs->Reverse();
    }
    BRepBuilderAPI_MakeEdge mke(bs);
    if (!mke.IsDone()) {
      throw std::runtime_error("could not rebuild an offset silhouette edge");
    }
    mkw.Add(mke.Edge());
    if (!mkw.IsDone()) {
      throw std::runtime_error("could not reconnect the converted silhouette wire");
    }
  }
  if (!any) {
    return w;
  }
  if (!mkw.IsDone() || !BRep_Tool::IsClosed(mkw.Wire())) {
    throw std::runtime_error("the converted silhouette wire is not closed");
  }
  return mkw.Wire();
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

    // HLRBRep_Algo is NOT thread-safe (see `hlr_mutex()`): every HLR op, this one and
    // `project_hlr`, runs under the ONE process-wide HLR lock. The op is ~tens of ms, so
    // the contention is negligible.
    std::lock_guard<std::mutex> hlr_guard(hlr_mutex());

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
      const double area = wire_area(mf.Face());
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
          const double area = wire_area(mf.Face());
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
      if (!(wire_area(grown_mf.Face()) > best_area * (1.0 + 1.0e-6))) {
        throw std::runtime_error(
            "swept_outline: the clearance offset did not grow the insert silhouette "
            "outward (the requested running clearance would be lost) — reduce the "
            "clearance or supply a simpler (STEP) solid");
      }
    }

    // The offset of a B-spline silhouette segment is a Geom_OffsetCurve, which the STEP
    // writer cannot translate: approximate those (only) as B-splines, so the carved part
    // stays exportable.
    grown = offset_curves_to_bsplines(grown);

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
    add_box(solid, box);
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
    const double vol = signed_volume(result);
    if (!std::isfinite(vol) || !(vol > 0.0)) {
      throw std::runtime_error(
          "swept_outline: the swept silhouette has no positive volume");
    }
    return push(result, FaceHist::made());
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT swept_outline: ") +
                             e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("swept_outline: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT swept_outline: unknown C++ exception");
  }
}

// The projector of a drawing view along `d` with the page-UP `u`: the page-X axis is
// Vx = up × dir, so gp_Ax2(origin, dir, Vx) lays out page-X = Vx and page-up =
// dir × Vx = up (when up ⊥ dir). This makes every view's 2D orientation consistent
// (third-angle alignment). If up is ~parallel to dir (Vx ~zero), the default single-arg
// frame, so gp_Ax2 never throws.
static HLRAlgo_Projector page_projector(double dx, double dy, double dz, double ux,
                                        double uy, double uz) {
  if (!std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(dz)) {
    throw std::runtime_error("project_hlr: the view direction must be finite");
  }
  const double dlen = std::sqrt(dx * dx + dy * dy + dz * dz);
  if (dlen < 1e-9) {
    throw std::runtime_error(
        "project_hlr: the view direction is degenerate (zero length)");
  }
  const double nx = dx / dlen, ny = dy / dlen, nz = dz / dlen;
  const double vx = uy * nz - uz * ny;
  const double vy = uz * nx - ux * nz;
  const double vz = ux * ny - uy * nx;
  const double vlen = std::sqrt(vx * vx + vy * vy + vz * vz);
  const gp_Ax2 view_ax2 =
      vlen < 1e-9
          ? gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(nx, ny, nz))
          : gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(nx, ny, nz), gp_Dir(vx, vy, vz));
  return HLRAlgo_Projector(view_ax2);
}

// Walk one projected compound, emitting every drawing edge as flat segments
// [x1,y1,x2,y2,kind] into `out`. CRITICAL: HLRBRep_HLRToShape lays the projected edges
// out in the global XY plane with Z≈0 — visible AND hidden alike — so each vertex's
// (X, Y) IS the 2D drawing coordinate; read X(),Y() DIRECTLY, do NOT transform (see the
// swept_outline note ~880-886). A null/empty compound contributes nothing.
static void emit_projected(const TopoDS_Shape& comp, double kind,
                           rust::Vec<double>& out) {
  // The FIXED tessellation point count for a curved projected edge. A guaranteed
  // count (NOT a deflection) makes the segment count reproducible across parts /
  // OCCT versions — the determinism constant for curved drawing edges. A line is
  // emitted as its exact two endpoints (no tessellation), so this only governs arcs.
  static const Standard_Integer DRAW_ARC_POINTS = 32;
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
}

// The drawing edges of `of`, one of the shapes `algo` was given; a null `of`: of all.
static void emit_hlr(const Handle(HLRBRep_Algo) & algo, const TopoDS_Shape& of,
                     rust::Vec<double>& out) {
  HLRBRep_HLRToShape toShape(algo);
  // The VISIBLE drawing edges are the UNION of the sharp-edge contour (VCompound)
  // AND the smooth silhouette (OutLineVCompound); tagged 0.0 (Visible).
  emit_projected(toShape.VCompound(of), /*kind=*/0.0, out);
  emit_projected(toShape.OutLineVCompound(of), /*kind=*/0.0, out);
  // The HIDDEN drawing edges are the matching occluded pair (HCompound /
  // OutLineHCompound); tagged 1.0 (Hidden). These are empty for a face-on view of
  // a box but non-empty for an oblique/iso view (the back corner's hidden edges)
  // or any edge-on view of a bored part — either way, the same walk handles them.
  emit_projected(toShape.HCompound(of), /*kind=*/1.0, out);
  emit_projected(toShape.OutLineHCompound(of), /*kind=*/1.0, out);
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
    const HLRAlgo_Projector projector = page_projector(dx, dy, dz, ux, uy, uz);
    const TopoDS_Shape& solid = at(h);
    if (solid.IsNull()) {
      throw std::runtime_error("project_hlr: base solid is null");
    }

    // HLRBRep_Algo is NOT thread-safe (see `hlr_mutex()`): the SAME process-wide lock
    // `swept_outline` takes. The op is ~tens of ms, so this is negligible.
    std::lock_guard<std::mutex> hlr_guard(hlr_mutex());

    // EXACT HLR-project the shape along `d` onto the plane (through the origin)
    // perpendicular to `d`. HLR keeps true curves — a cylinder's side silhouette
    // projects to a true circular arc (which we then tessellate deterministically).
    Handle(HLRBRep_Algo) algo = new HLRBRep_Algo();
    algo->Add(solid);
    algo->Projector(projector);
    algo->Update();
    algo->Hide();

    // An edge-free projection returns an EMPTY Vec (NOT a throw) — the all-views-empty
    // case is handled upstream as E0470. The segments are in raw TopExp order; the
    // Rust wrapper (canonicalize_segments) is the single ordering authority.
    rust::Vec<double> out;
    emit_hlr(algo, TopoDS_Shape(), out);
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

rust::Vec<double> OcctCtx::project_hlr_bodies(rust::Slice<const std::size_t> bodies,
                                              rust::Slice<const double> lines,
                                              double dx, double dy, double dz,
                                              double ux, double uy, double uz) {
  try {
    const HLRAlgo_Projector projector = page_projector(dx, dy, dz, ux, uy, uz);
    // One shape of the algorithm for each: that is how it tells their edges apart.
    std::vector<TopoDS_Shape> shapes;
    for (std::size_t h : bodies) {
      if (at(h).IsNull()) {
        throw std::runtime_error("a body is null");
      }
      shapes.push_back(at(h));
    }
    BRep_Builder builder;
    TopoDS_Compound wires;
    builder.MakeCompound(wires);
    for (std::size_t i = 0; i + 6 <= lines.size(); i += 6) {
      BRepBuilderAPI_MakeEdge edge(gp_Pnt(lines[i], lines[i + 1], lines[i + 2]),
                                   gp_Pnt(lines[i + 3], lines[i + 4], lines[i + 5]));
      if (!edge.IsDone()) {
        throw std::runtime_error("a line has no length");
      }
      builder.Add(wires, edge.Edge());
    }
    if (lines.size() >= 6) {
      shapes.push_back(wires);
    }

    std::lock_guard<std::mutex> hlr_guard(hlr_mutex());
    Handle(HLRBRep_Algo) algo = new HLRBRep_Algo();
    for (const TopoDS_Shape& shape : shapes) {
      algo->Add(shape);
    }
    algo->Projector(projector);
    algo->Update();
    algo->Hide();

    rust::Vec<double> out;
    for (const TopoDS_Shape& shape : shapes) {
      rust::Vec<double> own;
      emit_hlr(algo, shape, own);
      out.push_back(static_cast<double>(own.size()));
      for (double v : own) {
        out.push_back(v);
      }
    }
    return out;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT project_hlr_bodies: ") +
                             e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("project_hlr_bodies: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT project_hlr_bodies: unknown C++ exception");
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
    const double in_vol = signed_volume(solid);
    const double out_vol = signed_volume(result);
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
    return push(result, FaceHist::made());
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
    if (at(h).IsNull()) {
      throw std::runtime_error("shell: base solid is null");
    }
    const TopoDS_Shape solid = private_operand(at(h), "shell");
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
        const double d = gp_Pnt(area_properties(face).centre).Distance(target);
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
    const double in_vol = signed_volume(solid);
    const double out_vol = signed_volume(result);
    if (!(out_vol > 0.0) || out_vol >= in_vol * (1.0 - 1.0e-6)) {
      throw std::runtime_error(
          "shell: the wall is too thick — the solid could not be hollowed (the "
          "result removed no material)");
    }
    return push(result, builder_faces(mk, result, {{h, solid}}));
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
      BRepGProp::LinearProperties(edge, props);  // (this one does go from knot to knot)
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
  std::lock_guard<std::mutex> blend_guard(blend_mutex());  // ChFi3d is not re-entrant
  try {
    if (!std::isfinite(radius) || radius <= 0.0) {
      throw std::runtime_error("fillet_edges: radius must be positive and finite");
    }
    if (at(h).IsNull()) {
      throw std::runtime_error("fillet_edges: base solid is null");
    }
    const TopoDS_Shape solid = private_operand(at(h), "fillet_edges");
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
    return push(result, builder_faces(mk, result, {{h, solid}}));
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
  std::lock_guard<std::mutex> blend_guard(blend_mutex());  // ChFi3d is not re-entrant
  try {
    if (!std::isfinite(distance) || distance <= 0.0) {
      throw std::runtime_error("chamfer_edges: distance must be positive and finite");
    }
    if (at(h).IsNull()) {
      throw std::runtime_error("chamfer_edges: base solid is null");
    }
    const TopoDS_Shape solid = private_operand(at(h), "chamfer_edges");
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
    return push(result, builder_faces(mk, result, {{h, solid}}));
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT chamfer_edges: ") +
                             e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("chamfer_edges: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT chamfer_edges: unknown C++ exception");
  }
}

// ---------------------------------------------------------------------------
// REGION-SELECTED edge treatment (`fillet_in` / `chamfer_in`).
//
// The CONTAINMENT RULE (documented in LANGUAGE.md / the GeometryBackend trait): an edge
// of the solid is selected iff
//   1. it is not degenerate and has a 3D curve;
//   2. it is a SHARP MANIFOLD edge — exactly two DISTINCT adjacent faces (a cylinder's
//      seam, a free or a non-manifold edge is skipped) that are NOT tangent along it
//      (outward normals within REGION_TANGENT_ANGLE — the kernel fillet's own ~0.1 rad
//      tangency notion — at all of t = 1/4, 1/2, 3/4 of the edge means smooth: e.g. the
//      boundary of an earlier fillet or a shallow 2° ridge, which BRepFilletAPI would
//      silently decline to round);
//   3. it lies IN or ON ONE solid of the region (BRepClass3d_SolidClassifier, tolerance
//      REGION_TOL): all REGION_SAMPLES_LINE evenly spaced points (both endpoints included)
//      of a straight edge — REGION_SAMPLES_CURVE of a curved one — classify IN/ON, AND
//      so does the midpoint of every sub-interval between the edge's crossings with that
//      region solid's boundary (BRepIntCurveSurface_Inter), so an edge that leaves the
//      region between two samples (a notched, non-convex region) is NOT selected.
// Edges are enumerated with TopExp::MapShapesAndAncestors — each edge ONCE, in the
// map's first-encounter order, a deterministic function of the shape (no hash-ordered
// iteration leaks into the selection or the kernel call order).
//
// Region problems are E0483 (coded for the Rust wrapper): no solid in the region, a
// region solid with no positive volume (inverted/open), a sample the classifier cannot
// decide (UNKNOWN), an empty selection, or a selection whose round the kernel would
// PROPAGATE along a tangent chain to edges outside the region.
// ---------------------------------------------------------------------------

static const double REGION_TOL = 1e-4;            // mm — IN/ON classification tolerance
static const int REGION_SAMPLES_LINE = 9;         // points per straight edge (endpoints incl.)
static const int REGION_SAMPLES_CURVE = 33;       // points per curved edge (endpoints incl.)
static const double REGION_TANGENT_ANGLE = 0.1;   // rad — below this the faces are tangent
static const int REGION_MAX_CROSSINGS = 10000;    // boundary crossings examined per edge

// The OUTWARD unit normal of `face` at the point of `edge` with pcurve parameter at the
// fraction `frac` of the edge's range. Returns false when it cannot be evaluated (no
// pcurve, a singular surface point) — the caller then treats the edge as SHARP (it never
// skips an edge on a guess).
bool face_normal_on_edge(const TopoDS_Edge& edge, const TopoDS_Face& face,
                                double frac, gp_Vec& normal) {
  Standard_Real f = 0.0, l = 0.0;
  Handle(Geom2d_Curve) pc = BRep_Tool::CurveOnSurface(edge, face, f, l);
  if (pc.IsNull()) {
    return false;
  }
  const gp_Pnt2d uv = pc->Value(f + frac * (l - f));
  BRepAdaptor_Surface surf(face, Standard_False);
  gp_Pnt p;
  gp_Vec du, dv;
  surf.D1(uv.X(), uv.Y(), p, du, dv);
  gp_Vec n = du.Crossed(dv);
  const double m = n.Magnitude();
  if (!(m > 1e-12)) {
    return false;
  }
  n.Divide(m);
  if (face.Orientation() == TopAbs_REVERSED) {
    n.Reverse();
  }
  normal = n;
  return true;
}

// True iff the two faces meet TANGENTIALLY along `edge` (smooth at all three probes).
static bool edge_is_smooth(const TopoDS_Edge& edge, const TopoDS_Face& f1,
                           const TopoDS_Face& f2) {
  static const double fracs[3] = {0.25, 0.5, 0.75};
  for (double frac : fracs) {
    gp_Vec n1, n2;
    if (!face_normal_on_edge(edge, f1, frac, n1) || !face_normal_on_edge(edge, f2, frac, n2)) {
      return false;  // undecidable -> treat as sharp
    }
    if (n1.Angle(n2) >= REGION_TANGENT_ANGLE) {
      return false;
    }
  }
  return true;
}

// One solid of the region, with its classifier loaded once and a conservative bbox for
// a cheap point rejection (`add_box`: never smaller than the shape).
struct RegionSolid {
  TopoDS_Shape shape;
  std::unique_ptr<SolidSide> side;
  Bnd_Box box;
};

// Load every solid of `region` with its classifier and a bbox enlarged by `tol`. Each must
// enclose a finite, positive volume. `tag` prefixes every error ("E0483: " for
// fillet_in/chamfer_in, whose region problems are that code; "" for the FEM queries).
static std::vector<RegionSolid> load_region_solids(const TopoDS_Shape& region,
                                                   const std::string& tag, double tol) {
  std::vector<RegionSolid> rsolids;
  for (TopExp_Explorer ex(region, TopAbs_SOLID); ex.More(); ex.Next()) {
    const double vol = signed_volume(ex.Current());
    if (!std::isfinite(vol) || !(vol > 0.0)) {
      throw std::runtime_error(
          tag + "a region solid has no positive volume (it is open or inverted)");
    }
    RegionSolid rs;
    rs.shape = ex.Current();
    rs.side = std::make_unique<SolidSide>(ex.Current(), true);
    add_box(ex.Current(), rs.box);
    rs.box.Enlarge(tol);
    rsolids.push_back(std::move(rs));
  }
  if (rsolids.empty()) {
    throw std::runtime_error(tag + "the region is not a solid (it encloses no volume)");
  }
  return rsolids;
}

// The state of `p` against one region solid at tolerance `tol` (OUT without asking when `p` is
// outside the enlarged bbox).
static TopAbs_State region_state(RegionSolid& rs, const gp_Pnt& p, double tol) {
  if (rs.box.IsOut(p)) {
    return TopAbs_OUT;
  }
  return rs.side->of(p, tol);
}

// Classify `p` against one region solid: true for IN/ON, false for OUT; an undecidable
// point is an unusable region (E0483), never a guess.
static bool region_contains(RegionSolid& rs, const gp_Pnt& p) {
  const TopAbs_State st = region_state(rs, p, REGION_TOL);
  if (st == TopAbs_UNKNOWN) {
    throw std::runtime_error(
        "E0483: a point could not be classified against the region (the region solid "
        "is likely malformed)");
  }
  return st == TopAbs_IN || st == TopAbs_ON;
}

// Adds to `ts` where `curve` crosses the boundary of the region solid between the parameters `t0` and
// `t1`, where it is as good as straight. Where it runs along the boundary no ray can tell: then where the
// lines beside it cross that, `REGION_TOL` away to four sides, one of them in the material. Throws when
// none of these can tell either.
static void add_crossings(const GeomAdaptor_Curve& curve, double t0, double t1,
                          const RegionSolid& rs, std::vector<double>& ts) {
  const gp_Pnt from = curve.Value(t0), to = curve.Value(t1);
  const double length = from.Distance(to);
  if (!(length > Precision::Confusion())) {
    return;
  }
  const gp_Vec way = gp_Vec(from, to) / length;
  const auto add = [&](const gp_Vec& beside) {
    try {
      for (const double t :
           rs.side->crossings(gp_Lin(from.Translated(beside), gp_Dir(way)))) {
        if (t < length) {
          ts.push_back(t0 + t / length * (t1 - t0));
        }
      }
      return true;
    } catch (const std::runtime_error&) {
      return false;  // it runs along a face
    }
  };
  if (add(gp_Vec(0.0, 0.0, 0.0))) {
    return;
  }
  const gp_Ax2 frame(from, gp_Dir(way));
  bool told = false;
  for (const gp_Vec& side : {gp_Vec(frame.XDirection()), gp_Vec(frame.YDirection())}) {
    for (const double far : {REGION_TOL, -REGION_TOL}) {
      told = add(side * far) || told;
    }
  }
  if (!told) {
    char buf[200];
    std::snprintf(buf, sizeof(buf),
                  "E0483: whether an edge stays inside the region near (%.3f, %.3f, %.3f) mm cannot be "
                  "told",
                  from.X(), from.Y(), from.Z());
    throw std::runtime_error(buf);
  }
}

// The exact half of rule 3: intersect the edge's curve (against a region with a free-form face, its
// chords) with the region solid's boundary and classify the midpoint
// of every sub-interval between consecutive crossings — samples alone cannot see a short excursion out
// of a non-convex region.
static bool edge_stays_inside(const TopoDS_Edge& edge, RegionSolid& rs) {
  Standard_Real f = 0.0, l = 0.0;
  Handle(Geom_Curve) gc = BRep_Tool::Curve(edge, f, l);
  if (gc.IsNull() || !std::isfinite(f) || !std::isfinite(l) || !(l > f)) {
    return false;
  }
  GeomAdaptor_Curve gac(gc, f, l);
  std::vector<double> ts;
  ts.push_back(f);
  ts.push_back(l);
  if (rs.side->free_form()) {
    // (OCCT looks for crossings with a free-form face on a coarse mesh: `rays.h`.) A place on a chord
    // stands for that at the same part of the parameter's way.
    const std::vector<double> ends = Chords(gc, f, l).ends(0.5 * REGION_TOL);
    if (ends.empty()) {
      throw std::runtime_error(
          "E0483: an edge bends too sharply to tell whether it stays inside the region");
    }
    for (std::size_t k = 1; k < ends.size(); ++k) {
      add_crossings(gac, ends[k - 1], ends[k], rs, ts);
      if (ts.size() > static_cast<std::size_t>(REGION_MAX_CROSSINGS)) {
        return false;
      }
    }
  } else {
    BRepIntCurveSurface_Inter inter;
    int seen = 0;
    for (inter.Init(rs.shape, gac, REGION_TOL); inter.More(); inter.Next()) {
      if (++seen > REGION_MAX_CROSSINGS) {
        return false;  // pathological: refuse to select rather than guess
      }
      const double w = inter.W();
      if (std::isfinite(w) && w > f && w < l) {
        ts.push_back(w);
      }
    }
  }
  std::sort(ts.begin(), ts.end());
  for (std::size_t i = 0; i + 1 < ts.size(); ++i) {
    if (!(ts[i + 1] - ts[i] > 1e-12)) {
      continue;
    }
    if (!region_contains(rs, gac.Value(0.5 * (ts[i] + ts[i + 1])))) {
      return false;
    }
  }
  return true;
}

// Select the edges of `solid` lying entirely inside-or-on ONE solid of `region` (the
// rule above). Throws "E0483: …" for an unusable region. When `partial` is given, it also
// collects the SHARP manifold edges that are only PARTLY inside a region solid (some
// sample IN/ON, but not the whole edge) — the diagnostic for an empty selection ("these
// edges poke out of your region"); the selection itself is unchanged.
static std::vector<TopoDS_Edge> select_edges_in_region(
    const TopoDS_Shape& solid, const TopoDS_Shape& region,
    std::vector<TopoDS_Edge>* partial = nullptr) {
  std::vector<RegionSolid> rsolids = load_region_solids(region, "E0483: ", REGION_TOL);

  TopTools_IndexedDataMapOfShapeListOfShape edge_faces;
  TopExp::MapShapesAndAncestors(solid, TopAbs_EDGE, TopAbs_FACE, edge_faces);

  std::vector<TopoDS_Edge> selected;
  for (Standard_Integer i = 1; i <= edge_faces.Extent(); ++i) {
    const TopoDS_Edge edge = TopoDS::Edge(edge_faces.FindKey(i));
    if (edge.IsNull() || BRep_Tool::Degenerated(edge)) {
      continue;
    }
    // Rule 2a: exactly two DISTINCT adjacent faces. The ancestor list is NOT
    // deduplicated (a seam lists its face twice), so compare with IsSame.
    TopoDS_Face f1, f2;
    int distinct = 0;
    for (TopTools_ListOfShape::Iterator it(edge_faces.FindFromIndex(i)); it.More();
         it.Next()) {
      const TopoDS_Face face = TopoDS::Face(it.Value());
      if (distinct == 0) {
        f1 = face;
        distinct = 1;
      } else if (!face.IsSame(f1) && (distinct == 1 || !face.IsSame(f2))) {
        if (distinct == 1) {
          f2 = face;
        }
        ++distinct;
      }
    }
    if (distinct != 2) {
      continue;
    }
    // Rule 3: every sample IN/ON the SAME region solid.
    BRepAdaptor_Curve curve;
    try {
      curve = BRepAdaptor_Curve(edge);
    } catch (const Standard_Failure&) {
      continue;  // no 3D curve: not a roundable edge
    }
    const double a = curve.FirstParameter();
    const double b = curve.LastParameter();
    if (!std::isfinite(a) || !std::isfinite(b)) {
      continue;
    }
    const int nsamples =
        curve.GetType() == GeomAbs_Line ? REGION_SAMPLES_LINE : REGION_SAMPLES_CURVE;
    bool inside_some = false;
    bool touches = false;  // some sample IN/ON some region solid (only tracked for `partial`)
    for (RegionSolid& rs : rsolids) {
      bool inside = true;
      int nin = 0;
      for (int k = 0; k < nsamples; ++k) {
        const double t =
            a + (b - a) * static_cast<double>(k) / static_cast<double>(nsamples - 1);
        if (region_contains(rs, curve.Value(t))) {
          ++nin;
        } else {
          inside = false;
          if (partial == nullptr || nin > 0) {
            break;  // the selection only needs the first miss
          }
        }
      }
      if (inside && edge_stays_inside(edge, rs)) {
        inside_some = true;
        break;
      }
      if (nin > 0) {
        touches = true;
      }
    }
    if (!inside_some) {
      if (partial != nullptr && touches && !edge_is_smooth(edge, f1, f2)) {
        partial->push_back(edge);
      }
      continue;
    }
    // Rule 2b: skip a SMOOTH edge (the two faces meet tangentially).
    if (edge_is_smooth(edge, f1, f2)) {
      continue;
    }
    selected.push_back(edge);
  }
  return selected;
}

// ---- fillet_in / chamfer_in DIAGNOSTICS ------------------------------------------
// Every failure names the edges involved by their MIDPOINT and LENGTH (mm, 3 decimals,
// locale-free), listed in a geometric order (quantized midpoint, then length) — never in
// TopExp order — so the message is a deterministic function of the geometry.

static const std::size_t ROUND_DIAG_LISTED = 8;      // edges listed per message
static const Standard_Integer ROUND_DIAG_SOLO = 16;  // max per-chain solo trials

// Millimetres to 3 decimals without a locale (snprintf "%.3f"), trailing zeros trimmed,
// and never "-0".
static std::string diag_mm(double v) {
  double q = std::round(v * 1000.0) / 1000.0;
  if (q == 0.0) {
    q = 0.0;  // folds -0.0
  }
  char buf[64];
  std::snprintf(buf, sizeof buf, "%.3f", q);
  std::string out(buf);
  if (out.find('.') != std::string::npos) {
    while (!out.empty() && out.back() == '0') {
      out.pop_back();
    }
    if (!out.empty() && out.back() == '.') {
      out.pop_back();
    }
  }
  return out == "-0" ? "0" : out;
}

static std::string diag_point(const gp_Pnt& p) {
  return "(" + diag_mm(p.X()) + ", " + diag_mm(p.Y()) + ", " + diag_mm(p.Z()) + ")";
}

struct EdgeDiag {
  double key[4];  // quantized midpoint x, y, z, then length (the sort key)
  std::string text;
};

static EdgeDiag edge_diag(const TopoDS_Edge& e) {
  EdgeDiag d;
  try {
    BRepAdaptor_Curve c(e);
    const double a = c.FirstParameter();
    const double b = c.LastParameter();
    if (std::isfinite(a) && std::isfinite(b)) {
      const gp_Pnt m = c.Value(0.5 * (a + b));
      const double len = GCPnts_AbscissaPoint::Length(c);
      if (std::isfinite(len)) {
        d.key[0] = std::round(m.X() * 1000.0);
        d.key[1] = std::round(m.Y() * 1000.0);
        d.key[2] = std::round(m.Z() * 1000.0);
        d.key[3] = std::round(len * 1000.0);
        d.text = diag_point(m) + " L=" + diag_mm(len) + "mm";
        return d;
      }
    }
  } catch (const Standard_Failure&) {
    // fall through to the "unmeasurable" entry
  }
  for (double& k : d.key) {
    k = std::numeric_limits<double>::max();
  }
  d.text = "(an edge with no measurable 3D curve)";
  return d;
}

static std::vector<EdgeDiag> sorted_diags(const std::vector<TopoDS_Edge>& edges) {
  std::vector<EdgeDiag> ds;
  ds.reserve(edges.size());
  for (const TopoDS_Edge& e : edges) {
    ds.push_back(edge_diag(e));
  }
  std::sort(ds.begin(), ds.end(), [](const EdgeDiag& x, const EdgeDiag& y) {
    for (int k = 0; k < 4; ++k) {
      if (x.key[k] != y.key[k]) {
        return x.key[k] < y.key[k];
      }
    }
    return x.text < y.text;
  });
  return ds;
}

// "[(x, y, z) L=…mm; …; … and N more]" — edges as midpoint + length, geometric order.
static std::string describe_edges(const std::vector<TopoDS_Edge>& edges) {
  const std::vector<EdgeDiag> ds = sorted_diags(edges);
  std::string out = "[";
  for (std::size_t i = 0; i < ds.size() && i < ROUND_DIAG_LISTED; ++i) {
    if (i > 0) {
      out += "; ";
    }
    out += ds[i].text;
  }
  if (ds.size() > ROUND_DIAG_LISTED) {
    out += "; … and " + std::to_string(ds.size() - ROUND_DIAG_LISTED) + " more";
  }
  return out + "]";
}

static bool contains_edge(const std::vector<TopoDS_Edge>& v, const TopoDS_Edge& e) {
  for (const TopoDS_Edge& x : v) {
    if (x.IsSame(e)) {
      return true;
    }
  }
  return false;
}

static bool edges_share_vertex(const TopoDS_Edge& a, const TopoDS_Edge& b) {
  TopoDS_Vertex a1, a2, b1, b2;
  TopExp::Vertices(a, a1, a2);
  TopExp::Vertices(b, b1, b2);
  const TopoDS_Vertex av[2] = {a1, a2};
  const TopoDS_Vertex bv[2] = {b1, b2};
  for (const TopoDS_Vertex& x : av) {
    for (const TopoDS_Vertex& y : bv) {
      if (!x.IsNull() && !y.IsNull() && x.IsSame(y)) {
        return true;
      }
    }
  }
  return false;
}

// The edges of kernel contour `ic`, in contour order.
template <typename Builder>
static std::vector<TopoDS_Edge> contour_edges(Builder& mk, Standard_Integer ic) {
  std::vector<TopoDS_Edge> out;
  for (Standard_Integer ie = 1; ie <= mk.NbEdges(ic); ++ie) {
    out.push_back(mk.Edge(ic, ie));
  }
  return out;
}

// O1 (tangent-chain escape): BRepFilletAPI propagates a round along TANGENT-continuous
// edge chains, so the kernel contour of a selected seed may include edges OUTSIDE the
// region. Collect the contour edges that were not selected; the caller rejects any.
template <typename Builder>
static std::vector<TopoDS_Edge> propagated_edges(Builder& mk,
                                                 const std::vector<TopoDS_Edge>& selected) {
  std::vector<TopoDS_Edge> escaped;
  for (Standard_Integer ic = 1; ic <= mk.NbContours(); ++ic) {
    for (const TopoDS_Edge& e : contour_edges(mk, ic)) {
      if (!contains_edge(selected, e) && !contains_edge(escaped, e)) {
        escaped.push_back(e);
      }
    }
  }
  return escaped;
}

static const char* stripe_status_text(ChFiDS_ErrorStatus st) {
  switch (st) {
    case ChFiDS_Ok:
      return "ok";
    case ChFiDS_WalkingFailure:
      return "the rolling-ball walk failed";
    case ChFiDS_StartsolFailure:
      return "no start solution";
    case ChFiDS_TwistedSurface:
      return "the round surface twists";
    case ChFiDS_Error:
    default:
      return "failed";
  }
}

// What the FILLET builder itself reports after a failed build: the faulty tangent chains
// (with their status, and their edges when there is more than one chain) and the corners
// (vertices) it could not resolve. Never throws — a diagnostic must not mask the failure.
static std::string kernel_fault_detail(BRepFilletAPI_MakeFillet& mk) {
  std::string out;
  try {
    const Standard_Integer nc = mk.NbContours();
    const Standard_Integer nf = mk.NbFaultyContours();
    for (Standard_Integer i = 1; i <= nf && i <= 4; ++i) {
      const Standard_Integer ic = mk.FaultyContour(i);
      if (ic < 1 || ic > nc) {
        continue;  // (one the kernel has dropped: it has no number, and to ask for its status crashes)
      }
      out += "; tangent chain " + std::to_string(ic) + " of " + std::to_string(nc) +
             " fails (" + stripe_status_text(mk.StripeStatus(ic)) + ")";
      if (nc > 1) {
        out += ": " + describe_edges(contour_edges(mk, ic));
      }
    }
    std::vector<gp_Pnt> corners;
    for (Standard_Integer iv = 1; iv <= mk.NbFaultyVertices(); ++iv) {
      corners.push_back(BRep_Tool::Pnt(mk.FaultyVertex(iv)));
    }
    std::sort(corners.begin(), corners.end(), [](const gp_Pnt& a, const gp_Pnt& b) {
      if (a.X() != b.X()) return a.X() < b.X();
      if (a.Y() != b.Y()) return a.Y() < b.Y();
      return a.Z() < b.Z();
    });
    for (std::size_t i = 0; i < corners.size() && i < 4; ++i) {
      out += "; problem corner at " + diag_point(corners[i]);
    }
  } catch (...) {
    // no diagnostic rather than a masked failure
  }
  return out;
}

// The CHAMFER builder exposes no fault report.
static std::string kernel_fault_detail(BRepFilletAPI_MakeChamfer&) { return std::string(); }

// When the kernel names no culprit and the selection spans several tangent chains, try
// each chain ALONE on the ORIGINAL solid (diagnostic only — every result is discarded)
// to tell "chain k fails by itself" from "each works alone; they fail where they meet".
template <typename Builder>
static std::string solo_chain_detail(const TopoDS_Shape& solid, Builder& mk,
                                     const std::vector<TopoDS_Edge>& selected, double size) {
  std::string out;
  try {
    const Standard_Integer nc = mk.NbContours();
    if (nc < 2 || nc > ROUND_DIAG_SOLO) {
      return out;
    }
    std::vector<Standard_Integer> failing;
    for (Standard_Integer ic = 1; ic <= nc; ++ic) {
      bool ok = false;
      try {
        Builder solo(solid);
        for (const TopoDS_Edge& e : selected) {
          if (mk.Contour(e) == ic) {
            solo.Add(size, e);
          }
        }
        solo.Build();
        ok = solo.IsDone() && !solo.Shape().IsNull() && BRepCheck_Analyzer(solo.Shape()).IsValid();
      } catch (...) {
        ok = false;
      }
      if (!ok) {
        failing.push_back(ic);
      }
    }
    if (failing.empty()) {
      out = "; each of the " + std::to_string(nc) +
            " tangent chains rounds on its own — they fail together where they meet, so "
            "split the region into separate calls (one per chain)";
    } else {
      for (std::size_t i = 0; i < failing.size() && i < 4; ++i) {
        out += "; tangent chain " + std::to_string(failing[i]) + " of " + std::to_string(nc) +
               " fails on its own: " + describe_edges(contour_edges(mk, failing[i]));
      }
    }
  } catch (...) {
    out.clear();
  }
  return out;
}

std::size_t OcctCtx::edges_in_region(std::size_t h, std::size_t region) {
  try {
    const TopoDS_Shape& solid = at(h);
    const TopoDS_Shape& reg = at(region);
    if (solid.IsNull() || reg.IsNull()) {
      throw std::runtime_error("the solid or the region is null");
    }
    return select_edges_in_region(solid, reg).size();
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT edges_in_region: ") + e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("edges_in_region: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT edges_in_region: unknown C++ exception");
  }
}

// ---- FEM region queries (W4b groundwork): batch point classification and "faces inside a
// region solid", both on the fillet_in classifier above (RegionSolid / BRepClass3d) --------

static const int REGION_FACE_GRID = 9;  // interior UV samples per direction, per face

// The error text of a region helper without fillet_in's "E0483: " tag (the FEM queries
// leave the code to their caller).
static std::string untagged(const std::exception& e) {
  const std::string m = e.what();
  return m.rfind("E0483: ", 0) == 0 ? m.substr(7) : m;
}

rust::Vec<std::uint8_t> OcctCtx::classify_points(std::size_t region,
                                                 rust::Slice<const double> pts, double tol) {
  try {
    if (!std::isfinite(tol) || !(tol > 0.0)) {
      throw std::runtime_error("the tolerance must be positive and finite");
    }
    if ((pts.size() % 3) != 0) {
      throw std::runtime_error("malformed point buffer");
    }
    std::vector<RegionSolid> rsolids = load_region_solids(at(region), "", tol);
    rust::Vec<std::uint8_t> out;
    const std::size_t n = pts.size() / 3;
    out.reserve(n);
    for (std::size_t i = 0; i < n; ++i) {
      const double x = pts[3 * i], y = pts[3 * i + 1], z = pts[3 * i + 2];
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        throw std::runtime_error("point " + std::to_string(i) + " is not finite");
      }
      const gp_Pnt p(x, y, z);
      // Over several region solids: IN wins over ON, ON over OUT.
      std::uint8_t code = 0;
      for (RegionSolid& rs : rsolids) {
        const TopAbs_State st = region_state(rs, p, tol);
        if (st == TopAbs_UNKNOWN) {
          throw std::runtime_error("point " + std::to_string(i) +
                                   " could not be classified against the region (the "
                                   "region solid is likely malformed)");
        }
        if (st == TopAbs_IN) {
          code = 2;
          break;
        }
        if (st == TopAbs_ON) {
          code = 1;
        }
      }
      out.push_back(code);
    }
    return out;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT classify_points: ") + e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("classify_points: ") + untagged(e));
  } catch (...) {
    throw std::runtime_error("OCCT classify_points: unknown C++ exception");
  }
}

// True iff `face` lies entirely inside-or-on the region solid `rs`: every boundary edge
// passes the fillet_in edge rule (9 / 33 samples IN/ON plus the midpoint of every piece
// between its exact crossings with the region boundary), and a REGION_FACE_GRID^2 grid of
// interior (u, v) samples that fall on the face is IN/ON as well.
static bool face_inside_region(const TopoDS_Face& face, RegionSolid& rs) {
  Bnd_Box fb;
  add_box(face, fb);
  if (fb.IsVoid() || rs.box.IsOut(fb)) {
    return false;
  }
  bool any_edge = false;
  for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next()) {
    const TopoDS_Edge edge = TopoDS::Edge(ex.Current());
    if (BRep_Tool::Degenerated(edge)) {
      continue;
    }
    BRepAdaptor_Curve curve;
    try {
      curve = BRepAdaptor_Curve(edge);
    } catch (const Standard_Failure&) {
      return false;  // no 3D curve: cannot be shown inside, so it is not selected
    }
    const double a = curve.FirstParameter();
    const double b = curve.LastParameter();
    if (!std::isfinite(a) || !std::isfinite(b)) {
      return false;
    }
    const int ns = curve.GetType() == GeomAbs_Line ? REGION_SAMPLES_LINE : REGION_SAMPLES_CURVE;
    for (int k = 0; k < ns; ++k) {
      const double t = a + (b - a) * static_cast<double>(k) / static_cast<double>(ns - 1);
      if (!region_contains(rs, curve.Value(t))) {
        return false;
      }
    }
    if (!edge_stays_inside(edge, rs)) {
      return false;
    }
    any_edge = true;
  }
  if (!any_edge) {
    return false;
  }
  double umin = 0.0, umax = 0.0, vmin = 0.0, vmax = 0.0;
  BRepTools::UVBounds(face, umin, umax, vmin, vmax);
  BRepTopAdaptor_FClass2d fclass(face, 1e-9);
  BRepAdaptor_Surface surf(face);
  for (int i = 1; i <= REGION_FACE_GRID; ++i) {
    for (int j = 1; j <= REGION_FACE_GRID; ++j) {
      const double u = umin + (umax - umin) * i / (REGION_FACE_GRID + 1.0);
      const double v = vmin + (vmax - vmin) * j / (REGION_FACE_GRID + 1.0);
      if (fclass.Perform(gp_Pnt2d(u, v)) != TopAbs_IN) {
        continue;
      }
      if (!region_contains(rs, surf.Value(u, v))) {
        return false;
      }
    }
  }
  return true;
}

// Defined with `common_volume` below.
static bool provably_apart(const TopoDS_Shape& a, const TopoDS_Shape& b);
static std::size_t group_root(std::vector<std::size_t>& parent, std::size_t i);

// The solids of a region to measure the part's surface against one by one, so that no
// surface lies in two of them: every group of region solids that overlap, nest or touch
// (whose boxes meet and that are not `provably_apart`) is replaced by the solids of its union
// (one non-destructive n-ary General Fuse), in the order of the groups' first members; the
// solids apart from every other stay as they are. Summed solid by solid, the surface inside
// two overlapping solids — or ON the face two touching solids share — would count twice,
// while the mesh selection (a facet inside or on ANY region solid) counts it once.
static std::vector<TopoDS_Shape> disjoint_region_solids(const std::vector<RegionSolid>& rsolids) {
  const std::size_t n = rsolids.size();
  std::vector<std::size_t> parent(n);
  for (std::size_t i = 0; i < n; ++i) {
    parent[i] = i;
  }
  bool grouped = false;
  for (std::size_t i = 0; i < n; ++i) {
    for (std::size_t j = i + 1; j < n; ++j) {
      if (group_root(parent, i) == group_root(parent, j) ||
          rsolids[i].box.IsOut(rsolids[j].box) ||
          provably_apart(rsolids[i].shape, rsolids[j].shape)) {
        continue;
      }
      parent[group_root(parent, j)] = group_root(parent, i);
      grouped = true;
    }
  }
  std::vector<TopoDS_Shape> out;
  if (!grouped) {
    for (const RegionSolid& rs : rsolids) {
      out.push_back(rs.shape);
    }
    return out;
  }
  // The groups in the order of their first (lowest-index) member.
  std::vector<std::size_t> slot(n, n);
  std::vector<std::vector<std::size_t>> groups;
  for (std::size_t i = 0; i < n; ++i) {
    const std::size_t r = group_root(parent, i);
    if (slot[r] == n) {
      slot[r] = groups.size();
      groups.emplace_back();
    }
    groups[slot[r]].push_back(i);
  }
  for (const std::vector<std::size_t>& g : groups) {
    if (g.size() == 1) {
      out.push_back(rsolids[g[0]].shape);
      continue;
    }
    std::vector<TopoDS_Shape> operands;
    for (const std::size_t i : g) {
      operands.push_back(rsolids[i].shape);
    }
    const TopoDS_Shape merged =
        boolean_of(BooleanKind::Fuse, "the region's overlapping solids", operands);
    bool any = false;
    for (TopExp_Explorer ex(merged, TopAbs_SOLID); ex.More(); ex.Next()) {
      out.push_back(ex.Current());
      any = true;
    }
    if (!any) {
      throw std::runtime_error("the union of the region's overlapping solids has no solid");
    }
  }
  return out;
}

void OcctCtx::region_overlap(std::size_t h, std::size_t region, rust::Vec<double>& out) {
  try {
    const TopoDS_Shape& part = at(h);
    const TopoDS_Shape& reg = at(region);
    if (part.IsNull() || reg.IsNull()) {
      throw std::runtime_error("the part or the region is null");
    }
    BRep_Builder bb;
    TopoDS_Compound faces;
    bb.MakeCompound(faces);
    int nfaces = 0;
    for (TopExp_Explorer ex(part, TopAbs_FACE); ex.More(); ex.Next()) {
      bb.Add(faces, ex.Current());
      ++nfaces;
    }
    if (nfaces == 0) {
      throw std::runtime_error("the part has no faces");
    }
    const std::vector<RegionSolid> rsolids = load_region_solids(reg, "", REGION_TOL);
    // The area inside the region's UNION, solid by solid over solids that share no surface.
    const std::vector<TopoDS_Shape> solids = disjoint_region_solids(rsolids);
    double area = 0.0, error = 0.0;
    Bnd_Box box;
    for (const TopoDS_Shape& rsolid : solids) {
      // Non-destructive: `faces` are the part's own faces.
      SolidCommon common;
      {
        TopTools_ListOfShape objects, tools;
        objects.Append(faces);
        tools.Append(rsolid);
        common.SetArguments(objects);
        common.SetTools(tools);
      }
      common.SetNonDestructive(Standard_True);
      common.Build();
      if (!common.IsDone() || common.HasErrors()) {
        throw std::runtime_error(
            "the boolean overlap of the part surface with the region failed");
      }
      const TopoDS_Shape& res = common.Shape();
      if (res.IsNull()) {
        continue;
      }
      const Integral a = area_integral(res);
      if (!std::isfinite(a.value)) {
        throw std::runtime_error("the overlap area is not finite");
      }
      error += a.error;
      if (a.value > 0.0) {
        area += a.value;
        BRepBndLib::AddOptimal(res, box, Standard_False, Standard_False);
      }
    }
    out.push_back(area);
    out.push_back(error);
    if (area > 0.0 && !box.IsVoid()) {
      double x0, y0, z0, x1, y1, z1;
      box.Get(x0, y0, z0, x1, y1, z1);
      for (double v : {x0, y0, z0, x1, y1, z1}) {
        out.push_back(v);
      }
    } else {
      for (int i = 0; i < 6; ++i) {
        out.push_back(0.0);
      }
    }
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT region_overlap: ") + e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("region_overlap: ") + untagged(e));
  } catch (...) {
    throw std::runtime_error("OCCT region_overlap: unknown C++ exception");
  }
}

void OcctCtx::faces_in_region(std::size_t h, std::size_t region, rust::Vec<double>& out) {
  try {
    const TopoDS_Shape& shape = at(h);
    if (shape.IsNull()) {
      throw std::runtime_error("the shape is null");
    }
    std::vector<RegionSolid> rsolids = load_region_solids(at(region), "", REGION_TOL);
    TopTools_IndexedMapOfShape faces;
    TopExp::MapShapes(shape, TopAbs_FACE, faces);
    if (faces.Extent() == 0) {
      throw std::runtime_error("the shape has no faces");
    }
    for (Standard_Integer i = 1; i <= faces.Extent(); ++i) {
      const TopoDS_Face face = TopoDS::Face(faces(i));
      bool inside = false;
      for (RegionSolid& rs : rsolids) {
        if (face_inside_region(face, rs)) {
          inside = true;
          break;
        }
      }
      if (!inside) {
        continue;
      }
      const MassProperties measured = area_properties(face);
      const gp_XYZ& c = measured.centre;
      for (const double v : {static_cast<double>(i - 1), c.X(), c.Y(), c.Z(), measured.mass.value,
                             measured.mass.error}) {
        out.push_back(v);
      }
    }
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT faces_in_region: ") + e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("faces_in_region: ") + untagged(e));
  } catch (...) {
    throw std::runtime_error("OCCT faces_in_region: unknown C++ exception");
  }
}

// The curvature of solid `h`'s surface around the point `(x, y, z)` (a FEM stress peak that
// grows under refinement, W0802 guidance). Looks at the faces and edges within `reach` mm of
// the point (BRepExtrema_DistShapeShape to the point, after a bbox rejection) and appends
// [radius, sharp]:
//   radius — the smallest radius of curvature (1 / the largest |principal curvature|,
//            BRepLProp_SLProps at the point's projection onto the face) of a CURVED face
//            within reach; 0 when every face within reach is flat (or none is in reach);
//   sharp  — 1 when a SHARP RE-ENTRANT edge lies within reach: two distinct adjacent faces
//            whose outward normals at the edge point nearest to `(x, y, z)` are at least
//            REGION_TANGENT_ANGLE apart (not tangent, as `edge_is_smooth`) and whose material
//            angle exceeds 180° (the point a hair along n1 − n2 from the edge is IN the
//            solid — outside for a convex edge); else 0.
// An edge or face whose normals / curvature cannot be evaluated is skipped (this is advice,
// not a proof). Faces and edges are visited in TopExp map order (deterministic). Throws for
// a null or face-less shape, a non-finite point or a reach that is not finite and > 0.
void OcctCtx::surface_curvature_near(std::size_t h, double x, double y, double z, double reach,
                                     rust::Vec<double>& out) {
  try {
    const TopoDS_Shape& shape = at(h);
    if (shape.IsNull()) {
      throw std::runtime_error("the shape is null");
    }
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || !std::isfinite(reach) ||
        !(reach > 0.0)) {
      throw std::runtime_error("a non-finite point or a reach that is not > 0");
    }
    const gp_Pnt p(x, y, z);
    const TopoDS_Vertex vp = BRepBuilderAPI_MakeVertex(p).Vertex();
    // The nearest point of `s` to `p` when it lies within reach.
    auto near_point = [&](const TopoDS_Shape& s, gp_Pnt& q) -> bool {
      Bnd_Box box;
      add_box(s, box);
      box.Enlarge(reach);
      if (box.IsVoid() || box.IsOut(p)) {
        return false;
      }
      BRepExtrema_DistShapeShape dss(vp, s);
      if (!dss.IsDone() || dss.NbSolution() < 1 || !(dss.Value() <= reach)) {
        return false;
      }
      q = dss.PointOnShape2(1);
      return true;
    };

    TopTools_IndexedMapOfShape faces;
    TopExp::MapShapes(shape, TopAbs_FACE, faces);
    if (faces.Extent() == 0) {
      throw std::runtime_error("the shape has no faces");
    }
    double radius = 0.0;
    for (Standard_Integer i = 1; i <= faces.Extent(); ++i) {
      const TopoDS_Face face = TopoDS::Face(faces(i));
      BRepAdaptor_Surface surf(face, Standard_True);
      if (surf.GetType() == GeomAbs_Plane) {
        continue;
      }
      gp_Pnt q;
      if (!near_point(face, q)) {
        continue;
      }
      Handle(Geom_Surface) gs = BRep_Tool::Surface(face);
      if (gs.IsNull()) {
        continue;
      }
      ShapeAnalysis_Surface sas(gs);
      const gp_Pnt2d uv = sas.ValueOfUV(q, Precision::Confusion());
      BRepLProp_SLProps props(surf, uv.X(), uv.Y(), 2, Precision::Confusion());
      if (!props.IsCurvatureDefined()) {
        continue;
      }
      const double k = std::max(std::fabs(props.MinCurvature()), std::fabs(props.MaxCurvature()));
      if (std::isfinite(k) && k > 1e-9) {
        const double r = 1.0 / k;
        if (radius == 0.0 || r < radius) {
          radius = r;
        }
      }
    }

    bool sharp = false;
    TopTools_IndexedDataMapOfShapeListOfShape edge_faces;
    TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, edge_faces);
    for (Standard_Integer i = 1; i <= edge_faces.Extent() && !sharp; ++i) {
      const TopoDS_Edge edge = TopoDS::Edge(edge_faces.FindKey(i));
      const TopTools_ListOfShape& adj = edge_faces.FindFromIndex(i);
      if (BRep_Tool::Degenerated(edge) || adj.Extent() != 2) {
        continue;
      }
      const TopoDS_Face f1 = TopoDS::Face(adj.First());
      const TopoDS_Face f2 = TopoDS::Face(adj.Last());
      if (f1.IsSame(f2)) {
        continue;  // a seam
      }
      gp_Pnt q;
      if (!near_point(edge, q)) {
        continue;
      }
      Standard_Real first = 0.0, last = 0.0;
      if (BRep_Tool::Curve(edge, first, last).IsNull()) {
        continue;
      }
      BRepAdaptor_Curve curve(edge);
      gp_Pnt on;
      Standard_Real t = 0.0;
      ShapeAnalysis_Curve().Project(curve, q, Precision::Confusion(), on, t);
      if (!(last > first)) {
        continue;
      }
      const double frac = std::min(1.0, std::max(0.0, (t - first) / (last - first)));
      gp_Vec n1, n2;
      if (!face_normal_on_edge(edge, f1, frac, n1) || !face_normal_on_edge(edge, f2, frac, n2)) {
        continue;
      }
      if (n1.Angle(n2) < REGION_TANGENT_ANGLE) {
        continue;  // tangent: no corner
      }
      gp_Vec d = n1 - n2;
      if (!(d.Magnitude() > 1e-9)) {
        continue;
      }
      d.Normalize();
      const double eps = std::min(1e-2, 0.1 * reach);
      const gp_Pnt probe = on.Translated(d * eps);
      BRepClass3d_SolidClassifier cls(shape, probe, Precision::Confusion());
      if (cls.State() == TopAbs_IN) {
        sharp = true;
      }
    }
    out.push_back(radius);
    out.push_back(sharp ? 1.0 : 0.0);
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT surface_curvature_near: ") +
                             e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("surface_curvature_near: ") + untagged(e));
  } catch (...) {
    throw std::runtime_error("OCCT surface_curvature_near: unknown C++ exception");
  }
}

// Add every selected edge to the builder, reject a declined seed or a tangent-chain
// escape (naming the edges), build, and return a VALID solid — or throw with a diagnosis
// of the failure (the kernel's faulty chains / corners, else per-chain solo trials).
// Shared by the fillet and chamfer branches.
template <typename Builder>
static TopoDS_Shape build_round(Builder& mk, const TopoDS_Shape& solid,
                                const std::vector<TopoDS_Edge>& selected, double size) {
  for (const TopoDS_Edge& e : selected) {
    mk.Add(size, e);  // a chamfer's single-size Add is symmetric (same setback both faces)
  }
  // Add() SILENTLY declines a seed the kernel deems smooth; a selected edge missing from
  // every contour would otherwise be dropped from a "successful" result.
  std::vector<TopoDS_Edge> declined;
  for (const TopoDS_Edge& e : selected) {
    if (mk.Contour(e) == 0) {
      declined.push_back(e);
    }
  }
  if (!declined.empty()) {
    throw std::runtime_error(
        "E0483: the kernel declines " + std::to_string(declined.size()) +
        " selected edge(s) as too smooth to round (their faces meet almost tangentially): " +
        describe_edges(declined) + " — shrink the region to exclude them");
  }
  const std::vector<TopoDS_Edge> escaped = propagated_edges(mk, selected);
  if (!escaped.empty()) {
    // Where the chain LEAVES the region: an escaped edge touching a selected one (the
    // first in geometric order); else the first escaped edge.
    std::vector<TopoDS_Edge> exits;
    for (const TopoDS_Edge& e : escaped) {
      for (const TopoDS_Edge& s : selected) {
        if (edges_share_vertex(e, s)) {
          exits.push_back(e);
          break;
        }
      }
    }
    const std::vector<EdgeDiag> first = sorted_diags(exits.empty() ? escaped : exits);
    throw std::runtime_error(
        "E0483: the round would propagate along a tangent chain to " +
        std::to_string(escaped.size()) + " edge(s) outside the region — the chain leaves "
        "the region at the edge " + first.front().text + "; outside: " +
        describe_edges(escaped) + "; selected: " + describe_edges(selected) +
        " — enlarge the region to cover the whole tangent chain (the kernel rounds a "
        "tangent chain as a whole; it cannot stop part-way along it)");
  }
  std::string failure;
  try {
    mk.Build();
    if (!mk.IsDone()) {
      failure = "the kernel operation did not converge";
    }
  } catch (const Standard_Failure& e) {
    failure = std::string("the kernel failed: ") + e.GetMessageString();
  }
  TopoDS_Shape result;
  if (failure.empty()) {
    result = mk.Shape();
    if (result.IsNull()) {
      failure = "the operation produced a null shape";
    } else if (!TopExp_Explorer(result, TopAbs_SOLID).More()) {
      failure = "the operation produced no solid";
    } else if (!BRepCheck_Analyzer(result).IsValid()) {
      // No silent garbage: the result must ALWAYS be a valid B-rep.
      failure = "the operation produced an invalid solid";
    }
  }
  if (!failure.empty()) {
    std::string detail = kernel_fault_detail(mk);
    if (detail.empty()) {
      detail = solo_chain_detail(solid, mk, selected, size);
    }
    throw std::runtime_error(failure + detail);
  }
  return result;
}

std::size_t OcctCtx::round_in(std::size_t h, std::size_t region, double size,
                              bool chamfer) {
  std::lock_guard<std::mutex> blend_guard(blend_mutex());  // ChFi3d is not re-entrant
  const std::string op = chamfer ? "chamfer_in" : "fillet_in";
  // The selected-edge count + list, kept outside the try so every failure names them.
  std::size_t nsel = 0;
  std::string sel_desc;
  try {
    if (!std::isfinite(size) || size <= 0.0) {
      throw std::runtime_error("the size must be positive and finite");
    }
    const TopoDS_Shape& reg = at(region);
    if (at(h).IsNull() || reg.IsNull()) {
      throw std::runtime_error("the solid or the region is null");
    }
    const TopoDS_Shape solid = private_operand(at(h), op.c_str());
    const std::vector<TopoDS_Edge> selected = select_edges_in_region(solid, reg);
    nsel = selected.size();
    if (selected.empty()) {
      // Coded for the Rust wrapper (lifted into GeometryError.code) — never a silent
      // no-op round. The message is COMPLETE (the wrapper only prefixes the op): the
      // rule, plus the sharp edges that poke out of the region (a second, diagnostic-only
      // pass — the empty case is already an error).
      std::vector<TopoDS_Edge> partial;
      select_edges_in_region(solid, reg, &partial);
      std::string near = partial.empty()
                             ? "; no sharp edge of the solid even touches the region"
                             : "; " + std::to_string(partial.size()) +
                                   " sharp edge(s) cross the region's boundary (partly "
                                   "inside): " + describe_edges(partial);
      throw std::runtime_error(
          "E0483: the region selects no edges of the solid — an edge is selected only if it "
          "lies ENTIRELY inside-or-on the region and is a sharp edge between two faces; "
          "enlarge or move the region so it fully encloses the edges to round" + near);
    }
    sel_desc = " " + describe_edges(selected);
    // A round over an INVALID input cannot be trusted; say so distinctly rather than
    // blaming the radius.
    if (!BRepCheck_Analyzer(solid).IsValid()) {
      throw std::runtime_error(
          "the input solid is not a valid B-rep (BRepCheck), so it cannot be rounded "
          "reliably");
    }
    // build_round guarantees a non-null, VALID result containing a solid.
    TopoDS_Shape result;
    FaceHist hist;
    if (chamfer) {
      BRepFilletAPI_MakeChamfer mk(solid);
      result = build_round(mk, solid, selected, size);
      hist = builder_faces(mk, result, {{h, solid}});
    } else {
      BRepFilletAPI_MakeFillet mk(solid);
      result = build_round(mk, solid, selected, size);
      hist = builder_faces(mk, result, {{h, solid}});
    }
    return push(result, std::move(hist));
  } catch (const Standard_Failure& e) {
    throw std::runtime_error("OCCT " + op + " on " + std::to_string(nsel) +
                             " selected edge(s)" + sel_desc + ": " + e.GetMessageString());
  } catch (const std::exception& e) {
    const std::string msg = e.what();
    if (msg.rfind("E0483:", 0) == 0) {
      throw;  // keep the leading code tag intact for the Rust wrapper
    }
    throw std::runtime_error(op + " on " + std::to_string(nsel) + " selected edge(s)" +
                             sel_desc + ": " + msg);
  } catch (...) {
    throw std::runtime_error("OCCT " + op + ": unknown C++ exception");
  }
}

// ---------------------------------------------------------------------------
// SECTION views (`datum draw --section`).
//
// The kept half of the part is built per SOLID (booleans with a compound operand are
// BOP-hostile in this codebase): a solid wholly on the kept side is kept unchanged, one
// wholly on the removed side is dropped, and a straddling one is Commoned with a
// half-space box (non-destructive, serial — the input arena shape is never mutated and
// the result does not depend on thread scheduling). The CUT faces are the box face on
// the plane as the boolean history reports it in each result (filtered to faces present
// in the result and lying on the plane). Their boundary loops are tessellated with a
// deflection bound, endpoints snapped to the exact vertex points so loops close
// bit-exactly, in wire orientation.
// ---------------------------------------------------------------------------

static const double SECTION_DEFLECTION = 0.01;  // mm — max chord error of a cut-face loop
static const int SECTION_MAX_POINTS = 2048;     // per edge — the tessellation work cap
static const double SECTION_PLANE_TOL = 1e-6;   // mm — "lies on the plane"

// A tight, geometry-only bounding box (no triangulation, no tolerance inflation), so a
// mesh cached on the shape by an earlier op can never change the classification.
static void tight_box(const TopoDS_Shape& s, double lo[3], double hi[3]) {
  Bnd_Box b;
  BRepBndLib::AddOptimal(s, b, Standard_False, Standard_False);
  if (b.IsVoid()) {
    throw std::runtime_error("a solid has an empty bounding box");
  }
  b.Get(lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]);
}

// A face's trimmed extent must lie within the plane tolerance even at its extremes.
static bool face_extent_on_plane(const TopoDS_Face& face, std::size_t axis, double offset) {
  Bnd_Box b;
  BRepBndLib::AddOptimal(face, b, Standard_False, Standard_False);
  if (b.IsVoid()) {
    return false;
  }
  double lo[3], hi[3];
  b.Get(lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]);
  return std::abs(lo[axis] - offset) <= SECTION_PLANE_TOL &&
         std::abs(hi[axis] - offset) <= SECTION_PLANE_TOL;
}

static bool face_on_plane(const TopoDS_Face& face, std::size_t axis, double offset) {
  BRepAdaptor_Surface surface(face, Standard_False);
  return surface.GetType() == GeomAbs_Plane && face_extent_on_plane(face, axis, offset);
}

// The cutter follows the boundary of a straight prism. Comparing both Boolean
// differences catches blind features, internal cavities and undercuts even when
// the top and bottom faces have identical outlines.
static bool laser_difference_empty(const TopoDS_Shape& a, const TopoDS_Shape& b) {
  return !TopExp_Explorer(boolean_of(BooleanKind::Cut, "laser outline", {a, b}), TopAbs_SOLID).More();
}

// Each vertex carries the DXF bulge of its outgoing segment. Circular edges
// are split into at most half circles, including periodic single-edge holes.
static void laser_wire(const TopoDS_Wire& wire, double index, rust::Vec<double>& data) {
  if (!BRep_Tool::IsClosed(wire)) throw std::runtime_error("open laser boundary");
  int count = 0;
  auto vertex = [&](const gp_Pnt& p, double bulge) {
    data.push_back(index);
    data.push_back(p.X());
    data.push_back(p.Y());
    data.push_back(bulge);
  };
  for (BRepTools_WireExplorer ex(wire); ex.More(); ex.Next()) {
    ++count;
    const auto& edge = ex.Current();
    BRepAdaptor_Curve curve(edge);
    double a = curve.FirstParameter(), b = curve.LastParameter();
    bool reverse = edge.Orientation() == TopAbs_REVERSED;
    if (reverse) std::swap(a, b);
    if (curve.GetType() == GeomAbs_Line) {
      vertex(curve.Value(a), 0);
    } else if (curve.GetType() == GeomAbs_Circle) {
      int n = std::max(1, int(std::ceil(std::abs(b-a) / M_PI)));
      double delta = (b-a) / n;
      double sign = curve.Circle().Axis().Direction().Z() > 0 ? 1 : -1;
      for (int i = 0; i < n; ++i) vertex(curve.Value(a + i*delta), std::tan(sign*delta/4));
    } else {
      GCPnts_QuasiUniformDeflection sample(curve, 0.001);
      if (!sample.IsDone() || sample.NbPoints() < 2)
        throw std::runtime_error("could not approximate a laser boundary curve");
      for (int i = 1; i < sample.NbPoints(); ++i)
        vertex(sample.Value(reverse ? sample.NbPoints()+1-i : i), 0);
    }
  }
  int expected = 0;
  for (TopExp_Explorer ex(wire, TopAbs_EDGE); ex.More(); ex.Next()) ++expected;
  if (!count || count != expected) throw std::runtime_error("disconnected laser boundary");
}

rust::Vec<double> OcctCtx::laser_profile(std::size_t h) {
  try {
    const auto& shape = at(h);
    TopExp_Explorer solids(shape, TopAbs_SOLID);
    if (!solids.More()) throw std::runtime_error("laser cutting requires a solid plate");
    solids.Next();
    if (solids.More()) throw std::runtime_error("laser cutting requires one plate per part");
    ShapeUpgrade_UnifySameDomain unify(BRepBuilderAPI_Copy(shape).Shape(), true, true, false);
    unify.Build();
    const auto& solid = unify.Shape();
    double lo[3], hi[3];
    tight_box(solid, lo, hi);
    TopoDS_Face top, bottom;
    for (TopExp_Explorer ex(solid, TopAbs_FACE); ex.More(); ex.Next()) {
      auto f = TopoDS::Face(ex.Current());
      // An end of a thickened surface patch can be flat even when OCCT
      // represents it as a spline or an offset surface.
      if (face_extent_on_plane(f, 2, lo[2])) bottom = f;
      if (!face_extent_on_plane(f, 2, hi[2])) continue;
      if (!top.IsNull()) throw std::runtime_error("multiple disjoint top faces on a laser plate");
      top = f;
    }
    if (top.IsNull() || bottom.IsNull())
      throw std::runtime_error("laser plate needs flat ends normal to print_up");
    // Tight boxes of splines can include a kernel tolerance. Use the actual
    // endpoints for the stock measurement and verify the whole prism below.
    TopExp_Explorer upper(top, TopAbs_VERTEX), lower(bottom, TopAbs_VERTEX);
    if (!upper.More() || !lower.More()) throw std::runtime_error("laser plate has no end vertices");
    const double thickness = BRep_Tool::Pnt(TopoDS::Vertex(upper.Current())).Z()
                           - BRep_Tool::Pnt(TopoDS::Vertex(lower.Current())).Z();
    BRepPrimAPI_MakePrism prism(top, gp_Vec(0, 0, -thickness), true);
    if (!prism.IsDone() || !laser_difference_empty(solid, prism.Shape()) ||
        !laser_difference_empty(prism.Shape(), solid))
      throw std::runtime_error("laser plate must have constant thickness and only through cuts");
    auto outer = BRepTools::OuterWire(top);
    if (outer.IsNull()) throw std::runtime_error("laser plate has no outline");
    rust::Vec<double> data;
    data.push_back(thickness);
    int index = 0;
    for (TopExp_Explorer ex(top, TopAbs_WIRE); ex.More(); ex.Next()) {
      auto w = TopoDS::Wire(ex.Current());
      if (!w.IsSame(outer)) laser_wire(w, index++, data);
    }
    laser_wire(outer, index, data);
    return data;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("laser profile: ") + e.GetMessageString());
  }
}

// Tessellate one boundary edge of a cut face into `out` as [fi, a.xyz, b.xyz] segments,
// in the edge's orientation within the face. Throws if the edge cannot be tessellated
// (an open loop would hatch empty space — never skipped silently).
static void emit_section_edge(const TopoDS_Edge& edge, double fi, rust::Vec<double>& out) {
  if (BRep_Tool::Degenerated(edge)) {
    return;
  }
  BRepAdaptor_Curve c(edge);
  std::vector<gp_Pnt> pts;
  if (c.GetType() == GeomAbs_Line) {
    pts.push_back(c.Value(c.FirstParameter()));
    pts.push_back(c.Value(c.LastParameter()));
  } else {
    GCPnts_QuasiUniformDeflection qd(c, SECTION_DEFLECTION);
    if (qd.IsDone() && qd.NbPoints() >= 2 && qd.NbPoints() <= SECTION_MAX_POINTS) {
      for (Standard_Integer i = 1; i <= qd.NbPoints(); ++i) {
        pts.push_back(qd.Value(i));
      }
    } else {
      GCPnts_UniformAbscissa ua(c, SECTION_MAX_POINTS);
      if (!ua.IsDone() || ua.NbPoints() < 2) {
        throw std::runtime_error("a cut-face boundary edge could not be tessellated");
      }
      for (Standard_Integer i = 1; i <= ua.NbPoints(); ++i) {
        pts.push_back(c.Value(ua.Parameter(i)));
      }
    }
  }
  // Snap the ends to the exact vertex points (FORWARD vertex = first parameter) so two
  // edges sharing a vertex emit bit-identical endpoints and every loop closes.
  const TopoDS_Vertex v1 = TopExp::FirstVertex(edge, Standard_False);
  const TopoDS_Vertex v2 = TopExp::LastVertex(edge, Standard_False);
  if (!v1.IsNull()) {
    pts.front() = BRep_Tool::Pnt(v1);
  }
  if (!v2.IsNull()) {
    pts.back() = BRep_Tool::Pnt(v2);
  }
  if (edge.Orientation() == TopAbs_REVERSED) {
    std::reverse(pts.begin(), pts.end());
  }
  for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
    const gp_Pnt& a = pts[i];
    const gp_Pnt& b = pts[i + 1];
    out.push_back(fi);
    out.push_back(a.X());
    out.push_back(a.Y());
    out.push_back(a.Z());
    out.push_back(b.X());
    out.push_back(b.Y());
    out.push_back(b.Z());
  }
}

std::size_t OcctCtx::section(std::size_t h, std::size_t axis, double offset,
                             bool keep_above, rust::Vec<double>& out_faces) {
  try {
    if (axis > 2) {
      throw std::runtime_error("the section axis must be 0 (X), 1 (Y) or 2 (Z)");
    }
    if (!std::isfinite(offset)) {
      throw std::runtime_error("the section offset must be finite");
    }
    const TopoDS_Shape& shape = at(h);
    if (shape.IsNull()) {
      throw std::runtime_error("the shape to section is null");
    }
    // A plane lying ON a planar face of the part is an ambiguous cut (is that face cut
    // material or an existing boundary?) — refuse it loudly rather than guess.
    for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
      if (face_on_plane(TopoDS::Face(ex.Current()), axis, offset)) {
        throw std::runtime_error(
            "E0484: the section plane coincides with a planar face of the part — move it "
            "slightly off the face (e.g. by 0.01mm)");
      }
    }
    std::vector<TopoDS_Shape> solids;
    for (TopExp_Explorer ex(shape, TopAbs_SOLID); ex.More(); ex.Next()) {
      solids.push_back(ex.Current());
    }
    if (solids.empty()) {
      throw std::runtime_error("E0484: the part has no solid to section");
    }
    // The half-space box: the whole part's tight bbox grown by a margin, cut at the
    // plane on the kept side.
    double lo[3], hi[3];
    tight_box(shape, lo, hi);
    const double dx = hi[0] - lo[0], dy = hi[1] - lo[1], dz = hi[2] - lo[2];
    const double margin = 1.0 + 0.01 * std::sqrt(dx * dx + dy * dy + dz * dz);
    double b0[3], b1[3];
    for (int k = 0; k < 3; ++k) {
      b0[k] = lo[k] - margin;
      b1[k] = hi[k] + margin;
    }
    if (keep_above) {
      b0[axis] = offset;
    } else {
      b1[axis] = offset;
    }
    if (!(b1[axis] - b0[axis] > 1e-9)) {
      throw std::runtime_error("E0484: the section plane leaves no material on the kept side");
    }
    const TopoDS_Shape halfspace =
        BRepPrimAPI_MakeBox(gp_Pnt(b0[0], b0[1], b0[2]), gp_Pnt(b1[0], b1[1], b1[2])).Shape();
    TopoDS_Face cap;
    for (TopExp_Explorer ex(halfspace, TopAbs_FACE); ex.More(); ex.Next()) {
      const TopoDS_Face f = TopoDS::Face(ex.Current());
      if (face_on_plane(f, axis, offset)) {
        cap = f;
        break;
      }
    }
    if (cap.IsNull()) {
      throw std::runtime_error("internal: the half-space box has no face on the plane");
    }

    BRep_Builder builder;
    TopoDS_Compound kept;
    builder.MakeCompound(kept);
    std::size_t nkept = 0;
    std::vector<TopoDS_Face> cut_faces;
    for (const TopoDS_Shape& solid : solids) {
      double slo[3], shi[3];
      tight_box(solid, slo, shi);
      const bool kept_whole = keep_above ? (slo[axis] >= offset + SECTION_PLANE_TOL)
                                         : (shi[axis] <= offset - SECTION_PLANE_TOL);
      const bool dropped = keep_above ? (shi[axis] <= offset + SECTION_PLANE_TOL)
                                      : (slo[axis] >= offset - SECTION_PLANE_TOL);
      if (kept_whole) {
        builder.Add(kept, solid);
        ++nkept;
        continue;
      }
      if (dropped) {
        continue;
      }
      // `boolean_of`'s steps, spelled out: the cut faces are read from the operation's history.
      const std::vector<TopoDS_Shape> operands{solid, halfspace};
      LineSearch lines(imprint_crossings(operands));
      SharedByTwo shared(lines);
      std::unique_ptr<SolidBoolean> made;
      std::exception_ptr first;
      for (std::exception_ptr wrong; made == nullptr || wrong != nullptr;) {
        made = boolean_made(BooleanKind::Common, "section", operands, lines, nullptr);
        wrong = what_is_wrong(BooleanKind::Common, "section", *made, lines, &shared);
        first = first != nullptr ? first : wrong;
        if (wrong != nullptr && (!t_draw_lines || !lines.draw())) {
          std::rethrow_exception(first);
        }
      }
      const auto on_plane = [&](const TopoDS_Shape& face) {
        return face.ShapeType() == TopAbs_FACE && face_on_plane(TopoDS::Face(face), axis, offset);
      };
      TopoDS_Shape res = made->Shape();
      TopTools_IndexedMapOfShape res_faces;
      if (lines.drawn()) {
        // The edges that were drawn are no part of the section. Without them its faces have no history: they
        // are those on the plane, unless the part has one there itself.
        for (TopExp_Explorer ex(solid, TopAbs_FACE); ex.More(); ex.Next()) {
          if (on_plane(ex.Current())) {
            std::rethrow_exception(first);
          }
        }
        res = lines.without_lines(*made, res);
        TopExp::MapShapes(res, TopAbs_FACE, res_faces);
        for (int k = 1; k <= res_faces.Extent(); ++k) {
          if (on_plane(res_faces(k))) {
            cut_faces.push_back(TopoDS::Face(res_faces(k)));
          }
        }
      } else {
        TopExp::MapShapes(res, TopAbs_FACE, res_faces);
        for (TopTools_ListOfShape::Iterator it(made->Modified(cap)); it.More(); it.Next()) {
          if (res_faces.Contains(it.Value()) && on_plane(it.Value())) {
            cut_faces.push_back(TopoDS::Face(it.Value()));
          }
        }
      }
      for (TopExp_Explorer ex(res, TopAbs_SOLID); ex.More(); ex.Next()) {
        builder.Add(kept, ex.Current());
        ++nkept;
      }
    }
    if (cut_faces.empty() || nkept == 0) {
      throw std::runtime_error(
          "E0484: the section plane cuts no material (it misses every solid of the part, "
          "or passes through a gap between bodies)");
    }
    for (std::size_t fi = 0; fi < cut_faces.size(); ++fi) {
      for (TopExp_Explorer ex(cut_faces[fi], TopAbs_EDGE); ex.More(); ex.Next()) {
        emit_section_edge(TopoDS::Edge(ex.Current()), static_cast<double>(fi), out_faces);
      }
    }
    return push(kept);
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT section: ") + e.GetMessageString());
  } catch (const std::exception& e) {
    const std::string msg = e.what();
    if (msg.rfind("E0484:", 0) == 0) {
      throw;  // keep the leading code tag intact for the Rust wrapper
    }
    throw std::runtime_error(std::string("section: ") + msg);
  } catch (...) {
    throw std::runtime_error("OCCT section: unknown C++ exception");
  }
}

bool OcctCtx::section_plane_on_face(std::size_t h, std::size_t axis, double offset) {
  try {
    if (axis > 2) {
      throw std::runtime_error("the section axis must be 0 (X), 1 (Y) or 2 (Z)");
    }
    if (!std::isfinite(offset)) {
      throw std::runtime_error("the section offset must be finite");
    }
    const TopoDS_Shape& shape = at(h);
    if (shape.IsNull()) {
      throw std::runtime_error("the shape to probe is null");
    }
    // The SAME test `section` refuses with (face_on_plane), so a plane this probe calls
    // off-face is never refused by `section` as on-face.
    for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
      if (face_on_plane(TopoDS::Face(ex.Current()), axis, offset)) {
        return true;
      }
    }
    return false;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT section_plane_on_face: ") +
                             e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("section_plane_on_face: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT section_plane_on_face: unknown C++ exception");
  }
}

// BRepOffsetAPI_MakePipeShell approximates every swept surface (a B-spline within
// `ErrorOnSurface()` of the exact sweep: ~1.5e-5 mm on an M6 thread ridge, ~2.9e-5 on M12)
// but leaves the faces at the default 1e-7 — it widens only their edges. Geometry built to
// coincide with the exact sweep (a countersink whose top circle lies on a ridge's inner
// helical face) then sits up to that far off a face claiming 1e-7: the General Fuse finds
// dozens of micro-crossings instead of one coincidence and drops whole operands (a ridge
// fused with that cone measured 0 mm³ — binary or n-ary alike). So every swept solid
// declares its real accuracy on its curved faces and their edges and vertices: the booleans
// then treat the circle as lying ON the face, as built. Tolerances are only ever RAISED
// (LimitTolerance with no upper bound), so vertex >= edge >= face stays true.
//
// `fitted_only`: a sweep that also has exact walls (a segment path's prisms and solids of
// revolution) declares it on the B-spline walls alone.
static void declare_pipe_error(const TopoDS_Shape& s, double err, bool fitted_only = false) {
  if (!(err > 0.0) || !std::isfinite(err)) {
    return;
  }
  ShapeFix_ShapeTolerance fix;
  for (TopExp_Explorer ex(s, TopAbs_FACE); ex.More(); ex.Next()) {
    const GeomAbs_SurfaceType type =
        BRepAdaptor_Surface(TopoDS::Face(ex.Current()), Standard_False).GetType();
    if (fitted_only ? type == GeomAbs_BSplineSurface : type != GeomAbs_Plane) {
      fix.LimitTolerance(ex.Current(), err);
    }
  }
}

// The exact helical sweep of a `sweep(profile, helix_path(...))` (defined with the
// point-path stretch helpers it shares).
static TopoDS_Shape helix_sweep(const TopoDS_Face& face, double radius, double pitch,
                                double turns);

std::size_t OcctCtx::sweep(std::size_t h, std::size_t kind, double radius,
                           double angle, double pitch, double turns,
                           rust::Slice<const double> path_pts) {
  try {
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
    const TopoDS_Wire profile_wire = TopoDS::Wire(wexp.Current());
    if (kind == 0) {
      // ARC: a circular arc of `radius` swept through `angle` (rad) in the X-Z plane,
      // origin -> (r(1-cos a), 0, r sin a), centre (radius, 0, 0). Build it from three
      // points (start, mid, end) — robust and exactly on the circle. A true arc spine
      // sweeps a true torus segment; a polyline spine would mis-measure on its kinks.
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
      BRepBuilderAPI_MakeWire wire(mke.Edge());
      if (!wire.IsDone()) {
        throw std::runtime_error("sweep: could not build the path wire");
      }
      // The arc starts tangent to +Z, so the z = 0 profile is already its normal section.
      // SetMode(IsFrenet) gives a smooth frame that tracks the curve (a circular spine
      // sweeps a true torus segment). MakeSolid caps the ends into a solid. REQUIRE
      // IsDone() at every stage — a self-intersecting sweep (a bend tighter than the
      // section) fails here, never a half-built shape.
      BRepOffsetAPI_MakePipeShell mk(wire.Wire());
      mk.SetMode(/*IsFrenet=*/Standard_True);
      mk.Add(profile_wire);
      mk.Build();
      if (!mk.IsDone()) {
        throw std::runtime_error(
            "sweep: the pipe operation failed (the path likely bends tighter than the "
            "section)");
      }
      const double err = mk.ErrorOnSurface();
      if (!mk.MakeSolid()) {
        throw std::runtime_error("sweep: could not cap the swept shell into a solid");
      }
      TopoDS_Shape solid = mk.Shape();
      if (solid.IsNull()) {
        throw std::runtime_error("sweep: produced a null solid");
      }
      declare_pipe_error(solid, err);
      return push(solid, FaceHist::made());
    }
    // HELIX: about the axis through (-radius, 0, 0) parallel to +Z, starting at the
    // origin, rising `pitch` per turn for `turns` turns — see `helix_sweep`. (The previous
    // spine — a B-spline through samples, swept in a Frenet frame with the z = 0 profile
    // left lying in the plane the helix starts along — collapsed the section into a flat
    // ribbon: a "spring" of 6 % of its volume.)
    if (!std::isfinite(radius) || radius <= 0.0 || !std::isfinite(pitch) || pitch <= 0.0 ||
        !std::isfinite(turns) || turns <= 0.0) {
      throw std::runtime_error("degenerate helix parameters");
    }
    if (path_pts.size() < 6 || (path_pts.size() % 3) != 0) {
      throw std::runtime_error("sweep: path needs at least two (x, y, z) points");
    }
    // The section must stay off the axis (local x > -radius) and be shorter along the
    // axis than one pitch (else turn k meets turn k + 1): both make a self-intersecting
    // solid that a later boolean would choke on.
    Bnd_Box pb;
    BRepBndLib::AddOptimal(face, pb, /*useTriangulation=*/Standard_False,
                           /*useShapeTolerance=*/Standard_False);
    if (pb.IsVoid()) {
      throw std::runtime_error("the profile has no extent");
    }
    double px0, py0, pz0, px1, py1, pz1;
    pb.Get(px0, py0, pz0, px1, py1, pz1);
    if (!(radius + px0 > 1e-6)) {
      throw std::runtime_error(
          "the profile reaches the helix axis (its local x must stay above "
          "-radius: local +X points radially outward from the axis)");
    }
    if (!(py1 - py0 < pitch - 1e-6)) {
      throw std::runtime_error(
          "the profile is taller along the helix axis (its local y extent) than "
          "the pitch, so each turn would run into the next — reduce the profile or raise "
          "the pitch");
    }
    return push(helix_sweep(TopoDS::Face(face), radius, pitch, turns), FaceHist::made());
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT sweep: ") + e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("sweep: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT sweep: unknown C++ exception");
  }
}

// ---- point_path sweep (W3): a closed profile along a smooth spine through points, kept
// upright relative to an `up` field (fixed or per point) — never a Frenet frame ---------

static const int PP_STATIONS_PER_SPAN = 32;      // spine samples per B-spline span
static const int PP_MIN_STATIONS = 512;          // ... at least
static const int PP_MAX_STATIONS = 1 << 18;      // ... at most (bounds the check work)
static const int PP_GUIDE_PER_SPAN = 8;          // auxiliary-spine samples per span
static const int PP_GUIDE_MIN = 64;              // ... at least
static const int PP_GUIDE_MAX = 1 << 16;         // ... at most
static const double PP_MIN_SPACING = 1e-4;       // mm — closer consecutive points coincide
static const double PP_UP_MIN_SIN = 0.017452406; // sin(1 deg): the path may not run along `up`
static const double PP_PIECE_TURN = 1.5;         // rad (< pi/2) — tangent turning per stretch
static const double PP_PIECE_SPANS = 64.0;       // spine spans per stretch, at most
static const double PP_TOUCH_TOL = 1e-6;         // mm — non-adjacent pieces this close meet
static const int PP_PROFILE_CURVE_SAMPLES = 33;  // samples per curved profile edge

// One sample of the spine: parameter, point, first and second derivative, and the
// section frame there (T = unit tangent, U = `up` with its tangential part removed, X = U x T).
struct SpineStation {
  double u;
  gp_Pnt p;
  gp_Vec d1;
  gp_Vec d2;
  gp_Dir T, U, X;
};

static std::string pp_point(const gp_Pnt& p) {
  char buf[96];
  std::snprintf(buf, sizeof(buf), "(%.3f, %.3f, %.3f)", p.X(), p.Y(), p.Z());
  return std::string(buf);
}

// The station of `curve` at parameter `u` with the `up` in force there.
static SpineStation upright_station(const Handle(Geom_BSplineCurve)& curve, double u, gp_Vec up) {
  SpineStation s;
  s.u = u;
  curve->D2(s.u, s.p, s.d1, s.d2);
  const double m = s.d1.Magnitude();
  if (!(m > 1e-12)) {
    throw std::runtime_error("the spine has a cusp (zero tangent) near " + pp_point(s.p));
  }
  s.T = gp_Dir(s.d1);
  const double um = up.Magnitude();
  if (!(um > 0.5)) {
    throw std::runtime_error("the `up` directions turn too fast near " + pp_point(s.p));
  }
  up /= um;
  // The frame is (tangent, up): it degenerates where the path runs along `up`.
  const gp_Vec uperp = up - gp_Vec(s.T) * up.Dot(gp_Vec(s.T));
  if (uperp.Magnitude() < PP_UP_MIN_SIN) {
    throw std::runtime_error("the path runs parallel to `up` near " + pp_point(s.p) +
                             "; give an `up` the path never runs along there");
  }
  s.U = gp_Dir(uperp);
  s.X = s.U.Crossed(s.T);
  return s;
}

// The `up` FIELD along the spine parameter: one fixed direction, or one direction per path
// point blended between points by a non-uniform Catmull-Rom (cubic Hermite) on the
// spine's own point parameters — C1-smooth, exact at every point, periodic for a loop.
struct UpField {
  bool fixed = true;
  bool closed = false;
  gp_Vec up;                    // the fixed direction (unit)
  std::vector<gp_Vec> ups;      // per point (unit), size n
  std::vector<double> params;   // spine parameter of each point (closed: + the closure)

  gp_Vec value(std::size_t i) const { return ups[i % ups.size()]; }

  // Parameter of point index i, extended past both ends of a loop by its period.
  double param(long i) const {
    const long n = static_cast<long>(ups.size());
    if (!closed) {
      return params[static_cast<std::size_t>(std::min(std::max(i, 0L), n - 1))];
    }
    const double period = params[static_cast<std::size_t>(n)] - params[0];
    long k = i % n;
    long wraps = i / n;
    if (k < 0) {
      k += n;
      wraps -= 1;
    }
    return params[static_cast<std::size_t>(k)] + static_cast<double>(wraps) * period;
  }

  gp_Vec value_at(long i) const {
    const long n = static_cast<long>(ups.size());
    if (!closed) {
      return ups[static_cast<std::size_t>(std::min(std::max(i, 0L), n - 1))];
    }
    return ups[static_cast<std::size_t>(((i % n) + n) % n)];
  }

  // The Catmull-Rom tangent at point i.
  gp_Vec slope(long i) const {
    const long n = static_cast<long>(ups.size());
    long a = i - 1, b = i + 1;
    if (!closed) {
      a = std::max(a, 0L);
      b = std::min(b, n - 1);
    }
    const double dt = param(b) - param(a);
    return dt > 0.0 ? (value_at(b) - value_at(a)) / dt : gp_Vec(0.0, 0.0, 0.0);
  }

  gp_Vec at(double u) const {
    if (fixed) {
      return up;
    }
    const long n = static_cast<long>(ups.size());
    const long segs = closed ? n : n - 1;
    // The segment [i, i+1] holding u (u is within the spine's own parameter range).
    long i = 0;
    {
      const double* first = params.data();
      const double* last = params.data() + segs;  // params[segs] = end of the last segment
      const double* it = std::upper_bound(first, last + 1, u);
      i = static_cast<long>(it - first) - 1;
      i = std::min(std::max(i, 0L), segs - 1);
    }
    const double t0 = param(i), t1 = param(i + 1);
    const double h = t1 - t0;
    const double s = h > 0.0 ? std::min(std::max((u - t0) / h, 0.0), 1.0) : 0.0;
    const double s2 = s * s, s3 = s2 * s;
    return value_at(i) * (2 * s3 - 3 * s2 + 1) + slope(i) * (h * (s3 - 2 * s2 + s)) +
           value_at(i + 1) * (-2 * s3 + 3 * s2) + slope(i + 1) * (h * (s3 - s2));
  }
};

// The profile's boundary points in its own (x, y) section frame: every vertex of a straight
// edge, and PP_PROFILE_CURVE_SAMPLES points along a curved one. A linear function over the
// section (the fold test below) is extreme on these: exactly on a polygon, and along the
// section's own axes (every bend of a segment path) also on circles and ellipses, whose points
// furthest out that way are added; else to the sag between two samples.
static std::vector<gp_XY> profile_boundary_points(const TopoDS_Face& face) {
  std::vector<gp_XY> out;
  for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next()) {
    const TopoDS_Edge e = TopoDS::Edge(ex.Current());
    if (BRep_Tool::Degenerated(e)) {
      continue;
    }
    BRepAdaptor_Curve c(e);
    const double a = c.FirstParameter();
    const double b = c.LastParameter();
    const int n = c.GetType() == GeomAbs_Line ? 2 : PP_PROFILE_CURVE_SAMPLES;
    for (int k = 0; k < n; ++k) {
      const gp_Pnt p = c.Value(a + (b - a) * static_cast<double>(k) / static_cast<double>(n - 1));
      out.push_back(gp_XY(p.X(), p.Y()));
    }
    gp_Vec major, minor;  // the curve is centre + cos(u) major + sin(u) minor
    if (c.GetType() == GeomAbs_Circle) {
      const gp_Circ e = c.Circle();
      major = gp_Vec(e.XAxis().Direction()) * e.Radius();
      minor = gp_Vec(e.YAxis().Direction()) * e.Radius();
    } else if (c.GetType() == GeomAbs_Ellipse) {
      const gp_Elips e = c.Ellipse();
      major = gp_Vec(e.XAxis().Direction()) * e.MajorRadius();
      minor = gp_Vec(e.YAxis().Direction()) * e.MinorRadius();
    } else {
      continue;
    }
    for (const double u : {std::atan2(minor.X(), major.X()), std::atan2(minor.Y(), major.Y())}) {
      for (int half = 0; half < 2; ++half) {
        const double at = a + std::fmod(std::fmod(u + half * M_PI - a, 2.0 * M_PI) + 2.0 * M_PI, 2.0 * M_PI);
        if (at <= b) {
          const gp_Pnt p = c.Value(at);
          out.push_back(gp_XY(p.X(), p.Y()));
        }
      }
    }
  }
  return out;
}

// Interpolate a C2 cubic B-spline through `pts` at the given parameters (closed: periodic,
// `params` has one more entry — the closure parameter of the first point again). `d0`, `d1`:
// the derivatives at both ends of an open one, instead of the interpolant's own.
static Handle(Geom_BSplineCurve) interpolate_through(const std::vector<gp_Pnt>& pts,
                                                    const std::vector<double>& params,
                                                    bool closed, const gp_Vec* d0 = nullptr,
                                                    const gp_Vec* d1 = nullptr) {
  Handle(TColgp_HArray1OfPnt) hp =
      new TColgp_HArray1OfPnt(1, static_cast<Standard_Integer>(pts.size()));
  for (std::size_t i = 0; i < pts.size(); ++i) {
    hp->SetValue(static_cast<Standard_Integer>(i + 1), pts[i]);
  }
  Handle(TColStd_HArray1OfReal) hu =
      new TColStd_HArray1OfReal(1, static_cast<Standard_Integer>(params.size()));
  for (std::size_t i = 0; i < params.size(); ++i) {
    hu->SetValue(static_cast<Standard_Integer>(i + 1), params[i]);
  }
  GeomAPI_Interpolate interp(hp, hu, closed ? Standard_True : Standard_False, 1e-9);
  if (d0 != nullptr && d1 != nullptr) {
    interp.Load(*d0, *d1, /*Scale=*/Standard_False);
  }
  interp.Perform();
  if (!interp.IsDone()) {
    return Handle(Geom_BSplineCurve)();
  }
  return interp.Curve();
}

// Seat the z = 0 profile's outer wire at spine station `s`: local +Z along the tangent,
// local +Y along the projected `up`, origin on the spine point.
static TopoDS_Shape seat_section(const TopoDS_Face& face, const gp_Pnt& p, const gp_Dir& T,
                                 const gp_Dir& X) {
  gp_Trsf seat;
  seat.SetDisplacement(gp_Ax3(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0), gp_Dir(1.0, 0.0, 0.0)),
                       gp_Ax3(p, T, X));
  TopExp_Explorer wexp(face, TopAbs_WIRE);
  if (!wexp.More()) {
    throw std::runtime_error("the profile face has no wire");
  }
  return BRepBuilderAPI_Transform(wexp.Current(), seat, Standard_True).Shape();
}

// One swept stretch: the open shell of lateral faces and the capped solid.
struct PipePiece {
  TopoDS_Shape shell;
  TopoDS_Shape solid;
  // The builder's `ErrorOnSurface()`: how far the swept faces may lie from the exact sweep.
  // Declared on `solid` (see `declare_pipe_error`); the open `shell` keeps the builder's
  // tolerances for sewing, and `sew_stretches` declares the error on the sewn solid.
  double err = 0.0;
};

// Sweep the z = 0 profile `face` along `curve` over [a.u, b.u] — an OPEN stretch (OCCT's
// guide law cannot sweep a closed spine, so a loop is built from stretches). The profile
// is seated at station `a` (local +Z along the tangent, local +Y along the projected `up`)
// and, when `seat_end`, ALSO at station `b` — so two stretches meeting at a station share a
// bit-identical section there and sew exactly. BRepOffsetAPI_MakePipeShell runs with the
// AUXILIARY SPINE `guide` over [ga, gb] — the spine shifted a short way along the projected
// `up` field — in NORMAL-PLANE mode (no curvilinear equivalence): the guide point Q(s) is
// where the plane normal to the spine at P(s) meets the guide, so PQ is exactly the
// projected `up` and the trihedron is (true tangent, projected `up`) at every station.
// Every section therefore stays PERPENDICULAR to the path and upright, never twisting or
// flipping. (The fixed-binormal and curvilinear-guide modes re-derive the tangent
// perpendicular to `up` instead, which tilts the sections off the path on a ramp.)
static PipePiece pipe_piece(const Handle(Geom_BSplineCurve)& curve, const SpineStation& a,
                            const SpineStation& b, bool seat_end, const TopoDS_Face& face,
                            const Handle(Geom_BSplineCurve)& guide, double ga, double gb,
                            const TopoDS_Face* end_face = nullptr) {
  BRepBuilderAPI_MakeEdge mke(curve, a.u, b.u);
  if (!mke.IsDone()) {
    throw std::runtime_error("could not build the spine edge");
  }
  const TopoDS_Edge edge = mke.Edge();
  BRepBuilderAPI_MakeWire spine(edge);
  if (!spine.IsDone()) {
    throw std::runtime_error("could not build the spine wire");
  }
  BRepBuilderAPI_MakeEdge mkg(guide, ga, gb);
  if (!mkg.IsDone()) {
    throw std::runtime_error("could not build the auxiliary spine");
  }
  BRepBuilderAPI_MakeWire aux(mkg.Edge());
  if (!aux.IsDone()) {
    throw std::runtime_error("could not build the auxiliary spine wire");
  }
  BRepOffsetAPI_MakePipeShell mk(spine.Wire());
  mk.SetMode(aux.Wire(), /*CurvilinearEquivalence=*/Standard_False, BRepFill_NoContact);
  // The swept surfaces are B-spline approximations; OCCT's default cap of 30 segments
  // cannot follow a stretch spanning hundreds of spine spans (its walls bulge ~0.01 mm on
  // a 1 m straight). Allow a few segments per spine span of the stretch.
  Standard_Integer spans = 1;
  for (Standard_Integer k = 1; k <= curve->NbKnots(); ++k) {
    if (curve->Knot(k) > a.u && curve->Knot(k) < b.u) {
      ++spans;
    }
  }
  mk.SetMaxSegments(std::max<Standard_Integer>(30, 4 * spans));
  // Pin each section to its spine vertex rather than letting the builder search for the
  // nearest spine point.
  mk.Add(seat_section(face, a.p, a.T, a.X), TopExp::FirstVertex(edge, /*CumOri=*/Standard_True),
         /*WithContact=*/Standard_False, /*WithCorrection=*/Standard_False);
  if (seat_end) {
    mk.Add(seat_section(end_face ? *end_face : face, b.p, b.T, b.X), TopExp::LastVertex(edge, /*CumOri=*/Standard_True),
           /*WithContact=*/Standard_False, /*WithCorrection=*/Standard_False);
  }
  mk.Build();
  if (!mk.IsDone()) {
    throw std::runtime_error("the pipe operation failed");
  }
  PipePiece out;
  out.err = mk.ErrorOnSurface();
  // A COPY of the open lateral shell: MakeSolid adds its caps to the builder's own shell.
  out.shell = BRepBuilderAPI_Copy(mk.Shape()).Shape();
  if (!mk.MakeSolid()) {
    throw std::runtime_error("could not close the swept shell into a solid");
  }
  out.solid = require_valid_positive_solid(mk.Shape());
  declare_pipe_error(out.solid, out.err);
  return out;
}

// Sew the lateral shells of consecutive stretches (which share bit-identical sections) —
// plus, for an open path, its two planar end `caps` — into ONE closed solid with no
// internal caps.
static TopoDS_Shape sew_stretches(const std::vector<PipePiece>& pieces,
                                  const std::vector<TopoDS_Face>& caps,
                                  bool fitted_only = false) {
  BRepBuilderAPI_Sewing sew(1e-6);
  for (const PipePiece& pc : pieces) {
    for (TopExp_Explorer ex(pc.shell, TopAbs_FACE); ex.More(); ex.Next()) {
      sew.Add(ex.Current());
    }
  }
  for (const TopoDS_Face& cap : caps) {
    sew.Add(cap);
  }
  sew.Perform();
  const TopoDS_Shape sewn = sew.SewedShape();
  if (sewn.IsNull() || sew.NbFreeEdges() != 0) {
    throw std::runtime_error("could not close the sweep (its stretches do not meet)");
  }
  TopoDS_Shell shell;
  int nshells = 0;
  for (TopExp_Explorer ex(sewn, TopAbs_SHELL); ex.More(); ex.Next()) {
    shell = TopoDS::Shell(ex.Current());
    ++nshells;
  }
  if (nshells != 1) {
    throw std::runtime_error("the sweep did not sew into one closed shell");
  }
  BRepBuilderAPI_MakeSolid mks(shell);
  if (!mks.IsDone()) {
    throw std::runtime_error("could not make a solid of the sweep");
  }
  TopoDS_Shape solid = require_valid_positive_solid(mks.Solid());
  // Sewing may rebuild shared edges at its own tolerance: declare the stretches' surface
  // error on the sewn solid as well.
  double err = 0.0;
  for (const PipePiece& pc : pieces) {
    err = std::max(err, pc.err);
  }
  declare_pipe_error(solid, err, fitted_only);
  return solid;
}

// Pieces per turn of a helical sweep. ONE lateral face may not wrap the axis: OCCT's
// face/face intersection misses the crossing of a multi-turn helicoidal B-spline face with
// a cylinder entirely (an M6 ridge fused onto its core came back as the plain sum of the
// two volumes — the overlap never found), so every face spans half a turn.
static const double HELIX_PIECES_PER_TURN = 2.0;

// `sweep(profile, helix_path(radius, pitch, turns))`: the z = 0 profile `face` screwed along
// a helix of `radius` about the axis through (-radius, 0, 0) parallel to +Z, from the
// origin, rising `pitch` per turn. The profile is the helix's AXIAL (meridian) section,
// the way a thread or a spring is drawn: local +X radially OUTWARD from the axis (world +X
// at the start), local +Y along the axis (world +Z), the origin on the helix. Each piece's
// spine is EXACT — a straight line in the (angle, height) parameter plane of the cylinder
// (its 3D curve fitted to 1e-6 mm) — swept with the fixed +Z binormal, which holds every
// section in the plane through the axis; the volume is exactly the profile area times
// 2·pi·(centroid radius)·turns (Pappus). Consecutive pieces share one section wire, so
// their lateral shells sew exactly; the two end sections cap the solid.
static TopoDS_Shape helix_sweep(const TopoDS_Face& face, double radius, double pitch,
                                double turns) {
  TopExp_Explorer wexp(face, TopAbs_WIRE);
  if (!wexp.More()) {
    throw std::runtime_error("profile face has no wire");
  }
  const TopoDS_Wire profile_wire = TopoDS::Wire(wexp.Current());
  const double tau = 2.0 * M_PI;
  const gp_Pnt axis_point(-radius, 0.0, 0.0);
  gp_Ax3 axis(axis_point, gp_Dir(0.0, 0.0, 1.0), gp_Dir(1.0, 0.0, 0.0));
  Handle(Geom_CylindricalSurface) cyl = new Geom_CylindricalSurface(axis, radius);
  // u = angle (rad), v = height: the helix is the line through (0, 0) along (2·pi, pitch),
  // parameterized by its length in that plane.
  Handle(Geom2d_Line) line = new Geom2d_Line(gp_Lin2d(gp_Pnt2d(0.0, 0.0), gp_Dir2d(tau, pitch)));
  const double per_turn = std::sqrt(tau * tau + pitch * pitch);
  const int n = std::max(1, static_cast<int>(std::ceil(turns * HELIX_PIECES_PER_TURN - 1e-9)));
  // Seat the profile in the start's meridian plane — local (x, y, 0) -> world (x, 0, y) —
  // then carry it to every piece boundary by the screw motion (turn theta about the axis,
  // rise pitch·theta/2pi): the exact section there.
  gp_Trsf seat;
  seat.SetRotation(gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(1.0, 0.0, 0.0)), M_PI / 2.0);
  const TopoDS_Shape base = BRepBuilderAPI_Transform(profile_wire, seat, /*copy=*/true).Shape();
  std::vector<TopoDS_Wire> sections;
  sections.reserve(static_cast<std::size_t>(n) + 1);
  for (int k = 0; k <= n; ++k) {
    const double theta = turns * tau * static_cast<double>(k) / static_cast<double>(n);
    gp_Trsf turn;
    turn.SetRotation(gp_Ax1(axis_point, gp_Dir(0.0, 0.0, 1.0)), theta);
    gp_Trsf rise;
    rise.SetTranslation(gp_Vec(0.0, 0.0, pitch * theta / tau));
    const gp_Trsf screw = rise.Multiplied(turn);
    sections.push_back(
        TopoDS::Wire(BRepBuilderAPI_Transform(base, screw, /*copy=*/true).Shape()));
  }
  std::vector<PipePiece> pieces;
  pieces.reserve(static_cast<std::size_t>(n));
  for (int k = 0; k < n; ++k) {
    const double t0 = turns * per_turn * static_cast<double>(k) / static_cast<double>(n);
    const double t1 = turns * per_turn * static_cast<double>(k + 1) / static_cast<double>(n);
    BRepBuilderAPI_MakeEdge mke(line, cyl, t0, t1);
    if (!mke.IsDone()) {
      throw std::runtime_error("could not build the helix edge");
    }
    TopoDS_Edge edge = mke.Edge();
    if (!BRepLib::BuildCurve3d(edge, 1.0e-6, GeomAbs_C1, 14, 30)) {
      throw std::runtime_error("could not build the helix curve");
    }
    BRepBuilderAPI_MakeWire spine(edge);
    if (!spine.IsDone()) {
      throw std::runtime_error("could not build the helix wire");
    }
    BRepOffsetAPI_MakePipeShell mk(spine.Wire());
    mk.SetMode(gp_Dir(0.0, 0.0, 1.0));
    mk.Add(sections[static_cast<std::size_t>(k)], TopExp::FirstVertex(edge, /*CumOri=*/Standard_True),
           /*WithContact=*/Standard_False, /*WithCorrection=*/Standard_False);
    mk.Add(sections[static_cast<std::size_t>(k) + 1],
           TopExp::LastVertex(edge, /*CumOri=*/Standard_True),
           /*WithContact=*/Standard_False, /*WithCorrection=*/Standard_False);
    mk.Build();
    if (!mk.IsDone()) {
      throw std::runtime_error("the helical pipe operation failed");
    }
    PipePiece piece;
    piece.err = mk.ErrorOnSurface();
    piece.shell = mk.Shape();
    pieces.push_back(piece);
  }
  std::vector<TopoDS_Face> caps;
  for (const TopoDS_Wire& w : {sections.front(), sections.back()}) {
    BRepBuilderAPI_MakeFace cap(w, /*OnlyPlane=*/Standard_True);
    if (!cap.IsDone()) {
      throw std::runtime_error("could not cap the helical sweep");
    }
    caps.push_back(cap.Face());
  }
  return sew_stretches(pieces, caps);
}

// A regular face/shell topology check alone misses a surface crossing itself.
static void check_varying_sweep(const TopoDS_Shape& solid) {
  BOPAlgo_ArgumentAnalyzer check;
  check.SetShape1(solid);
  check.SelfInterMode() = Standard_True;
  check.Perform();
  if (check.HasErrors()) throw std::runtime_error("could not check sweep for self-intersection");
  if (check.HasFaulty()) throw std::runtime_error("the swept solid intersects itself");
}

// An exact circular arc or cylindrical helix; each authored station is pinned
// to an actual spine vertex. Full circles use periodic stations without a duplicate.
std::size_t OcctCtx::analytic_sweep_sections(rust::Slice<const std::size_t> profiles,
                                             double radius, double angle, double pitch) {
  try {
    const double tau = 2.0 * M_PI;
    const bool helix = pitch > 0;
    if (profiles.size() < 2 || profiles.size() > 256 || !std::isfinite(radius) || radius <= 0 ||
        !std::isfinite(angle) || angle <= 0 || !std::isfinite(pitch) || pitch < 0 ||
        (!helix && angle > tau + 1e-12) || angle > tau * 10000) {
      throw std::runtime_error("invalid analytic sweep stations or path");
    }
    const bool closed = !helix && std::abs(angle - tau) < 1e-12;
    const std::size_t spans = profiles.size() - (closed ? 0 : 1);
    const gp_Ax1 axis = helix ? gp_Ax1(gp_Pnt(-radius, 0, 0), gp_Dir(0, 0, 1))
                              : gp_Ax1(gp_Pnt(radius, 0, 0), gp_Dir(0, 1, 0));
    const gp_Ax2 arc_axis(gp_Pnt(radius, 0, 0), gp_Dir(0, 1, 0), gp_Dir(-1, 0, 0));
    const gp_Circ circle(arc_axis, radius);
    const gp_Ax3 helix_axis(gp_Pnt(-radius, 0, 0), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0));
    Handle(Geom_CylindricalSurface) cyl = new Geom_CylindricalSurface(helix_axis, radius);
    Handle(Geom2d_Line) line = new Geom2d_Line(gp_Lin2d(gp_Pnt2d(0, 0), gp_Dir2d(tau, pitch)));
    const double helix_scale = std::hypot(tau, pitch) / tau;

    std::vector<TopoDS_Wire> sections;
    for (std::size_t i = 0; i < profiles.size(); ++i) {
      const auto face = planar_z0_face(at(profiles[i]));
      Bnd_Box bounds;
      BRepBndLib::AddOptimal(face, bounds, Standard_False, Standard_False);
      double x0, y0, z0, x1, y1, z1;
      bounds.Get(x0, y0, z0, x1, y1, z1);
      if ((helix ? -x0 : x1) >= radius - 1e-6) {
        throw std::runtime_error("the sweep folds on itself: section reaches its rotation axis");
      }
      if (helix && y1 - y0 >= pitch - 1e-6) {
        throw std::runtime_error("the section must be shorter along the axis than one pitch");
      }
      const double theta = angle * i / spans;
      gp_Trsf transform;
      transform.SetRotation(axis, theta);
      if (helix) {
        gp_Trsf start, rise;
        start.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0)), M_PI / 2);
        rise.SetTranslation(gp_Vec(0, 0, pitch * theta / tau));
        transform = rise * transform * start;
      }
      sections.push_back(TopoDS::Wire(BRepBuilderAPI_Transform(
          BRepTools::OuterWire(face), transform, Standard_True).Shape()));
    }
    std::vector<PipePiece> pieces;
    for (std::size_t i = 0; i < spans; ++i) {
      const double a = angle * i / spans, b = angle * (i + 1) / spans;
      // OCCT's tight box can miss the outer rim of a single half-circle face.
      // Limit circular spine edges to a quarter turn and keep the half-turn
      // limit for helical booleans. These vertices add no section constraint.
      const double max_edge_angle = helix ? M_PI : M_PI / 2;
      const int edges = std::max(1, static_cast<int>(std::ceil((b - a) / max_edge_angle - 1e-10)));
      BRepBuilderAPI_MakeWire spine;
      for (int j = 0; j < edges; ++j) {
        const double t0 = a + (b - a) * j / edges, t1 = a + (b - a) * (j + 1) / edges;
        TopoDS_Edge edge;
        if (helix) {
          edge = BRepBuilderAPI_MakeEdge(line, cyl, t0 * helix_scale, t1 * helix_scale).Edge();
          if (!BRepLib::BuildCurve3d(edge, 1e-6, GeomAbs_C1, 14, 30))
            throw std::runtime_error("could not build helical spine");
        } else {
          edge = BRepBuilderAPI_MakeEdge(circle, t0, t1).Edge();
        }
        spine.Add(edge);
      }
      if (!spine.IsDone()) throw std::runtime_error("could not join analytic spine edges");
      TopoDS_Vertex first, last;
      TopExp::Vertices(spine.Wire(), first, last);
      BRepOffsetAPI_MakePipeShell mk(spine.Wire());
      if (helix) mk.SetMode(gp_Dir(0, 0, 1)); else mk.SetMode(Standard_True);
      mk.Add(sections[i], first, Standard_False, Standard_False);
      mk.Add(sections[(i + 1) % sections.size()], last, Standard_False, Standard_False);
      mk.Build();
      if (!mk.IsDone()) throw std::runtime_error("could not sweep between analytic stations");
      PipePiece piece;
      piece.err = mk.ErrorOnSurface();
      piece.shell = mk.Shape();
      pieces.push_back(piece);
    }
    std::vector<TopoDS_Face> caps;
    if (!closed) {
      for (const auto& w : {sections.front(), sections.back()}) {
        caps.push_back(BRepBuilderAPI_MakeFace(w, Standard_True).Face());
      }
    }
    auto solid = sew_stretches(pieces, caps);
    check_varying_sweep(solid);
    return push(solid, FaceHist::made());
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT analytic sweep: ") + e.GetMessageString());
  }
}

// Whether two sub-stretch solids touch or overlap (`where` = a meeting point). Disjoint
// bounding boxes (`add_box`: no shape is larger than its box) settle "apart" outright. A
// BRepExtrema distance of ~0 is NOT trusted on its own — on long B-spline sweeps it can
// report a spurious zero-distance solution between disjoint solids — but CONFIRMED: by a
// solution whose two points coincide and lie IN/ON the other solid, else by a positive
// boolean common volume. An unconfirmable zero (the common itself fails) is an error,
// never a silent pass.
static bool sub_stretches_meet(const TopoDS_Shape& a, const TopoDS_Shape& b, gp_Pnt& where) {
  Bnd_Box ba, bb;
  add_box(a, ba);
  add_box(b, bb);
  ba.Enlarge(PP_TOUCH_TOL);
  if (ba.IsOut(bb)) {
    return false;
  }
  BRepExtrema_DistShapeShape dss(a, b);
  if (!dss.IsDone()) {
    throw std::runtime_error("could not check the sweep for self-intersection");
  }
  if (dss.Value() > PP_TOUCH_TOL) {
    return false;
  }
  SolidSide in_a(a), in_b(b);
  for (Standard_Integer k = 1; k <= dss.NbSolution(); ++k) {
    const gp_Pnt pa = dss.PointOnShape1(k);
    const gp_Pnt pb = dss.PointOnShape2(k);
    if (pa.Distance(pb) > PP_TOUCH_TOL) {
      continue;
    }
    const TopAbs_State at_a = in_b.of(pa, PP_TOUCH_TOL), at_b = in_a.of(pb, PP_TOUCH_TOL);
    const bool a_in_b = at_a == TopAbs_IN || at_a == TopAbs_ON;
    const bool b_in_a = at_b == TopAbs_IN || at_b == TopAbs_ON;
    if (a_in_b && b_in_a) {
      where = pa;
      return true;
    }
  }
  const TopoDS_Shape common = boolean_of(BooleanKind::Common, "the sweep's self-intersection", {a, b});
  const MassProperties shared = volume_properties(common);
  if (std::fabs(shared.mass.value) > 1e-9) {
    where = gp_Pnt(shared.centre);
    return true;
  }
  return false;
}

// The bend at a station as the section sees it: the curvature vector (toward the centre of
// curvature, 1/mm) on the section's own axes.
static gp_XY section_bend(const SpineStation& s) {
  const double m2 = s.d1.SquareMagnitude();
  const gp_Vec kv = s.d1.Crossed(s.d2).Crossed(s.d1) / (m2 * m2);
  return gp_XY(kv.Dot(gp_Vec(s.X)), kv.Dot(gp_Vec(s.U)));
}

// The profile reaches `reach` (a fraction of the bend's radius 1 / `kappa`) toward the bend.
[[noreturn]] static void throw_fold(const SpineStation& s, double kappa, double reach) {
  char buf[160];
  std::snprintf(buf, sizeof(buf),
                ": the path bends at radius %.4g mm there but the profile reaches "
                "%.4g mm toward the bend",
                1.0 / kappa, reach / kappa);
  throw std::runtime_error("the sweep folds on itself near " + pp_point(s.p) + buf);
}

// The AUXILIARY SPINE of `pipe_piece`: `curve` over [u0, u1] shifted by `lift` along the
// projected `up` (`upw` its field), through `ng` samples on the spine's own parameters.
template <typename Up>
static Handle(Geom_BSplineCurve) upright_guide(const Handle(Geom_BSplineCurve)& curve, double u0,
                                              double u1, int ng, double lift, bool closed,
                                              const Up& upw) {
  std::vector<gp_Pnt> gpts;
  std::vector<double> gparams;
  for (int k = 0; k <= ng; ++k) {
    if (closed && k == ng) {
      gparams.push_back(u1);  // the closure parameter of the first guide point
      break;
    }
    const double u = k == ng ? u1 : u0 + (u1 - u0) * static_cast<double>(k) / ng;
    gp_Pnt p;
    gp_Vec d1;
    curve->D1(u, p, d1);
    const gp_Vec t = d1.Normalized();
    gp_Vec up = upw(u).Normalized();
    const gp_Dir U(up - t * up.Dot(t));
    gpts.push_back(p.Translated(gp_Vec(U) * lift));
    gparams.push_back(u);
  }
  Handle(Geom_BSplineCurve) guide = interpolate_through(gpts, gparams, closed);
  if (guide.IsNull()) {
    throw std::runtime_error("could not build the auxiliary spine");
  }
  return guide;
}

// GLOBAL SELF-INTERSECTION of a sweep: its stretches (stretch i the stations cuts[i] ..
// cuts[i + 1], turning at most PP_PIECE_TURN), but for the neighbours, must stay apart.
//
// Two stretches sharing an end (consecutive, or last + first of a loop) together turn
// < pi, so with no local fold their sweeps meet only in the shared section; every
// OTHER pair must be strictly apart. Every point of a stretch lies within R (the
// profile's largest reach from its origin) of a spine point, and every spine point
// within one station spacing of a station: so only material near station pairs closer
// than 2R + both spacings can touch. Such pairs are found on a deterministic grid, and
// the EXACT distance (BRepExtrema) is taken between short sub-stretches covering just
// those stations (`sub_stretch(i, a, b)`: the solid of stretch i between the stations a and
// b) — sound, and cheap unless the path really comes close to itself.
//
// `turned`: how far the path has turned up to each cut, every bend added up. What holds for two
// neighbours holds for any run of stretches that turns no more than two of them may (a path of
// many short pieces): none of it meets the rest. Empty: only neighbours are known to.
template <typename SubStretch>
static void require_stretches_apart(const std::vector<SpineStation>& st,
                                    const std::vector<std::size_t>& cuts,
                                    const std::vector<double>& turned, double reach_max,
                                    bool closed, const SubStretch& sub_stretch) {
  const std::size_t np = cuts.size() - 1;
  std::vector<double> spacing(np, 0.0);
  std::vector<Bnd_Box> sboxes(np);
  for (std::size_t i = 0; i < np; ++i) {
    for (std::size_t k = cuts[i]; k <= cuts[i + 1]; ++k) {
      if (k < cuts[i + 1]) {
        spacing[i] = std::max(spacing[i], st[k].p.Distance(st[k + 1].p));
      }
      sboxes[i].Add(st[k].p);
    }
    sboxes[i].Enlarge(reach_max + spacing[i] + PP_TOUCH_TOL);
  }
  for (std::size_t i = 0; i < np; ++i) {
    for (std::size_t j = i + 2; j < np; ++j) {
      if (!turned.empty() && turned[j + 1] - turned[i] <= 2.0 * PP_PIECE_TURN) {
        continue;
      }
      if (closed && i == 0 && j == np - 1) {
        continue;  // the loop's last stretch shares the seam section with the first
      }
      if (sboxes[i].IsOut(sboxes[j])) {
        continue;
      }
      const double thr = 2.0 * reach_max + spacing[i] + spacing[j] + PP_TOUCH_TOL;
      std::map<std::array<long, 3>, std::vector<std::size_t>> grid;
      auto cell = [&](const gp_Pnt& p) {
        return std::array<long, 3>{static_cast<long>(std::floor(p.X() / thr)),
                                   static_cast<long>(std::floor(p.Y() / thr)),
                                   static_cast<long>(std::floor(p.Z() / thr))};
      };
      for (std::size_t m = cuts[j]; m <= cuts[j + 1]; ++m) {
        grid[cell(st[m].p)].push_back(m);
      }
      std::size_t ki0 = st.size(), ki1 = 0, mj0 = st.size(), mj1 = 0;
      for (std::size_t k = cuts[i]; k <= cuts[i + 1]; ++k) {
        const std::array<long, 3> c = cell(st[k].p);
        for (long dx = -1; dx <= 1; ++dx) {
          for (long dy = -1; dy <= 1; ++dy) {
            for (long dz = -1; dz <= 1; ++dz) {
              auto it = grid.find({c[0] + dx, c[1] + dy, c[2] + dz});
              if (it == grid.end()) {
                continue;
              }
              for (std::size_t m : it->second) {
                if (st[k].p.Distance(st[m].p) <= thr) {
                  ki0 = std::min(ki0, k);
                  ki1 = std::max(ki1, k);
                  mj0 = std::min(mj0, m);
                  mj1 = std::max(mj1, m);
                }
              }
            }
          }
        }
      }
      if (ki0 > ki1) {
        continue;  // the spines never come within reach: apart
      }
      // The sub-stretches holding all material that could touch (one station beyond
      // the close ones on each side, within the stretch).
      auto sub = [&](std::size_t stretch, std::size_t a, std::size_t b) {
        const std::size_t lo = cuts[stretch], hi = cuts[stretch + 1];
        a = a > lo ? a - 1 : lo;
        b = std::min(b + 1, hi);
        if (a == b) {
          b < hi ? ++b : --a;
        }
        return sub_stretch(stretch, a, b);
      };
      const TopoDS_Shape si = sub(i, ki0, ki1);
      const TopoDS_Shape sj = sub(j, mj0, mj1);
      gp_Pnt where;
      if (sub_stretches_meet(si, sj, where)) {
        throw std::runtime_error("the swept solid intersects itself near " + pp_point(where) +
                                 ": the path passes through its own profile there");
      }
    }
  }
}

std::size_t OcctCtx::sweep_point_path(rust::Slice<const std::size_t> profiles, rust::Slice<const double> path_pts,
                                      bool closed, rust::Slice<const double> up_dirs, double u_from,
                                      double u_to) {
  try {
    // ---- inputs (re-guarded: datum-core validates the same rules first) ------------
    if ((path_pts.size() % 3) != 0) {
      throw std::runtime_error("malformed point buffer");
    }
    const std::size_t n = path_pts.size() / 3;
    if (n < (closed ? 3u : 2u)) {
      throw std::runtime_error(closed ? "a closed path needs at least 3 points"
                                      : "an open path needs at least 2 points");
    }
    std::vector<gp_Pnt> pts(n);
    for (std::size_t i = 0; i < n; ++i) {
      const double x = path_pts[3 * i], y = path_pts[3 * i + 1], z = path_pts[3 * i + 2];
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        throw std::runtime_error("point " + std::to_string(i) + " is not finite");
      }
      pts[i] = gp_Pnt(x, y, z);
    }
    UpField field;
    field.closed = closed;
    if (up_dirs.size() != 3 && up_dirs.size() != 3 * n) {
      throw std::runtime_error("`up` needs one direction, or one per point");
    }
    for (std::size_t i = 0; i < up_dirs.size() / 3; ++i) {
      const gp_Vec v(up_dirs[3 * i], up_dirs[3 * i + 1], up_dirs[3 * i + 2]);
      const double m = v.Magnitude();
      if (!std::isfinite(m) || !(m > 1e-12)) {
        throw std::runtime_error("`up` must be a finite, non-zero direction");
      }
      field.ups.push_back(v / m);
    }
    for (std::size_t i = 1; field.ups.size() > 1 && i < n + (closed ? 1u : 0u); ++i) {
      if (field.ups[i - 1].Dot(field.ups[i % n]) < 0.0) {
        throw std::runtime_error("the `up` directions at points " + std::to_string(i - 1) +
                                 " and " + std::to_string(i % n) +
                                 " differ by more than 90 degrees");
      }
    }
    field.fixed = field.ups.size() == 1;
    field.up = field.ups[0];
    std::vector<double> params;
    params.push_back(0.0);
    for (std::size_t i = 1; i < n + (closed ? 1u : 0u); ++i) {
      const double d = pts[i - 1].Distance(pts[i % n]);
      if (d < PP_MIN_SPACING) {
        throw std::runtime_error("points " + std::to_string(i - 1) + " and " +
                                 std::to_string(i % n) + " coincide");
      }
      params.push_back(params.back() + d);
    }
    if (closed) {
      // A loop through collinear points has no area to enclose (it folds back on itself).
      std::size_t far = 0;
      for (std::size_t i = 1; i < n; ++i) {
        if (pts[0].Distance(pts[i]) > pts[0].Distance(pts[far])) {
          far = i;
        }
      }
      const gp_Vec axis(pts[0], pts[far]);
      double off = 0.0;
      for (std::size_t i = 0; i < n; ++i) {
        off = std::max(off, gp_Vec(pts[0], pts[i]).Crossed(axis).Magnitude() / axis.Magnitude());
      }
      if (!(off >= PP_MIN_SPACING)) {
        throw std::runtime_error("the points of a closed path are collinear");
      }
    }
    field.params = params;
    const bool varying = profiles.size() > 1;
    if (profiles.size() == 0 || (varying && (profiles.size() != n || n > 256))) {
      throw std::runtime_error("a varying sweep needs one section per path point (at most 256)");
    }
    std::vector<TopoDS_Face> faces;
    std::vector<std::vector<gp_XY>> boundaries;
    for (std::size_t h : profiles) {
      auto face = planar_z0_face(at(h));
      int nwires = 0;
      for (TopExp_Explorer ex(face, TopAbs_WIRE); ex.More(); ex.Next()) ++nwires;
      if (nwires != 1) {
        throw std::runtime_error("the profile must be a single closed outline (no holes)");
      }
      faces.push_back(face);
      boundaries.push_back(profile_boundary_points(face));
      if (boundaries.back().empty()) throw std::runtime_error("the profile has no boundary");
    }
    const TopoDS_Face& face = faces.front();

    // ---- the spine: a C2 cubic through every point at its chord-length parameter ------
    Handle(Geom_BSplineCurve) curve = interpolate_through(pts, params, closed);
    if (curve.IsNull()) {
      throw std::runtime_error("could not fit a smooth spine through the points");
    }
    // ---- a stretch: the SAME curve segmented to [u_from, u_to] (exact knot insertion;
    // parameters kept, so a loop's stretch may run past its period across the seam) ------
    const bool ranged = !(std::isnan(u_from) && std::isnan(u_to));
    // A stretch is an OPEN tube whatever its base: the loop-only logic below keys on this.
    const bool closed_sweep = closed && !ranged;
    double period = 0.0;
    if (ranged) {
      if (varying) {
        throw std::runtime_error("a varying sweep cannot be cut to a stretch");
      }
      const double c0 = curve->FirstParameter();
      const double c1 = curve->LastParameter();
      period = c1 - c0;
      const double eps = 1e-9 * std::max(1.0, period);
      const bool ok = std::isfinite(u_from) && std::isfinite(u_to) && u_to > u_from &&
                      u_from >= c0 - eps &&
                      (closed ? (u_from < c1 && u_to - u_from <= period + eps) : u_to <= c1 + eps);
      if (!ok) {
        throw std::runtime_error("the stretch to sweep lies outside the spine");
      }
      const double a = std::max(u_from, c0);
      const double b = closed ? std::min(u_to, a + period) : std::min(u_to, c1);
      Handle(Geom_BSplineCurve) seg = Handle(Geom_BSplineCurve)::DownCast(curve->Copy());
      seg->Segment(a, b);
      if (seg->IsPeriodic()) {
        seg->SetNotPeriodic();
      }
      if (std::fabs(seg->FirstParameter() - a) > eps || std::fabs(seg->LastParameter() - b) > eps) {
        throw std::runtime_error("the spine stretch lost its parameters");
      }
      curve = seg;
    }
    // The `up` field is defined on the loop's own period: a stretch past the seam reads it
    // wrapped (a whole path never needs it, and keeps its exact parameters).
    const double field_u0 = params.front();
    auto upw = [&](double u) -> gp_Vec {
      if (ranged && closed && period > 0.0) {
        double w = std::fmod(u - field_u0, period);
        if (w < 0.0) w += period;
        return field.at(field_u0 + w);
      }
      return field.at(u);
    };
    const double u0 = curve->FirstParameter();
    const double u1 = curve->LastParameter();
    if (!(u1 > u0)) {
      throw std::runtime_error("the fitted spine is degenerate");
    }
    const long spans = static_cast<long>(curve->NbKnots()) - 1;
    const int ns = static_cast<int>(std::min<long>(
        std::max<long>(std::max<long>(spans, 1) * PP_STATIONS_PER_SPAN, PP_MIN_STATIONS),
        PP_MAX_STATIONS));
    std::vector<SpineStation> st(static_cast<std::size_t>(ns) + 1);
    double kappa_max = 0.0;
    auto station_at = [&](double u) { return upright_station(curve, u, upw(u)); };
    // A loop's stretch that runs across its SEAM: the periodic spine is only C1 there (its
    // curvature jumps), and one swept surface across the jump rings (a measured 2e-3 mm dip
    // 16 mm before it). A station is put exactly on the seam and the stretch is cut there.
    int k_seam = -1;
    const double u_seam = field_u0 + period;
    if (ranged && closed && u_seam > u0 && u_seam < u1) {
      k_seam = static_cast<int>(std::lround(ns * (u_seam - u0) / (u1 - u0)));
      k_seam = std::min(std::max(k_seam, 1), ns - 1);
    }
    auto station_u = [&](int k) -> double {
      if (k == ns) return u1;
      if (k_seam < 0) return u0 + (u1 - u0) * static_cast<double>(k) / ns;
      if (k <= k_seam) return k == k_seam ? u_seam : u0 + (u_seam - u0) * static_cast<double>(k) / k_seam;
      return u_seam + (u1 - u_seam) * static_cast<double>(k - k_seam) / (ns - k_seam);
    };
    for (int k = 0; k <= ns; ++k) {
      SpineStation& s = st[static_cast<std::size_t>(k)];
      s = station_at(station_u(k));
      const double m = s.d1.Magnitude();
      kappa_max = std::max(kappa_max, s.d1.Crossed(s.d2).Magnitude() / (m * m * m));
    }

    // ---- local fold: the section reaches past the bend's centre of curvature --------
    // The sweep map c(s) + x X(s) + y U(s) folds where 1 - k(s).offset <= 0 (k = the
    // curvature vector, pointing at the centre of curvature): the inner side of a bend
    // tighter than the profile's reach toward it. Exact criterion, checked per station.
    const std::vector<gp_XY>& prof = boundaries.front();
    for (const SpineStation& s : st) {
      const gp_XY bend = section_bend(s);
      const double kappa = bend.Modulus();
      if (!(kappa > 1e-12)) {
        continue;  // straight here: nothing can fold
      }
      double reach = 0.0;
      auto extent = [&](const std::vector<gp_XY>& boundary) {
        for (const gp_XY& q : boundary) reach = std::max(reach, q.Dot(bend));
      };
      if (varying) {
        // Both profiles bounding this span must clear its inside bend.
        std::size_t next = std::upper_bound(params.begin(), params.end(), s.u) - params.begin();
        next = std::min(next, params.size() - 1);
        extent(boundaries[next - 1]);
        extent(boundaries[next % n]);
      } else {
        extent(prof);
      }
      if (reach >= 1.0 - 1e-9) {
        if (varying) {
          throw std::runtime_error(
              "the section envelope reaches the bend at " + pp_point(s.p) +
              "; insert a smaller section near the bend or increase the bend radius");
        }
        throw_fold(s, kappa, reach);
      }
    }

    // ---- the auxiliary spine: the spine shifted along the projected `up` --------------
    // A short lift (well inside every bend) keeps the normal plane's crossing with the
    // guide unique; the guide shares the spine's parameterization.
    const double lift = kappa_max > 0.0 ? std::min(1.0, std::max(1e-3, 0.05 / kappa_max)) : 1.0;
    const int ng = static_cast<int>(std::min<long>(
        std::max<long>(std::max<long>(spans, 1) * PP_GUIDE_PER_SPAN, PP_GUIDE_MIN), PP_GUIDE_MAX));
    Handle(Geom_BSplineCurve) guide = upright_guide(curve, u0, u1, ng, lift, closed_sweep, upw);

    // ---- stretches: pieces turning <= PP_PIECE_TURN each, balanced -------------------
    // A loop is built from them (sewn); for an open path they only scope the
    // self-intersection check below. The cuts split the total turning EVENLY, so no
    // stretch is a sliver.
    // Work along the spine: turning in units of PP_PIECE_TURN plus spine spans in units of
    // PP_PIECE_SPANS. Cutting it into equal parts of at most 1 keeps every stretch within
    // both limits — the turn limit for the self-intersection argument, the span limit for
    // the swept surfaces' accuracy (one approximated surface over a long straight AND a
    // tight bend leaves its walls ~0.01 mm off).
    std::vector<double> cum(st.size(), 0.0);
    {
      Standard_Integer knot = 2;  // the next interior knot to pass
      for (std::size_t k = 1; k < st.size(); ++k) {
        double passed = 0.0;
        while (knot < curve->NbKnots() && curve->Knot(knot) <= st[k].u) {
          passed += 1.0;
          ++knot;
        }
        cum[k] = cum[k - 1] + st[k - 1].d1.Angle(st[k].d1) / PP_PIECE_TURN +
                 passed / PP_PIECE_SPANS;
      }
    }
    const double total_work = cum.back() + 1.0 / PP_PIECE_SPANS;
    std::size_t np = static_cast<std::size_t>(std::ceil(total_work - 1e-9));
    np = std::max<std::size_t>(np, closed_sweep ? 4 : 1);
    std::vector<std::size_t> cuts;
    cuts.push_back(0);
    for (std::size_t j = 1; j < np; ++j) {
      const double target = cum.back() * static_cast<double>(j) / static_cast<double>(np);
      std::size_t k = static_cast<std::size_t>(
          std::lower_bound(cum.begin(), cum.end(), target) - cum.begin());
      k = std::min(std::max(k, cuts.back() + 1), st.size() - 1 - (np - j));
      cuts.push_back(k);
    }
    cuts.push_back(st.size() - 1);
    if (k_seam > 0) {
      const std::size_t ks = static_cast<std::size_t>(k_seam);
      if (std::find(cuts.begin(), cuts.end(), ks) == cuts.end()) {
        cuts.insert(std::upper_bound(cuts.begin(), cuts.end(), ks), ks);
        np = cuts.size() - 1;
      }
    }
    // The loop's last station IS its first (periodic spine): reuse it bit-for-bit so the
    // closing stretch meets the first one exactly.
    if (closed_sweep) {
      const double ulast = st.back().u;
      st.back() = st.front();
      st.back().u = ulast;
    }
    // The guide range for the spine stretch [ua, ub]: the same stretch of the auxiliary
    // spine, four station steps longer at each end so the end sections' normal planes
    // meet it inside its range (a periodic loop guide may run past the seam; an open one
    // is clamped). Kept SHORT so a normal plane cannot reach a far part of the guide.
    const double margin = 4.0 * (u1 - u0) / static_cast<double>(ns);
    auto guide_range = [&](double ua, double ub, double& ga, double& gb) {
      ga = ua - margin;
      gb = ub + margin;
      if (!closed_sweep) {
        ga = std::max(ga, u0);
        gb = std::min(gb, u1);
      }
    };
    if (varying) {
      // Interpolate between consecutive profiles on the exact cubic spine. At every
      // authored point, both adjacent pipe shells share the same oriented boundary.
      std::vector<PipePiece> pieces;
      std::vector<TopoDS_Face> caps;
      for (std::size_t i = 0; i + 1 < params.size(); ++i) {
        const auto a = station_at(params[i]);
        auto b = station_at(params[i + 1]);
        const std::size_t next = (i + 1) % n;
        if (closed && next == 0) {
          b = station_at(params.front());
          b.u = params.back();
        }
        double ga, gb;
        guide_range(a.u, b.u, ga, gb);
        pieces.push_back(pipe_piece(curve, a, b, true, faces[i], guide, ga, gb, &faces[next]));
      }
      if (!closed && pieces.size() > 1) {
        for (std::size_t i : {std::size_t(0), n - 1}) {
          const auto s = station_at(params[i]);
          BRepBuilderAPI_MakeFace cap(TopoDS::Wire(seat_section(faces[i], s.p, s.T, s.X)), Standard_True);
          if (!cap.IsDone()) throw std::runtime_error("could not cap the varying sweep");
          caps.push_back(cap.Face());
        }
      }
      const auto solid = pieces.size() == 1 ? pieces.front().solid : sew_stretches(pieces, caps);
      check_varying_sweep(solid);
      return push(solid, FaceHist::made());
    }
    // The sweep itself is built stretch by stretch whenever there is more than one: one
    // long pipe over many turns (a coil of 10+ turns) makes OCCT's guide law fail.
    std::vector<PipePiece> pieces;
    if (closed_sweep || np > 1) {
      for (std::size_t i = 0; i < np; ++i) {
        double ga = 0.0, gb = 0.0;
        guide_range(st[cuts[i]].u, st[cuts[i + 1]].u, ga, gb);
        pieces.push_back(
            pipe_piece(curve, st[cuts[i]], st[cuts[i + 1]], /*seat_end=*/true, face, guide, ga, gb));
      }
    }

    // ---- global self-intersection: non-adjacent stretches must stay apart ------------
    double reach_max = 0.0;
    for (const gp_XY& q : prof) {
      reach_max = std::max(reach_max, q.Modulus());
    }
    require_stretches_apart(st, cuts, {}, reach_max, closed_sweep,
                            [&](std::size_t, std::size_t a, std::size_t b) {
                              double ga = 0.0, gb = 0.0;
                              guide_range(st[a].u, st[b].u, ga, gb);
                              return pipe_piece(curve, st[a], st[b], /*seat_end=*/false, face,
                                                guide, ga, gb)
                                  .solid;
                            });

    // ---- the sweep ---------------------------------------------------------------------
    TopoDS_Shape solid;
    if (closed_sweep) {
      solid = sew_stretches(pieces, {});
    } else if (np == 1) {
      solid = pipe_piece(curve, st.front(), st.back(), /*seat_end=*/false, face, guide, u0, u1)
                  .solid;
    } else {
      // An open path's two end caps: the profile seated at its first and last station
      // (bit-identical to the stretches' end sections, so they sew exactly).
      std::vector<TopoDS_Face> caps;
      for (const SpineStation* s : {&st.front(), &st.back()}) {
        BRepBuilderAPI_MakeFace cap(TopoDS::Wire(seat_section(face, s->p, s->T, s->X)),
                                    /*OnlyPlane=*/Standard_True);
        if (!cap.IsDone()) {
          throw std::runtime_error("could not build an end cap of the sweep");
        }
        caps.push_back(cap.Face());
      }
      solid = sew_stretches(pieces, caps);
    }
    return push(solid, FaceHist::made());
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT sweep_point_path: ") + e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("sweep_point_path: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT sweep_point_path: unknown C++ exception");
  }
}

// One piece of a segment path's spine, between two joints. Its parameter runs from 0 to
// `length`: the arc length on a line and an arc, the spline's own (from `from` on) else.
struct SegmentPiece {
  enum Kind { Line, Arc, Spline } kind = Line;
  double length = 0.0;
  SpineStation start, end;           // the joints (their `u` the piece's own parameter)
  gp_Ax1 axis;                       // Arc: turned about this ...
  double angle = 0.0;                // ... by this (rad)
  Handle(Geom_BSplineCurve) curve;   // Spline: the whole curve ...
  Handle(Geom_BSplineCurve) guide;   // ... its auxiliary spine ...
  double from = 0.0;                 // ... and where on it the piece starts

  // How the section moves from the piece's start to its parameter `t` (Line, Arc).
  gp_Trsf motion(double t) const {
    gp_Trsf m;
    if (kind == Arc) {
      m.SetRotation(axis, angle * t / length);
    } else {
      m.SetTranslation(gp_Vec(start.T) * t);
    }
    return m;
  }

  SpineStation at(double t) const {
    if (t <= 0.0) return start;
    if (t >= length) return end;
    SpineStation s;
    if (kind == Spline) {
      s = upright_station(curve, from + t, gp_Vec(0.0, 0.0, 1.0));
    } else {
      const gp_Trsf m = motion(t);
      s.p = start.p.Transformed(m);
      s.d1 = start.d1.Transformed(m);
      s.d2 = start.d2.Transformed(m);
      s.T = start.T.Transformed(m);
      s.U = start.U.Transformed(m);
      s.X = start.X.Transformed(m);
    }
    s.u = t;
    return s;
  }

  // The walls between the parameters `a` and `b` (stations of the piece), and `solid` them
  // capped: a prism, a solid of revolution, or the guided pipe along the spline.
  PipePiece sweep(const SpineStation& a, const SpineStation& b, const TopoDS_Face& face,
                  bool solid) const {
    if (kind == Spline) {
      SpineStation sa = a, sb = b;
      sa.u += from;
      sb.u += from;
      // The guide runs a little past both ends, as far as it goes: the end sections' normal
      // planes meet it inside its range.
      const double margin = 4.0 * (b.u - a.u) / PP_MIN_STATIONS;
      return pipe_piece(curve, sa, sb, /*seat_end=*/true, face, guide,
                        std::max(sa.u - margin, guide->FirstParameter()),
                        std::min(sb.u + margin, guide->LastParameter()));
    }
    PipePiece out;
    TopoDS_Shape section = seat_section(face, a.p, a.T, a.X);
    if (solid) {
      BRepBuilderAPI_MakeFace cap(TopoDS::Wire(section), /*OnlyPlane=*/Standard_True);
      if (!cap.IsDone()) throw std::runtime_error("could not build a section of the sweep");
      section = cap.Face();
    }
    TopoDS_Shape swept;
    if (kind == Arc) {
      BRepPrimAPI_MakeRevol revol(section, axis, angle * (b.u - a.u) / length);
      if (revol.IsDone()) swept = revol.Shape();
    } else {
      BRepPrimAPI_MakePrism prism(section, gp_Vec(a.p, b.p));
      if (prism.IsDone()) swept = prism.Shape();
    }
    if (swept.IsNull()) {
      throw std::runtime_error("could not sweep the section along a line or an arc");
    }
    if (solid) {
      out.solid = require_valid_positive_solid(swept);
    } else {
      out.shell = swept;
    }
    return out;
  }
};

std::size_t OcctCtx::sweep_segment_path(std::size_t profile, rust::Slice<const double> joints,
                                        rust::Slice<const std::size_t> kinds,
                                        rust::Slice<const double> data) {
  try {
    // ---- inputs (datum-core checked their form: SegmentSweepSpec::defect) ------------
    const std::size_t n = kinds.size();
    if (n == 0 || joints.size() != 9 * (n + 1)) {
      throw std::runtime_error("malformed segment path");
    }
    std::size_t next = 0;
    auto num = [&]() -> double {
      if (next >= data.size()) throw std::runtime_error("malformed segment path");
      return data[next++];
    };
    auto xyz = [&]() {
      const double x = num(), y = num(), z = num();
      return gp_XYZ(x, y, z);
    };
    const TopoDS_Face face = planar_z0_face(at(profile));
    int nwires = 0;
    for (TopExp_Explorer ex(face, TopAbs_WIRE); ex.More(); ex.Next()) ++nwires;
    if (nwires != 1) {
      throw std::runtime_error("the profile must be a single closed outline (no holes)");
    }
    const std::vector<gp_XY> prof = profile_boundary_points(face);
    if (prof.empty()) throw std::runtime_error("the profile has no boundary");
    double reach_max = 0.0;
    for (const gp_XY& q : prof) {
      reach_max = std::max(reach_max, q.Modulus());
    }

    // ---- the pieces ------------------------------------------------------------------
    auto joint = [&](std::size_t i) {
      auto v = [&](std::size_t k) {
        return gp_XYZ(joints[9 * i + k], joints[9 * i + k + 1], joints[9 * i + k + 2]);
      };
      SpineStation s;
      s.u = 0.0;
      s.p = gp_Pnt(v(0));
      s.X = gp_Dir(v(3));
      s.T = gp_Dir(v(6));
      s.U = s.T.Crossed(s.X);
      s.d1 = gp_Vec(s.T);
      s.d2 = gp_Vec(0.0, 0.0, 0.0);
      return s;
    };
    const auto up = [](double) { return gp_Vec(0.0, 0.0, 1.0); };
    std::vector<SegmentPiece> pieces(n);
    double total = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
      SegmentPiece& pc = pieces[i];
      pc.start = joint(i);
      pc.end = joint(i + 1);
      if (kinds[i] == 0) {
        pc.length = pc.start.p.Distance(pc.end.p);
      } else if (kinds[i] == 1) {
        pc.kind = SegmentPiece::Arc;
        const gp_Pnt centre(xyz());
        pc.axis = gp_Ax1(centre, gp_Dir(xyz()));
        pc.angle = num();
        const double r = centre.Distance(pc.start.p);
        pc.length = r * pc.angle;
        for (SpineStation* s : {&pc.start, &pc.end}) {
          s->d2 = gp_Vec(s->p, centre) / (r * r);
        }
      } else {
        pc.kind = SegmentPiece::Spline;
        const std::size_t count = static_cast<std::size_t>(num());
        pc.from = num();
        pc.length = num() - pc.from;
        const gp_Vec t0(xyz()), t1(xyz());
        std::vector<gp_Pnt> pts;
        std::vector<double> params;
        for (std::size_t k = 0; k < count; ++k) {
          params.push_back(num());
          pts.push_back(gp_Pnt(xyz()));
        }
        pc.curve = interpolate_through(pts, params, false, &t0, &t1);
        if (pc.curve.IsNull()) {
          throw std::runtime_error("could not fit a transition's spline");
        }
        double kappa_max = 0.0;
        for (SpineStation* s : {&pc.start, &pc.end}) {
          const double u = s == &pc.start ? pc.from : pc.from + pc.length;
          gp_Pnt p;
          pc.curve->D2(u, p, s->d1, s->d2);
          if (p.Distance(s->p) > 1e-7) {
            throw std::runtime_error("a transition's spline misses its joint");
          }
          kappa_max = std::max(kappa_max, section_bend(*s).Modulus());
        }
        const double u0 = pc.curve->FirstParameter(), u1 = pc.curve->LastParameter();
        const long spans = static_cast<long>(pc.curve->NbKnots()) - 1;
        const int ng = static_cast<int>(
            std::min<long>(std::max<long>(spans * PP_GUIDE_PER_SPAN, PP_GUIDE_MIN), PP_GUIDE_MAX));
        const double lift =
            kappa_max > 0.0 ? std::min(1.0, std::max(1e-3, 0.05 / kappa_max)) : 1.0;
        pc.guide = upright_guide(pc.curve, u0, u1, ng, lift, false, up);
      }
      pc.start.u = 0.0;
      pc.end.u = pc.length;
      if (!(pc.length > 0.0)) throw std::runtime_error("a piece of the path has no length");
      total += pc.length;
    }

    // ---- stations and stretches: no piece's stretch turns more than PP_PIECE_TURN -----
    std::vector<SpineStation> st{pieces.front().start};
    std::vector<std::size_t> cuts{0};
    std::vector<double> turned{0.0};
    std::vector<std::pair<std::size_t, double>> origin;  // stretch -> its piece, and that's u
    double before = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
      const SegmentPiece& pc = pieces[i];
      // (A transition turns one way, by half a turn at most: the angle between its ends. Cut
      // into equal lengths, the one at its tight end turns nearly twice its share.)
      const bool arc = pc.kind == SegmentPiece::Arc;
      const double turn = arc ? pc.angle : 2.0 * pc.start.T.Angle(pc.end.T);
      const int np = std::max(1, static_cast<int>(std::ceil(turn / PP_PIECE_TURN - 1e-9)));
      const double step = std::max(0.25 * reach_max, total / 20000.0);
      const int per = std::max(4, static_cast<int>(std::ceil(pc.length / np / step)));
      for (int j = 0; j < np; ++j) {
        for (int k = 1; k <= per; ++k) {
          const bool last = j == np - 1 && k == per;
          SpineStation s = last ? pc.end : pc.at(pc.length * (j * per + k) / (np * per));
          s.u += before;
          st.push_back(s);
        }
        turned.push_back(turned.back() + st[cuts.back()].T.Angle(st.back().T));
        cuts.push_back(st.size() - 1);
        origin.emplace_back(i, before);
      }
      before += pc.length;
    }
    // ---- local fold (see sweep_point_path): on an arc the same all along, on a transition
    // worst at its tight end — both among the piece's own ends.
    for (const SegmentPiece& pc : pieces) {
      for (const SpineStation& s : {pc.start, pc.end}) {
        const gp_XY bend = section_bend(s);
        const double kappa = bend.Modulus();
        double reach = 0.0;
        for (const gp_XY& q : prof) reach = std::max(reach, q.Dot(bend));
        if (reach >= 1.0 - 1e-9) throw_fold(s, kappa, reach);
      }
    }
    auto local = [&](std::size_t stretch, std::size_t k) {
      const auto& [i, u0] = origin[stretch];
      const SegmentPiece& pc = pieces[i];
      if (k == cuts[stretch] && (stretch == 0 || origin[stretch - 1].first != i)) return pc.start;
      if (k == cuts[stretch + 1] && (stretch + 1 == origin.size() || origin[stretch + 1].first != i))
        return pc.end;
      SpineStation s = st[k];
      s.u -= u0;
      return s;
    };
    require_stretches_apart(st, cuts, turned, reach_max, /*closed=*/false,
                            [&](std::size_t i, std::size_t a, std::size_t b) {
                              return pieces[origin[i].first]
                                  .sweep(local(i, a), local(i, b), face, /*solid=*/true)
                                  .solid;
                            });

    // ---- the sweep: every piece's walls, sewn on the sections they share --------------
    std::vector<PipePiece> walls;
    for (std::size_t i = 0; i < n; ++i) {
      const SegmentPiece& pc = pieces[i];
      // One face round at most a quarter turn (OCCT's tight box can miss the rim of a longer
      // one, see analytic_sweep_sections); a spline in its stretches.
      std::vector<SpineStation> ends{pc.start};
      if (pc.kind == SegmentPiece::Arc) {
        const int parts = std::max(1, static_cast<int>(std::ceil(pc.angle / M_PI_2 - 1e-9)));
        for (int j = 1; j < parts; ++j) ends.push_back(pc.at(pc.length * j / parts));
      } else if (pc.kind == SegmentPiece::Spline) {
        for (std::size_t j = 1; j < origin.size(); ++j) {
          if (origin[j].first == i && origin[j - 1].first == i) ends.push_back(local(j, cuts[j]));
        }
      }
      ends.push_back(pc.end);
      for (std::size_t j = 0; j + 1 < ends.size(); ++j) {
        walls.push_back(pc.sweep(ends[j], ends[j + 1], face, /*solid=*/false));
      }
    }
    std::vector<TopoDS_Face> caps;
    for (const SpineStation& s : {pieces.front().start, pieces.back().end}) {
      BRepBuilderAPI_MakeFace cap(TopoDS::Wire(seat_section(face, s.p, s.T, s.X)),
                                  /*OnlyPlane=*/Standard_True);
      if (!cap.IsDone()) throw std::runtime_error("could not build an end cap of the sweep");
      caps.push_back(cap.Face());
    }
    return push(sew_stretches(walls, caps, /*fitted_only=*/true), FaceHist::made());
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT sweep_segment_path: ") + e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("sweep_segment_path: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT sweep_segment_path: unknown C++ exception");
  }
}

rust::Vec<double> OcctCtx::sample_point_path_spine(rust::Slice<const double> path_pts,
                                                   bool closed,
                                                   rust::Slice<const double> params) const {
  try {
    if ((path_pts.size() % 3) != 0) {
      throw std::runtime_error("malformed point buffer");
    }
    const std::size_t n = path_pts.size() / 3;
    if (n < (closed ? 3u : 2u)) {
      throw std::runtime_error(closed ? "a closed path needs at least 3 points"
                                      : "an open path needs at least 2 points");
    }
    std::vector<gp_Pnt> pts(n);
    for (std::size_t i = 0; i < n; ++i) {
      const double x = path_pts[3 * i], y = path_pts[3 * i + 1], z = path_pts[3 * i + 2];
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        throw std::runtime_error("point " + std::to_string(i) + " is not finite");
      }
      pts[i] = gp_Pnt(x, y, z);
    }
    // The SAME chord-length parameters and interpolant as sweep_point_path.
    std::vector<double> knots;
    knots.push_back(0.0);
    for (std::size_t i = 1; i < n + (closed ? 1u : 0u); ++i) {
      const double d = pts[i - 1].Distance(pts[i % n]);
      if (d < PP_MIN_SPACING) {
        throw std::runtime_error("points " + std::to_string(i - 1) + " and " +
                                 std::to_string(i % n) + " coincide");
      }
      knots.push_back(knots.back() + d);
    }
    Handle(Geom_BSplineCurve) curve = interpolate_through(pts, knots, closed);
    if (curve.IsNull()) {
      throw std::runtime_error("could not fit a smooth spine through the points");
    }
    const double u0 = curve->FirstParameter();
    const double u1 = curve->LastParameter();
    if (std::fabs(u0 - knots.front()) > 1e-9 ||
        std::fabs(u1 - knots.back()) > 1e-9 * std::max(1.0, knots.back())) {
      throw std::runtime_error("the fitted spine is not on the chord-length parameters");
    }
    rust::Vec<double> out;
    out.reserve(params.size() * 6);
    for (const double u : params) {
      if (!std::isfinite(u) || u < u0 - 1e-9 || u > u1 + 1e-9) {
        throw std::runtime_error("a parameter lies outside the spine's range");
      }
      gp_Pnt p;
      gp_Vec d1;
      curve->D1(std::min(std::max(u, u0), u1), p, d1);
      for (const double v : {p.X(), p.Y(), p.Z(), d1.X(), d1.Y(), d1.Z()}) {
        out.push_back(v);
      }
    }
    return out;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT sample_point_path_spine: ") + e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("sample_point_path_spine: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT sample_point_path_spine: unknown C++ exception");
  }
}

// A finished surface solid must have finite positive volume and no intersecting
// sub-shapes. A BRepCheck alone checks local topology and misses crossing faces.
static TopoDS_Shape checked_surface_solid(TopoDS_Shape shape) {
  if (shape.IsNull() || shape.ShapeType() != TopAbs_SOLID) {
    throw std::runtime_error("the surfaces did not produce one solid");
  }
  TopExp_Explorer shells(shape, TopAbs_SHELL);
  if (!shells.More() || !BRep_Tool::IsClosed(shells.Current())) {
    throw std::runtime_error("the solid has an open or missing shell");
  }
  shells.Next();
  if (shells.More()) throw std::runtime_error("the solid contains more than one shell");
  shape = require_valid_positive_solid(shape);
  BOPAlgo_ArgumentAnalyzer check;
  check.SetShape1(shape);
  check.SelfInterMode() = Standard_True;
  check.Perform();
  if (check.HasErrors() || check.HasFaulty()) {
    throw std::runtime_error("the solid intersects itself or its intersection check failed");
  }
  return shape;
}

std::size_t OcctCtx::stitch(rust::Slice<const std::size_t> faces) {
  try {
    if (faces.size() < 2 || faces.size() > 256) {
      throw std::runtime_error("stitch needs 2 to 256 patches");
    }
    BRepBuilderAPI_Sewing sewing(1e-6);
    sewing.SetMaxTolerance(1e-6);
    std::vector<HistOperand> operands;
    for (const auto id : faces) {
      const auto& face = at(id);
      if (face.IsNull() || face.ShapeType() != TopAbs_FACE) {
        throw std::runtime_error("stitch requires surface faces");
      }
      operands.emplace_back(id, private_operand(face, "stitch"));
      sewing.Add(operands.back().second);
    }
    sewing.Perform();
    if (sewing.NbFreeEdges() || sewing.NbMultipleEdges() || sewing.NbDeletedFaces()) {
      throw std::runtime_error("sewing left " + std::to_string(sewing.NbFreeEdges()) +
        " free edges, " + std::to_string(sewing.NbMultipleEdges()) + " non-manifold edges and " +
        std::to_string(sewing.NbDeletedFaces()) + " deleted faces");
    }
    const auto& sewn = sewing.SewedShape();
    if (sewn.IsNull() || sewn.ShapeType() != TopAbs_SHELL || !BRep_Tool::IsClosed(sewn)) {
      throw std::runtime_error("the patches do not form one closed shell");
    }
    TopTools_IndexedMapOfShape retained;
    TopExp::MapShapes(sewn, TopAbs_FACE, retained);
    if (static_cast<std::size_t>(retained.Extent()) != faces.size()) {
      throw std::runtime_error("the shell does not contain every supplied patch exactly once");
    }
    BRepBuilderAPI_MakeSolid make(TopoDS::Shell(sewn));
    if (!make.IsDone()) throw std::runtime_error("could not make a solid from the sewn shell");
    auto solid = make.Solid();
    if (!BRepLib::OrientClosedSolid(solid)) {
      throw std::runtime_error("the sewn shell has no consistent inside and outside");
    }
    const TopoDS_Shape result = checked_surface_solid(solid);
    return push(result, face_table(result, operands,
                                   [&](const TopoDS_Shape& face, const auto& take) {
                                     take(face);
                                     take(sewing.Modified(face));
                                     take(sewing.ModifiedSubShape(face));
                                   }));
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT stitch: ") + e.GetMessageString());
  }
}

std::size_t OcctCtx::thicken(std::size_t id, double distance) {
  try {
    const auto& face = at(id);
    if (face.IsNull() || face.ShapeType() != TopAbs_FACE || !std::isfinite(distance) ||
        distance == 0.0) {
      throw std::runtime_error("thicken requires one face and a finite nonzero offset");
    }
    BRepOffsetAPI_MakeThickSolid make;
    const TopoDS_Shape patch = private_operand(face, "thicken");
    make.MakeThickSolidBySimple(patch, distance);
    if (!make.IsDone()) throw std::runtime_error("could not offset and close the patch");
    const TopoDS_Shape result = checked_surface_solid(make.Shape());
    // The patch itself is one wall of the solid, kept or rebuilt on the same surface object.
    // (The builder's Modified names the offset wall, which lies on a surface of its own.)
    TopLoc_Location patch_at;
    const Handle(Geom_Surface) surface = BRep_Tool::Surface(TopoDS::Face(patch), patch_at);
    return push(result, face_table(result, {{id, patch}},
                                   [&](const TopoDS_Shape&, const auto& take) {
                                     for (TopExp_Explorer ex(result, TopAbs_FACE); ex.More();
                                          ex.Next()) {
                                       TopLoc_Location at;
                                       if (BRep_Tool::Surface(TopoDS::Face(ex.Current()), at) ==
                                           surface) {
                                         take(ex.Current());
                                       }
                                     }
                                   }));
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT thicken: ") + e.GetMessageString());
  }
}

std::size_t OcctCtx::loft(rust::Slice<const std::size_t> sections, bool check_intersections) {
  try {
    // A loft needs >= 2 sections to blend. The lowerer already rejects a <2-section
    // loft (E0442), but the boundary re-guards so a direct caller cannot FAULT the
    // kernel.
    if (sections.size() < 2) {
      throw std::runtime_error("loft: needs at least two sections");
    }
    BRepOffsetAPI_ThruSections mk(/*isSolid=*/Standard_True, /*ruled=*/Standard_False);
    int first_edge_count = 0;
    bool matching_counts = true;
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
      const TopoDS_Wire wire = TopoDS::Wire(wexp.Current());
      if (check_intersections) {
        int n = 0;
        for (TopExp_Explorer edge(wire, TopAbs_EDGE); edge.More(); edge.Next()) ++n;
        if (i == 0) first_edge_count = n;
        else if (n != first_edge_count) matching_counts = false;
      }
      mk.AddWire(wire);
    }
    if (check_intersections) {
      // The stations can be uneven and closely spaced. A high-degree fit can fold
      // between them even when the sections vary smoothly. Interpolate cubically.
      mk.SetMaxDegree(3);
      // Preserve authored edge correspondence (including each spline landmark);
      // reseaming against adjacent wires can twist the skin. With unequal edge
      // counts the compatibility pass subdivides wires to make them match.
      mk.CheckCompatibility(!matching_counts);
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
    if (check_intersections) {
      solid = checked_surface_solid(solid);
    }
    return push(solid, FaceHist::made());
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
    return push(comp, FaceHist::shared({parts.begin(), parts.end()}));
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT compound: ") +
                             e.GetMessageString());
  } catch (const std::exception&) {
    throw;  // already a clear std::runtime_error (e.g. a stale arena handle)
  } catch (...) {
    throw std::runtime_error("OCCT compound: unknown C++ exception");
  }
}

// One probe vertex per PIECE of `s`: the first vertex of every solid, and of every
// maximal non-solid member of its compound tree (a shell, face, wire, edge or vertex that
// no solid holds). A compound's own nesting is walked, never probed.
void collect_piece_probes(const TopoDS_Shape& s, std::vector<gp_Pnt>& probes) {
  if (s.IsNull()) {
    return;
  }
  const TopAbs_ShapeEnum t = s.ShapeType();
  if (t == TopAbs_COMPOUND) {
    for (TopoDS_Iterator it(s); it.More(); it.Next()) {
      collect_piece_probes(it.Value(), probes);
    }
    return;
  }
  if (t == TopAbs_COMPSOLID) {
    for (TopExp_Explorer si(s, TopAbs_SOLID); si.More(); si.Next()) {
      collect_piece_probes(si.Current(), probes);
    }
    return;
  }
  TopExp_Explorer vx(s, TopAbs_VERTEX);
  if (vx.More()) {
    probes.push_back(BRep_Tool::Pnt(TopoDS::Vertex(vx.Current())));
  }
}

// Whether a solid bounded by the non-solid faces of `outer` holds a point of `near`; defined
// with `path_solids` below.
static bool meshes_hold(const TopoDS_Shape& outer, const std::vector<gp_Pnt>& near);

// The boundary atoms of a shape in a box tree, the proof that a point lies outside every
// closed solid of it, and the proven box of one solid of it; defined with `boundaries_apart`
// below.
struct BoundaryIndex;
static bool ray_clear(const BoundaryIndex& index, const gp_Pnt& p);
static bool solid_box(const BoundaryIndex& index, const TopoDS_Shape& solid,
                      std::array<double, 6>& box);

// Whether every shell of the solid `s` is closed (no free edge): the solid's boundary then
// separates a bounded inside from the outside.
static bool shells_closed(const TopoDS_Shape& s) {
  bool any = false;
  for (TopExp_Explorer sh(s, TopAbs_SHELL); sh.More(); sh.Next()) {
    any = true;
    if (!BRep_Tool::IsClosed(sh.Current())) {
      return false;
    }
  }
  return any;
}

// Whether a SOLID of `outer` holds a piece of `inner` whose boundary is apart from it —
// i.e. that piece lies wholly INSIDE the solid. Called only once the two boundaries are
// known to be apart (a positive boundary distance), so each piece of `inner` (a solid, or
// a member no solid holds) is either wholly inside one solid of `outer` or wholly outside
// all of them, and ONE vertex per piece decides it. A vertex outside `outer`'s box is outside
// without a classifier (as ever). With the boundary index `outer_index` of `outer`, so is a
// vertex outside one solid's PROVEN box (`solid_box`: a bounded solid lies in the hull of its
// faces) for that solid, and a vertex with a free ray (`ray_clear`) for a solid whose shells are
// closed. The classifier of a solid (dear to build for a big plate: its tree of every face and
// edge) is built only for a vertex left over.
bool holds_inside(const TopoDS_Shape& outer, const TopoDS_Shape& inner,
                         const BoundaryIndex* outer_index = nullptr) {
  std::vector<gp_Pnt> probes;
  collect_piece_probes(inner, probes);
  Bnd_Box ob;
  add_box(outer, ob);
  std::vector<gp_Pnt> near;
  for (const gp_Pnt& p : probes) {
    if (!ob.IsOut(p)) {
      near.push_back(p);
    }
  }
  if (near.empty()) {
    return false;
  }
  // -1 = not yet asked, 0 = no free ray, 1 = a free ray: outside every closed solid.
  std::vector<int> free_ray(near.size(), outer_index != nullptr ? -1 : 0);
  for (TopExp_Explorer so(outer, TopAbs_SOLID); so.More(); so.Next()) {
    std::array<double, 6> sb{};
    const bool boxed = outer_index != nullptr && solid_box(*outer_index, so.Current(), sb);
    int closed = -1;  // `shells_closed`, asked once a vertex needs it
    std::unique_ptr<SolidSide> side;
    for (std::size_t k = 0; k < near.size(); ++k) {
      const gp_Pnt& p = near[k];
      if (boxed && !(p.X() >= sb[0] && p.X() <= sb[3] && p.Y() >= sb[1] && p.Y() <= sb[4] &&
                     p.Z() >= sb[2] && p.Z() <= sb[5])) {
        continue;
      }
      if (free_ray[k] != 0) {
        if (closed < 0) {
          closed = shells_closed(so.Current()) ? 1 : 0;
        }
        if (closed == 1) {
          if (free_ray[k] < 0) {
            free_ray[k] = ray_clear(*outer_index, p) ? 1 : 0;
          }
          if (free_ray[k] == 1) {
            continue;
          }
        }
      }
      if (!side) {
        side = std::make_unique<SolidSide>(so.Current());
      }
      const TopAbs_State at = side->of(p, 1.0e-7);
      if (at == TopAbs_IN || at == TopAbs_ON) {
        return true;
      }
    }
  }
  // Faces outside any solid (an imported STL): the solids they bound hold probes too.
  return TopExp_Explorer(outer, TopAbs_FACE, TopAbs_SOLID).More() && meshes_hold(outer, near);
}

// ---- the boundary-gap engine -------------------------------------------------------------
// BRepExtrema_DistShapeShape — the body of `boundary_gap` and `distance_of` — is the minimum
// of BRepExtrema_DistanceSS over every vertex / edge / face pair whose boxes come close. Nearly
// all of its time goes to work that depends on ONE face and is redone for every pair the face
// is in: the face's UV bounds (BRepTools::UVBounds — for a plane, every edge's pcurve
// projected anew, up to three times per edge-face pair) and its 2D classifier
// (BRepTopAdaptor_FClass2d, built per edge-face pair). Two placed bodies of 100 + 40 faces
// spend ~95 % of a 130 ms gap there.
//
// This engine runs the SAME algorithm — the same stages in the same order, the same pair
// lists sorted the same way, the same task split (by the size of OCCT's default thread pool,
// never by which threads are free), the same early stops, tolerance rules and per-task
// reductions, and the same OCCT extrema and classifier calls with the same arguments — but
// computes those two per-face results once per query and reuses them. Both are pure functions
// of the face, so every distance it returns is the bit BRepExtrema_DistShapeShape returns.
// It is written against OCCT 7.9.2's sources (BRepExtrema_DistShapeShape,
// BRepExtrema_DistanceSS, BRepExtrema_ExtPF / ExtCF / ExtFF, BRepAdaptor_Surface,
// GeomAdaptor_Surface's loading, BRepTopAdaptor_FClass2d::Perform — the same in 7.9.3) and
// enabled only on those versions: any other measures with BRepExtrema_DistShapeShape until
// its sources are checked again. Whatever it does not replicate — pairs without a face (vertex-vertex,
// vertex-edge, edge-edge), faces without a known surface, edges without a 3D curve, infinite
// faces — it hands to OCCT's own BRepExtrema_DistanceSS for that pair; a bare solid (OCCT's
// inner-solution pass) or a shape without vertices goes to BRepExtrema_DistShapeShape whole,
// and so does the whole query on ANY exception, so a failure is OCCT's own failure.
#if OCC_VERSION_HEX >= 0x070902 && OCC_VERSION_HEX <= 0x070903
#define DATUM_GAP_ENGINE 1
#else
#define DATUM_GAP_ENGINE 0
#endif

// Tests measure the same query through the engine and through BRepExtrema_DistShapeShape
// (`set_gap_reference`): `true` sends this thread's gaps to BRepExtrema_DistShapeShape.
static thread_local bool t_gap_reference = false;

void set_gap_reference(bool on) { t_gap_reference = on; }

// The queries the gap engine has measured on this thread (tests: it did, not OCCT).
static thread_local std::uint64_t t_gap_engine_queries = 0;

std::uint64_t gap_engine_queries() { return t_gap_engine_queries; }

// Whether this thread's distances may spread over OCCT's thread pool (BRepExtrema's
// SetMultiThread): yes, except on the worker of a batch whose workers already keep every
// core busy (`pair_query`, `exact_pairs`) — there it only oversubscribes them. The value
// never depends on it: the work is cut by the size of OCCT's default pool, never by which
// threads run it.
static thread_local bool t_kernel_parallel = true;

// `t_kernel_parallel` set for one scope.
struct KernelParallel {
  bool saved;
  explicit KernelParallel(bool on) noexcept : saved(t_kernel_parallel) { t_kernel_parallel = on; }
  ~KernelParallel() { t_kernel_parallel = saved; }
  KernelParallel(const KernelParallel&) = delete;
  KernelParallel& operator=(const KernelParallel&) = delete;
};

#if DATUM_GAP_ENGINE
namespace gap_engine {

// BRepExtrema_DistShapeShape's default deflection (myEps) — the tolerance of every distance
// comparison below.
static constexpr double kEps = Precision::Confusion();

enum class Kind { Vertex, Edge, Face };

// One face's per-query memo: its UV bounds, built on first use (by whichever task needs them
// first) and read-only after, and its BRepTopAdaptor_FClass2d — ONE PER THREAD: its Perform is
// const but not safe to call from two threads at once (the NCollection_Sequence it reads moves
// a cached cursor), so every thread classifying on the face builds its own (on one thread, one
// per query).
struct FaceMemo {
  std::mutex lock;
  std::atomic<bool> has_uv{false};
  double uv[4] = {0.0, 0.0, 0.0, 0.0}; // BRepTools::UVBounds: UMin, UMax, VMin, VMax
  std::vector<std::pair<std::thread::id, std::unique_ptr<BRepTopAdaptor_FClass2d>>> classifiers;
  // A surface BRepAdaptor_Surface knows (not null, not GeomAbs_OtherSurface): only such a
  // face is measured here; a pair with any other face goes to OCCT.
  bool plain = false;
  // BRep_Tool::NaturalRestriction, and then whether a surface bound is infinite —
  // TRIM_INFINIT_FACE's first test.
  bool natural = false;
  bool natural_infinite = false;
};

// One operand: BRepExtrema_DistShapeShape's decomposition (TopExp::MapShapes) and boxes
// (BRepBndLib::Add per sub-shape), in the same index order.
struct Side {
  TopTools_IndexedMapOfShape vertices, edges, faces;
  std::vector<Bnd_Box> vertex_boxes, edge_boxes, face_boxes; // index i at [i - 1]
  std::unique_ptr<FaceMemo[]> memos;

  explicit Side(const TopoDS_Shape& s) {
    TopExp::MapShapes(s, TopAbs_VERTEX, vertices);
    TopExp::MapShapes(s, TopAbs_EDGE, edges);
    TopExp::MapShapes(s, TopAbs_FACE, faces);
    boxes(vertices, vertex_boxes);
    boxes(edges, edge_boxes);
    boxes(faces, face_boxes);
    memos.reset(new FaceMemo[static_cast<std::size_t>(faces.Extent())]);
    for (int i = 1; i <= faces.Extent(); ++i) {
      const TopoDS_Face& f = TopoDS::Face(faces(i));
      FaceMemo& m = memos[static_cast<std::size_t>(i - 1)];
      TopLoc_Location loc;
      const Handle(Geom_Surface)& surface = BRep_Tool::Surface(f, loc);
      m.plain = !surface.IsNull() &&
                GeomAdaptor_Surface(surface).GetType() != GeomAbs_OtherSurface;
      if (m.plain && BRep_Tool::NaturalRestriction(f)) {
        m.natural = true;
        double u1 = 0.0, u2 = 0.0, v1 = 0.0, v2 = 0.0;
        BRep_Tool::Surface(f)->Bounds(u1, u2, v1, v2);
        m.natural_infinite = Precision::IsInfinite(u1) || Precision::IsInfinite(u2) ||
                             Precision::IsInfinite(v1) || Precision::IsInfinite(v2);
      }
    }
  }

  static void boxes(const TopTools_IndexedMapOfShape& map, std::vector<Bnd_Box>& out) {
    out.reserve(static_cast<std::size_t>(map.Extent()));
    for (int i = 1; i <= map.Extent(); ++i) {
      Bnd_Box box;
      add_box(map(i), box);
      out.push_back(box);
    }
  }

  const TopTools_IndexedMapOfShape& map(Kind k) const {
    return k == Kind::Vertex ? vertices : k == Kind::Edge ? edges : faces;
  }
  const std::vector<Bnd_Box>& box_list(Kind k) const {
    return k == Kind::Vertex ? vertex_boxes : k == Kind::Edge ? edge_boxes : face_boxes;
  }
  FaceMemo& memo(int i) const { return memos[static_cast<std::size_t>(i - 1)]; }
};

// BRepTools::UVBounds(f), once per face.
static const double* uv_bounds(FaceMemo& m, const TopoDS_Face& f) {
  if (!m.has_uv.load(std::memory_order_acquire)) {
    std::lock_guard<std::mutex> guard(m.lock);
    if (!m.has_uv.load(std::memory_order_relaxed)) {
      BRepTools::UVBounds(f, m.uv[0], m.uv[1], m.uv[2], m.uv[3]);
      m.has_uv.store(true, std::memory_order_release);
    }
  }
  return m.uv;
}

// BRepTopAdaptor_FClass2d(f, BRep_Tool::Tolerance(f)) — BRepExtrema_ExtCF's classifier —
// once per face and thread (see FaceMemo). The object stays where it was built (a vector of
// owners may move, not what they own) until the query ends.
static const BRepTopAdaptor_FClass2d& face_classifier(FaceMemo& m, const TopoDS_Face& f) {
  const std::thread::id me = std::this_thread::get_id();
  {
    std::lock_guard<std::mutex> guard(m.lock);
    for (const auto& own : m.classifiers) {
      if (own.first == me) {
        return *own.second;
      }
    }
  }
  auto built = std::make_unique<BRepTopAdaptor_FClass2d>(f, BRep_Tool::Tolerance(f));
  const BRepTopAdaptor_FClass2d& mine = *built;
  std::lock_guard<std::mutex> guard(m.lock);
  m.classifiers.emplace_back(me, std::move(built));
  return mine;
}

// `BRepAdaptor_Surface surf(f)` (restricted to the face's UV bounds), with the bounds given:
// BRepAdaptor_Surface::Initialize(f, Standard_True) is Initialize(f, Standard_False) — face,
// transformation — and a GeomAdaptor_Surface loaded with the bounds in place of the
// unbounded one. The face is a plain one (its surface is not null).
static void restricted_surface(BRepAdaptor_Surface& surf, const TopoDS_Face& f, const double* uv) {
  surf.Initialize(f, Standard_False);
  TopLoc_Location loc;
  const Handle(Geom_Surface)& surface = BRep_Tool::Surface(f, loc);
  surf.ChangeSurface() = GeomAdaptor_Surface(surface, uv[0], uv[1], uv[2], uv[3]);
}

// BRepExtrema_DistanceSS's TRI_SOLUTION: `p` is not within Precision::Confusion() of a
// point already found.
static bool new_point(const std::vector<gp_Pnt>& found, const gp_Pnt& p) {
  for (const gp_Pnt& q : found) {
    if (q.Distance(p) <= Precision::Confusion()) {
      return false;
    }
  }
  return true;
}

// BRepExtrema_DistanceSS's isOnBoundary.
static bool on_edge_boundary(const TopoDS_Edge& e, const gp_Pnt& p, double t, double ptol) {
  for (TopoDS_Iterator it(e); it.More(); it.Next()) {
    const TopoDS_Vertex& v = TopoDS::Vertex(it.Value());
    const double vt = BRep_Tool::Parameter(v, e);
    if (Abs(vt - t) < ptol && BRep_Tool::Pnt(v).Distance(p) < BRep_Tool::Tolerance(v)) {
      return true;
    }
  }
  return false;
}

// One BRepExtrema_DistanceSS: in, the reference distance; out, DistValue(), IsDone() and the
// distances of Seq1Value() in order (all the final count of solutions depends on).
struct PairResult {
  double dist = 0.0;
  bool done = false;
  std::vector<double> sols;
};

static void occt_pair(const TopoDS_Shape& s1, const TopoDS_Shape& s2, const Bnd_Box& b1,
                      const Bnd_Box& b2, PairResult& r) {
  BRepExtrema_DistanceSS tool(s1, s2, b1, b2, r.dist, kEps);
  r.dist = tool.DistValue();
  r.done = tool.IsDone();
  if (r.done) {
    for (BRepExtrema_SeqOfSolution::Iterator it(tool.Seq1Value()); it.More(); it.Next()) {
      r.sols.push_back(it.Value().Dist());
    }
  }
}

// BRepExtrema_ExtPF(point, face, MINMAX, Grad): the point-surface extrema on the face's UV
// bounds the face holds (ON or IN).
struct PointFace {
  bool done = false;
  std::vector<double> sq;
  std::vector<Extrema_POnSurf> points;
};

static void point_face(const gp_Pnt& p, const TopoDS_Face& f, const double* uv, PointFace& out) {
  BRepAdaptor_Surface surf;
  surf.Initialize(f, Standard_False);
  const double tol = Min(BRep_Tool::Tolerance(f), Precision::Confusion());
  const double tol_u = Max(surf.UResolution(tol), Precision::PConfusion());
  const double tol_v = Max(surf.VResolution(tol), Precision::PConfusion());
  Extrema_ExtPS ext;
  ext.SetFlag(Extrema_ExtFlag_MINMAX);
  ext.SetAlgo(Extrema_ExtAlgo_Grad);
  ext.Initialize(surf, uv[0], uv[1], uv[2], uv[3], tol_u, tol_v);
  ext.Perform(p);
  out.done = ext.IsDone();
  if (!out.done) {
    return;
  }
  BRepClass_FaceClassifier classifier;
  const double face_tol = BRep_Tool::Tolerance(f);
  for (int i = 1; i <= ext.NbExt(); ++i) {
    double u = 0.0, v = 0.0;
    ext.Point(i).Parameter(u, v);
    classifier.Perform(f, gp_Pnt2d(u, v), face_tol);
    const TopAbs_State state = classifier.State();
    if (state == TopAbs_ON || state == TopAbs_IN) {
      out.sq.push_back(ext.SquareDistance(i));
      out.points.push_back(ext.Point(i));
    }
  }
}

// The smallest square distance, as a distance (DistanceSS's "Search minimum distance").
static double least(const std::vector<double>& sq) {
  double d = sq[0];
  for (std::size_t i = 1; i < sq.size(); ++i) {
    if (sq[i] < d) {
      d = sq[i];
    }
  }
  return sqrt(d);
}

// BRepExtrema_DistanceSS::Perform(vertex, face).
static void vertex_face(const TopoDS_Vertex& vertex, const TopoDS_Face& f, FaceMemo& m,
                        PairResult& r) {
  PointFace ext;
  point_face(BRep_Tool::Pnt(vertex), f, uv_bounds(m, f), ext);
  if (!ext.done || ext.sq.empty()) {
    return;
  }
  const double dmin = least(ext.sq);
  if (!((dmin < r.dist - kEps) || (fabs(dmin - r.dist) < kEps))) {
    return;
  }
  BRepClass_FaceClassifier classifier;
  const double tol = BRep_Tool::Tolerance(f);
  std::vector<gp_Pnt> on_face;
  for (std::size_t i = 0; i < ext.sq.size(); ++i) {
    if (fabs(dmin - sqrt(ext.sq[i])) < kEps) {
      const gp_Pnt pt = ext.points[i].Value();
      if (new_point(on_face, pt)) {
        double u = 0.0, v = 0.0;
        ext.points[i].Parameter(u, v);
        classifier.Perform(f, gp_Pnt2d(u, v), tol);
        if (classifier.State() == TopAbs_IN) {
          if (r.dist > dmin) {
            r.dist = dmin;
          }
          r.done = true;
          r.sols.push_back(dmin);
          on_face.push_back(pt);
        }
      }
    }
  }
}

// BRepExtrema_DistanceSS::Perform(edge, face) — the edge not degenerated, geometric, with a
// 3D curve; the face plain and not trimmed by TRIM_INFINIT_FACE.
static void edge_face(const TopoDS_Edge& e, const TopoDS_Face& f, FaceMemo& m, PairResult& r) {
  BRepClass_FaceClassifier classifier;
  const double* uv = uv_bounds(m, f);

  // BRepExtrema_ExtCF ext(e, f): Initialize ...
  BRepAdaptor_Surface surf;
  restricted_surface(surf, f, uv);
  BRepAdaptor_Curve edge_curve(e);
  Handle(BRepAdaptor_Surface) hs = new BRepAdaptor_Surface(surf);
  double tol_s = Min(BRep_Tool::Tolerance(f), Precision::Confusion());
  tol_s = Min(surf.UResolution(tol_s), surf.VResolution(tol_s));
  tol_s = Max(tol_s, Precision::PConfusion());
  double tol_c = Min(BRep_Tool::Tolerance(e), Precision::Confusion());
  tol_c = edge_curve.Resolution(tol_c);
  tol_c = Max(tol_c, Precision::PConfusion());
  Extrema_ExtCS ext;
  ext.Initialize(*hs, uv[0], uv[1], uv[2], uv[3], tol_c, tol_s);
  // ... and Perform.
  double c1 = 0.0, c2 = 0.0;
  BRep_Tool::Range(e, c1, c2);
  BRepAdaptor_Curve curve(e);
  Handle(BRepAdaptor_Curve) hc = new BRepAdaptor_Curve(curve);
  ext.Perform(*hc, c1, c2);
  std::vector<double> sq;
  std::vector<Extrema_POnCurv> on_c;
  std::vector<Extrema_POnSurf> on_s;
  if (ext.IsDone() && !ext.IsParallel()) {
    const BRepTopAdaptor_FClass2d& holds = face_classifier(m, f);
    for (int i = 1; i <= ext.NbExt(); ++i) {
      Extrema_POnCurv p1;
      Extrema_POnSurf p2;
      ext.Points(i, p1, p2);
      double u = 0.0, v = 0.0;
      p2.Parameter(u, v);
      const TopAbs_State state = holds.Perform(gp_Pnt2d(u, v), Standard_False);
      if (state == TopAbs_ON || state == TopAbs_IN) {
        sq.push_back(ext.SquareDistance(i));
        on_c.push_back(p1);
        on_s.push_back(p2);
      }
    }
  }

  if (!sq.empty()) {
    const double dmin = least(sq);
    if ((dmin < r.dist - kEps) || (fabs(dmin - r.dist) < kEps)) {
      const double tol = BRep_Tool::Tolerance(f);
      std::vector<gp_Pnt> found_e, found_f;
      for (std::size_t i = 0; i < sq.size(); ++i) {
        if (fabs(dmin - sqrt(sq[i])) < kEps) {
          const gp_Pnt pt1 = on_c[i].Value();
          const gp_Pnt pt2 = on_s[i].Value();
          if (new_point(found_e, pt1) || new_point(found_f, pt2)) {
            const double t1 = on_c[i].Parameter();
            if (!on_edge_boundary(e, pt1, t1, Precision::PConfusion())) {
              double u = 0.0, v = 0.0;
              on_s[i].Parameter(u, v);
              classifier.Perform(f, gp_Pnt2d(u, v), tol);
              if (classifier.State() == TopAbs_IN) {
                if (r.dist > dmin) {
                  r.dist = dmin;
                }
                r.done = true;
                r.sols.push_back(dmin);
                found_e.push_back(pt1);
                found_f.push_back(pt2);
              }
            }
          }
        }
      }
    }
  }

  // A C0 edge: its C1 breaks against the face too.
  double first = 0.0, last = 0.0;
  const Handle(Geom_Curve) c3d = BRep_Tool::Curve(e, first, last);
  if (c3d->Continuity() != GeomAbs_C0) {
    return;
  }
  std::vector<double> c0;
  GeomAdaptor_Curve gc(c3d, first, last);
  const int intervals = gc.NbIntervals(GeomAbs_C1);
  TColStd_Array1OfReal breaks(1, 1 + intervals);
  gc.Intervals(breaks, GeomAbs_C1);
  const double tol = BRep_Tool::Tolerance(f);
  for (int i = 1; i <= breaks.Length(); ++i) {
    const gp_Pnt p = gc.Value(breaks(i));
    PointFace pf;
    point_face(p, f, uv, pf);
    if (!pf.done || pf.sq.empty()) {
      continue;
    }
    const double dmin = least(pf.sq);
    if ((dmin < r.dist - kEps) || (fabs(dmin - r.dist) < kEps)) {
      for (std::size_t k = 0; k < pf.sq.size(); ++k) {
        if (fabs(dmin - sqrt(pf.sq[k])) < kEps) {
          double u = 0.0, v = 0.0;
          pf.points[k].Parameter(u, v);
          classifier.Perform(f, gp_Pnt2d(u, v), tol);
          if (classifier.State() == TopAbs_IN) {
            if (r.dist > dmin) {
              r.dist = dmin;
            }
            r.done = true;
            c0.push_back(dmin);
          }
        }
      }
    }
  }
  for (const double d : c0) { // MIN_SOLUTION
    if (fabs(d - r.dist) < kEps) {
      r.sols.push_back(d);
    }
  }
}

// BRepExtrema_DistanceSS::Perform(face, face) — both faces plain.
static void face_face(const TopoDS_Face& f1, FaceMemo& m1, const TopoDS_Face& f2, FaceMemo& m2,
                      PairResult& r) {
  // BRepExtrema_ExtFF ext(f1, f2): Initialize(f2) ...
  const double* uv2 = uv_bounds(m2, f2);
  BRepAdaptor_Surface surf2;
  restricted_surface(surf2, f2, uv2);
  Handle(BRepAdaptor_Surface) hs2 = new BRepAdaptor_Surface(surf2);
  double tol = Min(BRep_Tool::Tolerance(f2), Precision::Confusion());
  tol = Min(surf2.UResolution(tol), surf2.VResolution(tol));
  tol = Max(tol, Precision::PConfusion());
  Extrema_ExtSS ext;
  ext.Initialize(*hs2, uv2[0], uv2[1], uv2[2], uv2[3], tol);
  // ... and Perform(f1, f2).
  const double* uv1 = uv_bounds(m1, f1);
  BRepAdaptor_Surface surf1;
  restricted_surface(surf1, f1, uv1);
  Handle(BRepAdaptor_Surface) hs1 = new BRepAdaptor_Surface(surf1);
  double tol1 = Min(BRep_Tool::Tolerance(f1), Precision::Confusion());
  tol1 = Min(surf1.UResolution(tol1), surf1.VResolution(tol1));
  tol1 = Max(tol1, Precision::PConfusion());
  ext.Perform(*hs1, uv1[0], uv1[1], uv1[2], uv1[3], tol1);
  if (!ext.IsDone() || ext.IsParallel()) {
    return;
  }
  std::vector<double> sq;
  std::vector<Extrema_POnSurf> on_1, on_2;
  {
    BRepClass_FaceClassifier classifier;
    const double tol2 = BRep_Tool::Tolerance(f2);
    for (int i = 1; i <= ext.NbExt(); ++i) {
      Extrema_POnSurf p1, p2;
      ext.Points(i, p1, p2);
      double u = 0.0, v = 0.0;
      p1.Parameter(u, v);
      classifier.Perform(f1, gp_Pnt2d(u, v), tol1);
      const TopAbs_State state1 = classifier.State();
      if (state1 == TopAbs_ON || state1 == TopAbs_IN) {
        p2.Parameter(u, v);
        classifier.Perform(f2, gp_Pnt2d(u, v), tol2);
        const TopAbs_State state2 = classifier.State();
        if (state2 == TopAbs_ON || state2 == TopAbs_IN) {
          sq.push_back(ext.SquareDistance(i));
          on_1.push_back(p1);
          on_2.push_back(p2);
        }
      }
    }
  }
  if (sq.empty()) {
    return;
  }
  const double dmin = least(sq);
  if (!((dmin < r.dist - kEps) || (fabs(dmin - r.dist) < kEps))) {
    return;
  }
  const double tol_1 = BRep_Tool::Tolerance(f1);
  const double tol_2 = BRep_Tool::Tolerance(f2);
  BRepClass_FaceClassifier classifier;
  std::vector<gp_Pnt> found_1, found_2;
  for (std::size_t i = 0; i < sq.size(); ++i) {
    if (fabs(dmin - sqrt(sq[i])) < kEps) {
      const gp_Pnt pt1 = on_1[i].Value();
      const gp_Pnt pt2 = on_2[i].Value();
      if (new_point(found_1, pt1) || new_point(found_2, pt2)) {
        double u1 = 0.0, v1 = 0.0;
        on_1[i].Parameter(u1, v1);
        classifier.Perform(f1, gp_Pnt2d(u1, v1), tol_1);
        if (classifier.State() == TopAbs_IN) {
          double u2 = 0.0, v2 = 0.0;
          on_2[i].Parameter(u2, v2);
          classifier.Perform(f2, gp_Pnt2d(u2, v2), tol_2);
          if (classifier.State() == TopAbs_IN) {
            if (r.dist > dmin) {
              r.dist = dmin;
            }
            r.done = true;
            r.sols.push_back(dmin);
            found_1.push_back(pt1);
            found_2.push_back(pt2);
          }
        }
      }
    }
  }
}

// TRIM_INFINIT_FACE would replace the face (or the edge has no 3D curve, or the face is not
// plain): BRepExtrema_DistanceSS measures this edge-face pair itself.
static bool edge_face_to_occt(const TopoDS_Edge& e, const TopoDS_Face& f, FaceMemo& m) {
  if (!m.plain || !BRep_Tool::IsGeometric(e)) {
    return true;
  }
  TopLoc_Location loc;
  double first = 0.0, last = 0.0;
  if (BRep_Tool::Curve(e, loc, first, last).IsNull()) {
    return true;
  }
  if (m.natural) {
    return m.natural_infinite;
  }
  const double* uv = uv_bounds(m, f);
  return Precision::IsInfinite(uv[0]) && Precision::IsInfinite(uv[1]) &&
         Precision::IsInfinite(uv[2]) && Precision::IsInfinite(uv[3]);
}

// BRepExtrema_DistanceSS(s1, s2, b1, b2, r.dist, kEps) for sub-shape `i1` of `a` (kind `k1`)
// and `i2` of `b`.
static void measure(const Side& a, Kind k1, int i1, const Side& b, Kind k2, int i2,
                    PairResult& r) {
  const TopoDS_Shape& s1 = a.map(k1)(i1);
  const TopoDS_Shape& s2 = b.map(k2)(i2);
  const Bnd_Box& b1 = a.box_list(k1)[static_cast<std::size_t>(i1 - 1)];
  const Bnd_Box& b2 = b.box_list(k2)[static_cast<std::size_t>(i2 - 1)];
  if (k1 != Kind::Face && k2 != Kind::Face) {
    occt_pair(s1, s2, b1, b2, r);
    return;
  }
  if (b1.Distance(b2) - r.dist > kEps) {
    return;
  }
  if (k1 == Kind::Face && k2 == Kind::Face) {
    FaceMemo& m1 = a.memo(i1);
    FaceMemo& m2 = b.memo(i2);
    if (!m1.plain || !m2.plain) {
      occt_pair(s1, s2, b1, b2, r);
      return;
    }
    face_face(TopoDS::Face(s1), m1, TopoDS::Face(s2), m2, r);
    return;
  }
  // One face, and a vertex or an edge.
  const bool face_first = k1 == Kind::Face;
  const TopoDS_Face& f = TopoDS::Face(face_first ? s1 : s2);
  const TopoDS_Shape& other = face_first ? s2 : s1;
  FaceMemo& m = face_first ? a.memo(i1) : b.memo(i2);
  if ((face_first ? k2 : k1) == Kind::Vertex) {
    if (!m.plain) {
      occt_pair(s1, s2, b1, b2, r);
      return;
    }
    vertex_face(TopoDS::Vertex(other), f, m, r);
    return;
  }
  const TopoDS_Edge& e = TopoDS::Edge(other);
  if (BRep_Tool::Degenerated(e)) {
    return;
  }
  if (edge_face_to_occt(e, f, m)) {
    occt_pair(s1, s2, b1, b2, r);
    return;
  }
  edge_face(e, f, m, r);
}

// OSD_Parallel::For over `tasks`, or a plain loop.
template <typename F> static void for_tasks(int tasks, bool parallel, const F& body) {
  OSD_Parallel::For(0, tasks, body, !parallel);
}

// BRepExtrema_DistShapeShape::DistanceVertVert.
static void vertex_vertex(const Side& a, const Side& b, int threads, bool parallel, double& ref,
                          std::vector<double>& sols) {
  const int n1 = a.vertices.Extent();
  const int n2 = b.vertices.Extent();
  const int min_task = n1 < 10 ? n1 : 10;
  int tasks = threads;
  int task_size = static_cast<int>(Ceiling(static_cast<double>(n1) / tasks));
  if (task_size < min_task) {
    task_size = min_task;
    tasks = static_cast<int>(Ceiling(static_cast<double>(n1) / task_size));
  }
  std::vector<std::pair<int, int>> bands(static_cast<std::size_t>(tasks));
  int first = 1;
  for (auto& band : bands) {
    if (n1 < first + task_size - 1) {
      task_size = n1 - first + 1;
    }
    band = {first, first + task_size - 1};
    first += task_size;
  }
  std::vector<gp_Pnt> p2;
  p2.reserve(static_cast<std::size_t>(n2));
  for (int i = 1; i <= n2; ++i) {
    p2.push_back(BRep_Tool::Pnt(TopoDS::Vertex(b.vertices(i))));
  }
  const double start = ref;
  std::vector<double> dist(static_cast<std::size_t>(tasks), start);
  std::vector<std::vector<double>> found(static_cast<std::size_t>(tasks));
  for_tasks(tasks, parallel, [&](int t) {
    const std::size_t ti = static_cast<std::size_t>(t);
    double d_ref = start;
    std::vector<double>& mine = found[ti];
    for (int i1 = bands[ti].first; i1 <= bands[ti].second; ++i1) {
      const gp_Pnt p1 = BRep_Tool::Pnt(TopoDS::Vertex(a.vertices(i1)));
      for (const gp_Pnt& q : p2) {
        const double d = p1.Distance(q);
        if (d < d_ref - kEps) {
          mine.assign(1, d);
          d_ref = d;
        } else if (Abs(d - d_ref) < kEps) {
          mine.push_back(d);
          if (d_ref > d) {
            d_ref = d;
          }
        }
      }
    }
    dist[ti] = d_ref;
  });
  for (std::size_t t = 0; t < dist.size(); ++t) {
    const double d = dist[t];
    if (d < ref - kEps) {
      sols = found[t];
      ref = d;
    } else if (Abs(d - ref) < kEps) {
      sols.insert(sols.end(), found[t].begin(), found[t].end());
      ref = d;
    }
  }
}

// BRepExtrema_DistShapeShape::DistanceMapMap.
static void map_map(const Side& a, Kind k1, const Side& b, Kind k2, int threads, bool parallel,
                    double& ref, std::vector<double>& sols) {
  const int n1 = a.map(k1).Extent();
  const int n2 = b.map(k2).Extent();
  if (n1 == 0 || n2 == 0) {
    return;
  }
  struct Check {
    int i1;
    int i2;
    double d;
  };
  // DistancePairFunctor's bands, concatenated in order: every (i1, i2) in lexicographic order.
  const std::vector<Bnd_Box>& boxes1 = a.box_list(k1);
  const std::vector<Bnd_Box>& boxes2 = b.box_list(k2);
  std::vector<Check> checks;
  for (int i1 = 1; i1 <= n1; ++i1) {
    const Bnd_Box& x = boxes1[static_cast<std::size_t>(i1 - 1)];
    for (int i2 = 1; i2 <= n2; ++i2) {
      const Bnd_Box& y = boxes2[static_cast<std::size_t>(i2 - 1)];
      if (x.IsVoid() || y.IsVoid()) {
        continue;
      }
      const double d = x.Distance(y);
      if (d - ref < kEps) {
        checks.push_back({i1, i2, d});
      }
    }
  }
  if (checks.empty()) {
    return;
  }
  std::stable_sort(checks.begin(), checks.end(),
                   [](const Check& l, const Check& r) { return l.d < r.d; });
  // Dealt one by one, nearest first, to min(size, threads) tasks.
  const int size = static_cast<int>(checks.size());
  const int tasks = size < threads ? size : threads;
  const double start = ref;
  std::vector<double> dist(static_cast<std::size_t>(tasks), start);
  std::vector<std::vector<double>> found(static_cast<std::size_t>(tasks));
  for_tasks(tasks, parallel, [&](int t) {
    const std::size_t ti = static_cast<std::size_t>(t);
    double d_ref = start;
    std::vector<double>& mine = found[ti];
    PairResult r;
    for (int k = t; k < size; k += tasks) {
      const Check& c = checks[static_cast<std::size_t>(k)];
      if (c.d > d_ref + kEps) {
        break; // early search termination
      }
      r.dist = d_ref;
      r.done = false;
      r.sols.clear();
      measure(a, k1, c.i1, b, k2, c.i2, r);
      if (r.done) {
        if (r.dist < d_ref - kEps) {
          mine = r.sols;
          d_ref = r.dist;
        } else if (Abs(r.dist - d_ref) < kEps) {
          mine.insert(mine.end(), r.sols.begin(), r.sols.end());
          if (d_ref > r.dist) {
            d_ref = r.dist;
          }
        }
      }
    }
    dist[ti] = d_ref;
  });
  for (std::size_t t = 0; t < dist.size(); ++t) {
    const double d = dist[t];
    if (d < ref - kEps) {
      sols = found[t];
      ref = d;
    } else if (Abs(d - ref) < kEps) {
      sols.insert(sols.end(), found[t].begin(), found[t].end());
      if (ref > d) {
        ref = d;
      }
    }
  }
}

// What the engine can measure: two shapes with vertices and no bare solid among them.
static bool handles(const TopoDS_Shape& s1, const TopoDS_Shape& s2) {
  for (const TopoDS_Shape* s : {&s1, &s2}) {
    if (s->IsNull()) {
      return false;
    }
    const TopAbs_ShapeEnum t = s->ShapeType();
    if (t == TopAbs_SOLID || t == TopAbs_COMPSOLID || !TopExp_Explorer(*s, TopAbs_VERTEX).More()) {
      return false;
    }
  }
  return true;
}

struct Gap {
  bool done = false;
  double value = 0.0;
};

// BRepExtrema_DistShapeShape(s1, s2).Perform(): IsDone() and Value(), for shapes `handles`
// accepts. `parallel` is its SetMultiThread (the value does not depend on it).
static Gap perform(const TopoDS_Shape& s1, const TopoDS_Shape& s2, bool parallel) {
  const Side a(s1);
  const Side b(s2);
  const int threads = OSD_ThreadPool::DefaultPool()->NbThreads();
  double ref = BRep_Tool::Pnt(TopoDS::Vertex(a.vertices(1)))
                 .Distance(BRep_Tool::Pnt(TopoDS::Vertex(b.vertices(1))));
  std::vector<double> sols;
  vertex_vertex(a, b, threads, parallel, ref, sols);
  map_map(a, Kind::Vertex, b, Kind::Edge, threads, parallel, ref, sols);
  map_map(a, Kind::Edge, b, Kind::Vertex, threads, parallel, ref, sols);
  map_map(a, Kind::Vertex, b, Kind::Face, threads, parallel, ref, sols);
  map_map(a, Kind::Face, b, Kind::Vertex, threads, parallel, ref, sols);
  map_map(a, Kind::Edge, b, Kind::Edge, threads, parallel, ref, sols);
  map_map(a, Kind::Edge, b, Kind::Face, threads, parallel, ref, sols);
  map_map(a, Kind::Face, b, Kind::Edge, threads, parallel, ref, sols);
  if (Abs(ref) > kEps) {
    map_map(a, Kind::Face, b, Kind::Face, threads, parallel, ref, sols);
  }
  // The final pass drops solutions above the distance — and, removing one, steps over the
  // next (OCCT's loop does the same).
  for (std::size_t i = 0; i < sols.size(); ++i) {
    if (sols[i] > ref + kEps) {
      sols.erase(sols.begin() + static_cast<std::ptrdiff_t>(i));
    }
  }
  return Gap{!sols.empty(), ref};
}

} // namespace gap_engine
#endif

// BRepExtrema_DistShapeShape(s1, s2) (SetMultiThread(parallel)).Value(), or the exception it
// throws when it finds no distance — through the gap engine where it applies.
static double extrema_value(const TopoDS_Shape& s1, const TopoDS_Shape& s2, bool parallel) {
#if DATUM_GAP_ENGINE
  if (!t_gap_reference && gap_engine::handles(s1, s2)) {
    bool measured = false;
    gap_engine::Gap gap;
    try {
      gap = gap_engine::perform(s1, s2, parallel);
      measured = true;
    } catch (...) {
      // Rerun in OCCT below: its own value, or its own exception.
    }
    if (measured) {
      ++t_gap_engine_queries;
      if (!gap.done) {
        throw std::runtime_error("distance computation did not converge");
      }
      return gap.value;
    }
  }
#endif
  BRepExtrema_DistShapeShape dss;
  dss.SetMultiThread(parallel ? Standard_True : Standard_False);
  dss.LoadS1(s1);
  dss.LoadS2(s2);
  dss.Perform();
  if (!dss.IsDone()) {
    throw std::runtime_error("distance computation did not converge");
  }
  return dss.Value();
}

// `extrema_value`, held against a search of its own (`Crosser`): 0 where a face of the one crosses a
// face of the other, and less where two faces come nearer. The kernel looks for places where the
// normals of two faces lie in one line, from a coarse mesh of start points. Faces that cross in a ring
// within both have no such place, and the next best one is a distance away; and between two rings it
// can settle for a place that is not the nearest.
static double extrema_distance(const TopoDS_Shape& s1, const TopoDS_Shape& s2, bool parallel) {
  double value = 0.0;
  std::exception_ptr failed;  // (the kernel gives up on some rings that cross)
  try {
    value = extrema_value(s1, s2, parallel);
    if (!(value > Precision::Confusion())) {
      return value;
    }
  } catch (...) {
    failed = std::current_exception();
  }
  Crosser crosser;
  const Crossings seen = crosser.between(s1, s2, true);
  if (!seen.found.empty()) {
    return 0.0;
  }
  if (failed) {
    std::rethrow_exception(failed);
  }
  const std::optional<double> nearer =
      seen.complete ? crosser.nearer(s1, s2, value) : std::nullopt;
  if (!nearer) {
    throw std::runtime_error("distance: how near the two come could not be told");
  }
  return *nearer;
}

// The gap between the BOUNDARIES of `a` and `b` — BRepExtrema's distance WITHOUT its
// "inner solution". Handed a bare SOLID, BRepExtrema_DistShapeShape first classifies EVERY
// vertex of the other shape against it (SolidTreatment: one ray-cast classification per
// vertex, against every face and edge the ray meets). Against a swept B-spline body and a
// compound of thousands of vertices that is minutes of curve-curve extrema (a 2 mm thread
// tube against a whole machine: ~11 min, 2.5 GB) for an answer `separation` reaches with
// ONE probe per piece (`holds_inside`). Wrapping each operand in a compound skips it; the
// vertex / edge / face extrema that follow are exactly the ones the bare solid gets.
static double boundary_gap(const TopoDS_Shape& a, const TopoDS_Shape& b) {
  auto wrapped = [](const TopoDS_Shape& s) -> TopoDS_Shape {
    const TopAbs_ShapeEnum t = s.ShapeType();
    if (t != TopAbs_SOLID && t != TopAbs_COMPSOLID) {
      return s;
    }
    TopoDS_Compound c;
    BRep_Builder builder;
    builder.MakeCompound(c);
    builder.Add(c, s);
    return c;
  };
  return extrema_distance(wrapped(a), wrapped(b), t_kernel_parallel);
}

// `distance` of two resolved shapes (its body; the caller translates the exceptions).
// BRepExtrema_DistShapeShape computes the minimal distance between two shapes
// (`extrema_distance`: through the gap engine); it is 0 when their surfaces touch or cross, but a body
// wholly inside another can read how far it is from the walls (`separation_of` does not). Its sub-shape
// pairs are measured in PARALLEL (unless this thread is a busy batch's worker:
// `t_kernel_parallel`): the value is their minimum, the same whatever order the threads take
// (a big curved track segment against a link: ~5 s on one thread, ~0.6 s on 24) — its tasks
// are cut by the size of OCCT's default thread pool, never by which threads are free, so
// the value is the same when several run at once (`pair_query`) or one runs alone.
static double distance_of(const TopoDS_Shape& a, const TopoDS_Shape& b) {
  const double v = extrema_distance(a, b, t_kernel_parallel);
  if (v > 1.0e-7) {
    require_apart(a, b);
  }
  return v;
}

// ---- boundaries apart: `boundary_gap(a, b) > eps` decided locally ----------------------
// `boundary_gap` is the minimum of BRepExtrema_DistanceSS over EVERY pair of sub-shapes —
// vertex, edge, face — of the two shapes (BRepExtrema_DistShapeShape maps them and measures
// the pairs). Only whether that minimum exceeds `eps` is needed to prove two bodies apart, and
// a pair whose boxes are more than `eps` apart cannot bring it down to `eps`: so the same
// decision measures only the pairs whose boxes come within `eps` — against a plate with
// thousands of holes, a handful instead of millions (seconds of box sorting and of extrema
// of every curved edge against the part, once per pair of solids).

// Every vertex, edge and face of a shape — BRepExtrema's own sub-shape maps — with its proven
// box (`sound_atom_box`). A degenerated edge (a point: its vertex is a sub-shape too) is no atom.
struct BoundaryAtoms {
  std::vector<TopoDS_Shape> atoms;
  std::vector<std::array<double, 6>> boxes;  // xmin, ymin, zmin, xmax, ymax, zmax
  std::vector<int> kind;                     // 0 vertex, 1 edge, 2 face
  TopTools_IndexedMapOfShape edges;          // edge `k` (1-based) is atom `first_edge + k - 1`
  std::size_t first_edge = 0;
  TopTools_IndexedMapOfShape faces;  // face `k` (1-based) is atom `first_face + k - 1`
  std::size_t first_face = 0;
  bool usable = true;  // every atom has a proven box
};

static void boundary_atoms(const TopoDS_Shape& s, BoundaryAtoms& out) {
  TopTools_IndexedMapOfShape verts;
  TopExp::MapShapes(s, TopAbs_VERTEX, verts);
  TopExp::MapShapes(s, TopAbs_EDGE, out.edges);
  TopExp::MapShapes(s, TopAbs_FACE, out.faces);
  auto add = [&](const TopoDS_Shape& x, int kind) {
    std::array<double, 6> r{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    if (kind == 1 && BRep_Tool::Degenerated(TopoDS::Edge(x))) {
      kind = -1;
    } else if (out.usable && !sound_atom_box(x, kind, r)) {
      out.usable = false;  // the index is no use: no need to box the rest
    }
    out.atoms.push_back(x);
    out.boxes.push_back(r);
    out.kind.push_back(kind);
  };
  for (int i = 1; i <= verts.Extent(); ++i) {
    add(verts(i), 0);
  }
  out.first_edge = out.atoms.size();
  for (int i = 1; i <= out.edges.Extent(); ++i) {
    add(out.edges(i), 1);
  }
  out.first_face = out.atoms.size();
  for (int i = 1; i <= out.faces.Extent(); ++i) {
    add(out.faces(i), 2);
  }
}

// A static tree of boxes (median splits along the longest axis, up to 8 boxes a leaf): the
// atoms of a shape whose boxes come within `eps` of a query box, without testing them all.
struct BoxTree {
  struct Node {
    std::array<double, 6> box;
    int left = -1, right = -1;  // children, or -1 for a leaf
    int first = 0, count = 0;   // a leaf's range of `order`
  };
  std::vector<Node> nodes;
  std::vector<int> order;  // atom indices
};

static int box_tree_build(BoxTree& t, const std::vector<std::array<double, 6>>& boxes, int first,
                          int count) {
  BoxTree::Node node;
  node.box = boxes[static_cast<std::size_t>(t.order[static_cast<std::size_t>(first)])];
  for (int k = first; k < first + count; ++k) {
    const std::array<double, 6>& r =
        boxes[static_cast<std::size_t>(t.order[static_cast<std::size_t>(k)])];
    for (int c = 0; c < 3; ++c) {
      node.box[c] = std::min(node.box[c], r[c]);
      node.box[c + 3] = std::max(node.box[c + 3], r[c + 3]);
    }
  }
  const int id = static_cast<int>(t.nodes.size());
  t.nodes.push_back(node);
  if (count <= 8) {
    t.nodes[static_cast<std::size_t>(id)].first = first;
    t.nodes[static_cast<std::size_t>(id)].count = count;
    return id;
  }
  int axis = 0;
  for (int c = 1; c < 3; ++c) {
    if (node.box[c + 3] - node.box[c] > node.box[axis + 3] - node.box[axis]) {
      axis = c;
    }
  }
  const auto begin = t.order.begin() + first;
  const auto mid = begin + count / 2;
  std::nth_element(begin, mid, begin + count, [&](int x, int y) {
    const std::array<double, 6>& bx = boxes[static_cast<std::size_t>(x)];
    const std::array<double, 6>& by = boxes[static_cast<std::size_t>(y)];
    const double cx = bx[axis] + bx[axis + 3], cy = by[axis] + by[axis + 3];
    return cx < cy || (cx == cy && x < y);
  });
  const int left = box_tree_build(t, boxes, first, count / 2);
  const int right = box_tree_build(t, boxes, first + count / 2, count - count / 2);
  t.nodes[static_cast<std::size_t>(id)].left = left;
  t.nodes[static_cast<std::size_t>(id)].right = right;
  return id;
}

// The boundary atoms of a shape with their tree (`boundary_atoms`), built once and reused for
// every shape it is measured against.
struct BoundaryIndex {
  BoundaryAtoms atoms;
  BoxTree tree;
};

static std::shared_ptr<BoundaryIndex> boundary_index(const TopoDS_Shape& s) {
  auto out = std::make_shared<BoundaryIndex>();
  boundary_atoms(s, out->atoms);
  if (!out->atoms.usable) {
    return out;
  }
  for (std::size_t j = 0; j < out->atoms.atoms.size(); ++j) {
    if (out->atoms.kind[j] >= 0) {
      out->tree.order.push_back(static_cast<int>(j));
    }
  }
  if (!out->tree.order.empty()) {
    box_tree_build(out->tree, out->atoms.boxes, 0, static_cast<int>(out->tree.order.size()));
  }
  return out;
}

// Whether a ray from `p` along one of the six axis directions meets no atom of `index` (no
// vertex, edge or face box, the ray grown by 1e-6 — more than the classifier's 1e-7): then no
// boundary point lies on it or near `p`, and `p` lies outside every closed solid of the shape —
// a ray from a point inside a bounded solid crosses its boundary on the way out. (A point ON
// the boundary has an atom box around it, which every ray meets.) `false` when the index is
// unusable.
static bool ray_clear(const BoundaryIndex& index, const gp_Pnt& p) {
  if (!index.atoms.usable || index.tree.order.empty()) {
    return false;
  }
  const double pad = 1.0e-6;
  const std::array<double, 6>& root = index.tree.nodes[0].box;
  std::vector<int> stack;
  for (int axis = 0; axis < 3; ++axis) {
    for (int dir = 0; dir < 2; ++dir) {
      std::array<double, 6> ray{p.X() - pad, p.Y() - pad, p.Z() - pad,
                                p.X() + pad, p.Y() + pad, p.Z() + pad};
      // The ray runs to the far side of the shape's box: nothing lies beyond.
      if (dir == 0) {
        ray[axis] = std::min(ray[axis], root[axis] - 1.0);
      } else {
        ray[axis + 3] = std::max(ray[axis + 3], root[axis + 3] + 1.0);
      }
      if (!std::isfinite(ray[axis]) || !std::isfinite(ray[axis + 3])) {
        continue;
      }
      bool hit = false;
      stack.assign(1, 0);
      while (!stack.empty() && !hit) {
        const BoxTree::Node& node = index.tree.nodes[static_cast<std::size_t>(stack.back())];
        stack.pop_back();
        if (!boxes_near(ray, node.box, 0.0)) {
          continue;
        }
        if (node.left >= 0) {
          stack.push_back(node.left);
          stack.push_back(node.right);
          continue;
        }
        for (int k = node.first; k < node.first + node.count && !hit; ++k) {
          const int j = index.tree.order[static_cast<std::size_t>(k)];
          hit = boxes_near(ray, index.atoms.boxes[static_cast<std::size_t>(j)], 0.0);
        }
      }
      if (!hit) {
        return true;
      }
    }
  }
  return false;
}

// The proven box of `solid` (a solid of the shape `index` was built from): the union of its
// faces' boxes — a bounded solid lies in the convex hull of its boundary. `false` when the index
// is unusable or a face of the solid is not one of its atoms.
static bool solid_box(const BoundaryIndex& index, const TopoDS_Shape& solid,
                      std::array<double, 6>& box) {
  const BoundaryAtoms& A = index.atoms;
  if (!A.usable) {
    return false;
  }
  bool any = false;
  for (TopExp_Explorer ex(solid, TopAbs_FACE); ex.More(); ex.Next()) {
    const int f = A.faces.FindIndex(ex.Current());
    if (f < 1) {
      return false;
    }
    const std::array<double, 6>& r = A.boxes[A.first_face + static_cast<std::size_t>(f) - 1];
    for (int c = 0; c < 3; ++c) {
      box[c] = any ? std::min(box[c], r[c]) : r[c];
      box[c + 3] = any ? std::max(box[c + 3], r[c + 3]) : r[c + 3];
    }
    any = true;
  }
  return any;
}

// The face interior of a PLANAR face `f` against the box `u` (the union of the boxes of the
// other shape's atoms near it): `true` when no point of `u` lies within `eps` of the face. A
// point within `eps` of the face lies within `eps` of a point `r` of its closed region F on the
// plane P, so `r` is in W = (u grown by eps) ∩ P, which is convex. When no edge box of `f`
// meets `u` grown by `eps`, W holds no point of F's boundary (the edges, their tolerances in
// their boxes): the segment from `r` to any other point of W stays inside F. One point `c` of W
// classified OUTSIDE the face therefore proves W holds no point of F. `face_edges`: the boxes of
// the face's edges. `margin`: twice the largest tolerance of the face, its edges and vertices —
// the classifiers (this one and BRepExtrema's) call a point within a tolerance of the boundary
// ON the face, so the boundary is kept that much further from W too.
static bool plane_face_clear(const TopoDS_Face& f, const gp_Pln& plane,
                             const std::vector<std::array<double, 6>>& face_edges, double margin,
                             const std::array<double, 6>& u, double eps) {
  std::array<double, 6> grown = u;
  for (int k = 0; k < 3; ++k) {
    grown[k] -= eps;
    grown[k + 3] += eps;
  }
  for (const std::array<double, 6>& e : face_edges) {
    if (boxes_near(grown, e, margin)) {
      return false;
    }
  }
  // A point of W: the centre of `u` moved onto the plane, when it stays in `u` grown by `eps`.
  const gp_Pnt m(0.5 * (u[0] + u[3]), 0.5 * (u[1] + u[4]), 0.5 * (u[2] + u[5]));
  const gp_Dir& n = plane.Axis().Direction();
  const double h = gp_Vec(plane.Location(), m).Dot(gp_Vec(n));
  const gp_Pnt c = m.Translated(gp_Vec(n) * -h);
  for (int k = 0; k < 3; ++k) {
    const double ck = c.Coord(k + 1);
    if (!(ck >= grown[k] && ck <= grown[k + 3])) {
      return false;
    }
  }
  BRepClass_FaceClassifier classifier(f, c, Precision::Confusion());
  return classifier.State() == TopAbs_OUT;
}

// How many pairs of sub-shapes, without those of a corner and an edge or another corner,
// `boundaries_apart_local` measured on this thread (tests: few).
static thread_local std::uint64_t t_separation_pairs_measured = 0;

std::uint64_t separation_pairs_measured() { return t_separation_pairs_measured; }

// Whether the boundaries of `a` and `b` are more than `eps` apart — the decision
// `boundary_gap(a, b) > eps` — measuring only the sub-shape pairs whose boxes come within
// `eps` (BRepExtrema_DistanceSS, the measurement BRepExtrema_DistShapeShape makes of each
// pair); a pair of a PLANAR face and the atoms near it is first tried by `plane_face_clear`,
// and one with a long free-form edge or face, which has everything beside it in its box, by
// `LongShapes`.
// 1 = apart, 0 = not apart (some pair within `eps`), -1 = undecided (an atom without a usable
// box, a failed measurement): the caller measures the whole distance instead.
static int boundaries_apart_local(const BoundaryIndex& ia, const BoundaryIndex& ib, double eps) {
  const BoundaryAtoms& A = ia.atoms;
  const BoundaryAtoms& B = ib.atoms;
  if (!A.usable || !B.usable || ia.tree.order.empty() || ib.tree.order.empty()) {
    return -1;
  }
  // The near pairs: each atom of A down B's tree.
  struct Near {
    int order;  // the cheaper kinds first: vertex-vertex, then with edges, then faces
    double boxd;
    int i;
    int j;
  };
  std::vector<Near> near;
  std::vector<int> stack;
  for (int i : ia.tree.order) {
    const std::array<double, 6>& r = A.boxes[static_cast<std::size_t>(i)];
    stack.assign(1, 0);
    while (!stack.empty()) {
      const BoxTree::Node& node = ib.tree.nodes[static_cast<std::size_t>(stack.back())];
      stack.pop_back();
      if (!boxes_near(r, node.box, eps)) {
        continue;
      }
      if (node.left >= 0) {
        stack.push_back(node.left);
        stack.push_back(node.right);
        continue;
      }
      for (int k = node.first; k < node.first + node.count; ++k) {
        const int j = ib.tree.order[static_cast<std::size_t>(k)];
        const double d = box_distance(r, B.boxes[static_cast<std::size_t>(j)]);
        if (d <= eps) {
          near.push_back({A.kind[static_cast<std::size_t>(i)] + B.kind[static_cast<std::size_t>(j)],
                          d, i, j});
        }
      }
    }
  }
  std::sort(near.begin(), near.end(), [](const Near& x, const Near& y) {
    if (x.order != y.order) return x.order < y.order;
    if (x.boxd != y.boxd) return x.boxd < y.boxd;
    if (x.i != y.i) return x.i < y.i;
    return x.j < y.j;
  });
  std::vector<char> done(near.size(), 0);
  Crosser crosser;
  LongShapes longs(/*tolerances=*/false);  // (which the kernel's distance leaves out too)
  // 0 when pair `k` is within `eps`.
  auto measure = [&](std::size_t k) -> int {
    const Near& p = near[k];
    const std::size_t i = static_cast<std::size_t>(p.i), j = static_cast<std::size_t>(p.j);
    const std::array<double, 6>& ra = A.boxes[i];
    const std::array<double, 6>& rb = B.boxes[j];
    const LongShapes::Atom one{2 * p.i, A.atoms[i], A.kind[i], diagonal(ra)};
    const LongShapes::Atom other{2 * p.j + 1, B.atoms[j], B.kind[j], diagonal(rb)};
    if (longs.apart(one, other, eps)) {
      done[k] = 1;
      return 1;
    }
    Bnd_Box ba, bb;
    ba.Update(ra[0], ra[1], ra[2], ra[3], ra[4], ra[5]);
    bb.Update(rb[0], rb[1], rb[2], rb[3], rb[4], rb[5]);
    // The reference distance sits ABOVE `eps`: DistanceSS records a candidate within its 1e-7
    // of the reference without lowering the reference to it, so with `eps` itself a gap in
    // (eps, eps + 1e-7) would read as `eps`. From `eps + 2e-7` every candidate up to `eps`
    // lowers it, and one above `eps` leaves the value above `eps` too.
    BRepExtrema_DistanceSS d(A.atoms[i], B.atoms[j], ba, bb, eps + 2.0 * Precision::Confusion());
    t_separation_pairs_measured += p.order > 1 ? 1 : 0;
    done[k] = 1;
    if (d.IsDone() && d.DistValue() <= eps) {
      return 0;
    }
    // (It can miss where two faces cross, or where they or their edges come the nearest:
    // `extrema_distance`. Not so for a corner.)
    return A.kind[i] > 0 && B.kind[j] > 0 && crosser.may_be_within(A.atoms[i], B.atoms[j], eps) ? 0
                                                                                                : 1;
  };
  try {
    // The pairs without a face (cheap) first: a touching pair usually shows there.
    for (std::size_t k = 0; k < near.size(); ++k) {
      if (A.kind[static_cast<std::size_t>(near[k].i)] < 2 &&
          B.kind[static_cast<std::size_t>(near[k].j)] < 2 && measure(k) == 0) {
        return 0;
      }
    }
    // The pairs with a face, in order. A PLANAR face is first tried against all the atoms
    // near it at once (`plane_face_clear` on the union of their boxes: one classification);
    // when that fails, an edge or face near it on its own box before it is measured.
    struct PlaneFace {
      bool usable = false;
      bool group_tried = false;
      gp_Pln plane;
      std::vector<std::array<double, 6>> edges;
      double margin = 0.0;
      std::vector<std::size_t> pairs;  // the near pairs it is part of
    };
    std::map<std::pair<int, int>, PlaneFace> planes;  // (side, face atom): 0 = B's, 1 = A's
    for (std::size_t k = 0; k < near.size(); ++k) {
      if (B.kind[static_cast<std::size_t>(near[k].j)] == 2) {
        planes[{0, near[k].j}].pairs.push_back(k);
      }
      if (A.kind[static_cast<std::size_t>(near[k].i)] == 2) {
        planes[{1, near[k].i}].pairs.push_back(k);
      }
    }
    for (auto& [key, pf] : planes) {
      const BoundaryAtoms& F = key.first == 0 ? B : A;
      const TopoDS_Face face = TopoDS::Face(F.atoms[static_cast<std::size_t>(key.second)]);
      BRepAdaptor_Surface surface(face, Standard_False);
      if (surface.GetType() != GeomAbs_Plane) {
        continue;
      }
      pf.plane = surface.Plane();
      double tol = BRep_Tool::Tolerance(face);
      for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next()) {
        const int e = F.edges.FindIndex(ex.Current());
        const std::size_t atom =
            e < 1 ? F.atoms.size() : F.first_edge + static_cast<std::size_t>(e) - 1;
        if (atom >= F.atoms.size() || F.kind[atom] != 1) {  // unmapped or degenerated: no box
          pf.edges.clear();
          break;
        }
        pf.edges.push_back(F.boxes[atom]);
        tol = std::max(tol, BRep_Tool::Tolerance(TopoDS::Edge(ex.Current())));
      }
      for (TopExp_Explorer ex(face, TopAbs_VERTEX); ex.More(); ex.Next()) {
        tol = std::max(tol, BRep_Tool::Tolerance(TopoDS::Vertex(ex.Current())));
      }
      pf.margin = 2.0 * tol;
      pf.usable = !pf.edges.empty() && std::isfinite(pf.margin);
    }
    // The other atom of pair `k` against the face of `planes[key]`, and its box.
    auto other_box = [&](int side, std::size_t k) -> const std::array<double, 6>& {
      return side == 0 ? A.boxes[static_cast<std::size_t>(near[k].i)]
                       : B.boxes[static_cast<std::size_t>(near[k].j)];
    };
    auto face_of = [&](int side, std::size_t k) {
      const BoundaryAtoms& F = side == 0 ? B : A;
      return TopoDS::Face(F.atoms[static_cast<std::size_t>(side == 0 ? near[k].j : near[k].i)]);
    };
    // Whether pair `k` is cleared by the planar face on `side` (if it is one): its whole group
    // once, then this pair alone when `single` (an edge or face: dearer to measure).
    auto plane_clears = [&](int side, std::size_t k, bool single) -> bool {
      const int f = side == 0 ? near[k].j : near[k].i;
      const auto it = planes.find({side, f});
      if (it == planes.end() || !it->second.usable) {
        return false;
      }
      PlaneFace& pf = it->second;
      const TopoDS_Face face = face_of(side, k);
      if (!pf.group_tried) {
        pf.group_tried = true;
        std::array<double, 6> u = other_box(side, pf.pairs[0]);
        for (std::size_t q : pf.pairs) {
          const std::array<double, 6>& r = other_box(side, q);
          for (int c = 0; c < 3; ++c) {
            u[c] = std::min(u[c], r[c]);
            u[c + 3] = std::max(u[c + 3], r[c + 3]);
          }
        }
        if (plane_face_clear(face, pf.plane, pf.edges, pf.margin, u, eps)) {
          for (std::size_t q : pf.pairs) {
            done[q] = 1;
          }
          return true;
        }
      }
      if (single && pf.pairs.size() > 1) {
        if (plane_face_clear(face, pf.plane, pf.edges, pf.margin, other_box(side, k), eps)) {
          done[k] = 1;
          return true;
        }
      }
      return false;
    };
    for (std::size_t k = 0; k < near.size(); ++k) {
      if (done[k]) {
        continue;
      }
      const int ka = A.kind[static_cast<std::size_t>(near[k].i)];
      const int kb = B.kind[static_cast<std::size_t>(near[k].j)];
      if ((kb == 2 && plane_clears(0, k, ka >= 1)) || (ka == 2 && plane_clears(1, k, kb >= 1))) {
        continue;
      }
      if (measure(k) == 0) {
        return 0;
      }
    }
  } catch (const Standard_Failure&) {
    return -1;
  }
  return 1;
}

// `boundary_gap(a, b) > eps`, decided by `boundaries_apart_local` — or by the whole distance
// when that cannot decide.
static bool boundaries_apart(const TopoDS_Shape& a, const BoundaryIndex& ia,
                             const TopoDS_Shape& b, const BoundaryIndex& ib, double eps) {
  const int local = boundaries_apart_local(ia, ib, eps);
  if (local >= 0) {
    return local == 1;
  }
  return boundary_gap(a, b) > eps;
}

static bool boundaries_apart(const TopoDS_Shape& a, const TopoDS_Shape& b, double eps) {
  return boundaries_apart(a, *boundary_index(a), b, *boundary_index(b), eps);
}

double OcctCtx::distance(std::size_t a, std::size_t b) {
  try {
    const TopoDS_Shape& sa = at(a);
    const TopoDS_Shape& sb = at(b);
    return distance_of(sa, sb);
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT distance: ") +
                             e.GetMessageString());
  } catch (const std::exception&) {
    throw;  // already a clear std::runtime_error (e.g. a stale arena handle)
  } catch (...) {
    throw std::runtime_error("OCCT distance: unknown C++ exception");
  }
}

// The message a kernel op `op` fails with for the exception in flight: OCCT's own failure
// prefixed with the op, a std::exception (a stale arena handle, a guard of the op) as it is.
// Called only from a catch clause.
std::string kernel_error(const char* op) {
  try {
    throw;
  } catch (const Standard_Failure& e) {
    return std::string("OCCT ") + op + ": " + e.GetMessageString();
  } catch (const std::exception& e) {
    return e.what();
  } catch (...) {
    return std::string("OCCT ") + op + ": unknown C++ exception";
  }
}

// Why a shared volume stays unknown although the kernel gave an answer.
static constexpr const char* NOT_TOLD =
    "the kernel's answer could not be checked: what the two share cannot be measured on triangles "
    "of their faces";

// `separation`: the gap between the BOUNDARIES (`boundary_gap`: BRepExtrema without its
// per-vertex inner solution), then 0 when one shape lies wholly inside the other — a solid
// in a COMPOUND (every boolean result, a clipped body) as much as a bare solid. A separation
// is 0 for NESTED solids too — the proof that two bodies share no volume.
static double separation_of(const TopoDS_Shape& a, const TopoDS_Shape& b) {
  const double v = boundary_gap(a, b);
  if (v > 1.0e-7 && (holds_inside(a, b) || holds_inside(b, a))) {
    return 0.0;
  }
  if (v > 1.0e-7) {
    require_apart(a, b);
  }
  return v;
}

// `separation_of(a, b) > eps`: for `eps >= 1e-7` (above the 1e-7 at which `separation_of`
// looks for a nested body), the boundary gap above `eps` (`boundaries_apart`) and neither
// body inside the other.
static bool separation_exceeds_of(const TopoDS_Shape& sa, const TopoDS_Shape& sb, double eps) {
  if (!(eps >= 1.0e-7)) {
    return separation_of(sa, sb) > eps;
  }
  const std::shared_ptr<BoundaryIndex> ia = boundary_index(sa);
  const std::shared_ptr<BoundaryIndex> ib = boundary_index(sb);
  if (!boundaries_apart(sa, *ia, sb, *ib, eps) || holds_inside(sa, sb, ia.get()) ||
      holds_inside(sb, sa, ib.get())) {
    return false;
  }
  require_apart(sa, sb);
  return true;
}

// The boundary index (`boundary_index`) of ONE operand of a batch, built once — by whichever
// worker needs it first — and then shared read-only by every pair over that operand: a pure
// function of the shape (its sub-shape maps and the proven boxes of its atoms, from its
// geometry alone), which no query of the batch modifies, so every pair reads exactly the
// index it would have built itself. A big part measured against many others (a base plate
// and the parts standing on it) is indexed once per batch instead of once per pair.
struct SharedIndex {
  std::mutex mutex;
  std::shared_ptr<BoundaryIndex> index;
  std::size_t uses = 0;  // the pairs over this operand that have not finished (under `mutex`)
};

// The index of `slot` (the operand `s`), built under the slot's lock when no pair has built it
// yet. A build that throws leaves the slot empty: the pair fails as it would have alone, and
// the next pair over the operand builds it again (one lock at a time, so no two workers wait
// on each other).
static std::shared_ptr<BoundaryIndex> shared_index(SharedIndex& slot, const TopoDS_Shape& s) {
  const std::lock_guard<std::mutex> lock(slot.mutex);
  if (!slot.index) {
    slot.index = boundary_index(s);
  }
  return slot.index;
}

// One pair over the operand of `slot` is done: after the last one the slot lets its index go
// (a pair still measuring holds its own reference), so the batch keeps no more indexes alive
// than the pairs in flight need.
static void release_index(SharedIndex& slot) noexcept {
  std::shared_ptr<BoundaryIndex> gone;
  {
    const std::lock_guard<std::mutex> lock(slot.mutex);
    if (slot.uses > 0 && --slot.uses == 0) {
      gone.swap(slot.index);
    }
  }
}

// `separation_exceeds_of(sa, sb, eps)` with the operands' boundary indexes from `slot_a` /
// `slot_b` (`shared_index`): the same decision, made by the same calls on the same indexes.
static bool separation_exceeds_shared(const TopoDS_Shape& sa, SharedIndex& slot_a,
                                      const TopoDS_Shape& sb, SharedIndex& slot_b, double eps) {
  if (!(eps >= 1.0e-7)) {
    return separation_of(sa, sb) > eps;
  }
  const std::shared_ptr<BoundaryIndex> ia = shared_index(slot_a, sa);
  const std::shared_ptr<BoundaryIndex> ib = shared_index(slot_b, sb);
  if (!boundaries_apart(sa, *ia, sb, *ib, eps) || holds_inside(sa, sb, ia.get()) ||
      holds_inside(sb, sa, ib.get())) {
    return false;
  }
  require_apart(sa, sb);
  return true;
}

double OcctCtx::separation(std::size_t a, std::size_t b) {
  try {
    return separation_of(at(a), at(b));
  } catch (...) {
    throw std::runtime_error(kernel_error("separation"));
  }
}

bool OcctCtx::separation_exceeds(std::size_t a, std::size_t b, double eps) {
  try {
    return separation_exceeds_of(at(a), at(b), eps);
  } catch (...) {
    throw std::runtime_error(kernel_error("separation"));
  }
}

// ---- the operand facts of `common_volume` --------------------------------------------------
// A common (`common_of`) asks two things of its operands that depend on the operand alone and
// are dear for a big one — and a batch asks them of the SAME operand once per query (the still
// body of ~100 motion probes, a big part in several exact pairs, the solids of a compound
// against every solid of the other operand):
//
//  * whether a solid is INVERTED. OCCT's boolean classifies an infinite point against every
//    solid of its arguments (BOPDS_DS::BuildBndBoxSolid → BOPTools_AlgoTools::IsInvertedSolid:
//    a BRepClass3d_SolidClassifier over all its faces) — a third of a probe's common. That
//    check is the ONLY thing the builder's `CheckInverted` flag switches (OCCT 7.9:
//    BOPAlgo_Builder_3.cxx, FillIn3DParts → BuildBndBoxSolid; no other BOPAlgo / BOPDS /
//    BRepAlgoAPI code reads it), and its verdict only replaces a solid's box by the whole
//    space when the solid is inverted. So a common whose argument solids are ALL known not to
//    be inverted — `IsInvertedSolid` itself, on exactly the solids the boolean's data structure
//    holds (each solid of an argument as TopExp_Explorer finds it: TopoDS_Iterator's composed
//    location and orientation, as BOPDS_DS::InitShape appends them) — builds exactly the same
//    boxes, faces and result with the check switched off.
//  * an operand's volume (`checked_common`'s B16 test).
//
// `SolidFacts` keeps both per EXACT shape — its TShape, orientation and location chain (the
// datums and powers TopLoc_Location::IsEqual compares; equal chains compose the same
// transformation) — and holds that shape, so no key outlives the TShape and datums it names.
// Both facts are pure functions of the shape's content (OCCT's own calls with the same
// arguments), so one is reused only while that content cannot change: for one `common_volume`
// call (its booleans are non-destructive), or for one batch of `pair_query` / `exact_pairs`
// calls, whose operands nothing writes to while it runs (the batch's contract: its threads
// only read the shapes). Each fact is computed once, by the first measurement that asks; a
// check that fails (an exception) counts as "maybe inverted": the boolean then checks again
// itself, as ever. Lookups only — the map is never iterated, so its pointer order reaches no
// result. A batch's facts hold only the shapes its queries share (the operands as they are,
// and their solids); the shapes one measurement makes for itself — an operand placed for one
// query, a mesh's solids, a union's — go into that call's own facts (`common_volume_of`):
// no other query meets them again, so the batch would only keep them alive until it ends.

// TESTS: `true` measures this thread's commons without the operand facts (every boolean checks
// its solids itself, every volume is measured anew) — `tests/common_facts.rs` compares the two
// bit for bit.
static thread_local bool t_common_reference = false;

void set_common_reference(bool on) { t_common_reference = on; }

// The booleans on this thread that left the inverted-solid check to the facts (tests: the
// facts were used, not only built).
static thread_local std::uint64_t t_common_checks_skipped = 0;

std::uint64_t common_checks_skipped() { return t_common_checks_skipped; }

// How many pairs of sub-shapes the commons on this thread left out as apart (`NearFiller`; tests: there
// were some).
static thread_local std::uint64_t t_common_pairs_left_out = 0;

std::uint64_t common_pairs_left_out() { return t_common_pairs_left_out; }

// How many shapes the facts last dropped on this thread held (tests: a batch's facts hold the
// shapes its queries share, not one per query).
static thread_local std::uint64_t t_last_facts_shapes = 0;

std::uint64_t last_facts_shapes() { return t_last_facts_shapes; }

struct SolidFacts::Impl {
  // The exact shape: its TShape, orientation and location chain (datum, power), outermost first.
  struct Key {
    std::uintptr_t tshape = 0;
    int orientation = 0;
    std::vector<std::pair<std::uintptr_t, int>> location;
    bool operator<(const Key& o) const {
      return std::tie(tshape, orientation, location) <
             std::tie(o.tshape, o.orientation, o.location);
    }
  };
  // One shape's facts, each computed once under `lock` by the first measurement that asks.
  struct Slot {
    TopoDS_Shape shape;  // holds the TShape and the location's datums the key names
    std::mutex lock;
    int inverted = -1;  // -1 not asked; 0 not inverted; 1 inverted, or the check failed
    bool has_mass = false;
    double mass = 0.0;
  };
  std::mutex lock;
  std::map<Key, std::unique_ptr<Slot>> slots;

  // The slot of `s` (made on first use; a slot is never removed while the facts live).
  Slot& slot(const TopoDS_Shape& s) {
    Key key;
    key.tshape = reinterpret_cast<std::uintptr_t>(s.TShape().get());
    key.orientation = static_cast<int>(s.Orientation());
    for (TopLoc_Location l = s.Location(); !l.IsIdentity(); l = l.NextLocation()) {
      key.location.emplace_back(reinterpret_cast<std::uintptr_t>(l.FirstDatum().get()),
                                l.FirstPower());
    }
    std::lock_guard<std::mutex> g(lock);
    std::unique_ptr<Slot>& p = slots[key];
    if (!p) {
      p = std::make_unique<Slot>();
      p->shape = s;
    }
    return *p;
  }
};

SolidFacts::SolidFacts() : impl(std::make_unique<Impl>()) {}

SolidFacts::~SolidFacts() { t_last_facts_shapes = impl ? impl->slots.size() : 0; }

// Null when there is no room for them (never throws: cxx would abort).
std::unique_ptr<SolidFacts> new_solid_facts() {
  try {
    return std::make_unique<SolidFacts>();
  } catch (...) {
    return nullptr;
  }
}

// Whether every SOLID of `s` (TopExp_Explorer's: the solids, with their composed location and
// orientation, that a boolean with `s` as an argument puts in its data structure) is known
// not to be inverted — `BOPTools_AlgoTools::IsInvertedSolid` returned false for it. `false`
// when one is inverted, its check failed, or the facts cannot be kept (out of memory): the
// boolean then checks its solids itself. Never throws.
static bool none_inverted(const SolidFacts& facts, const TopoDS_Shape& s) noexcept {
  try {
    for (TopExp_Explorer ex(s, TopAbs_SOLID); ex.More(); ex.Next()) {
      SolidFacts::Impl::Slot& slot = facts.impl->slot(ex.Current());
      std::lock_guard<std::mutex> g(slot.lock);
      if (slot.inverted < 0) {
        try {
          slot.inverted = BOPTools_AlgoTools::IsInvertedSolid(TopoDS::Solid(ex.Current())) ? 1 : 0;
        } catch (...) {
          slot.inverted = 1;  // failed: the boolean checks it (and fails there) itself
        }
      }
      if (slot.inverted != 0) {
        return false;
      }
    }
    return true;
  } catch (...) {
    return false;
  }
}

// `signed_volume(s)`, measured once per exact shape of `facts` (or anew without them). A failed
// measurement throws, as the measurement itself, and keeps nothing: the next one asking measures
// (and fails) again.
static double operand_mass(const SolidFacts* facts, const TopoDS_Shape& s) {
  SolidFacts::Impl::Slot* slot = nullptr;
  if (facts != nullptr) {
    try {
      slot = &facts->impl->slot(s);
    } catch (...) {
      slot = nullptr;  // no room for the facts: measured anew
    }
  }
  if (slot == nullptr) {
    return signed_volume(s);
  }
  std::lock_guard<std::mutex> g(slot->lock);
  if (!slot->has_mass) {
    slot->mass = signed_volume(s);
    slot->has_mass = true;
  }
  return slot->mass;
}

// The volume of a boolean COMMON of the two operands of `lines`, made of `a` and `b` (with OCCT's fuzzy
// value `fuzzy`; 0 = exact) with how far it may be off, and the result shape. A failed boolean throws; an empty
// result is 0. With facts for
// both arguments (`facts_a` for `a`'s solids, `facts_b` for `b`'s), an exact common whose
// argument solids are all known not to be inverted skips the boolean's own inverted-solid
// check (see `SolidFacts`): the same result. `wrong` is set when the result contradicts its
// operands (`what_is_wrong`) — a lost section line that makes overlapping solids look
// clear of each other, for one.
static Integral common_of(const TopoDS_Shape& a, const TopoDS_Shape& b, double fuzzy,
                          TopoDS_Shape& result, bool& wrong, const SolidFacts* facts_a,
                          const SolidFacts* facts_b, LineSearch& lines, SharedByTwo& shared) {
  wrong = false;
  const std::vector<TopoDS_Shape>& shapes = lines.operands();
  SolidCommon common;
  TopTools_ListOfShape args, tools;
  args.Append(shapes[0]);
  tools.Append(shapes[1]);
  common.SetArguments(args);
  common.SetTools(tools);
  // Only the faces and edges of the two that may meet, or in a reference all whose boxes do.
  common.SetSparing(!t_common_reference);
  // Never touch the operands: a fuzzy (or a hard exact) common bumps tolerances in place,
  // and `cut_opt` measures this during the lowering — a later boolean on the same shapes,
  // a memo copy or a geometry-cache hit that skips this measurement must see them as built.
  common.SetNonDestructive(Standard_True);
  if (fuzzy > 0.0) {
    common.SetFuzzyValue(fuzzy);
  } else if (facts_a != nullptr && facts_b != nullptr && shapes[0].IsEqual(a) &&
             shapes[1].IsEqual(b) && none_inverted(*facts_a, a) &&
             none_inverted(*facts_b, b)) {
    common.SetCheckInverted(Standard_False);
    ++t_common_checks_skipped;
  }
  common.Build();
  t_common_pairs_left_out += common.left_out();
  if (!common.IsDone()) {
    throw std::runtime_error("common (intersection) boolean failed");
  }
  result = common.Shape();
  wrong = what_is_wrong(BooleanKind::Common, "common_volume", common, lines, &shared) != nullptr;
  Integral vol;
  if (!result.IsNull()) {
    vol = volume_integral(result);
    for (const Open& open : open_edges(result, {})) {
      vol.error += open.volume;
    }
  }
  // A non-finite measurement (NaN/Inf) must NOT clamp to "zero overlap": `NaN > 0.0`
  // is false, so the clamp below would report NO interference — a caller (the channel
  // verifier, the discharge engine) would read that as a clean clear. Surface it as an
  // error so it becomes Indeterminate, never a silent false pass.
  if (!std::isfinite(vol.value)) {
    throw std::runtime_error("common_volume: non-finite intersection measurement");
  }
  // Volume can come back marginally negative on a degenerate/empty result due to
  // orientation; clamp to zero so callers see a clean non-negative measure.
  vol.value = std::max(0.0, vol.value);
  return vol;
}

// Whether a boolean COMMON `result` is consistent with the point classifier (B16): every
// sampled interior point of the result must lie IN or ON both operands. OCCT's exact
// boolean can classify a whole operand as inside the other when their B-spline faces
// meet in a hard configuration (a support post's pegs entering a swept track: the whole
// post came back as the common, while every one of its points classifies OUTSIDE the
// track). A deterministic grid of each result solid's box is classified against that
// solid; up to 8 interior points per solid are then classified against `a` and `b`. A
// result too thin to hold a grid point cannot be refuted (consistent).
static bool common_is_consistent(const TopoDS_Shape& result, const TopoDS_Shape& a,
                                 const TopoDS_Shape& b) {
  const double tol = 1e-4;
  const int n = 5;
  SolidSide in_a(a), in_b(b);
  for (TopExp_Explorer ex(result, TopAbs_SOLID); ex.More(); ex.Next()) {
    const TopoDS_Shape& solid = ex.Current();
    Bnd_Box box;
    add_box(solid, box);
    if (box.IsVoid()) {
      continue;
    }
    double x0, y0, z0, x1, y1, z1;
    box.Get(x0, y0, z0, x1, y1, z1);
    SolidSide in_result(solid);
    int checked = 0;
    for (int i = 1; i <= n && checked < 8; ++i) {
      for (int j = 1; j <= n && checked < 8; ++j) {
        for (int k = 1; k <= n && checked < 8; ++k) {
          const gp_Pnt p(x0 + (x1 - x0) * i / (n + 1.0), y0 + (y1 - y0) * j / (n + 1.0),
                         z0 + (z1 - z0) * k / (n + 1.0));
          if (in_result.of(p, tol) != TopAbs_IN) {
            continue;
          }
          ++checked;
          if (in_a.of(p, tol) == TopAbs_OUT || in_b.of(p, tol) == TopAbs_OUT) {
            return false;
          }
        }
      }
    }
  }
  return true;
}

// What the volume of a part asks about a common besides its volume (`checked_common`).
struct CommonAt {
  double error = 0.0;  // how far (mm³) the volume may be off
  // Thinner than a shape may deviate from its own surface (faces that coincide leave such slivers):
  // it may be nothing at all.
  bool thin = false;
  // A box that holds it: xmin, ymin, zmin, xmax, ymax, zmax.
  std::array<double, 6> box{-HUGE_VAL, -HUGE_VAL, -HUGE_VAL, HUGE_VAL, HUGE_VAL, HUGE_VAL};
};

// The part (`CommonAt::box`) that both boxes hold.
static std::array<double, 6> where_both(const Bnd_Box& a, const Bnd_Box& b) {
  std::array<double, 6> p, q;
  a.Get(p[0], p[1], p[2], p[3], p[4], p[5]);
  b.Get(q[0], q[1], q[2], q[3], q[4], q[5]);
  for (int k = 0; k < 3; ++k) {
    p[k] = std::max(p[k], q[k]);
    p[k + 3] = std::min(p[k + 3], q[k + 3]);
  }
  return p;
}

// How much material (mm³) the tolerances of the edges and corners of `s` can hide. Where the kernel
// cannot end a face at an edge, it raises the tolerance of the edge until it holds the gap: two
// cylinders nearly in one place leave walls that end 1 mm from their edge.
static double in_tolerances(const TopoDS_Shape& s) {
  double hidden = 0.0;
  TopTools_IndexedMapOfShape edges, corners;
  TopExp::MapShapes(s, TopAbs_EDGE, edges);
  TopExp::MapShapes(s, TopAbs_VERTEX, corners);
  for (int k = 1; k <= edges.Extent(); ++k) {
    const TopoDS_Edge& edge = TopoDS::Edge(edges(k));
    if (!BRep_Tool::Degenerated(edge)) {
      GProp_GProps length;
      BRepGProp::LinearProperties(edge, length);
      hidden += M_PI * std::pow(BRep_Tool::Tolerance(edge), 2) * length.Mass();
    }
  }
  for (int k = 1; k <= corners.Extent(); ++k) {
    hidden += 4.0 / 3.0 * M_PI * std::pow(BRep_Tool::Tolerance(TopoDS::Vertex(corners(k))), 3);
  }
  return hidden;
}

// The volume of the common of `sa` and `sb`, VERIFIED (B16): the result is compared with the operands
// (`what_is_wrong`), its volume has to be known, and a common holding at least
// half of the smaller operand — the whole-operand misclassification an exact boolean can
// produce on touching B-spline faces — is checked against the point classifier before it
// is believed. A wrong result is computed again with lines drawn into the operands (`LineSearch`),
// an inconsistent one with a small fuzzy value (1e-5, then
// 1e-4 mm: far below any engineering interference), and verified again. Where none is right, the volume is
// measured without a boolean (`Overlap`), and the error returned with it is
// how far it may be off (0 for a boolean). Else it
// is an error (INDETERMINATE upstream), never a confident collision or clear. `centre`
// (when given) receives the common's centre of mass. `facts_a` / `facts_b` (when given): the
// operand facts that hold `sa` / `sb` (see `SolidFacts`).
//
// For what the VOLUME of a part counts twice, the volume, also one of nothing, is held against
// `seen`: what the two share when measured without a boolean. `about` then receives where the common
// is and how far its volume may be off: where no attempt agrees with that measurement, it is between
// the two. Every other question (interference, collision, insertion, motion) does without, but where
// one of the two is made of triangles: there no answer that is not what `TriangleCheck` measures
// counts. What that cannot measure is held against the search for crossings alone, as that of any other
// two is, where that could look everywhere.
static Integral checked_common(const TopoDS_Shape& sa, const TopoDS_Shape& sb, gp_Pnt* centre,
                               const SolidFacts* facts_a, const SolidFacts* facts_b,
                               const Overlap* seen = nullptr, CommonAt* about = nullptr) {
  LineSearch lines(imprint_crossings({sa, sb}));
  SharedByTwo shared(lines, seen);
  TriangleCheck own(sa, sb);
  const auto fits = [&](double volume) {
    return seen == nullptr ? own.allows(volume) || (own.unknown() && lines.complete())
                           : seen->can_be(volume);
  };
  // (A verdict on two bodies takes 1e-4 mm³ for none.)
  const auto known = [](const Integral& v) {
    return v.error <= std::max(1e-4, BOOLEAN_VOLUME_REL * v.value);
  };
  // The answer from a volume that is known and right as far as can be seen. Where not everything could be
  // looked at, what the two share lies between it and what is measured without a boolean. (With `seen`,
  // `about` says so.)
  const auto believed = [&](const Integral& v) -> Integral {
    if (lines.complete() || seen != nullptr) {
      return {v.value, 0.0};
    }
    const Integral& other = shared.measured().measured();
    const double low = std::max(0.0, std::min(v.value, other.value - other.error));
    const double high = std::max(v.value, other.value + other.error);
    return {0.5 * (low + high), 0.5 * (high - low)};
  };
  const auto describe = [&](const TopoDS_Shape& r, double volume, double fuzzy) {
    if (centre == nullptr || r.IsNull()) {
      return;
    }
    const MassProperties whole = volume_properties(r);
    *centre = gp_Pnt(whole.centre);
    if (seen == nullptr || about == nullptr) {
      return;
    }
    // A fuzzy boolean may move the walls of its result by the fuzzy value, and gaps may hide
    // something; but the volume is no further off than it was seen to be.
    const double area = area_integral(r).value;
    about->error = whole.mass.error +
                  std::min(fuzzy * area + in_tolerances(r),
                           std::fabs(volume - seen->measured().value) + seen->measured().error);
    about->thin = volume <= 0.5 * area * BOOLEAN_SIDE_TOL;
    const std::shared_ptr<BoundaryIndex> index = boundary_index(r);
    if (index->atoms.usable && !index->tree.nodes.empty()) {
      about->box = index->tree.nodes[0].box;
    }
  };
  TopoDS_Shape result;
  bool wrong = false;
  std::optional<Integral> vague;  // of all that are right but for an error that is too large, the closest
  const Integral first = common_of(sa, sb, 0.0, result, wrong, facts_a, facts_b, lines, shared);
  const double vol = first.value;
  const bool right = !wrong, lost = lines.lost() || !(vol > 1e-6);
  const auto told = [&](const Integral& v) {
    if (!known(v) && (!vague || v.error < vague->error)) {
      vague = v;
    }
    return known(v);
  };
  if (right && fits(vol)) {
    if (!(vol > 1e-6) && told(first)) {
      return believed(first);
    }
    const double mass_a = operand_mass(facts_a, sa);
    const double mass_b = operand_mass(facts_b, sb);
    const double smaller = std::min(std::fabs(mass_a), std::fabs(mass_b));
    if ((!(vol >= 0.5 * smaller) || common_is_consistent(result, sa, sb)) && told(first)) {
      describe(result, vol, 0.0);
      return believed(first);
    }
  }
  if (own.unknown() && !lines.complete()) {
    throw std::runtime_error("common_volume: " + own.why(vol));
  }
  const auto again = [&](double fuzzy) -> std::optional<Integral> {
    TopoDS_Shape retry;
    const Integral v = common_of(sa, sb, fuzzy, retry, wrong, facts_a, facts_b, lines, shared);
    if (!wrong && (!(v.value > 1e-6) || common_is_consistent(retry, sa, sb)) && fits(v.value) &&
        told(v)) {
      describe(retry, v.value, fuzzy);
      return believed(v);
    }
    return std::nullopt;
  };
  const auto with_lines = [&](std::size_t most_pairs) -> std::optional<Integral> {
    std::optional<Integral> v;
    while (t_draw_lines && !v && lines.draw(most_pairs)) {
      try {
        v = again(0.0);
      } catch (...) {
        break;  // the kernel gives up on these operands
      }
    }
    lines.undraw();
    return v;
  };
  const auto with_fuzz = [&]() -> std::optional<Integral> {
    const std::optional<Integral> v = again(1e-5);
    return v ? v : again(1e-4);
  };
  // What the two share as it is seen without a boolean, if that is known closely (to 1 %, or 0.01 mm³): and
  // it is nothing only where their faces do not cross and no point lies in both. (Of a solid turned inside out
  // a boolean takes what lies around it.)
  const auto close = [&](const Integral& v) {
    const double mass_a = operand_mass(facts_a, sa), mass_b = operand_mass(facts_b, sb);
    return mass_a > 0.0 && mass_b > 0.0 &&
           v.error <= std::min(std::max(0.01 * v.value, 0.01), 0.5 * std::min(mass_a, mass_b));
  };
  const auto without_boolean = [&]() -> std::optional<Integral> {
    const bool share = lines.cross() || shared.in_both();
    if (seen != nullptr || !(share || lines.complete())) {
      return std::nullopt;
    }
    const Overlap& without = shared.measured();
    const bool nothing = without.can_be(0.0);
    if (!without.told() || nothing == share || !close(without.measured()) ||
        !fits(nothing ? 0.0 : without.measured().value)) {
      return std::nullopt;
    }
    if (centre != nullptr) {
      *centre = gp_Pnt(without.centre());
    }
    return nothing ? Integral{0.0, 0.0} : without.measured();
  };
  // An empty common has lost its lines; of too large a one that has them the kernel took faces for each
  // other that are none. (Each way seldom helps the other.) Between two bodies nearly in one place it takes
  // many lines, and long: then rather an answer that is known less closely.
  constexpr std::size_t FIRST = 30, ALL = LineSearch::MOST_PAIRS;
  std::optional<Integral> mended;
  if (lost) {
    mended = with_lines(FIRST);
    mended = mended ? mended : without_boolean();
    mended = mended ? mended : with_lines(ALL);
    mended = mended ? mended : with_fuzz();
  } else {
    mended = with_fuzz();
    mended = mended ? mended : with_lines(ALL);
    mended = mended ? mended : without_boolean();
  }
  if (mended) {
    return *mended;
  }
  if (right && seen != nullptr && about != nullptr) {
    // The two disagree, or the measurement is not close enough to say: what is shared is what the
    // one says, or the other, or lies between.
    const Integral& other = seen->measured();
    const double low = std::max(0.0, std::min(vol - first.error, other.value - other.error));
    const double high = std::max(vol + first.error, other.value + other.error);
    if (!std::isfinite(high)) {
      throw std::runtime_error(std::string("common_volume: ") + NOT_TOLD);
    }
    about->error = 0.5 * (high - low);
    return {0.5 * (low + high), 0.0};
  }
  if (seen != nullptr && about != nullptr) {
    // No boolean is right: what is measured without one, from where the lines are seen best.
    SharedByTwo again(lines);
    const Overlap& without = again.measured();
    if (without.told() && close(without.measured()) &&
        (lines.cross() || shared.in_both() || without.can_be(0.0))) {
      if (centre != nullptr) {
        *centre = gp_Pnt(without.centre());
      }
      about->error = without.measured().error;
      return {without.measured().value, 0.0};
    }
  }
  if (vague && seen == nullptr && close(*vague)) {
    return *vague;
  }
  if (right && seen == nullptr && !fits(vol)) {
    throw std::runtime_error("common_volume: " + own.why(vol));
  }
  throw std::runtime_error(
      "common_volume: the boolean intersection is inconsistent with the point classifier "
      "(it contradicts its operands) even with a fuzzy tolerance");
}

// The solids the faces of non-solid shapes bound (an STL mesh), and the closed surfaces they
// form, each as a solid of its own; defined with `survey` below.
static std::vector<TopoDS_Shape> mesh_solids(const TopoDS_Shape& group, const char*& why,
                                             bool touching);
static std::vector<TopoDS_Shape> mesh_surfaces(const TopoDS_Shape& group, const char*& why,
                                               bool touching);

// Whether the volume through the faces of `group` counts each place in it once: a place in two
// bodies counts twice, one in a cavity in material not at all, and one in a surface that faces
// inwards and is no cavity less than that. What the faces share with themselves counts it by the
// square of the times: that is the same only where each is 0 or 1. Nothing where that could not be
// measured.
static std::optional<bool> counts_once(const TopoDS_Shape& group, Skins& skins) {
  const Integral volume = volume_integral(group);
  Overlap itself(group, group, skins);
  if (!itself.told()) {
    return std::nullopt;
  }
  return std::fabs(volume.value - itself.measured().value) <= volume.error + itself.measured().error;
}

// The measured PIECES of `s` with their compound paths (child indices from `s`), in
// pre-order: every SOLID, and the solids that its NON-SOLID members bound (`mesh_solids`) —
// an imported STL reads as a compound of triangle faces with no solid, and skipping it would
// measure it as empty (a silent pass). The loose faces of one compound are one mesh (its
// pieces share the compound's path); a shell member is one of its own. Faces that bound no
// measurable solid are ONE piece without a solid (`why` says why): a measurement that meets
// it fails (`require_solid`). Wires, edges and vertices hold no volume and are no piece.
//
// With `skins` (what the volume of `s` counts more than once is asked for) the bodies of one
// mesh are pieces with a path of their own, past the other members of its compound (from `first`
// on), and may overlap one another; a closed mesh whose volume does not add up from them is an
// error.
struct PathSolid {
  std::vector<std::uint32_t> path;
  TopoDS_Shape solid;  // null: the faces bound no measurable volume (`why`)
  TopoDS_Shape faces;  // of a piece without a solid
  Bnd_Box box;
  bool mesh = false;  // made from non-solid members, not a solid as built
  // A new shape of this measurement — a mesh's solid (`mesh_solids` builds it anew on every
  // call), a union's (`fuse_groups`): no other measurement ever meets it, so its operand
  // facts are the call's own (`common_volume_of`), never a batch's, which would only keep it
  // alive until the batch ends.
  bool made = false;
  const char* why = nullptr;
};

static void add_mesh_pieces(const TopoDS_Shape& group, const std::vector<std::uint32_t>& path,
                            int first, Skins* skins, std::vector<PathSolid>& out) {
  const char* why = nullptr;
  std::vector<TopoDS_Shape> solids;
  if (skins == nullptr) {
    solids = mesh_solids(group, why, /*touching=*/false);
  } else {
    solids = mesh_surfaces(group, why, /*touching=*/true);
    // Surfaces that all face outwards are a body each. One that faces inwards may be a cavity, and
    // where the surfaces cannot be told apart their bodies may overlap: then all that is known is
    // whether the faces together count each place once.
    const bool inwards = std::any_of(solids.begin(), solids.end(), [](const TopoDS_Shape& x) {
      return x.Orientation() == TopAbs_REVERSED;
    });
    if (inwards || (why != nullptr && bounds_volume(group))) {
      const std::optional<bool> once = counts_once(group, *skins);
      if (!once) {
        throw std::runtime_error(
            "a mesh in it has a cavity, or bodies that meet, and too many long triangles to measure "
            "whether it counts a place twice (supply it as STEP)");
      }
      if (!*once) {
        throw std::runtime_error(
            std::string("a mesh in it is ") +
            (why != nullptr ? why
                            : "a closed surface that faces inwards and is no cavity, or bodies that "
                              "overlap beside a cavity (export the bodies apart from each other, or "
                              "as STEP)"));
      }
      solids = mesh_solids(group, why, /*touching=*/true);
    }
  }
  if (why != nullptr) {
    PathSolid p;
    p.path = path;
    p.mesh = true;
    p.made = true;
    p.why = why;
    p.faces = group;
    add_box(group, p.box);
    if (p.box.IsVoid()) {
      p.box.SetWhole();  // no extent that rules a meeting out
    } else {
      p.box.Enlarge(1e-7);
    }
    out.push_back(p);
    return;
  }
  for (std::size_t k = 0; k < solids.size(); ++k) {
    const TopoDS_Shape& solid = solids[k];
    PathSolid p;
    p.path = path;
    if (skins != nullptr && solids.size() > 1) {
      p.path.push_back(static_cast<std::uint32_t>(first) + static_cast<std::uint32_t>(k));
    }
    p.solid = solid;
    p.mesh = true;
    p.made = true;
    add_box(solid, p.box);
    p.box.Enlarge(1e-7);
    out.push_back(p);
  }
}

static void collect_path_solids(const TopoDS_Shape& s, std::vector<std::uint32_t>& path,
                                Skins* skins, std::vector<PathSolid>& out) {
  if (s.IsNull()) {
    return;
  }
  if (s.ShapeType() == TopAbs_SOLID) {
    PathSolid p;
    p.path = path;
    p.solid = s;
    add_box(s, p.box);
    p.box.Enlarge(1e-7);
    out.push_back(p);
    return;
  }
  if (s.ShapeType() == TopAbs_COMPOUND || s.ShapeType() == TopAbs_COMPSOLID) {
    TopoDS_Compound faces;  // the loose faces, made on the first one
    BRep_Builder builder;
    std::uint32_t i = 0;
    for (TopoDS_Iterator it(s); it.More(); it.Next(), ++i) {
      if (it.Value().ShapeType() == TopAbs_FACE) {
        if (faces.IsNull()) {
          builder.MakeCompound(faces);
        }
        builder.Add(faces, it.Value());
        continue;
      }
      path.push_back(i);
      collect_path_solids(it.Value(), path, skins, out);
      path.pop_back();
    }
    if (!faces.IsNull()) {
      const int others = s.NbChildren() - faces.NbChildren();
      add_mesh_pieces(faces, path, others > 0 ? s.NbChildren() : 0, skins, out);
    }
    return;
  }
  add_mesh_pieces(s, path, 0, skins, out);
}

// Whether any piece is a mesh (`PathSolid::mesh`).
static bool has_mesh(const std::vector<PathSolid>& pieces) {
  for (const PathSolid& p : pieces) {
    if (p.mesh) {
      return true;
    }
  }
  return false;
}

// A measurement whose boxes say it meets piece `p` needs its solid: a piece without one
// cannot say what it shares, so the measurement fails (INDETERMINATE upstream) — never skips
// it as if it were empty.
static void require_solid(const PathSolid& p, const char* what) {
  if (!p.solid.IsNull()) {
    return;
  }
  std::string where;
  for (std::uint32_t k : p.path) {
    where += where.empty() ? " at compound path " : ".";
    where += std::to_string(k + 1);
  }
  throw std::runtime_error(std::string(what) + ": the non-solid member" + where + " is " +
                           p.why + ", so what it shares with another body cannot be measured");
}

static std::vector<PathSolid> path_solids(const TopoDS_Shape& s, Skins* skins = nullptr) {
  std::vector<PathSolid> out;
  std::vector<std::uint32_t> path;
  collect_path_solids(s, path, skins, out);
  return out;
}

static bool meshes_hold(const TopoDS_Shape& outer, const std::vector<gp_Pnt>& near) {
  for (const PathSolid& piece : path_solids(outer)) {
    if (!piece.mesh) {
      continue;  // a solid as built: `holds_inside` classified it
    }
    std::unique_ptr<SolidSide> side;
    for (const gp_Pnt& p : near) {
      if (piece.box.IsOut(p)) {
        continue;
      }
      require_solid(piece, "separation");
      if (!side) {
        side = std::make_unique<SolidSide>(piece.solid);
      }
      const TopAbs_State at = side->of(p, 1.0e-7);
      if (at == TopAbs_IN || at == TopAbs_ON) {
        return true;
      }
    }
  }
  return false;
}

// Whether two solids whose boxes overlap are nevertheless provably APART — their boundaries
// a positive distance from each other and neither inside the other (the `separation` test):
// then they share no volume, without the boolean (which classifies every face of a big part
// such as the yoke against every small part near it). A touching or nested pair is never
// "apart", so its common is measured.
static bool provably_apart(const TopoDS_Shape& a, const TopoDS_Shape& b) {
  return boundaries_apart(a, b, 1.0e-6) && !holds_inside(a, b) && !holds_inside(b, a) &&
         TriangleCheck(a, b).allows(0.0);
}

// `provably_apart` with the boundary indexes of the two solids kept in `slot_a` / `slot_b`
// (built on first use): a solid tried against many others is indexed once.
static bool provably_apart(const TopoDS_Shape& a, std::shared_ptr<BoundaryIndex>& slot_a,
                           const TopoDS_Shape& b, std::shared_ptr<BoundaryIndex>& slot_b) {
  if (!slot_a) {
    slot_a = boundary_index(a);
  }
  if (!slot_b) {
    slot_b = boundary_index(b);
  }
  return boundaries_apart(a, *slot_a, b, *slot_b, 1.0e-6) && !holds_inside(a, b, slot_a.get()) &&
         !holds_inside(b, a, slot_b.get()) && TriangleCheck(a, b).allows(0.0);
}

// How much work the boolean of `a` and `b` is, `most` or more where it is no less: of the faces that
// reach into the box of the other, how many pairs have boxes that meet, and 40 for each face. (The long
// triangles of a round end face all meet in one corner: each meets every other.)
static double boolean_work(const TopoDS_Shape& a, const TopoDS_Shape& b, double most) {
  std::vector<std::array<double, 6>> boxes;
  for (const auto& [x, y] : {std::pair{&a, &b}, std::pair{&b, &a}}) {
    Bnd_Box other;
    add_box(*y, other);
    for (TopExp_Explorer ex(*x, TopAbs_FACE); ex.More(); ex.Next()) {
      Bnd_Box face;
      add_box(ex.Current(), face);
      if (!face.IsOut(other)) {
        std::array<double, 6>& at = boxes.emplace_back();
        face.Get(at[0], at[1], at[2], at[3], at[4], at[5]);
      }
    }
  }
  double work = 40.0 * static_cast<double>(boxes.size());
  // Along the axis where the boxes are the shortest for the room they lie in.
  int axis = 0;
  double least = HUGE_VAL;
  for (int k = 0; k < 3; ++k) {
    double low = HUGE_VAL, high = -HUGE_VAL, sum = 0.0;
    for (const std::array<double, 6>& at : boxes) {
      low = std::min(low, at[k]);
      high = std::max(high, at[k + 3]);
      sum += at[k + 3] - at[k];
    }
    if (sum < least * (high - low)) {
      least = sum / (high - low);
      axis = k;
    }
  }
  std::sort(boxes.begin(), boxes.end(),
            [&](const auto& x, const auto& y) { return x[axis] < y[axis]; });
  double looks = 0.0;
  for (std::size_t i = 0; i < boxes.size(); ++i) {
    for (std::size_t j = i + 1; j < boxes.size() && boxes[j][axis] <= boxes[i][axis + 3]; ++j) {
      bool meet = true;
      for (int k = 0; k < 3; ++k) {
        meet = meet && boxes[j][k] <= boxes[i][k + 3] && boxes[i][k] <= boxes[j][k + 3];
      }
      work += meet ? 1.0 : 0.0;
      looks += 1.0;
      if (work >= most || looks >= 200.0 * most) {
        return most;
      }
    }
  }
  return work;
}

// A million of `boolean_work` takes some 5 s and 500 MB: a round STL of 20,000 triangles that stands
// on a cylinder has 12 million. (Two such ends that meet take some twenty times as long.) A volume does
// not ask for more than MOST, and of two bodies without a curved face not for more than FLAT.
static constexpr double MOST_BOOLEAN_WORK = 5e6, FLAT_BOOLEAN_WORK = 1e4;

// The verified common (`checked_common`) of two solids whose boxes overlap, 0 without a boolean
// when they are `provably_apart`. With `skins` both answers are held against what the two share when
// measured without a boolean: the extrema find no gap of 0 either where two faces cross in a ring
// within both.
static double solid_common(const TopoDS_Shape& a, std::shared_ptr<BoundaryIndex>& slot_a,
                           const SolidFacts* facts_a, const TopoDS_Shape& b,
                           std::shared_ptr<BoundaryIndex>& slot_b, const SolidFacts* facts_b,
                           Skins* skins, gp_Pnt& centre, CommonAt& about) {
  std::optional<Overlap> seen;
  if (skins != nullptr) {
    seen.emplace(a, b, *skins);
  }
  if (provably_apart(a, slot_a, b, slot_b) && (!seen || seen->can_be(0.0))) {
    return 0.0;
  }
  if (skins != nullptr && boolean_work(a, b, MOST_BOOLEAN_WORK) >= MOST_BOOLEAN_WORK) {
    if (const std::optional<Bounds> bounds = shared_bounds(a, b, *skins)) {
      about.error = 0.5 * (bounds->most - bounds->least);
      Bnd_Box box_a, box_b;
      add_box(a, box_a);
      add_box(b, box_b);
      about.box = where_both(box_a, box_b);
      centre = gp_Pnt(bounds->centre);
      return bounds->least + about.error;
    }
    throw std::runtime_error(
        "common_volume: too many faces (or long triangles of a mesh) lie where the two meet to "
        "intersect them");
  }
  const Integral shared =
      checked_common(a, b, &centre, facts_a, facts_b, seen ? &*seen : nullptr, &about);
  about.error = std::max(about.error, shared.error);
  return shared.value;
}

// The operand facts (`SolidFacts`) that hold piece `p` of an operand whose own solids are held
// by `kept`: the call's own (`own`) for a solid the call made itself (`PathSolid::made`).
static const SolidFacts* facts_of(const PathSolid& p, const SolidFacts* kept,
                                  const SolidFacts* own) {
  return p.made ? own : kept;
}

// The sum of the verified commons of every solid of `as` with every solid of `bs` whose boxes
// overlap and that are not provably apart. `a_hits[j]` / `b_hits[i]` (when given) receive the
// indices of the solids of `as` sharing volume with `bs[j]` / of `bs` sharing volume with
// `as[i]`. `facts_a` / `facts_b`: the operand facts of the solids of `as` / `bs`, `own` the
// call's own for the solids it made (`facts_of`; see `SolidFacts`).
static Integral pairwise_common(const std::vector<PathSolid>& as, const std::vector<PathSolid>& bs,
                                std::vector<std::vector<std::size_t>>* a_hits,
                                std::vector<std::vector<std::size_t>>* b_hits,
                                const SolidFacts* facts_a, const SolidFacts* facts_b,
                                const SolidFacts* own) {
  Integral total{0.0, 0.0};
  std::vector<std::shared_ptr<BoundaryIndex>> index_a(as.size()), index_b(bs.size());
  for (std::size_t i = 0; i < as.size(); ++i) {
    for (std::size_t j = 0; j < bs.size(); ++j) {
      const PathSolid& x = as[i];
      const PathSolid& y = bs[j];
      if (x.box.IsOut(y.box)) {
        continue;
      }
      require_solid(x, "common_volume");
      require_solid(y, "common_volume");
      if (provably_apart(x.solid, index_a[i], y.solid, index_b[j])) {
        continue;
      }
      const Integral v = checked_common(x.solid, y.solid, nullptr, facts_of(x, facts_a, own),
                                        facts_of(y, facts_b, own));
      total.value += v.value;
      total.error += v.error;
      if (v.value + v.error > 1e-6) {
        if (a_hits != nullptr) {
          (*a_hits)[j].push_back(i);
        }
        if (b_hits != nullptr) {
          (*b_hits)[i].push_back(j);
        }
      }
    }
  }
  return total;
}

static std::size_t group_root(std::vector<std::size_t>& parent, std::size_t i) {
  while (parent[i] != i) {
    parent[i] = parent[parent[i]];
    i = parent[i];
  }
  return i;
}

// Group the solids of `side` that OVERLAP INSIDE the other operand: every two solids that
// both share volume with one solid of the other operand (`partners[k]`, from
// `pairwise_common`) and share volume with each other land in one group (`parent`, a
// union-find over the indices of `side`). Whether any group of two or more was formed.
// `facts`: the operand facts of the solids of `side`, `own` the call's own (`facts_of`).
static bool group_overlaps(const std::vector<PathSolid>& side,
                           const std::vector<std::vector<std::size_t>>& partners,
                           std::vector<std::size_t>& parent, const SolidFacts* facts,
                           const SolidFacts* own) {
  parent.resize(side.size());
  for (std::size_t i = 0; i < side.size(); ++i) {
    parent[i] = i;
  }
  std::set<std::pair<std::size_t, std::size_t>> tried;
  std::vector<std::shared_ptr<BoundaryIndex>> index(side.size());
  bool grouped = false;
  for (const std::vector<std::size_t>& list : partners) {
    for (std::size_t p = 0; p < list.size(); ++p) {
      for (std::size_t q = p + 1; q < list.size(); ++q) {
        const std::size_t i = std::min(list[p], list[q]);
        const std::size_t j = std::max(list[p], list[q]);
        if (group_root(parent, i) == group_root(parent, j) || !tried.insert({i, j}).second) {
          continue;
        }
        const PathSolid& x = side[i];
        const PathSolid& y = side[j];
        if (x.box.IsOut(y.box) || provably_apart(x.solid, index[i], y.solid, index[j])) {
          continue;
        }
        const Integral v = checked_common(x.solid, y.solid, nullptr, facts_of(x, facts, own),
                                          facts_of(y, facts, own));
        if (v.value + v.error > 1e-6) {
          parent[group_root(parent, j)] = group_root(parent, i);
          grouped = true;
        }
      }
    }
  }
  return grouped;
}

// `side` with each group of `parent` (`group_overlaps`) replaced by the solids of its n-ary
// union (one General Fuse, the operands untouched), in the order of the groups' first
// members; the other solids as they are.
static std::vector<PathSolid> fuse_groups(const std::vector<PathSolid>& side,
                                          std::vector<std::size_t>& parent) {
  std::vector<std::vector<std::size_t>> groups(side.size());
  for (std::size_t i = 0; i < side.size(); ++i) {
    groups[group_root(parent, i)].push_back(i);
  }
  std::sort(groups.begin(), groups.end(),
            [](const std::vector<std::size_t>& x, const std::vector<std::size_t>& y) {
              return !x.empty() && (y.empty() || x[0] < y[0]);
            });
  std::vector<PathSolid> out;
  for (const std::vector<std::size_t>& g : groups) {
    if (g.empty()) {
      continue;
    }
    if (g.size() == 1) {
      out.push_back(side[g[0]]);
      continue;
    }
    std::vector<TopoDS_Shape> operands;
    for (const std::size_t i : g) {
      operands.push_back(side[i].solid);
    }
    const TopoDS_Shape merged =
        boolean_of(BooleanKind::Fuse, "common_volume: an operand's overlapping solids", operands);
    for (TopExp_Explorer ex(merged, TopAbs_SOLID); ex.More(); ex.Next()) {
      PathSolid p;
      p.path = side[g[0]].path;
      p.solid = ex.Current();
      p.made = true;
      add_box(p.solid, p.box);
      p.box.Enlarge(1e-7);
      out.push_back(p);
    }
  }
  return out;
}

bool OcctCtx::valid_single_solid(std::size_t body) {
  try {
    const TopoDS_Shape& shape = at(body);
    TopTools_IndexedMapOfShape solids, faces, solid_faces;
    TopExp::MapShapes(shape, TopAbs_SOLID, solids);
    if (solids.Extent() != 1) {
      return false;
    }
    TopExp::MapShapes(shape, TopAbs_FACE, faces);
    TopExp::MapShapes(solids(1), TopAbs_FACE, solid_faces);
    return faces.Extent() == solid_faces.Extent() &&
           BRepCheck_Analyzer(shape).IsValid() && signed_volume(solids(1)) > 0.0;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT solid validation: ") + e.GetMessageString());
  }
}

// Both the bearing overlap and its exemption are bounded by the exact trimmed
// ground face. A ledge elsewhere on the same seat plane cannot enlarge them.
static TopoDS_Shape bearing_common(const TopoDS_Shape& a, const TopoDS_Shape& b) {
  SolidCommon op;
  TopTools_ListOfShape objects, tools;
  objects.Append(a);
  tools.Append(b);
  op.SetArguments(objects);
  op.SetTools(tools);
  op.SetNonDestructive(Standard_True);
  op.Build();
  if (!op.IsDone() || op.HasErrors()) {
    throw std::runtime_error("spring bearing intersection failed");
  }
  return op.Shape();
}

static TopoDS_Shape bearing_prism(const TopoDS_Shape& face, const gp_Dir& axis, double half) {
  gp_Trsf offset;
  offset.SetTranslation(gp_Vec(axis) * -half);
  BRepPrimAPI_MakePrism prism(face.Moved(TopLoc_Location(offset)), gp_Vec(axis) * (2.0 * half));
  prism.Build();
  if (!prism.IsDone() || prism.Shape().IsNull()) {
    throw std::runtime_error("spring bearing extrusion failed");
  }
  return prism.Shape();
}

static std::vector<TopoDS_Face> bearing_faces(const TopoDS_Shape& shape,
                                             const gp_Dir& outward, double cosine) {
  TopTools_IndexedMapOfShape faces;
  for (TopExp_Explorer solid(shape, TopAbs_SOLID); solid.More(); solid.Next()) {
    TopExp::MapShapes(solid.Current(), TopAbs_FACE, faces);
  }
  if (faces.IsEmpty()) {
    throw std::runtime_error("spring bearing needs a solid with oriented faces");
  }
  std::vector<TopoDS_Face> result;
  for (int i = 1; i <= faces.Extent(); ++i) {
    const TopoDS_Face face = TopoDS::Face(faces(i));
    const BRepAdaptor_Surface surface(face);
    if (surface.GetType() != GeomAbs_Plane) {
      continue;
    }
    const gp_Ax3 plane = surface.Plane().Position();
    gp_Dir normal = plane.XDirection().Crossed(plane.YDirection());
    if (face.Orientation() == TopAbs_REVERSED) {
      normal.Reverse();
    }
    if (normal.Dot(outward) >= cosine) {
      result.push_back(face);
    }
  }
  return result;
}

// A private copy of `face` (`BRepBuilderAPI_Copy`: the same geometry, tolerances and sub-shape
// order, no shared TShape), so a prism of it writes nothing another shape reads.
static TopoDS_Shape private_face(const TopoDS_Shape& face, const char* what) {
  BRepBuilderAPI_Copy copier(face, /*copyGeom=*/Standard_True, /*copyMesh=*/Standard_False);
  if (!copier.IsDone() || copier.Shape().IsNull()) {
    throw std::runtime_error(what);
  }
  return copier.Shape();
}

// The body of `planar_bearing`: the area, the offset and the mask (pushed by the method,
// dropped by `planar_bearing_measure`). It READS the arena and writes only edges and
// vertices a prism sweeps: `BRepPrimAPI_MakePrism` (no copy) records the new lateral faces'
// curves on the edges of the face it extrudes, and points on its vertices.
// * The probe prisms extrude faces of `coil`, whose edges other shapes may share: two
//   placements of one coil (`locate`) are two handles over the same TShapes, which other
//   chains of a measurement batch read at the same time.
// * Each mask prism extrudes a face of the non-destructive common of a SEAT face with a
//   probe prism. That face keeps the seat's unsplit edges (or IS the seat face), so the
//   prism would write the SEAT, which other coils of a measurement batch read at the same
//   time.
// With `private_mask` (the measurement, whose prisms are all dropped) both extrude private
// copies of their faces (`private_face`), so the coil and the seat are only READ. The copy
// is the same geometry, so the extrusion succeeds or fails exactly as the face's own would
// and the probe's common with each seat face is the same: the values and errors are the
// method's (a copy that fails, never seen, is an error of its own). Only the dropped prisms'
// curves are no longer left on the coil and the seat: they name surfaces of those discarded
// prisms alone, so no lookup by face ever finds them.
static TopoDS_Compound planar_bearing_mask(const OcctCtx& ctx, std::size_t coil,
                                           std::size_t seat, rust::Slice<const double> plane,
                                           double tolerance, bool private_mask, double& area,
                                           double& offset) {
  try {
    if (plane.size() != 9 || !std::isfinite(tolerance) || tolerance <= 0.0) {
      throw std::runtime_error("invalid spring bearing plane");
    }
    const gp_Pnt origin(plane[0], plane[1], plane[2]);
    const gp_Dir axis(plane[3], plane[4], plane[5]);
    const gp_Dir inward(plane[6], plane[7], plane[8]);
    constexpr double eps = 1e-6;
    const auto pads = bearing_faces(ctx.at(coil), axis, 1.0 - 1e-10);
    const auto seats = bearing_faces(ctx.at(seat), inward.Reversed(), std::cos(M_PI / 1800.0));
    TopoDS_Compound mask;
    BRep_Builder builder;
    builder.MakeCompound(mask);
    area = 0.0;
    offset = 0.0;
    for (const TopoDS_Face& pad : pads) {
      const gp_Pnt pos = BRepAdaptor_Surface(pad).Plane().Location();
      const double delta = gp_Vec(pos, origin).Dot(gp_Vec(axis));
      if (std::abs(delta) > eps) {
        continue;
      }
      gp_Trsf to_plane;
      to_plane.SetTranslation(gp_Vec(axis) * delta);
      const TopoDS_Shape probe_face =
          private_mask ? private_face(pad, "spring bearing pad could not be copied")
                       : static_cast<const TopoDS_Shape&>(pad);
      const TopoDS_Shape prism =
          bearing_prism(probe_face.Moved(TopLoc_Location(to_plane)), axis, tolerance);
      for (const TopoDS_Face& base : seats) {
        Bnd_Box pad_box, seat_box;
        add_box(prism, pad_box);
        add_box(base, seat_box);
        if (pad_box.IsOut(seat_box)) {
          continue;
        }
        const gp_Pln plane = BRepAdaptor_Surface(base).Plane();
        const gp_Dir normal = plane.Axis().Direction();
        const double signed_offset =
            gp_Vec(origin, plane.Location()).Dot(gp_Vec(normal)) / normal.Dot(axis);
        const bool parallel = gp_Vec(normal).Crossed(gp_Vec(axis)).Magnitude() <= 1e-10;
        if (parallel && std::abs(signed_offset) > tolerance) {
          continue;
        }
        const TopoDS_Shape overlap = bearing_common(base, prism);
        for (TopExp_Explorer f(overlap, TopAbs_FACE); f.More(); f.Next()) {
          const Integral measured = area_integral(f.Current());
          const double patch_area = measured.value;
          if (!std::isfinite(patch_area) || !std::isfinite(measured.error)) {
            throw std::runtime_error("the spring bearing area could not be measured closely");
          }
          if (patch_area > eps * eps) {
            if (!parallel || !std::isfinite(signed_offset)) {
              throw std::runtime_error("finished spring bearing is tilted relative to the coil plane");
            }
            if (area > 0.0 && std::abs(signed_offset - offset) > eps) {
              throw std::runtime_error("finished spring bearing has more than one height");
            }
            offset = signed_offset;
            const TopoDS_Shape patch =
                private_mask ? private_face(f.Current(), "spring bearing patch could not be copied")
                             : f.Current();
            builder.Add(mask, bearing_prism(patch, axis, tolerance));
            area += patch_area;
          }
        }
      }
    }
    return mask;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT spring bearing: ") + e.GetMessageString());
  }
}

std::size_t OcctCtx::planar_bearing(std::size_t coil, std::size_t seat,
                                   rust::Slice<const double> plane, double tolerance,
                                   double& area, double& offset) {
  const TopoDS_Compound mask = planar_bearing_mask(*this, coil, seat, plane, tolerance,
                                                   /*private_mask=*/false, area, offset);
  return area > 0.0 ? push(mask) : 0;
}

bool OcctCtx::planar_bearing_measure(std::size_t coil, std::size_t seat,
                                     rust::Slice<const double> plane, double tolerance,
                                     double& area, double& offset) const {
  try {
    planar_bearing_mask(*this, coil, seat, plane, tolerance, /*private_mask=*/true, area,
                        offset);
    return area > 0.0;
  } catch (const std::exception&) {
    throw;  // the method's own error, exactly
  } catch (...) {
    // A batch worker must never let a foreign exception escape (cxx would terminate).
    throw std::runtime_error("OCCT spring bearing: unknown C++ exception");
  }
}

rust::Vec<double> OcctCtx::cylindrical_spans(std::size_t member, double nominal_radius,
                                             bool bore) const {
  try {
    struct Cylinder {
      double radius;
      gp_Pnt origin;
      gp_Dir axis;
      std::vector<std::pair<double, double>> covered;
      std::vector<TopoDS_Face> faces;
      std::vector<double> trims;
    };
    constexpr double eps = 1e-7;
    const double two_pi = 2.0 * M_PI;
    const double cos_limit = std::cos(M_PI / 1800.0);
    std::vector<Cylinder> cylinders;
    TopTools_IndexedMapOfShape faces;
    for (TopExp_Explorer solid(at(member), TopAbs_SOLID); solid.More(); solid.Next()) {
      TopExp::MapShapes(solid.Current(), TopAbs_FACE, faces);
    }
    if (faces.IsEmpty()) {
      throw std::runtime_error("spring guide needs a solid with oriented faces");
    }
    for (int i = 1; i <= faces.Extent(); ++i) {
      const TopoDS_Face face = TopoDS::Face(faces(i));
      const BRepAdaptor_Surface surface(face);
      if (surface.GetType() != GeomAbs_Cylinder) {
        continue;
      }
      const gp_Cylinder cylinder = surface.Cylinder();
      const bool inward = cylinder.Direct() == (face.Orientation() == TopAbs_REVERSED);
      if (inward != bore) {
        continue;
      }
      const gp_Dir dir = cylinder.Axis().Direction();
      if (std::abs(dir.Z()) < cos_limit) {
        continue;
      }
      const gp_Pnt base = cylinder.Location();
      const gp_Pnt origin = base.Translated(gp_Vec(dir) * (-base.Z() / dir.Z()));
      if (std::hypot(origin.X(), origin.Y()) > 0.025 + eps) {
        continue;
      }
      const gp_Dir axis = dir.Z() > 0.0 ? dir : dir.Reversed();
      const double radius = cylinder.Radius();
      auto same = std::find_if(cylinders.begin(), cylinders.end(), [&](const Cylinder& c) {
        return std::abs(radius - c.radius) < eps &&
               origin.Distance(c.origin) < eps && axis.Angle(c.axis) < eps;
      });
      if (same == cylinders.end()) {
        cylinders.push_back({radius, origin, axis, {}, {}, {}});
        same = std::prev(cylinders.end());
      }
      same->faces.push_back(face);
      double u0, u1, v0, v1;
      BRepTools::UVBounds(face, u0, u1, v0, v1);
      const auto to_z = [&](double v) { return base.Z() + dir.Z() * v; };
      const double z0 = to_z(v0), z1 = to_z(v1);
      const double full_area = two_pi * radius * (v1 - v0);
      const Integral area = area_integral(face);
      if (std::abs(u1 - u0 - two_pi) <= eps && full_area > 0.0 &&
          std::abs(area.value - full_area) + area.error <= eps * std::max(1.0, full_area)) {
        same->covered.emplace_back(std::min(z0, z1), std::max(z0, z1));
        continue;
      }
      // A trimmed face can still cover complete rings away from the cuts.
      // Split at the axial limits of its edge curves and check the whole
      // resulting bands against the actual (possibly split) cylinder faces.
      same->trims.insert(same->trims.end(), {z0, z1});
      for (TopExp_Explorer edges(face, TopAbs_EDGE); edges.More(); edges.Next()) {
        BRepTools::UVBounds(face, TopoDS::Edge(edges.Current()), u0, u1, v0, v1);
        same->trims.insert(same->trims.end(), {to_z(v0), to_z(v1)});
      }
    }
    std::sort(cylinders.begin(), cylinders.end(), [nominal_radius](const Cylinder& a, const Cylinder& b) {
      const auto key = [nominal_radius](const Cylinder& c) {
        return std::tuple(std::abs(c.radius - nominal_radius), c.radius, c.origin.X(),
                          c.origin.Y(), c.axis.X(), c.axis.Y());
      };
      return key(a) < key(b);
    });
    rust::Vec<double> result;
    for (Cylinder& c : cylinders) {
      if (!c.trims.empty()) {
        TopoDS_Compound walls;
        BRep_Builder builder;
        builder.MakeCompound(walls);
        for (const TopoDS_Face& face : c.faces) {
          builder.Add(walls, face);
        }
        for (const auto& [lo, hi] : c.covered) {
          c.trims.insert(c.trims.end(), {lo, hi});
        }
        std::sort(c.trims.begin(), c.trims.end());
        c.trims.erase(std::unique(c.trims.begin(), c.trims.end()), c.trims.end());
        if (c.trims.size() > 256 || c.faces.size() > 256) {
          throw std::runtime_error("trimmed spring guide exceeds the measurement budget");
        }
        const gp_Cylinder copy(gp_Ax3(c.origin, c.axis), c.radius);
        for (std::size_t k = 1; k < c.trims.size(); ++k) {
          const double lo = c.trims[k - 1], hi = c.trims[k];
          if (hi - lo <= eps || std::any_of(c.covered.begin(), c.covered.end(),
                [lo, hi](const auto& span) { return lo >= span.first && hi <= span.second; })) {
            continue;
          }
          BRepBuilderAPI_MakeFace band(copy, 0.0, two_pi, lo / c.axis.Z(), hi / c.axis.Z());
          if (!band.IsDone()) {
            throw std::runtime_error("could not construct a spring guide measurement band");
          }
          const TopoDS_Shape overlap = bearing_common(band.Face(), walls);
          const double wanted = two_pi * c.radius * (hi - lo) / c.axis.Z();
          const Integral area = area_integral(overlap);
          if (!std::isfinite(area.value) || !std::isfinite(area.error) ||
              area.value > wanted + eps * std::max(1.0, wanted)) {
            throw std::runtime_error("ambiguous surface coverage on the spring guide");
          }
          if (area.value - area.error >= wanted - eps * std::max(1.0, wanted)) {
            c.covered.emplace_back(lo, hi);
          }
        }
      }
      std::sort(c.covered.begin(), c.covered.end());
      std::vector<std::pair<double, double>> merged;
      for (const auto& [lo, hi] : c.covered) {
        if (!merged.empty() && lo <= merged.back().second + eps) {
          merged.back().second = std::max(merged.back().second, hi);
        } else {
          merged.emplace_back(lo, hi);
        }
      }
      for (const auto& [lo, hi] : merged) {
        for (double value : {c.radius, c.origin.X(), c.origin.Y(), c.axis.X(), c.axis.Y(),
                             c.axis.Z(), lo, hi}) {
          result.push_back(value);
        }
      }
    }
    return result;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT spring guide: ") + e.GetMessageString());
  } catch (const std::exception&) {
    throw;  // already a clear std::runtime_error (e.g. a stale arena handle)
  } catch (...) {
    // Never let a foreign exception reach cxx (it would terminate; also on a batch worker).
    throw std::runtime_error("OCCT spring guide: unknown C++ exception");
  }
}

rust::Vec<double> OcctCtx::conical_spans(std::size_t member, double nominal_radius,
                                         bool bore) const {
  try {
    struct Span {
      double radius_lo, radius_hi, x, y, ax, ay, az, z_lo, z_hi;
    };
    constexpr double eps = 1e-7;
    const double two_pi = 2.0 * M_PI;
    const double cos_limit = std::cos(M_PI / 1800.0);
    std::vector<Span> spans;
    TopTools_IndexedMapOfShape faces;
    for (TopExp_Explorer solid(at(member), TopAbs_SOLID); solid.More(); solid.Next()) {
      TopExp::MapShapes(solid.Current(), TopAbs_FACE, faces);
    }
    if (faces.IsEmpty()) {
      throw std::runtime_error("spring guide needs a solid with oriented faces");
    }
    for (int i = 1; i <= faces.Extent(); ++i) {
      const TopoDS_Face face = TopoDS::Face(faces(i));
      const BRepAdaptor_Surface surface(face);
      if (surface.GetType() != GeomAbs_Cone) {
        continue;
      }
      const gp_Cone cone = surface.Cone();
      const bool inward = cone.Direct() == (face.Orientation() == TopAbs_REVERSED);
      if (inward != bore) {
        continue;
      }
      const gp_Dir dir = cone.Axis().Direction();
      if (std::abs(dir.Z()) < cos_limit) {
        continue;
      }
      const gp_Pnt base = cone.Location();
      const gp_Pnt origin = base.Translated(gp_Vec(dir) * (-base.Z() / dir.Z()));
      if (std::hypot(origin.X(), origin.Y()) > 0.025 + eps) {
        continue;
      }
      const gp_Dir axis = dir.Z() > 0.0 ? dir : dir.Reversed();
      double u0, u1, v0, v1;
      BRepTools::UVBounds(face, u0, u1, v0, v1);
      // A COMPLETE RING only: a trimmed taper (a flat, a key, a notch in it) is not
      // reported at all, so the caller measures nothing for it.
      if (std::abs(u1 - u0 - two_pi) > eps) {
        continue;
      }
      // Geom_ConicalSurface: P(u, v) = Loc + (R + v sin a) (cos u X + sin u Y) + v cos a Z,
      // so |dP/dv| = 1 (v is the slant length) and the frustum's lateral area between
      // v0 and v1 is pi (r0 + r1) |v1 - v0|.
      const double semi = cone.SemiAngle();
      const double r0 = cone.RefRadius() + v0 * std::sin(semi);
      const double r1 = cone.RefRadius() + v1 * std::sin(semi);
      const double z0 = base.Z() + v0 * std::cos(semi) * dir.Z();
      const double z1 = base.Z() + v1 * std::cos(semi) * dir.Z();
      if (!std::isfinite(r0) || !std::isfinite(r1) || !std::isfinite(z0) ||
          !std::isfinite(z1) || r0 < -eps || r1 < -eps || std::abs(z1 - z0) <= eps) {
        continue;
      }
      const double full_area = M_PI * (r0 + r1) * std::abs(v1 - v0);
      const Integral area = area_integral(face);
      if (!(full_area > 0.0) || !(std::abs(area.value - full_area) + area.error <=
                                  eps * std::max(1.0, full_area))) {
        continue;
      }
      const bool up = z0 <= z1;
      spans.push_back({up ? r0 : r1, up ? r1 : r0, origin.X(), origin.Y(), axis.X(),
                       axis.Y(), axis.Z(), std::min(z0, z1), std::max(z0, z1)});
    }
    std::sort(spans.begin(), spans.end(), [nominal_radius](const Span& a, const Span& b) {
      const auto key = [nominal_radius](const Span& s) {
        return std::tuple(std::abs(s.radius_lo - nominal_radius),
                          std::abs(s.radius_hi - nominal_radius), s.z_lo, s.z_hi, s.radius_lo,
                          s.radius_hi, s.x, s.y);
      };
      return key(a) < key(b);
    });
    rust::Vec<double> result;
    for (const Span& s : spans) {
      for (double value : {s.radius_lo, s.radius_hi, s.x, s.y, s.ax, s.ay, s.az, s.z_lo,
                           s.z_hi}) {
        result.push_back(value);
      }
    }
    return result;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT spring lead-in: ") + e.GetMessageString());
  } catch (const std::exception&) {
    throw;  // already a clear std::runtime_error (e.g. a stale arena handle)
  } catch (...) {
    // Never let a foreign exception reach cxx (it would terminate; also on a batch worker).
    throw std::runtime_error("OCCT spring lead-in: unknown C++ exception");
  }
}

// `common_volume` of two resolved shapes (its body; the caller translates the exceptions), and how far
// it may be off where no boolean could tell (`checked_common`).
// Every boolean here is NON-DESTRUCTIVE (its operands are never modified) and runs on one
// thread, so it only READS the operands' shared TShapes: several may run at once on
// shapes that share them (`pair_query`). `kept_a` / `kept_b`: the operand facts of the batch
// the measurement is part of (see `SolidFacts`), for an operand the batch's queries share —
// null for an operand that lives no longer than this call (placed for one query) and without
// a batch. The call keeps its OWN facts for such an operand and for the solids it makes itself
// (`PathSolid::made`: a mesh's, a union's): no other measurement meets those shapes again, so
// a batch's facts would gain nothing from them but keep them alive until the batch ends.
static Integral shared_volume_of(const TopoDS_Shape& sa, const TopoDS_Shape& sb,
                                 const SolidFacts* kept_a, const SolidFacts* kept_b) {
  std::unique_ptr<SolidFacts> own_facts;
  const SolidFacts* own = nullptr;
  const SolidFacts* facts_a = nullptr;
  const SolidFacts* facts_b = nullptr;
  if (!t_common_reference) {
    try {
      own_facts = std::make_unique<SolidFacts>();
    } catch (...) {
      // no room for the call's facts: the booleans on its own shapes check them themselves
    }
    own = own_facts.get();
    facts_a = kept_a != nullptr ? kept_a : own;
    facts_b = kept_b != nullptr ? kept_b : own;
  }
  // Two compounds (80 screws against a yoke): SOLID BY SOLID, each pair whose boxes
  // overlap — one boolean of the whole compounds intersects every face pair at once
  // and ran out of memory.
  std::vector<PathSolid> as = path_solids(sa);
  std::vector<PathSolid> bs = path_solids(sb);
  // A mesh (an imported STL: faces, no solid) is measured by the solid it bounds, never by
  // a boolean of its faces: their common is faces again, whose divergence integral is no
  // volume (and 0 for a body wholly inside the mesh).
  if (as.size() <= 1 && bs.size() <= 1 && !has_mesh(as) && !has_mesh(bs)) {
    return checked_common(sa, sb, nullptr, facts_a, facts_b);
  }
  std::vector<std::vector<std::size_t>> a_hits(bs.size()), b_hits(as.size());
  const Integral total = pairwise_common(as, bs, &a_hits, &b_hits, facts_a, facts_b, own);
  // The sum equals the compounds' common only when no two solids of one operand overlap
  // each other INSIDE the other operand (a `union` compound's members may overlap): such
  // an overlap would count once per pair — a containment check (`v - common`) could then
  // pass on lost material. Two solids can only overlap inside a solid of the other operand
  // both of them share volume with, so only those pairs are measured; every group that
  // does overlap is fused first (an n-ary General Fuse treats its operands' overlaps
  // exactly) and the pieces are summed again — now disjoint inside the other operand.
  std::vector<std::size_t> pa, pb;
  const bool grouped_a = group_overlaps(as, a_hits, pa, facts_a, own);
  const bool grouped_b = group_overlaps(bs, b_hits, pb, facts_b, own);
  if (!grouped_a && !grouped_b) {
    return total;
  }
  // A fused group's solids are the call's own new shapes (`made`: its own facts); the pieces
  // left as they are keep theirs.
  const std::vector<PathSolid> pieces_a = grouped_a ? fuse_groups(as, pa) : as;
  const std::vector<PathSolid> pieces_b = grouped_b ? fuse_groups(bs, pb) : bs;
  return pairwise_common(pieces_a, pieces_b, nullptr, nullptr, facts_a, facts_b, own);
}

// The value of `shared_volume_of`. One that is only known to lie between two others is an error that
// names them (`message_err` in lib.rs reads it), so that nobody takes it for a measurement.
static double common_volume_of(const TopoDS_Shape& sa, const TopoDS_Shape& sb,
                               const SolidFacts* kept_a, const SolidFacts* kept_b) {
  const Integral shared = shared_volume_of(sa, sb, kept_a, kept_b);
  if (shared.error > 0.0) {
    char buf[256];
    std::snprintf(buf, sizeof(buf),
                  "BETWEEN:%.17g:%.17g:common_volume: no boolean of the two is right; measured "
                  "without one, they share %.6g mm^3, give or take %.2g",
                  std::max(0.0, shared.value - shared.error), shared.value + shared.error,
                  shared.value, shared.error);
    throw std::runtime_error(buf);
  }
  return shared.value;
}

double OcctCtx::common_volume(std::size_t a, std::size_t b) const {
  try {
    return common_volume_of(at(a), at(b), nullptr, nullptr);
  } catch (...) {
    throw std::runtime_error(kernel_error("common_volume"));
  }
}

rust::Vec<double> OcctCtx::face_crossings(std::size_t a, std::size_t b) const {
  try {
    rust::Vec<double> out;
    for (const Crossing& c : Crosser().between(at(a), at(b), false).found) {
      for (const double x : {c.at.X(), c.at.Y(), c.at.Z()}) {
        out.push_back(x);
      }
    }
    return out;
  } catch (...) {
    throw std::runtime_error(kernel_error("face_crossings"));
  }
}

double OcctCtx::nearer_than(std::size_t a, std::size_t b, double gap) const {
  try {
    return Crosser().nearer(at(a), at(b), gap).value_or(-1.0);
  } catch (...) {
    throw std::runtime_error(kernel_error("nearer_than"));
  }
}

double OcctCtx::overlap(std::size_t a, std::size_t b, double& error) const {
  try {
    Skins skins;
    const Overlap shared(at(a), at(b), skins, LineSearch({at(a), at(b)}).facing());
    error = shared.told() ? shared.measured().error : HUGE_VAL;
    return shared.measured().value;
  } catch (...) {
    throw std::runtime_error(kernel_error("overlap"));
  }
}

// The stack of a batch worker thread: the work it takes over (booleans, `path_solids`'
// recursion, classifiers, distance extrema) ran on the 256 MiB `datum-compile` thread
// (COMPILE_STACK_BYTES of datum-cli) before, not on a default 8 MiB pthread stack.
static constexpr std::size_t WORKER_STACK_BYTES = std::size_t{256} << 20;

// `kernel_error(op)` into `out` from a batch worker's catch clause, never throwing (an
// exception escaping a worker thread ends the process): a message that cannot be built (out of
// memory) leaves `out` empty, and the batch reports `fallback_error(op)` for it instead.
static void kernel_error_into(const char* op, std::string& out) noexcept {
  try {
    out = kernel_error(op);
  } catch (...) {
    out.clear();
  }
}

// The message of a failure whose own message could not be built in its worker.
static std::string fallback_error(const char* op) {
  return std::string("OCCT ") + op + ": the kernel failed (its message could not be built)";
}

// Run `work(k)` for every `k` of `order`, in that order of start, on up to `threads` threads
// (this one among them, the others with a WORKER_STACK_BYTES stack): each `k` exactly once.
// `work` must not throw; one that does anyway ends only its own task (its result stays unset).
template <class F>
static void run_parallel(const std::vector<std::size_t>& order, std::size_t threads, F&& work) {
  std::atomic<std::size_t> next{0};
  auto loop = [&]() noexcept {
    for (;;) {
      const std::size_t slot = next.fetch_add(1);
      if (slot >= order.size()) {
        return;
      }
      try {
        work(order[slot]);
      } catch (...) {
        // Against the contract: the task's slot keeps its "not measured" defaults.
      }
    }
  };
  using Loop = decltype(loop);
  struct Start {
    static void* run(void* arg) {
      (*static_cast<Loop*>(arg))();
      return nullptr;
    }
  };
  const std::size_t n = std::min(threads, order.size());
  std::vector<pthread_t> pool;
  pthread_attr_t attr;
  if (n > 1 && pthread_attr_init(&attr) == 0) {
    // Without the big stack no helper starts: this thread (the compile thread) takes it all.
    if (pthread_attr_setstacksize(&attr, WORKER_STACK_BYTES) == 0) {
      try {
        pool.reserve(n - 1);
      } catch (...) {
        // no room to track helpers: none start
      }
      for (std::size_t t = 1; t < n && pool.size() < pool.capacity(); ++t) {
        pthread_t id;
        if (pthread_create(&id, &attr, &Start::run, &loop) != 0) {
          break;  // no more threads: the ones running (and this one) take the rest
        }
        pool.push_back(id);  // within the reserved capacity: no allocation
      }
    }
    pthread_attr_destroy(&attr);
  }
  loop();
  for (pthread_t id : pool) {
    pthread_join(id, nullptr);
  }
}

// The faces of shape `h` (0 for a stale handle), counted once per handle in `seen`: the
// cost estimate the batches start their dearest work by.
static std::size_t face_count(const OcctCtx& ctx, std::size_t h,
                              std::map<std::size_t, std::size_t>& seen) {
  auto it = seen.find(h);
  if (it != seen.end()) {
    return it->second;
  }
  std::size_t count = 0;
  try {
    for (TopExp_Explorer ex(ctx.at(h), TopAbs_FACE); ex.More(); ex.Next()) {
      ++count;
    }
  } catch (...) {
    count = 0;  // a stale handle: its work fails in its turn
  }
  seen.emplace(h, count);
  return count;
}

// The indices `0..n` ordered by `cost` (dearest first, then by index).
static std::vector<std::size_t> dearest_first(const std::vector<std::size_t>& cost) {
  std::vector<std::size_t> order(cost.size());
  for (std::size_t k = 0; k < order.size(); ++k) {
    order[k] = k;
  }
  std::sort(order.begin(), order.end(), [&](std::size_t x, std::size_t y) {
    return cost[x] != cost[y] ? cost[x] > cost[y] : x < y;
  });
  return order;
}

// `separation_exceeds` (when `apart_first[k]`) and then — unless that proved the pair apart —
// `common_volume` of every pair `(a[k], b[k])`, on up to `threads` threads. Each reads only
// its two shapes (the arena and the shapes are not touched: every boolean is
// non-destructive, every classifier private to its pair), and each operand's boundary index
// — a pure function of its shape — is built once and read by every pair over it
// (`SharedIndex`), so each pair's results and failure messages are exactly those of the two
// calls made one by one, whatever the threads. Per pair `codes` gets [apart: 0 not asked, 1
// no, 2 yes, 3 failed; common: 0 not measured, 1 measured, 3 failed; the volume] and `errors`
// [apart message, common message].
void OcctCtx::exact_pairs(rust::Slice<const std::size_t> a, rust::Slice<const std::size_t> b,
                          rust::Slice<const std::uint8_t> apart_first, double eps,
                          std::size_t threads, rust::Vec<double>& codes,
                          rust::Vec<rust::String>& errors) {
  const std::size_t n = a.size();
  if (b.size() != n || apart_first.size() != n) {
    throw std::runtime_error("exact_pairs: the pair lists differ in length");
  }
  struct Measured {
    int apart = 0;
    int common = 0;
    double volume = 0.0;
    std::string apart_error, common_error;
  };
  std::vector<Measured> out(n);
  // The dearest pairs first (most faces), so a big boolean does not start last.
  std::map<std::size_t, std::size_t> faces;
  std::vector<std::size_t> cost(n);
  for (std::size_t k = 0; k < n; ++k) {
    cost[k] = face_count(*this, a[k], faces) + face_count(*this, b[k], faces);
  }
  // Each operand's boundary index, built once for every pair over it (`SharedIndex`). The
  // map is complete before the workers start: they only look slots up.
  std::map<std::size_t, SharedIndex> indexes;
  for (std::size_t k = 0; k < n; ++k) {
    if (apart_first[k] != 0) {
      ++indexes[a[k]].uses;
      ++indexes[b[k]].uses;
    }
  }
  // Several pairs at once keep the cores busy: each measures its distances on its own thread.
  const bool alone = std::min(threads, n) <= 1;
  // The batch's operand facts (`SolidFacts`): nothing writes to its shapes while it runs, so a
  // part in several pairs has its solids checked and measured once (none: each pair its own).
  std::unique_ptr<SolidFacts> facts;
  try {
    facts = std::make_unique<SolidFacts>();
  } catch (...) {
    facts.reset();
  }
  run_parallel(dearest_first(cost), threads, [&](std::size_t k) {
    const KernelParallel parallel(alone);
    Measured& m = out[k];
    if (apart_first[k] != 0) {
      try {
        m.apart = separation_exceeds_shared(at(a[k]), indexes.at(a[k]), at(b[k]),
                                            indexes.at(b[k]), eps)
                      ? 2
                      : 1;
      } catch (...) {
        m.apart = 3;
        kernel_error_into("separation", m.apart_error);
      }
      // Both slots exist (made above for every pair that asks for its separation).
      release_index(indexes.find(a[k])->second);
      release_index(indexes.find(b[k])->second);
    }
    if (m.apart != 2) {
      try {
        m.volume = common_volume_of(at(a[k]), at(b[k]), facts.get(), facts.get());
        m.common = 1;
      } catch (...) {
        m.common = 3;
        kernel_error_into("common_volume", m.common_error);
      }
    }
  });
  for (const Measured& m : out) {
    codes.push_back(static_cast<double>(m.apart));
    codes.push_back(static_cast<double>(m.common));
    codes.push_back(m.volume);
    errors.push_back(rust::String::lossy(m.apart == 3 && m.apart_error.empty()
                                             ? fallback_error("separation")
                                             : m.apart_error));
    errors.push_back(rust::String::lossy(m.common == 3 && m.common_error.empty()
                                             ? fallback_error("common_volume")
                                             : m.common_error));
  }
}

// Set `error` to a failure's message as cxx reports a thrown exception: `message` behind
// `OCCT <what>: ` (or bare when `what` is null), read up to its first NUL and converted
// lossily. NEVER throws — `pair_query` returns no `Result`, so an exception escaping it
// would abort the process: when building the text itself fails (out of memory), a fixed
// text stands in (the serial method would report that failure as an error too).
static void pair_error(rust::String& error, const char* what, const char* message) noexcept {
  try {
    if (what == nullptr) {
      error = rust::String::lossy(message);
    } else {
      error = rust::String::lossy(
          std::runtime_error(std::string("OCCT ") + what + ": " + message).what());
    }
  } catch (...) {
    try {
      error = rust::String("OCCT pair_query: the failure could not be reported");
    } catch (...) {
      // Nothing left to report with: `error` keeps what it held (empty for a new answer).
    }
  }
}

// Run one step of a `pair_query` (`f` returns its value) and report a failure EXACTLY as
// the method named by `what` reports it through cxx: a kernel failure as
// `OCCT <what>: <message>`, a `std::exception` (a stale handle, a refused argument) with its
// own message, anything else as `OCCT <what>: unknown C++ exception` (`pair_error`).
// Whether it succeeded; never throws.
template <typename F>
static bool pair_step(const char* what, F&& f, double& value, rust::String& error) noexcept {
  try {
    value = f();
    return true;
  } catch (const Standard_Failure& e) {
    pair_error(error, what, e.GetMessageString());
  } catch (const std::exception& e) {
    pair_error(error, nullptr, e.what());
  } catch (...) {
    pair_error(error, what, "unknown C++ exception");
  }
  return false;
}

PairAnswerRaw OcctCtx::pair_query(std::size_t a, std::size_t b,
                                  rust::Slice<const double> place, std::uint8_t measure,
                                  double apart_above, bool inner_parallel,
                                  const SolidFacts& facts) const {
  const KernelParallel parallel(inner_parallel);
  PairAnswerRaw out;
  out.first_ok = false;
  out.first = 0.0;
  out.then_state = 0;
  out.then = 0.0;
  if (place.size() != 16 || measure > 3) {
    pair_error(out.first_error, nullptr, "pair_query: a malformed query");
    return out;
  }
  // The placed operands first, `a` then `b` — as the serial calls `locate` them before the
  // measurement — each moved exactly as `locate` moves it (a location on the shared shape).
  const std::size_t handles[2] = {a, b};
  TopoDS_Shape moved[2];
  for (int k = 0; k < 2; ++k) {
    const double* p = place.data() + 8 * k;
    if (p[0] == 0.0) {
      continue;
    }
    double unused = 0.0;
    const bool placed = pair_step(
        "locate",
        [&]() {
          const gp_Trsf m = locate_trsf(p[1], p[2], p[3], p[4], p[5], p[6], p[7]);
          moved[k] = locate_moved(at(handles[k]), m);
          return 0.0;
        },
        unused, out.first_error);
    if (!placed) {
      return out;
    }
  }
  // An unplaced operand is resolved inside the measurement, as the method resolves it.
  auto operand = [&](int k) -> const TopoDS_Shape& {
    return place[8 * k] != 0.0 ? moved[k] : at(handles[k]);
  };
  // The batch's facts hold the operands its queries share; a placed one is this query's own
  // (a new location every time: no other query meets it), so its facts end with the call.
  auto kept = [&](int k) -> const SolidFacts* { return place[8 * k] != 0.0 ? nullptr : &facts; };
  switch (measure) {
    case 0:
      out.first_ok = pair_step(
          "distance",
          [&]() {
            const TopoDS_Shape& sa = operand(0);
            const TopoDS_Shape& sb = operand(1);
            return distance_of(sa, sb);
          },
          out.first, out.first_error);
      break;
    case 2:
      out.first_ok = pair_step(
          "common_volume",
          [&]() {
            const TopoDS_Shape& sa = operand(0);
            const TopoDS_Shape& sb = operand(1);
            return common_volume_of(sa, sb, kept(0), kept(1));
          },
          out.first, out.first_error);
      break;
    default:
      out.first_ok = pair_step(
          "separation", [&]() { return separation_of(operand(0), operand(1)); }, out.first,
          out.first_error);
      break;
  }
  if (measure == 3 && !(out.first_ok && std::isfinite(out.first) && out.first > apart_above)) {
    const bool ok = pair_step(
        "common_volume",
        [&]() {
          const TopoDS_Shape& sa = operand(0);
          const TopoDS_Shape& sb = operand(1);
          return common_volume_of(sa, sb, kept(0), kept(1));
        },
        out.then, out.then_error);
    out.then_state = ok ? 1 : 2;
  }
  return out;
}

void OcctCtx::freeze_operands(rust::Slice<const std::size_t> handles) {
  for (const std::size_t h : handles) {
    try {
      const TopoDS_Shape& s = at(h);
      if (!s.IsNull()) {
        s.TShape()->Free(Standard_False);
      }
    } catch (...) {
      // A stale or out-of-range handle: nothing to freeze (its query reports it).
    }
  }
}

// The direct children of compound `h` in order (a union read back from the geometry cache
// hands its members out this way); an error for a shape that is not a compound.
rust::Vec<std::size_t> OcctCtx::compound_children(std::size_t h) {
  try {
    const TopoDS_Shape& s = at(h);
    if (s.IsNull() || s.ShapeType() != TopAbs_COMPOUND) {
      throw std::runtime_error("compound_children: not a compound");
    }
    std::vector<TopoDS_Shape> children;
    for (TopoDS_Iterator it(s); it.More(); it.Next()) {
      children.push_back(it.Value());
    }
    rust::Vec<std::size_t> out;
    for (const TopoDS_Shape& c : children) {
      out.push_back(push(c, FaceHist::piece(h)));
    }
    return out;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT compound_children: ") + e.GetMessageString());
  } catch (const std::exception&) {
    throw;
  } catch (...) {
    throw std::runtime_error("OCCT compound_children: unknown C++ exception");
  }
}

// Whether two pieces, one of them without a solid, are apart (as `provably_apart`): a mesh with a
// cavity makes no solid that a boolean can take, but its surface tells where its material is.
static bool faces_apart(const TopoDS_Shape& a, const TopoDS_Shape& b, Skins& skins) {
  return boundaries_apart(a, b, 1.0e-6) && Overlap(a, b, skins).can_be(0.0);
}

// What two pieces without a curved face share, one of them a mesh, measured on their faces alone: where
// no solid can be made of one, or where the kernel would take long (`FLAT_BOOLEAN_WORK`: minutes and
// many GB for two round meshes that touch). It is as good as a boolean there (`Skins::flat`). 0 where
// they only touch. Nothing where the kernel is to say it.
static std::optional<double> flat_common(const PathSolid& a, const PathSolid& b, Skins& skins,
                                         gp_Pnt& centre, CommonAt& at) {
  const auto body = [](const PathSolid& p) { return p.solid.IsNull() ? p.faces : p.solid; };
  if (!(a.mesh || b.mesh) || !skins.flat(body(a)) || !skins.flat(body(b)) ||
      (!a.solid.IsNull() && !b.solid.IsNull() &&
       boolean_work(a.solid, b.solid, FLAT_BOOLEAN_WORK) < FLAT_BOOLEAN_WORK)) {
    return std::nullopt;
  }
  const Overlap seen(body(a), body(b), skins);
  if (!seen.told()) {
    if (std::isfinite(seen.measured().error)) {
      return std::nullopt;  // (the faces are known no closer than the kernel's answer)
    }
    require_solid(a, "volume");
    require_solid(b, "volume");
    throw std::runtime_error("volume: a mesh has too many long triangles to measure what it shares");
  }
  if (seen.can_be(0.0)) {
    return 0.0;
  }
  const double volume = seen.measured().value;
  at.error = seen.measured().error;
  at.thin = volume <= 0.5 * seen.surface() * BOOLEAN_SIDE_TOL;
  at.box = where_both(a.box, b.box);
  if (const auto box = shared_box(body(a), body(b), skins)) {
    for (int k = 0; k < 3; ++k) {
      at.box[k] = std::max(at.box[k], (*box)[k]);
      at.box[k + 3] = std::min(at.box[k + 3], (*box)[k + 3]);
    }
  }
  centre = gp_Pnt(seen.centre());
  return volume;
}

// Every pair of the pieces `ss` (by compound path) that share volume, over the pairs whose boxes
// overlap, each common verified like `common_volume`; one that is at most 1e-6 mm³ for certain (a
// touching contact) is none.
// Flat: per pair [volume, how far it may be off, centre x, y, z, its box (`CommonAt::box`),
// the volumes of the two, |path a|, path a…, |path b|, path b…]. A pair that cannot be measured is an
// error, or with `unknown` one that may share anything from nothing to all of the smaller one:
// `unknown` receives for each pair why, or an empty text; and then a common that is only a sliver may
// be none, and the least one counts.
static rust::Vec<double> sharing_pairs(const std::vector<PathSolid>& ss, const char* what,
                                       Skins* skins, rust::Vec<rust::String>* unknown) {
  std::vector<std::shared_ptr<BoundaryIndex>> index(ss.size());
  // The call's operand facts (`SolidFacts`): a solid in several pairs is checked once.
  std::unique_ptr<SolidFacts> facts;
  if (!t_common_reference) {
    try {
      facts = std::make_unique<SolidFacts>();
    } catch (...) {
      facts.reset();
    }
  }
  const auto volume = [&](const PathSolid& p) {
    return std::fabs(p.solid.IsNull() ? signed_volume(p.faces)
                                      : operand_mass(facts.get(), p.solid));
  };
  rust::Vec<double> out;
  for (std::size_t i = 0; i < ss.size(); ++i) {
    for (std::size_t j = i + 1; j < ss.size(); ++j) {
      // One path: two closed surfaces of ONE mesh member — one body, not a pair.
      if (ss[i].box.IsOut(ss[j].box) || ss[i].path == ss[j].path) {
        continue;
      }
      double v = 0.0;
      gp_Pnt centre;
      CommonAt at;
      std::string why;
      try {
        const std::optional<double> flat =
            skins != nullptr ? flat_common(ss[i], ss[j], *skins, centre, at) : std::nullopt;
        if (!flat && (ss[i].solid.IsNull() || ss[j].solid.IsNull())) {
          if (skins != nullptr &&
              faces_apart(ss[i].solid.IsNull() ? ss[i].faces : ss[i].solid,
                          ss[j].solid.IsNull() ? ss[j].faces : ss[j].solid, *skins)) {
            continue;
          }
          require_solid(ss[i], what);
          require_solid(ss[j], what);
        }
        v = flat ? *flat
                 : solid_common(ss[i].solid, index[i], facts.get(), ss[j].solid, index[j],
                                facts.get(), skins, centre, at);
        if (!(v + at.error > (unknown != nullptr ? 0.0 : 1e-6))) {
          continue;
        }
        if (unknown != nullptr && at.thin) {
          at.error = v;
        }
      } catch (...) {
        if (unknown == nullptr) {
          throw;
        }
        why = kernel_error(what);
        v = at.error = 0.5 * std::min(volume(ss[i]), volume(ss[j]));
        centre = gp_Pnt();  // (nowhere: how much is not known either)
      }
      if (unknown != nullptr) {
        unknown->push_back(rust::String::lossy(why));
      }
      for (const double x : {v, at.error, centre.X(), centre.Y(), centre.Z()}) {
        out.push_back(x);
      }
      for (const double x : at.box) {
        out.push_back(x);
      }
      for (const PathSolid* p : {&ss[i], &ss[j]}) {
        out.push_back(unknown != nullptr ? volume(*p) : 0.0);  // (dear, and only a volume asks)
      }
      for (const PathSolid* p : {&ss[i], &ss[j]}) {
        out.push_back(static_cast<double>(p->path.size()));
        for (std::uint32_t k : p->path) {
          out.push_back(static_cast<double>(k));
        }
      }
    }
  }
  return out;
}

// `interference(x)`: every pair of distinct solids of `h` that share volume, solid by solid
// (`sharing_pairs`). A mesh member counts by the solids it bounds (`path_solids`).
rust::Vec<double> OcctCtx::interference_within(std::size_t h) {
  try {
    return sharing_pairs(path_solids(at(h)), "interference", nullptr, nullptr);
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT interference: ") + e.GetMessageString());
  } catch (const std::exception&) {
    throw;
  } catch (...) {
    throw std::runtime_error("OCCT interference: unknown C++ exception");
  }
}

// What `volume` of `h` counts more than once: every pair of its closed bodies that share volume,
// however little, the bodies of one mesh among them (`sharing_pairs`, with `unknown`). An error
// where that volume is no sum over bodies (`add_mesh_pieces`). One solid shares nothing and costs
// nothing.
rust::Vec<double> OcctCtx::volume_overlaps(std::size_t h,
                                           rust::Vec<rust::String>& unknown) const {
  try {
    const TopoDS_Shape& s = at(h);
    TopExp_Explorer solids(s, TopAbs_SOLID);
    if (solids.More()) {
      solids.Next();
      if (!solids.More() && !TopExp_Explorer(s, TopAbs_FACE, TopAbs_SOLID).More()) {
        return {};
      }
    }
    Skins skins;
    return sharing_pairs(path_solids(s, &skins), "volume", &skins, &unknown);
  } catch (...) {
    throw std::runtime_error(kernel_error("volume_overlaps"));
  }
}

// `volume`'s measure of `shape` (its body): reads only the shape. Throws on a failure.
static Integral volume_of(const TopoDS_Shape& shape) {
  Integral v = volume_integral(shape);
  // Orientation/degeneracy can make the measure come back marginally negative;
  // clamp to a clean non-negative measure (callers expect >= 0). Guard NaN/Inf
  // BEFORE it crosses the FFI as a "successful" non-finite number: a non-finite
  // volume would corrupt the optimizer's mass objective. A non-finite measure is
  // a measurement failure, surfaced as a Rust Err.
  if (!std::isfinite(v.value)) {
    throw std::runtime_error("volume: measured a non-finite value");
  }
  v.value = v.value > 0.0 ? v.value : 0.0;
  return v;
}

double OcctCtx::volume(std::size_t h) const { return measured_volume(h).value; }

double OcctCtx::volume_error(std::size_t h) const { return measured_volume(h).error; }

void OcctCtx::volume_adds_up(std::size_t h) const {
  try {
    if (TopExp_Explorer(at(h), TopAbs_FACE, TopAbs_SOLID).More()) {
      Skins skins;
      path_solids(at(h), &skins);  // (`add_mesh_pieces` throws)
    }
  } catch (...) {
    throw std::runtime_error(kernel_error("volume"));
  }
}

bool OcctCtx::open_surface(std::size_t h) const {
  try {
    return has_open_surface(at(h));
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT open_surface: ") + e.GetMessageString());
  }
}

Integral OcctCtx::measured_volume(std::size_t h) const {
  try {
    const TopoDS_Shape& shape = at(h);
    const std::size_t slot = h & HANDLE_SLOT_MASK;
    {
      std::lock_guard<std::mutex> g(volumes_lock);
      if (!std::isnan(volumes[slot].value)) {
        return volumes[slot];
      }
    }
    const Integral v = volume_of(shape);
    std::lock_guard<std::mutex> g(volumes_lock);
    volumes[slot] = v;
    return v;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT volume: ") + e.GetMessageString());
  } catch (const std::exception&) {
    throw;  // already a clear std::runtime_error (e.g. a stale arena handle)
  } catch (...) {
    throw std::runtime_error("OCCT volume: unknown C++ exception");
  }
}

bool OcctCtx::origin_lives(std::size_t slot) const {
  const std::size_t from = moved_from[slot].shape;
  const std::size_t origin = from & HANDLE_SLOT_MASK;
  return from != NOT_MOVED && origin < shapes.size() && gens[origin] == from >> HANDLE_SLOT_BITS;
}

Integral OcctCtx::bound_volume(std::size_t h) const {
  // The shape it was moved from, as long as that is still there.
  while (true) {
    at(h);
    const std::size_t slot = h & HANDLE_SLOT_MASK;
    {
      std::lock_guard<std::mutex> g(volumes_lock);
      if (!std::isnan(volumes[slot].value)) {
        return volumes[slot];
      }
    }
    if (!origin_lives(slot)) {
      return measured_volume(h);
    }
    h = moved_from[slot].shape;
  }
}

std::shared_ptr<const ShapeShares> OcctCtx::known_shares(std::size_t h) const {
  at(h);
  std::lock_guard<std::mutex> g(volumes_lock);
  return shares[h & HANDLE_SLOT_MASK];
}

std::shared_ptr<const ShapeShares> OcctCtx::shares_of(std::size_t h) const {
  const TopoDS_Shape& shape = at(h);
  const auto known = [&](std::size_t slot) {
    std::lock_guard<std::mutex> g(volumes_lock);
    return shares[slot];
  };
  const std::size_t slot = h & HANDLE_SLOT_MASK;
  std::shared_ptr<const ShapeShares> out = known(slot);
  if (out) {
    return out;
  }
  // Moved here from a shape that has them, or can have them for all its copies: the faces of a
  // rigid copy are in the order of the original's.
  std::size_t at_slot = slot;
  gp_Trsf by;
  std::shared_ptr<const ShapeShares> from;
  while (!from && origin_lives(at_slot)) {
    by = by * moved_from[at_slot].by;
    at_slot = moved_from[at_slot].shape & HANDLE_SLOT_MASK;
    from = known(at_slot);
  }
  const bool rigid = by.ScaleFactor() == 1.0;  // (-1: a mirror image)
  if (rigid && !from && at_slot != slot) {
    from = shares_with(shapes[at_slot], face_share);
    std::lock_guard<std::mutex> g(volumes_lock);
    shares[at_slot] = from;
  }
  const FaceIndex index(shape);
  if (rigid && from && from->faces.size() == static_cast<std::size_t>(index.faces.Extent())) {
    std::size_t next = 0;
    out = shares_with(shape,
                      [&](const TopoDS_Face&) { return moved_share(from->faces[next++], by); });
  } else {
    out = shares_with(shape, face_share);
  }
  std::lock_guard<std::mutex> g(volumes_lock);
  shares[slot] = out;
  return out;
}

rust::Vec<double> OcctCtx::volume_bounds(std::size_t h) const {
  at(h);
  const std::size_t slot = h & HANDLE_SLOT_MASK;
  rust::Vec<double> out;
  std::lock_guard<std::mutex> g(volumes_lock);
  if (!std::isnan(volumes[slot].value)) {
    out.push_back(volumes[slot].value);
    out.push_back(volumes[slot].value);
  } else if (shares[slot] && std::isfinite(shares[slot]->volume.error)) {
    const Integral& v = shares[slot]->volume;
    out.push_back(v.value - 2.0 * v.error);
    out.push_back(v.value + 2.0 * v.error);
  }
  return out;
}

// `surface_area`'s measure of `shape` (its body): reads only the shape. Throws on a failure.
static Integral surface_area_of(const TopoDS_Shape& shape) {
  // The exact face area. It never meshes the shape, so it leaves no triangulation behind
  // (a later STEP export of the same shape is unaffected).
  Integral area = area_integral(shape);
  if (!std::isfinite(area.value)) {
    throw std::runtime_error("surface_area: measured a non-finite value");
  }
  area.value = area.value > 0.0 ? area.value : 0.0;
  return area;
}

double OcctCtx::surface_area(std::size_t h) {
  try {
    return surface_area_of(at(h)).value;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT surface_area: ") + e.GetMessageString());
  } catch (const std::exception&) {
    throw;  // already a clear std::runtime_error (e.g. a stale arena handle)
  } catch (...) {
    throw std::runtime_error("OCCT surface_area: unknown C++ exception");
  }
}

// `volume` and `surface_area` of one shape, measured in a batch worker: each 0 not measured,
// 1 measured, 3 failed (with the message the serial method reports).
struct VolumeArea {
  int volume = 0, area = 0;
  double v = 0.0, s = 0.0;
  std::string volume_error, area_error;
};

// `volume` and then `surface_area` of `shape` into `m`, as the serial methods measure it
// (`known`: the volume, when it has been measured already). NEVER throws (it runs in a batch
// worker).
static void measure_volume_area(
    const TopoDS_Shape& shape, VolumeArea& m,
    double known = std::numeric_limits<double>::quiet_NaN()) noexcept {
  try {
    m.v = std::isfinite(known) ? known : volume_of(shape).value;
    m.volume = 1;
  } catch (...) {
    m.volume = 3;
    kernel_error_into("volume", m.volume_error);
  }
  try {
    m.s = surface_area_of(shape).value;
    m.area = 1;
  } catch (...) {
    m.area = 3;
    kernel_error_into("surface_area", m.area_error);
  }
}

// `m` onto a batch's results: codes [volume code, the volume, area code, the area], errors
// [volume message, area message].
static void push_volume_area(const VolumeArea& m, rust::Vec<double>& codes,
                             rust::Vec<rust::String>& errors) {
  codes.push_back(static_cast<double>(m.volume));
  codes.push_back(m.v);
  codes.push_back(static_cast<double>(m.area));
  codes.push_back(m.s);
  errors.push_back(rust::String::lossy(m.volume == 3 && m.volume_error.empty()
                                           ? fallback_error("volume")
                                           : m.volume_error));
  errors.push_back(rust::String::lossy(m.area == 3 && m.area_error.empty()
                                           ? fallback_error("surface_area")
                                           : m.area_error));
}

// The volumes of the operands `hs` of a batch, measured once each: its jobs share operands, and
// would all measure the same one at the same time. Whatever fails here fails again in its job.
static void measure_operands(const OcctCtx& ctx, std::vector<std::size_t> hs,
                             std::size_t threads) {
  std::sort(hs.begin(), hs.end());
  hs.erase(std::unique(hs.begin(), hs.end()), hs.end());
  std::map<std::size_t, std::size_t> faces;
  std::vector<std::size_t> cost;
  for (const std::size_t h : hs) {
    cost.push_back(face_count(ctx, h, faces));
  }
  run_parallel(dearest_first(cost), threads, [&](std::size_t k) {
    try {
      ctx.bound_volume(hs[k]);
    } catch (...) {
    }
  });
}

// `cut(a[k], b[k])` and then, when it succeeded, `volume` and `surface_area` of that
// difference, for every pair on up to `threads` threads. The differences are never kept
// (the arena is not touched) and each pair reads only its two shapes (the boolean is
// non-destructive, the measures read-only), so each result and failure message is exactly
// that of the three calls made one by one, whatever the threads. Per pair `codes` gets
// [cut: 1 done, 3 failed; then the difference's `push_volume_area` codes] and `errors`
// [cut message, then its `push_volume_area` messages].
void OcctCtx::cut_measures(rust::Slice<const std::size_t> a, rust::Slice<const std::size_t> b,
                           std::size_t threads, rust::Vec<double>& codes,
                           rust::Vec<rust::String>& errors) {
  const std::size_t n = a.size();
  if (b.size() != n) {
    throw std::runtime_error("cut_measures: the pair lists differ in length");
  }
  struct Measured {
    int cut = 0;
    std::string cut_error;
    VolumeArea rest;
  };
  std::vector<Measured> out(n);
  // The dearest pairs first (most faces), so a big boolean does not start last.
  std::map<std::size_t, std::size_t> faces;
  std::vector<std::size_t> cost(n);
  for (std::size_t k = 0; k < n; ++k) {
    cost[k] = face_count(*this, a[k], faces) + face_count(*this, b[k], faces);
  }
  std::vector<std::size_t> operands(a.begin(), a.end());
  operands.insert(operands.end(), b.begin(), b.end());
  measure_operands(*this, std::move(operands), threads);
  run_parallel(dearest_first(cost), threads, [&](std::size_t k) {
    Measured& m = out[k];
    CheckedBoolean rest;
    try {
      rest = checked_boolean(*this, BooleanKind::Cut, "cut", {a[k], b[k]});
      m.cut = 1;
    } catch (...) {
      m.cut = 3;
      try {
        m.cut_error = boolean_error(BooleanKind::Cut);
      } catch (...) {
        m.cut_error.clear();  // no room for the message: the batch reports a fixed one
      }
      return;
    }
    measure_volume_area(rest.shape, m.rest, rest.volume.value);
  });
  for (const Measured& m : out) {
    codes.push_back(static_cast<double>(m.cut));
    errors.push_back(rust::String::lossy(m.cut == 3 && m.cut_error.empty() ? fallback_error("cut")
                                                                            : m.cut_error));
    push_volume_area(m.rest, codes, errors);
  }
}

// The boolean `ops[k]` (`boolean_kind`) of `a[k]` and `b[k]` for every pair on up to
// `threads` threads, then each result PUSHED into the arena in pair order — exactly the
// shapes and messages of the calls made one by one, which push their results in that order.
// Each pair reads only its two shapes: the booleans are non-destructive and single-threaded
// (they copy what they would modify, as `cut_measures`' do), and no result is pushed before
// every worker is done, so no worker sees another's result. The one write a boolean makes to
// a shared operand — `TopoDS_Builder::Add` clearing its TShape's `Free` flag — is made
// before the workers start (`freeze_operands`), so their writes store back the value already
// there, and the operands end in the state the serial calls leave them in. Per pair `ok`
// gets 1 (its handle next in `handles`, its `errors` entry empty) or 0 (its message).
void OcctCtx::booleans(rust::Slice<const std::uint8_t> ops, rust::Slice<const std::size_t> a,
                       rust::Slice<const std::size_t> b, std::size_t threads,
                       rust::Vec<std::uint8_t>& ok, rust::Vec<std::size_t>& handles,
                       rust::Vec<rust::String>& errors) {
  const std::size_t n = a.size();
  if (b.size() != n || ops.size() != n) {
    throw std::runtime_error("booleans: the pair lists differ in length");
  }
  std::vector<BooleanKind> kinds;
  for (const std::uint8_t op : ops) {
    kinds.push_back(boolean_kind(op));
  }
  struct Built {
    bool done = false;
    CheckedBoolean result;
    std::string error;
  };
  std::vector<Built> out(n);
  std::vector<std::size_t> operands;
  operands.reserve(2 * n);
  for (std::size_t k = 0; k < n; ++k) {
    operands.push_back(a[k]);
    operands.push_back(b[k]);
  }
  freeze_operands(rust::Slice<const std::size_t>(operands.data(), operands.size()));
  measure_operands(*this, operands, threads);
  // The dearest pairs first (most faces), so a big boolean does not start last.
  std::map<std::size_t, std::size_t> faces;
  std::vector<std::size_t> cost(n);
  for (std::size_t k = 0; k < n; ++k) {
    cost[k] = face_count(*this, a[k], faces) + face_count(*this, b[k], faces);
  }
  const OcctCtx& self = *this;
  run_parallel(dearest_first(cost), threads, [&](std::size_t k) {
    Built& m = out[k];
    try {
      m.result = checked_boolean(self, kinds[k], name_of(kinds[k]), {a[k], b[k]});
      m.done = true;
    } catch (...) {
      try {
        m.error = boolean_error(kinds[k]);
      } catch (...) {
        m.error.clear();  // no room for the message: the batch reports a fixed one
      }
    }
  });
  for (std::size_t k = 0; k < n; ++k) {
    Built& m = out[k];
    if (m.done) {
      try {
        handles.push_back(push(std::move(m.result)));
        ok.push_back(1);
        errors.push_back(rust::String());
        continue;
      } catch (...) {
        // The arena refused it: the method reports that failure as its own.
        try {
          m.error = boolean_error(kinds[k]);
        } catch (...) {
          m.error.clear();
        }
      }
    }
    ok.push_back(0);
    errors.push_back(rust::String::lossy(m.error.empty() ? fallback_error(name_of(kinds[k])) : m.error));
  }
}

// `volume` and `surface_area` of every shape `h[k]` on up to `threads` threads: each reads
// only its shape, so each result and failure message is exactly that of the two calls made
// one by one. Per shape `push_volume_area`'s codes and messages.
void OcctCtx::shape_measures(rust::Slice<const std::size_t> h, std::size_t threads,
                             rust::Vec<double>& codes, rust::Vec<rust::String>& errors) {
  const std::size_t n = h.size();
  std::vector<VolumeArea> out(n);
  std::map<std::size_t, std::size_t> faces;
  std::vector<std::size_t> cost(n);
  for (std::size_t k = 0; k < n; ++k) {
    cost[k] = face_count(*this, h[k], faces);
  }
  run_parallel(dearest_first(cost), threads, [&](std::size_t k) {
    VolumeArea& m = out[k];
    const TopoDS_Shape* shape = nullptr;
    try {
      shape = &at(h[k]);
    } catch (...) {
      // A stale handle: both serial methods report the arena's message.
      m.volume = 3;
      kernel_error_into("volume", m.volume_error);
      m.area = 3;
      kernel_error_into("surface_area", m.area_error);
      return;
    }
    measure_volume_area(*shape, m);
  });
  for (const VolumeArea& m : out) {
    push_volume_area(m, codes, errors);
  }
}

std::size_t OcctCtx::connected_pieces(std::size_t h) {
  try {
    const TopoDS_Shape& shape = at(h);
    if (shape.IsNull()) {
      throw std::runtime_error("connected_pieces: a null shape");
    }
    // Shells / faces outside any solid are pieces of their own (an open sheet).
    std::size_t pieces = 0;
    for (TopExp_Explorer ex(shape, TopAbs_SHELL, TopAbs_SOLID); ex.More(); ex.Next()) {
      ++pieces;
    }
    for (TopExp_Explorer ex(shape, TopAbs_FACE, TopAbs_SHELL); ex.More(); ex.Next()) {
      ++pieces;
    }
    TopTools_ListOfShape solids;
    for (TopExp_Explorer ex(shape, TopAbs_SOLID); ex.More(); ex.Next()) {
      solids.Append(ex.Current());
    }
    if (solids.IsEmpty()) {
      return pieces;
    }
    // Merge solids that overlap or share a face (a `union` compound of overlapping
    // members is ONE printed piece): one multi-argument fuse.
    TopoDS_Shape merged = solids.First();
    if (solids.Extent() > 1) {
      std::vector<TopoDS_Shape> operands(solids.begin(), solids.end());
      merged = boolean_of(BooleanKind::Fuse, "connected_pieces", operands);
    }
    for (TopExp_Explorer ex(merged, TopAbs_SOLID); ex.More(); ex.Next()) {
      const TopoDS_Solid solid = TopoDS::Solid(ex.Current());
      std::vector<TopoDS_Shell> shells;
      for (TopoDS_Iterator it(solid); it.More(); it.Next()) {
        if (it.Value().ShapeType() == TopAbs_SHELL) {
          shells.push_back(TopoDS::Shell(it.Value()));
        }
      }
      ++pieces;  // the outer shell
      if (shells.size() <= 1) {
        continue;
      }
      // Further shells: a VOID lies inside the outer shell; a separate lump does not.
      const TopoDS_Shell outer = BRepClass3d::OuterShell(solid);
      if (outer.IsNull()) {
        throw std::runtime_error("connected_pieces: a solid without an outer shell");
      }
      BRepBuilderAPI_MakeSolid mk(outer);
      if (!mk.IsDone()) {
        throw std::runtime_error("connected_pieces: the outer shell does not close a solid");
      }
      TopoDS_Solid hull = mk.Solid();
      BRepLib::OrientClosedSolid(hull);
      BRepClass3d_SolidClassifier cls(hull);
      for (const TopoDS_Shell& s : shells) {
        if (s.IsSame(outer)) {
          continue;
        }
        TopExp_Explorer ve(s, TopAbs_VERTEX);
        if (!ve.More()) {
          continue;
        }
        cls.Perform(BRep_Tool::Pnt(TopoDS::Vertex(ve.Current())), 1e-6);
        if (cls.State() == TopAbs_OUT) {
          ++pieces;
        }
      }
    }
    return pieces;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT connected_pieces: ") + e.GetMessageString());
  } catch (const std::exception&) {
    throw;
  } catch (...) {
    throw std::runtime_error("OCCT connected_pieces: unknown C++ exception");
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
    // Use the EXACT geometry (useTriangulation = false), NOT any cached triangulation:
    // `render_shaded` (and any other display/mesh) stores a deflection-based triangulation
    // on the shared B-rep, and `BRepBndLib::Add(shape, box)` (default true) would then box
    // the coarse mesh and inflate the result (e.g. a Ø20 cylinder reads 20.0761 after a
    // shaded render). The exact-geometry box is tight + measurement-stable regardless of
    // render order. A mesh-only shape (an imported STL has no analytic surfaces) yields a
    // void exact box — fall back to the triangulation there so STL still measures.
    add_box(shape, box, Standard_False);
    if (box.IsVoid()) {
      add_box(shape, box, Standard_True);
    }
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

// ---- datum inspect ---------------------------------------------------------------------

rust::Vec<rust::String> OcctCtx::inspect_step(rust::Str path, rust::Vec<std::size_t>& out) {
  try {
    const std::string p = to_std(path);
    std::lock_guard<std::mutex> exchange_guard(exchange_mutex());
    // Closed when this scope ends, however it ends (`XcafDocument`).
    XcafDocument xcaf;
    const Handle(TDocStd_Document)& doc = xcaf.get();
    STEPCAFControl_Reader reader;
    reader.SetNameMode(Standard_True);
    if (reader.ReadFile(p.c_str()) != IFSelect_RetDone) {
      throw std::runtime_error("STEP read failed (file missing or malformed)");
    }
    check_step_instance_tree(reader.Reader().Model());
    if (!reader.Transfer(doc)) {
      throw std::runtime_error("STEP transfer failed");
    }
    Handle(XCAFDoc_ShapeTool) shapes = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
    auto name_of = [](const TDF_Label& l) {
      Handle(TDataStd_Name) n;
      if (!l.FindAttribute(TDataStd_Name::GetID(), n)) {
        return std::string();
      }
      return std::string(TCollection_AsciiString(n->Get()).ToCString());
    };
    rust::Vec<rust::String> names;
    // Every instance is its own body at its own place, so nothing is memoized here: the
    // budget bounds the instances and bodies (`XcafWalkBounds`).
    XcafWalkBounds bounds;
    Facets facets;
    std::function<void(const TDF_Label&, const TopLoc_Location&, const std::string&, int)> walk =
        [&](const TDF_Label& lab, const TopLoc_Location& loc, const std::string& prefix,
            int depth) {
          bounds.step(depth);
          TDF_Label ref = lab;
          TopLoc_Location here = loc;
          if (shapes->IsReference(lab)) {
            shapes->GetReferredShape(lab, ref);
            here = loc * shapes->GetLocation(lab);
          }
          std::string name = name_of(lab);
          if (name.empty()) {
            name = name_of(ref);
          }
          const std::string path = prefix.empty() ? name : prefix + "/" + name;
          if (shapes->IsAssembly(ref)) {
            TDF_LabelSequence children;
            shapes->GetComponents(ref, children);
            for (Standard_Integer i = 1; i <= children.Length(); ++i) {
              walk(children(i), here, path, depth + 1);
            }
            return;
          }
          const TopoDS_Shape read = shapes->GetShape(ref);
          const TopoDS_Shape s = facets.of(read);
          if (s.IsNull()) {
            return;
          }
          require_bodies(read, facets, reader.Reader(), "");
          const TopoDS_Shape placed = s.Moved(here);
          std::vector<TopoDS_Shape> solids;
          for (TopExp_Explorer ex(placed, TopAbs_SOLID); ex.More(); ex.Next()) {
            bounds.step(depth);  // a leaf's own compound may share sub-shapes too
            solids.push_back(ex.Current());
          }
          if (TopExp_Explorer loose(placed, TopAbs_FACE, TopAbs_SOLID); loose.More()) {
            // A surface model, alone or beside solids: the faces as one body.
            TopoDS_Compound faces;
            BRep_Builder().MakeCompound(faces);
            for (; !solids.empty() && loose.More(); loose.Next()) {
              BRep_Builder().Add(faces, loose.Current());
            }
            solids.push_back(solids.empty() ? placed : faces);
          }
          for (std::size_t k = 0; k < solids.size(); ++k) {
            out.push_back(push(solids[k]));
            std::string nm = path;
            if (solids.size() > 1) {
              nm += " #" + std::to_string(k + 1);
            }
            names.push_back(rust::String(nm));
          }
        };
    TDF_LabelSequence roots;
    shapes->GetFreeShapes(roots);
    for (Standard_Integer i = 1; i <= roots.Length(); ++i) {
      walk(roots(i), TopLoc_Location(), std::string(), 0);
    }
    if (out.empty()) {
      throw std::runtime_error("the STEP file holds no solid and no face");
    }
    return names;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT STEP inspect: ") + e.GetMessageString());
  } catch (const std::exception&) {
    throw;
  } catch (...) {
    throw std::runtime_error("OCCT STEP inspect: unknown C++ exception");
  }
}

rust::Vec<std::size_t> OcctCtx::solids_of(std::size_t h) {
  try {
    const TopoDS_Shape s = at(h);
    if (s.IsNull()) {
      throw std::runtime_error("solids_of: the shape is null");
    }
    std::vector<TopoDS_Shape> solids;
    for (TopExp_Explorer ex(s, TopAbs_SOLID); ex.More(); ex.Next()) {
      solids.push_back(ex.Current());
    }
    if (solids.empty()) {
      solids.push_back(s);
    }
    rust::Vec<std::size_t> out;
    for (const TopoDS_Shape& x : solids) {
      out.push_back(push(x, FaceHist::piece(h)));
    }
    return out;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT solids_of: ") + e.GetMessageString());
  } catch (const std::exception&) {
    throw;
  } catch (...) {
    throw std::runtime_error("OCCT solids_of: unknown C++ exception");
  }
}

// How the oriented boundaries of the faces of `faces` meet on their edges (degenerated,
// INTERNAL and EXTERNAL edges aside): an edge whose uses run as often forward as reversed is
// balanced; an unbalanced edge used by ONE face is free (an unshared edge: the boundary of
// an open surface), any other unbalanced edge is used several times without cancelling (a
// flipped face, a non-manifold edge).
struct EdgeBalance {
  bool any = false;            // at least one edge was counted
  std::size_t free = 0;        // unbalanced edges used once
  std::size_t unbalanced = 0;  // unbalanced edges used more than once
};

static EdgeBalance edge_balance(const TopoDS_Shape& faces) {
  TopTools_IndexedMapOfShape edges;
  std::vector<int> balance;
  std::vector<int> uses;
  for (TopExp_Explorer ex(faces, TopAbs_EDGE); ex.More(); ex.Next()) {
    const TopoDS_Edge& e = TopoDS::Edge(ex.Current());
    const TopAbs_Orientation o = e.Orientation();
    if ((o != TopAbs_FORWARD && o != TopAbs_REVERSED) || BRep_Tool::Degenerated(e)) {
      continue;
    }
    const Standard_Integer i = edges.Add(e);
    if (static_cast<std::size_t>(i) > balance.size()) {
      balance.push_back(0);
      uses.push_back(0);
    }
    balance[static_cast<std::size_t>(i) - 1] += (o == TopAbs_FORWARD) ? 1 : -1;
    uses[static_cast<std::size_t>(i) - 1] += 1;
  }
  EdgeBalance r;
  r.any = !balance.empty();
  for (std::size_t k = 0; k < balance.size(); ++k) {
    if (balance[k] == 0) {
      continue;
    }
    if (uses[k] == 1) {
      ++r.free;
    } else {
      ++r.unbalanced;
    }
  }
  return r;
}

// Whether faces with this `edge_balance` BOUND a volume: their boundaries run through every
// edge as often forward as reversed, i.e. the oriented surface has no boundary — closed AND
// coherently oriented. Only then is the flux `volume_integral` adds up a volume; for an open or
// incoherent surface it changes with the point it is taken about. A
// topological test, not the shell's Closed flag (which a mesh reader never sets) — a seam
// edge balances within its face.
static bool bounds_volume(const EdgeBalance& b) {
  return b.any && b.free == 0 && b.unbalanced == 0;
}

static bool bounds_volume(const TopoDS_Shape& faces) { return bounds_volume(edge_balance(faces)); }

// The faces `on` around the edge `e`, which more than two of them share, in pairs that hold
// material between them; none when they do not pair up. Bodies of one mesh that touch along an
// edge (two blocks face to face) share it, and between each two of its faces there is either
// material of one of them or none: going round the edge, a face with the material after it is
// followed by the one with the material before it. (Bodies that overlap there have two of the
// one kind in a row.)
static std::vector<std::pair<TopoDS_Shape, TopoDS_Shape>> material_pairs(
    const TopoDS_Edge& e, const TopTools_ListOfShape& on) {
  const BRepAdaptor_Curve curve(e);
  if (curve.GetType() != GeomAbs_Line) {
    return {};
  }
  const gp_Dir axis = curve.Line().Direction();
  const gp_Ax2 round(gp_Pnt(), axis);
  // Where each face leaves the edge, as an angle; `opens`: its material comes after it.
  struct Side {
    TopoDS_Shape face;
    double angle;
  };
  std::vector<Side> opens, closes;
  for (TopTools_ListIteratorOfListOfShape it(on); it.More(); it.Next()) {
    const TopoDS_Face& face = TopoDS::Face(it.Value());
    const BRepAdaptor_Surface surface(face, Standard_False);
    if (surface.GetType() != GeomAbs_Plane) {
      return {};
    }
    const gp_Ax3 plane = surface.Plane().Position();
    gp_Dir normal = plane.XDirection().Crossed(plane.YDirection());
    if (face.Orientation() == TopAbs_REVERSED) {
      normal.Reverse();
    }
    for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next()) {
      if (!ex.Current().IsSame(e)) {
        continue;
      }
      // The face lies to the left of its boundary, seen against its normal.
      const bool forward = ex.Current().Orientation() == TopAbs_FORWARD;
      const gp_Vec into = gp_Vec(normal).Crossed(gp_Vec(axis)) * (forward ? 1.0 : -1.0);
      const double angle = std::atan2(into.Dot(gp_Vec(round.YDirection())),
                                      into.Dot(gp_Vec(round.XDirection())));
      (forward ? closes : opens).push_back({face, angle});
    }
  }
  // Two faces less than this apart lie on one another (the corners of an STL are rounded).
  constexpr double SAME = 1e-4;
  std::vector<std::pair<TopoDS_Shape, TopoDS_Shape>> pairs;
  std::vector<char> taken(closes.size(), 0);
  for (const Side& from : opens) {
    std::size_t next = closes.size();
    double least = HUGE_VAL;
    for (std::size_t k = 0; k < closes.size(); ++k) {
      double turn = std::fmod(closes[k].angle - from.angle + 4.0 * M_PI, 2.0 * M_PI);
      if (turn < SAME) {
        turn += 2.0 * M_PI;  // no material between them, so all around them
      }
      if (turn < least) {
        least = turn;
        next = k;
      }
    }
    if (next == closes.size() || taken[next]) {
      return {};
    }
    taken[next] = 1;
    pairs.emplace_back(from.face, closes[next].face);
  }
  return pairs;
}

// The closed surfaces that the faces of the non-solid shapes `group` form (an imported STL: a
// compound of triangle faces): the faces split into edge-connected surfaces, each closed into a
// solid oriented to hold its material inside (REVERSED when the surface itself faces inwards: a
// cavity). None, with `why`, for an open or incoherently oriented surface (`bounds_volume`) or a
// non-manifold edge; with `touching`, bodies that touch along such an edge are told apart by the
// material between its faces (`material_pairs`). None without `why` when `group` has no face (a
// wire, an edge, a vertex: no volume to share).
static std::vector<TopoDS_Shape> mesh_surfaces(const TopoDS_Shape& group, const char*& why,
                                               bool touching) {
  static constexpr const char* INSEPARABLE =
      "a surface with an edge that more than two of its faces share, and which of them belong "
      "together is not clear (export the bodies apart from each other, or as STEP)";
  why = nullptr;
  TopTools_IndexedMapOfShape faces;
  TopExp::MapShapes(group, TopAbs_FACE, faces);
  if (faces.IsEmpty()) {
    return {};
  }
  if (!bounds_volume(group)) {
    why = "an open or incoherently oriented surface (it bounds no volume)";
    return {};
  }
  // The edge-connected surfaces: a union-find over the face indices (map order).
  std::vector<std::size_t> parent(static_cast<std::size_t>(faces.Extent()));
  for (std::size_t k = 0; k < parent.size(); ++k) {
    parent[k] = k;
  }
  TopTools_IndexedDataMapOfShapeListOfShape edge_faces;
  TopExp::MapShapesAndUniqueAncestors(group, TopAbs_EDGE, TopAbs_FACE, edge_faces);
  for (Standard_Integer e = 1; e <= edge_faces.Extent(); ++e) {
    if (BRep_Tool::Degenerated(TopoDS::Edge(edge_faces.FindKey(e)))) {
      continue;
    }
    const auto join = [&](const TopoDS_Shape& x, const TopoDS_Shape& y) {
      const std::size_t i = static_cast<std::size_t>(faces.FindIndex(x) - 1);
      const std::size_t j = static_cast<std::size_t>(faces.FindIndex(y) - 1);
      parent[group_root(parent, j)] = group_root(parent, i);
    };
    const TopTools_ListOfShape& on = edge_faces(e);
    if (on.Extent() <= 2) {
      join(on.First(), on.Last());
      continue;
    }
    if (!touching) {
      why = "a non-manifold surface (an edge shared by more than two faces)";
      return {};
    }
    const auto pairs = material_pairs(TopoDS::Edge(edge_faces.FindKey(e)), on);
    if (pairs.empty()) {
      why = INSEPARABLE;
      return {};
    }
    for (const auto& [x, y] : pairs) {
      join(x, y);
    }
  }
  std::vector<std::vector<std::size_t>> surfaces;
  std::vector<std::size_t> surface_of(parent.size(), parent.size());
  for (std::size_t k = 0; k < parent.size(); ++k) {
    const std::size_t r = group_root(parent, k);
    if (surface_of[r] == parent.size()) {
      surface_of[r] = surfaces.size();
      surfaces.emplace_back();
    }
    surfaces[surface_of[r]].push_back(k);
  }
  BRep_Builder builder;
  std::vector<TopoDS_Shape> solids;
  for (const std::vector<std::size_t>& surface : surfaces) {
    TopoDS_Shell shell;
    builder.MakeShell(shell);
    for (std::size_t k : surface) {
      builder.Add(shell, faces(static_cast<Standard_Integer>(k + 1)));
    }
    if (touching && !bounds_volume(shell)) {
      why = INSEPARABLE;
      return {};
    }
    shell.Closed(Standard_True);
    TopoDS_Solid solid;
    builder.MakeSolid(solid);
    builder.Add(solid, shell);
    const double volume = BRepLib::OrientClosedSolid(solid) ? signed_volume(solid) : 0.0;
    if (!(std::isfinite(volume) && volume > 0.0)) {
      why = "a closed surface whose inside cannot be told from its outside";
      return {};
    }
    if (runs_through_itself(solid)) {
      why = "a closed surface that runs through itself";
      return {};
    }
    solids.push_back(solid);
  }
  return solids;
}

// The solids that the faces of the non-solid shapes `group` bound: its closed surfaces
// (`mesh_surfaces`). None, with `why`, also when one reaches inside another — a mesh with a
// cavity, whose void would count as material, or a self-overlapping mesh.
static std::vector<TopoDS_Shape> mesh_solids(const TopoDS_Shape& group, const char*& why,
                                             bool touching) {
  static constexpr const char* INSIDE_ONE_ANOTHER =
      "closed surfaces inside one another (a mesh with a cavity, or one that overlaps itself)";
  const std::vector<TopoDS_Shape> solids = mesh_surfaces(group, why, touching);
  std::vector<Bnd_Box> boxes;
  for (const TopoDS_Shape& solid : solids) {
    Bnd_Box box;
    add_box(solid, box);
    box.Enlarge(1e-7);
    boxes.push_back(box);
  }
  // A surface inside (or through) another. Triangles tell (`ClosedMesh`); with other faces the first
  // vertex not ON the other decides.
  std::vector<std::unique_ptr<ClosedFacets>> facets(solids.size());
  std::vector<char> looked(solids.size(), 0);
  const auto facets_of = [&](std::size_t k) -> const ClosedFacets* {
    if (looked[k] == 0) {
      looked[k] = 1;
      facets[k] = ClosedFacets::of(solids[k]);
    }
    return facets[k].get();
  };
  for (std::size_t i = 0; i < solids.size(); ++i) {
    std::unique_ptr<BRepClass3d_SolidClassifier> cls;
    for (std::size_t j = 0; j < solids.size(); ++j) {
      if (i == j || boxes[i].IsOut(boxes[j])) {
        continue;
      }
      if (facets_of(i) != nullptr && facets_of(j) != nullptr) {
        bool touching = false;
        if (i < j && facets_of(i)->mesh().to(facets_of(j)->mesh(), touching) != Stand::Apart) {
          why = INSIDE_ONE_ANOTHER;
          return {};
        }
        continue;
      }
      if (!cls) {
        cls = std::make_unique<BRepClass3d_SolidClassifier>(solids[i]);
      }
      TopAbs_State state = TopAbs_ON;
      for (TopExp_Explorer vx(solids[j], TopAbs_VERTEX); vx.More() && state == TopAbs_ON;
           vx.Next()) {
        cls->Perform(BRep_Tool::Pnt(TopoDS::Vertex(vx.Current())), 1.0e-7);
        state = cls->State();
      }
      if (state != TopAbs_OUT) {
        why = INSIDE_ONE_ANOTHER;
        return {};
      }
    }
  }
  return solids;
}

// [volume, area, centroid(3), moments(3) ascending, their axes(3 x 3), box min(3), box max(3),
//  solids, shells, faces, edges, faces per GeomAbs_SurfaceType (11), open shells, open loose
//  faces, free edges, other unbalanced edges, whether the loose faces run through themselves, errors
//  of volume, area, centroid and inertia] — 47 values. Unit density; a shape without volume (an open
// shell, a flat body) takes its centroid and inertia from its area. The five before the errors say
// what was LEFT OUT of the volume because it bounds none: the shells, the faces outside any shell
// (when together they bound none, else 0) and, over those, the free and the other unbalanced edges
// (`edge_balance`), or 1 where they are a mesh that closes and runs through itself — so a report never
// shows a bare 0 for an open body. The errors are infinite where unknown.
rust::Vec<double> OcctCtx::survey(std::size_t h) {
  try {
    const TopoDS_Shape& s = at(h);
    if (s.IsNull()) {
      throw std::runtime_error("survey: the shape is null");
    }
    // The volume: of every shell that bounds one (`bounds_volume`), plus the faces outside
    // any shell when they bound one together — an STL mesh reads as a COMPOUND of triangle
    // faces sharing their edges, no shell. An open surface (a surface model, an open mesh)
    // contributes nothing, so a shape without a closed part measures 0 and takes the area
    // path below — never an origin-dependent "volume". What was left out is counted, so the
    // report can name it.
    BRep_Builder bb;
    TopoDS_Compound closed;
    bb.MakeCompound(closed);
    std::size_t open_shells = 0, open_loose = 0, free_edges = 0, unbalanced_edges = 0;
    bool through_itself = false;
    for (TopExp_Explorer ex(s, TopAbs_SHELL); ex.More(); ex.Next()) {
      const EdgeBalance b = edge_balance(ex.Current());
      if (bounds_volume(b)) {
        bb.Add(closed, ex.Current());
      } else {
        ++open_shells;
        free_edges += b.free;
        unbalanced_edges += b.unbalanced;
      }
    }
    {
      TopoDS_Compound loose;
      bb.MakeCompound(loose);
      std::size_t nloose = 0;
      for (TopExp_Explorer ex(s, TopAbs_FACE, TopAbs_SHELL); ex.More(); ex.Next()) {
        bb.Add(loose, ex.Current());
        ++nloose;
      }
      if (nloose > 0) {
        const EdgeBalance b = edge_balance(loose);
        through_itself = bounds_volume(b) && runs_through_itself(loose);
        if (bounds_volume(b) && !through_itself) {
          bb.Add(closed, loose);
        } else {
          open_loose = nloose;
          free_edges += b.free;
          unbalanced_edges += b.unbalanced;
        }
      }
    }
    const Integral area = surface_area_of(s);
    MassProperties body = volume_properties(closed);
    Integral enclosed = body.mass;
    // A volume that may as well be 0 is none (a flat body's is the rounding of its place). One that
    // could only be measured by the kernel's rule may be anything, and is still the best there is.
    if (std::abs(enclosed.value) <= 1e-12 ||
        (std::isfinite(enclosed.error) && std::abs(enclosed.value) <= enclosed.error)) {
      enclosed = {0.0, enclosed.error + std::abs(enclosed.value)};
      body = area_properties(s);
    }
    const gp_XYZ& c = body.centre;
    // The principal moments (those of an inside-out body like its volume: of the body) and axes.
    math_Matrix inertia(1, 3, 1, 3);
    for (int i = 1; i <= 3; ++i) {
      for (int j = 1; j <= 3; ++j) {
        inertia(i, j) = (body.mass.value < 0.0 ? -1.0 : 1.0) * body.inertia(i, j);
      }
    }
    const math_Jacobi principal(inertia);
    if (!principal.IsDone()) {
      throw std::runtime_error("survey: the principal axes of inertia were not found");
    }
    const math_Vector& m = principal.Values();
    const math_Matrix& ax = principal.Vectors();  // unit columns
    int order[3] = {1, 2, 3};
    std::sort(order, order + 3, [&](int a, int b) { return m(a) < m(b); });
    Bnd_Box box;
    BRepBndLib::AddOptimal(s, box, /*useTriangulation=*/Standard_False,
                           /*useShapeTolerance=*/Standard_False);
    if (box.IsVoid()) {
      BRepBndLib::AddOptimal(s, box, /*useTriangulation=*/Standard_True,
                             /*useShapeTolerance=*/Standard_False);
    }
    if (box.IsVoid()) {
      throw std::runtime_error("survey: the shape has no extent");
    }
    double x0, y0, z0, x1, y1, z1;
    box.Get(x0, y0, z0, x1, y1, z1);
    TopTools_IndexedMapOfShape solids, shells, faces, edges;
    TopExp::MapShapes(s, TopAbs_SOLID, solids);
    TopExp::MapShapes(s, TopAbs_SHELL, shells);
    TopExp::MapShapes(s, TopAbs_FACE, faces);
    TopExp::MapShapes(s, TopAbs_EDGE, edges);
    double kinds[11] = {0};
    for (Standard_Integer i = 1; i <= faces.Extent(); ++i) {
      const int t =
          static_cast<int>(BRepAdaptor_Surface(TopoDS::Face(faces(i)), Standard_False).GetType());
      kinds[(t >= 0 && t < 11) ? t : 10] += 1.0;
    }
    rust::Vec<double> out;
    for (double v : {std::abs(enclosed.value), area.value, c.X(), c.Y(), c.Z()}) {
      out.push_back(v);
    }
    for (int k : order) {
      out.push_back(m(k));
    }
    for (int k : order) {
      const gp_Dir a(ax(1, k), ax(2, k), ax(3, k));
      out.push_back(a.X());
      out.push_back(a.Y());
      out.push_back(a.Z());
    }
    for (double v : {x0, y0, z0, x1, y1, z1}) {
      out.push_back(v);
    }
    for (int n : {solids.Extent(), shells.Extent(), faces.Extent(), edges.Extent()}) {
      out.push_back(static_cast<double>(n));
    }
    for (double k : kinds) {
      out.push_back(k);
    }
    for (std::size_t n : {open_shells, open_loose, free_edges, unbalanced_edges}) {
      out.push_back(static_cast<double>(n));
    }
    out.push_back(through_itself ? 1.0 : 0.0);
    for (double error : {enclosed.error, area.error, body.centre_error, body.inertia_error}) {
      out.push_back(error);
    }
    return out;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT survey: ") + e.GetMessageString());
  } catch (const std::exception&) {
    throw;
  } catch (...) {
    throw std::runtime_error("OCCT survey: unknown C++ exception");
  }
}

// ---- the kernel-neutral B-rep description (`describe_brep` / `brep_rebuild`) ---------------
//
// `describe_brep` writes the EXACT B-rep of a shape as one flat record of doubles (counts and
// indices are exact small integers), decoded by `lib.rs` (`brep::decode`) into
// `datum_core::geom::BrepDesc`; `brep_rebuild` reads the same record back into a shape (the
// completeness self-check of `tests/brep_desc.rs`). Layout:
//
//   [version = 1]
//   [nv]     nv x [x, y, z, tol]
//   [ne]     ne x [start, end, tol, t0, t1, curve]
//   [nf]     nf x [reversed, tol, surface, nloops, nloops x [nco, nco x coedge]]
//   [nshell] nshell x [closed, nfaces, faces...]
//   [nsolid] nsolid x [nshells, shells...]            (outer shell first)
//   [nloose] loose faces...
//   coedge:  [edge, reversed, has_pcurve, (p0, p1, curve2d) if has_pcurve]
//   frame:   [origin(3), x(3), y(3), z(3)]
//   curve:   0 degenerate | 1 line [o(3), d(3)] | 2 circle [frame, r] | 3 ellipse [frame, a, b]
//            | 4 bspline [degree, periodic, rational, npoles, nknots, poles(3n), weights(n if
//            rational), knots(k), mults(k)] | 5 hyperbola [frame, a, b] | 6 parabola [frame, f]
//   surface: 1 plane [frame] | 2 cylinder [frame, r] | 3 cone [frame, r, semi-angle]
//            | 4 sphere [frame, r] | 5 torus [frame, R, r] | 6 bspline [udeg, vdeg, uper, vper,
//            rational, nu, nv, nuk, nvk, poles(3 nu nv, u-major), weights(nu nv if rational),
//            uknots, umults, vknots, vmults]
//   curve2d: 1 line [o(2), d(2)] | 2 circle [c(2), x(2), y(2), r] | 3 ellipse [c(2), x(2), y(2),
//            a, b] | 4 bspline [as curve, poles 2D] | 5 hyperbola [c(2), x(2), y(2), a, b]
//            | 6 parabola [c(2), x(2), y(2), f]
//
// Faces are face USES (orientation as in the solid), coedges carry their effective
// orientation (the loop has the face on its left seen from outside) and the pcurve of THAT
// use (`BRep_Tool::CurveOnSurface` picks a seam's side by the face-relative orientation).
// Conversions are exact or refused (`E0511`): a trimmed curve / surface becomes its basis, a
// Bézier a B-spline, an offset surface its equivalent elementary surface, a surface of
// extrusion / revolution its exact rational B-spline (pcurves dropped when that changes the
// parameters); a B-spline EDGE curve is segmented to the edge's range (exact knot insertion,
// parameters unchanged). Only per-shape geometry is read or built — no process-global
// kernel state, so no lock is needed (AGENTS.md "Kernel threads").
namespace {

const double BREP_DESC_VERSION = 1.0;

[[noreturn]] void brep_unsupported(const std::string& what) {
  throw std::runtime_error("E0511: " + what);
}

std::string brep_curve_name(const Handle(Standard_Transient)& c) {
  if (c->IsKind(STANDARD_TYPE(Geom_OffsetCurve)) || c->IsKind(STANDARD_TYPE(Geom2d_OffsetCurve))) {
    return "offset curve";
  }
  if (c->IsKind(STANDARD_TYPE(Geom_Hyperbola))) return "hyperbola";
  if (c->IsKind(STANDARD_TYPE(Geom_Parabola))) return "parabola";
  return c->DynamicType()->Name();
}

std::string brep_surface_name(const Handle(Geom_Surface)& s) {
  if (s->IsKind(STANDARD_TYPE(Geom_OffsetSurface))) return "offset surface";
  if (s->IsKind(STANDARD_TYPE(Geom_BSplineSurface))) return "B-spline surface";
  if (s->IsKind(STANDARD_TYPE(Geom_BezierSurface))) return "Bezier surface";
  if (s->IsKind(STANDARD_TYPE(Geom_SurfaceOfRevolution))) return "surface of revolution";
  if (s->IsKind(STANDARD_TYPE(Geom_SurfaceOfLinearExtrusion))) return "surface of extrusion";
  return s->DynamicType()->Name();
}

void brep_put3(rust::Vec<double>& out, const gp_XYZ& p) {
  out.push_back(p.X());
  out.push_back(p.Y());
  out.push_back(p.Z());
}

void brep_put2(rust::Vec<double>& out, const gp_XY& p) {
  out.push_back(p.X());
  out.push_back(p.Y());
}

void brep_put_frame(rust::Vec<double>& out, const gp_Ax3& a) {
  brep_put3(out, a.Location().XYZ());
  brep_put3(out, a.XDirection().XYZ());
  brep_put3(out, a.YDirection().XYZ());
  brep_put3(out, a.Direction().XYZ());
}

void brep_put_frame(rust::Vec<double>& out, const gp_Ax2& a) {
  brep_put3(out, a.Location().XYZ());
  brep_put3(out, a.XDirection().XYZ());
  brep_put3(out, a.YDirection().XYZ());
  brep_put3(out, a.Direction().XYZ());
}

void brep_put_bspline3(rust::Vec<double>& out, const Handle(Geom_BSplineCurve)& c) {
  const bool rational = c->IsRational();
  out.push_back(c->Degree());
  out.push_back(c->IsPeriodic() ? 1.0 : 0.0);
  out.push_back(rational ? 1.0 : 0.0);
  out.push_back(c->NbPoles());
  out.push_back(c->NbKnots());
  for (Standard_Integer i = 1; i <= c->NbPoles(); ++i) brep_put3(out, c->Pole(i).XYZ());
  if (rational) {
    for (Standard_Integer i = 1; i <= c->NbPoles(); ++i) out.push_back(c->Weight(i));
  }
  for (Standard_Integer i = 1; i <= c->NbKnots(); ++i) out.push_back(c->Knot(i));
  for (Standard_Integer i = 1; i <= c->NbKnots(); ++i) out.push_back(c->Multiplicity(i));
}

void brep_put_bspline2(rust::Vec<double>& out, const Handle(Geom2d_BSplineCurve)& c) {
  const bool rational = c->IsRational();
  out.push_back(c->Degree());
  out.push_back(c->IsPeriodic() ? 1.0 : 0.0);
  out.push_back(rational ? 1.0 : 0.0);
  out.push_back(c->NbPoles());
  out.push_back(c->NbKnots());
  for (Standard_Integer i = 1; i <= c->NbPoles(); ++i) brep_put2(out, c->Pole(i).XY());
  if (rational) {
    for (Standard_Integer i = 1; i <= c->NbPoles(); ++i) out.push_back(c->Weight(i));
  }
  for (Standard_Integer i = 1; i <= c->NbKnots(); ++i) out.push_back(c->Knot(i));
  for (Standard_Integer i = 1; i <= c->NbKnots(); ++i) out.push_back(c->Multiplicity(i));
}

// An edge's 3D curve over [f, l] (`curve` record).
void brep_put_curve3(rust::Vec<double>& out, Handle(Geom_Curve) c, double f, double l) {
  while (auto t = Handle(Geom_TrimmedCurve)::DownCast(c)) c = t->BasisCurve();
  if (auto ln = Handle(Geom_Line)::DownCast(c)) {
    out.push_back(1.0);
    brep_put3(out, ln->Lin().Location().XYZ());
    brep_put3(out, ln->Lin().Direction().XYZ());
    return;
  }
  if (auto ci = Handle(Geom_Circle)::DownCast(c)) {
    out.push_back(2.0);
    brep_put_frame(out, ci->Position());
    out.push_back(ci->Radius());
    return;
  }
  if (auto el = Handle(Geom_Ellipse)::DownCast(c)) {
    out.push_back(3.0);
    brep_put_frame(out, el->Position());
    out.push_back(el->MajorRadius());
    out.push_back(el->MinorRadius());
    return;
  }
  if (auto hy = Handle(Geom_Hyperbola)::DownCast(c)) {
    out.push_back(5.0);
    brep_put_frame(out, hy->Position());
    out.push_back(hy->MajorRadius());
    out.push_back(hy->MinorRadius());
    return;
  }
  if (auto pa = Handle(Geom_Parabola)::DownCast(c)) {
    out.push_back(6.0);
    brep_put_frame(out, pa->Position());
    out.push_back(pa->Focal());
    return;
  }
  Handle(Geom_BSplineCurve) bs;
  if (auto b = Handle(Geom_BSplineCurve)::DownCast(c)) {
    bs = Handle(Geom_BSplineCurve)::DownCast(b->Copy());
  } else if (auto bz = Handle(Geom_BezierCurve)::DownCast(c)) {
    bs = GeomConvert::CurveToBSplineCurve(bz);  // exact, the parameter unchanged
  }
  if (bs.IsNull()) {
    brep_unsupported("an edge lies on a " + brep_curve_name(c) +
                     ", which has no exact line / conic / B-spline description");
  }
  const double eps = Precision::PConfusion();
  if (bs->IsPeriodic() || f > bs->FirstParameter() + eps || l < bs->LastParameter() - eps) {
    bs->Segment(f, l);  // exact knot insertion; the parameter values are unchanged
  }
  out.push_back(4.0);
  brep_put_bspline3(out, bs);
}

// A pcurve (`curve2d` record).
void brep_put_curve2(rust::Vec<double>& out, Handle(Geom2d_Curve) c) {
  while (auto t = Handle(Geom2d_TrimmedCurve)::DownCast(c)) c = t->BasisCurve();
  if (auto ln = Handle(Geom2d_Line)::DownCast(c)) {
    out.push_back(1.0);
    brep_put2(out, ln->Lin2d().Location().XY());
    brep_put2(out, ln->Lin2d().Direction().XY());
    return;
  }
  if (auto ci = Handle(Geom2d_Circle)::DownCast(c)) {
    out.push_back(2.0);
    brep_put2(out, ci->Position().Location().XY());
    brep_put2(out, ci->Position().XDirection().XY());
    brep_put2(out, ci->Position().YDirection().XY());
    out.push_back(ci->Radius());
    return;
  }
  if (auto el = Handle(Geom2d_Ellipse)::DownCast(c)) {
    out.push_back(3.0);
    brep_put2(out, el->Position().Location().XY());
    brep_put2(out, el->Position().XDirection().XY());
    brep_put2(out, el->Position().YDirection().XY());
    out.push_back(el->MajorRadius());
    out.push_back(el->MinorRadius());
    return;
  }
  if (auto hy = Handle(Geom2d_Hyperbola)::DownCast(c)) {
    out.push_back(5.0);
    brep_put2(out, hy->Position().Location().XY());
    brep_put2(out, hy->Position().XDirection().XY());
    brep_put2(out, hy->Position().YDirection().XY());
    out.push_back(hy->MajorRadius());
    out.push_back(hy->MinorRadius());
    return;
  }
  if (auto pa = Handle(Geom2d_Parabola)::DownCast(c)) {
    out.push_back(6.0);
    brep_put2(out, pa->Position().Location().XY());
    brep_put2(out, pa->Position().XDirection().XY());
    brep_put2(out, pa->Position().YDirection().XY());
    out.push_back(pa->Focal());
    return;
  }
  Handle(Geom2d_BSplineCurve) bs;
  if (auto b = Handle(Geom2d_BSplineCurve)::DownCast(c)) {
    bs = b;
  } else if (auto bz = Handle(Geom2d_BezierCurve)::DownCast(c)) {
    bs = Geom2dConvert::CurveToBSplineCurve(bz);
  }
  if (bs.IsNull()) {
    brep_unsupported("a pcurve is a " + brep_curve_name(c) +
                     ", which has no exact line / conic / B-spline description");
  }
  out.push_back(4.0);
  brep_put_bspline2(out, bs);
}

// A face's surface (`surface` record). Returns whether the surface keeps the original
// parametrization (so the face's pcurves stay valid on it).
bool brep_put_surface(rust::Vec<double>& out, Handle(Geom_Surface) s, const TopoDS_Face& face) {
  for (;;) {
    if (auto t = Handle(Geom_RectangularTrimmedSurface)::DownCast(s)) {
      s = t->BasisSurface();
      continue;
    }
    if (auto o = Handle(Geom_OffsetSurface)::DownCast(s)) {
      Handle(Geom_Surface) eq = o->Surface();
      if (eq.IsNull()) {
        brep_unsupported("a face lies on an offset surface of a " +
                         brep_surface_name(o->BasisSurface()) +
                         ", which has no exact description");
      }
      s = eq;
      continue;
    }
    break;
  }
  if (auto p = Handle(Geom_Plane)::DownCast(s)) {
    out.push_back(1.0);
    brep_put_frame(out, p->Position());
    return true;
  }
  if (auto c = Handle(Geom_CylindricalSurface)::DownCast(s)) {
    out.push_back(2.0);
    brep_put_frame(out, c->Position());
    out.push_back(c->Radius());
    return true;
  }
  if (auto c = Handle(Geom_ConicalSurface)::DownCast(s)) {
    out.push_back(3.0);
    brep_put_frame(out, c->Position());
    out.push_back(c->RefRadius());
    out.push_back(c->SemiAngle());
    return true;
  }
  if (auto c = Handle(Geom_SphericalSurface)::DownCast(s)) {
    out.push_back(4.0);
    brep_put_frame(out, c->Position());
    out.push_back(c->Radius());
    return true;
  }
  if (auto c = Handle(Geom_ToroidalSurface)::DownCast(s)) {
    out.push_back(5.0);
    brep_put_frame(out, c->Position());
    out.push_back(c->MajorRadius());
    out.push_back(c->MinorRadius());
    return true;
  }
  Handle(Geom_BSplineSurface) bs;
  bool preserved = true;
  if (auto b = Handle(Geom_BSplineSurface)::DownCast(s)) {
    bs = b;
  } else if (auto bz = Handle(Geom_BezierSurface)::DownCast(s)) {
    bs = GeomConvert::SurfaceToBSplineSurface(bz);  // exact, same [0, 1] x [0, 1] parameters
  } else if (s->IsKind(STANDARD_TYPE(Geom_SurfaceOfLinearExtrusion)) ||
             s->IsKind(STANDARD_TYPE(Geom_SurfaceOfRevolution))) {
    // Exact rational B-spline over the face's parameter box. An extrusion of a B-spline,
    // Bézier or line keeps its parameters; a revolution (its angle becomes a rational
    // parameter) or an extrusion of a conic does not — the face's pcurves are dropped.
    Handle(Geom_Curve) basis = Handle(Geom_SweptSurface)::DownCast(s)->BasisCurve();
    while (auto t = Handle(Geom_TrimmedCurve)::DownCast(basis)) basis = t->BasisCurve();
    preserved = s->IsKind(STANDARD_TYPE(Geom_SurfaceOfLinearExtrusion)) &&
                (basis->IsKind(STANDARD_TYPE(Geom_BSplineCurve)) ||
                 basis->IsKind(STANDARD_TYPE(Geom_BezierCurve)) ||
                 basis->IsKind(STANDARD_TYPE(Geom_Line)));
    double u0, u1, v0, v1;
    BRepTools::UVBounds(face, u0, u1, v0, v1);
    double su0, su1, sv0, sv1;
    s->Bounds(su0, su1, sv0, sv1);
    if (!s->IsUPeriodic()) {
      u0 = std::max(u0, su0);
      u1 = std::min(u1, su1);
    }
    if (!s->IsVPeriodic()) {
      v0 = std::max(v0, sv0);
      v1 = std::min(v1, sv1);
    }
    Handle(Geom_RectangularTrimmedSurface) box =
        new Geom_RectangularTrimmedSurface(s, u0, u1, v0, v1);
    bs = GeomConvert::SurfaceToBSplineSurface(box);
  }
  if (bs.IsNull()) {
    brep_unsupported("a face lies on a " + brep_surface_name(s) +
                     ", which has no exact plane / cylinder / cone / sphere / torus / B-spline "
                     "description");
  }
  // A periodic B-spline (a closed NURBS face as imported STEPs carry it) becomes a clamped one
  // over the face's own parameter range in each periodic direction. Segment is an exact knot
  // insertion that keeps the parameter values, so the face's pcurves stay valid; consumers
  // (Fusion's BRepBodyDefinition) take clamped NURBS only.
  if (bs->IsUPeriodic() || bs->IsVPeriodic()) {
    double u0, u1, v0, v1;
    BRepTools::UVBounds(face, u0, u1, v0, v1);
    double su0, su1, sv0, sv1;
    bs->Bounds(su0, su1, sv0, sv1);
    if (bs->IsUPeriodic()) {
      u1 = std::min(u1, u0 + bs->UPeriod());
    } else {
      u0 = su0;
      u1 = su1;
    }
    if (bs->IsVPeriodic()) {
      v1 = std::min(v1, v0 + bs->VPeriod());
    } else {
      v0 = sv0;
      v1 = sv1;
    }
    bs = Handle(Geom_BSplineSurface)::DownCast(bs->Copy());
    bs->Segment(u0, u1, v0, v1);
    if (bs->IsUPeriodic()) bs->SetUNotPeriodic();
    if (bs->IsVPeriodic()) bs->SetVNotPeriodic();
    // Segment may land a whole period away (a face starting a rounding error below a knot is
    // segmented one period up): shift the knots back so the parameters equal the pcurves'.
    const auto shift = [](Handle(Geom_BSplineSurface)& s, bool u, double want) {
      const double have = u ? s->UKnot(1) : s->VKnot(1);
      if (std::abs(have - want) <= Precision::PConfusion()) return;
      const Standard_Integer n = u ? s->NbUKnots() : s->NbVKnots();
      TColStd_Array1OfReal k(1, n);
      for (Standard_Integer i = 1; i <= n; ++i) k(i) = (u ? s->UKnot(i) : s->VKnot(i)) - have + want;
      if (u) {
        s->SetUKnots(k);
      } else {
        s->SetVKnots(k);
      }
    };
    shift(bs, true, u0);
    shift(bs, false, v0);
  }
  const bool rational = bs->IsURational() || bs->IsVRational();
  const Standard_Integer nu = bs->NbUPoles(), nv = bs->NbVPoles();
  out.push_back(6.0);
  out.push_back(bs->UDegree());
  out.push_back(bs->VDegree());
  out.push_back(bs->IsUPeriodic() ? 1.0 : 0.0);
  out.push_back(bs->IsVPeriodic() ? 1.0 : 0.0);
  out.push_back(rational ? 1.0 : 0.0);
  out.push_back(nu);
  out.push_back(nv);
  out.push_back(bs->NbUKnots());
  out.push_back(bs->NbVKnots());
  for (Standard_Integer i = 1; i <= nu; ++i) {
    for (Standard_Integer j = 1; j <= nv; ++j) brep_put3(out, bs->Pole(i, j).XYZ());
  }
  if (rational) {
    for (Standard_Integer i = 1; i <= nu; ++i) {
      for (Standard_Integer j = 1; j <= nv; ++j) out.push_back(bs->Weight(i, j));
    }
  }
  for (Standard_Integer i = 1; i <= bs->NbUKnots(); ++i) out.push_back(bs->UKnot(i));
  for (Standard_Integer i = 1; i <= bs->NbUKnots(); ++i) out.push_back(bs->UMultiplicity(i));
  for (Standard_Integer i = 1; i <= bs->NbVKnots(); ++i) out.push_back(bs->VKnot(i));
  for (Standard_Integer i = 1; i <= bs->NbVKnots(); ++i) out.push_back(bs->VMultiplicity(i));
  return preserved;
}

// The coedges of wire `w` of face `f` in traversal order with their effective orientation:
// BRepTools_WireExplorer (connectivity order, seam / degenerate aware); when it does not
// visit every edge use, the wire's storage order (reversed for a reversed wire).
std::vector<TopoDS_Edge> brep_wire_coedges(const TopoDS_Wire& w, const TopoDS_Face& f) {
  std::vector<TopoDS_Edge> stored;
  for (TopoDS_Iterator it(w); it.More(); it.Next()) {
    if (it.Value().ShapeType() == TopAbs_EDGE) stored.push_back(TopoDS::Edge(it.Value()));
  }
  std::vector<TopoDS_Edge> walked;
  for (BRepTools_WireExplorer wx(w, f); wx.More(); wx.Next()) walked.push_back(wx.Current());
  if (walked.size() == stored.size()) return walked;
  if (w.Orientation() == TopAbs_REVERSED) std::reverse(stored.begin(), stored.end());
  return stored;
}

struct BrepReader {
  const double* p;
  std::size_t n;
  std::size_t i = 0;
  double next() {
    if (i >= n) throw std::runtime_error("brep_rebuild: the record ends early");
    const double v = p[i++];
    if (!std::isfinite(v)) throw std::runtime_error("brep_rebuild: a non-finite number");
    return v;
  }
  // A count / index in [0, bound).
  std::size_t index(std::size_t bound) {
    const double v = next();
    if (v < 0.0 || v != std::floor(v) || v >= static_cast<double>(bound)) {
      throw std::runtime_error("brep_rebuild: an index or count out of range");
    }
    return static_cast<std::size_t>(v);
  }
  // A count no larger than what the rest of the record could hold.
  std::size_t count() { return index(n - i + 1); }
  bool flag() { return next() != 0.0; }
  gp_XYZ xyz() {
    const double x = next(), y = next(), z = next();
    return gp_XYZ(x, y, z);
  }
  gp_XY xy() {
    const double x = next(), y = next();
    return gp_XY(x, y);
  }
  gp_Ax3 frame() {
    const gp_Pnt o(xyz());
    const gp_Dir x(xyz()), y(xyz()), z(xyz());
    gp_Ax3 a(o, z, x);
    if (x.Crossed(y).Dot(z) < 0.0) a.YReverse();
    return a;
  }
};

void brep_read_knots(BrepReader& r, std::size_t k, TColStd_Array1OfReal& knots,
                     TColStd_Array1OfInteger& mults) {
  for (std::size_t i = 1; i <= k; ++i) knots(static_cast<Standard_Integer>(i)) = r.next();
  for (std::size_t i = 1; i <= k; ++i) {
    mults(static_cast<Standard_Integer>(i)) = static_cast<Standard_Integer>(r.index(1u << 20));
  }
}

Handle(Geom_Curve) brep_read_curve3(BrepReader& r) {
  switch (static_cast<int>(r.next())) {
    case 0:
      return Handle(Geom_Curve)();
    case 1: {
      const gp_Pnt o(r.xyz());
      const gp_Dir d(r.xyz());
      return new Geom_Line(gp_Ax1(o, d));
    }
    case 2: {
      const gp_Ax3 a = r.frame();
      return new Geom_Circle(a.Ax2(), r.next());
    }
    case 3: {
      const gp_Ax3 a = r.frame();
      const double maj = r.next(), min = r.next();
      return new Geom_Ellipse(a.Ax2(), maj, min);
    }
    case 4: {
      const int degree = static_cast<int>(r.index(64));
      const bool periodic = r.flag(), rational = r.flag();
      const std::size_t n = r.count(), k = r.count();
      if (n < 2 || k < 2) throw std::runtime_error("brep_rebuild: a B-spline curve too small");
      TColgp_Array1OfPnt poles(1, static_cast<Standard_Integer>(n));
      for (std::size_t i = 1; i <= n; ++i) poles(static_cast<Standard_Integer>(i)) = gp_Pnt(r.xyz());
      TColStd_Array1OfReal weights(1, static_cast<Standard_Integer>(n));
      for (std::size_t i = 1; i <= n; ++i) {
        weights(static_cast<Standard_Integer>(i)) = rational ? r.next() : 1.0;
      }
      TColStd_Array1OfReal knots(1, static_cast<Standard_Integer>(k));
      TColStd_Array1OfInteger mults(1, static_cast<Standard_Integer>(k));
      brep_read_knots(r, k, knots, mults);
      if (rational) return new Geom_BSplineCurve(poles, weights, knots, mults, degree, periodic);
      return new Geom_BSplineCurve(poles, knots, mults, degree, periodic);
    }
    case 5: {
      const gp_Ax3 a = r.frame();
      const double maj = r.next(), min = r.next();
      return new Geom_Hyperbola(a.Ax2(), maj, min);
    }
    case 6: {
      const gp_Ax3 a = r.frame();
      return new Geom_Parabola(a.Ax2(), r.next());
    }
    default:
      throw std::runtime_error("brep_rebuild: unknown curve kind");
  }
}

Handle(Geom2d_Curve) brep_read_curve2(BrepReader& r) {
  const int kind = static_cast<int>(r.next());
  switch (kind) {
    case 1: {
      const gp_Pnt2d o(r.xy());
      const gp_Dir2d d(r.xy());
      return new Geom2d_Line(o, d);
    }
    case 2:
    case 3:
    case 5:
    case 6: {
      const gp_Pnt2d c(r.xy());
      const gp_Dir2d x(r.xy()), y(r.xy());
      const gp_Ax22d a(c, x, y);
      const double ra = r.next();
      if (kind == 2) return new Geom2d_Circle(a, ra);
      if (kind == 6) return new Geom2d_Parabola(a, ra);
      const double rb = r.next();
      if (kind == 3) return new Geom2d_Ellipse(a, ra, rb);
      return new Geom2d_Hyperbola(a, ra, rb);
    }
    case 4: {
      const int degree = static_cast<int>(r.index(64));
      const bool periodic = r.flag(), rational = r.flag();
      const std::size_t n = r.count(), k = r.count();
      if (n < 2 || k < 2) throw std::runtime_error("brep_rebuild: a B-spline pcurve too small");
      TColgp_Array1OfPnt2d poles(1, static_cast<Standard_Integer>(n));
      for (std::size_t i = 1; i <= n; ++i) poles(static_cast<Standard_Integer>(i)) = gp_Pnt2d(r.xy());
      TColStd_Array1OfReal weights(1, static_cast<Standard_Integer>(n));
      for (std::size_t i = 1; i <= n; ++i) {
        weights(static_cast<Standard_Integer>(i)) = rational ? r.next() : 1.0;
      }
      TColStd_Array1OfReal knots(1, static_cast<Standard_Integer>(k));
      TColStd_Array1OfInteger mults(1, static_cast<Standard_Integer>(k));
      brep_read_knots(r, k, knots, mults);
      if (rational) return new Geom2d_BSplineCurve(poles, weights, knots, mults, degree, periodic);
      return new Geom2d_BSplineCurve(poles, knots, mults, degree, periodic);
    }
    default:
      throw std::runtime_error("brep_rebuild: unknown pcurve kind");
  }
}

Handle(Geom_Surface) brep_read_surface(BrepReader& r) {
  switch (static_cast<int>(r.next())) {
    case 1:
      return new Geom_Plane(r.frame());
    case 2: {
      const gp_Ax3 a = r.frame();
      return new Geom_CylindricalSurface(a, r.next());
    }
    case 3: {
      const gp_Ax3 a = r.frame();
      const double radius = r.next(), semi = r.next();
      return new Geom_ConicalSurface(a, semi, radius);
    }
    case 4: {
      const gp_Ax3 a = r.frame();
      return new Geom_SphericalSurface(a, r.next());
    }
    case 5: {
      const gp_Ax3 a = r.frame();
      const double maj = r.next(), min = r.next();
      return new Geom_ToroidalSurface(a, maj, min);
    }
    case 6: {
      const int ud = static_cast<int>(r.index(64)), vd = static_cast<int>(r.index(64));
      const bool up = r.flag(), vp = r.flag(), rational = r.flag();
      const std::size_t nu = r.count(), nv = r.count(), nuk = r.count(), nvk = r.count();
      if (nu < 2 || nv < 2 || nuk < 2 || nvk < 2 || nu * nv > r.n) {
        throw std::runtime_error("brep_rebuild: a B-spline surface of the wrong size");
      }
      const Standard_Integer iu = static_cast<Standard_Integer>(nu);
      const Standard_Integer iv = static_cast<Standard_Integer>(nv);
      TColgp_Array2OfPnt poles(1, iu, 1, iv);
      for (Standard_Integer i = 1; i <= iu; ++i) {
        for (Standard_Integer j = 1; j <= iv; ++j) poles(i, j) = gp_Pnt(r.xyz());
      }
      TColStd_Array2OfReal weights(1, iu, 1, iv);
      for (Standard_Integer i = 1; i <= iu; ++i) {
        for (Standard_Integer j = 1; j <= iv; ++j) weights(i, j) = rational ? r.next() : 1.0;
      }
      TColStd_Array1OfReal uk(1, static_cast<Standard_Integer>(nuk));
      TColStd_Array1OfReal vk(1, static_cast<Standard_Integer>(nvk));
      TColStd_Array1OfInteger um(1, static_cast<Standard_Integer>(nuk));
      TColStd_Array1OfInteger vm(1, static_cast<Standard_Integer>(nvk));
      brep_read_knots(r, nuk, uk, um);
      brep_read_knots(r, nvk, vk, vm);
      if (rational) return new Geom_BSplineSurface(poles, weights, uk, vk, um, vm, ud, vd, up, vp);
      return new Geom_BSplineSurface(poles, uk, vk, um, vm, ud, vd, up, vp);
    }
    default:
      throw std::runtime_error("brep_rebuild: unknown surface kind");
  }
}

}  // namespace

rust::Vec<double> OcctCtx::describe_brep(std::size_t h) {
  try {
    const TopoDS_Shape& s = at(h);
    if (s.IsNull()) throw std::runtime_error("describe_brep: the shape is null");
    TopTools_IndexedMapOfShape verts, edges, face_shapes;
    TopExp::MapShapes(s, TopAbs_VERTEX, verts);
    TopExp::MapShapes(s, TopAbs_EDGE, edges);

    // The face USES in traversal order: solids (outer shell first), free shells, loose
    // faces. A face is one use per (face, orientation).
    std::vector<TopoDS_Face> faces;
    std::vector<std::vector<std::pair<TopAbs_Orientation, std::size_t>>> uses;
    auto face_index = [&](const TopoDS_Shape& f) -> std::size_t {
      const std::size_t k = static_cast<std::size_t>(face_shapes.Add(f));
      if (k > uses.size()) uses.resize(k);
      for (const auto& u : uses[k - 1]) {
        if (u.first == f.Orientation()) return u.second;
      }
      faces.push_back(TopoDS::Face(f));
      uses[k - 1].push_back({f.Orientation(), faces.size() - 1});
      return faces.size() - 1;
    };
    std::vector<double> shells, solids;
    std::size_t nshell = 0, nsolid = 0;
    auto add_shell = [&](const TopoDS_Shape& sh) -> std::size_t {
      std::vector<std::size_t> fs;
      for (TopExp_Explorer fx(sh, TopAbs_FACE); fx.More(); fx.Next()) {
        fs.push_back(face_index(fx.Current()));
      }
      shells.push_back(BRep_Tool::IsClosed(sh) ? 1.0 : 0.0);
      shells.push_back(static_cast<double>(fs.size()));
      for (std::size_t f : fs) shells.push_back(static_cast<double>(f));
      return nshell++;
    };
    for (TopExp_Explorer sx(s, TopAbs_SOLID); sx.More(); sx.Next()) {
      const TopoDS_Solid so = TopoDS::Solid(sx.Current());
      const TopoDS_Shell outer = BRepClass3d::OuterShell(so);
      std::vector<TopoDS_Shape> parts;
      for (TopoDS_Iterator it(so); it.More(); it.Next()) {
        if (it.Value().ShapeType() == TopAbs_SHELL) parts.push_back(it.Value());
      }
      std::stable_partition(parts.begin(), parts.end(), [&](const TopoDS_Shape& p) {
        return !outer.IsNull() && p.IsSame(outer);
      });
      std::vector<std::size_t> ids;
      for (const TopoDS_Shape& p : parts) ids.push_back(add_shell(p));
      solids.push_back(static_cast<double>(ids.size()));
      for (std::size_t i : ids) solids.push_back(static_cast<double>(i));
      ++nsolid;
    }
    for (TopExp_Explorer sx(s, TopAbs_SHELL, TopAbs_SOLID); sx.More(); sx.Next()) {
      add_shell(sx.Current());
    }
    std::vector<std::size_t> loose;
    for (TopExp_Explorer fx(s, TopAbs_FACE, TopAbs_SHELL); fx.More(); fx.Next()) {
      loose.push_back(face_index(fx.Current()));
    }

    rust::Vec<double> out;
    out.push_back(BREP_DESC_VERSION);
    out.push_back(verts.Extent());
    for (Standard_Integer i = 1; i <= verts.Extent(); ++i) {
      const TopoDS_Vertex& v = TopoDS::Vertex(verts(i));
      brep_put3(out, BRep_Tool::Pnt(v).XYZ());
      out.push_back(BRep_Tool::Tolerance(v));
    }
    out.push_back(edges.Extent());
    for (Standard_Integer i = 1; i <= edges.Extent(); ++i) {
      const TopoDS_Edge e = TopoDS::Edge(edges(i).Oriented(TopAbs_FORWARD));
      TopoDS_Vertex v0, v1;
      TopExp::Vertices(e, v0, v1);
      if (v0.IsNull() || v1.IsNull()) {
        brep_unsupported("an edge has no end vertices (an infinite edge)");
      }
      out.push_back(verts.FindIndex(v0) - 1);
      out.push_back(verts.FindIndex(v1) - 1);
      out.push_back(BRep_Tool::Tolerance(e));
      double f = 0.0, l = 0.0;
      if (BRep_Tool::Degenerated(e)) {
        BRep_Tool::Range(e, f, l);
        out.push_back(f);
        out.push_back(l);
        out.push_back(0.0);
        continue;
      }
      Handle(Geom_Curve) c = BRep_Tool::Curve(e, f, l);
      if (c.IsNull()) brep_unsupported("an edge has no 3D curve");
      out.push_back(f);
      out.push_back(l);
      brep_put_curve3(out, c, f, l);
    }
    out.push_back(static_cast<double>(faces.size()));
    for (const TopoDS_Face& f : faces) {
      if (f.Orientation() != TopAbs_FORWARD && f.Orientation() != TopAbs_REVERSED) {
        brep_unsupported("an internal / external face (it bounds no material)");
      }
      Handle(Geom_Surface) surf = BRep_Tool::Surface(f);
      if (surf.IsNull()) brep_unsupported("a face has no surface (a mesh-only face)");
      out.push_back(f.Orientation() == TopAbs_REVERSED ? 1.0 : 0.0);
      out.push_back(BRep_Tool::Tolerance(f));
      const bool preserved = brep_put_surface(out, surf, f);
      const TopoDS_Wire outer = BRepTools::OuterWire(f);
      std::vector<TopoDS_Wire> wires;
      for (TopExp_Explorer wx(f, TopAbs_WIRE); wx.More(); wx.Next()) {
        wires.push_back(TopoDS::Wire(wx.Current()));
      }
      std::stable_partition(wires.begin(), wires.end(), [&](const TopoDS_Wire& w) {
        return !outer.IsNull() && w.IsSame(outer);
      });
      out.push_back(static_cast<double>(wires.size()));
      for (const TopoDS_Wire& w : wires) {
        const std::vector<TopoDS_Edge> co = brep_wire_coedges(w, f);
        out.push_back(static_cast<double>(co.size()));
        for (const TopoDS_Edge& e : co) {
          if (e.Orientation() != TopAbs_FORWARD && e.Orientation() != TopAbs_REVERSED) {
            brep_unsupported("a face has an internal / external edge");
          }
          out.push_back(edges.FindIndex(e) - 1);
          out.push_back(e.Orientation() == TopAbs_REVERSED ? 1.0 : 0.0);
          double pf = 0.0, pl = 0.0;
          Handle(Geom2d_Curve) pc;
          if (preserved) pc = BRep_Tool::CurveOnSurface(e, f, pf, pl);
          if (pc.IsNull()) {
            out.push_back(0.0);
            continue;
          }
          out.push_back(1.0);
          out.push_back(pf);
          out.push_back(pl);
          brep_put_curve2(out, pc);
        }
      }
    }
    out.push_back(static_cast<double>(nshell));
    for (double v : shells) out.push_back(v);
    out.push_back(static_cast<double>(nsolid));
    for (double v : solids) out.push_back(v);
    out.push_back(static_cast<double>(loose.size()));
    for (std::size_t f : loose) out.push_back(static_cast<double>(f));
    return out;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT describe_brep: ") + e.GetMessageString());
  } catch (const std::exception&) {
    throw;
  } catch (...) {
    throw std::runtime_error("OCCT describe_brep: unknown C++ exception");
  }
}

std::size_t OcctCtx::brep_rebuild(rust::Slice<const double> data) {
  try {
    BrepReader r{data.data(), data.size()};
    if (r.next() != BREP_DESC_VERSION) {
      throw std::runtime_error("brep_rebuild: unknown record version");
    }
    BRep_Builder bb;
    const std::size_t nv = r.count();
    std::vector<TopoDS_Vertex> verts(nv);
    for (std::size_t i = 0; i < nv; ++i) {
      const gp_Pnt p(r.xyz());
      bb.MakeVertex(verts[i], p, r.next());
    }
    const std::size_t ne = r.count();
    std::vector<TopoDS_Edge> edges(ne);
    std::vector<double> etol(ne);
    for (std::size_t i = 0; i < ne; ++i) {
      const std::size_t a = r.index(nv), b = r.index(nv);
      etol[i] = r.next();
      const double t0 = r.next(), t1 = r.next();
      Handle(Geom_Curve) c = brep_read_curve3(r);
      if (c.IsNull()) {
        bb.MakeEdge(edges[i]);
        bb.Degenerated(edges[i], Standard_True);
      } else {
        bb.MakeEdge(edges[i], c, etol[i]);
      }
      bb.Add(edges[i], verts[a].Oriented(TopAbs_FORWARD));
      bb.Add(edges[i], verts[b].Oriented(TopAbs_REVERSED));
      if (!c.IsNull()) bb.Range(edges[i], t0, t1);
    }
    const std::size_t nf = r.count();
    std::vector<TopoDS_Face> faces(nf);
    for (std::size_t i = 0; i < nf; ++i) {
      const bool reversed = r.flag();
      const double tol = r.next();
      Handle(Geom_Surface) surf = brep_read_surface(r);
      TopoDS_Face f;
      bb.MakeFace(f, surf, tol);
      // Per edge of this face: its pcurve by face-relative orientation (FORWARD, REVERSED).
      using Pc = std::pair<Handle(Geom2d_Curve), std::array<double, 2>>;
      std::map<std::size_t, std::array<Pc, 2>> pcs;
      std::map<std::size_t, int> uses;
      bool missing = false;
      const std::size_t nl = r.count();
      for (std::size_t l = 0; l < nl; ++l) {
        TopoDS_Wire w;
        bb.MakeWire(w);
        const std::size_t nc = r.count();
        for (std::size_t c = 0; c < nc; ++c) {
          const std::size_t e = r.index(ne);
          const bool rel_rev = r.flag() != reversed;
          bb.Add(w, edges[e].Oriented(rel_rev ? TopAbs_REVERSED : TopAbs_FORWARD));
          ++uses[e];
          if (r.flag()) {
            const double p0 = r.next(), p1 = r.next();
            Handle(Geom2d_Curve) pc = brep_read_curve2(r);
            pcs[e][rel_rev ? 1 : 0] = Pc(pc, {p0, p1});
          } else {
            missing = true;
          }
        }
        w.Closed(BRep_Tool::IsClosed(w));
        bb.Add(f, w);
      }
      for (const auto& entry : pcs) {
        const std::size_t e = entry.first;
        const Pc& fw = entry.second[0];
        const Pc& rv = entry.second[1];
        if (!fw.first.IsNull() && !rv.first.IsNull()) {
          bb.UpdateEdge(edges[e], fw.first, rv.first, f, etol[e]);
        } else {
          bb.UpdateEdge(edges[e], fw.first.IsNull() ? rv.first : fw.first, f, etol[e]);
        }
        const std::array<double, 2>& range = fw.first.IsNull() ? rv.second : fw.second;
        bb.Range(edges[e], f, range[0], range[1]);
      }
      if (missing) {
        // The surface was re-parametrized: project the edges onto it again.
        ShapeFix_Edge fix;
        for (const auto& entry : uses) {
          if (pcs.count(entry.first) == 0) {
            fix.FixAddPCurve(edges[entry.first], f, entry.second >= 2, Precision::Confusion());
            BRepLib::SameParameter(edges[entry.first], Precision::Confusion());
          }
        }
      }
      faces[i] = TopoDS::Face(f.Oriented(reversed ? TopAbs_REVERSED : TopAbs_FORWARD));
    }
    const std::size_t nsh = r.count();
    std::vector<TopoDS_Shell> shells(nsh);
    for (std::size_t i = 0; i < nsh; ++i) {
      const bool closed = r.flag();
      bb.MakeShell(shells[i]);
      const std::size_t n = r.count();
      for (std::size_t k = 0; k < n; ++k) bb.Add(shells[i], faces[r.index(nf)]);
      shells[i].Closed(closed);
    }
    std::vector<bool> in_solid(nsh, false);
    const std::size_t nso = r.count();
    std::vector<TopoDS_Solid> solids(nso);
    for (std::size_t i = 0; i < nso; ++i) {
      bb.MakeSolid(solids[i]);
      const std::size_t n = r.count();
      for (std::size_t k = 0; k < n; ++k) {
        const std::size_t sh = r.index(nsh);
        in_solid[sh] = true;
        bb.Add(solids[i], shells[sh]);
      }
    }
    const std::size_t nloose = r.count();
    std::vector<TopoDS_Face> loose;
    for (std::size_t i = 0; i < nloose; ++i) loose.push_back(faces[r.index(nf)]);
    if (r.i != r.n) throw std::runtime_error("brep_rebuild: trailing data after the record");
    std::size_t free_shells = 0;
    for (bool b : in_solid) free_shells += b ? 0 : 1;
    if (nso == 1 && free_shells == 0 && loose.empty()) return push(solids[0]);
    TopoDS_Compound comp;
    bb.MakeCompound(comp);
    for (const TopoDS_Solid& so : solids) bb.Add(comp, so);
    for (std::size_t i = 0; i < nsh; ++i) {
      if (!in_solid[i]) bb.Add(comp, shells[i]);
    }
    for (const TopoDS_Face& f : loose) bb.Add(comp, f);
    return push(comp);
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT brep_rebuild: ") + e.GetMessageString());
  } catch (const std::exception&) {
    throw;
  } catch (...) {
    throw std::runtime_error("OCCT brep_rebuild: unknown C++ exception");
  }
}

bool OcctCtx::brep_check_valid(std::size_t h) {
  try {
    const TopoDS_Shape& s = at(h);
    if (s.IsNull()) throw std::runtime_error("brep_check_valid: the shape is null");
    BRepCheck_Analyzer analyzer(s);
    return analyzer.IsValid();
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT brep_check_valid: ") + e.GetMessageString());
  } catch (const std::exception&) {
    throw;
  } catch (...) {
    throw std::runtime_error("OCCT brep_check_valid: unknown C++ exception");
  }
}

RayCaster& OcctCtx::caster_of(const TopoDS_Shape& s) {
  const auto kept = std::find_if(ray_casters.begin(), ray_casters.end(),
                                 [&](const auto& caster) { return caster->casts_at(s); });
  if (kept != ray_casters.end()) {
    std::rotate(ray_casters.begin(), kept, kept + 1);
  } else {
    ray_casters.insert(ray_casters.begin(), std::make_shared<RayCaster>(s));
    if (ray_casters.size() > 4) {
      ray_casters.pop_back();
    }
  }
  return *ray_casters.front();
}

rust::Vec<double> OcctCtx::ray_hits(std::size_t h, rust::Slice<const double> rays) {
  try {
    if (rays.size() % 6 != 0) {
      throw std::runtime_error("ray_hits: six numbers per ray");
    }
    const TopoDS_Shape& s = at(h);
    if (s.IsNull()) {
      throw std::runtime_error("ray_hits: the shape is null");
    }
    RayCaster& caster = caster_of(s);
    rust::Vec<double> out;
    for (std::size_t i = 0; i < rays.size(); i += 6) {
      const gp_Vec d(rays[i + 3], rays[i + 4], rays[i + 5]);
      bool finite = true;
      for (std::size_t k = 0; k < 6; ++k) {
        finite = finite && std::isfinite(rays[i + k]);
      }
      if (!finite || d.Magnitude() < 1e-12) {
        throw std::runtime_error("ray_hits: a ray needs a finite origin and direction");
      }
      const gp_Lin line(gp_Pnt(rays[i], rays[i + 1], rays[i + 2]), gp_Dir(d));
      const std::vector<double> crossings = caster.crossings(line);
      out.push_back(static_cast<double>(crossings.size()));
      for (double t : crossings) {
        out.push_back(t);
      }
    }
    return out;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT ray_hits: ") + e.GetMessageString());
  } catch (const std::exception&) {
    throw;
  } catch (...) {
    throw std::runtime_error("OCCT ray_hits: unknown C++ exception");
  }
}

// Per curve: [kind (0 line, 1 circle, 2 other), for a circle cx cy cz r, the point count n,
// then n points (x y z)]. A line is its two end points; every other curve is sampled within
// 1e-4 mm of its chord (at least 17, at most 4001 points).
rust::Vec<double> OcctCtx::section_curves(std::size_t h, std::uint8_t axis, double offset) {
  try {
    if (axis > 2 || !std::isfinite(offset)) {
      throw std::runtime_error("section_curves: axis 0..2 and a finite offset");
    }
    const TopoDS_Shape& s = at(h);
    if (s.IsNull()) {
      throw std::runtime_error("section_curves: the shape is null");
    }
    const gp_Pnt o(axis == 0 ? offset : 0.0, axis == 1 ? offset : 0.0, axis == 2 ? offset : 0.0);
    const gp_Dir n(axis == 0 ? 1.0 : 0.0, axis == 1 ? 1.0 : 0.0, axis == 2 ? 1.0 : 0.0);
    BRepAlgoAPI_Section sec(s, gp_Pln(o, n), Standard_False);
    sec.Approximation(Standard_True);
    sec.SetRunParallel(Standard_False);
    sec.SetNonDestructive(Standard_True);
    sec.Build();
    if (!sec.IsDone()) {
      throw std::runtime_error("section_curves: the section failed");
    }
    TopTools_IndexedMapOfShape edges;
    TopExp::MapShapes(sec.Shape(), TopAbs_EDGE, edges);
    rust::Vec<double> out;
    for (Standard_Integer i = 1; i <= edges.Extent(); ++i) {
      const TopoDS_Edge& e = TopoDS::Edge(edges(i));
      if (BRep_Tool::Degenerated(e)) {
        continue;
      }
      BRepAdaptor_Curve c(e);
      const double a = c.FirstParameter(), b = c.LastParameter();
      std::vector<gp_Pnt> pts;
      if (c.GetType() == GeomAbs_Line) {
        out.push_back(0.0);
        pts = {c.Value(a), c.Value(b)};
      } else {
        if (c.GetType() == GeomAbs_Circle) {
          const gp_Circ ci = c.Circle();
          out.push_back(1.0);
          out.push_back(ci.Location().X());
          out.push_back(ci.Location().Y());
          out.push_back(ci.Location().Z());
          out.push_back(ci.Radius());
        } else {
          out.push_back(2.0);
        }
        GCPnts_QuasiUniformDeflection q(c, 1e-4, a, b);
        if (q.IsDone() && q.NbPoints() >= 17 && q.NbPoints() <= 4001) {
          for (Standard_Integer k = 1; k <= q.NbPoints(); ++k) {
            pts.push_back(q.Value(k));
          }
        } else {
          const int m = (q.IsDone() && q.NbPoints() > 4001) ? 4001 : 17;
          for (int k = 0; k < m; ++k) {
            pts.push_back(c.Value(a + (b - a) * k / (m - 1)));
          }
        }
      }
      out.push_back(static_cast<double>(pts.size()));
      for (const gp_Pnt& p : pts) {
        out.push_back(p.X());
        out.push_back(p.Y());
        out.push_back(p.Z());
      }
    }
    return out;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT section_curves: ") + e.GetMessageString());
  } catch (const std::exception&) {
    throw;
  } catch (...) {
    throw std::runtime_error("OCCT section_curves: unknown C++ exception");
  }
}

// A reader's input from bytes in memory.
static std::istringstream stream_of(rust::Slice<const std::uint8_t> bytes) {
  return std::istringstream(
      std::string(reinterpret_cast<const char*>(bytes.data()), bytes.size()));
}

// Everything in a STEP file whose bytes are `bytes` (`path` only names it): the bytes the caller
// hashed are the ones the kernel reads, whatever happens to the file meanwhile. This reader
// follows no reference to another file. Throws on a malformed file and on one without a shape,
// never returns a half or null one. Who takes only the solids of it gives `left_out`: a body that the
// file calls a solid and that is none is then an error too (E0448), and `left_out` receives the products
// with surfaces beside the solids. The caller holds `exchange_mutex`.
static TopoDS_Shape read_step(rust::Str path, rust::Slice<const std::uint8_t> bytes,
                              rust::Vec<rust::String>* left_out = nullptr) {
  std::istringstream input = stream_of(bytes);
  STEPControl_Reader reader;
  if (reader.ReadStream(to_std(path).c_str(), input) != IFSelect_RetDone) {
    throw std::runtime_error("STEP read failed (file missing or malformed)");
  }
  check_step_instance_tree(reader.Model());
  // TransferRoots returns the number of transferred roots; zero means no solid.
  if (reader.TransferRoots() < 1) {
    throw std::runtime_error("STEP transfer produced no solid");
  }
  TopoDS_Shape shape = reader.OneShape();
  if (shape.IsNull()) {
    throw std::runtime_error("STEP read produced a null shape");
  }
  Facets facets;
  const TopoDS_Shape made = facets.of(shape);
  if (left_out != nullptr) {
    require_solids(shape, facets, reader, "E0448: ");
    for (const std::string& name : products_with_surfaces(shape, reader)) {
      left_out->push_back(rust::String::lossy(name));
    }
  }
  require_bodies(shape, facets, reader, "");
  return made;
}

std::size_t OcctCtx::import_step(rust::Str path, rust::Slice<const std::uint8_t> bytes) {
  try {
    std::lock_guard<std::mutex> exchange_guard(exchange_mutex());
    const TopoDS_Shape shape = read_step(path, bytes);
    if (!TopExp_Explorer(shape, TopAbs_FACE).More()) {
      throw std::runtime_error("the STEP file holds no solid and no face");
    }
    return push(shape);
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT STEP import: ") +
                             e.GetMessageString());
  } catch (const std::exception&) {
    throw; // already a std::runtime_error with a clear message
  } catch (...) {
    throw std::runtime_error("OCCT STEP import: unknown C++ exception");
  }
}

// `import_geometry x "f.stp#name";`: the FIRST label of the file's assembly tree (free
// shapes in order, then depth first) whose instance name or product name is exactly
// `name`, with everything under it at its accumulated place in the file — a sub-assembly
// of a supplier's or a customer's STEP without the rest of it. Null when none matches.
static TopoDS_Shape find_step_product(const Handle(XCAFDoc_ShapeTool)& shapes,
                                      const std::string& want) {
  auto name_of = [](const TDF_Label& l) {
    Handle(TDataStd_Name) n;
    if (!l.FindAttribute(TDataStd_Name::GetID(), n)) {
      return std::string();
    }
    return std::string(TCollection_AsciiString(n->Get()).ToCString());
  };
  TopoDS_Shape found;
  XcafWalkBounds bounds;
  // The assemblies whose whole sub-tree was searched without a match: at their next
  // instance only the instance's own name is compared (the sub-tree is the same), so a
  // product instanced again and again is searched once — never 2^depth times. (Asked
  // for membership only, never iterated: the search order stays the tree's.)
  TDF_LabelMap searched;
  std::function<bool(const TDF_Label&, const TopLoc_Location&, int)> walk =
      [&](const TDF_Label& lab, const TopLoc_Location& loc, int depth) -> bool {
    bounds.step(depth);
    TDF_Label ref = lab;
    TopLoc_Location here = loc;
    if (shapes->IsReference(lab)) {
      shapes->GetReferredShape(lab, ref);
      here = loc * shapes->GetLocation(lab);
    }
    if (name_of(lab) == want || name_of(ref) == want) {
      TopoDS_Shape s = shapes->GetShape(ref);
      if (!s.IsNull()) {
        found = s.Moved(here);
        return true;
      }
    }
    if (shapes->IsAssembly(ref) && !searched.Contains(ref)) {
      TDF_LabelSequence children;
      shapes->GetComponents(ref, children);
      for (Standard_Integer i = 1; i <= children.Length(); ++i) {
        if (walk(children(i), here, depth + 1)) {
          return true;
        }
      }
      searched.Add(ref);
    }
    return false;
  };
  TDF_LabelSequence roots;
  shapes->GetFreeShapes(roots);
  for (Standard_Integer i = 1; i <= roots.Length() && found.IsNull(); ++i) {
    walk(roots(i), TopLoc_Location(), 0);
  }
  return found;
}

// One transfer of the STEP file, then `product` pushed into the arena and, when
// `other_bytes` / `other_lens` are given, each product of `others` collected from the SAME
// document as exact B-rep bytes (see `import_step_product_with` in shim.h).
static ImportResult import_step_products(OcctCtx& ctx, rust::Str path, rust::Str product,
                                         rust::Slice<const std::uint8_t> snapshot,
                                         const std::vector<std::string>& others,
                                         bool& reusable, rust::Vec<std::uint8_t>* other_bytes,
                                         rust::Vec<std::uint64_t>* other_lens) {
  try {
    const std::string p = to_std(path);
    const std::string want = to_std(product);
    std::string hash;
    reusable = false;
    std::lock_guard<std::mutex> exchange_guard(exchange_mutex());
    // Closed when this scope ends, however it ends (`XcafDocument`).
    XcafDocument xcaf;
    const Handle(TDocStd_Document)& doc = xcaf.get();
    STEPCAFControl_Reader reader;
    reader.SetNameMode(Standard_True);
    if (!snapshot.empty()) {
      // Read the same byte snapshot that names the cache entry. If the file
      // references other files, use the normal path reader so OCCT resolves
      // those references as usual and never cache the result.
      std::istringstream input = stream_of(snapshot);
      if (reader.ReadStream(p.c_str(), input) == IFSelect_RetDone) {
        STEPConstruct_ExternRefs refs(reader.Reader().WS());
        refs.LoadExternRefs();
        reusable = refs.NbExternRefs() == 0;
      }
    }
    if (!reusable) {
      hash = hash_file_bytes(p);
      if (reader.ReadFile(p.c_str()) != IFSelect_RetDone) {
        throw std::runtime_error("STEP read failed (file missing or malformed)");
      }
    }
    check_step_instance_tree(reader.Reader().Model());
    if (!reader.Transfer(doc)) {
      throw std::runtime_error("STEP transfer failed");
    }
    Handle(XCAFDoc_ShapeTool) shapes = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
    TopoDS_Shape found = find_step_product(shapes, want);
    if (found.IsNull()) {
      throw std::runtime_error("no product named `" + want + "` in the STEP file");
    }
    if (!TopExp_Explorer(found, TopAbs_SOLID).More()) {
      throw std::runtime_error("the product `" + want + "` holds no solid");
    }
    Facets facets;
    const TopoDS_Shape read = found;
    found = facets.of(read);
    require_solids(read, facets, reader.Reader(), "");
    // The persistent B-rep representation omits triangulations. Preserve any
    // tessellation supplied by the STEP file by leaving its product uncached.
    const bool file_reusable = reusable && reader.ExternFiles().IsEmpty();
    reusable = file_reusable && !carries_mesh(found);
    if (other_bytes != nullptr && other_lens != nullptr) {
      for (const std::string& other : others) {
        std::uint64_t len = UINT64_MAX;
        // Each other product exactly as its own import reads it (the same walk over the
        // same document), kept only when that import would cache it and it reads back
        // exactly. Any failure leaves it to its own import, which reports it.
        try {
          TopoDS_Shape o;
          if (file_reusable) {
            const TopoDS_Shape other_read = find_step_product(shapes, other);
            o = facets.of(other_read);
            require_solids(other_read, facets, reader.Reader(), "");
          }
          if (!o.IsNull() && TopExp_Explorer(o, TopAbs_SOLID).More() &&
              !carries_mesh(o)) {
            const std::string bytes = exact_brep_write(o);
            TopoDS_Shape back;
            if (exact_brep_read(bytes, back) && exact_brep_write(back) == bytes) {
              append(*other_bytes, bytes);
              len = bytes.size();
            }
          }
        } catch (const Standard_Failure&) {
          len = UINT64_MAX;
        } catch (const std::exception&) {
          len = UINT64_MAX;
        }
        other_lens->push_back(len);
      }
    }
    ImportResult r;
    r.handle = ctx.push(found);
    r.hash = rust::String(hash);
    return r;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT STEP import: ") + e.GetMessageString());
  } catch (const std::exception&) {
    throw;
  } catch (...) {
    throw std::runtime_error("OCCT STEP import: unknown C++ exception");
  }
}

ImportResult import_step_product(OcctCtx& ctx, rust::Str path, rust::Str product,
                                 rust::Slice<const std::uint8_t> snapshot, bool& reusable) {
  return import_step_products(ctx, path, product, snapshot, {}, reusable, nullptr, nullptr);
}

ImportResult import_step_product_with(OcctCtx& ctx, rust::Str path, rust::Str product,
                                      rust::Slice<const std::uint8_t> snapshot,
                                      rust::Slice<const rust::String> others, bool& reusable,
                                      rust::Vec<std::uint8_t>& other_bytes,
                                      rust::Vec<std::uint64_t>& other_lens) {
  std::vector<std::string> names;
  names.reserve(others.size());
  for (const rust::String& o : others) {
    names.emplace_back(o.data(), o.size());
  }
  return import_step_products(ctx, path, product, snapshot, names, reusable, &other_bytes,
                              &other_lens);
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
    // (This reader opens the file itself, so the hash is only its when the file stayed.)
    if (hash_file_bytes(p) != hash) {
      throw std::runtime_error("the STL file changed while it was read");
    }
    ImportResult r;
    r.handle = ctx.push(shape);
    r.hash = rust::String(hash);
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

// Collect every `TopAbs_SOLID` sub-shape of `shape` into a flat vector — the shared
// explode helper for the multi-body assembly import (assembly-motion inference M0). A STEP
// `OneShape` is typically a `TopoDS_Compound` of the file's solids; a single-solid file may
// hand back the solid directly (no explorer hit for a bare `TopAbs_SOLID` root), so the
// fallback pushes the shape itself when it IS a solid. Mirrors the empty-shape fallback the
// shaded-render solid collection uses (shim.cpp render loop). Order here is raw `TopExp`;
// the caller CANONICALIZES it (never trusting kernel order).
static std::vector<TopoDS_Shape> explode_solids(const TopoDS_Shape& shape) {
  std::vector<TopoDS_Shape> solids;
  for (TopExp_Explorer ex(shape, TopAbs_SOLID); ex.More(); ex.Next()) {
    solids.push_back(ex.Current());
  }
  if (solids.empty() && shape.ShapeType() == TopAbs_SOLID) {
    solids.push_back(shape);
  }
  return solids;
}

// A canonical sort/dedup key for one exploded assembly member: its centroid (mm) and
// volume (mm^3). Two members are canonically INDISTINGUISHABLE when BOTH the centroid (all
// three axes) AND the volume agree within tolerance — genuine symmetric twins the sort
// cannot deterministically order (the E0466 ambiguity case).
struct SolidKey {
  std::size_t orig;  // original explode index, so a sorted key pairs back to its shape
  double cx, cy, cz; // centroid
  double vol;        // volume (the tie-break after centroid)
};

// A strict canonical ordering by centroid (z, then y, then x), with volume as the final
// tie-break — mirroring datum-core's §3 discipline. Returns true if `a` sorts BEFORE `b`.
static bool solid_before(const SolidKey& a, const SolidKey& b) {
  if (a.cz != b.cz) return a.cz < b.cz;
  if (a.cy != b.cy) return a.cy < b.cy;
  if (a.cx != b.cx) return a.cx < b.cx;
  return a.vol < b.vol;
}

// Whether two members share an equal canonical key WITHIN TOLERANCE (symmetric twins): the
// centroids coincide on all three axes AND the volumes match. Absolute 1e-6 mm on each
// centroid axis (well above STEP round-trip jitter, far below a real offset) and a relative
// 1e-6 band on volume: robust to the tiny FP noise a STEP re-export introduces while still
// catching genuine twins.
static bool solid_key_equal(const SolidKey& a, const SolidKey& b) {
  const double ctol = 1e-6;
  const double vtol = 1e-6 * std::max(std::fabs(a.vol), std::fabs(b.vol));
  return std::fabs(a.cx - b.cx) <= ctol && std::fabs(a.cy - b.cy) <= ctol &&
         std::fabs(a.cz - b.cz) <= ctol && std::fabs(a.vol - b.vol) <= vtol;
}

rust::Vec<std::size_t> OcctCtx::import_assembly(rust::Str path,
                                                rust::Slice<const std::uint8_t> bytes,
                                                rust::Vec<rust::String>& left_out) {
  try {
    std::lock_guard<std::mutex> exchange_guard(exchange_mutex());
    const TopoDS_Shape shape = read_step(path, bytes, &left_out);
    // EXPLODE into distinct solids. Zero separable solids (a surface/shell-only STEP, or a
    // mesh) is E0448 — nothing to split into assembly members.
    std::vector<TopoDS_Shape> solids = explode_solids(shape);
    if (solids.empty()) {
      throw std::runtime_error(
          "E0448: the imported STEP has no separable solids to explode into distinct "
          "assembly members");
    }
    // Compute the canonical sort/dedup key (centroid + volume) for each solid. By the kernel's
    // fixed rule still: a key is only compared with those of its siblings, and where they stand
    // level (the gears of a chain) its last digits decide which member comes first. Other digits
    // would renumber the members of an assembly that is already in use.
    std::vector<SolidKey> keys;
    keys.reserve(solids.size());
    std::vector<TopoDS_Shape> shapes_by_key;
    shapes_by_key.reserve(solids.size());
    for (const TopoDS_Shape& s : solids) {
      GProp_GProps props;
      BRepGProp::VolumeProperties(s, props);
      const gp_Pnt c = props.CentreOfMass();
      const double vol = props.Mass();
      SolidKey k;
      // Pair the key with its shape by parallel index so the sort reorders both together.
      k.orig = shapes_by_key.size();
      k.cx = c.X();
      k.cy = c.Y();
      k.cz = c.Z();
      k.vol = vol;
      shapes_by_key.push_back(s);
      keys.push_back(k);
    }
    // Sort by the canonical key (stable strict order); the paired shape follows via the
    // key's recorded original index.
    std::stable_sort(keys.begin(), keys.end(), solid_before);
    // AMBIGUITY (E0466): any adjacent pair in canonical order whose keys agree within
    // tolerance (symmetric twins) cannot be deterministically ordered — refuse rather than
    // pick arbitrarily. Indistinguishable members are adjacent after the sort, so an
    // adjacent scan suffices.
    for (std::size_t i = 1; i < keys.size(); ++i) {
      if (solid_key_equal(keys[i - 1], keys[i])) {
        throw std::runtime_error(
            "E0466: the imported assembly has two members with an equal canonical key "
            "(centroid and volume) — symmetric twins that cannot be deterministically "
            "ordered into distinct members");
      }
    }
    // Push each solid into the arena in canonical order, collecting the handles.
    rust::Vec<std::size_t> handles;
    for (const SolidKey& k : keys) {
      const std::size_t h = push(shapes_by_key[k.orig]);
      handles.push_back(h);
    }
    return handles;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT STEP assembly import: ") +
                             e.GetMessageString());
  } catch (const std::exception&) {
    throw; // already a std::runtime_error with a clear (possibly E-code-tagged) message
  } catch (...) {
    throw std::runtime_error("OCCT STEP assembly import: unknown C++ exception");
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
  double cx, cy, cz;             // centroid, the canonical tie-break key
  double adx, ady, adz;          // mate AXIS unit direction (assembly-motion M1)
  double apx, apy, apz;          // a point ON the mate axis line
};

// Two centroids no further apart than this along an axis (mm) stand level on it: a measured one is
// off by its last digits, which differ from part to part, and an imported one by what the file was
// rounded to.
static constexpr double MATE_LEVEL = 1e-4;

// Keeps those of `tied` that come first in the canonical order of their centroids (z, then y, then
// x), mirroring datum-core's §3 face tie-break: of the lowest ones those with the least y, of these
// the ones with the least x. Each step keeps all that stand level with the least, so that the last
// digits never choose. At least one is left; more than one stand at the SAME place, a genuine,
// unbreakable ambiguity (E0451).
static void keep_canonical_first(std::vector<MateCandidate>& tied) {
  for (double MateCandidate::* const axis :
       {&MateCandidate::cz, &MateCandidate::cy, &MateCandidate::cx}) {
    double least = std::numeric_limits<double>::infinity();
    for (const MateCandidate& c : tied) {
      least = std::min(least, c.*axis);
    }
    tied.erase(std::remove_if(tied.begin(), tied.end(),
                              [&](const MateCandidate& c) { return c.*axis > least + MATE_LEVEL; }),
               tied.end());
  }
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
    // feature), breaking a tie within ε of it by the canonical centroid key — never TopExp
    // order. A second one at the same place is an AMBIGUOUS mate (E0451).
    std::vector<MateCandidate> candidates;
    for (TopExp_Explorer ex(solid, TopAbs_FACE); ex.More(); ex.Next()) {
      const TopoDS_Face face = TopoDS::Face(ex.Current());
      BRepAdaptor_Surface surf(face);
      const GeomAbs_SurfaceType st = surf.GetType();
      if (st != (mate_code == 2 ? GeomAbs_Plane : GeomAbs_Cylinder)) {
        continue;
      }
      const MassProperties measured = area_properties(face);
      const double area = measured.mass.value;
      const gp_XYZ& c = measured.centre;
      if ((mate_code == 0 || mate_code == 1) && st == GeomAbs_Cylinder) {
        const gp_Cylinder cyl = surf.Cylinder();
        const double diameter = 2.0 * cyl.Radius();
        // The cylinder's axial extent (depth) from the face's parametric V-range.
        const double depth = std::fabs(surf.LastVParameter() - surf.FirstVParameter());
        // The mate AXIS (assembly-motion M1): the cylinder's `gp_Ax1` — a unit direction
        // plus a point on the line. UNORIENTED (the kernel's convention); the sign is
        // canonicalized from geometry downstream, never trusted here.
        const gp_Ax1 axis = cyl.Axis();
        const gp_Dir ad = axis.Direction();
        const gp_Pnt ap = axis.Location();
        // Outer vs bore: a cylindrical face's surface normal points OUTWARD from the
        // material on an outer boss and INWARD on a bore. Use the face orientation: a
        // FORWARD cylinder is convex/outer, a REVERSED one is concave/inner. (We keep
        // BOTH and let the area+orientation filter below select.)
        const bool is_outer = (face.Orientation() == TopAbs_FORWARD);
        const bool want_outer = (mate_code == 0);
        if (is_outer == want_outer) {
          candidates.push_back({diameter, depth, area, c.X(), c.Y(), c.Z(),
                                ad.X(), ad.Y(), ad.Z(), ap.X(), ap.Y(), ap.Z()});
        }
      } else if (mate_code == 2 && st == GeomAbs_Plane) {
        // A planar seating face: its characteristic "diameter" is the inscribed-circle
        // diameter of its bbox footprint (the smaller of its two in-plane extents),
        // measured from the face's UV parameter range.
        const double du = std::fabs(surf.LastUParameter() - surf.FirstUParameter());
        const double dv = std::fabs(surf.LastVParameter() - surf.FirstVParameter());
        const double diameter = std::min(du, dv);
        // The mate AXIS of a planar seating face is its NORMAL (the insertion direction is
        // perpendicular to the seat), through the plane's location point.
        const gp_Pln pln = surf.Plane();
        const gp_Ax1 axis = pln.Axis();
        const gp_Dir ad = axis.Direction();
        const gp_Pnt ap = axis.Location();
        candidates.push_back({diameter, 0.0, area, c.X(), c.Y(), c.Z(),
                              ad.X(), ad.Y(), ad.Z(), ap.X(), ap.Y(), ap.Z()});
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
    candidates.erase(
        std::remove_if(candidates.begin(), candidates.end(),
                       [&](const MateCandidate& c) { return max_area - c.area > eps; }),
        candidates.end());
    keep_canonical_first(candidates);
    // AMBIGUITY (E0451): another candidate as dominant at the same place — an unbreakable tie, so
    // we cannot deterministically name one over the other. Distinct competitors (another centroid)
    // are resolved by the canonical tie-break above, never a silent jitter-dependent pick.
    if (candidates.size() > 1) {
      throw std::runtime_error(
          "E0451: the mate feature is ambiguous — two equally-dominant features at the "
          "same location (the part has no single distinguishable mating envelope)");
    }
    const MateCandidate& best = candidates.front();
    MateResult r;
    r.diameter = best.diameter;
    r.depth = best.depth;
    r.axis_dir_x = best.adx;
    r.axis_dir_y = best.ady;
    r.axis_dir_z = best.adz;
    r.axis_loc_x = best.apx;
    r.axis_loc_y = best.apy;
    r.axis_loc_z = best.apz;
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

BBoxResult measure_bbox(OcctCtx& ctx, std::size_t h) {
  try {
    const TopoDS_Shape& shape = ctx.at(h);
    if (shape.IsNull()) {
      throw std::runtime_error("measure_bbox: shape is null");
    }
    Bnd_Box box;
    // Use the EXACT geometry (useTriangulation = false), NOT any cached triangulation —
    // exactly like `bounding_extent`: a shaded render leaves a coarse mesh on the shared
    // B-rep that would inflate a triangulation-based box. A mesh-only shape (an imported
    // STL has no analytic surfaces) yields a void exact box; fall back to the
    // triangulation there so STL still measures.
    add_box(shape, box, Standard_False);
    if (box.IsVoid()) {
      add_box(shape, box, Standard_True);
    }
    if (box.IsVoid()) {
      throw std::runtime_error("measure_bbox: the shape has an empty bounding box");
    }
    Standard_Real xmin, ymin, zmin, xmax, ymax, zmax;
    box.Get(xmin, ymin, zmin, xmax, ymax, zmax);
    if (!std::isfinite(xmin) || !std::isfinite(ymin) || !std::isfinite(zmin) ||
        !std::isfinite(xmax) || !std::isfinite(ymax) || !std::isfinite(zmax)) {
      throw std::runtime_error("measure_bbox: measured a non-finite corner");
    }
    BBoxResult r;
    r.min_x = xmin;
    r.min_y = ymin;
    r.min_z = zmin;
    r.max_x = xmax;
    r.max_y = ymax;
    r.max_z = zmax;
    return r;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT measure_bbox: ") +
                             e.GetMessageString());
  } catch (const std::exception& e) {
    // Preserve measure_bbox's own validation messages (a std::runtime_error is not a
    // Standard_Failure, so without this it would be masked as "unknown").
    throw std::runtime_error(std::string("measure_bbox: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT measure_bbox: unknown C++ exception");
  }
}

BBoxResult measure_bbox_tight(OcctCtx& ctx, std::size_t h) {
  try {
    const TopoDS_Shape& shape = ctx.at(h);
    if (shape.IsNull()) {
      throw std::runtime_error("measure_bbox_tight: shape is null");
    }
    Bnd_Box box;
    // The OPTIMAL box of the EXACT geometry (useTriangulation = false, so a mesh cached by
    // a shaded render never leaks in) with NO tolerance inflation (useShapeTolerance =
    // false): planar faces are boxed by their edges, curved ones by an extremum search on
    // the surface — not by B-spline poles / UV rectangles as BRepBndLib::Add does. OCCT's
    // search is deterministic (fixed-seed). A mesh-only shape (an imported STL) has no
    // exact geometry -> a void box -> fall back to its triangulation, like measure_bbox.
    BRepBndLib::AddOptimal(shape, box, Standard_False, Standard_False);
    if (box.IsVoid()) {
      add_box(shape, box, Standard_True);
    }
    if (box.IsVoid()) {
      throw std::runtime_error("measure_bbox_tight: the shape has an empty bounding box");
    }
    Standard_Real xmin, ymin, zmin, xmax, ymax, zmax;
    box.Get(xmin, ymin, zmin, xmax, ymax, zmax);
    if (!std::isfinite(xmin) || !std::isfinite(ymin) || !std::isfinite(zmin) ||
        !std::isfinite(xmax) || !std::isfinite(ymax) || !std::isfinite(zmax)) {
      throw std::runtime_error("measure_bbox_tight: measured a non-finite corner");
    }
    BBoxResult r;
    r.min_x = xmin;
    r.min_y = ymin;
    r.min_z = zmin;
    r.max_x = xmax;
    r.max_y = ymax;
    r.max_z = zmax;
    return r;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT measure_bbox_tight: ") +
                             e.GetMessageString());
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("measure_bbox_tight: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT measure_bbox_tight: unknown C++ exception");
  }
}

// A centroid that may be off by more than this (mm) is none.
static constexpr double CENTROID_ERROR = 1e-4;

CentroidResult centroid(OcctCtx& ctx, std::size_t h) {
  try {
    const TopoDS_Shape& shape = ctx.at(h);
    if (shape.IsNull()) {
      throw std::runtime_error("centroid: shape is null");
    }
    // The TRUE volumetric center of mass, over the closed surface `volume` measures, so the
    // motion-inference axis sign is pinned from the real centroid, NOT the AABB midpoint.
    const MassProperties measured = volume_properties(shape);
    if (measured.mass.value <= 0.0) {
      throw std::runtime_error("centroid: the shape has no measurable volume");
    }
    if (has_open_surface(shape)) {
      throw std::runtime_error("centroid: an open surface encloses nothing that has a middle");
    }
    if (!(measured.centre_error <= CENTROID_ERROR)) {
      throw std::runtime_error("centroid: it could not be measured closely enough");
    }
    const gp_XYZ& c = measured.centre;
    CentroidResult r;
    r.x = c.X();
    r.y = c.Y();
    r.z = c.Z();
    return r;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT centroid: ") + e.GetMessageString());
  } catch (const std::exception& e) {
    // Preserve centroid's own validation messages (a std::runtime_error is not a
    // Standard_Failure, so without this it would be masked as "unknown").
    throw std::runtime_error(std::string("centroid: ") + e.what());
  } catch (...) {
    throw std::runtime_error("OCCT centroid: unknown C++ exception");
  }
}

// PIN a STEP file's FILE_NAME header (name / time stamp / author / organisation /
// originating system / authorisation) so the bytes depend only on the model: OCCT
// otherwise stamps the wall-clock time, and two exports of the same shape differ.
// Shared by the part export (`write_step`) and the assembly export.
static void pin_step_header(const Handle(StepData_StepModel)& model, const std::string& name) {
  if (model.IsNull()) {
    return;
  }
  APIHeaderSection_MakeHeader header(model);
  header.SetName(new TCollection_HAsciiString(name.c_str()));
  header.SetTimeStamp(new TCollection_HAsciiString("1970-01-01T00:00:00"));
  header.SetAuthorValue(1, new TCollection_HAsciiString("datum"));
  header.SetOrganizationValue(1, new TCollection_HAsciiString("datum"));
  header.SetOriginatingSystem(new TCollection_HAsciiString("datum cad"));
  header.SetAuthorisation(new TCollection_HAsciiString(""));
}

// The FILE_NAME `name` for a part export: the output's base file name (what the
// slot names), so the same `-o` always writes the same header.
static std::string step_file_base_name(const std::string& path) {
  const std::size_t slash = path.find_last_of("/\\");
  return slash == std::string::npos ? path : path.substr(slash + 1);
}

// Name every PRODUCT of a part export after the file (its stem). OCCT's default
// product name, `Open CASCADE STEP translator 7.9 <n>`, carries a PROCESS-GLOBAL
// counter, so the second export in one process wrote different bytes.
static void name_step_products(const Handle(StepData_StepModel)& model, const std::string& name) {
  if (model.IsNull()) {
    return;
  }
  const Standard_Integer n = model->NbEntities();
  for (Standard_Integer i = 1; i <= n; ++i) {
    Handle(StepBasic_Product) product = Handle(StepBasic_Product)::DownCast(model->Value(i));
    if (product.IsNull()) {
      continue;
    }
    product->SetId(new TCollection_HAsciiString(name.c_str()));
    product->SetName(new TCollection_HAsciiString(name.c_str()));
  }
  // A multi-solid shape is written as an assembly whose NEXT_ASSEMBLY_USAGE_OCCURRENCE ids
  // come from a PROCESS-GLOBAL counter too (the second export in one process wrote
  // '4','5','6' where the first wrote '1','2','3'): number them 1..n in model order.
  Standard_Integer nauo = 0;
  for (Standard_Integer i = 1; i <= n; ++i) {
    Handle(StepRepr_NextAssemblyUsageOccurrence) occ =
        Handle(StepRepr_NextAssemblyUsageOccurrence)::DownCast(model->Value(i));
    if (!occ.IsNull()) {
      occ->SetId(new TCollection_HAsciiString(++nauo));
    }
  }
}

// The NEXT_ASSEMBLY_USAGE_OCCURRENCE ids of an XCAF-written assembly (the named and the
// assembled STEP) come from a PROCESS-GLOBAL counter (`STEPConstruct_Assembly`): the second
// file written in one process (`datum export` writes every part in one) numbered its links
// '5'..'8' where a fresh process — a separate `datum build -o` — writes '1'..'4'. Shift them
// back so this file's first link is '1', keeping their order: the bytes a fresh process
// writes, whatever was written before.
static void renumber_assembly_links(const Handle(StepData_StepModel)& model) {
  if (model.IsNull()) {
    return;
  }
  std::vector<std::pair<Standard_Integer, Handle(StepRepr_NextAssemblyUsageOccurrence)>> links;
  Standard_Integer lowest = 0;
  const Standard_Integer n = model->NbEntities();
  for (Standard_Integer i = 1; i <= n; ++i) {
    Handle(StepRepr_NextAssemblyUsageOccurrence) occ =
        Handle(StepRepr_NextAssemblyUsageOccurrence)::DownCast(model->Value(i));
    if (occ.IsNull() || occ->Id().IsNull() || !occ->Id()->IsIntegerValue()) {
      continue;
    }
    const Standard_Integer id = occ->Id()->IntegerValue();
    lowest = links.empty() ? id : std::min(lowest, id);
    links.emplace_back(id, occ);
  }
  for (auto& link : links) {
    link.second->SetId(new TCollection_HAsciiString(link.first - lowest + 1));
  }
}

// The first few distinct failures the STEP writer recorded on its last run, as
// " (Entity: message; …)" — empty when it recorded none.
static std::string step_write_failures(STEPControl_Writer& writer) {
  std::vector<std::string> seen;
  Interface_CheckIterator ci = writer.WS()->LastRunCheckList();
  for (ci.Start(); ci.More() && seen.size() < 3; ci.Next()) {
    const Handle(Interface_Check)& ch = ci.Value();
    for (Standard_Integer i = 1; i <= ch->NbFails() && seen.size() < 3; ++i) {
      const std::string what =
          std::string(ch->Entity().IsNull() ? "?" : ch->Entity()->DynamicType()->Name()) +
          ": " + ch->CFail(i);
      if (std::find(seen.begin(), seen.end(), what) == seen.end()) {
        seen.push_back(what);
      }
    }
  }
  if (seen.empty()) {
    return std::string();
  }
  std::string out = " (";
  for (std::size_t i = 0; i < seen.size(); ++i) {
    out += (i ? "; " : "") + seen[i];
  }
  return out + ")";
}

// ---- STEP instancing: congruent solids written ONCE -----------------------------------
//
// Every `move` / pattern copy is a private deep copy (its own TShape), so a union of 32
// identical links wrote 32 full B-reps. Before a multi-member shape is written, each
// member (a non-compound leaf of its compound tree) that is a RIGID copy of an earlier one
// is replaced by that earlier member's shape, MOVED by the transform: the STEP writer then
// writes the geometry once and places it per member (a mapped item), the way a CAD assembly
// shares a part. A member counts as a copy only when it has the same type, orientation and
// vertex / edge / face counts, and ONE rigid transform (fitted on three of its vertices)
// carries the earlier member onto it everywhere: every vertex, a point mid-way along every
// edge and the middle of every face's parameter range, each edge's and face's geometry type,
// each edge's parameter range and each face's (u, v) range — and then, as the proof, the
// same topology and every edge curve and face surface the same DEFINITION under the
// transform (`same_curve` / `same_surface`: frames, radii, knots, weights, poles), since
// samples alone let two different B-spline faces through. Copies made by a transform keep
// their sub-shape order, parameterization and definitions, so they match; anything else is
// written as it is. Deterministic: members are taken in compound order, each against the earlier distinct
// shapes in order.

struct StepLeaf {
  TopoDS_Shape shape;
  TopTools_IndexedMapOfShape verts, edges, faces;
};

static void collect_step_leaves(const TopoDS_Shape& s, std::vector<TopoDS_Shape>& out) {
  if (s.IsNull()) {
    return;
  }
  if (s.ShapeType() == TopAbs_COMPOUND) {
    for (TopoDS_Iterator it(s); it.More(); it.Next()) {
      collect_step_leaves(it.Value(), out);
    }
    return;
  }
  out.push_back(s);
}

static gp_Pnt vertex_point(const TopTools_IndexedMapOfShape& verts, int i) {
  return BRep_Tool::Pnt(TopoDS::Vertex(verts(i)));
}

// The fit points of a leaf, in a fixed order: its vertices, then its edges' midpoints — a
// cylinder has only two vertices, but its circles' midpoints fix a frame.
static std::vector<gp_Pnt> fit_points(const StepLeaf& l) {
  std::vector<gp_Pnt> pts;
  for (int i = 1; i <= l.verts.Extent(); ++i) {
    pts.push_back(vertex_point(l.verts, i));
  }
  for (int i = 1; i <= l.edges.Extent(); ++i) {
    const TopoDS_Edge e = TopoDS::Edge(l.edges(i));
    if (BRep_Tool::Degenerated(e)) {
      continue;
    }
    BRepAdaptor_Curve c(e);
    pts.push_back(c.Value(0.5 * (c.FirstParameter() + c.LastParameter())));
  }
  return pts;
}

// The rigid transform carrying `a` onto `b`, fitted on three well-spread fit points (the same
// indices in both): false when the points are too few or collinear to fix one. Only a
// candidate: `is_rigid_copy` then checks every vertex, edge and face under it.
static bool fit_rigid(const StepLeaf& a, const StepLeaf& b, gp_Trsf& out) {
  const std::vector<gp_Pnt> pa = fit_points(a);
  const std::vector<gp_Pnt> pb = fit_points(b);
  const std::size_t n = pa.size();
  if (n < 3 || n != pb.size()) {
    return false;
  }
  const gp_Pnt p0 = pa[0];
  std::size_t i1 = 0;
  double best = 0.0;
  for (std::size_t i = 1; i < n; ++i) {
    const double d = p0.SquareDistance(pa[i]);
    if (d > best) {
      best = d;
      i1 = i;
    }
  }
  if (i1 == 0 || best < 1e-8) {
    return false;
  }
  const gp_Vec e1(p0, pa[i1]);
  std::size_t i2 = 0;
  best = 0.0;
  for (std::size_t i = 1; i < n; ++i) {
    const double ar = e1.Crossed(gp_Vec(p0, pa[i])).SquareMagnitude();
    if (ar > best) {
      best = ar;
      i2 = i;
    }
  }
  if (i2 == 0 || best < 1e-12 * e1.SquareMagnitude() * e1.SquareMagnitude() + 1e-16) {
    return false;
  }
  auto frame = [](const gp_Pnt& o, const gp_Pnt& x, const gp_Pnt& y, gp_Ax3& ax) -> bool {
    const gp_Vec vx(o, x), vy(o, y);
    const gp_Vec vn = vx.Crossed(vy);
    if (vx.Magnitude() < 1e-9 || vn.Magnitude() < 1e-12) {
      return false;
    }
    ax = gp_Ax3(o, gp_Dir(vn), gp_Dir(vx));
    return true;
  };
  gp_Ax3 fa, fb;
  if (!frame(p0, pa[i1], pa[i2], fa) || !frame(pb[0], pb[i1], pb[i2], fb)) {
    return false;
  }
  out.SetDisplacement(fa, fb);
  return true;
}

static bool close_enough(const gp_Pnt& p, const gp_Pnt& q) {
  // 1e-7 mm, relative to the coordinates' size beyond 1 m — far below any kernel tolerance,
  // far above the ~1e-13 a transform's rounding moves a copy.
  const double scale = std::max({1.0, std::fabs(q.X()), std::fabs(q.Y()), std::fabs(q.Z())});
  return p.Distance(q) <= 1e-7 * std::max(1.0, scale / 1000.0);
}

// ---- verified identity: the geometry DEFINITIONS under the transform ------------------
//
// Samples alone never prove a copy: two B-spline faces with the same boundary and the same
// value at their parameter midpoint can bulge differently everywhere else (and two circles
// through the same vertex and midpoint can tilt apart). So a candidate copy is also checked
// definition by definition: every face's surface and every edge's curve of `a`, carried by
// the transform (and its own location), must be the SAME definition as `b`'s — the same
// type, frame, radii, degrees, knots, multiplicities, weights and poles — and both shapes
// must have the same topology (the same sub-shape tree, orientations and sharing). A rigid
// copy made by a transform passes exactly (its geometry is the transformed geometry); any
// type this does not know is not a verified copy, and is written as itself.

// Lengths: the 1e-7 mm of `close_enough`. Parameters, weights, angles: 1e-9 relative.
static bool same_len(double a, double b) {
  const double scale = std::max({1.0, std::fabs(a), std::fabs(b)});
  return std::fabs(a - b) <= 1e-7 * std::max(1.0, scale / 1000.0);
}
static bool same_num(double a, double b) {
  return std::fabs(a - b) <= 1e-9 * std::max({1.0, std::fabs(a), std::fabs(b)});
}
static bool same_dir(const gp_Dir& a, const gp_Dir& b) {
  return a.XYZ().IsEqual(b.XYZ(), 1e-9);
}
static bool same_ax1(const gp_Ax1& a, const gp_Ax1& b) {
  return close_enough(a.Location(), b.Location()) && same_dir(a.Direction(), b.Direction());
}
static bool same_ax2(const gp_Ax2& a, const gp_Ax2& b) {
  return close_enough(a.Location(), b.Location()) && same_dir(a.Direction(), b.Direction()) &&
         same_dir(a.XDirection(), b.XDirection());
}
static bool same_ax3(const gp_Ax3& a, const gp_Ax3& b) {
  return close_enough(a.Location(), b.Location()) && same_dir(a.Direction(), b.Direction()) &&
         same_dir(a.XDirection(), b.XDirection()) && same_dir(a.YDirection(), b.YDirection());
}

static bool same_curve(const Handle(Geom_Curve)& a, const Handle(Geom_Curve)& b, int depth) {
  if (a.IsNull() || b.IsNull() || depth > 8 || a->DynamicType() != b->DynamicType()) {
    return false;
  }
  if (auto ta = Handle(Geom_TrimmedCurve)::DownCast(a)) {
    auto tb = Handle(Geom_TrimmedCurve)::DownCast(b);
    return same_num(ta->FirstParameter(), tb->FirstParameter()) &&
           same_num(ta->LastParameter(), tb->LastParameter()) &&
           same_curve(ta->BasisCurve(), tb->BasisCurve(), depth + 1);
  }
  if (auto la = Handle(Geom_Line)::DownCast(a)) {
    return same_ax1(la->Position(), Handle(Geom_Line)::DownCast(b)->Position());
  }
  if (auto ca = Handle(Geom_Circle)::DownCast(a)) {
    auto cb = Handle(Geom_Circle)::DownCast(b);
    return same_ax2(ca->Position(), cb->Position()) && same_len(ca->Radius(), cb->Radius());
  }
  if (auto ea = Handle(Geom_Ellipse)::DownCast(a)) {
    auto eb = Handle(Geom_Ellipse)::DownCast(b);
    return same_ax2(ea->Position(), eb->Position()) &&
           same_len(ea->MajorRadius(), eb->MajorRadius()) &&
           same_len(ea->MinorRadius(), eb->MinorRadius());
  }
  if (auto ha = Handle(Geom_Hyperbola)::DownCast(a)) {
    auto hb = Handle(Geom_Hyperbola)::DownCast(b);
    return same_ax2(ha->Position(), hb->Position()) &&
           same_len(ha->MajorRadius(), hb->MajorRadius()) &&
           same_len(ha->MinorRadius(), hb->MinorRadius());
  }
  if (auto pa = Handle(Geom_Parabola)::DownCast(a)) {
    auto pb = Handle(Geom_Parabola)::DownCast(b);
    return same_ax2(pa->Position(), pb->Position()) && same_len(pa->Focal(), pb->Focal());
  }
  if (auto ba = Handle(Geom_BezierCurve)::DownCast(a)) {
    auto bb = Handle(Geom_BezierCurve)::DownCast(b);
    if (ba->NbPoles() != bb->NbPoles() || ba->IsRational() != bb->IsRational()) {
      return false;
    }
    for (int i = 1; i <= ba->NbPoles(); ++i) {
      if (!close_enough(ba->Pole(i), bb->Pole(i)) || !same_num(ba->Weight(i), bb->Weight(i))) {
        return false;
      }
    }
    return true;
  }
  if (auto sa = Handle(Geom_BSplineCurve)::DownCast(a)) {
    auto sb = Handle(Geom_BSplineCurve)::DownCast(b);
    if (sa->Degree() != sb->Degree() || sa->IsPeriodic() != sb->IsPeriodic() ||
        sa->IsRational() != sb->IsRational() || sa->NbPoles() != sb->NbPoles() ||
        sa->NbKnots() != sb->NbKnots()) {
      return false;
    }
    for (int i = 1; i <= sa->NbKnots(); ++i) {
      if (!same_num(sa->Knot(i), sb->Knot(i)) || sa->Multiplicity(i) != sb->Multiplicity(i)) {
        return false;
      }
    }
    for (int i = 1; i <= sa->NbPoles(); ++i) {
      if (!close_enough(sa->Pole(i), sb->Pole(i)) || !same_num(sa->Weight(i), sb->Weight(i))) {
        return false;
      }
    }
    return true;
  }
  if (auto oa = Handle(Geom_OffsetCurve)::DownCast(a)) {
    auto ob = Handle(Geom_OffsetCurve)::DownCast(b);
    return same_len(oa->Offset(), ob->Offset()) && same_dir(oa->Direction(), ob->Direction()) &&
           same_curve(oa->BasisCurve(), ob->BasisCurve(), depth + 1);
  }
  return false;
}

static bool same_surface(const Handle(Geom_Surface)& a, const Handle(Geom_Surface)& b,
                         int depth) {
  if (a.IsNull() || b.IsNull() || depth > 8 || a->DynamicType() != b->DynamicType()) {
    return false;
  }
  if (auto ta = Handle(Geom_RectangularTrimmedSurface)::DownCast(a)) {
    auto tb = Handle(Geom_RectangularTrimmedSurface)::DownCast(b);
    double u0, u1, v0, v1, w0, w1, x0, x1;
    ta->Bounds(u0, u1, v0, v1);
    tb->Bounds(w0, w1, x0, x1);
    return same_num(u0, w0) && same_num(u1, w1) && same_num(v0, x0) && same_num(v1, x1) &&
           same_surface(ta->BasisSurface(), tb->BasisSurface(), depth + 1);
  }
  if (auto pa = Handle(Geom_Plane)::DownCast(a)) {
    return same_ax3(pa->Position(), Handle(Geom_Plane)::DownCast(b)->Position());
  }
  if (auto ca = Handle(Geom_CylindricalSurface)::DownCast(a)) {
    auto cb = Handle(Geom_CylindricalSurface)::DownCast(b);
    return same_ax3(ca->Position(), cb->Position()) && same_len(ca->Radius(), cb->Radius());
  }
  if (auto ka = Handle(Geom_ConicalSurface)::DownCast(a)) {
    auto kb = Handle(Geom_ConicalSurface)::DownCast(b);
    return same_ax3(ka->Position(), kb->Position()) &&
           same_len(ka->RefRadius(), kb->RefRadius()) &&
           same_num(ka->SemiAngle(), kb->SemiAngle());
  }
  if (auto sa = Handle(Geom_SphericalSurface)::DownCast(a)) {
    auto sb = Handle(Geom_SphericalSurface)::DownCast(b);
    return same_ax3(sa->Position(), sb->Position()) && same_len(sa->Radius(), sb->Radius());
  }
  if (auto ra = Handle(Geom_ToroidalSurface)::DownCast(a)) {
    auto rb = Handle(Geom_ToroidalSurface)::DownCast(b);
    return same_ax3(ra->Position(), rb->Position()) &&
           same_len(ra->MajorRadius(), rb->MajorRadius()) &&
           same_len(ra->MinorRadius(), rb->MinorRadius());
  }
  if (auto ba = Handle(Geom_BezierSurface)::DownCast(a)) {
    auto bb = Handle(Geom_BezierSurface)::DownCast(b);
    if (ba->NbUPoles() != bb->NbUPoles() || ba->NbVPoles() != bb->NbVPoles() ||
        ba->IsURational() != bb->IsURational() || ba->IsVRational() != bb->IsVRational()) {
      return false;
    }
    for (int i = 1; i <= ba->NbUPoles(); ++i) {
      for (int j = 1; j <= ba->NbVPoles(); ++j) {
        if (!close_enough(ba->Pole(i, j), bb->Pole(i, j)) ||
            !same_num(ba->Weight(i, j), bb->Weight(i, j))) {
          return false;
        }
      }
    }
    return true;
  }
  if (auto sa = Handle(Geom_BSplineSurface)::DownCast(a)) {
    auto sb = Handle(Geom_BSplineSurface)::DownCast(b);
    if (sa->UDegree() != sb->UDegree() || sa->VDegree() != sb->VDegree() ||
        sa->IsUPeriodic() != sb->IsUPeriodic() || sa->IsVPeriodic() != sb->IsVPeriodic() ||
        sa->IsURational() != sb->IsURational() || sa->IsVRational() != sb->IsVRational() ||
        sa->NbUPoles() != sb->NbUPoles() || sa->NbVPoles() != sb->NbVPoles() ||
        sa->NbUKnots() != sb->NbUKnots() || sa->NbVKnots() != sb->NbVKnots()) {
      return false;
    }
    for (int i = 1; i <= sa->NbUKnots(); ++i) {
      if (!same_num(sa->UKnot(i), sb->UKnot(i)) || sa->UMultiplicity(i) != sb->UMultiplicity(i)) {
        return false;
      }
    }
    for (int i = 1; i <= sa->NbVKnots(); ++i) {
      if (!same_num(sa->VKnot(i), sb->VKnot(i)) || sa->VMultiplicity(i) != sb->VMultiplicity(i)) {
        return false;
      }
    }
    for (int i = 1; i <= sa->NbUPoles(); ++i) {
      for (int j = 1; j <= sa->NbVPoles(); ++j) {
        if (!close_enough(sa->Pole(i, j), sb->Pole(i, j)) ||
            !same_num(sa->Weight(i, j), sb->Weight(i, j))) {
          return false;
        }
      }
    }
    return true;
  }
  if (auto va = Handle(Geom_SurfaceOfRevolution)::DownCast(a)) {
    auto vb = Handle(Geom_SurfaceOfRevolution)::DownCast(b);
    return same_ax1(va->Axis(), vb->Axis()) &&
           same_curve(va->BasisCurve(), vb->BasisCurve(), depth + 1);
  }
  if (auto xa = Handle(Geom_SurfaceOfLinearExtrusion)::DownCast(a)) {
    auto xb = Handle(Geom_SurfaceOfLinearExtrusion)::DownCast(b);
    return same_dir(xa->Direction(), xb->Direction()) &&
           same_curve(xa->BasisCurve(), xb->BasisCurve(), depth + 1);
  }
  if (auto oa = Handle(Geom_OffsetSurface)::DownCast(a)) {
    auto ob = Handle(Geom_OffsetSurface)::DownCast(b);
    return same_len(oa->Offset(), ob->Offset()) &&
           same_surface(oa->BasisSurface(), ob->BasisSurface(), depth + 1);
  }
  return false;
}

// `a`'s face surface carried by `t` is `b`'s, as definitions in world coordinates.
static bool same_face_surface(const TopoDS_Face& fa, const TopoDS_Face& fb, const gp_Trsf& t) {
  TopLoc_Location la, lb;
  const Handle(Geom_Surface)& sa = BRep_Tool::Surface(fa, la);
  const Handle(Geom_Surface)& sb = BRep_Tool::Surface(fb, lb);
  if (sa.IsNull() || sb.IsNull()) {
    return false;
  }
  const Handle(Geom_Surface) wa =
      Handle(Geom_Surface)::DownCast(sa->Transformed(t * la.Transformation()));
  const Handle(Geom_Surface) wb = Handle(Geom_Surface)::DownCast(sb->Transformed(lb.Transformation()));
  return same_surface(wa, wb, 0);
}

// `a`'s edge curve carried by `t` is `b`'s (and over the same range).
static bool same_edge_curve(const TopoDS_Edge& ea, const TopoDS_Edge& eb, const gp_Trsf& t) {
  TopLoc_Location la, lb;
  double fa = 0.0, ta = 0.0, fb = 0.0, tb = 0.0;
  const Handle(Geom_Curve)& ca = BRep_Tool::Curve(ea, la, fa, ta);
  const Handle(Geom_Curve)& cb = BRep_Tool::Curve(eb, lb, fb, tb);
  if (ca.IsNull() || cb.IsNull() || !same_num(fa, fb) || !same_num(ta, tb)) {
    return false;
  }
  const Handle(Geom_Curve) wa =
      Handle(Geom_Curve)::DownCast(ca->Transformed(t * la.Transformation()));
  const Handle(Geom_Curve) wb = Handle(Geom_Curve)::DownCast(cb->Transformed(lb.Transformation()));
  return same_curve(wa, wb, 0);
}

// The topology of a leaf as a flat sequence: per sub-shape (depth first, in iteration order)
// its type, orientation and index in the leaf's vertex / edge / face map (0 for shells and
// wires) — equal sequences mean the same tree, orientations and sharing. False when a
// sub-shape is missing from its map (then the leaf is not verified).
static bool topology_of(const TopoDS_Shape& s, const StepLeaf& l, std::vector<int>& out,
                        int depth) {
  if (depth > 16) {
    return false;
  }
  for (TopoDS_Iterator it(s); it.More(); it.Next()) {
    const TopoDS_Shape& c = it.Value();
    int index = 0;
    switch (c.ShapeType()) {
      case TopAbs_FACE:
        index = l.faces.FindIndex(c);
        break;
      case TopAbs_EDGE:
        index = l.edges.FindIndex(c);
        break;
      case TopAbs_VERTEX:
        index = l.verts.FindIndex(c);
        break;
      default:
        index = -1;
        break;
    }
    if (index == 0) {
      return false;
    }
    out.push_back(static_cast<int>(c.ShapeType()));
    out.push_back(static_cast<int>(c.Orientation()));
    out.push_back(index);
    if (c.ShapeType() != TopAbs_VERTEX) {
      out.push_back(-2);  // children follow
      if (!topology_of(c, l, out, depth + 1)) {
        return false;
      }
      out.push_back(-3);  // end of children
    }
  }
  return true;
}

static bool same_topology(const StepLeaf& a, const StepLeaf& b) {
  std::vector<int> ta, tb;
  return topology_of(a.shape, a, ta, 0) && topology_of(b.shape, b, tb, 0) && ta == tb;
}

static bool is_rigid_copy(const StepLeaf& a, const StepLeaf& b, const gp_Trsf& t) {
  for (int i = 1; i <= a.verts.Extent(); ++i) {
    if (!close_enough(vertex_point(a.verts, i).Transformed(t), vertex_point(b.verts, i))) {
      return false;
    }
  }
  for (int i = 1; i <= a.edges.Extent(); ++i) {
    const TopoDS_Edge ea = TopoDS::Edge(a.edges(i));
    const TopoDS_Edge eb = TopoDS::Edge(b.edges(i));
    const bool da = BRep_Tool::Degenerated(ea), db = BRep_Tool::Degenerated(eb);
    if (da != db) {
      return false;
    }
    if (da) {
      continue;
    }
    BRepAdaptor_Curve ca(ea), cb(eb);
    if (ca.GetType() != cb.GetType() ||
        std::fabs(ca.FirstParameter() - cb.FirstParameter()) > 1e-9 ||
        std::fabs(ca.LastParameter() - cb.LastParameter()) > 1e-9) {
      return false;
    }
    const double m = 0.5 * (ca.FirstParameter() + ca.LastParameter());
    if (!close_enough(ca.Value(m).Transformed(t), cb.Value(m))) {
      return false;
    }
  }
  for (int i = 1; i <= a.faces.Extent(); ++i) {
    const TopoDS_Face fa = TopoDS::Face(a.faces(i));
    const TopoDS_Face fb = TopoDS::Face(b.faces(i));
    if (fa.Orientation() != fb.Orientation()) {
      return false;
    }
    BRepAdaptor_Surface sa(fa, Standard_False), sb(fb, Standard_False);
    if (sa.GetType() != sb.GetType()) {
      return false;
    }
    double u0, u1, v0, v1, w0, w1, x0, x1;
    BRepTools::UVBounds(fa, u0, u1, v0, v1);
    BRepTools::UVBounds(fb, w0, w1, x0, x1);
    if (std::fabs(u0 - w0) > 1e-9 || std::fabs(u1 - w1) > 1e-9 || std::fabs(v0 - x0) > 1e-9 ||
        std::fabs(v1 - x1) > 1e-9) {
      return false;
    }
    const double um = 0.5 * (u0 + u1), vm = 0.5 * (v0 + v1);
    if (!close_enough(sa.Value(um, vm).Transformed(t), sb.Value(um, vm))) {
      return false;
    }
  }
  // The samples agree: now PROVE it (see above) — the same topology, and every edge's
  // curve and every face's surface the same definition under `t`.
  if (!same_topology(a, b)) {
    return false;
  }
  for (int i = 1; i <= a.edges.Extent(); ++i) {
    const TopoDS_Edge ea = TopoDS::Edge(a.edges(i));
    if (BRep_Tool::Degenerated(ea)) {
      continue;  // no 3D curve: its vertex (checked) and its faces' surfaces fix it
    }
    if (!same_edge_curve(ea, TopoDS::Edge(b.edges(i)), t)) {
      return false;
    }
  }
  for (int i = 1; i <= a.faces.Extent(); ++i) {
    if (!same_face_surface(TopoDS::Face(a.faces(i)), TopoDS::Face(b.faces(i)), t)) {
      return false;
    }
  }
  return true;
}

// `s` with every rigid copy among its members replaced by a moved earlier member (see
// above), as one flat compound; `s` itself (untouched) when no member is a copy.
static TopoDS_Shape instance_rigid_copies(const TopoDS_Shape& s) {
  std::vector<TopoDS_Shape> leaves;
  collect_step_leaves(s, leaves);
  if (leaves.size() < 2) {
    return s;
  }
  std::vector<StepLeaf> info(leaves.size());
  for (std::size_t i = 0; i < leaves.size(); ++i) {
    info[i].shape = leaves[i];
    TopExp::MapShapes(leaves[i], TopAbs_VERTEX, info[i].verts);
    TopExp::MapShapes(leaves[i], TopAbs_EDGE, info[i].edges);
    TopExp::MapShapes(leaves[i], TopAbs_FACE, info[i].faces);
  }
  std::vector<std::size_t> distinct;  // indices of the members written as themselves
  std::vector<TopoDS_Shape> out(leaves.size());
  bool any = false;
  for (std::size_t i = 0; i < leaves.size(); ++i) {
    const StepLeaf& b = info[i];
    bool placed = false;
    for (std::size_t j : distinct) {
      const StepLeaf& a = info[j];
      if (a.shape.ShapeType() != b.shape.ShapeType() ||
          a.shape.Orientation() != b.shape.Orientation() ||
          a.verts.Extent() != b.verts.Extent() || a.edges.Extent() != b.edges.Extent() ||
          a.faces.Extent() != b.faces.Extent()) {
        continue;
      }
      gp_Trsf t;
      if (fit_rigid(a, b, t) && is_rigid_copy(a, b, t)) {
        out[i] = a.shape.Moved(TopLoc_Location(t));
        placed = true;
        any = true;
        break;
      }
    }
    if (!placed) {
      out[i] = b.shape;
      distinct.push_back(i);
    }
  }
  if (!any) {
    return s;
  }
  TopoDS_Compound comp;
  BRep_Builder builder;
  builder.MakeCompound(comp);
  for (const TopoDS_Shape& member : out) {
    builder.Add(comp, member);
  }
  return comp;
}

void OcctCtx::write_step(std::size_t h, rust::Str path) {
  try {
    std::lock_guard<std::mutex> exchange_guard(exchange_mutex());
    STEPControl_Writer writer;
    // Rigid copies among the members are written once and placed (instancing).
    const TopoDS_Shape shape = StepShapes().writable(instance_rigid_copies(at(h)));
    if (writer.Transfer(shape, STEPControl_AsIs) != IFSelect_RetDone) {
      throw std::runtime_error("STEP transfer failed");
    }
    // Byte-deterministic: pin the header exactly like the assembly export does, and
    // name the product after the file (not OCCT's per-process counter).
    const std::string p = to_std(path);
    const std::string base = step_file_base_name(p);
    const std::size_t dot = base.find_last_of('.');
    pin_step_header(writer.Model(), base);
    name_step_products(writer.Model(), dot == std::string::npos ? base : base.substr(0, dot));
    if (writer.Write(p.c_str()) != IFSelect_RetDone) {
      // The writer may have written a file with invalid (null-reference) entities before
      // reporting the failure: say which entities failed. `p` is never deleted here — the
      // caller passes a staged path in a private directory and discards it on failure
      // (lib.rs `write_atomically`), so a failed write never removes the user's file.
      throw std::runtime_error("STEP write failed" + step_write_failures(writer));
    }
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT STEP export: ") +
                             e.GetMessageString());
  } catch (const std::exception&) {
    throw;  // already a clear std::runtime_error (e.g. a stale arena handle)
  } catch (...) {
    throw std::runtime_error("OCCT STEP export: unknown C++ exception");
  }
}

// The product name of a leaf: its member name without a trailing number (`brett_a 3` ->
// `brett_a`, `gelenkschraube_2` -> `gelenkschraube`), so the copies of one part share the name
// of their one product.
static std::string product_base_name(const std::string& n) {
  const std::size_t sp = n.find_last_of(" _");
  if (sp == std::string::npos || sp + 1 >= n.size()) {
    return n;
  }
  for (std::size_t i = sp + 1; i < n.size(); ++i) {
    if (!std::isdigit(static_cast<unsigned char>(n[i]))) {
      return n;
    }
  }
  return n.substr(0, sp);
}

// A union deliverable as ONE named, grouped, coloured STEP (XCAF): `counts` / `names` are
// its product tree in pre-order (a node's child count, 0 = leaf; its name), mirroring the
// compound tree of `h` — a group is a sub-assembly, a leaf one component. Rigid copies among
// the leaves (the 32 links, the 80 screws) become ONE product placed several times (the
// test of `instance_rigid_copies`), named after the part, each component keeping its full
// name; every distinct product gets the next palette colour. When the tree does not match
// the shape's compounds, the plain `write_step` export is written instead. The header is
// pinned, so the same deliverable writes byte-identical files.
void OcctCtx::write_step_named(std::size_t h, rust::Slice<const std::uint32_t> counts,
                               rust::Str names, rust::Str path) {
  try {
    std::vector<std::string> name_list;
    {
      const std::string all = to_std(names);
      std::size_t start = 0;
      while (true) {
        const std::size_t nl = all.find('\n', start);
        name_list.push_back(all.substr(start, nl == std::string::npos ? std::string::npos
                                                                       : nl - start));
        if (nl == std::string::npos) break;
        start = nl + 1;
      }
    }
    const std::size_t n = counts.size();
    if (n == 0 || name_list.size() != n) {
      throw std::runtime_error("named STEP: one name per tree node is required");
    }
    // Match the tree against the compounds (pre-order), recording each node's parent and
    // each leaf's shape.
    std::vector<long> parent(n, -1);
    std::vector<TopoDS_Shape> node_shape(n);
    std::size_t cursor = 0;
    bool ok = true;
    std::function<void(const TopoDS_Shape&, long, int)> walk = [&](const TopoDS_Shape& s,
                                                                   long par, int depth) {
      if (!ok || cursor >= n || depth > 200) {
        ok = false;
        return;
      }
      const std::size_t me = cursor++;
      parent[me] = par;
      node_shape[me] = s;
      const std::uint32_t k = counts[me];
      if (k == 0) {
        return;
      }
      if (s.IsNull() || s.ShapeType() != TopAbs_COMPOUND) {
        ok = false;
        return;
      }
      std::uint32_t seen = 0;
      for (TopoDS_Iterator it(s); it.More() && ok; it.Next(), ++seen) {
        if (seen >= k) {
          ok = false;
          return;
        }
        walk(it.Value(), static_cast<long>(me), depth + 1);
      }
      if (seen != k) {
        ok = false;
      }
    };
    walk(at(h), -1, 0);
    if (!ok || cursor != n) {
      write_step(h, path);
      return;
    }
    // The components to write, in pre-order: every group of the tree, and every leaf — a
    // leaf that is a compound of several solids (an imported sub-assembly) becomes a group of
    // its solids `<name> 1`, `<name> 2`, … so the copies among them are found too.
    struct Entry {
      long parent;       // index into `entries` of the group it is added to (-1 = the root)
      bool group;
      std::string name;
      TopoDS_Shape shape;  // a leaf's
    };
    std::vector<Entry> entries;
    std::vector<long> entry_of(n, -1);  // tree node -> its entry (groups only)
    for (std::size_t i = 1; i < n; ++i) {
      const long par = parent[i] == 0 ? -1 : entry_of[static_cast<std::size_t>(parent[i])];
      if (counts[i] > 0) {
        entry_of[i] = static_cast<long>(entries.size());
        entries.push_back({par, true, name_list[i], TopoDS_Shape()});
        continue;
      }
      if (!TopExp_Explorer(node_shape[i], TopAbs_FACE).More()) {
        throw std::runtime_error("`" + name_list[i].substr(0, name_list[i].find('\t')) +
                                 "`: the shape has no face, so there is nothing to write");
      }
      std::vector<TopoDS_Shape> subs;
      collect_step_leaves(node_shape[i], subs);
      if (subs.size() <= 1) {
        entries.push_back({par, false, name_list[i], node_shape[i]});
        continue;
      }
      const long g = static_cast<long>(entries.size());
      entries.push_back({par, true, name_list[i], TopoDS_Shape()});
      // A NAMED leaf ("<part>\t<member>", LANGUAGE.md §7.5) names the group; its solids are
      // `<member> 1`, `<member> 2`, …
      const std::size_t tab = name_list[i].find('\t');
      const std::string base = tab == std::string::npos ? name_list[i] : name_list[i].substr(tab + 1);
      for (std::size_t k = 0; k < subs.size(); ++k) {
        entries.push_back({g, false, base + " " + std::to_string(k + 1), subs[k]});
      }
    }
    // One product per distinct leaf shape (rigid copies share it).
    std::vector<std::size_t> leaves;  // entry indices
    for (std::size_t i = 0; i < entries.size(); ++i) {
      if (!entries[i].group) leaves.push_back(i);
    }
    std::vector<StepLeaf> info(leaves.size());
    for (std::size_t i = 0; i < leaves.size(); ++i) {
      info[i].shape = entries[leaves[i]].shape;
      TopExp::MapShapes(info[i].shape, TopAbs_VERTEX, info[i].verts);
      TopExp::MapShapes(info[i].shape, TopAbs_EDGE, info[i].edges);
      TopExp::MapShapes(info[i].shape, TopAbs_FACE, info[i].faces);
    }
    std::vector<std::size_t> proto(leaves.size());
    std::vector<TopLoc_Location> place(leaves.size());
    std::vector<std::size_t> distinct;
    for (std::size_t i = 0; i < leaves.size(); ++i) {
      const StepLeaf& b = info[i];
      bool placed = false;
      for (std::size_t j : distinct) {
        const StepLeaf& a = info[j];
        if (a.shape.ShapeType() != b.shape.ShapeType() ||
            a.shape.Orientation() != b.shape.Orientation() ||
            a.verts.Extent() != b.verts.Extent() || a.edges.Extent() != b.edges.Extent() ||
            a.faces.Extent() != b.faces.Extent()) {
          continue;
        }
        gp_Trsf t;
        if (fit_rigid(a, b, t) && is_rigid_copy(a, b, t)) {
          proto[i] = j;
          place[i] = TopLoc_Location(t) * a.shape.Location();
          placed = true;
          break;
        }
      }
      if (!placed) {
        proto[i] = i;
        place[i] = b.shape.Location();
        distinct.push_back(i);
      }
    }
    // Only now, with the copies found: they are compared by their exact geometry.
    StepShapes step_shapes;
    for (const std::size_t k : distinct) {
      info[k].shape = step_shapes.writable(info[k].shape);
    }
    static const double PALETTE[][3] = {
        {76, 114, 176}, {221, 132, 82}, {85, 168, 104},  {196, 78, 82},
        {129, 114, 179}, {147, 120, 96}, {218, 139, 195}, {140, 140, 140},
        {204, 185, 116}, {100, 181, 205}, {60, 60, 60},   {230, 200, 150},
    };
    const std::size_t palette_n = sizeof(PALETTE) / sizeof(PALETTE[0]);

    std::lock_guard<std::mutex> exchange_guard(exchange_mutex());
    // Closed when this scope ends, however it ends (`XcafDocument`).
    XcafDocument xcaf;
    const Handle(TDocStd_Document)& doc = xcaf.get();
    Handle(XCAFDoc_ShapeTool) shapes = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
    auto set_name = [](const TDF_Label& l, const std::string& nm) {
      TDataStd_Name::Set(l, TCollection_ExtendedString(nm.c_str(), Standard_True));
    };
    const TDF_Label top = shapes->NewShape();
    set_name(top, name_list[0]);
    std::vector<TDF_Label> group(entries.size());
    std::vector<TDF_Label> product(leaves.size());
    std::size_t leaf_i = 0;
    for (std::size_t e = 0; e < entries.size(); ++e) {
      const Entry& en = entries[e];
      const TDF_Label& into = en.parent < 0 ? top : group[static_cast<std::size_t>(en.parent)];
      if (en.group) {
        // "<product>\t<instance>" (a named part, LANGUAGE.md §7.5): the group's product is
        // the part's name, its instance the member's.
        const std::size_t tab = en.name.find('\t');
        group[e] = shapes->NewShape();
        set_name(group[e], tab == std::string::npos ? en.name : en.name.substr(0, tab));
        TDF_Label comp = shapes->AddComponent(into, group[e], TopLoc_Location());
        if (comp.IsNull()) {
          throw std::runtime_error("named STEP: could not add a sub-assembly");
        }
        set_name(comp, tab == std::string::npos ? en.name : en.name.substr(tab + 1));
        continue;
      }
      const std::size_t li = leaf_i++;
      const std::size_t pj = proto[li];
      // "<product>\t<instance>": a NAMED part's product carries its part name and its
      // instance the member name (LANGUAGE.md §7.5); without a tab the product is the
      // name without its copy number.
      auto split = [](const std::string& full, bool product) {
        const std::size_t tab = full.find('\t');
        if (tab == std::string::npos) return product ? product_base_name(full) : full;
        return product ? full.substr(0, tab) : full.substr(tab + 1);
      };
      if (product[pj].IsNull()) {
        product[pj] = shapes->AddShape(info[pj].shape.Located(TopLoc_Location()), Standard_False);
        set_name(product[pj], split(entries[leaves[pj]].name, true));
      }
      TDF_Label comp = shapes->AddComponent(into, product[pj], place[li]);
      if (comp.IsNull()) {
        throw std::runtime_error("named STEP: could not add a component");
      }
      set_name(comp, split(en.name, false));
    }
    // A deliverable whose leaves are all at the root would still be a valid assembly; an
    // empty one never reaches here (a union has members).
    shapes->UpdateAssemblies();

    STEPCAFControl_Writer writer;
    writer.SetNameMode(Standard_True);
    // XCAF's own colour writer orders the styles of nested sub-assemblies by a hash of label
    // addresses (different bytes per run); the colours are written below instead, product by
    // product in tree order.
    writer.SetColorMode(Standard_False);
    if (!writer.Transfer(doc, STEPControl_AsIs)) {
      throw std::runtime_error("named STEP transfer failed");
    }
    {
      const Handle(XSControl_WorkSession)& ws = writer.ChangeWriter().WS();
      Handle(Transfer_FinderProcess) fp = ws->TransferWriter()->FinderProcess();
      Handle(StepData_StepModel) model = writer.ChangeWriter().Model();
      STEPConstruct_Styles styles(ws);
      for (std::size_t k = 0; k < distinct.size(); ++k) {
        const TopoDS_Shape shape = info[distinct[k]].shape.Located(TopLoc_Location());
        const double* c = PALETTE[k % palette_n];
        Handle(StepVisual_Colour) colour = STEPConstruct_Styles::EncodeColor(
            Quantity_Color(c[0] / 255.0, c[1] / 255.0, c[2] / 255.0, Quantity_TOC_sRGB));
        styles.ClearStyles();
        std::vector<TopoDS_Shape> items;
        for (TopExp_Explorer ex(shape, TopAbs_SOLID); ex.More(); ex.Next()) {
          items.push_back(ex.Current());
        }
        if (items.empty()) {
          items.push_back(shape);
        }
        for (const TopoDS_Shape& it : items) {
          TopLoc_Location found;
          Handle(StepRepr_RepresentationItem) item = STEPConstruct::FindEntity(fp, it, found);
          if (item.IsNull()) {
            continue;
          }
          Handle(StepVisual_PresentationStyleAssignment) psa = styles.MakeColorPSA(
              item, colour, colour, Handle(StepVisual_Colour)(), 0.0);
          styles.AddStyle(item, psa, Handle(StepVisual_StyledItem)());
        }
        Handle(StepRepr_RepresentationContext) context = styles.FindContext(shape);
        if (styles.NbStyles() > 0 && !context.IsNull()) {
          Handle(StepVisual_MechanicalDesignGeometricPresentationRepresentation) mdgpr;
          // CreateMDGPR builds the presentation; it is added to the model here.
          if (styles.CreateMDGPR(context, mdgpr, model) && !mdgpr.IsNull()) {
            model->AddWithRefs(mdgpr);
          }
        }
      }
    }
    const std::string p = to_std(path);
    renumber_assembly_links(writer.ChangeWriter().Model());
    pin_step_header(writer.ChangeWriter().Model(), step_file_base_name(p));
    const IFSelect_ReturnStatus st = writer.Write(p.c_str());
    if (st != IFSelect_RetDone) {
      // Never delete `p`: the caller's staged path is discarded on failure (`write_step`).
      throw std::runtime_error("named STEP write failed");
    }
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT named STEP export: ") + e.GetMessageString());
  } catch (const std::runtime_error&) {
    throw;
  } catch (...) {
    throw std::runtime_error("OCCT named STEP export: unknown C++ exception");
  }
}

// Write ONE assembled STEP: a top assembly product `top_name` with one component per
// shape in `handles` (already at its assembled pose — identity instance location),
// each a NAMED product (`names`, '\n'-separated, same order) carrying its colour
// (`rgb`, 3 doubles per item). A fresh XCAF document per call (no process-wide
// state is touched — `Interface_Static` stays untouched so `build -o` is unaffected).
// The FILE_NAME header is PINNED (name / time stamp / author / organisation) so the
// same assembly writes byte-identical files.
void OcctCtx::write_step_assembly(rust::Slice<const std::size_t> handles, rust::Str names,
                                  rust::Slice<const double> rgb, rust::Str top_name,
                                  rust::Str path) {
  try {
    const std::size_t n = handles.size();
    if (n == 0) {
      throw std::runtime_error("an assembly STEP needs at least one member");
    }
    if (rgb.size() != 3 * n) {
      throw std::runtime_error("assembly STEP: one RGB triple per member is required");
    }
    std::vector<std::string> name_list;
    {
      std::string all = to_std(names);
      std::size_t start = 0;
      while (true) {
        std::size_t nl = all.find('\n', start);
        name_list.push_back(all.substr(start, nl == std::string::npos ? std::string::npos
                                                                       : nl - start));
        if (nl == std::string::npos) break;
        start = nl + 1;
      }
    }
    if (name_list.size() != n) {
      throw std::runtime_error("assembly STEP: one name per member is required");
    }
    std::lock_guard<std::mutex> exchange_guard(exchange_mutex());
    // Closed when this scope ends, however it ends (`XcafDocument`).
    XcafDocument xcaf;
    const Handle(TDocStd_Document)& doc = xcaf.get();
    Handle(XCAFDoc_ShapeTool) shapes = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
    Handle(XCAFDoc_ColorTool) colors = XCAFDoc_DocumentTool::ColorTool(doc->Main());
    const std::string top = to_std(top_name);
    StepShapes step_shapes;
    TDF_Label top_label = shapes->NewShape();
    TDataStd_Name::Set(top_label, TCollection_ExtendedString(top.c_str(), Standard_True));
    for (std::size_t i = 0; i < n; ++i) {
      const TopoDS_Shape& s = at(handles[i]);
      if (s.IsNull()) {
        throw std::runtime_error("assembly STEP: a member shape is null");
      }
      // "<product>\t<instance>": a NAMED part's product carries its part name and its
      // instance the member name (LANGUAGE.md §7.5); without a tab both are the name.
      const std::string& full = name_list[i];
      const std::size_t tab = full.find('\t');
      const std::string product_name = tab == std::string::npos ? full : full.substr(0, tab);
      const std::string instance_name = tab == std::string::npos ? full : full.substr(tab + 1);
      const TCollection_ExtendedString nm(product_name.c_str(), Standard_True);
      const TCollection_ExtendedString inm(instance_name.c_str(), Standard_True);
      TDF_Label part = shapes->AddShape(step_shapes.writable(s), Standard_False);
      TDataStd_Name::Set(part, nm);
      colors->SetColor(part, Quantity_Color(rgb[3 * i], rgb[3 * i + 1], rgb[3 * i + 2],
                                            Quantity_TOC_RGB),
                       XCAFDoc_ColorGen);
      TDF_Label comp = shapes->AddComponent(top_label, part, TopLoc_Location());
      if (comp.IsNull()) {
        throw std::runtime_error("assembly STEP: could not add a component");
      }
      TDataStd_Name::Set(comp, inm);
    }
    shapes->UpdateAssemblies();

    STEPCAFControl_Writer writer;
    writer.SetNameMode(Standard_True);
    writer.SetColorMode(Standard_True);
    if (!writer.Transfer(doc, STEPControl_AsIs)) {
      throw std::runtime_error("STEP assembly transfer failed");
    }
    // Pin the header so the bytes depend only on the assembly.
    renumber_assembly_links(writer.ChangeWriter().Model());
    pin_step_header(writer.ChangeWriter().Model(), top);
    const IFSelect_ReturnStatus st = writer.Write(to_std(path).c_str());
    if (st != IFSelect_RetDone) {
      throw std::runtime_error("STEP assembly write failed");
    }
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT STEP assembly export: ") + e.GetMessageString());
  } catch (const std::runtime_error&) {
    throw;
  } catch (...) {
    throw std::runtime_error("OCCT STEP assembly export: unknown C++ exception");
  }
}

// Split only interior edges. Each marked edge has one new node and both incident
// triangles use it. Boundary polygons (including UV seams) keep all their original
// nodes so the other face of a shared edge still mates vertex-for-vertex.
static bool refine_interior(const Handle(Poly_Triangulation)& tri, const gp_Trsf& trsf,
                            const Handle(Geom_Surface)& surf, const gp_Trsf& strsf,
                            const std::vector<int>& bad) {
  using Edge = std::pair<int, int>;
  auto edge = [](int a, int b) -> Edge { return std::minmax(a, b); };
  std::map<Edge, int> mid;
  for (int i : bad) {
    int a, b, c;
    tri->Triangle(i).Get(a, b, c);
    mid[edge(a, b)] = mid[edge(b, c)] = mid[edge(c, a)] = 0;
  }
  for (int i = 1; i <= tri->NbTriangles(); ++i) {
    int v[3];
    tri->Triangle(i).Get(v[0], v[1], v[2]);
    for (int k = 0; k < 3; ++k) {
      auto it = mid.find(edge(v[k], v[(k + 1) % 3]));
      if (it != mid.end()) ++it->second;
    }
  }
  int n = tri->NbNodes();
  for (auto& m : mid) m.second = m.second == 2 ? ++n : 0;
  if (n == tri->NbNodes()) return false;
  if (std::getenv("DATUM_MESH_DEBUG")) {
    std::fprintf(stderr, "[mesh-debug]   split %d interior edges of %zu triangles in a strip of %d\n",
                 n - tri->NbNodes(), bad.size(), tri->NbTriangles());
  }
  const gp_Trsf inv = trsf.Inverted();
  if (tri->HasNormals()) tri->RemoveNormals();
  tri->ResizeNodes(n, Standard_True);
  for (const auto& [e, idx] : mid) {
    if (!idx) continue;
    const auto uv = (tri->UVNode(e.first).XY() + tri->UVNode(e.second).XY()) * 0.5;
    tri->SetUVNode(idx, gp_Pnt2d(uv));
    tri->SetNode(idx, surf->Value(uv.X(), uv.Y()).Transformed(strsf).Transformed(inv));
  }
  std::vector<Poly_Triangle> out;
  for (int i = 1; i <= tri->NbTriangles(); ++i) {
    int v[3], m[3] = {0, 0, 0}, count = 0;
    tri->Triangle(i).Get(v[0], v[1], v[2]);
    for (int k = 0; k < 3; ++k) {
      const auto it = mid.find(edge(v[k], v[(k + 1) % 3]));
      if (it != mid.end() && it->second) {
        m[k] = it->second;
        ++count;
      }
    }
    if (count == 0) {
      out.push_back(tri->Triangle(i));
    } else if (count == 3) {
      for (int k = 0; k < 3; ++k)
        out.emplace_back(v[k], m[k], m[(k + 2) % 3]);
      out.emplace_back(m[0], m[1], m[2]);
    } else {
      // Rotate so the first edge is split, the last one whole.
      int k = 0;
      while (!m[k] || m[(k + 2) % 3]) ++k;
      int j = (k + 1) % 3, l = (k + 2) % 3;
      out.emplace_back(v[k], m[k], v[l]);
      if (count == 1) {
        out.emplace_back(m[k], v[j], v[l]);
      } else {
        out.emplace_back(m[k], v[j], m[j]);
        out.emplace_back(m[k], m[j], v[l]);
      }
    }
  }
  tri->ResizeTriangles(static_cast<int>(out.size()), Standard_False);
  int i = 0;
  for (const auto& t : out) tri->SetTriangle(++i, t);
  tri->UpdateCachedMinMax();
  return true;
}

// OCCT sweeps generate high-degree B-spline patches, including single-span
// ones on short sections. Keep the existing retry for low-degree surfaces.
static bool sweep_strip(const Handle(Geom_Surface)& surf) {
  const auto bs = Handle(Geom_BSplineSurface)::DownCast(surf);
  return !bs.IsNull() && std::max(bs->UDegree(), bs->VDegree()) >= 4;
}

// How far (mm) the triangulation of `face` lies from its exact surface, MEASURED: on every
// triangle, the surface at its parametric centre and at its three edge midpoints against the
// triangle's plane (the samples datum's collision meshes are judged by). Triangles over `limit` are
// split at their inner sides until they keep it: those of a sweep, or with `split_any` of every
// surface. A face without a triangulation, parameters or surface
// contributes nothing (0).
double face_mesh_deviation(const TopoDS_Face& face, double limit, bool split_any) {
  TopLoc_Location loc;
  Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);
  TopLoc_Location sloc;
  Handle(Geom_Surface) surf = BRep_Tool::Surface(face, sloc);
  if (tri.IsNull() || !tri->HasUVNodes() || surf.IsNull()) {
    return 0.0;
  }
  for (int pass = 0; ; ++pass) {
    std::vector<int> bad;
    double deviation = 0.0;
    const gp_Trsf& trsf = loc.Transformation();
    const gp_Trsf& strsf = sloc.Transformation();
    for (int i = 1; i <= tri->NbTriangles(); ++i) {
      int n1 = 0, n2 = 0, n3 = 0;
      tri->Triangle(i).Get(n1, n2, n3);
      const gp_Pnt a = tri->Node(n1).Transformed(trsf);
      const gp_Pnt b = tri->Node(n2).Transformed(trsf);
      const gp_Pnt c = tri->Node(n3).Transformed(trsf);
      const gp_Vec nrm = gp_Vec(a, b).Crossed(gp_Vec(a, c));
      const double len = nrm.Magnitude();
      if (!(len > 1e-300)) {
        continue;  // a degenerate triangle has no plane (and no area to stray)
      }
      const gp_Pnt2d u1 = tri->UVNode(n1), u2 = tri->UVNode(n2), u3 = tri->UVNode(n3);
      const double uv[4][2] = {
          {(u1.X() + u2.X() + u3.X()) / 3.0, (u1.Y() + u2.Y() + u3.Y()) / 3.0},
          {0.5 * (u1.X() + u2.X()), 0.5 * (u1.Y() + u2.Y())},
          {0.5 * (u2.X() + u3.X()), 0.5 * (u2.Y() + u3.Y())},
          {0.5 * (u3.X() + u1.X()), 0.5 * (u3.Y() + u1.Y())},
      };
      double worst = 0.0;
      for (const auto& q : uv) {
        const gp_Pnt sp = surf->Value(q[0], q[1]).Transformed(strsf);
        const double d = std::fabs(gp_Vec(a, sp).Dot(nrm) / len);
        if (!std::isfinite(d)) {
          throw std::runtime_error("mesh: non-finite surface sample");
        }
        worst = std::max(worst, d);
      }
      deviation = std::max(deviation, worst);
      if (worst > limit) bad.push_back(i);
    }
    if (bad.empty() || pass >= 6 || tri->NbTriangles() > 1500000 ||
        !(split_any || sweep_strip(surf)) || !refine_interior(tri, trsf, surf, strsf, bad)) {
      if (deviation > limit && std::getenv("DATUM_MESH_DEBUG")) {
        std::fprintf(stderr, "[mesh-debug]   export residual %.6f at %d, type %s, %d triangles\n",
                     deviation, pass, surf->DynamicType()->Name(), tri->NbTriangles());
      }
      return deviation;
    }
  }
}

// `face_mesh_deviation` of the worst face of `shape`.
static double export_mesh_deviation(const TopoDS_Shape& shape, double limit, bool split_any) {
  double worst = 0.0;
  for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
    worst = std::max(worst, face_mesh_deviation(TopoDS::Face(ex.Current()), limit, split_any));
  }
  return worst;
}

// What BRepMesh is asked for when a mesh has to lie within `deflection` mm of the surface:
// 0.5 rad, and its surface control on for every surface kind.
IMeshTools_Parameters mesh_parameters(double deflection, bool parallel) {
  IMeshTools_Parameters params;
  params.Deflection = deflection;
  params.Angle = 0.5;
  params.DeflectionInterior = deflection;
  params.AngleInterior = 0.5;
  params.Relative = Standard_False;
  params.InParallel = parallel;
  params.ControlSurfaceDeflection = Standard_True;
  params.EnableControlSurfaceDeflectionAllSurfaces = Standard_True;
  return params;
}

// Whether the rounds of an export mesh (`mesh_for_export`) only grow, by the triangles of each:
// the next one, growing like the last, would hold more than 100,000 and 8 times those of the
// first. Of random splines, ellipses and letters, those that reach the bound late stay below this
// or have a round smaller than the one before.
static bool stuck_growing(const std::vector<double>& sizes) {
  const std::size_t n = sizes.size();
  if (n < 2) {
    return false;
  }
  const double size = sizes[n - 1], before = sizes[n - 2];
  if (size < before || (n > 2 && before < sizes[n - 3])) {
    return false;
  }
  return size * size > std::max(100000.0, 8.0 * sizes.front()) * before;
}

// Mesh `shape` IN PLACE for an exported mesh (STL, 3MF): every face's triangulation within
// `deflection` mm of its exact surface — the bound a CAD export tolerance promises (Rhino's
// "maximum distance, edge to surface"), MEASURED by `export_mesh_deviation`, not assumed.
// BRepMesh's linear deflection alone bounds the boundary edges' chords, but on a sphere or a
// torus its interior grid strays about twice as far (its surface control is off for analytic
// surfaces by default), so the control is switched on for every surface kind; a face still
// over the bound has every face interior meshed finer (then the boundary edges too) and the
// whole shape meshed again, a fixed number of times — deterministic. So is a shape with a face
// the mesher gave up on: with finer edges it mostly finds its triangles. Returns the measured
// deviation; a bound it cannot reach is an error, never a coarser mesh. `parallel` spreads the
// faces over OCCT's threads: the same mesh, for a shape nobody else meshes.
//
// The finer rounds can miss an inner side that spans several chords of a curved outline (an
// extruded ellipse, spline or letter): the new nodes go elsewhere, and each round holds up to
// four times the triangles of the one before. When all rounds fail, or are stuck like this
// (`stuck_growing`), the mesh starts again from the first parameters with the triangles over the
// bound split at their inner sides, on every surface. That needs a few triangles more than the
// first round.
double mesh_for_export(const TopoDS_Shape& shape, double deflection, bool parallel) {
  if (!std::isfinite(deflection) || deflection <= 0.0) {
    throw std::runtime_error("mesh: linear deflection must be positive and finite");
  }
  if (parallel) {
    settle_splines(shape);
  }
  double deviation = 0.0;
  for (const bool split_any : {false, true}) {
    if (split_any && std::getenv("DATUM_MESH_DEBUG")) {
      std::fprintf(stderr, "[mesh-debug]   export mesh starts again with split triangles (%.6f)\n",
                   deviation);
    }
    IMeshTools_Parameters params = mesh_parameters(deflection, parallel);
    double strayed = 0.0;
    std::vector<double> sizes;  // the triangles of each round
    for (int round = 0; round < 8; ++round) {
      BRepMesh_IncrementalMesh mesher(shape, params);
      deviation = export_mesh_deviation(shape, deflection, split_any);
      const bool holes = round < 4 && faces_without_triangles(shape) > 0;
      if (deviation <= deflection && !holes) {
        return deviation;
      }
      sizes.push_back(static_cast<double>(triangle_count(shape)));
      BRepTools::Clean(shape);
      if (!holes && !split_any && deviation > 0.5 * strayed && stuck_growing(sizes)) {
        break;
      }
      strayed = deviation;
      // Finer by the measured overshoot (with a margin; at least a tenth, at most a quarter
      // of the step at once), from scratch: the old triangulation would be kept as it is.
      const double f = holes ? 0.5 : std::clamp(0.9 * deflection / deviation, 0.25, 0.9);
      params.DeflectionInterior *= f;
      if (holes || split_any || round >= 2) {
        params.Deflection *= f;  // the interiors alone did not reach it: the boundary edges too
      }
    }
  }
  char msg[160];
  std::snprintf(msg, sizeof msg,
                "mesh: the triangulation stays %.4f mm from the surface, over the deflection "
                "%.4f mm, after 8 refinements",
                deviation, deflection);
  throw std::runtime_error(msg);
}

std::size_t OcctCtx::write_stl(std::size_t h, rust::Str path, double deflection) {
  try {
    // Require finiteness (a bare `> 0` lets +Infinity through, which makes the
    // mesher misbehave) as well as positivity.
    if (!std::isfinite(deflection) || deflection <= 0.0) {
      throw std::runtime_error("STL: linear deflection must be positive and finite");
    }
    const TopoDS_Shape& shape = at(h);
    // Mesh the shape in place (adds triangulations to its faces), every face within
    // `deflection` of its surface.
    mesh_for_export(shape, deflection);
    const std::size_t triangles = triangles_of(shape);
    StlAPI_Writer writer; // ASCII mode by default
    if (!writer.Write(shape, to_std(path).c_str())) {
      throw std::runtime_error("STL write failed");
    }
    return triangles;
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT STL export: ") +
                             e.GetMessageString());
  } catch (const std::exception&) {
    throw;  // already a clear std::runtime_error (e.g. a stale arena handle)
  } catch (...) {
    throw std::runtime_error("OCCT STL export: unknown C++ exception");
  }
}

void OcctCtx::triangulate(std::size_t h, double deflection,
                          rust::Vec<double>& out_positions,
                          rust::Vec<std::uint32_t>& out_indices) {
  try {
    // SAME guard + meshing as write_stl: a bare `> 0` lets +Infinity through and
    // makes the mesher misbehave, so require finiteness AND positivity.
    if (!std::isfinite(deflection) || deflection <= 0.0) {
      throw std::runtime_error(
          "triangulate: linear deflection must be positive and finite");
    }
    const TopoDS_Shape& shape = at(h);
    if (shape.IsNull()) {
      throw std::runtime_error("triangulate: base shape is null");
    }
    // Mesh the shape in place (adds triangulations to its faces) — exactly the
    // `mesh_for_export` pass write_stl runs, so this mesh matches the STL export.
    mesh_for_export(shape, deflection);
    triangles_of(shape);

    // Walk every face's triangulation IN KERNEL INDEX ORDER (TopExp over faces;
    // node/triangle 1-based index order within each face). This is deterministic for
    // a given deflection — no hash map, no kernel-pointer-order dependence. Each
    // face's local node list is rebased onto the growing global vertex buffer, the
    // face's TopLoc_Location transform is applied to every node, and a REVERSED face
    // has its triangle winding flipped so all outward normals stay consistent.
    for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
      const TopoDS_Face face = TopoDS::Face(ex.Current());
      TopLoc_Location loc;
      Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);
      if (tri.IsNull()) {
        continue; // a face with no triangulation contributes nothing
      }
      const gp_Trsf& trsf = loc.Transformation();
      const bool reversed = (face.Orientation() == TopAbs_REVERSED);

      // The index this face's local node 1 maps to in the global vertex buffer.
      // out_positions holds 3 doubles per vertex, so the current vertex count is
      // out_positions.size() / 3.
      const std::uint32_t base =
          static_cast<std::uint32_t>(out_positions.size() / 3);

      // Append this face's nodes (1-based), transformed into world space (mm).
      const int nb_nodes = tri->NbNodes();
      for (int i = 1; i <= nb_nodes; ++i) {
        gp_Pnt p = tri->Node(i);
        p.Transform(trsf);
        out_positions.push_back(p.X());
        out_positions.push_back(p.Y());
        out_positions.push_back(p.Z());
      }

      // Append this face's triangles (1-based local node indices -> global indices),
      // flipping the winding for a reversed face so the front face points outward.
      const int nb_tris = tri->NbTriangles();
      for (int i = 1; i <= nb_tris; ++i) {
        int n1 = 0, n2 = 0, n3 = 0;
        tri->Triangle(i).Get(n1, n2, n3);
        if (reversed) {
          std::swap(n2, n3);
        }
        // Local node indices are 1-based; rebase to 0-based then offset by `base`.
        out_indices.push_back(base + static_cast<std::uint32_t>(n1 - 1));
        out_indices.push_back(base + static_cast<std::uint32_t>(n2 - 1));
        out_indices.push_back(base + static_cast<std::uint32_t>(n3 - 1));
      }
    }
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT triangulate: ") +
                             e.GetMessageString());
  } catch (const std::exception&) {
    // Re-raise our own std::runtime_error (the guards above) unchanged so the
    // specific message reaches the Rust Err, rather than masking it as "unknown".
    throw;
  } catch (...) {
    throw std::runtime_error("OCCT triangulate: unknown C++ exception");
  }
}

// A PROVEN bound (mm) of how far a PLANAR face lies from its triangulation, independent of
// BRepMesh's own deflection figure; `false` when the face is not provably planar or its
// triangulation does not let the bound be proven (the caller then keeps BRepMesh's figure).
//
// Why: BRepMesh's figure for a B-spline face is the offset of the surface at a PARAMETRIC
// midpoint from the 3D chord's midpoint. On a skewed parametrization of a flat patch (a
// bilinear 2 x 2 pole patch over a trapezoid) that offset lies IN the plane — it measures
// the parametrization, not the distance — and reaches tenths of a millimetre, so the whole
// part lost its collision mesh. The bound, from geometry alone:
// - the surface is a plane, or a B-spline / Bezier patch whose every pole lies within
//   `pole_off` (at most `kPlanarTol`) of one plane — the patch lies in its poles' convex
//   hull, so within `pole_off` of it; every mesh node lies within `node_off` of it;
// - every triangle faces the same side of the plane (none folded or degenerate), so the
//   triangles cover, once, exactly the region their boundary loops enclose — the face's
//   edge polygons; a real face point outside that region lies between an edge polygon and
//   its edge, so within that edge's chord offset (sampled at three points per chord, with
//   BRepMesh's edge figure and the edge tolerance on top) of a triangle edge.
// So every point of the real face lies within pole_off + node_off + the worst edge offset
// (+ the face tolerance) of the triangulation (along the plane's normal, then in it).
// `out_normal` and `out_inplane` receive the two directions apart: the face and its triangles
// lie within `pole_off + node_off` of the plane (along its normal), and the real face's
// boundary within the worst edge offset of the triangles' (in the plane) — the face band of
// `datum_core::collide::FaceBand` (its tolerance is `face_tolerance`'s).
static bool planar_face_bound(const TopoDS_Face& face, const Handle(Geom_Surface)& surf,
                              const gp_Trsf& strsf, const Handle(Poly_Triangulation)& tri,
                              const TopLoc_Location& loc, const std::vector<gp_Pnt>& nodes,
                              double& out, double& out_normal, double& out_inplane) {
  // A patch whose poles leave one plane by more than this (mm) is not taken for planar.
  constexpr double kPlanarTol = 1.0e-3;
  if (surf.IsNull()) {
    return false;
  }
  const GeomAbs_SurfaceType ty = GeomAdaptor_Surface(surf).GetType();
  if (ty != GeomAbs_Plane && ty != GeomAbs_BSplineSurface && ty != GeomAbs_BezierSurface) {
    return false;
  }
  // The plane, and how far the surface can be from it: 0 for a plane, else the farthest
  // pole (the patch lies in its poles' convex hull).
  GeomAdaptor_Surface adaptor(surf);
  gp_Pln pln;
  double pole_off = 0.0;
  if (ty == GeomAbs_Plane) {
    pln = adaptor.Plane();
  } else {
    GeomLib_IsPlanarSurface planar(surf, kPlanarTol);
    if (!planar.IsPlanar()) {
      return false;
    }
    pln = planar.Plan();
    if (ty == GeomAbs_BSplineSurface) {
      const Handle(Geom_BSplineSurface) bs = adaptor.BSpline();
      if (bs.IsNull()) {
        return false;
      }
      for (int i = 1; i <= bs->NbUPoles(); ++i) {
        for (int j = 1; j <= bs->NbVPoles(); ++j) {
          pole_off = std::max(pole_off, pln.Distance(bs->Pole(i, j)));
        }
      }
    } else {
      const Handle(Geom_BezierSurface) bz = adaptor.Bezier();
      if (bz.IsNull()) {
        return false;
      }
      for (int i = 1; i <= bz->NbUPoles(); ++i) {
        for (int j = 1; j <= bz->NbVPoles(); ++j) {
          pole_off = std::max(pole_off, pln.Distance(bz->Pole(i, j)));
        }
      }
    }
    if (!(pole_off <= kPlanarTol)) {
      return false;
    }
  }
  pln.Transform(strsf);
  const gp_Dir n = pln.Axis().Direction();
  const int nb_nodes = tri->NbNodes();
  if (static_cast<int>(nodes.size()) != nb_nodes + 1) {
    return false;
  }
  double node_off = 0.0;
  for (int i = 1; i <= nb_nodes; ++i) {
    node_off = std::max(node_off, pln.Distance(nodes[static_cast<std::size_t>(i)]));
  }
  // Every triangle well-formed and on the same side of the plane.
  int side = 0;
  for (int i = 1; i <= tri->NbTriangles(); ++i) {
    int n1 = 0, n2 = 0, n3 = 0;
    tri->Triangle(i).Get(n1, n2, n3);
    if (n1 < 1 || n2 < 1 || n3 < 1 || n1 > nb_nodes || n2 > nb_nodes || n3 > nb_nodes) {
      return false;
    }
    const gp_Pnt& a = nodes[static_cast<std::size_t>(n1)];
    const gp_Vec c = gp_Vec(a, nodes[static_cast<std::size_t>(n2)])
                         .Crossed(gp_Vec(a, nodes[static_cast<std::size_t>(n3)]));
    const double len = c.Magnitude();
    const double s = c.Dot(gp_Vec(n));
    if (!(len > 1e-300) || !(std::fabs(s) >= 0.9 * len)) {
      return false;
    }
    const int sg = s > 0.0 ? 1 : -1;
    if (side == 0) {
      side = sg;
    } else if (sg != side) {
      return false;
    }
  }
  // The edge polygons against their edges.
  double edge_off = 0.0;
  for (TopExp_Explorer ee(face, TopAbs_EDGE); ee.More(); ee.Next()) {
    const TopoDS_Edge e = TopoDS::Edge(ee.Current());
    if (BRep_Tool::Degenerated(e)) {
      continue;
    }
    const Handle(Poly_PolygonOnTriangulation)& poly =
        BRep_Tool::PolygonOnTriangulation(e, tri, loc);
    if (poly.IsNull() || !poly->HasParameters() || poly->NbNodes() < 2) {
      return false;
    }
    const double etol = BRep_Tool::Tolerance(e);
    edge_off = std::max(edge_off, poly->Deflection() + etol);
    BRepAdaptor_Curve curve(e);
    for (int i = 1; i < poly->NbNodes(); ++i) {
      const int ia = poly->Node(i), ib = poly->Node(i + 1);
      if (ia < 1 || ib < 1 || ia > nb_nodes || ib > nb_nodes) {
        return false;
      }
      const gp_Pnt& pa = nodes[static_cast<std::size_t>(ia)];
      const gp_Pnt& pb = nodes[static_cast<std::size_t>(ib)];
      const double ta = poly->Parameter(i), tb = poly->Parameter(i + 1);
      const gp_Vec ab(pa, pb);
      const double ab2 = ab.SquareMagnitude();
      for (const double f : {0.25, 0.5, 0.75}) {
        const gp_Pnt p = curve.Value(ta + f * (tb - ta));
        const gp_Vec ap(pa, p);
        const double t = ab2 > 0.0 ? std::clamp(ap.Dot(ab) / ab2, 0.0, 1.0) : 0.0;
        const double d = p.Distance(pa.Translated(ab * t));
        if (!std::isfinite(d)) {
          return false;
        }
        edge_off = std::max(edge_off, d + etol);
      }
    }
  }
  out = pole_off + node_off + edge_off + BRep_Tool::Tolerance(face);
  out_normal = pole_off + node_off;
  out_inplane = edge_off;
  return std::isfinite(out) && std::isfinite(out_normal) && std::isfinite(out_inplane);
}

// How far an edge's 3D curve over [t0, t1] (its own frame) strays ACROSS the line through
// `a` along the unit `e`, and whether it runs MONOTONE along `e` (its projection on the line
// never turning back), PROVEN: a line exactly; a circle by its sagitta (monotone below a half
// turn); a non-rational B-spline or Bézier by the convex hull of the control points of its
// piece over [t0, t1] (`Segment`, exact knot insertion): every curve point is a convex
// combination of them, so lies within their largest distance from the line, and the
// projection's derivative is a non-negative combination of the control polygon's legs'
// projections, so all of those `≥ 0` make it monotone. The piece is cut in `parts` equal
// sub-pieces first (their hulls hug the curve closer). `false`: no such bound.
static bool chord_hull(const Handle(Geom_Curve)& curve_in, const gp_Trsf& t, double t0,
                       double t1, const gp_Pnt& a, const gp_Vec& e, int parts, double& across,
                       bool& monotone) {
  across = 0.0;
  monotone = true;
  Handle(Geom_Curve) curve = curve_in;
  for (int k = 0; k < 4 && !curve.IsNull(); ++k) {
    Handle(Geom_TrimmedCurve) tr = Handle(Geom_TrimmedCurve)::DownCast(curve);
    if (tr.IsNull()) break;
    curve = tr->BasisCurve();
  }
  if (curve.IsNull()) return false;
  const double lo = std::min(t0, t1), hi = std::max(t0, t1);
  const double sign = t1 >= t0 ? 1.0 : -1.0;
  const auto dist = [&](const gp_Pnt& q) {
    const gp_Vec aq(a, q);
    const double along = aq.Dot(e);
    return std::sqrt(std::max(0.0, aq.SquareMagnitude() - along * along));
  };
  GeomAdaptor_Curve ad(curve);
  switch (ad.GetType()) {
    case GeomAbs_Line: {
      gp_Pnt p0 = curve->Value(t0), p1 = curve->Value(t1);
      p0.Transform(t);
      p1.Transform(t);
      across = std::max(dist(p0), dist(p1)) + 1e-12 * (1.0 + gp_Vec(p0, p1).Magnitude());
      monotone = gp_Vec(p0, p1).Dot(e) >= 0.0;
      return std::isfinite(across);
    }
    case GeomAbs_Circle: {
      const double r = std::fabs(ad.Circle().Radius()) * std::fabs(t.ScaleFactor());
      const double dth = hi - lo;
      if (!(dth < M_PI)) return false;
      gp_Pnt p0 = curve->Value(t0), p1 = curve->Value(t1);
      p0.Transform(t);
      p1.Transform(t);
      // The arc lies within its sagitta of its own chord, whose ends lie within `dist` of
      // the line.
      across = r * (1.0 - std::cos(0.5 * dth)) + std::max(dist(p0), dist(p1)) + 1e-12 * r;
      monotone = gp_Vec(p0, p1).Dot(e) > 0.0;
      return std::isfinite(across);
    }
    case GeomAbs_BSplineCurve:
    case GeomAbs_BezierCurve:
      break;
    default:
      return false;
  }
  Handle(Geom_BSplineCurve) bs = Handle(Geom_BSplineCurve)::DownCast(curve);
  if (bs.IsNull()) {
    Handle(Geom_BezierCurve) bz = Handle(Geom_BezierCurve)::DownCast(curve);
    if (bz.IsNull() || bz->IsRational()) return false;
    TColgp_Array1OfPnt poles(1, bz->NbPoles());
    bz->Poles(poles);
    TColStd_Array1OfReal knots(1, 2);
    TColStd_Array1OfInteger mults(1, 2);
    knots(1) = 0.0;
    knots(2) = 1.0;
    mults(1) = mults(2) = bz->Degree() + 1;
    bs = new Geom_BSplineCurve(poles, knots, mults, bz->Degree());
  }
  if (bs->IsRational() || bs->IsPeriodic()) return false;
  if (!(hi > lo)) return true;
  try {
    for (int m = 0; m < parts; ++m) {
      const double a0 = lo + (hi - lo) * m / parts;
      const double a1 = m + 1 == parts ? hi : lo + (hi - lo) * (m + 1) / parts;
      Handle(Geom_BSplineCurve) piece = Handle(Geom_BSplineCurve)::DownCast(bs->Copy());
      piece->Segment(a0, a1);
      const int n = piece->NbPoles();
      gp_Pnt prev;
      for (int i = 1; i <= n; ++i) {
        gp_Pnt q = piece->Pole(i);
        q.Transform(t);
        across = std::max(across, dist(q));
        if (i > 1 && sign * gp_Vec(prev, q).Dot(e) < 0.0) monotone = false;
        prev = q;
      }
    }
  } catch (const Standard_Failure&) {
    return false;
  }
  // (a margin for the rounding of the knot insertion)
  across += 1e-9;
  return std::isfinite(across);
}

// A PROVEN bound on how far a face's real boundary and its edge polygons lie from each other:
// per chord [P_a, P_b] of a polygon, over [t_a, t_b] of the edge's curve C, the curve runs
// monotone along the chord and so is matched to it point by point within its distance across
// it (`chord_hull`), its ends within `|C(t) - P|` of the chord's; plus the edge's tolerance.
// `false`: no bound (a missing polygon or 3D curve, an unsupported curve, a chord not shown
// monotone).
static bool proven_edge_offset(const TopoDS_Face& face, const Handle(Poly_Triangulation)& tri,
                               const TopLoc_Location& loc, const std::vector<gp_Pnt>& nodes,
                               double& out) {
  const int nb_nodes = tri->NbNodes();
  double edge_off = 0.0;
  for (TopExp_Explorer ee(face, TopAbs_EDGE); ee.More(); ee.Next()) {
    const TopoDS_Edge e = TopoDS::Edge(ee.Current());
    if (BRep_Tool::Degenerated(e)) {
      continue;
    }
    const Handle(Poly_PolygonOnTriangulation)& poly =
        BRep_Tool::PolygonOnTriangulation(e, tri, loc);
    if (poly.IsNull() || !poly->HasParameters() || poly->NbNodes() < 2) {
      return false;
    }
    TopLoc_Location cloc;
    double cf = 0.0, cl = 0.0;
    const Handle(Geom_Curve) geom = BRep_Tool::Curve(e, cloc, cf, cl);
    if (geom.IsNull()) {
      return false;
    }
    const gp_Trsf ctrsf = cloc.Transformation();
    const double etol = BRep_Tool::Tolerance(e);
    for (int i = 1; i < poly->NbNodes(); ++i) {
      const int ia = poly->Node(i), ib = poly->Node(i + 1);
      if (ia < 1 || ib < 1 || ia > nb_nodes || ib > nb_nodes) {
        return false;
      }
      const gp_Pnt& pa = nodes[static_cast<std::size_t>(ia)];
      const gp_Pnt& pb = nodes[static_cast<std::size_t>(ib)];
      const double ta = poly->Parameter(i), tb = poly->Parameter(i + 1);
      gp_Pnt ca = geom->Value(ta), cb = geom->Value(tb);
      ca.Transform(ctrsf);
      cb.Transform(ctrsf);
      const double ends = std::max(ca.Distance(pa), cb.Distance(pb));
      const gp_Vec ab(pa, pb);
      const double len = ab.Magnitude();
      if (!(len > 1e-9)) {
        // A point-like chord: the curve within its hull's reach of P_a in any direction.
        double across = 0.0;
        bool mono = true;
        double reach = 0.0;
        for (const gp_Vec& dir : {gp_Vec(1, 0, 0), gp_Vec(0, 1, 0), gp_Vec(0, 0, 1)}) {
          if (!chord_hull(geom, ctrsf, ta, tb, pa, dir, 1, across, mono)) {
            return false;
          }
          reach = std::max(reach, across);
        }
        edge_off = std::max(edge_off, 2.0 * reach + ends + etol);
        continue;
      }
      const gp_Vec dir = ab / len;
      double across = 0.0;
      bool mono = false;
      bool ok = chord_hull(geom, ctrsf, ta, tb, pa, dir, 1, across, mono);
      if (ok && (!mono || across > 1e-3)) {
        // Sub-pieces hug the curve closer.
        double across8 = 0.0;
        bool mono8 = false;
        if (chord_hull(geom, ctrsf, ta, tb, pa, dir, 8, across8, mono8) && mono8) {
          across = mono ? std::min(across, across8) : across8;
          mono = true;
        }
      }
      if (!ok || !mono) {
        return false;
      }
      // The arc's points within `across` of the chord's line, matched to the chord's points
      // monotonically; the ends' feet within `ends` of P_a, P_b.
      const double off = across + 2.0 * ends;
      if (!std::isfinite(off)) {
        return false;
      }
      edge_off = std::max(edge_off, off + etol);
    }
  }
  out = edge_off;
  return std::isfinite(out);
}

// Bounds of the SECOND DERIVATIVES of a surface over a box of its parameters: `a` ≥ |S_uu|,
// `b` ≥ |S_uv|, `c` ≥ |S_vv| everywhere in [u0, u1] x [v0, v1]. Built once per face
// (`SecondDerivatives::make`), asked once per triangle; `kind == kNone`: the surface has no
// such bound here (a rational or periodic B-spline, another kind of surface).
//
// - a non-rational, non-periodic B-SPLINE: cut into CELLS (every knot span split into equal
//   parts about the size of the face's triangles); a cell's patch (`Segment`, exact knot
//   insertion) is one Bézier patch, its second-derivative surfaces Bézier patches too, with
//   control points from the poles' differences (Piegl & Tiller, the derivative of a
//   B-spline); each is a convex combination of those control points (the Bernstein bases are
//   non-negative and sum to one), so their largest norm bounds it over the cell — and over a
//   box, the largest over the cells the box meets. A cell small against the knot span makes
//   the bound tight (the control net converges to the derivative under subdivision);
// - a CYLINDER (|S_uu| = R), a CONE (S = O + (R + v sin α)(cos u X + sin u Y) + v cos α Z:
//   |S_uu| = |R + v sin α|, |S_uv| = |sin α|, S_vv = 0), a SPHERE (each ≤ R) and a TORUS
//   (|S_uu| ≤ R + r, |S_uv| ≤ r, |S_vv| = r), in closed form.
// Every bound includes the surface's location (an elementary surface's its scale factor, a
// B-spline cell's control vectors moved by it).
struct SecondDerivatives {
  enum Kind { kNone, kBSpline, kCylinder, kCone, kSphere, kTorus } kind = kNone;
  // A B-spline cell: its second-derivative control vectors (the surface's location applied)
  // and their largest norms; filled when first asked for.
  struct Cell {
    bool done = false;
    double a = 0.0, b = 0.0, c = 0.0;
    std::vector<gp_Vec> uu, uv, vv;
  };
  // B-spline: the cells' breaks; per cell (row-major, u outer).
  Handle(Geom_BSplineSurface) bs;
  gp_Trsf trsf;
  std::vector<double> ub, vb;
  mutable std::vector<Cell> cells;
  // Elementary surfaces.
  double r1 = 0.0, r2 = 0.0, sin_a = 0.0;
  double scale = 1.0;
  // An elementary surface's axes in the world (unit; the location's rotation applied, its
  // scale in `scale`).
  gp_Vec ax, ay, az;

  void set_axes(const gp_Ax3& pos) {
    const gp_Vec x(pos.XDirection()), y(pos.YDirection()), z(pos.Direction());
    const double k = scale > 0.0 ? 1.0 / scale : 0.0;
    ax = x.Transformed(trsf) * k;
    ay = y.Transformed(trsf) * k;
    az = z.Transformed(trsf) * k;
  }

  // The range [lo, hi] of `a cos t + b sin t` over [t0, t1] (with a rounding margin).
  static void sinusoid(double a, double b, double t0, double t1, double& lo, double& hi) {
    const double r = std::sqrt(a * a + b * b);
    const double m = 1e-12 * r + 1e-300;
    if (!(t1 - t0 < 2.0 * M_PI)) {
      lo = -r - m;
      hi = r + m;
      return;
    }
    const auto f = [&](double t) { return a * std::cos(t) + b * std::sin(t); };
    lo = std::min(f(t0), f(t1));
    hi = std::max(f(t0), f(t1));
    const double phi = std::atan2(b, a);
    // The extrema at t = phi + k pi: r for even k, -r for odd.
    const double k0 = std::ceil((t0 - phi) / M_PI), k1 = std::floor((t1 - phi) / M_PI);
    for (double k = k0; k <= k1 && k <= k0 + 3.0; k += 1.0) {
      const double v = (static_cast<long long>(k) % 2 == 0) ? r : -r;
      lo = std::min(lo, v);
      hi = std::max(hi, v);
    }
    lo -= m;
    hi += m;
  }
  static double maxabs(double lo, double hi) { return std::max(std::fabs(lo), std::fabs(hi)); }
  static double minabs(double lo, double hi) {
    return (lo <= 0.0 && hi >= 0.0) ? 0.0 : std::min(std::fabs(lo), std::fabs(hi));
  }

  // `projected` for an elementary surface, in closed form: with ρ(u) = cos u X + sin u Y and
  // ρ'(u), both unit and across Z, the second derivatives are
  // - cylinder: S_uu = -R ρ;
  // - cone: S_uu = -(R + v sin α) ρ, S_uv = sin α ρ';
  // - sphere: S_uu = -R cos v ρ, S_uv = -R sin v ρ', S_vv = -R (cos v ρ + sin v Z);
  // - torus: S_uu = -(R + r cos v) ρ, S_uv = -r sin v ρ', S_vv = -r (cos v ρ + sin v Z);
  // `d · ρ(u)` is a sinusoid in u (its range over the box exact, `sinusoid`), and the part of a
  // unit ρ across a unit `e` is √(1 - (e · ρ)²).
  bool elementary_projected(double u0, double u1, double v0, double v1, const gp_Vec& nrm,
                            const gp_Vec (&dir)[3], double (&n)[3], double (&q)[3][3]) const {
    double lo = 0.0, hi = 0.0;
    sinusoid(nrm.Dot(ax), nrm.Dot(ay), u0, u1, lo, hi);
    const double rho_n = maxabs(lo, hi);
    sinusoid(nrm.Dot(ay), -nrm.Dot(ax), u0, u1, lo, hi);
    const double drho_n = maxabs(lo, hi);
    double rho_q[3], drho_q[3];
    for (int e = 0; e < 3; ++e) {
      sinusoid(dir[e].Dot(ax), dir[e].Dot(ay), u0, u1, lo, hi);
      const double m1 = std::min(1.0, minabs(lo, hi));
      rho_q[e] = std::sqrt(std::max(0.0, 1.0 - m1 * m1)) + 1e-9;
      sinusoid(dir[e].Dot(ay), -dir[e].Dot(ax), u0, u1, lo, hi);
      const double m2 = std::min(1.0, minabs(lo, hi));
      drho_q[e] = std::sqrt(std::max(0.0, 1.0 - m2 * m2)) + 1e-9;
    }
    const double nz = std::fabs(nrm.Dot(az));
    double cos_lo = 0.0, cos_hi = 0.0, sin_lo = 0.0, sin_hi = 0.0;
    sinusoid(1.0, 0.0, v0, v1, cos_lo, cos_hi);
    sinusoid(0.0, 1.0, v0, v1, sin_lo, sin_hi);
    const double cv = maxabs(cos_lo, cos_hi), sv = maxabs(sin_lo, sin_hi);
    double kuu = 0.0, kuv = 0.0, kvv = 0.0;  // the amplitudes
    double vv_n = 0.0;                        // |n · S_vv| / kvv
    switch (kind) {
      case kCylinder:
        kuu = std::fabs(r1);
        break;
      case kCone:
        kuu = std::max(std::fabs(r1 + v0 * sin_a), std::fabs(r1 + v1 * sin_a));
        kuv = std::fabs(sin_a);
        break;
      case kSphere:
        kuu = std::fabs(r1) * cv;
        kuv = std::fabs(r1) * sv;
        kvv = std::fabs(r1);
        vv_n = std::min(1.0, cv * rho_n + sv * nz);
        break;
      case kTorus:
        kuu = std::max(std::fabs(r1 + r2 * cos_lo), std::fabs(r1 + r2 * cos_hi));
        kuv = std::fabs(r2) * sv;
        kvv = std::fabs(r2);
        vv_n = std::min(1.0, cv * rho_n + sv * nz);
        break;
      default:
        return false;
    }
    n[0] = scale * kuu * rho_n;
    n[1] = scale * kuv * drho_n;
    n[2] = scale * kvv * vv_n;
    for (int e = 0; e < 3; ++e) {
      q[e][0] = scale * kuu * rho_q[e];
      q[e][1] = scale * kuv * drho_q[e];
      q[e][2] = scale * kvv;
    }
    for (int k = 0; k < 3; ++k) {
      if (!std::isfinite(n[k])) return false;
      for (int e = 0; e < 3; ++e) {
        if (!std::isfinite(q[e][k])) return false;
      }
    }
    return true;
  }

  // The second-derivative control nets of a single-span (Bézier) patch, each vector moved by
  // `t`, and their largest norms: over the patch every second derivative is a convex
  // combination of its net's vectors. `false`: a non-finite value.
  static bool net_vectors(const Handle(Geom_BSplineSurface)& s, const gp_Trsf& t, Cell& out) {
    out.uu.clear();
    out.uv.clear();
    out.vv.clear();
    const int p = s->UDegree(), q = s->VDegree();
    const int nu = s->NbUPoles(), nv = s->NbVPoles();
    TColStd_Array1OfReal uk(1, nu + p + 1), vk(1, nv + q + 1);
    s->UKnotSequence(uk);
    s->VKnotSequence(vk);
    std::vector<double> U, V;
    for (int i = uk.Lower(); i <= uk.Upper(); ++i) U.push_back(uk(i));
    for (int i = vk.Lower(); i <= vk.Upper(); ++i) V.push_back(vk(i));
    auto P = [&](int i, int j) { return gp_Vec(s->Pole(i + 1, j + 1).XYZ()); };
    // First derivative nets (0-based): Du_i = p (P_{i+1} - P_i) / (U[i+p+1] - U[i+1]).
    auto du_at = [&](int i, int j) {
      const double den = U[i + p + 1] - U[i + 1];
      return den > 0.0 ? (P(i + 1, j) - P(i, j)) * (p / den) : gp_Vec(0, 0, 0);
    };
    auto dv_at = [&](int i, int j) {
      const double den = V[j + q + 1] - V[j + 1];
      return den > 0.0 ? (P(i, j + 1) - P(i, j)) * (q / den) : gp_Vec(0, 0, 0);
    };
    // Second: Duu_i = (p-1)(Du_{i+1} - Du_i) / (U[i+p+1] - U[i+2]); likewise in v; the mixed
    // one the v-difference of the u-net.
    if (p >= 2) {
      for (int i = 0; i + 2 < nu; ++i) {
        const double den = U[i + p + 1] - U[i + 2];
        if (den <= 0.0) continue;
        for (int j = 0; j < nv; ++j) {
          out.uu.push_back((du_at(i + 1, j) - du_at(i, j)) * ((p - 1) / den));
        }
      }
    }
    if (q >= 2) {
      for (int i = 0; i < nu; ++i) {
        for (int j = 0; j + 2 < nv; ++j) {
          const double den = V[j + q + 1] - V[j + 2];
          if (den <= 0.0) continue;
          out.vv.push_back((dv_at(i, j + 1) - dv_at(i, j)) * ((q - 1) / den));
        }
      }
    }
    if (p >= 1 && q >= 1) {
      for (int i = 0; i + 1 < nu; ++i) {
        for (int j = 0; j + 1 < nv; ++j) {
          const double den = V[j + q + 1] - V[j + 1];
          if (den <= 0.0) continue;
          out.uv.push_back((du_at(i, j + 1) - du_at(i, j)) * (q / den));
        }
      }
    }
    const auto norms = [&t](std::vector<gp_Vec>& vs) {
      double m = 0.0;
      for (gp_Vec& v : vs) {
        v.Transform(t);
        m = std::max(m, v.Magnitude());
      }
      return m;
    };
    out.a = norms(out.uu);
    out.b = norms(out.uv);
    out.c = norms(out.vv);
    out.done = true;
    return std::isfinite(out.a) && std::isfinite(out.b) && std::isfinite(out.c);
  }

  // The breaks of one direction: every knot span of positive length split into parts of
  // about `target` (at most `max_split` each).
  static std::vector<double> breaks(const TColStd_Array1OfReal& knots, double target,
                                    int max_split) {
    std::vector<double> out;
    for (int i = knots.Lower(); i < knots.Upper(); ++i) {
      const double k0 = knots(i), k1 = knots(i + 1);
      if (!(k1 > k0)) continue;
      const double len = k1 - k0;
      int n = target > 0.0 ? static_cast<int>(std::ceil(len / target)) : 1;
      n = std::clamp(n, 1, max_split);
      // Parts no finer than the knot-insertion tolerance allows.
      while (n > 1 && len / n < 1e3 * Precision::PConfusion()) --n;
      if (out.empty()) out.push_back(k0);
      for (int k = 1; k < n; ++k) out.push_back(k0 + len * k / n);
      out.push_back(k1);
    }
    return out;
  }

  // `du`, `dv`: the size the cells should have (the face's triangles' parameter extents).
  static SecondDerivatives make(const Handle(Geom_Surface)& surf_in, double du, double dv,
                                const gp_Trsf& trsf) {
    SecondDerivatives d;
    d.trsf = trsf;
    d.scale = std::fabs(trsf.ScaleFactor());
    if (!std::isfinite(d.scale)) {
      return d;
    }
    Handle(Geom_Surface) surf = surf_in;
    // A rectangular trim keeps its basis surface's parametrization.
    for (int k = 0; k < 4 && !surf.IsNull(); ++k) {
      Handle(Geom_RectangularTrimmedSurface) tr =
          Handle(Geom_RectangularTrimmedSurface)::DownCast(surf);
      if (tr.IsNull()) {
        break;
      }
      surf = tr->BasisSurface();
    }
    if (surf.IsNull()) {
      return d;
    }
    GeomAdaptor_Surface ad(surf);
    switch (ad.GetType()) {
      case GeomAbs_Cylinder:
        d.kind = kCylinder;
        d.r1 = ad.Cylinder().Radius();
        d.set_axes(ad.Cylinder().Position());
        return d;
      case GeomAbs_Cone:
        d.kind = kCone;
        d.r1 = ad.Cone().RefRadius();
        d.sin_a = std::sin(ad.Cone().SemiAngle());
        d.set_axes(ad.Cone().Position());
        return d;
      case GeomAbs_Sphere:
        d.kind = kSphere;
        d.r1 = ad.Sphere().Radius();
        d.set_axes(ad.Sphere().Position());
        return d;
      case GeomAbs_Torus:
        d.kind = kTorus;
        d.r1 = ad.Torus().MajorRadius();
        d.r2 = ad.Torus().MinorRadius();
        d.set_axes(ad.Torus().Position());
        return d;
      case GeomAbs_BSplineSurface:
        break;
      default:
        return d;
    }
    Handle(Geom_BSplineSurface) bs = Handle(Geom_BSplineSurface)::DownCast(surf);
    if (bs.IsNull() || bs->IsURational() || bs->IsVRational() || bs->IsUPeriodic() ||
        bs->IsVPeriodic()) {
      return d;
    }
    TColStd_Array1OfReal uk(1, bs->NbUKnots()), vk(1, bs->NbVKnots());
    bs->UKnots(uk);
    bs->VKnots(vk);
    // At most 64 parts per span and about 16000 cells per face.
    int su = 64, sv = 64;
    for (;;) {
      d.ub = breaks(uk, du, su);
      d.vb = breaks(vk, dv, sv);
      const double n = static_cast<double>(d.ub.size()) * static_cast<double>(d.vb.size());
      if (n <= 16384.0 || (su == 1 && sv == 1)) break;
      su = std::max(1, su / 2);
      sv = std::max(1, sv / 2);
    }
    if (d.ub.size() < 2 || d.vb.size() < 2) {
      return d;
    }
    d.cells.assign((d.ub.size() - 1) * (d.vb.size() - 1), Cell{});
    d.bs = bs;
    d.kind = kBSpline;
    return d;
  }

  // The cell index range [i0, i1] of `breaks` a parameter interval [t0, t1] meets; `false`:
  // it leaves the domain by more than the parametric confusion.
  static bool cell_range(const std::vector<double>& br, double t0, double t1, std::size_t& i0,
                         std::size_t& i1) {
    const double tol = Precision::PConfusion();
    if (!(t0 >= br.front() - tol && t1 <= br.back() + tol)) {
      return false;
    }
    auto idx = [&](double t) {
      const auto it = std::upper_bound(br.begin(), br.end(), t);
      const std::ptrdiff_t k = (it - br.begin()) - 1;
      return static_cast<std::size_t>(
          std::clamp<std::ptrdiff_t>(k, 0, static_cast<std::ptrdiff_t>(br.size()) - 2));
    };
    i0 = idx(t0);
    i1 = idx(t1);
    // A box ending exactly on a break needs only the cell below it.
    if (i1 > i0 && t1 <= br[i1]) --i1;
    return true;
  }

  const Cell* cell(std::size_t i, std::size_t j) const {
    Cell& c = cells[i * (vb.size() - 1) + j];
    if (!c.done) {
      try {
        Handle(Geom_BSplineSurface) piece = Handle(Geom_BSplineSurface)::DownCast(bs->Copy());
        piece->Segment(ub[i], ub[i + 1], vb[j], vb[j + 1]);
        if (!net_vectors(piece, trsf, c)) {
          return nullptr;
        }
      } catch (const Standard_Failure&) {
        return nullptr;  // no patch: no bound
      }
    }
    return &c;
  }

  bool bounds(double u0, double u1, double v0, double v1, double& a, double& b,
              double& c) const {
    a = b = c = 0.0;
    switch (kind) {
      case kNone:
        return false;
      case kCylinder:
        a = std::fabs(r1) * scale;
        return std::isfinite(a);
      case kCone:
        a = std::max(std::fabs(r1 + v0 * sin_a), std::fabs(r1 + v1 * sin_a)) * scale;
        b = std::fabs(sin_a) * scale;
        return std::isfinite(a) && std::isfinite(b);
      case kSphere:
        a = b = c = std::fabs(r1) * scale;
        return std::isfinite(a);
      case kTorus:
        a = (std::fabs(r1) + std::fabs(r2)) * scale;
        b = c = std::fabs(r2) * scale;
        return std::isfinite(a) && std::isfinite(b);
      case kBSpline:
        break;
    }
    std::size_t i0 = 0, i1 = 0, j0 = 0, j1 = 0;
    if (!cell_range(ub, u0, u1, i0, i1) || !cell_range(vb, v0, v1, j0, j1)) {
      return false;
    }
    for (std::size_t i = i0; i <= i1; ++i) {
      for (std::size_t j = j0; j <= j1; ++j) {
        const Cell* cb = cell(i, j);
        if (cb == nullptr) {
          return false;
        }
        a = std::max(a, cb->a);
        b = std::max(b, cb->b);
        c = std::max(c, cb->c);
      }
    }
    return std::isfinite(a) && std::isfinite(b) && std::isfinite(c);
  }

  // The second-derivative bounds PROJECTED, over the box: `n[k]` ≥ |nrm · D_k| (`nrm` a unit
  // vector) and `q[e][k]` ≥ |D_k - (dir_e · D_k) dir_e| (the part across each unit `dir_e`),
  // k = uu, uv, vv. A projection is linear and the norm convex, so over a B-spline cell the
  // largest over its control vectors bounds it; an elementary surface takes the full norms.
  bool projected(double u0, double u1, double v0, double v1, const gp_Vec& nrm,
                 const gp_Vec (&dir)[3], double (&n)[3], double (&q)[3][3]) const {
    for (int k = 0; k < 3; ++k) {
      n[k] = 0.0;
      for (int e = 0; e < 3; ++e) q[e][k] = 0.0;
    }
    if (kind == kNone) {
      return false;
    }
    if (kind != kBSpline) {
      return elementary_projected(u0, u1, v0, v1, nrm, dir, n, q);
    }
    std::size_t i0 = 0, i1 = 0, j0 = 0, j1 = 0;
    if (!cell_range(ub, u0, u1, i0, i1) || !cell_range(vb, v0, v1, j0, j1)) {
      return false;
    }
    for (std::size_t i = i0; i <= i1; ++i) {
      for (std::size_t j = j0; j <= j1; ++j) {
        const Cell* cb = cell(i, j);
        if (cb == nullptr) {
          return false;
        }
        const std::vector<gp_Vec>* nets[3] = {&cb->uu, &cb->uv, &cb->vv};
        for (int k = 0; k < 3; ++k) {
          for (const gp_Vec& v : *nets[k]) {
            n[k] = std::max(n[k], std::fabs(nrm.Dot(v)));
            const double v2 = v.SquareMagnitude();
            for (int e = 0; e < 3; ++e) {
              const double along = dir[e].Dot(v);
              // (with a margin for the rounding of the difference)
              q[e][k] = std::max(q[e][k], std::sqrt(std::max(0.0, v2 - along * along)) +
                                              1e-7 * std::sqrt(v2));
            }
          }
        }
      }
    }
    for (int k = 0; k < 3; ++k) {
      if (!std::isfinite(n[k])) return false;
      for (int e = 0; e < 3; ++e) {
        if (!std::isfinite(q[e][k])) return false;
      }
    }
    return true;
  }
};

// A second, local proof for a triangle with a loose derivative bound (e.g.
// spanning a long straight and part of a turn). Divide both the parameter
// triangle and the flat triangle into four, using UV edge midpoints on one
// and their closest points on the corresponding chords on the other. The
// four smaller triangles cover each parent exactly, even when the matched
// points aren't at half chord. The same Taylor bound as below on each pair
// proves the two-sided distance. These are proof subdivisions only, without
// moving or adding a mesh vertex. Failure falls back to actual refinement.
struct PatchVertex {
  gp_Pnt2d uv;
  gp_Pnt p;
  double error;
};

static bool certify_patch(const SecondDerivatives& sd, const Handle(Geom_Surface)& surf,
                          const gp_Trsf& trsf, const PatchVertex& a, const PatchVertex& b,
                          const PatchVertex& c, double limit, int depth, int& work,
                          double& worst) {
  if (--work < 0) return false;
  const double u0 = std::min({a.uv.X(), b.uv.X(), c.uv.X()});
  const double u1 = std::max({a.uv.X(), b.uv.X(), c.uv.X()});
  const double v0 = std::min({a.uv.Y(), b.uv.Y(), c.uv.Y()});
  const double v1 = std::max({a.uv.Y(), b.uv.Y(), c.uv.Y()});
  double uu, uv, vv;
  if (!sd.bounds(u0, u1, v0, v1, uu, uv, vv)) return false;
  const double du = u1 - u0, dv = v1 - v0;
  const double bound = std::max({a.error, b.error, c.error}) +
                       0.125 * (uu * du * du + 2.0 * uv * du * dv + vv * dv * dv);
  if (bound <= limit) {
    worst = std::max(worst, bound);
    return true;
  }
  if (depth == 0) return false;
  auto midpoint = [&](const PatchVertex& x, const PatchVertex& y) {
    const gp_Pnt2d w((x.uv.XY() + y.uv.XY()) * 0.5);
    const gp_Pnt sp = surf->Value(w.X(), w.Y()).Transformed(trsf);
    const gp_Vec chord(x.p, y.p);
    const double d2 = chord.SquareMagnitude();
    const double t = d2 > 0 ? std::clamp(chord.Dot(gp_Vec(x.p, sp)) / d2, 0.0, 1.0) : 0.5;
    const auto p = x.p.Translated(chord * t);
    return PatchVertex{w, p, p.Distance(sp)};
  };
  const auto ab = midpoint(a, b), bc = midpoint(b, c), ca = midpoint(c, a);
  if (!(ab.error <= limit && bc.error <= limit && ca.error <= limit)) return false;
  return certify_patch(sd, surf, trsf, a, ab, ca, limit, depth - 1, work, worst) &&
         certify_patch(sd, surf, trsf, b, bc, ab, limit, depth - 1, work, worst) &&
         certify_patch(sd, surf, trsf, c, ca, bc, limit, depth - 1, work, worst) &&
         certify_patch(sd, surf, trsf, ab, bc, ca, limit, depth - 1, work, worst);
}

// A PROVEN bound on how far a CURVED face's real surface and its triangulation lie from each
// other — in place of BRepMesh's own figure, which on a skewed parametrization (a sweep's
// ruled B-spline wall, degree 1 across and long along the path) measures the parametric
// offset, not the distance, and refuses the whole part's collision mesh at a tenth of a
// millimetre while the surface lies within thousandths of its triangles. The bound:
// - every triangle's nodes lie within `node_err` of their surface points `S(w_i)`;
// - per triangle the smaller of two bounds, each covering both ways at once (every surface
//   point over the parameter triangle within it of the mesh, every point of the triangle
//   within it of the surface):
//   - PARAMETRIC: a point `w = Σ λ_i w_i` maps to `S(w)` and to the mesh point `M = Σ λ_i
//     P_i`; by Taylor at `w`, `S(w_i) = S(w) + DS(w)(w_i - w) + R_i` with `|R_i| ≤ ½ (A Δu_i²
//     + 2B |Δu_i Δv_i| + C Δv_i²)`, `(Δu_i, Δv_i) = w_i - w` (`A`, `B`, `C`: the second-
//     derivative bounds over the parameter box, [`SecondDerivatives`]; the segment from `w` to
//     `w_i` lies in the triangle), and the linear terms cancel (`Σ λ_i (w_i - w) = 0`):
//     `|S(w) - M| ≤ Σ λ_i |R_i|`. `Σ λ_i Δu_i²` is the variance of the nodes' u under the
//     weights λ, at most `du² / 4` (Popoviciu), likewise in v, and `Σ λ_i |Δu_i Δv_i| ≤ (du /
//     2)(dv / 2)` (Cauchy-Schwarz): `|S(w) - M| ≤ ⅛ (A du² + 2B du dv + C dv²)`;
//   - GEOMETRIC, for a skewed parametrization whose points slide along the surface far from
//     `M` while the surface stays close to the triangle: (a) the distance from the triangle's
//     PLANE, `g(w) = n · (S(w) - P_0)`, by the same Taylor argument on the scalar `g` with the
//     bounds of `n · S_uu`, ... (`SecondDerivatives::projected`): `|g| ≤ G`; (b) each EDGE
//     curve `S(w_i + t (w_j - w_i))` runs monotone along its chord (its slope at `t = 0` larger
//     than its second derivative can take back) and so is matched point by point to the
//     chord within `F` (its offset across the chord, ⅛ of the bound on the second
//     derivative's part across it, and its ends' node errors); (c) the projection of the
//     patch onto the plane is a local homeomorphism (its Jacobian at the centroid farther
//     from singular than the second derivatives let it change, Weyl). Then the projected
//     patch's outline lies within `F` of the triangle's, so by degree theory it covers every
//     point of the triangle farther than `F` from its sides (one at most `2F` from a surface
//     point on an edge) and, being open inside (c), lies within `F` of the triangle:
//     `max(G + F, 2F)`;
// - the real face's boundary against its edge polygons, PROVEN per chord
//   (`proven_edge_offset`), and the face's tolerance on top.
// `false`: no bound (an unsupported surface, missing UV nodes or polygons) — the caller keeps
// BRepMesh's figure (and with it the refusal / the kernel).
static bool curved_face_bound(const TopoDS_Face& face, const Handle(Geom_Surface)& surf,
                              const gp_Trsf& strsf, const Handle(Poly_Triangulation)& tri,
                              const TopLoc_Location& loc, const std::vector<gp_Pnt>& nodes,
                              double& out, std::vector<int>* bad = nullptr, double limit = 0.0,
                              SecondDerivatives* cached = nullptr) {
  if (surf.IsNull() || tri.IsNull() || !tri->HasUVNodes()) {
    return false;
  }
  const int nb_nodes = tri->NbNodes();
  if (static_cast<int>(nodes.size()) != nb_nodes + 1) {
    return false;
  }
  // The proof grid depends only on the surface. Keep it across refinement
  // passes, so exact knot insertions are paid for only once.
  SecondDerivatives local;
  auto& sd = cached ? *cached : local;
  if (sd.kind == SecondDerivatives::kNone) {
    // The cells' size: the triangles' median parameter extents (a cell much larger than the
    // triangles over it bounds them loosely; the cell count is capped in `make`).
    std::vector<double> eu, ev;
    for (int i = 1; i <= tri->NbTriangles(); ++i) {
      int n1 = 0, n2 = 0, n3 = 0;
      tri->Triangle(i).Get(n1, n2, n3);
      if (n1 < 1 || n2 < 1 || n3 < 1 || n1 > nb_nodes || n2 > nb_nodes || n3 > nb_nodes) {
        return false;
      }
      const gp_Pnt2d w1 = tri->UVNode(n1), w2 = tri->UVNode(n2), w3 = tri->UVNode(n3);
      eu.push_back(std::max({w1.X(), w2.X(), w3.X()}) - std::min({w1.X(), w2.X(), w3.X()}));
      ev.push_back(std::max({w1.Y(), w2.Y(), w3.Y()}) - std::min({w1.Y(), w2.Y(), w3.Y()}));
    }
    if (eu.empty()) {
      return false;
    }
    const auto median = [](std::vector<double>& e) {
      const auto mid = e.begin() + static_cast<std::ptrdiff_t>(e.size() / 2);
      std::nth_element(e.begin(), mid, e.end());
      return *mid;
    };
    const double tdu = median(eu), tdv = median(ev);
    sd = SecondDerivatives::make(surf, tdu, tdv, strsf);
  }
  if (sd.kind == SecondDerivatives::kNone) {
    return false;
  }
  // The nodes on the surface (the surface's location applied, the triangulation's too).
  double node_err = 0.0;
  for (int i = 1; i <= nb_nodes; ++i) {
    const gp_Pnt2d w = tri->UVNode(i);
    gp_Pnt sp = surf->Value(w.X(), w.Y());
    sp.Transform(strsf);
    const double e = sp.Distance(nodes[static_cast<std::size_t>(i)]);
    if (!std::isfinite(e)) {
      return false;
    }
    node_err = std::max(node_err, e);
  }
  // The surface's first derivatives at a parameter point (the location applied).
  const auto d1 = [&](double u, double v, gp_Vec& su, gp_Vec& sv) {
    gp_Pnt p;
    surf->D1(u, v, p, su, sv);
    su.Transform(strsf);
    sv.Transform(strsf);
    return std::isfinite(su.X()) && std::isfinite(su.Y()) && std::isfinite(su.Z()) &&
           std::isfinite(sv.X()) && std::isfinite(sv.Y()) && std::isfinite(sv.Z());
  };
  double edge_off = 0.0;
  if (!proven_edge_offset(face, tri, loc, nodes, edge_off)) return false;
  const double margin = edge_off + BRep_Tool::Tolerance(face);
  if (bad && margin + node_err >= limit) return false;
  double interior = 0.0;
  for (int i = 1; i <= tri->NbTriangles(); ++i) {
    int nn[3] = {0, 0, 0};
    tri->Triangle(i).Get(nn[0], nn[1], nn[2]);
    for (const int n : nn) {
      if (n < 1 || n > nb_nodes) {
        return false;
      }
    }
    const gp_Pnt2d w[3] = {tri->UVNode(nn[0]), tri->UVNode(nn[1]), tri->UVNode(nn[2])};
    const gp_Pnt* P[3] = {&nodes[static_cast<std::size_t>(nn[0])],
                          &nodes[static_cast<std::size_t>(nn[1])],
                          &nodes[static_cast<std::size_t>(nn[2])]};
    const double u0 = std::min({w[0].X(), w[1].X(), w[2].X()});
    const double u1 = std::max({w[0].X(), w[1].X(), w[2].X()});
    const double v0 = std::min({w[0].Y(), w[1].Y(), w[2].Y()});
    const double v1 = std::max({w[0].Y(), w[1].Y(), w[2].Y()});
    double a = 0.0, b = 0.0, c = 0.0;
    if (!sd.bounds(u0, u1, v0, v1, a, b, c)) {
      return false;
    }
    const double du = u1 - u0, dv = v1 - v0;
    // The PARAMETRIC bound: ½ (A du²/4 + 2B du dv/4 + C dv²/4), see above.
    const double param = node_err + 0.125 * (a * du * du + 2.0 * b * du * dv + c * dv * dv);
    double tri_bound = param;
    // The GEOMETRIC bound (see above), when every condition of it is shown.
    const gp_Vec e01(*P[0], *P[1]), e02(*P[0], *P[2]);
    gp_Vec nrm = e01.Crossed(e02);
    const double area2 = nrm.Magnitude();
    const double longest = std::max({e01.Magnitude(), e02.Magnitude(), P[1]->Distance(*P[2])});
    if (param + margin > limit && param > 0.0 && area2 > 1e-12 * longest * longest && area2 > 1e-300) {
      nrm /= area2;
      gp_Vec dir[3];
      double len[3];
      bool ok = true;
      for (int k = 0; k < 3; ++k) {
        const gp_Vec ek(*P[k], *P[(k + 1) % 3]);
        len[k] = ek.Magnitude();
        if (!(len[k] > 1e-300)) {
          ok = false;
          break;
        }
        dir[k] = ek / len[k];
      }
      double pn[3] = {0, 0, 0}, pq[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
      ok = ok && sd.projected(u0, u1, v0, v1, nrm, dir, pn, pq);
      // Each edge: monotone along its chord, and its offset across it.
      double across = 0.0;
      for (int k = 0; ok && k < 3; ++k) {
        const gp_Pnt2d& wa = w[k];
        const gp_Pnt2d& wb = w[(k + 1) % 3];
        const double eu = wb.X() - wa.X(), ev = wb.Y() - wa.Y();
        gp_Vec su, sv;
        if (!d1(wa.X(), wa.Y(), su, sv)) {
          ok = false;
          break;
        }
        const double slope0 = dir[k].Dot(su * eu + sv * ev);
        const double bend = a * eu * eu + 2.0 * b * std::fabs(eu * ev) + c * ev * ev;
        if (!(slope0 > bend)) {
          ok = false;  // not shown monotone
          break;
        }
        across = std::max(across, 2.0 * node_err +
                                      0.125 * (pq[k][0] * eu * eu +
                                               2.0 * pq[k][1] * std::fabs(eu * ev) +
                                               pq[k][2] * ev * ev));
      }
      // The projection onto the triangle's plane a local homeomorphism: its Jacobian at the
      // centroid farther from singular than it can change over the triangle (Weyl).
      if (ok) {
        const double uc = (w[0].X() + w[1].X() + w[2].X()) / 3.0;
        const double vc = (w[0].Y() + w[1].Y() + w[2].Y()) / 3.0;
        gp_Vec su, sv;
        if (!d1(uc, vc, su, sv)) {
          ok = false;
        } else {
          const gp_Vec x = dir[0], y = nrm.Crossed(dir[0]);
          const double j11 = x.Dot(su), j12 = x.Dot(sv), j21 = y.Dot(su), j22 = y.Dot(sv);
          const double det = std::fabs(j11 * j22 - j12 * j21);
          const double fro = j11 * j11 + j12 * j12 + j21 * j21 + j22 * j22;
          const double smax =
              std::sqrt(0.5 * (fro + std::sqrt(std::max(0.0, fro * fro - 4.0 * det * det))));
          const double smin = smax > 0.0 ? det / smax : 0.0;
          double ru = 0.0, rv = 0.0;
          for (const gp_Pnt2d& wk : w) {
            ru = std::max(ru, std::fabs(wk.X() - uc));
            rv = std::max(rv, std::fabs(wk.Y() - vc));
          }
          const double cu = a * ru + b * rv, cv = b * ru + c * rv;
          // (a margin of a millionth for the rounding)
          ok = smin > std::sqrt(cu * cu + cv * cv) * (1.0 + 1e-6) + 1e-12 * std::sqrt(fro);
        }
      }
      if (ok) {
        const double normal =
            node_err + 0.125 * (pn[0] * du * du + 2.0 * pn[1] * du * dv + pn[2] * dv * dv);
        const double geom = std::max(normal + across, 2.0 * across);
        if (std::isfinite(geom) && geom < tri_bound) {
          tri_bound = geom;
        }
      }
    }
    if (bad && tri_bound + margin > limit) {
      int work = 4096;
      double refined = 0.0;
      if (certify_patch(sd, surf, strsf, {w[0], *P[0], node_err}, {w[1], *P[1], node_err},
                        {w[2], *P[2], node_err}, limit - margin, 7, work, refined) &&
          refined + margin <= limit) {
        tri_bound = refined;
      } else {
        bad->push_back(i);
      }
    }
    interior = std::max(interior, tri_bound);
  }
  out = interior + margin;
  return std::isfinite(out);
}

// The collision mesh's acceptance bound: datum_core::collide::MAX_MESH_DEVIATION_MM.
constexpr double kMaxCollisionDeviation = 0.0125;

// The interior of a swept wall can miss the acceptance bound even after the
// finer retry. Split just the triangles the proof finds over the limit.
// Recompute the proof over the WHOLE new face (including neighbours with
// new edges). Only a passing proof can replace a rejecting figure. Unknown
// surfaces, wide boundary chords or an exhausted budget still go to the
// kernel. The independent centroid and edge checks run as usual.
static void refine_collision_strip(const TopoDS_Face& face) {
  TopLoc_Location loc, sl;
  const auto tri = BRep_Tool::Triangulation(face, loc);
  if (!tri->HasUVNodes()) return;
  const auto surf = BRep_Tool::Surface(face, sl);
  SecondDerivatives grid;
  for (int pass = 0; ; ++pass) {
    std::vector<gp_Pnt> nodes(tri->NbNodes() + 1);
    for (int i = 1; i <= tri->NbNodes(); ++i) {
      nodes[i] = tri->Node(i).Transformed(loc.Transformation());
    }
    double bound = 0.0;
    std::vector<int> bad;
    if (!curved_face_bound(face, surf, sl.Transformation(), tri, loc, nodes, bound,
                           &bad, kMaxCollisionDeviation, &grid)) {
      return;
    }
    if (bound <= kMaxCollisionDeviation) {
      tri->Deflection(bound);
      return;
    }
    if (pass >= 8 || tri->NbTriangles() > 1500000 ||
        !refine_interior(tri, loc.Transformation(), surf, sl.Transformation(), bad)) {
      return;
    }
  }
}

// Mesh `shape` for collision at `deflection` (linear, absolute; 0.5 rad angular). The finer
// retries (below 0.004 mm) and sweeps also hold ANALYTIC face interiors to the deflection
// (`EnableControlSurfaceDeflectionAllSurfaces`): BRepMesh otherwise splits a cone's or a
// cylinder's interior by its own rule and leaves a cone a few hundredths off its facets
// however fine the deflection asked for.
static void mesh_for_collision(const TopoDS_Shape& shape, double deflection) {
  settle_splines(shape);
  IMeshTools_Parameters params;
  params.Deflection = deflection;
  params.Angle = 0.5;
  params.Relative = Standard_False;
  params.InParallel = Standard_True;
  params.EnableControlSurfaceDeflectionAllSurfaces = deflection < 0.004;
  // A trimmed sweep can have a shared edge whose tolerance is larger
  // than the collision budget. The surface proof includes that tolerance,
  // so it cannot rescue a coarse OCCT mesh here. Ask OCCT to honour the
  // requested interior deflection even on these faces and sample the edges
  // more finely. Mesh the whole shape together to keep shared polygons
  // identical. The acceptance checks and the B-rep tolerances stay intact.
  if (deflection <= 0.005) {
    for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
      const auto face = TopoDS::Face(ex.Current());
      TopLoc_Location loc;
      if (!sweep_strip(BRep_Tool::Surface(face, loc))) continue;
      // An under-resolved cone at a swept channel's mouth would force
      // the entire sweep through the finer retry.
      params.EnableControlSurfaceDeflectionAllSurfaces = Standard_True;
      for (TopExp_Explorer ee(face, TopAbs_EDGE); ee.More(); ee.Next()) {
        if (BRep_Tool::Tolerance(TopoDS::Edge(ee.Current())) >= kMaxCollisionDeviation) {
          params.ForceFaceDeflection = Standard_True;
          params.DeflectionInterior = deflection;
          params.Deflection = deflection * 0.5;
          break;
        }
      }
      if (params.ForceFaceDeflection) break;
    }
  }
  BRepMesh_IncrementalMesh mesher(shape, params);
  if (deflection <= 0.005) {
    // Distinct triangulations can be refined independently. Adjacent faces
    // retain their boundary polygons. Copies of a face share a triangulation.
    std::set<const Poly_Triangulation*> seen;
    std::vector<TopoDS_Face> strips;
    for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
      const TopoDS_Face f = TopoDS::Face(ex.Current());
      TopLoc_Location loc;
      const auto tri = BRep_Tool::Triangulation(f, loc);
      if (!tri.IsNull() && tri->Deflection() > kMaxCollisionDeviation &&
          seen.insert(tri.get()).second && sweep_strip(BRep_Tool::Surface(f, loc))) {
        strips.push_back(f);
      }
    }
    if (strips.empty()) return;
    // Each proof can hold thousands of derivative control nets.
    const int workers = static_cast<int>(std::min<std::size_t>(4, strips.size()));
    std::atomic<std::size_t> next{0};
    OSD_Parallel::For(0, workers, [&](int) {
      for (;;) {
        const auto i = next.fetch_add(1);
        if (i >= strips.size()) break;
        refine_collision_strip(strips[i]);
      }
    });
  }
}

// The largest B-rep tolerance of `face`: its own, its edges' and its vertices' (the face
// band's `tol`, `datum_core::collide::FaceBand`).
static double face_tolerance(const TopoDS_Face& face) {
  double tol = BRep_Tool::Tolerance(face);
  for (TopExp_Explorer ee(face, TopAbs_EDGE); ee.More(); ee.Next()) {
    tol = std::max(tol, BRep_Tool::Tolerance(TopoDS::Edge(ee.Current())));
  }
  for (TopExp_Explorer ev(face, TopAbs_VERTEX); ev.More(); ev.Next()) {
    tol = std::max(tol, BRep_Tool::Tolerance(TopoDS::Vertex(ev.Current())));
  }
  return tol;
}

// The COLLISION MESH of `shape` (`collision_mesh`), appended to `out_positions` /
// `out_indices` / `out_pose`, each face's band to `out_faces` (4 values: 1 when its planar
// bound is proven else 0, normal, inplane, tol) and each triangle's face (its index in the
// shape's faces, in explorer order) to `out_tri_faces`; returns the measured deviation. Reads
// only `shape` (it meshes a private copy), so meshes of several shapes may be built at once.
static double collision_mesh_of(const TopoDS_Shape& shape, double deflection,
                                std::vector<double>& out_positions,
                                std::vector<std::uint32_t>& out_indices,
                                std::vector<double>& out_pose,
                                std::vector<double>& out_faces,
                                std::vector<std::uint32_t>& out_tri_faces) {
  if (!std::isfinite(deflection) || deflection <= 0.0) {
    throw std::runtime_error(
        "collision_mesh: linear deflection must be positive and finite");
  }
  if (shape.IsNull()) {
    throw std::runtime_error("collision_mesh: base shape is null");
  }
  const gp_Trsf root = shape.Location().Transformation();
  // A private copy at the identity: meshing it leaves the arena shape untouched.
  BRepBuilderAPI_Copy copier(shape.Located(TopLoc_Location()), Standard_True,
                             Standard_False);
  const TopoDS_Shape local = copier.Shape();
  mesh_for_collision(local, deflection);
  double deviation = 0.0;
  std::size_t total = 0;
  double worst_reported = kMaxCollisionDeviation;
  std::uint32_t face_index = 0;
  for (TopExp_Explorer ex(local, TopAbs_FACE); ex.More(); ex.Next(), ++face_index) {
    const TopoDS_Face face = TopoDS::Face(ex.Current());
    TopLoc_Location loc;
    Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);
    if (tri.IsNull() || tri->NbTriangles() == 0) {
      // A face without triangles would leave a hole: no reliable collision mesh.
      throw std::runtime_error("collision_mesh: a face could not be meshed");
    }
    // The face's deviation: BRepMesh's own figure (its deflection over the control points
    // it checked) AND our own samples of the surface against each triangle's plane below —
    // the larger of the two, since neither alone bounds the distance: four samples per
    // triangle can miss its worst point, and BRepMesh's figure covers only its own
    // points. A PLANAR face takes the proven `planar_face_bound` in place of BRepMesh's
    // figure, which on a skewed parametrization (a ruled B-spline patch) measures an
    // in-plane offset, not a distance.
    const gp_Trsf& trsf = loc.Transformation();
    const bool reversed = (face.Orientation() == TopAbs_REVERSED);
    const std::uint32_t base = static_cast<std::uint32_t>(out_positions.size() / 3);
    const int nb_nodes = tri->NbNodes();
    std::vector<gp_Pnt> nodes(static_cast<std::size_t>(nb_nodes) + 1);
    for (int i = 1; i <= nb_nodes; ++i) {
      gp_Pnt p = tri->Node(i);
      p.Transform(trsf);
      nodes[static_cast<std::size_t>(i)] = p;
      out_positions.push_back(p.X());
      out_positions.push_back(p.Y());
      out_positions.push_back(p.Z());
    }
    // The measured deviation: the surface at each triangle's parametric centroid
    // against the triangle's plane (BRepMesh's own figure covers its control points).
    TopLoc_Location sloc;
    Handle(Geom_Surface) surf = BRep_Tool::Surface(face, sloc);
    const bool check = tri->HasUVNodes() && !surf.IsNull();
    const gp_Trsf& strsf = sloc.Transformation();
    const int nb_tris = tri->NbTriangles();
    double face_measured = 0.0, face_contribution = 0.0, face_curved = -1.0;
    for (int i = 1; i <= nb_tris; ++i) {
      int n1 = 0, n2 = 0, n3 = 0;
      tri->Triangle(i).Get(n1, n2, n3);
      if (check) {
        const gp_Pnt2d u1 = tri->UVNode(n1), u2 = tri->UVNode(n2), u3 = tri->UVNode(n3);
        const gp_Pnt& a = nodes[static_cast<std::size_t>(n1)];
        const gp_Pnt& b = nodes[static_cast<std::size_t>(n2)];
        const gp_Pnt& c = nodes[static_cast<std::size_t>(n3)];
        const gp_Vec nrm = gp_Vec(a, b).Crossed(gp_Vec(a, c));
        const double len = nrm.Magnitude();
        if (len > 1e-300) {
          // The surface at the triangle's parametric centroid and edge midpoints, against
          // the triangle's plane.
          const double uv[4][2] = {
              {(u1.X() + u2.X() + u3.X()) / 3.0, (u1.Y() + u2.Y() + u3.Y()) / 3.0},
              {0.5 * (u1.X() + u2.X()), 0.5 * (u1.Y() + u2.Y())},
              {0.5 * (u2.X() + u3.X()), 0.5 * (u2.Y() + u3.Y())},
              {0.5 * (u3.X() + u1.X()), 0.5 * (u3.Y() + u1.Y())},
          };
          for (const auto& q : uv) {
            gp_Pnt sp = surf->Value(q[0], q[1]);
            sp.Transform(strsf);
            const double d = std::fabs(gp_Vec(a, sp).Dot(nrm) / len);
            if (!std::isfinite(d)) {
              throw std::runtime_error("collision_mesh: non-finite surface sample");
            }
            deviation = std::max(deviation, d);
            face_measured = std::max(face_measured, d);
          }
        }
      }
      if (reversed) {
        std::swap(n2, n3);
      }
      out_indices.push_back(base + static_cast<std::uint32_t>(n1 - 1));
      out_indices.push_back(base + static_cast<std::uint32_t>(n2 - 1));
      out_indices.push_back(base + static_cast<std::uint32_t>(n3 - 1));
      out_tri_faces.push_back(face_index);
    }
    {
      // BRepMesh's figure, or for a planar face the proven bound when that is smaller (a
      // planar face whose figure is already smaller keeps it, as before).
      double planar = 0.0, normal = 0.0, inplane = 0.0;
      const bool proven =
          planar_face_bound(face, surf, strsf, tri, loc, nodes, planar, normal, inplane);
      const double figure = tri->Deflection();
      // A curved face over the acceptance bound takes its PROVEN bound when that is smaller
      // (`curved_face_bound`); every face within it keeps BRepMesh's figure, as before.
      double curved = -1.0;  // -1: not computed or no bound
      const double kept =
          (!proven && figure > kMaxCollisionDeviation && deviation <= kMaxCollisionDeviation &&
           curved_face_bound(face, surf, strsf, tri, loc, nodes, curved))
              ? std::min(figure, std::max(curved, face_measured))
              : figure;
      face_contribution = std::max(face_measured, proven ? std::min(figure, planar) : kept);
      face_curved = curved;
      deviation = std::max(deviation, proven ? std::min(figure, planar) : kept);
      // The face's own band: the proven planar bound by direction (else none: the mesh-wide
      // deviation bounds the face).
      out_faces.push_back(proven ? 1.0 : 0.0);
      out_faces.push_back(proven ? normal : 0.0);
      out_faces.push_back(proven ? inplane : 0.0);
      out_faces.push_back(proven ? face_tolerance(face) : 0.0);
    }
    total += static_cast<std::size_t>(nb_tris);
    // Debug: each face that raises the worst contribution so far (the last one printed is
    // the face that sets the mesh's deviation).
    if (std::getenv("DATUM_MESH_DEBUG") != nullptr && face_contribution > worst_reported) {
      worst_reported = face_contribution;
      BRepAdaptor_Surface ad(face);
      Bnd_Box fb;
      add_box(face, fb);
      double x0, y0, z0, x1, y1, z1;
      fb.Get(x0, y0, z0, x1, y1, z1);
      double fu0 = 0.0, fu1 = 0.0, fv0 = 0.0, fv1 = 0.0;
      BRepTools::UVBounds(face, fu0, fu1, fv0, fv1);
      int ud = -1, vd = -1, nu = -1, nv = -1;
      if (ad.GetType() == GeomAbs_BSplineSurface) {
        Handle(Geom_BSplineSurface) bs = ad.BSpline();
        ud = bs->UDegree();
        vd = bs->VDegree();
        nu = bs->NbUPoles();
        nv = bs->NbVPoles();
      }
      std::fprintf(stderr,
                   "[mesh-debug]   face over the limit: surface type %d (degree %d x %d, "
                   "poles %d x %d), BRepMesh deflection %.5f, own interior measure %.5f, face "
                   "tolerance %.5f, max edge tolerance %.5f, %d triangles, box "
                   "[%.2f %.2f %.2f]..[%.2f %.2f %.2f], proven curved bound %.5f, "
                   "contribution %.5f, uv [%.4g %.4g]x[%.4g %.4g] of [%.4g %.4g]x[%.4g %.4g]\n",
                   static_cast<int>(ad.GetType()), ud, vd, nu, nv, tri->Deflection(),
                   face_measured, BRep_Tool::Tolerance(face),
                   BRep_Tool::MaxTolerance(face, TopAbs_EDGE), nb_tris, x0, y0, z0, x1, y1, z1,
                   face_curved, face_contribution, fu0, fu1, fv0, fv1, ad.FirstUParameter(),
                   ad.LastUParameter(), ad.FirstVParameter(), ad.LastVParameter());
    }
  }
  if (total == 0 || out_positions.empty()) {
    throw std::runtime_error("collision_mesh: the shape produced no triangles");
  }
  for (int r = 1; r <= 3; ++r) {
    for (int k = 1; k <= 4; ++k) {
      out_pose.push_back(root.Value(r, k));
    }
  }
  return deviation;
}

// The distance from `p` to the triangle (a, b, c) (Ericson, closest point on a triangle).
static double point_triangle_distance(const gp_Pnt& p, const gp_Pnt& a, const gp_Pnt& b,
                                      const gp_Pnt& c) {
  const gp_Vec ab(a, b), ac(a, c), ap(a, p);
  const double d1 = ab.Dot(ap), d2 = ac.Dot(ap);
  if (d1 <= 0.0 && d2 <= 0.0) return p.Distance(a);
  const gp_Vec bp(b, p);
  const double d3 = ab.Dot(bp), d4 = ac.Dot(bp);
  if (d3 >= 0.0 && d4 <= d3) return p.Distance(b);
  const double vc = d1 * d4 - d3 * d2;
  if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
    const double v = d1 / (d1 - d3);
    return p.Distance(a.Translated(ab * v));
  }
  const gp_Vec cp(c, p);
  const double d5 = ab.Dot(cp), d6 = ac.Dot(cp);
  if (d6 >= 0.0 && d5 <= d6) return p.Distance(c);
  const double vb = d5 * d2 - d1 * d6;
  if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
    const double w = d2 / (d2 - d6);
    return p.Distance(a.Translated(ac * w));
  }
  const double va = d3 * d6 - d5 * d4;
  if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
    const double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
    return p.Distance(b.Translated(gp_Vec(b, c) * w));
  }
  const double denom = 1.0 / (va + vb + vc);
  const double v = vb * denom, w = vc * denom;
  return p.Distance(a.Translated(ab * v + ac * w));
}

rust::Vec<double> OcctCtx::collision_face_bounds(std::size_t h, double deflection) const {
  try {
    const TopoDS_Shape& shape = at(h);
    BRepBuilderAPI_Copy copier(shape.Located(TopLoc_Location()), Standard_True, Standard_False);
    const TopoDS_Shape local = copier.Shape();
    mesh_for_collision(local, deflection);
    rust::Vec<double> out;
    for (TopExp_Explorer ex(local, TopAbs_FACE); ex.More(); ex.Next()) {
      const TopoDS_Face face = TopoDS::Face(ex.Current());
      TopLoc_Location loc;
      Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);
      if (tri.IsNull()) {
        throw std::runtime_error("a face was not meshed");
      }
      const gp_Trsf& trsf = loc.Transformation();
      std::vector<gp_Pnt> nodes(static_cast<std::size_t>(tri->NbNodes()) + 1);
      for (int i = 1; i <= tri->NbNodes(); ++i) {
        gp_Pnt q = tri->Node(i);
        q.Transform(trsf);
        nodes[static_cast<std::size_t>(i)] = q;
      }
      TopLoc_Location sloc;
      Handle(Geom_Surface) surf = BRep_Tool::Surface(face, sloc);
      const gp_Trsf& strsf = sloc.Transformation();
      double planar = 0.0, normal = 0.0, inplane = 0.0;
      const bool flat = planar_face_bound(face, surf, strsf, tri, loc, nodes, planar, normal, inplane);
      double curved = 0.0;
      const bool round = !flat && curved_face_bound(face, surf, strsf, tri, loc, nodes, curved);
      double own = 0.0, dense = 0.0, node_err = 0.0, interior_dense = 0.0;
      if (tri->HasUVNodes() && !surf.IsNull()) {
        for (int i = 1; i <= tri->NbNodes(); ++i) {
          const gp_Pnt2d w = tri->UVNode(i);
          gp_Pnt sp = surf->Value(w.X(), w.Y());
          sp.Transform(strsf);
          node_err = std::max(node_err, sp.Distance(nodes[static_cast<std::size_t>(i)]));
        }
        for (int i = 1; i <= tri->NbTriangles(); ++i) {
          int n1 = 0, n2 = 0, n3 = 0;
          tri->Triangle(i).Get(n1, n2, n3);
          const gp_Pnt2d w[3] = {tri->UVNode(n1), tri->UVNode(n2), tri->UVNode(n3)};
          const gp_Pnt p[3] = {nodes[static_cast<std::size_t>(n1)], nodes[static_cast<std::size_t>(n2)],
                               nodes[static_cast<std::size_t>(n3)]};
          const gp_Vec nrm = gp_Vec(p[0], p[1]).Crossed(gp_Vec(p[0], p[2]));
          for (int a = 0; a <= 7; ++a) {
            for (int b = 0; a + b <= 7; ++b) {
              const double l1 = a / 7.0, l2 = b / 7.0, l0 = 1.0 - l1 - l2;
              gp_Pnt sp = surf->Value(l0 * w[0].X() + l1 * w[1].X() + l2 * w[2].X(),
                                      l0 * w[0].Y() + l1 * w[1].Y() + l2 * w[2].Y());
              sp.Transform(strsf);
              const gp_Pnt m(l0 * p[0].X() + l1 * p[1].X() + l2 * p[2].X(),
                             l0 * p[0].Y() + l1 * p[1].Y() + l2 * p[2].Y(),
                             l0 * p[0].Z() + l1 * p[1].Z() + l2 * p[2].Z());
              dense = std::max(dense, sp.Distance(m));
              if (a > 0 && b > 0 && a + b < 7) {
                interior_dense = std::max(interior_dense, sp.Distance(m));
              }
              if (nrm.Magnitude() > 1e-300) {
                own = std::max(own, std::fabs(gp_Vec(p[0], sp).Dot(nrm) / nrm.Magnitude()));
              }
            }
          }
        }
      }
      out.push_back(flat ? 1.0 : (round ? 2.0 : 0.0));
      out.push_back(tri->Deflection());
      out.push_back(own);
      out.push_back(flat ? planar : (round ? curved : -1.0));
      out.push_back(dense);
      out.push_back(node_err);
      out.push_back(interior_dense);
      out.push_back(surf.IsNull() ? -1.0 : static_cast<double>(BRepAdaptor_Surface(face).GetType()));
      // The real two-sided distance, sampled (faces up to 3000 triangles, else -1): surface
      // points over each parameter triangle against the face's triangles, and points of
      // each triangle against the (untrimmed) surface.
      double to_mesh = -1.0, to_surface = -1.0;
      if (tri->HasUVNodes() && !surf.IsNull() && tri->NbTriangles() <= 3000) {
        to_mesh = to_surface = 0.0;
        const int nt = tri->NbTriangles();
        std::vector<std::array<int, 3>> tris(static_cast<std::size_t>(nt));
        for (int i = 1; i <= nt; ++i) {
          tri->Triangle(i).Get(tris[i - 1][0], tris[i - 1][1], tris[i - 1][2]);
        }
        double bu0 = 0.0, bu1 = 0.0, bv0 = 0.0, bv1 = 0.0;
        BRepTools::UVBounds(face, bu0, bu1, bv0, bv1);
        for (const auto& t3 : tris) {
          const gp_Pnt2d w[3] = {tri->UVNode(t3[0]), tri->UVNode(t3[1]), tri->UVNode(t3[2])};
          const gp_Pnt* p[3] = {&nodes[static_cast<std::size_t>(t3[0])],
                                &nodes[static_cast<std::size_t>(t3[1])],
                                &nodes[static_cast<std::size_t>(t3[2])]};
          for (int a = 0; a <= 5; ++a) {
            for (int b = 0; a + b <= 5; ++b) {
              const double l1 = a / 5.0, l2 = b / 5.0, l0 = 1.0 - l1 - l2;
              gp_Pnt sp = surf->Value(l0 * w[0].X() + l1 * w[1].X() + l2 * w[2].X(),
                                      l0 * w[0].Y() + l1 * w[1].Y() + l2 * w[2].Y());
              sp.Transform(strsf);
              double best = std::numeric_limits<double>::infinity();
              for (const auto& u3 : tris) {
                best = std::min(best, point_triangle_distance(
                                          sp, nodes[static_cast<std::size_t>(u3[0])],
                                          nodes[static_cast<std::size_t>(u3[1])],
                                          nodes[static_cast<std::size_t>(u3[2])]));
              }
              to_mesh = std::max(to_mesh, best);
              const gp_Pnt m(l0 * p[0]->X() + l1 * p[1]->X() + l2 * p[2]->X(),
                             l0 * p[0]->Y() + l1 * p[1]->Y() + l2 * p[2]->Y(),
                             l0 * p[0]->Z() + l1 * p[1]->Z() + l2 * p[2]->Z());
              // The nearest surface point found from the same parameter by Gauss-Newton
              // steps (each step's point a surface point: the least distance seen is an
              // upper estimate of the true one).
              double uu = l0 * w[0].X() + l1 * w[1].X() + l2 * w[2].X();
              double vv = l0 * w[0].Y() + l1 * w[1].Y() + l2 * w[2].Y();
              double near = std::numeric_limits<double>::infinity();
              for (int it = 0; it < 12; ++it) {
                gp_Pnt q;
                gp_Vec su, sv;
                surf->D1(uu, vv, q, su, sv);
                q.Transform(strsf);
                su.Transform(strsf);
                sv.Transform(strsf);
                const gp_Vec r(q, m);
                near = std::min(near, r.Magnitude());
                const double a11 = su.Dot(su), a12 = su.Dot(sv), a22 = sv.Dot(sv);
                const double b1 = su.Dot(r), b2 = sv.Dot(r);
                const double det = a11 * a22 - a12 * a12;
                if (!(std::fabs(det) > 1e-300)) break;
                uu = std::clamp(uu + (a22 * b1 - a12 * b2) / det, bu0, bu1);
                vv = std::clamp(vv + (a11 * b2 - a12 * b1) / det, bv0, bv1);
              }
              to_surface = std::max(to_surface, near);
            }
          }
        }
      }
      out.push_back(to_mesh);
      out.push_back(to_surface);
    }
    return out;
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("collision_face_bounds: ") + e.what());
  } catch (const Standard_Failure& e) {
    throw std::runtime_error(std::string("OCCT collision_face_bounds: ") + e.GetMessageString());
  }
}

double OcctCtx::collision_mesh(std::size_t h, double deflection,
                               rust::Vec<double>& out_positions,
                               rust::Vec<std::uint32_t>& out_indices,
                               rust::Vec<double>& out_pose, rust::Vec<double>& out_faces,
                               rust::Vec<std::uint32_t>& out_tri_faces) const {
  try {
    std::vector<double> positions, pose, faces;
    std::vector<std::uint32_t> indices, tri_faces;
    const double deviation =
        collision_mesh_of(at(h), deflection, positions, indices, pose, faces, tri_faces);
    for (double v : positions) {
      out_positions.push_back(v);
    }
    for (std::uint32_t v : indices) {
      out_indices.push_back(v);
    }
    for (double v : pose) {
      out_pose.push_back(v);
    }
    for (double v : faces) {
      out_faces.push_back(v);
    }
    for (std::uint32_t v : tri_faces) {
      out_tri_faces.push_back(v);
    }
    return deviation;
  } catch (...) {
    throw std::runtime_error(kernel_error("collision_mesh"));
  }
}

// The faces of every handle of `hs` (0 for a stale one): the cost a meshing batch
// (`OcctBackend::build_collision_meshes`) starts its dearest work by.
rust::Vec<std::size_t> OcctCtx::face_counts(rust::Slice<const std::size_t> hs) const {
  std::map<std::size_t, std::size_t> seen;
  rust::Vec<std::size_t> out;
  for (std::size_t h : hs) {
    out.push_back(face_count(*this, h, seen));
  }
  return out;
}

// The CONTENT KEY of the collision meshes of every handle of `hs` (the process-wide mesh share
// and the remembered refusals, src/shared_meshes.rs), on up to `threads` threads.
// `collision_mesh_of` meshes a private copy of `shape.Located(identity)` (geometry copied, no
// mesh) — or of the compound of the solids of that shape (`solids_collision_mesh`) — so its
// triangles, bands and deviation are a function of that shape — of its exact bytes
// (`exact_brep_write`: the persistent geometry cache's description of a shape — doubles,
// transforms and analytic frames by bit pattern, the flags and the sharing, a surface-less
// face's triangulation, no other mesh; two shapes with the same bytes are the same shape to
// every computation, as a cache hit is the shape that was built), and its location is the
// pose. Per handle: `digests` the SHA-256 of those bytes (`mesh_key_digest`, 32 bytes),
// `poses` the location as `collision_mesh_of` returns it, `ok` 1; or 0 (zeros in its slots)
// for a handle without a key (stale, null, not writable — with `checked`, also bytes that do
// not read back EXACTLY, `brep_bytes`' check: a refusal is remembered across runs only under
// the key of such a shape). Each task reads only its shape and writes only its own slot.
void OcctCtx::mesh_keys(rust::Slice<const std::size_t> hs, bool checked, std::size_t threads,
                        rust::Vec<std::uint8_t>& digests, rust::Vec<double>& poses,
                        rust::Vec<std::uint8_t>& ok) const {
  struct Key {
    bool ok = false;
    std::array<std::uint8_t, 32> digest{};
    std::array<double, 12> pose{};
  };
  const std::size_t n = hs.size();
  std::vector<Key> out(n);
  std::map<std::size_t, std::size_t> face_counts;
  std::vector<std::size_t> cost(n);
  for (std::size_t k = 0; k < n; ++k) {
    cost[k] = face_count(*this, hs[k], face_counts);
  }
  run_parallel(dearest_first(cost), threads, [&](std::size_t k) {
    Key& key = out[k];
    try {
      const TopoDS_Shape& shape = at(hs[k]);
      if (shape.IsNull()) {
        return;
      }
      const gp_Trsf root = shape.Location().Transformation();
      const TopoDS_Shape local = shape.Located(TopLoc_Location());
      const std::string bytes = checked ? read_back_bytes(local) : exact_brep_write(local);
      if (!mesh_key_digest(
              rust::Slice<const std::uint8_t>(
                  reinterpret_cast<const std::uint8_t*>(bytes.data()), bytes.size()),
              rust::Slice<std::uint8_t>(key.digest.data(), key.digest.size()))) {
        return;
      }
      std::size_t i = 0;
      for (int r = 1; r <= 3; ++r) {
        for (int c = 1; c <= 4; ++c) {
          key.pose[i++] = root.Value(r, c);
        }
      }
      key.ok = true;
    } catch (...) {
      key.ok = false;
    }
  });
  for (const Key& key : out) {
    for (std::uint8_t b : key.digest) {
      digests.push_back(key.ok ? b : 0);
    }
    for (double v : key.pose) {
      poses.push_back(key.ok ? v : 0.0);
    }
    ok.push_back(key.ok ? 1 : 0);
  }
}

// Whether `s` carries MESH data: a face triangulation, or an edge polygon (3D, on a
// triangulation or on a surface). Its exact bytes (`exact_brep_write`) hold none of it, while
// the bounding boxes (`BRepBndLib`) that the booleans and the distances prune by read it when
// present — so only a shape without any is measured as its bytes say.
static bool carries_mesh(const TopoDS_Shape& s) {
  for (TopExp_Explorer ex(s, TopAbs_FACE); ex.More(); ex.Next()) {
    const Handle(BRep_TFace) tf = Handle(BRep_TFace)::DownCast(ex.Current().TShape());
    if (!tf.IsNull() && (!tf->Triangulation().IsNull() || tf->NbTriangulations() > 0)) {
      return true;
    }
  }
  for (TopExp_Explorer ex(s, TopAbs_EDGE); ex.More(); ex.Next()) {
    const Handle(BRep_TEdge) te = Handle(BRep_TEdge)::DownCast(ex.Current().TShape());
    if (te.IsNull()) {
      continue;
    }
    for (BRep_ListIteratorOfListOfCurveRepresentation it(te->Curves()); it.More(); it.Next()) {
      const Handle(BRep_CurveRepresentation)& c = it.Value();
      if (c->IsPolygon3D() || c->IsPolygonOnTriangulation() || c->IsPolygonOnSurface()) {
        return true;
      }
    }
  }
  return false;
}

// The CONTENT of every shape of `hs` for the collision phase's persistent memo of exact pairs
// (`OcctBackend::exact_pairs_on`): its exact bytes (the writer of `brep_bytes`) as the arena
// holds it, its location included, and only when it has a face and carries no mesh
// (`carries_mesh`). With `checked`, only bytes that read back exactly (the memo stores an
// outcome only under the content of such a shape, so any shape with that content reads back
// to the same shape too — the geometry cache's trust model). (The collision meshes' content
// is their key, `mesh_keys`.) Into `bytes`, concatenated in handle order; `lens[k]` is the
// length of handle k's (0: none — no face, a mesh, a stale handle, a write or a check that
// failed). Reads only the shapes, on up to `threads` threads.
void OcctCtx::shape_contents(rust::Slice<const std::size_t> hs, bool checked,
                             std::size_t threads, rust::Vec<std::uint8_t>& bytes,
                             rust::Vec<std::uint64_t>& lens) const {
  const std::size_t n = hs.size();
  std::vector<std::string> out(n);
  std::map<std::size_t, std::size_t> face_counts;
  std::vector<std::size_t> cost(n);
  for (std::size_t k = 0; k < n; ++k) {
    cost[k] = face_count(*this, hs[k], face_counts);
  }
  run_parallel(dearest_first(cost), threads, [&](std::size_t k) {
    if (cost[k] == 0) {
      return;
    }
    try {
      const TopoDS_Shape& s = at(hs[k]);
      if (carries_mesh(s)) {
        return;
      }
      out[k] = checked ? read_back_bytes(s) : exact_brep_write(s);
    } catch (...) {
      out[k].clear();  // no content: the shape is measured as ever
    }
  });
  std::size_t total = 0;
  for (const std::string& o : out) {
    total += o.size();
  }
  bytes.reserve(total);
  for (std::string& o : out) {
    append(bytes, o);
    lens.push_back(static_cast<std::uint64_t>(o.size()));
    std::string().swap(o);  // each copy freed once it is in `bytes`
  }
}

// The TShapes of `s` and of all its sub-shapes, each once, ordered by address.
static std::vector<const TopoDS_TShape*> tshapes_of(const TopoDS_Shape& s) {
  std::set<const TopoDS_TShape*> visited;
  std::vector<TopoDS_Shape> todo{s};
  while (!todo.empty()) {
    const TopoDS_Shape x = todo.back();
    todo.pop_back();
    if (x.IsNull() || !visited.insert(x.TShape().get()).second) {
      continue;
    }
    for (TopoDS_Iterator it(x, Standard_False, Standard_False); it.More(); it.Next()) {
      todo.push_back(it.Value());
    }
  }
  return std::vector<const TopoDS_TShape*>(visited.begin(), visited.end());
}

// For every pair (`a[k]`, `b[k]`): 1 when the two shapes share a TShape (a sub-shape of one is,
// under some location, a sub-shape of the other — the same handle twice too) or either cannot
// be read; 0 when they share nothing, so that the pair's measurement reads two disjoint
// shapes, each wholly described by its own bytes (the exact pairs' memo,
// `OcctBackend::exact_pairs_on`). Reads only the shapes, on up to `threads` threads.
void OcctCtx::pairs_share(rust::Slice<const std::size_t> a, rust::Slice<const std::size_t> b,
                          std::size_t threads, rust::Vec<std::uint8_t>& shared) const {
  if (b.size() != a.size()) {
    throw std::runtime_error("pairs_share: the pair lists differ in length");
  }
  std::vector<std::size_t> hs;
  for (std::size_t k = 0; k < a.size(); ++k) {
    hs.push_back(a[k]);
    hs.push_back(b[k]);
  }
  std::sort(hs.begin(), hs.end());
  hs.erase(std::unique(hs.begin(), hs.end()), hs.end());
  std::vector<std::vector<const TopoDS_TShape*>> ts(hs.size());
  std::vector<char> read(hs.size(), 0);
  std::map<std::size_t, std::size_t> face_counts;
  std::vector<std::size_t> cost(hs.size());
  for (std::size_t k = 0; k < hs.size(); ++k) {
    cost[k] = face_count(*this, hs[k], face_counts);
  }
  run_parallel(dearest_first(cost), threads, [&](std::size_t k) {
    try {
      ts[k] = tshapes_of(at(hs[k]));
      read[k] = 1;
    } catch (...) {
      ts[k].clear();
      read[k] = 0;
    }
  });
  auto slot = [&](std::size_t h) {
    return static_cast<std::size_t>(std::lower_bound(hs.begin(), hs.end(), h) - hs.begin());
  };
  for (std::size_t k = 0; k < a.size(); ++k) {
    const std::size_t i = slot(a[k]);
    const std::size_t j = slot(b[k]);
    bool share = i == j || read[i] == 0 || read[j] == 0;
    const auto& x = ts[i];
    const auto& y = ts[j];
    const std::less<const TopoDS_TShape*> before;  // the order of `tshapes_of`
    for (auto p = x.begin(), q = y.begin(); !share && p != x.end() && q != y.end();) {
      if (before(*p, *q)) {
        ++p;
      } else if (before(*q, *p)) {
        ++q;
      } else {
        share = true;
      }
    }
    shared.push_back(share ? 1 : 0);
  }
}

// The NON-SOLID geometry of `shape`: every face outside its solids (free shells, closed or
// open, and loose faces), every edge outside its faces and every vertex outside its edges —
// what a boolean of `shape` with another body may keep besides pieces of its solids, and
// what the kernel's separation measures besides their boundaries. Into `out`: [1 when there
// is any / 0, 1 when every one of its atoms (each such face, edge and vertex, and the edges
// and vertices of each such face and edge) has a PROVEN box (`sound_atom_box`, grown by its
// tolerance) / 0, then the union of those boxes (xmin, ymin, zmin, xmax, ymax, zmax) in
// the frame `shape` is placed in]. Reads only `shape`.
static void loose_geometry_of(const TopoDS_Shape& shape, std::vector<double>& out) {
  if (shape.IsNull()) {
    throw std::runtime_error("loose_geometry: base shape is null");
  }
  bool any = false, proven = true;
  double box[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  auto add = [&](const TopoDS_Shape& x, int kind) {
    if (kind == 1 && BRep_Tool::Degenerated(TopoDS::Edge(x))) {
      return;  // a point: its vertex is boxed as a vertex
    }
    std::array<double, 6> r{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    if (!proven || !sound_atom_box(x, kind, r)) {
      proven = false;
      return;
    }
    for (int k = 0; k < 3; ++k) {
      box[k] = any ? std::min(box[k], r[k]) : r[k];
      box[k + 3] = any ? std::max(box[k + 3], r[k + 3]) : r[k + 3];
    }
    any = true;
  };
  bool found = false;
  for (TopExp_Explorer ef(shape, TopAbs_FACE, TopAbs_SOLID); ef.More(); ef.Next()) {
    found = true;
    add(ef.Current(), 2);
    for (TopExp_Explorer ee(ef.Current(), TopAbs_EDGE); ee.More(); ee.Next()) {
      add(ee.Current(), 1);
    }
    for (TopExp_Explorer ev(ef.Current(), TopAbs_VERTEX); ev.More(); ev.Next()) {
      add(ev.Current(), 0);
    }
  }
  for (TopExp_Explorer ee(shape, TopAbs_EDGE, TopAbs_FACE); ee.More(); ee.Next()) {
    found = true;
    add(ee.Current(), 1);
    for (TopExp_Explorer ev(ee.Current(), TopAbs_VERTEX); ev.More(); ev.Next()) {
      add(ev.Current(), 0);
    }
  }
  for (TopExp_Explorer ev(shape, TopAbs_VERTEX, TopAbs_EDGE); ev.More(); ev.Next()) {
    found = true;
    add(ev.Current(), 0);
  }
  // Non-solid geometry that is all degenerate (no atom boxed) has no proven box either.
  proven = proven && (!found || any);
  out.push_back(found ? 1.0 : 0.0);
  out.push_back(found && proven ? 1.0 : 0.0);
  for (double v : box) {
    out.push_back(found && proven ? v : 0.0);
  }
}

void OcctCtx::loose_geometry(std::size_t h, rust::Vec<double>& out) const {
  try {
    std::vector<double> v;
    loose_geometry_of(at(h), v);
    for (double x : v) {
      out.push_back(x);
    }
  } catch (...) {
    throw std::runtime_error(kernel_error("loose_geometry"));
  }
}

// The COLLISION MESH of the SOLIDS of shape `h` alone (`collision_mesh` of a compound of
// every solid of it, at the shape's own location: the same frame, pose and outputs), its
// non-solid geometry (`loose_geometry`) left out. An error for a shape without a solid.
// Reads only `shape`: the compound is built of the solids of a PRIVATE copy of it
// (`BRep_Builder::Add` freezes — writes — each component's TShape, so adding the arena's own
// solids would write to shapes other threads read), and `collision_mesh_of` meshes a private
// copy of that compound — geometry copied bit for bit and the sharing kept, so exactly the
// triangles, bands and deviation of the arena's solids. Several such meshes, and meshes of
// other shapes, may be built at once.
double OcctCtx::solids_collision_mesh(std::size_t h, double deflection,
                                      rust::Vec<double>& out_positions,
                                      rust::Vec<std::uint32_t>& out_indices,
                                      rust::Vec<double>& out_pose, rust::Vec<double>& out_faces,
                                      rust::Vec<std::uint32_t>& out_tri_faces) const {
  try {
    const TopoDS_Shape& shape = at(h);
    if (shape.IsNull()) {
      throw std::runtime_error("solids_collision_mesh: base shape is null");
    }
    // A shape without a solid fails before it is copied (the explorer only reads it).
    if (!TopExp_Explorer(shape, TopAbs_SOLID).More()) {
      throw std::runtime_error("solids_collision_mesh: the shape has no solid");
    }
    // The solids in the shape's own frame (its location taken off, its orientation kept,
    // as `collision_mesh_of` meshes the shape), then placed where the shape is.
    BRepBuilderAPI_Copy copier(shape.Located(TopLoc_Location()), Standard_True,
                               Standard_False);
    const TopoDS_Shape local = copier.Shape();
    TopoDS_Compound solids;
    BRep_Builder bb;
    bb.MakeCompound(solids);
    std::size_t n = 0;
    for (TopExp_Explorer ex(local, TopAbs_SOLID); ex.More(); ex.Next()) {
      bb.Add(solids, ex.Current());
      ++n;
    }
    if (n == 0) {
      throw std::runtime_error("solids_collision_mesh: the shape has no solid");
    }
    std::vector<double> positions, pose, faces;
    std::vector<std::uint32_t> indices, tri_faces;
    const double deviation = collision_mesh_of(solids.Located(shape.Location()), deflection,
                                               positions, indices, pose, faces, tri_faces);
    for (double v : positions) {
      out_positions.push_back(v);
    }
    for (std::uint32_t v : indices) {
      out_indices.push_back(v);
    }
    for (double v : pose) {
      out_pose.push_back(v);
    }
    for (double v : faces) {
      out_faces.push_back(v);
    }
    for (std::uint32_t v : tri_faces) {
      out_tri_faces.push_back(v);
    }
    return deviation;
  } catch (...) {
    throw std::runtime_error(kernel_error("solids_collision_mesh"));
  }
}

// ---- kernel signal handling --------------------------------------------------------
// `OSD::SetSignal` installs PROCESS-WIDE handlers for SIGFPE, SIGHUP, SIGINT, SIGQUIT,
// SIGILL, SIGBUS, SIGSYS and SIGSEGV. This OCCT is built with OCC_CONVERT_SIGNALS: its
// handler can only turn a fault into a Standard_Failure by longjmp-ing to an
// OCC_CATCH_SIGNALS frame of the FAULTING thread (OCCT's own algorithms — booleans,
// meshing, HLR, fillets — open those around their work). With no such frame, which is
// every frame of this shim and of its Rust caller, `Standard_ErrorHandler::Abort` prints
// "*** Abort *** ..." and calls exit(1) FROM INSIDE THE SIGNAL HANDLER while every other
// thread keeps running kernel code. exit() then runs the kernel's static destructors
// under those threads; they fault in turn, each calls exit() again, and the process
// ends in a SIGSEGV cascade or deadlocks inside exit() (a hung test binary — both seen
// in the parallel `cargo test` run). The same install made Ctrl-C a no-op (OCCT's
// SIGINT handler only arms a flag) and replaced the Rust runtime's stack-overflow
// handler.
//
// So OCCT's fault-to-exception conversion is kept exactly where it can work:
// - SIGSEGV / SIGBUS / SIGFPE / SIGILL go to `kernel_fault_handler`. Inside an OCCT
//   OCC_CATCH_SIGNALS region it hands the fault to OCCT's converter (the kernel op fails
//   with a Standard_Failure -> a clean Rust Err, as before). Anywhere else it hands it to
//   the disposition that was installed BEFORE OCCT's (the Rust runtime's handler, or the
//   default action): the process ends on the spot with that signal — no exit() from a
//   signal handler, no static destructors under live threads, no hang.
// - SIGINT / SIGHUP / SIGQUIT / SIGSYS get their previous dispositions back.
static const int KERNEL_FAULT_SIGNALS[] = {SIGSEGV, SIGBUS, SIGFPE, SIGILL};
static const int KERNEL_FOREIGN_SIGNALS[] = {SIGINT, SIGHUP, SIGQUIT, SIGSYS};
static struct sigaction g_fault_before[NSIG];  // each fault signal's pre-OCCT disposition
static struct sigaction g_fault_occt[NSIG];    // OCCT's converter for it

// Deliver `sig` to the disposition `to` (async-signal-safe: sigaction/raise only).
static void forward_signal(const struct sigaction& to, int sig, siginfo_t* info,
                           void* uctx) {
  if ((to.sa_flags & SA_SIGINFO) != 0) {
    to.sa_sigaction(sig, info, uctx);
  } else if (to.sa_handler != SIG_DFL && to.sa_handler != SIG_IGN) {
    to.sa_handler(sig);
  } else {
    // The default action (and never "ignore" a fault, which would re-fault forever):
    // restore it and re-raise — the signal is blocked while this handler runs, so it
    // terminates the process the moment the handler returns.
    struct sigaction dfl;
    std::memset(&dfl, 0, sizeof dfl);
    dfl.sa_handler = SIG_DFL;
    sigemptyset(&dfl.sa_mask);
    sigaction(sig, &dfl, nullptr);
    raise(sig);
  }
}

static void kernel_fault_handler(int sig, siginfo_t* info, void* uctx) {
  // IsInTryBlock is the exact test OCCT's own handler makes before it gives up and
  // calls exit(): "does the faulting thread have an OCC_CATCH_SIGNALS frame?".
  if (Standard_ErrorHandler::IsInTryBlock()) {
    forward_signal(g_fault_occt[sig], sig, info, uctx);  // longjmps into that frame
  } else {
    forward_signal(g_fault_before[sig], sig, info, uctx);
  }
}

// Once per process, under `ctx_init_mutex`.
static void install_kernel_signal_handlers() {
  for (int sig : KERNEL_FAULT_SIGNALS) {
    sigaction(sig, nullptr, &g_fault_before[sig]);
  }
  struct sigaction foreign_before[sizeof KERNEL_FOREIGN_SIGNALS / sizeof(int)];
  for (std::size_t i = 0; i < sizeof KERNEL_FOREIGN_SIGNALS / sizeof(int); ++i) {
    sigaction(KERNEL_FOREIGN_SIGNALS[i], nullptr, &foreign_before[i]);
  }
  // `Standard_False`: do not also unmask the floating-point exceptions.
  OSD::SetSignal(Standard_False);
  for (std::size_t i = 0; i < sizeof KERNEL_FOREIGN_SIGNALS / sizeof(int); ++i) {
    sigaction(KERNEL_FOREIGN_SIGNALS[i], &foreign_before[i], nullptr);
  }
  struct sigaction dispatch;
  std::memset(&dispatch, 0, sizeof dispatch);
  dispatch.sa_sigaction = kernel_fault_handler;
  // SA_ONSTACK: a Rust thread's stack overflow must reach the Rust runtime's handler on
  // the thread's alternate signal stack (it cannot run on the exhausted stack).
  dispatch.sa_flags = SA_SIGINFO | SA_ONSTACK;
  sigemptyset(&dispatch.sa_mask);
  for (int sig : KERNEL_FAULT_SIGNALS) {
    sigaction(sig, &dispatch, &g_fault_occt[sig]);
  }
}

rust::String occt_version() { return rust::String(OCC_VERSION_COMPLETE); }

bool render_uses_x11() {
#if defined(DATUM_RENDER_XW)
  return true;
#else
  return false;
#endif
}

#if defined(DATUM_RENDER_XW)
// Xlib's own declaration (<X11/Xlib.h> is not included: its macros — `None`, `Status`,
// `Bool` … — collide with OpenCascade names). libX11 is linked by build.rs.
extern "C" void XSetAuthorization(char* name, int namelen, char* data, int datalen);
#endif

void set_x_authorization(rust::Slice<const std::uint8_t> cookie) {
#if defined(DATUM_RENDER_XW)
  // Xlib copies both buffers; every later XOpenDisplay (the render's display connection,
  // `viewer_render.cpp`) presents this cookie instead of looking one up in XAUTHORITY.
  static char name[] = "MIT-MAGIC-COOKIE-1";
  std::vector<char> data(cookie.begin(), cookie.end());
  XSetAuthorization(name, static_cast<int>(sizeof(name) - 1), data.data(),
                    static_cast<int>(data.size()));
#else
  (void)cookie;
#endif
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
    // Secondary defense: let OCCT route a low-level CPU fault inside one of its own
    // guarded algorithms (e.g. SIGFPE on a degenerate arithmetic path inside a
    // boolean/extrema algorithm) through Standard_Failure, so the per-method `catch`
    // turns it into a Rust Err — and ONLY there (see `install_kernel_signal_handlers`).
    // Platform-dependent and does NOT cover hangs or faults outside OCCT's guarded
    // regions, so input validation (finiteness / positivity, above) remains the
    // authoritative defense.
    install_kernel_signal_handlers();
    // Build OCCT's lazily-initialized data-exchange registries HERE, once, under
    // `ctx_init_mutex`: `STEPControl_Controller::Init()` (and its XCAF twin) is an
    // unlocked check-then-insert into a process-global controller registry, so the
    // first STEP reader/writer constructed on two test threads at once corrupted it
    // (the intermittent SIGSEGV in `XSControl_Controller::Record`). Every OCCT call
    // needs a context first, so after this the registries are only ever read.
    STEPControl_Controller::Init();
    STEPCAFControl_Controller::Init();
    (void)XCAFApp_Application::GetApplication();
    // The modeling kernel's two lazily-created global planes, for the same reason:
    // `BRepLib::Plane()` (every `BRepLib_MakeEdge2d`, e.g. HLR rebuilding projected
    // edges) and `ShapeBuild::PlaneXOY()` (shape healing) are an unlocked
    // `if (IsNull()) plane = new Geom_Plane` on a process-global handle, so two first
    // uses at once could free the plane the other thread is evaluating.
    (void)BRepLib::Plane();
    (void)ShapeBuild::PlaneXOY();
    return true;
  }();
  (void)messenger_silenced;

  return std::make_unique<OcctCtx>();
}

} // namespace datum_occt
