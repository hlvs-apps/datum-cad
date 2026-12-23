// The kernel's boolean of solids, without the parts of its work whose answer is known.
//
// A part is cut many times, and a body with threads in it has thousands of faces, of which one cut
// changes a few dozen. OCCT rebuilds the solid from all of its faces after every cut, and to tell
// whether a shell it has put together is the outside of a solid or a hole in one, it asks a point
// classifier. That classifier meshes every curved face of the shell before it can answer. It took
// two fifths of the CPU time of the booleans of a printed machine.
//
// The question has an exact answer that costs next to nothing here: the volume the shell bounds is
// positive, or it is negative. Nearly all of its faces were taken over from an operand, and their
// shares in a volume are known (`FaceShare` in measure.h). `OutwardShell` answers from them; where
// it cannot, OCCT decides as ever.
//
// The last step is wasted on a face that no tool came near: OCCT measures every edge and vertex of
// the result against its faces, to raise the tolerances that say too little, and then does not touch
// those of an operand.
//
// The intersections before that stay on one thread. The pairs of faces could run side by side and
// give the same result, but it does not pay: checking a curve against its surfaces takes a lock of
// the whole process for every point (`OCC_CATCH_SIGNALS`), so a changed machine took as long as
// before and nearly twice the CPU time. Edges against faces share a context per thread, which
// carries state from one pair to the next.
//
// So `BooleanBuilder` runs the steps of `BOPAlgo_BOP` in their order, and puts the solids together
// itself where every shell is known to be the outside of one (`OuterShells`). Any other case (a
// hole, a warning, a face left over) goes the kernel's own way from the start of that step.

#include "src/boolean.h"

#include <utility>
#include <vector>

#include <BOPAlgo_Alerts.hxx>
#include <BOPAlgo_BOP.hxx>
#include <BOPAlgo_BuilderSolid.hxx>
#include <BOPAlgo_PaveFiller.hxx>
#include <BOPDS_DS.hxx>
#include <BOPTools_AlgoTools.hxx>
#include <BOPTools_MapOfSet.hxx>
#include <BOPTools_Set.hxx>
#include <BRep_Builder.hxx>
#include <Message_Report.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_DataMapOfShapeShape.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopTools_MapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopoDS_Solid.hxx>

namespace datum_occt {
namespace {

thread_local std::uint64_t t_outer_shells_known = 0;

// The solids that a set of faces bounds, when each shell the faces form is the outside of one.
class OuterShells : public BOPAlgo_BuilderSolid {
 public:
  explicit OuterShells(const OutwardShell& outward) : outward_(outward) {}

  // Whether `Areas` are the solids the kernel would build, without a word of complaint.
  bool build(const TopTools_ListOfShape& faces) {
    SetShapes(faces);
    Perform();
    const bool built = known_ && !HasErrors() && !HasWarnings();
    t_outer_shells_known += built ? 1 : 0;
    return built;
  }

 protected:
  void PerformAreas(const Message_ProgressRange&) override {
    myAreas.Clear();
    known_ = AvoidsInternal() || myLoopsInternal.IsEmpty();
    for (TopTools_ListOfShape::Iterator it(myLoops); known_ && it.More(); it.Next()) {
      known_ = outward_(it.Value());
      TopoDS_Solid solid;
      BRep_Builder().MakeSolid(solid);
      BRep_Builder().Add(solid, it.Value());
      myAreas.Append(solid);
    }
  }

  void PerformInternalShapes(const Message_ProgressRange&) override {}  // there are none

 private:
  bool AvoidsInternal() const { return myAvoidInternalShapes; }

  const OutwardShell& outward_;
  bool known_ = false;
};

class BooleanBuilder : public BOPAlgo_BOP {
 public:
  BooleanBuilder(const Handle(NCollection_BaseAllocator)& allocator, const OutwardShell& outward)
      : BOPAlgo_BOP(allocator), outward_(outward) {}

 protected:
  // The steps of `BOPAlgo_BOP::PerformInternal1`.
  void PerformInternal1(const BOPAlgo_PaveFiller& filler,
                        const Message_ProgressRange& range) override {
    myPaveFiller = const_cast<BOPAlgo_PaveFiller*>(&filler);
    myDS = myPaveFiller->PDS();
    myContext = myPaveFiller->Context();
    myFuzzyValue = myPaveFiller->FuzzyValue();
    myNonDestructive = myPaveFiller->NonDestructive();
    CheckData();
    if (HasErrors()) {
      return;
    }
    if (GetReport()->HasAlert(STANDARD_TYPE(BOPAlgo_AlertEmptyShape))) {
      GetReport()->Clear();
      BOPAlgo_BOP::PerformInternal1(filler, range);
      return;
    }
    Prepare();
    const auto images = [&](TopAbs_ShapeEnum type) {
      switch (type) {
        case TopAbs_VERTEX:
          return FillImagesVertices(Message_ProgressRange());
        case TopAbs_EDGE:
          return FillImagesEdges(Message_ProgressRange());
        case TopAbs_FACE:
          return FillImagesFaces(Message_ProgressRange());
        case TopAbs_SOLID:
          return images_of_solids();
        case TopAbs_COMPOUND:
          return FillImagesCompounds(Message_ProgressRange());
        default:
          return FillImagesContainers(type, Message_ProgressRange());
      }
    };
    for (const TopAbs_ShapeEnum type :
         {TopAbs_VERTEX, TopAbs_EDGE, TopAbs_WIRE, TopAbs_FACE, TopAbs_SHELL, TopAbs_SOLID,
          TopAbs_COMPSOLID, TopAbs_COMPOUND}) {
      if (HasErrors()) {
        return;
      }
      images(type);
      if (HasErrors()) {
        return;
      }
      BuildResult(type);
    }
    if (HasErrors()) {
      return;
    }
    if (!fused_solids()) {
      BuildShape(Message_ProgressRange());
    }
    if (!HasErrors()) {
      PrepareHistory(Message_ProgressRange());
    }
    if (!HasErrors()) {
      PostTreat(Message_ProgressRange());
    }
  }

 private:
  // `BOPAlgo_Builder::FillImagesSolids`.
  void images_of_solids() {
    TopTools_DataMapOfShapeShape drafts;
    FillIn3DParts(drafts, Message_ProgressRange());
    if (HasErrors()) {
      return;
    }
    if (!split_solids(drafts)) {
      BuildSplitSolids(drafts, Message_ProgressRange());
    }
    if (!HasErrors()) {
      FillInternalShapes(Message_ProgressRange());
    }
  }

  // What `BuildSplitSolids` does with the solids of `drafts`, each a source solid with its faces
  // split: the solids that its faces and those of others inside it bound. Leaves everything as it
  // is, and returns false, unless all of them are built.
  bool split_solids(const TopTools_DataMapOfShapeShape& drafts) {
    BOPTools_MapOfSet sets;
    TopTools_MapOfShape seen;
    TopTools_IndexedDataMapOfShapeListOfShape built;
    for (Standard_Integer i = 0; i < myDS->NbSourceShapes(); ++i) {
      const TopoDS_Shape& source = myDS->ShapeInfo(i).Shape();
      if (myDS->ShapeInfo(i).ShapeType() != TopAbs_SOLID) {
        continue;
      }
      const TopoDS_Shape* draft = drafts.Seek(source);
      if (draft == nullptr) {
        if (seen.Add(source)) {
          BOPTools_Set faces;
          faces.Add(source, TopAbs_FACE);
          sets.Add(faces);
        }
        continue;
      }
      const TopTools_ListOfShape* inside = myInParts.Seek(source);
      TopTools_ListOfShape solids;
      if (inside == nullptr || inside->IsEmpty()) {
        solids.Append(*draft);
      } else {
        TopTools_ListOfShape faces;
        for (TopExp_Explorer face(*draft, TopAbs_FACE); face.More(); face.Next()) {
          faces.Append(face.Current());
        }
        for (TopTools_ListOfShape::Iterator face(*inside); face.More(); face.Next()) {
          faces.Append(face.Value().Oriented(TopAbs_FORWARD));
          faces.Append(face.Value().Oriented(TopAbs_REVERSED));
        }
        OuterShells shells(outward_);
        if (!shells.build(faces)) {
          return false;
        }
        solids = shells.Areas();
      }
      built.Add(source, solids);
    }
    // A solid without faces of others inside it comes first among the images, as there.
    for (const bool split : {false, true}) {
      for (Standard_Integer k = 1; k <= built.Extent(); ++k) {
        const TopTools_ListOfShape* inside = myInParts.Seek(built.FindKey(k));
        if ((inside != nullptr && !inside->IsEmpty()) == split) {
          add_images(built.FindKey(k), built(k), sets);
        }
      }
    }
    return true;
  }

  void add_images(const TopoDS_Shape& source, const TopTools_ListOfShape& solids,
                  BOPTools_MapOfSet& sets) {
    if (myImages.IsBound(source)) {
      return;
    }
    TopTools_ListOfShape* images = myImages.Bound(source, TopTools_ListOfShape());
    for (TopTools_ListOfShape::Iterator it(solids); it.More(); it.Next()) {
      // Two sources can have the same solid: the first one stands for both.
      BOPTools_Set faces;
      faces.Add(it.Value(), TopAbs_FACE);
      const bool twin = sets.Contains(faces);
      const TopoDS_Shape& solid = sets.Added(faces).Shape();
      images->Append(solid);
      TopTools_ListOfShape* origins = myOrigins.ChangeSeek(solid);
      if (origins == nullptr) {
        origins = myOrigins.Bound(solid, TopTools_ListOfShape());
      }
      origins->Append(source);
      if (twin) {
        myShapesSD.Bind(it.Value(), solid);
      }
    }
  }

  // What `BuildShape` does for a fuse of solids whose results are all new: the solids that the
  // outermost faces bound. Returns false, with nothing done, for anything else.
  bool fused_solids() {
    if (myOperation != BOPAlgo_FUSE || myDims[0] != 3 || myDims[1] != 3 ||
        CheckArgsForOpenSolid()) {
      return false;
    }
    TopTools_MapOfShape sources;
    for (const TopTools_ListOfShape* list : {&myArguments, &myTools}) {
      for (TopTools_ListOfShape::Iterator it(*list); it.More(); it.Next()) {
        if (TopExp_Explorer(it.Value(), TopAbs_COMPSOLID).More()) {
          return false;
        }
        for (TopExp_Explorer solid(it.Value(), TopAbs_SOLID); solid.More(); solid.Next()) {
          sources.Add(solid.Current());
        }
      }
    }
    BuildRC(Message_ProgressRange());
    // A face between two of the splits lies inside; one that a single split has is outermost.
    TopTools_IndexedDataMapOfShapeListOfShape sides;
    for (TopoDS_Iterator split(myRC); split.More(); split.Next()) {
      if (sources.Contains(split.Value())) {
        return false;
      }
      for (TopExp_Explorer face(split.Value(), TopAbs_FACE); face.More(); face.Next()) {
        if (face.Current().Orientation() == TopAbs_INTERNAL) {
          continue;
        }
        const Standard_Integer at = sides.FindIndex(face.Current());
        if (at == 0) {
          sides.Add(face.Current(), TopTools_ListOfShape());
          sides(sides.Extent()).Append(split.Value());
        } else if (sides.FindKey(at).Orientation() != face.Current().Orientation()) {
          sides(at).Append(split.Value());
        }
      }
    }
    TopTools_ListOfShape faces;
    for (Standard_Integer k = 1; k <= sides.Extent(); ++k) {
      if (sides(k).Extent() == 1) {
        faces.Append(sides.FindKey(k));
      }
    }
    TopoDS_Shape result;
    BOPTools_AlgoTools::MakeContainer(TopAbs_COMPOUND, result);
    if (!faces.IsEmpty()) {
      OuterShells shells(outward_);
      shells.SetContext(myContext);
      shells.SetAvoidInternalShapes(Standard_True);
      if (!shells.build(faces)) {
        return false;
      }
      for (TopTools_ListOfShape::Iterator solid(shells.Areas()); solid.More(); solid.Next()) {
        BRep_Builder().Add(result, solid.Value());
      }
    }
    myShape = result;
    return true;
  }

  // `BOPAlgo_Builder::PostTreat` measures how far the edges and vertices of every face of the
  // result are from it, and raises the tolerances that say less. It never touches a source shape
  // (the operands stay as they are), and a source face has nothing else. So only the new faces
  // are measured.
  void PostTreat(const Message_ProgressRange& range) override {
    if (!myNonDestructive || TopExp_Explorer(myShape, TopAbs_EDGE, TopAbs_FACE).More()) {
      BOPAlgo_BOP::PostTreat(range);
      return;
    }
    TopTools_IndexedMapOfShape sources;
    for (Standard_Integer i = 0; i < myDS->NbSourceShapes(); ++i) {
      const TopAbs_ShapeEnum type = myDS->ShapeInfo(i).ShapeType();
      if (type == TopAbs_VERTEX || type == TopAbs_EDGE || type == TopAbs_FACE) {
        sources.Add(myDS->ShapeInfo(i).Shape());
      }
    }
    TopoDS_Compound made;
    BRep_Builder().MakeCompound(made);
    for (TopExp_Explorer face(myShape, TopAbs_FACE); face.More(); face.Next()) {
      if (!sources.Contains(face.Current())) {
        BRep_Builder().Add(made, face.Current());
      }
    }
    BOPTools_AlgoTools::CorrectTolerances(made, sources, 0.05, myRunParallel);
    BOPTools_AlgoTools::CorrectShapeTolerances(made, sources, myRunParallel);
  }

  const OutwardShell& outward_;
};

}  // namespace

std::uint64_t outer_shells_known() { return t_outer_shells_known; }

void SolidBoolean::Build(const Message_ProgressRange& range) {
  NotDone();
  Clear();
  if (myArguments.IsEmpty() || myTools.IsEmpty() || myOperation == BOPAlgo_UNKNOWN ||
      myOperation == BOPAlgo_SECTION) {
    BRepAlgoAPI_BooleanOperation::Build(range);
    return;
  }
  TopTools_ListOfShape all = myArguments;
  for (TopTools_ListOfShape::Iterator it(myTools); it.More(); it.Next()) {
    all.Append(it.Value());
  }
  IntersectShapes(all, Message_ProgressRange());
  if (HasErrors()) {
    return;
  }
  auto* const builder = new BooleanBuilder(myAllocator, outward_);
  builder->SetArguments(myArguments);
  builder->SetTools(myTools);
  builder->SetOperation(myOperation);
  myBuilder = builder;
  BuildResult(Message_ProgressRange());
}

}  // namespace datum_occt
