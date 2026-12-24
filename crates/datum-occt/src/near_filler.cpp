// The first half of a boolean: what meets in its operands.
//
// OCCT intersects every face, edge and corner of one operand with every one of the other whose boxes
// meet. Its own box of a face can be too small (shape_box.cpp), so here each holds its face.
//
// And pairs of faces and edges that are apart can be left out. The box around the floor of a long curved track holds all that stands on the floor, and each
// small face and edge in it is then followed along the whole floor: a stop with twelve engraved letters
// took twenty times as long as a plain one. Here a pair that is proven to be apart (`LongShapes`) is not
// intersected. OCCT finds nothing in such a pair, only slowly, so the result is the same. "Apart" is by
// more than `SURELY_APART` beyond all tolerances of the two: whatever may touch or nearly touches is
// still looked at.
//
// Tolerances may grow on the way, and that is what the margin of `SURELY_APART` is for. Only corners whose
// tolerance grew are matched anew by OCCT (`RepeatIntersection`, `BOPDS_Iterator::IntersectExt`), and
// those pairs are all looked at.

#include "src/near_filler.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>
#include <vector>

#include <BOPDS_DS.hxx>
#include <BOPDS_Iterator.hxx>
#include <BOPDS_Pair.hxx>
#include <BOPDS_ShapeInfo.hxx>
#include <BOPDS_Tools.hxx>
#include <Bnd_Box.hxx>
#include <TopoDS_Shape.hxx>

#include "src/bounds.h"
#include "src/shape_box.h"

namespace datum_occt {
namespace {

// Beyond their tolerances (mm).
constexpr double SURELY_APART = 1e-3;

// The pairs that OCCT intersects, given instead of found.
class GivenPairs : public BOPDS_Iterator {
 public:
  using BOPDS_Iterator::BOPDS_Iterator;

  void add(int list, const BOPDS_Pair& pair) { myLists.ChangeValue(list).Append(pair); }
};

}  // namespace

// Makes every box of a face one that holds it, and looks for the pairs that meet again if any grew.
void NearFiller::hold_faces() {
  const auto same = [](const Bnd_Box& a, const Bnd_Box& b) {
    if (a.IsVoid() || b.IsVoid() || a.IsOpen() || b.IsOpen()) {
      return a.IsVoid() == b.IsVoid() && a.IsOpen() == b.IsOpen();
    }
    return a.CornerMin().IsEqual(b.CornerMin(), 0.0) && a.CornerMax().IsEqual(b.CornerMax(), 0.0);
  };
  bool grown = false;
  for (int i = 0; i < myDS->NbSourceShapes(); ++i) {
    BOPDS_ShapeInfo& info = myDS->ChangeShapeInfo(i);
    if (info.ShapeType() == TopAbs_FACE) {
      const Bnd_Box before = info.Box();
      add_missing(info.Shape(), info.ChangeBox());
      grown = grown || !same(before, info.Box());
    }
  }
  if (grown) {
    myIterator->Prepare(myContext, myUseOBB, myFuzzyValue);
  }
}

void NearFiller::Init(const Message_ProgressRange& range) {
  BOPAlgo_PaveFiller::Init(range);
  if (HasErrors()) {
    return;
  }
  hold_faces();
  if (!sparing_) {
    return;
  }
  LongShapes longs(/*tolerances=*/true);
  const auto atom = [&](int index, int kind) {
    const BOPDS_ShapeInfo& info = myDS->ShapeInfo(index);
    const double size = info.Box().IsVoid() ? 0.0 : std::sqrt(info.Box().SquareExtent());
    return LongShapes::Atom{index, info.Shape(), kind, size};
  };
  constexpr std::array TYPES{TopAbs_VERTEX, TopAbs_EDGE, TopAbs_FACE, TopAbs_SOLID};
  std::vector<std::pair<int, BOPDS_Pair>> kept;  // with the number of their list
  for (int one = 0; one < 4; ++one) {
    for (int other = one; other < 4; ++other) {
      const int list = BOPDS_Tools::TypeToInteger(TYPES[one], TYPES[other]);
      for (myIterator->Initialize(TYPES[one], TYPES[other]); myIterator->More(); myIterator->Next()) {
        int i = 0, j = 0;
        myIterator->Value(i, j);  // `i` is the one of type `one`
        if (other < 3 && longs.apart(atom(i, one), atom(j, other), SURELY_APART + myFuzzyValue)) {
          ++left_out_;
        } else {
          kept.emplace_back(list, BOPDS_Pair(std::min(i, j), std::max(i, j)));
        }
      }
    }
  }
  if (left_out_ == 0) {
    return;
  }
  GivenPairs* given = new GivenPairs(myAllocator);
  given->SetRunParallel(myRunParallel);
  given->SetDS(myDS);
  for (const auto& [list, pair] : kept) {
    given->add(list, pair);
  }
  delete myIterator;
  myIterator = given;  // which it owns
}

}  // namespace datum_occt
