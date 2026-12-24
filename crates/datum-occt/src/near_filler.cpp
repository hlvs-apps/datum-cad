// The first half of a boolean, with only the faces and edges that may meet.
//
// OCCT intersects every face, edge and corner of one operand with every one of the other whose boxes
// meet. The box around the floor of a long curved track holds all that stands on the floor, and each
// small face and edge in it is then followed along the whole floor: a stop with twelve engraved letters
// took twenty times as long as a plain one. Here a pair that is proven to be apart (`Pieces::apart`) is
// not intersected. OCCT finds nothing in such a pair, only slowly, so the result is the same. "Apart" is
// by more than `SURELY_APART` beyond all tolerances of the two: whatever may touch or nearly touches is
// still looked at. So is every pair without a free-form face or edge, which OCCT solves in closed form,
// faster than it is looked up here.
//
// Tolerances may grow on the way, and that is what the margin of `SURELY_APART` is for. Only corners whose
// tolerance grew are matched anew by OCCT (`RepeatIntersection`, `BOPDS_Iterator::IntersectExt`), and
// those pairs are all looked at.

#include "src/near_filler.h"

#include <algorithm>
#include <map>

#include <BOPDS_DS.hxx>
#include <BOPDS_Iterator.hxx>
#include <BOPDS_Pair.hxx>
#include <BOPDS_Tools.hxx>
#include <BOPDS_VectorOfPair.hxx>
#include <BRep_Tool.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS_Shape.hxx>

#include "src/bounds.h"

namespace datum_occt {
namespace {

// Beyond their tolerances (mm).
constexpr double SURELY_APART = 1e-3;

// The largest tolerance of `s`, its edges and corners.
double tolerance_of(const TopoDS_Shape& s) {
  return std::max({BRep_Tool::MaxTolerance(s, TopAbs_FACE), BRep_Tool::MaxTolerance(s, TopAbs_EDGE),
                   BRep_Tool::MaxTolerance(s, TopAbs_VERTEX)});
}

bool has_free_form(const TopoDS_Shape& s) {
  for (const TopAbs_ShapeEnum type : {TopAbs_FACE, TopAbs_EDGE}) {
    for (TopExp_Explorer ex(s, type); ex.More(); ex.Next()) {
      if (free_form(ex.Current())) {
        return true;
      }
    }
  }
  return false;
}

// The pairs of sub-shapes whose boxes meet, without those that are apart.
class NearPairs : public BOPDS_Iterator {
 public:
  using BOPDS_Iterator::BOPDS_Iterator;

  std::size_t left_out = 0;

 protected:
  void Intersect(const Handle(IntTools_Context)& context, const Standard_Boolean oriented,
                 const Standard_Real fuzzy) override {
    BOPDS_Iterator::Intersect(context, oriented, fuzzy);
    std::map<int, bool> kinds;
    const auto curved = [&](int index) {
      const auto it = kinds.find(index);
      return it != kinds.end()
                 ? it->second
                 : kinds.emplace(index, free_form(myDS->ShapeInfo(index).Shape())).first->second;
    };
    std::map<int, Pieces> known;
    const auto pieces = [&](int index) -> Pieces& {
      const auto it = known.find(index);
      if (it != known.end()) {
        return it->second;
      }
      const TopoDS_Shape& s = myDS->ShapeInfo(index).Shape();
      const int kind = s.ShapeType() == TopAbs_VERTEX ? 0 : s.ShapeType() == TopAbs_EDGE ? 1 : 2;
      return known.emplace(index, Pieces(s, kind, tolerance_of(s))).first->second;
    };
    for (const auto& [one, other] : {std::pair{TopAbs_VERTEX, TopAbs_EDGE},
                                     std::pair{TopAbs_EDGE, TopAbs_EDGE},
                                     std::pair{TopAbs_VERTEX, TopAbs_FACE},
                                     std::pair{TopAbs_EDGE, TopAbs_FACE},
                                     std::pair{TopAbs_FACE, TopAbs_FACE}}) {
      BOPDS_VectorOfPair& pairs = myLists.ChangeValue(BOPDS_Tools::TypeToInteger(one, other));
      int kept = 0;
      for (int k = 0; k < pairs.Length(); ++k) {
        const BOPDS_Pair pair = pairs.Value(k);
        int i = 0, j = 0;
        pair.Indices(i, j);
        if (!(curved(i) || curved(j)) ||
            !Pieces::apart(pieces(i), pieces(j), SURELY_APART + fuzzy)) {
          pairs.ChangeValue(kept++) = pair;
        }
      }
      left_out += static_cast<std::size_t>(pairs.Length() - kept);
      while (pairs.Length() > kept) {
        pairs.EraseLast();
      }
    }
  }
};

}  // namespace

void NearFiller::Init(const Message_ProgressRange& range) {
  BOPAlgo_PaveFiller::Init(range);
  if (HasErrors() || std::none_of(myArguments.begin(), myArguments.end(), has_free_form)) {
    return;
  }
  NearPairs* near = new NearPairs(myAllocator);
  delete myIterator;
  myIterator = near;  // which it owns
  near->SetRunParallel(myRunParallel);
  near->SetDS(myDS);
  near->Prepare(myContext, myUseOBB, myFuzzyValue);
  left_out_ = near->left_out;
}

}  // namespace datum_occt
