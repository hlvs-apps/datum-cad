// The first half of a boolean, with boxes that hold the faces, and without small faces and edges that
// are apart from a long one (see near_filler.cpp).
#pragma once

#include <cstddef>

#include <BOPAlgo_PaveFiller.hxx>

namespace datum_occt {

class NearFiller : public BOPAlgo_PaveFiller {
 public:
  // `sparing`: whether pairs that are proven apart are left out.
  NearFiller(const Handle(NCollection_BaseAllocator)& allocator, bool sparing)
      : BOPAlgo_PaveFiller(allocator), sparing_(sparing) {}

  // How many pairs of sub-shapes were left out.
  std::size_t left_out() const { return left_out_; }

 protected:
  void Init(const Message_ProgressRange& range) override;

 private:
  bool sparing_;
  std::size_t left_out_ = 0;

  void hold_faces();
};

}  // namespace datum_occt
