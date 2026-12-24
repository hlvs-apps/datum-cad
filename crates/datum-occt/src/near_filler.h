// The first half of a boolean, without small faces and edges that are apart from a long one (see
// near_filler.cpp).
#pragma once

#include <cstddef>

#include <BOPAlgo_PaveFiller.hxx>

namespace datum_occt {

class NearFiller : public BOPAlgo_PaveFiller {
 public:
  // How many pairs of sub-shapes were left out.
  std::size_t left_out() const { return left_out_; }

 protected:
  void Init(const Message_ProgressRange& range) override;

 private:
  std::size_t left_out_ = 0;
};

}  // namespace datum_occt
