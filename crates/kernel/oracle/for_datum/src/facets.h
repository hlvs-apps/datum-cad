// Facets that leave every shape as it is.
#pragma once
#include <TopoDS_Shape.hxx>
#include <vector>

namespace datum_occt {
class Facets {
 public:
  TopoDS_Shape of(const TopoDS_Shape& read) { return read; }
  struct Lost {
    TopoDS_Shape body;
    const char* why;
    bool gone;
  };
  const std::vector<Lost>& lost() const { return lost_; }

 private:
  std::vector<Lost> lost_;
};
}  // namespace datum_occt
