// Where rays cross the faces of a shape, every crossing of every face (see rays.cpp).
#pragma once

#include <memory>
#include <vector>

class TopoDS_Shape;
class gp_Lin;

namespace datum_occt {

// The faces of one shape, prepared once for many rays.
class RayCaster {
 public:
  // Throws like the kernel does, and when a face's surface cannot be read exactly enough.
  explicit RayCaster(const TopoDS_Shape& s);
  ~RayCaster();
  RayCaster(const RayCaster&) = delete;
  RayCaster& operator=(const RayCaster&) = delete;

  // Whether this is the caster of `s` (it keeps its shape, so no other shape can take its place
  // in memory).
  bool casts_at(const TopoDS_Shape& s) const;

  // The parameters t >= 0, ascending, at which `ray` crosses a face. A crossing on an edge may
  // come once per face; a free-form face that is only touched is not crossed. Throws where the
  // crossings cannot be told: it never leaves one out.
  std::vector<double> crossings(const gp_Lin& ray);

 private:
  struct Faces;
  std::unique_ptr<Faces> faces_;
};

}  // namespace datum_occt
