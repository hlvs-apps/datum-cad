// The kernel's boolean of solids, without the parts of its work whose answer is known (see
// boolean.cpp).
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>

#include <BRepAlgoAPI_BooleanOperation.hxx>
#include <Standard_Version.hxx>

class TopoDS_Shape;

namespace datum_occt {

// Whether the faces of a closed shell are known to bound a positive volume, their normals outward.
// `false` when they bound a negative one, or nobody can say.
using OutwardShell = std::function<bool(const TopoDS_Shape& shell)>;

// `SolidBoolean` repeats steps from inside OCCT 7.9. Another version may do them differently, so
// there every boolean goes the kernel's own way: slower, and with the kernel's boxes.
constexpr bool SOLID_BOOLEAN_KNOWS_KERNEL = OCC_VERSION_MAJOR == 7 && OCC_VERSION_MINOR == 9;

// `BRepAlgoAPI_BooleanOperation` with the same result, but that no two faces are overlooked for the
// kernel's boxes of them (shape_box.h). Without `outward` the kernel tells shells apart itself.
class SolidBoolean : public BRepAlgoAPI_BooleanOperation {
 public:
  SolidBoolean() = default;
  explicit SolidBoolean(OutwardShell outward) : outward_(std::move(outward)) {}

  // Whether pairs of faces and edges that are proven apart are not intersected (`NearFiller`), and how
  // many were left out.
  void SetSparing(bool sparing) { sparing_ = sparing; }
  std::size_t left_out() const { return left_out_; }

  void Build(const Message_ProgressRange& range = Message_ProgressRange()) override;

 private:
  OutwardShell outward_;
  bool sparing_ = false;
  std::size_t left_out_ = 0;
};

// `BRepAlgoAPI_Common`, by the same way.
class SolidCommon : public SolidBoolean {
 public:
  SolidCommon() { SetOperation(BOPAlgo_COMMON); }
};

// TESTS: how many times a `SolidBoolean` on this thread put solids together without asking the
// kernel's point classifier.
std::uint64_t outer_shells_known();

}  // namespace datum_occt
