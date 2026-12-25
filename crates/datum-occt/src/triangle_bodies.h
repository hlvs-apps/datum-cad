// What the kernel says about a body made from triangles, held against a measurement without a boolean
// (see triangle_bodies.cpp).
#pragma once

#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <Bnd_Box.hxx>
#include <TopoDS_Shape.hxx>

#include "src/measure.h"

namespace datum_occt {

// Whether plane faces of `body` stand for a round surface, or all of its faces are triangles, as in what
// comes from an STL or from a STEP file that holds triangles only, or was cut out of that.
bool of_triangles(const TopoDS_Shape& body);

// One body of a shape, with its box, and whether it is made of triangles, once that was asked.
struct BoxedBody {
  TopoDS_Shape shape;
  Bnd_Box box;
  std::optional<bool> triangles;
  bool made_of_them();
};

// What two shapes share, measured where one of them holds a body of triangles. It is measured when it
// is first asked for.
class TriangleCheck {
 public:
  TriangleCheck(const TopoDS_Shape& a, const TopoDS_Shape& b) : a_(a), b_(b) {}

  // Whether the two can share `volume` (mm^3), as the kernel says. Always so where no body of
  // triangles is among them. False also where that cannot be measured.
  bool allows(double volume);

  // Why not, where it does not allow a volume, for the one that the kernel found.
  std::string why(double volume) const;

  // Whether that is because nothing can be measured: then the kernel need not be asked again.
  bool unknown() const;

 private:
  TopoDS_Shape a_, b_;
  // The pairs of their bodies that have to be looked at, and what those share along each direction.
  std::optional<std::vector<std::pair<BoxedBody, BoxedBody>>> pairs_;
  std::vector<Integral> seen_;
};

// Throws where `a` and `b`, between which the kernel finds a gap, share a volume. Where that cannot be
// measured: where their faces cross, or not all of them could be looked at (`Crosser`).
void require_apart(const TopoDS_Shape& a, const TopoDS_Shape& b);

// What a boolean of the first of its operands with the others makes.
enum class Makes { Difference, Union, Intersection };

// Throws (E0417) where one of `operands` holds a body of triangles and the volume of `result`, what the
// kernel made of them, is not what follows from the volumes that each two of them share. `name` is the
// boolean's. Where that cannot be measured it throws, too, unless the crossings of their faces were
// `searched` everywhere: then the result is as good as that of any other bodies.
void require_shared(Makes makes, const char* name, const std::vector<TopoDS_Shape>& operands,
                    const TopoDS_Shape& result, bool searched);

// What to do where a boolean of `operands` is refused and one of them holds a body of triangles, to be put
// behind the reason. Empty where none does.
std::string triangle_remedy(const std::vector<TopoDS_Shape>& operands);

}  // namespace datum_occt
