// Where the faces of two shapes cross, found without the kernel's intersections (see
// crossings.cpp).
#pragma once

#include <cstddef>
#include <map>
#include <memory>
#include <optional>
#include <vector>

#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

namespace datum_occt {

// A place where a face of one shape crosses a face of another, both as they stand in the shapes.
struct Crossing {
  gp_Pnt at;
  TopoDS_Face a, b;
  double sine;   // of the angle between the two there
  gp_Vec along;  // the line in which they cross
  gp_Vec normal_a, normal_b;  // of the two there, of length 1
  // This far beside it, no more than `LINE_OFF`, the two still draw apart, to either side: an edge of
  // both that runs closer is that line, however inexact.
  double room;
};

struct Crossings {
  std::vector<Crossing> found;
  // Whether everything was looked at: there was time, and every surface could be read.
  bool complete = true;
  // How many pairs of faces come near each other and were looked at.
  std::size_t pairs = 0;
};

// TESTS: after how many looks this thread gives up on two shapes. 0: as many as ever.
void set_most_looks(std::size_t most);

// Looks for crossings, and keeps what it read of the faces for the next look. Reads only the shapes.
class Crosser {
 public:
  Crosser();
  ~Crosser();
  Crosser(const Crosser&) = delete;
  Crosser& operator=(const Crosser&) = delete;

  // Every pair of a face of `a` and one of `b` that cross, but for a plane and a plane, cylinder or
  // cone: a place of each line in which they do, more than one of a long line. With `first` only one
  // place at all.
  Crossings between(const TopoDS_Shape& a, const TopoDS_Shape& b, bool first);

  // The distance of `a` and `b`, given what the kernel says it is: `gap` where that is right to
  // 0.001 mm, else less. For shapes that do not cross. Of a single face only what lies within it counts.
  // Nothing: not everything could be looked at.
  std::optional<double> nearer(const TopoDS_Shape& a, const TopoDS_Shape& b, double gap);

  // Whether two of their faces cross, or two faces or edges come within `gap` of each other, or that could
  // not be found out.
  bool may_be_within(const TopoDS_Shape& a, const TopoDS_Shape& b, double gap);

 private:
  std::optional<double> nearer(const TopoDS_Shape& a, const TopoDS_Shape& b, double gap,
                               double exact, std::size_t most);

  struct Faces;
  std::unique_ptr<Faces> faces_;
};

}  // namespace datum_occt
