// The triangles of a surface by their boxes: which lie near one another, or above a place.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>
#include <vector>

#include <BVH_BoxSet.hxx>
#include <BVH_Traverse.hxx>
#include <BVH_Tree.hxx>
#include <BVH_Types.hxx>
#include <gp_XYZ.hxx>

namespace datum_occt {

// (Its first node is the root. A place in the tree is no number of a triangle: `BVH_BoxSet::Element`.)
using Boxes = opencascade::handle<BVH_Tree<double, 3>>;

inline BVH_Vec3d vec(const gp_XYZ& p) { return BVH_Vec3d(p.X(), p.Y(), p.Z()); }

// A direction in which no wall of a usual part stands.
inline const gp_XYZ UP(0.38196601, 0.27639320, 0.88167787);

inline bool boxes_meet(const BVH_Vec3d& low, const BVH_Vec3d& high, const BVH_Vec3d& other_low,
                       const BVH_Vec3d& other_high, double room) {
  for (int k = 0; k < 3; ++k) {
    if (low[k] > other_high[k] + room || other_low[k] > high[k] + room) {
      return false;
    }
  }
  return true;
}

// Whether the line from `p` along `UP` comes within `room` of the box.
inline bool is_above(const gp_XYZ& p, const BVH_Vec3d& low, const BVH_Vec3d& high, double room) {
  double from = 0.0, to = HUGE_VAL;
  for (int k = 0; k < 3; ++k) {
    const double at = p.Coord(k + 1), up = UP.Coord(k + 1);
    const double all = room + 1e-9 * (1.0 + std::fabs(at));
    from = std::max(from, (low[k] - all - at) / up);
    to = std::min(to, (high[k] + all - at) / up);
  }
  return from <= to;
}

// Visits the triangles in the boxes that `meets` takes.
template <class Meets, class Use>
class Visit : public BVH_Traverse<double, 3> {
 public:
  Visit(Meets meets, Use use) : meets_(std::move(meets)), use_(std::move(use)) {}
  Standard_Boolean RejectNode(const BVH_Vec3d& low, const BVH_Vec3d& high,
                              double&) const override {
    return !meets_(low, high);
  }
  Standard_Boolean Accept(const Standard_Integer i, const double&) override {
    use_(i);
    return Standard_True;
  }

 private:
  Meets meets_;
  Use use_;
};

// Whether `use(i, j)` is true for any two whose boxes are within `room` of each other. By their places in
// the tree, i < j, each two once.
template <class Use>
bool any_two(const Boxes& boxes, double room, Use use) {
  std::vector<std::pair<int, int>> todo;
  if (boxes->Length() > 0) {
    todo.emplace_back(0, 0);
  }
  const auto parts = [&](int node) {
    return std::array<int, 2>{boxes->Child<0>(node), boxes->Child<1>(node)};
  };
  while (!todo.empty()) {
    const auto [a, b] = todo.back();
    todo.pop_back();
    const bool whole_a = boxes->IsOuter(a), whole_b = boxes->IsOuter(b);
    if (a == b && !whole_a) {
      const auto [first, second] = parts(a);
      todo.insert(todo.end(), {{first, first}, {second, second}, {first, second}});
      continue;
    }
    if (a != b && !boxes_meet(boxes->MinPoint(a), boxes->MaxPoint(a), boxes->MinPoint(b),
                              boxes->MaxPoint(b), room)) {
      continue;
    }
    if (whole_a && whole_b) {
      for (int i = boxes->BegPrimitive(a); i <= boxes->EndPrimitive(a); ++i) {
        for (int j = a == b ? i + 1 : boxes->BegPrimitive(b); j <= boxes->EndPrimitive(b); ++j) {
          if (use(std::min(i, j), std::max(i, j))) {
            return true;
          }
        }
      }
      continue;
    }
    for (const int x : whole_a ? std::array<int, 2>{a, -1} : parts(a)) {
      for (const int y : whole_b ? std::array<int, 2>{b, -1} : parts(b)) {
        if (x >= 0 && y >= 0) {
          todo.emplace_back(x, y);
        }
      }
    }
  }
  return false;
}

}  // namespace datum_occt
