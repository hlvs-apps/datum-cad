// How closed surfaces made of triangles stand to one another.
//
// A mesh is told from its surfaces: one inside another is a hollow in it, one beside it a body of its
// own. One corner does not tell which. Where two surfaces run through one another it depends on the
// corner, and then the mesh is no body at all. So two things are asked, and both have to agree: whether
// any two triangles cross, and on which side of the other surface every corner and every triangle lies.
//
// Surfaces may touch: a hollow may reach up to the wall, and a body may stand on another. What reaches
// no further than `TOUCH` through the other touches it, and does not cross it.

#include "src/nested.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include <BVH_Tools.hxx>
#include <BVH_Traverse.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Shape.hxx>

#include "src/overlap.h"

namespace datum_occt {
namespace {

using Corners = std::array<gp_XYZ, 3>;

// How far (mm) two surfaces that touch may reach through one another: files round their corners, and
// a wall that stands askew is then in two places.
constexpr double TOUCH = 1e-4;

BVH_Vec3d vec(const gp_XYZ& p) { return BVH_Vec3d(p.X(), p.Y(), p.Z()); }

gp_XYZ normal_of(const Corners& t) { return (t[1] - t[0]).Crossed(t[2] - t[0]); }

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

bool boxes_meet(const BVH_Vec3d& low, const BVH_Vec3d& high, const BVH_Vec3d& other_low,
                const BVH_Vec3d& other_high, double room) {
  for (int k = 0; k < 3; ++k) {
    if (low[k] > other_high[k] + room || other_low[k] > high[k] + room) {
      return false;
    }
  }
  return true;
}

// Whether two triangles run through one another, by more than `TOUCH`.
bool cross(const Corners& a, const Corners& b) {
  const gp_XYZ na = normal_of(a), nb = normal_of(b);
  const double la = na.Modulus(), lb = nb.Modulus();
  if (!(la > 0.0 && lb > 0.0)) {
    return false;  // a line: those beside it tell
  }
  // How far the corners of each lie above the plane of the other: some above, and some below.
  const auto above = [](const Corners& t, const gp_XYZ& from, const gp_XYZ& normal) {
    return std::array<double, 3>{(t[0] - from).Dot(normal), (t[1] - from).Dot(normal),
                                 (t[2] - from).Dot(normal)};
  };
  const std::array<double, 3> da = above(a, b[0], nb / lb), db = above(b, a[0], na / la);
  for (const std::array<double, 3>& d : {da, db}) {
    const auto [least, most] = std::minmax({d[0], d[1], d[2]});
    if (least >= -TOUCH || most <= TOUCH) {
      return false;
    }
  }
  // Each covers a stretch of the line that the two planes meet in.
  gp_XYZ along = na.Crossed(nb);
  const double sine = along.Modulus() / (la * lb);
  if (!(sine > 0.0)) {
    return false;
  }
  along /= along.Modulus();
  const auto stretch = [&](const Corners& t, const std::array<double, 3>& d) {
    std::pair<double, double> out(HUGE_VAL, -HUGE_VAL);
    for (int k = 0; k < 3; ++k) {
      const int l = (k + 1) % 3;
      if ((d[k] < 0.0) != (d[l] < 0.0)) {
        const gp_XYZ p = t[k] + (t[l] - t[k]) * (d[k] / (d[k] - d[l]));
        const double s = (p - a[0]).Dot(along);
        out = {std::min(out.first, s), std::max(out.second, s)};
      }
    }
    return out;
  };
  const auto [a0, a1] = stretch(a, da);
  const auto [b0, b1] = stretch(b, db);
  // (Two ridges that touch crosswise share a stretch too, as short as they are deep in one another.)
  return (std::min(a1, b1) - std::max(a0, b0)) * sine > TOUCH;
}

// A direction in which no wall of a usual part stands.
const gp_XYZ UP(0.38196601, 0.27639320, 0.88167787);

}  // namespace

ClosedMesh::ClosedMesh(const std::vector<gp_XYZ>& corners, const std::vector<Triangle>& triangles)
    : corners_(corners),
      triangles_(triangles),
      low_(HUGE_VAL, HUGE_VAL, HUGE_VAL),
      high_(-HUGE_VAL, -HUGE_VAL, -HUGE_VAL) {
  for (std::size_t i = 0; i < triangles.size(); ++i) {
    const Corners t = at(static_cast<int>(i));
    // (About a corner of it: far from the origin the volume would be lost in the rounding.)
    const gp_XYZ& from = corners[triangles[0][0]];
    const gp_XYZ normal = normal_of(t);
    volume_ += (t[0] - from).Dot(normal) / 6.0;
    area_ += normal.Modulus() / 2.0;
    for (const gp_XYZ& p : t) {
      low_ = low_.cwiseMin(vec(p));
      high_ = high_.cwiseMax(vec(p));
    }
  }
}

// (A corner is known to within 1e-6.)
bool ClosedMesh::is_flat() const { return std::fabs(volume_) <= 0.5e-6 * area_; }

std::array<gp_XYZ, 3> ClosedMesh::at(int triangle) const {
  const Triangle& t = triangles_[static_cast<std::size_t>(triangle)];
  return {corners_[t[0]], corners_[t[1]], corners_[t[2]]};
}

const opencascade::handle<BVH_Tree<double, 3>>& ClosedMesh::tree() const {
  if (boxes_.IsNull()) {
    boxes_ = new BVH_BoxSet<double, 3>();
    boxes_->SetSize(triangles_.size());
    for (std::size_t i = 0; i < triangles_.size(); ++i) {
      BVH_Box<double, 3> box;
      for (const gp_XYZ& p : at(static_cast<int>(i))) {
        box.Add(vec(p));
      }
      boxes_->Add(static_cast<int>(i), box);
    }
  }
  return boxes_->BVH();
}

bool ClosedMesh::runs_through(const ClosedMesh& other) const {
  class Pairs : public BVH_PairTraverse<double, 3> {
   public:
    Pairs(const ClosedMesh& a, const ClosedMesh& b) : a_(a), b_(b) {}
    Standard_Boolean RejectNode(const BVH_Vec3d& low, const BVH_Vec3d& high,
                                const BVH_Vec3d& other_low, const BVH_Vec3d& other_high,
                                double&) const override {
      return !boxes_meet(low, high, other_low, other_high, 0.0);
    }
    Standard_Boolean Accept(const Standard_Integer i, const Standard_Integer j) override {
      found = cross(a_.at(a_.boxes_->Element(i)), b_.at(b_.boxes_->Element(j)));
      return found;
    }
    Standard_Boolean Stop() const override { return found; }
    bool found = false;

   private:
    const ClosedMesh &a_, &b_;
  };
  Pairs pairs(*this, other);
  pairs.Select(tree(), other.tree());
  return pairs.found;
}

// The triangles that `p` lies on.
std::vector<int> ClosedMesh::close_to(const gp_XYZ& p) const {
  std::vector<int> out;
  const BVH_Vec3d q = vec(p);
  Visit visit([&](const BVH_Vec3d& low,
                  const BVH_Vec3d& high) { return boxes_meet(low, high, q, q, TOUCH); },
              [&](int i) {
                const int triangle = boxes_->Element(i);
                const Corners t = at(triangle);
                if (BVH_Tools<double, 3>::PointTriangleSquareDistance(
                        q, vec(t[0]), vec(t[1]), vec(t[2])) <= TOUCH * TOUCH) {
                  out.push_back(triangle);
                }
              });
  visit.Select(tree());
  return out;
}

// Whether `p`, which does not lie on it, is inside: from there one more triangle above faces out than
// in, or the other way round.
bool ClosedMesh::holds(const gp_XYZ& p) const {
  int turns = 0;
  bool told = true;
  // The sides of a triangle as seen from `p`, turned by `UP`: all to one side where it is above or
  // below. (Two triangles see their common side as the same number, so no gap is between them.)
  const auto look = [&](int i) {
    Corners t = at(boxes_->Element(i));
    double size = 0.0;
    for (gp_XYZ& q : t) {
      q -= p;
      size = std::max(size, q.SquareModulus());
    }
    const std::array<double, 3> side{UP.Dot(t[0].Crossed(t[1])), UP.Dot(t[1].Crossed(t[2])),
                                     UP.Dot(t[2].Crossed(t[0]))};
    const auto [least, most] = std::minmax({side[0], side[1], side[2]});
    const double room = 1e-12 * size;
    if (least < -room && most > room) {
      return;
    }
    const double facing = side[0] + side[1] + side[2], height = t[0].Dot(normal_of(t));
    if (least <= room && most >= -room) {
      told = false;  // the line goes along its side
    } else if ((height > 0.0) == (facing > 0.0)) {
      turns += facing > 0.0 ? 1 : -1;
    }
  };
  const BVH_Vec3d q = vec(p);
  Visit visit(
      [&](const BVH_Vec3d& low, const BVH_Vec3d& high) {
        double from = 0.0, to = HUGE_VAL;
        for (int k = 0; k < 3; ++k) {
          const double up = UP.Coord(k + 1), room = 1e-9 * (1.0 + std::fabs(q[k]));
          from = std::max(from, (low[k] - room - q[k]) / up);
          to = std::min(to, (high[k] + room - q[k]) / up);
        }
        return from <= to;
      },
      look);
  visit.Select(tree());
  if (told) {
    return turns != 0;
  }
  // By the angle that each triangle is seen under, then.
  double seen = 0.0;
  for (std::size_t i = 0; i < triangles_.size(); ++i) {
    Corners t = at(static_cast<int>(i));
    for (gp_XYZ& corner : t) {
      corner -= p;
    }
    const auto& [a, b, c] = t;
    const double la = a.Modulus(), lb = b.Modulus(), lc = c.Modulus();
    seen += std::atan2(a.Dot(b.Crossed(c)),
                       la * lb * lc + a.Dot(b) * lc + b.Dot(c) * la + c.Dot(a) * lb);
  }
  return std::fabs(seen) > M_PI;  // (2 pi once around)
}

ClosedMesh::Places ClosedMesh::places_in(const ClosedMesh& other) const {
  Places places;
  std::vector<std::size_t> corners;
  const auto look = [&](const gp_XYZ& p) { (other.holds(p) ? places.in : places.out) = true; };
  // What is outside of its box is outside.
  for (int k = 0; k < 3; ++k) {
    places.out = places.out || low_[k] < other.low_[k] - TOUCH || high_[k] > other.high_[k] + TOUCH;
  }
  Visit visit(
      [&](const BVH_Vec3d& low, const BVH_Vec3d& high) {
        return boxes_meet(low, high, other.low_, other.high_, TOUCH);
      },
      [&](int i) {
        const int triangle = boxes_->Element(i);
        const Triangle& by = triangles_[static_cast<std::size_t>(triangle)];
        corners.insert(corners.end(), by.begin(), by.end());
        const Corners t = at(triangle);
        const gp_XYZ middle = (t[0] + t[1] + t[2]) / 3.0, normal = normal_of(t);
        const std::vector<int> on = other.close_to(middle);
        if (on.empty()) {
          look(middle);
        }
        places.on = places.on || !on.empty();
        for (const int k : on) {
          const gp_XYZ its = normal_of(other.at(k));
          const double same = normal.Dot(its) * (volume_ * other.volume_ > 0.0 ? 1.0 : -1.0);
          // (Askew, on an edge of it, nothing is told.)
          if (std::fabs(same) > (1.0 - 1e-6) * normal.Modulus() * its.Modulus()) {
            (same > 0.0 ? places.along : places.against) = true;
          }
        }
      });
  visit.Select(tree());
  std::sort(corners.begin(), corners.end());
  corners.erase(std::unique(corners.begin(), corners.end()), corners.end());
  for (const std::size_t i : corners) {
    if (other.close_to(corners_[i]).empty()) {
      look(corners_[i]);
    } else {
      places.on = true;
    }
  }
  return places;
}

Stand ClosedMesh::to(const ClosedMesh& other, bool& touching) const {
  touching = false;
  if (!boxes_meet(low_, high_, other.low_, other.high_, 0.0)) {
    return Stand::Apart;
  }
  if (runs_through(other)) {
    return Stand::Unclear;
  }
  const Places here = places_in(other), there = other.places_in(*this);
  touching = here.on || there.on;
  const auto in = [](const Places& inner, const Places& outer) {
    return !inner.out && !inner.against && !outer.in && !outer.against;
  };
  const bool apart = !here.in && !here.along && !there.in && !there.along;
  const bool inside = in(here, there), around = in(there, here);
  if (int(apart) + int(inside) + int(around) != 1) {
    return Stand::Unclear;
  }
  return apart ? Stand::Apart : inside ? Stand::Inside : Stand::Around;
}

std::unique_ptr<ClosedFacets> ClosedFacets::of(const TopoDS_Shape& closed) {
  auto out = std::make_unique<ClosedFacets>();
  for (TopExp_Explorer ex(closed, TopAbs_FACE); ex.More(); ex.Next()) {
    Corners t;
    if (!facet(TopoDS::Face(ex.Current()), t)) {
      return nullptr;
    }
    const std::size_t n = out->corners_.size();
    out->corners_.insert(out->corners_.end(), t.begin(), t.end());
    out->triangles_.push_back({n, n + 1, n + 2});
  }
  if (out->triangles_.empty()) {
    return nullptr;
  }
  out->mesh_ = std::make_unique<ClosedMesh>(out->corners_, out->triangles_);
  return out;
}

}  // namespace datum_occt
