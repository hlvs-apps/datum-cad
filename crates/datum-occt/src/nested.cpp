// How closed surfaces made of triangles stand to one another.
//
// A mesh is told from its surfaces: one inside another is a hollow in it, one beside it a body of its
// own. One corner does not tell which. Where two surfaces run through one another it depends on the
// corner, and then the mesh is no body at all. So two things are asked, and both have to agree: whether
// any two triangles cross, and on which side of the other surface every corner and every triangle lies.
//
// Surfaces may touch: a hollow may reach up to the wall, and a body may stand on another. What reaches
// no further than `TOUCH` through the other touches it, and does not cross it.
//
// One surface may run through itself: a top that is drawn in below the bottom. Every edge of it still has
// two triangles, but some places are in it twice, or in it the wrong way round. Those lie beside the lines
// where triangles that are no neighbours cross, or where an edge of one lies on another. So those lines
// are looked for, and the places around each are asked how often the surface goes round them. Most of
// them need not be asked, however many there are: `Doubts` tells where nothing can be wrong.

#include "src/nested.h"

#include <algorithm>
#include <cmath>
#include <deque>
#include <mutex>
#include <optional>
#include <utility>

#include <BVH_Tools.hxx>
#include <BVH_Traverse.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Shape.hxx>

#include "src/boxes.h"
#include "src/overlap.h"

namespace datum_occt {
namespace {

using Corners = std::array<gp_XYZ, 3>;

// How far (mm) two surfaces that touch may reach through one another: files round their corners, and
// a wall that stands askew is then in two places.
constexpr double TOUCH = 1e-4;

// How far (mm) beside a line where triangles meet the places are that are asked about: near enough that
// nothing else is there, or far enough where two planes are nearly one.
constexpr double NEAR = 50.0 * TOUCH, FAR = 1000.0 * TOUCH;

gp_XYZ normal_of(const Corners& t) { return (t[1] - t[0]).Crossed(t[2] - t[0]); }

// Whether every corner of a triangle that lies at `heights` above a plane is on one side of it, or on it.
bool on_one_side(const std::array<double, 3>& heights) {
  const auto [least, most] = std::minmax({heights[0], heights[1], heights[2]});
  return least >= -TOUCH || most <= TOUCH;
}

// How far the corners of `t` lie above the plane through `from` with this normal of length 1.
std::array<double, 3> above(const Corners& t, const gp_XYZ& from, const gp_XYZ& normal) {
  return {(t[0] - from).Dot(normal), (t[1] - from).Dot(normal), (t[2] - from).Dot(normal)};
}

// A piece of a straight line: its middle, and where it goes (of length 1).
struct Line {
  gp_XYZ middle, along;
};

// Where two triangles run through one another, by more than `TOUCH`.
std::optional<Line> crossing(const Corners& a, const Corners& b) {
  const gp_XYZ na = normal_of(a), nb = normal_of(b);
  const double la = na.Modulus(), lb = nb.Modulus();
  if (!(la > 0.0 && lb > 0.0)) {
    return std::nullopt;  // a line: those beside it tell
  }
  // The corners of each lie on both sides of the plane of the other.
  const std::array<double, 3> da = above(a, b[0], nb / lb), db = above(b, a[0], na / la);
  if (on_one_side(da) || on_one_side(db)) {
    return std::nullopt;
  }
  // Each covers a stretch of the line that the two planes meet in.
  gp_XYZ along = na.Crossed(nb);
  const double sine = along.Modulus() / (la * lb);
  if (!(sine > 0.0)) {
    return std::nullopt;
  }
  along /= along.Modulus();
  gp_XYZ on;  // a point of that line
  const auto stretch = [&](const Corners& t, const std::array<double, 3>& d) {
    std::pair<double, double> out(HUGE_VAL, -HUGE_VAL);
    for (int k = 0; k < 3; ++k) {
      const int l = (k + 1) % 3;
      if ((d[k] < 0.0) != (d[l] < 0.0)) {
        const gp_XYZ p = t[k] + (t[l] - t[k]) * (d[k] / (d[k] - d[l]));
        const double s = (p - a[0]).Dot(along);
        out = {std::min(out.first, s), std::max(out.second, s)};
        on = p - along * s;
      }
    }
    return out;
  };
  const auto [a0, a1] = stretch(a, da);
  const auto [b0, b1] = stretch(b, db);
  const double from = std::max(a0, b0), to = std::min(a1, b1);
  // (Two ridges that touch crosswise share a stretch too, as short as they are deep in one another.)
  if (!((to - from) * sine > TOUCH)) {
    return std::nullopt;
  }
  return Line{on + along * (0.5 * (from + to)), along};
}

// The piece of the edge from `p` to `q` that lies on `t`, where it is longer than `least`.
std::optional<Line> edge_on(const gp_XYZ& p, const gp_XYZ& q, const Corners& t, double least) {
  gp_XYZ normal = normal_of(t);
  const double length = (q - p).Modulus();
  if (!(normal.Modulus() > 0.0 && length > least)) {
    return std::nullopt;
  }
  normal /= normal.Modulus();
  double from = 0.0, to = 1.0;
  // Keeps the part where something that is `at_p` at the one end, and `at_q` at the other, is positive.
  const auto keep = [&](double at_p, double at_q) {
    if (at_p < 0.0 && at_q < 0.0) {
      to = -1.0;
    } else if (at_p < 0.0) {
      from = std::max(from, at_p / (at_p - at_q));
    } else if (at_q < 0.0) {
      to = std::min(to, at_p / (at_p - at_q));
    }
  };
  const double hp = (p - t[0]).Dot(normal), hq = (q - t[0]).Dot(normal);
  keep(TOUCH - hp, TOUCH - hq);
  keep(TOUCH + hp, TOUCH + hq);
  for (int k = 0; k < 3; ++k) {
    gp_XYZ in = normal.Crossed(t[(k + 1) % 3] - t[k]);
    in /= in.Modulus();
    keep((p - t[k]).Dot(in) + TOUCH, (q - t[k]).Dot(in) + TOUCH);
  }
  if (!((to - from) * length > least)) {
    return std::nullopt;
  }
  return Line{p + (q - p) * (0.5 * (from + to)), (q - p) / length};
}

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
      found = crossing(a_.at(a_.boxes_->Element(i)), b_.at(b_.boxes_->Element(j))).has_value();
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

// How often the surface goes round `p`, which lies on none of its triangles but `on`: so many more triangles
// above it face out than in. Nothing where the line up goes along a side of one.
std::optional<int> ClosedMesh::turns_above(const gp_XYZ& p, int on) const {
  int turns = 0;
  bool told = true;
  // The sides of a triangle as seen from `p`, turned by `UP`: all to one side where it is above or
  // below. (Two triangles see their common side as the same number, so no gap is between them.)
  const auto look = [&](int i) {
    const int triangle = boxes_->Element(i);
    if (triangle == on) {
      return;
    }
    Corners t = at(triangle);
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
  Visit visit([&](const BVH_Vec3d& low, const BVH_Vec3d& high) { return is_above(p, low, high, 0.0); },
              look);
  visit.Select(tree());
  return told ? std::optional<int>(turns) : std::nullopt;
}

// How often the surface goes round `p`, which does not lie on it.
int ClosedMesh::turns_round(const gp_XYZ& p) const {
  if (const std::optional<int> turns = turns_above(p, -1)) {
    return *turns;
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
  return static_cast<int>(std::lround(seen / (2.0 * M_PI)));
}

// Whether `p` shows that the surface runs through itself: it lies beside it, in it twice or in it the wrong
// way round.
bool ClosedMesh::is_double(const gp_XYZ& p) const {
  if (doubts_ && !doubts_->above(p, 0.0)) {
    return false;
  }
  ++asked_;
  const int turns = turns_round(p);
  return turns != 0 && turns != (volume_ < 0.0 ? -1 : 1) && close_to(p).empty();
}

// Whether a place around `line`, where triangles meet, shows that.
bool ClosedMesh::is_double_around(const gp_XYZ& middle, const gp_XYZ& along) const {
  if (doubts_ && !doubts_->above(middle, FAR)) {
    return false;
  }
  const gp_XYZ off = std::fabs(along.Z()) < 0.7 ? gp_XYZ(0.0, 0.0, 1.0) : gp_XYZ(1.0, 0.0, 0.0);
  const gp_XYZ x = along.Crossed(off) / along.Crossed(off).Modulus(), y = along.Crossed(x);
  // The planes of the triangles, by their angle round the line: between two of them it is one place.
  std::vector<double> planes;
  for (const int k : close_to(middle)) {
    const gp_XYZ in = normal_of(at(k)).Crossed(along);
    if (in.Modulus() > 0.0) {
      const double angle = std::atan2(in.Dot(y), in.Dot(x));
      planes.push_back(angle < 0.0 ? angle + M_PI : angle);
    }
  }
  std::sort(planes.begin(), planes.end());
  for (std::size_t k = 0; k < planes.size(); ++k) {
    const double next = k + 1 < planes.size() ? planes[k + 1] : planes[0] + M_PI;
    const double angle = 0.5 * (planes[k] + next), narrow = std::sin(0.5 * (next - planes[k]));
    const gp_XYZ to = x * std::cos(angle) + y * std::sin(angle);
    for (const double far : {NEAR, FAR}) {
      if (far * narrow > TOUCH &&
          (is_double(middle + to * far) || is_double(middle - to * far))) {
        return true;
      }
    }
  }
  return false;
}

// Whether a place beside two of its triangles that cross, or of which an edge of one lies on the other,
// shows that. `na`, `nb`: how they face, of length 1. `da`, `db`: how far the corners of each lie above
// the plane of the other.
bool ClosedMesh::is_double_at(const Corners& a, const Corners& b, const gp_XYZ& na, const gp_XYZ& nb,
                              const std::array<double, 3>& da, const std::array<double, 3>& db) const {
  int shared = 0;
  for (const gp_XYZ& p : a) {
    shared += std::any_of(b.begin(), b.end(), [&](const gp_XYZ& q) { return p.IsEqual(q, 0.0); });
  }
  if (shared > 1) {
    return false;  // neighbours
  }
  if (const std::optional<Line> line = crossing(a, b)) {
    if (is_double_around(line->middle, line->along)) {
      return true;
    }
    // (Of two that are nearly in one plane, between a corner of the one and the other.)
    for (int k = 0; k < 3; ++k) {
      if (is_double(a[k] - nb * (0.5 * da[k])) || is_double(b[k] - na * (0.5 * db[k]))) {
        return true;
      }
    }
    return false;
  }
  const auto on = [&](const Corners& one, const Corners& other) {
    for (int k = 0; k < 3; ++k) {
      const gp_XYZ &p = one[k], &q = one[(k + 1) % 3];
      // (Near a corner that they share they are close, whichever way they go from there.)
      double least = 10.0 * TOUCH;
      if (shared > 0) {
        const double size = std::sqrt(normal_of(other).Modulus());
        least = std::max(least, 0.1 * std::min((q - p).Modulus(), size));
      }
      const std::optional<Line> line = edge_on(p, q, other, least);
      if (line && is_double_around(line->middle, line->along)) {
        return true;
      }
    }
    return false;
  };
  return on(a, b) || on(b, a);
}

bool ClosedMesh::runs_through_itself() const {
  doubts_.reset();
  asked_ = 0;
  const Boxes& boxes = tree();
  std::vector<Flat> flats;
  for (int i = 0; i < boxes_->Size(); ++i) {
    flats.push_back({at(boxes_->Element(i)), gp_XYZ()});
    const gp_XYZ normal = normal_of(flats.back().at);
    if (normal.Modulus() > 0.0) {
      flats.back().normal = normal / normal.Modulus();
    }
  }
  const auto passes = [](const std::array<double, 3>& d) {
    const auto [least, most] = std::minmax({d[0], d[1], d[2]});
    return least <= TOUCH && most >= -TOUCH && (least < -TOUCH || most > TOUCH);
  };
  std::vector<char> quiet;  // no triangle in doubt is above places around this one
  const auto look_for_doubts = [&] {
    doubts_ = std::make_unique<Doubts>(
        flats, boxes, volume_ < 0.0 ? -1 : 0, [&](int k, const gp_XYZ& p) -> std::optional<int> {
          const std::optional<int> turns = turns_above(p, boxes_->Element(k));
          const double up = UP.Dot(flats[static_cast<std::size_t>(k)].normal);
          if (!turns || up == 0.0) {
            return std::nullopt;
          }
          return up > 0.0 ? *turns : *turns - 1;  // (`UP` goes off behind it: there it is once more.)
        });
    for (const Flat& t : flats) {
      const gp_XYZ middle = (t.at[0] + t.at[1] + t.at[2]) / 3.0;
      double reach = 0.0;
      for (const gp_XYZ& p : t.at) {
        reach = std::max(reach, (p - middle).Modulus());
      }
      quiet.push_back(doubts_->above(middle, reach + FAR) ? 0 : 1);
    }
  };
  return any_two(boxes, TOUCH, [&](int i, int j) {
    const auto k = static_cast<std::size_t>(i), l = static_cast<std::size_t>(j);
    // (Two that cross are both in doubt. Else the places are around an edge of one of them.)
    if (doubts_ && quiet[k] != 0 && quiet[l] != 0) {
      return false;
    }
    // Most lie beside one another, or in one plane: where that ends, one that leaves it meets the other.
    const Flat &a = flats[k], &b = flats[l];
    const std::array<double, 3> da = above(a.at, b.at[0], b.normal);
    if (!passes(da)) {
      return false;
    }
    const std::array<double, 3> db = above(b.at, a.at[0], a.normal);
    if (!passes(db)) {
      return false;
    }
    // (It takes as long as to ask about one or two places for each triangle.)
    if (!doubts_ && 4 * asked_ > flats.size()) {
      look_for_doubts();
    }
    return is_double_at(a.at, b.at, a.normal, b.normal, da, db);
  });
}

ClosedMesh::Places ClosedMesh::places_in(const ClosedMesh& other) const {
  Places places;
  std::vector<std::size_t> corners;
  const auto look = [&](const gp_XYZ& p) { (other.turns_round(p) != 0 ? places.in : places.out) = true; };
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

bool runs_through_itself(const TopoDS_Shape& closed) {
  // The last large surfaces that were asked about: each measurement of an STL closes its triangles anew.
  struct Asked {
    std::vector<gp_XYZ> corners;
    bool through;
  };
  static std::mutex lock;
  static std::deque<Asked> last;
  constexpr std::size_t LEAST = 3'000, MOST = 2'000'000;  // corners: of one, and of all (48 MB)

  const std::unique_ptr<ClosedFacets> facets = ClosedFacets::of(closed);
  if (!facets) {
    return false;
  }
  const std::vector<gp_XYZ>& corners = facets->corners();
  if (corners.size() < LEAST || corners.size() > MOST) {
    return facets->mesh().runs_through_itself();
  }
  {
    const std::lock_guard<std::mutex> hold(lock);
    for (const Asked& asked : last) {
      if (asked.corners.size() == corners.size() &&
          std::equal(corners.begin(), corners.end(), asked.corners.begin(),
                     [](const gp_XYZ& p, const gp_XYZ& q) { return p.IsEqual(q, 0.0); })) {
        return asked.through;
      }
    }
  }
  const bool through = facets->mesh().runs_through_itself();
  const std::lock_guard<std::mutex> hold(lock);
  last.push_front({corners, through});
  std::size_t all = 0;
  const auto over = std::find_if(last.begin(), last.end(), [&](const Asked& asked) {
    all += asked.corners.size();
    return all > MOST;
  });
  last.erase(over, last.end());
  return through;
}

}  // namespace datum_occt
