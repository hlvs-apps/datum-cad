// Which triangles of a closed surface may have something else at them than the body on the one side and
// nothing on the other.
//
// How often a surface goes round a place changes only on the way through the surface. So it is the same
// all along the front of a triangle that no other one touches, and beyond its edges along the next one.
// For a whole patch of such triangles one place tells.
//
// The places that a surface goes round twice, or the wrong way, make up spaces that end at triangles. None
// of those is in a patch that was found right: they are all in doubt. And whichever way is up, one of
// them is above each such place.

#include "src/doubts.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>

namespace datum_occt {
namespace {

using Corners = std::array<gp_XYZ, 3>;

// Whether all of `t` lies on one side of the plane of `other`, more than `room` away from it.
bool is_beside(const Flat& t, const Flat& other, double room) {
  const auto above = [&](int k) { return (t.at[k] - other.at[0]).Dot(other.normal); };
  const double a = above(0), b = above(1), c = above(2);
  return (a > room && b > room && c > room) || (a < -room && b < -room && c < -room);
}

// Which corner of `b` each one of `a` is, or -1.
std::array<int, 3> same_corners(const Corners& a, const Corners& b) {
  std::array<int, 3> out{-1, -1, -1};
  for (int k = 0; k < 3; ++k) {
    for (int l = 0; l < 3 && out[k] < 0; ++l) {
      out[k] = a[k].X() == b[l].X() && a[k].Y() == b[l].Y() && a[k].Z() == b[l].Z() ? l : -1;
    }
  }
  return out;
}

// Whether it is certain that two triangles have nothing in common but the corners that are `same`, and
// the edge between two of them. Then a plane goes through those and between the others, which lie more
// than `room` away from it.
bool are_apart(const Flat& a, const Flat& b, const std::array<int, 3>& same, double room) {
  // The corners that they do not share, from one that they do.
  struct Rest {
    Corners at;
    int n = 0;
  };
  Rest of_a, of_b;
  gp_XYZ from = a.at[0], along;
  std::array<bool, 3> shared{false, false, false};  // of b
  for (int k = 0; k < 3; ++k) {
    if (same[k] >= 0) {
      along = a.at[k] - from;
      from = a.at[k];
      shared[same[k]] = true;
    }
  }
  for (int k = 0; k < 3; ++k) {
    if (same[k] < 0) {
      of_a.at[of_a.n++] = a.at[k] - from;
    }
    if (!shared[k]) {
      of_b.at[of_b.n++] = b.at[k] - from;
    }
  }
  const auto stretch = [](const Rest& of, const gp_XYZ& normal) {
    std::pair<double, double> out(HUGE_VAL, -HUGE_VAL);
    for (int k = 0; k < of.n; ++k) {
      const double at = of.at[k].Dot(normal);
      out = {std::min(out.first, at), std::max(out.second, at)};
    }
    return out;
  };
  const auto between = [&](const gp_XYZ& normal) {
    const double least = room * normal.Modulus();
    const auto [low_a, high_a] = stretch(of_a, normal);
    const auto [low_b, high_b] = stretch(of_b, normal);
    if (of_a.n == 3) {
      return low_a > high_b + least || low_b > high_a + least;
    }
    return (low_a > least && high_b < -least) || (low_b > least && high_a < -least);
  };
  const auto unit = [](const gp_XYZ& p) { return p / p.Modulus(); };
  if (of_a.n == 1 && of_b.n == 1) {
    // Half way between the two, as they go off from the edge.
    along = unit(along);
    const auto off = [&](const gp_XYZ& p) { return unit(p - along * p.Dot(along)); };
    return between(off(of_a.at[0]) - off(of_b.at[0]));
  }
  if (of_a.n == 2 && of_b.n == 2) {
    const Corners x{unit(of_a.at[0]), unit(of_a.at[1])}, y{unit(of_b.at[0]), unit(of_b.at[1])};
    if (between(x[0] + x[1] - y[0] - y[1])) {
      return true;
    }
    // Half way between the planes that touch both.
    gp_XYZ sum;
    const auto touch = [&](const gp_XYZ& normal) {
      const double size = normal.Modulus(), least = 1e-9 * size;
      const auto [low_a, high_a] = std::minmax({x[0].Dot(normal), x[1].Dot(normal)});
      const auto [low_b, high_b] = std::minmax({y[0].Dot(normal), y[1].Dot(normal)});
      if (size > 0.0 && low_a >= -least && high_b <= least) {
        sum += normal / size;
      }
      if (size > 0.0 && low_b >= -least && high_a <= least) {
        sum -= normal / size;
      }
    };
    for (int k = 0; k < 4; ++k) {
      touch(x[k / 2].Crossed(y[k % 2]));
    }
    touch(a.normal);
    touch(b.normal);
    for (int k = 0; k < 2; ++k) {
      touch(a.normal.Crossed(x[k]));
      touch(b.normal.Crossed(y[k]));
    }
    return between(sum);
  }
  if (of_a.n != 3 || of_b.n != 3) {
    return false;
  }
  const auto side = [](const Flat& t, int k) { return t.at[(k + 1) % 3] - t.at[k]; };
  for (int k = 0; k < 9; ++k) {
    if (between(side(a, k / 3).Crossed(side(b, k % 3)))) {
      return true;
    }
  }
  for (int k = 0; k < 3; ++k) {
    if (between(a.normal.Crossed(side(a, k))) || between(b.normal.Crossed(side(b, k)))) {
      return true;
    }
  }
  return false;
}

// One side of a triangle: how many others have it too, the same way or the other way, and one of those.
struct Side {
  int along = 0, against = 0, next = -1;
};
using Sides = std::vector<std::array<Side, 3>>;

// The triangles that may have something in common with another one but a corner or a side; and who has
// the sides of each.
std::vector<char> touched(const std::vector<Flat>& flats, const Boxes& boxes, Sides& sides) {
  double size = 0.0;
  for (const Flat& t : flats) {
    for (const gp_XYZ& p : t.at) {
      size = std::max(size, p.Modulus());
    }
  }
  const double room = 1e-9 + 1e-13 * size;
  std::vector<char> out(flats.size(), 0);
  sides.assign(flats.size(), {});
  any_two(boxes, room, [&](int i, int j) {
    const auto first = static_cast<std::size_t>(i), second = static_cast<std::size_t>(j);
    const Flat &a = flats[first], &b = flats[second];
    if (is_beside(a, b, room) || is_beside(b, a, room)) {
      return false;
    }
    const std::array<int, 3> same = same_corners(a.at, b.at);
    for (int k = 0; k < 3; ++k) {
      const int from = same[k], to = same[(k + 1) % 3];
      if (from < 0 || to < 0 || from == to) {
        continue;
      }
      const bool along = to == (from + 1) % 3;
      Side &of_a = sides[first][k], &of_b = sides[second][along ? from : to];
      ++(along ? of_a.along : of_a.against);
      ++(along ? of_b.along : of_b.against);
      of_a.next = j;
      of_b.next = i;
    }
    if (!are_apart(a, b, same, room)) {
      out[first] = out[second] = 1;
    }
    return false;
  });
  return out;
}

double area_of(const Flat& t) { return (t.at[1] - t.at[0]).Crossed(t.at[2] - t.at[0]).Modulus(); }

}  // namespace

Doubts::Doubts(const std::vector<Flat>& flats, const Boxes& boxes, int right, const Before& before) {
  Sides sides;
  std::vector<char> doubted = touched(flats, boxes, sides);
  // (Only what closes goes round a place a whole number of times.)
  for (const std::array<Side, 3>& of : sides) {
    for (const Side& side : of) {
      everywhere_ = everywhere_ || side.against != side.along + 1;
    }
  }
  if (everywhere_) {
    return;
  }
  // Patch by patch, each by the largest of its triangles.
  std::vector<char> seen = doubted;
  std::vector<std::size_t> patch;
  for (std::size_t first = 0; first < flats.size(); ++first) {
    if (seen[first] != 0) {
      continue;
    }
    seen[first] = 1;
    patch.assign(1, first);
    for (std::size_t k = 0; k < patch.size(); ++k) {
      for (const Side& side : sides[patch[k]]) {
        const auto next = static_cast<std::size_t>(side.next);
        if (side.along == 0 && seen[next] == 0) {
          seen[next] = 1;
          patch.push_back(next);
        }
      }
    }
    const std::size_t largest = *std::max_element(
        patch.begin(), patch.end(),
        [&](std::size_t k, std::size_t l) { return area_of(flats[k]) < area_of(flats[l]); });
    std::optional<int> turns;
    for (int k = 0; k < 3 && !turns; ++k) {
      const Corners& t = flats[largest].at;
      const gp_XYZ in = t[k] * 0.5 + t[(k + 1) % 3] * 0.3 + t[(k + 2) % 3] * 0.2;
      turns = before(static_cast<int>(largest), in);
    }
    if (turns != right) {
      for (const std::size_t k : patch) {
        doubted[k] = 1;
      }
    }
  }
  // (To look for one of many takes as long as to ask how often the surface goes round the place.)
  const auto many = static_cast<std::ptrdiff_t>(flats.size() / 8);
  everywhere_ = std::count(doubted.begin(), doubted.end(), 1) > many;
  if (everywhere_) {
    return;
  }
  boxes_ = new BVH_BoxSet<double, 3>();
  for (std::size_t k = 0; k < flats.size(); ++k) {
    if (doubted[k] != 0) {
      BVH_Box<double, 3> box;
      for (const gp_XYZ& p : flats[k].at) {
        box.Add(vec(p));
      }
      boxes_->Add(static_cast<int>(covers_.size()), box);
      covers_.emplace_back(flats[k].at);
    }
  }
}

Doubts::Cover::Cover(const Corners& t) {
  const gp_XYZ up = UP / UP.Modulus();
  // Along its longest side: a narrow one has a narrow rectangle.
  for (int k = 0; k < 3; ++k) {
    const gp_XYZ side = t[(k + 1) % 3] - t[k], seen = side - up * side.Dot(up);
    if (k == 0 || seen.SquareModulus() > x.SquareModulus()) {
      x = seen;
    }
  }
  if (!(x.Modulus() > 0.0)) {
    x = up.Crossed(gp_XYZ(1.0, 0.0, 0.0));
  }
  x /= x.Modulus();
  y = up.Crossed(x);
  const auto half = [&](const gp_XYZ& way) {
    const auto [low, high] = std::minmax({t[0].Dot(way), t[1].Dot(way), t[2].Dot(way)});
    middle += way * (0.5 * (low + high));
    return 0.5 * (high - low);
  };
  half_x = half(x);
  half_y = half(y);
}

bool Doubts::above(const gp_XYZ& p, double room) const {
  if (everywhere_) {
    return true;
  }
  bool found = false;
  const double all = room + 1e-9 * (1.0 + p.Modulus());
  Visit visit(
      [&](const BVH_Vec3d& low, const BVH_Vec3d& high) {
        return !found && is_above(p, low, high, room);
      },
      [&](int i) {
        const Cover& cover = covers_[static_cast<std::size_t>(boxes_->Element(i))];
        const gp_XYZ off = p - cover.middle;
        found = found || (std::fabs(off.Dot(cover.x)) <= cover.half_x + all &&
                          std::fabs(off.Dot(cover.y)) <= cover.half_y + all);
      });
  visit.Select(boxes_->BVH());
  return found;
}

}  // namespace datum_occt
