// How far the hulls of two sets of points are apart, by the way of Gilbert, Johnson and Keerthi.
//
// The differences of a point of one hull and one of the other are a convex body too, and the distance is
// that of this body from the origin. A few corners of it, whose own hull comes near the origin, are improved
// one at a time: the next is the furthest one in the direction of the origin. Every such direction is an
// axis, and how far the two are apart along it is a proof, however the corners were found.

#include "src/hulls.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace datum_occt {
namespace {

// Up to four corners, and the point of their hull nearest to the origin once `reduce` was asked, which
// keeps only those corners that this point lies between.
struct Corners {
  std::array<gp_XYZ, 4> at;
  int n = 0;

  gp_XYZ reduce() {
    switch (n) {
      case 1: return at[0];
      case 2: return keep_line(0, 1);
      case 3: return keep_triangle(0, 1, 2);
      default: return keep_solid();
    }
  }

 private:
  // The place nearest to the origin, and the corners it lies between.
  struct Near {
    gp_XYZ at;
    std::array<int, 3> of{};
    int n = 0;
    double far() const { return at.SquareModulus(); }
  };

  Near line(int i, int j) const {
    const gp_XYZ d = at[j] - at[i];
    const double length = d.SquareModulus(), t = length > 0.0 ? -at[i].Dot(d) / length : 0.0;
    if (t <= 0.0) {
      return {at[i], {i}, 1};
    }
    if (t >= 1.0) {
      return {at[j], {j}, 1};
    }
    return {at[i] + d * t, {i, j}, 2};
  }

  Near triangle(int i, int j, int k) const {
    const gp_XYZ normal = (at[j] - at[i]).Crossed(at[k] - at[i]);
    const double size = normal.SquareModulus();
    if (size > 0.0) {
      // (How much each corner counts there, by the triangle opposite to it.)
      const double a = at[j].Crossed(at[k]).Dot(normal), b = at[k].Crossed(at[i]).Dot(normal),
                   c = at[i].Crossed(at[j]).Dot(normal);
      if (a > 0.0 && b > 0.0 && c > 0.0) {
        return {normal * (at[i].Dot(normal) / size), {i, j, k}, 3};
      }
    }
    Near best = line(i, j);
    for (const Near& other : {line(j, k), line(k, i)}) {
      best = other.far() < best.far() ? other : best;
    }
    return best;
  }

  gp_XYZ keep(const Near& near) {
    const std::array<gp_XYZ, 4> all = at;
    for (int k = 0; k < near.n; ++k) {
      at[k] = all[near.of[k]];
    }
    n = near.n;
    return near.at;
  }
  gp_XYZ keep_line(int i, int j) { return keep(line(i, j)); }
  gp_XYZ keep_triangle(int i, int j, int k) { return keep(triangle(i, j, k)); }

  gp_XYZ keep_solid() {
    // On whichever side of the four the origin lies. On none: within.
    Near best;
    double least = std::numeric_limits<double>::infinity();
    for (int k = 0; k < 4; ++k) {
      const int i = (k + 1) % 4, j = (k + 2) % 4, l = (k + 3) % 4;
      const gp_XYZ normal = (at[j] - at[i]).Crossed(at[l] - at[i]);
      const double inner = normal.Dot(at[k] - at[i]), origin = -normal.Dot(at[i]);
      if (inner == 0.0 || (inner > 0.0) != (origin > 0.0)) {
        const Near near = triangle(i, j, l);
        if (near.far() < least) {
          least = near.far();
          best = near;
        }
      }
    }
    return std::isfinite(least) ? keep(best) : gp_XYZ(0.0, 0.0, 0.0);
  }
};

int furthest(const gp_XYZ* points, int n, const gp_XYZ& d) {
  int best = 0;
  double most = -std::numeric_limits<double>::infinity();
  for (int k = 0; k < n; ++k) {
    const double here = points[k].Dot(d);
    if (here > most) {
      most = here;
      best = k;
    }
  }
  return best;
}

}  // namespace

double hulls_apart(const gp_XYZ* a, int n, const gp_XYZ* b, int m, double wanted, gp_XYZ& axis,
                   double* met) {
  constexpr int MOST = 24;
  Corners corners;
  double proven = -std::numeric_limits<double>::infinity();
  gp_XYZ way = axis;
  for (int step = 0; step < MOST; ++step) {
    const double length = way.Modulus();
    if (met != nullptr && corners.n > 0) {
      *met = length;
    }
    if (!(length > 0.0)) {
      break;  // they meet
    }
    way /= length;
    const gp_XYZ corner = b[furthest(b, m, way * -1.0)] - a[furthest(a, n, way)];
    const double gap = corner.Dot(way);
    if (gap > proven) {
      proven = gap;
      axis = way;
    }
    // (`length` is how near two points of them come, once there is a corner.)
    if (proven >= wanted || (corners.n > 0 && (length < wanted || length - gap <= 1e-6 * length))) {
      break;
    }
    if (std::any_of(corners.at.begin(), corners.at.begin() + corners.n,
                    [&](const gp_XYZ& x) { return x.IsEqual(corner, 0.0); })) {
      break;
    }
    corners.at[corners.n++] = corner;
    way = corners.reduce();
  }
  return proven;
}

}  // namespace datum_occt
