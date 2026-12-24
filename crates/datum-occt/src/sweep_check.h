// Whether a swept volume is the one of its part: held against the part itself, all over both.
//
// The kernel calls a solid valid if its faces, edges and corners fit together. That does not say it
// is the right solid. Over a place in the plane the right one begins where the part begins, ends
// where the part ends plus the travel, and has nothing in between: no hollow, no undercut.
#pragma once

#include <cstdio>

#include "src/sweep_solid.h"

namespace datum_occt::sweep {

// Where they differ, in words; nothing if they agree. `part` is the sweeper that made `result`.
inline std::string difference(const Sweeper& part, const TopoDS_Shape& result, double travel) {
  Arrangement is;
  is.options_ = part.options_;
  is.options_.sketch = true;
  is.load(result);
  is.makeLocator();
  struct Place {
    double x, y;
  };
  std::vector<Place> places;
  auto spread =
      [&](const Arrangement& a) {  // the middles of the triangles of its mesh, of every face some
        size_t count = 0;
        for (auto& f : a.faces_) count += f.side ? 0 : f.t0.size();
        const size_t every = count / 20000 + 1;
        for (auto& f : a.faces_) {
          if (f.side) continue;
          for (size_t i = 0; i < f.t0.size(); i += every) {
            const gp_Pnt &p = f.p[f.t0[i][0]], &q = f.p[f.t0[i][1]], &r = f.p[f.t0[i][2]];
            const double area = std::abs((q.X() - p.X()) * (r.Y() - p.Y()) -
                                         (q.Y() - p.Y()) * (r.X() - p.X())),
                         round = std::hypot(q.X() - p.X(), q.Y() - p.Y()) +
                                 std::hypot(r.X() - q.X(), r.Y() - q.Y()) +
                                 std::hypot(p.X() - r.X(), p.Y() - r.Y());
            if (area < 1e-3 * round) continue;  // seen edge on, or too near the outline to tell
            places.push_back({(p.X() + q.X() + r.X()) / 3, (p.Y() + q.Y() + r.Y()) / 3});
          }
        }
      };
  spread(part);
  spread(is);
  std::vector<char> off(places.size(), 0);
  const int threads = part.options_.threads;
  std::vector<Arrangement::Ctx> a(std::max(1, threads)), b(std::max(1, threads));
  for (auto& c : a) c.cl.resize(part.faces_.size());
  for (auto& c : b) c.cl.resize(is.faces_.size());
  // A step aside of 2e-5 mm, as far as a fitted border may be off, is this much in height. The rest
  // is what an edge between two faces that do not quite meet may be loose.
  auto far = [&](const Hit& h, double z) {
    const double slope = std::abs(part.faces_[h.face].normalZ(h.u, h.v));
    return std::abs(z - h.z) > 3e-3 + 2e-5 / std::max(slope, 1e-6);
  };
  auto differs = [&](double x, double y, int t) {
    std::vector<Hit> was, now;
    part.layers(x, y, was, a[t]);
    is.layers(x, y, now, b[t]);
    const Hit *low = part.visibleHit(was, 0), *high = part.visibleHit(was, 1);
    if (now.size() != (low && high ? 2u : 0u)) return true;
    return !now.empty() && (far(*low, now[0].z) || far(*high, now[1].z - travel));
  };
  parallel(places.size(), threads, [&](size_t i, int t) {
    // Right on an edge two faces answer, and an outline can be as loose as an edge. What is wrong
    // is wrong all round.
    const Place& p = places[i];
    off[i] = differs(p.x, p.y, t);
    for (double e : {1e-4, 3e-3})
      off[i] = off[i] && differs(p.x + e, p.y + .3 * e, t) &&
               differs(p.x - .7 * e, p.y + .8 * e, t) && differs(p.x - .2 * e, p.y - e, t);
  });
  const size_t wrong = std::count(off.begin(), off.end(), 1);
  if (!wrong) return {};
  char text[160];
  std::snprintf(text, sizeof text, "the result differs from the part at %zu of %zu places", wrong,
                places.size());
  return text;
}

}  // namespace datum_occt::sweep
