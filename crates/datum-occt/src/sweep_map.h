// The candidate curves seen along z, cut into a map of the plane, and what lies over each region.
// (Second step of sweep_volume.cpp, which describes the whole.)
#pragma once

#include "src/sweep_source.h"

namespace datum_occt::sweep {

// The candidate curves cut at their crossings, seen from above. Points closer than the snapping
// distance are one point. Half edges: 2i runs along segment i, 2i + 1 against it.
struct PlanarMap {
  std::vector<Vec2> points;
  std::vector<Segment> segments;      // a < b
  std::vector<int> next, region;      // per half edge: the next one round its region (on its left)
  std::vector<std::vector<int>> out;  // per point: half edges leaving it, counterclockwise
  std::vector<std::vector<int>>
      loops;                      // per region: one half edge of each loop; region 0 is outside
  std::vector<Vec2> inside;       // per region: a point well inside it
  std::vector<double> clearance;  // and how far that is from its border
  int head(int h) const { return h & 1 ? segments[h / 2].a : segments[h / 2].b; }
  int tail(int h) const { return h & 1 ? segments[h / 2].b : segments[h / 2].a; }
};
struct Snapper {
  double eps;
  std::unordered_map<unsigned long long, std::vector<int>> g;
  std::vector<Vec2>& P;
  Snapper(double e, std::vector<Vec2>& p) : eps(e), P(p) {}
  static unsigned long long key(long long a, long long b) {
    unsigned long long x = (unsigned long long)a * 0x9E3779B97F4A7C15ULL;
    x ^= x >> 29;
    return x * 0xBF58476D1CE4E5B9ULL + (unsigned long long)b * 0x94D049BB133111EBULL;
  }
  int add(double x, double y) {
    long long a = (long long)std::floor(x / eps), b = (long long)std::floor(y / eps);
    int best = -1;
    double bd = eps * eps;
    for (int i = -1; i <= 1; i++)
      for (int j = -1; j <= 1; j++) {
        auto it = g.find(key(a + i, b + j));
        if (it == g.end()) continue;
        for (int v : it->second) {
          double d = (P[v][0] - x) * (P[v][0] - x) + (P[v][1] - y) * (P[v][1] - y);
          if (d < bd) {
            bd = d;
            best = v;
          }
        }
      }
    if (best >= 0) return best;
    P.push_back({x, y});
    g[key(a, b)].push_back((int)P.size() - 1);
    return (int)P.size() - 1;
  }
};

struct Arrangement : Source {
  PlanarMap map_;
  Grid triangleGrid_;
  std::vector<std::pair<int, int>> tr;  // makeLocator
  double tm;                            // makeLocator margin
  std::vector<int> v0, v1;              // arrangement points of each curve's ends
  std::vector<std::vector<Hit>> layersIn_;
  std::vector<Hit> visible_[2];
  std::vector<char> covered_;
  struct Ctx {
    std::vector<std::unique_ptr<BRepTopAdaptor_FClass2d>> cl;
  };
  std::vector<Ctx> contexts_;

  void sample(const Curve& k, std::vector<double>& ts, std::vector<Vec2>& xy) const {
    auto at = [&](double t) {
      gp_Pnt p = curvePoint(k, t);
      return Vec2{p.X(), p.Y()};
    };
    std::function<void(double, Vec2, double, Vec2, int)> rec = [&](double a, Vec2 pa, double b,
                                                                   Vec2 pb, int d) {
      double m = halfway(k, a, b);
      Vec2 pm = at(m);
      double dx = pb[0] - pa[0], dy = pb[1] - pa[1], l = std::hypot(dx, dy);
      double dev = l > 1e-12 ? std::abs((pm[0] - pa[0]) * dy - (pm[1] - pa[1]) * dx) / l : 0;
      double al = l > 1e-12 ? ((pm[0] - pa[0]) * dx + (pm[1] - pa[1]) * dy) / l : 0;
      double ov = std::max({0., -al, al - l});
      if (l <= 1e-12) ov = std::hypot(pm[0] - pa[0], pm[1] - pa[1]);
      if (d < 16 && (dev > options_.chord || ov > options_.chord || l > maxlen)) {
        rec(a, pa, m, pm, d + 1);
        rec(m, pm, b, pb, d + 1);
      } else {
        ts.push_back(b);
        xy.push_back(pb);
      }
    };
    ts = {k.ta};
    xy = {at(k.ta)};
    for (size_t i = 0; i + 1 < k.base.size(); i++) {
      Vec2 p = xy.back(), q = at(k.base[i + 1]);
      rec(k.base[i], p, k.base[i + 1], q, 0);
    }
  }
  // The round edges of one upright cylinder all lie on one circle in the map. Cut at the same
  // angles they share their chords and need not be told apart, which would take 100,000 places a
  // circle.
  std::vector<int> ring_;                // curve -> its circle, or -1
  static constexpr size_t SCAN = 20000;  // more curves than any part that was designed
  static double turned(double a) {       // into one turn
    const double turn = 2 * M_PI;
    return a - turn * std::floor(a / turn);
  }
  double angleOn(const Curve& k, double t) const {
    const gp_Pnt p = curvePoint(k, t);
    return std::atan2(p.Y() - k.middle[1], p.X() - k.middle[0]);
  }
  // Between two of its places: half way round for an edge on a circle, whatever its parameter does.
  double halfway(const Curve& k, double a, double b) const {
    if (!k.held) return (a + b) / 2;
    const double from = angleOn(k, a), way = std::remainder(angleOn(k, b) - from, 2 * M_PI);
    return placeAt(k, a, b, from, way, way / 2);
  }
  // Where the edge has gone round by `by` of the `way` it goes from a to b.
  double placeAt(const Curve& k, double a, double b, double from, double way, double by) const {
    double lo = a, hi = b;
    for (int i = 0; i < 60; i++) {
      const double c = (lo + hi) / 2;
      if (c == lo || c == hi) break;
      const double g = std::remainder(angleOn(k, c) - from, 2 * M_PI);
      ((way > 0 ? g < by : g > by) ? lo : hi) = c;
    }
    return (lo + hi) / 2;
  }
  void cutRingsAlike() {
    ring_.assign(curves_.size(), -1);
    std::map<std::array<long long, 3>, std::vector<int>> rings;
    for (size_t i = 0; i < curves_.size(); i++) {
      Curve& k = curves_[i];
      if (k.type != 0) continue;
      if (auto c = Handle(Geom_Circle)::DownCast(k.c);
          !c.IsNull() && std::abs(c->Axis().Direction().Z()) >= 1 - 1e-15) {
        k.held = false;
        k.middle = {c->Location().X(), c->Location().Y()};
        k.radius = c->Radius();
      } else if (k.held) {
        // It must go round one way only, in steps that are clear.
        double way = 0;
        for (size_t j = 0; j + 1 < k.base.size() && k.held; j++) {
          const double d =
              std::remainder(angleOn(k, k.base[j + 1]) - angleOn(k, k.base[j]), 2 * M_PI);
          k.held = std::abs(d) < 2 && std::abs(d) > 1e-9 && d * way >= 0;
          way = d;
        }
        if (!k.held) continue;
      } else {
        continue;
      }
      rings[{std::llround(k.middle[0] * 1e7), std::llround(k.middle[1] * 1e7),
             std::llround(k.radius * 1e7)}]
          .push_back((int)i);
    }
    int number = 0;
    for (auto& r : rings) {
      if (r.second.size() < 2) continue;
      std::vector<double> at;
      for (int j = 0; j < 16; j++) at.push_back(2 * M_PI * j / 16);
      for (int i : r.second)
        for (double t : {curves_[i].ta, curves_[i].tb})
          at.push_back(turned(angleOn(curves_[i], t)));
      std::sort(at.begin(), at.end());
      at.erase(std::unique(at.begin(), at.end(), [](double a, double b) { return b - a < 1e-10; }),
               at.end());
      for (int i : r.second) {
        Curve& k = curves_[i];
        std::vector<double> base{k.ta};
        if (k.held) {
          for (size_t j = 0; j + 1 < k.base.size(); j++) {
            const double a = k.base[j], b = k.base[j + 1], from = angleOn(k, a),
                         way = std::remainder(angleOn(k, b) - from, 2 * M_PI);
            for (double x : at) {
              const double by = way > 0 ? turned(x - from) : -turned(from - x);
              if (std::abs(by) > 1e-9 && std::abs(by) <= std::abs(way) + 1e-10)
                base.push_back(placeAt(k, a, b, from, way, by));
            }
          }
        } else {
          const gp_Circ c = Handle(Geom_Circle)::DownCast(k.c)->Circ();
          const double zero = std::atan2(c.XAxis().Direction().Y(), c.XAxis().Direction().X()),
                       way = c.Axis().Direction().Z() > 0 ? 1 : -1;
          for (double x : at) {
            const double t = turned(way * (x - zero) - k.ta);
            if (t < k.tb - k.ta) base.push_back(k.ta + t);
          }
        }
        std::sort(base.begin(), base.end());
        const double least = 1e-9 * (k.held ? k.tb - k.ta : 1);
        k.base = {k.ta};
        for (double t : base)
          if (t > k.base.back() + least && t < k.tb - least) k.base.push_back(t);
        k.base.push_back(k.tb);
        ring_[i] = number;
      }
      number++;
    }
    if (curves_.size() <= SCAN) cutCopiesAlike(number);  // a scan has none
  }
  // The same for any edge that stands above another one, such as the two rims of a wall.
  void cutCopiesAlike(int number) {
    auto place = [&](const Curve& k, double w) {
      const gp_Pnt p = curvePoint(k, k.ta + (k.tb - k.ta) * w);
      return Vec2{p.X(), p.Y()};
    };
    std::map<std::array<long long, 4>, std::vector<int>> pairs;  // by both ends
    for (size_t i = 0; i < curves_.size(); i++) {
      const Curve& k = curves_[i];
      if (k.type != 0 || ring_[i] >= 0 || k.c->IsKind(STANDARD_TYPE(Geom_Line))) continue;
      std::array<long long, 2> e[2];
      for (int z = 0; z < 2; z++) {
        const Vec2 p = place(k, z);
        e[z] = {std::llround(p[0] * 1e6), std::llround(p[1] * 1e6)};
      }
      if (e[1] < e[0]) std::swap(e[0], e[1]);
      pairs[{e[0][0], e[0][1], e[1][0], e[1][1]}].push_back((int)i);
    }
    for (auto& q : pairs) {
      std::vector<int> left = q.second;
      while (left.size() > 1) {
        const Curve& first = curves_[left[0]];
        std::vector<std::pair<int, bool>> same{{left[0], true}};  // and whether it runs alike
        std::vector<int> rest;
        for (size_t j = 1; j < left.size(); j++) {
          bool fits[2] = {true, true};
          for (int i = 0; i <= 32; i++) {
            const Vec2 p = place(first, i / 32.);
            for (int z = 0; z < 2; z++) {
              const Vec2 x = place(curves_[left[j]], z ? 1 - i / 32. : i / 32.);
              fits[z] = fits[z] && std::hypot(x[0] - p[0], x[1] - p[1]) < options_.snap / 4;
            }
          }
          if (fits[0] || fits[1])
            same.push_back({left[j], fits[0]});
          else
            rest.push_back(left[j]);
        }
        if (same.size() > 1) {
          std::vector<double> at;
          for (auto& c : same) {
            const Curve& k = curves_[c.first];
            for (double t : k.base) {
              const double w = (t - k.ta) / (k.tb - k.ta);
              at.push_back(c.second ? w : 1 - w);
            }
          }
          std::sort(at.begin(), at.end());
          at.erase(
              std::unique(at.begin(), at.end(), [](double a, double b) { return b - a < 1e-9; }),
              at.end());
          for (auto& c : same) {
            Curve& k = curves_[c.first];
            k.base = {k.ta};
            for (size_t i = 0; i < at.size(); i++) {
              const double w = c.second ? at[i] : 1 - at[at.size() - 1 - i];
              if (w > 1e-9 && w < 1 - 1e-9) k.base.push_back(k.ta + (k.tb - k.ta) * w);
            }
            k.base.push_back(k.tb);
            ring_[c.first] = number;
          }
          number++;
        }
        left.swap(rest);
      }
    }
  }
  // A chord of one of the curves: its places i and i + 1.
  struct Chord {
    double ta, tb;
    Vec2 a, b;
    double stray;  // from its curve
  };
  // Whether two chords that run side by side lie to each other as their curves do. If not, `cuts`
  // gets where to cut which of the two (0 or 1).
  //
  // Chords stray from their curves by far more than two such curves are apart. But cut at matching
  // places, right beside each other, both stray alike, and what is left is how the curves differ.
  // That takes a few places where telling the curves apart by the chords alone takes 100,000.
  bool sideBySide(const Curve& k, const Chord& p, const Curve& l, const Chord& q,
                  std::vector<std::pair<int, double>>& cuts) const {
    const double same = options_.snap * .2;
    const double lp = std::hypot(p.b[0] - p.a[0], p.b[1] - p.a[1]),
                 lq = std::hypot(q.b[0] - q.a[0], q.b[1] - q.a[1]);
    const Vec2 v{(p.b[0] - p.a[0]) / lp, (p.b[1] - p.a[1]) / lp};
    const bool with = (q.b[0] - q.a[0]) * v[0] + (q.b[1] - q.a[1]) * v[1] > 0;
    const Vec2 &c = with ? q.a : q.b, &d = with ? q.b : q.a;
    // One direction for both, half way between theirs: what lies beside a place of the one is then
    // the same seen from the other.
    Vec2 u{v[0] + (d[0] - c[0]) / lq, v[1] + (d[1] - c[1]) / lq};
    const double lu = std::hypot(u[0], u[1]);
    u = {u[0] / lu, u[1] / lu};
    auto along = [&](const Vec2& x) { return (x[0] - p.a[0]) * u[0] + (x[1] - p.a[1]) * u[1]; };
    auto beside = [&](const Vec2& x) { return (x[1] - p.a[1]) * u[0] - (x[0] - p.a[0]) * u[1]; };
    const double b0 = along(p.b), c0 = along(c), d0 = along(d);
    if (std::min(d0, b0) - std::max(c0, 0.) <= 2 * options_.snap) return true;  // end to end
    // Places match if what one lies further on changes less than how far the curves are apart.
    const double g0 = beside(c), g1 = beside(d) - beside(p.b),
                 apart = std::max(same, std::min(std::abs(g0), std::abs(g1))),
                 least = std::min(lp, lq),
                 turn = std::abs(v[0] * (d[1] - c[1]) - v[1] * (d[0] - c[0])) / lq,
                 near =
                     std::max({2 * options_.snap, 2 * turn * std::max(std::abs(g0), std::abs(g1)),
                               std::min(.05 * least,
                                        .1 * apart * least / (8 * std::max(p.stray, q.stray)))});
    // The place of a curve that lies `at` along: false position, which on a short piece of a curve
    // is there in a few steps.
    auto foot = [&](const Curve& x, const Chord& on, double at) {
      auto off = [&](double t) {
        const gp_Pnt y = curvePoint(x, t);
        return along({y.X(), y.Y()}) - at;
      };
      double a = on.ta, b = on.tb, fa = off(a), fb = off(b);
      if (fa * fb >= 0) return std::abs(fa) < std::abs(fb) ? a : b;
      int kept = 0;
      // An outline is not known more exactly than some 1e-11 mm itself.
      const double enough = std::max(1e-12, .01 * near);
      for (int i = 0; i < 30; i++) {
        const double t = a - fa * (b - a) / (fb - fa), f = off(t);
        if (std::abs(f) < enough || t == a || t == b) return t;
        if (f * fa < 0) {
          b = t;
          fb = f;
          if (kept == 1) fa /= 2;
          kept = 1;
        } else {
          a = t;
          fa = f;
          if (kept == 2) fb /= 2;
          kept = 2;
        }
      }
      return (a + b) / 2;
    };
    const size_t before = cuts.size();
    for (const double t : {c0, d0})
      if (t > near && t < b0 - near) cuts.push_back({0, foot(k, p, t)});
    for (const double t : {0., b0})
      if (t > c0 + near && t < d0 - near) cuts.push_back({1, foot(l, q, t)});
    if (cuts.size() > before) return false;
    // They match. How far the second curve lies to the left of the first, at five places.
    double gap[5] = {g0, 0, 0, 0, g1}, tp[5], tq[5];
    for (int i = 1; i < 4; i++) {
      tp[i] = foot(k, p, b0 * i / 4);
      tq[i] = foot(l, q, b0 * i / 4);
      const gp_Pnt x = curvePoint(k, tp[i]), y = curvePoint(l, tq[i]);
      gap[i] = beside({y.X(), y.Y()}) - beside({x.X(), x.Y()});
    }
    // The curves must change sides as often as the chords, once or never. Between the places the
    // gap is a parabola, taken half as round again to be sure.
    int side = 0, changes = 0;
    auto see = [&](double x) {
      const int now = x > same ? 1 : x < -same ? -1 : 0;
      if (now && side && now != side) changes++;
      if (now) side = now;
    };
    see(gap[0]);
    for (int i = 0; i < 4; i += 2) {
      const double rise = gap[i + 2] - gap[i], bow = 6 * (gap[i + 1] - (gap[i] + gap[i + 2]) / 2),
                   at = bow != 0 ? .5 + rise / (2 * bow) : -1;
      const bool turns = at > 0 && at < 1;
      const double most = turns ? gap[i] + rise * at + bow * at * (1 - at) : 0;
      if (turns && at < .5) see(most);
      see(gap[i + 1]);
      if (turns && at >= .5) see(most);
      see(gap[i + 2]);
    }
    const bool cross = std::abs(gap[0]) > same && std::abs(gap[4]) > same && gap[0] * gap[4] < 0;
    const bool one = std::abs(gap[0]) <= same && std::abs(gap[4]) <= same;
    if (one ? side == 0 : changes == (cross ? 1 : 0)) return true;
    if (least < 20 * options_.snap) return true;
    cuts.push_back({0, tp[2]});
    cuts.push_back({1, tq[2]});
    return false;
  }
  // Cut the chords where another curve runs close beside them in nearly the same direction, until
  // the two are told apart or lie within the snapping distance. Crossings at a clear angle need no
  // refinement.
  void refine(std::vector<std::vector<double>>& ts, std::vector<std::vector<Vec2>>& xy) const {
    size_t n = curves_.size();
    std::vector<std::vector<double>> er(n);
    auto err = [&](size_t k, double a, const Vec2& p, double b, const Vec2& q) {
      gp_Pnt m = curvePoint(curves_[k], halfway(curves_[k], a, b));
      double dx = q[0] - p[0], dy = q[1] - p[1], l = std::hypot(dx, dy);
      return l > 0 ? std::abs((m.X() - p[0]) * dy - (m.Y() - p[1]) * dx) / l : 0.;
    };
    parallel(n, options_.threads, [&](size_t k, int) {
      for (size_t i = 0; i + 1 < ts[k].size(); i++)
        er[k].push_back(err(k, ts[k][i], xy[k][i], ts[k][i + 1], xy[k][i + 1]));
    });
    // The same chord of the same circle, or the next one.
    auto alike = [&](int k, int i, int l, int j) {
      if (ring_[k] < 0 || ring_[k] != ring_[l]) return false;
      const Vec2 a[2] = {xy[k][i], xy[k][i + 1]}, b[2] = {xy[l][j], xy[l][j + 1]};
      auto same = [&](const Vec2& p, const Vec2& q) {
        return std::abs(p[0] - q[0]) + std::abs(p[1] - q[1]) < options_.snap / 2;
      };
      for (int x = 0; x < 2; x++)
        for (int y = 0; y < 2; y++) {
          if (!same(a[x], b[y])) continue;
          const Vec2 &o = a[x], &p = a[1 - x], &q = b[1 - y];
          return same(p, q) || (p[0] - o[0]) * (q[0] - o[0]) + (p[1] - o[1]) * (q[1] - o[1]) < 0;
        }
      return false;
    };
    double flo = options_.snap * .2;
    size_t tot = 0, most = 0;
    int pass = 0;
    // A scan has hardly any curves that run together, and too many chords to match them all.
    const bool match = n <= SCAN;
    // Pairs of chords that lie to each other as their curves do stay that way while they last.
    std::unordered_set<uint64_t> settled;
    auto name = [&](const std::pair<int, int>& i, const std::pair<int, int>& j) {
      uint64_t h = 1469598103934665603ULL;
      auto mix = [&](const void* data, size_t size) {
        const auto* b = static_cast<const unsigned char*>(data);
        for (size_t k = 0; k < size; k++) h = (h ^ b[k]) * 1099511628211ULL;
      };
      for (auto& c : {i, j}) {
        mix(&c.first, sizeof c.first);
        mix(&ts[c.first][c.second], sizeof(double));
        mix(&ts[c.first][c.second + 1], sizeof(double));
      }
      return h;
    };
    for (; pass < (match ? 60 : 24); pass++) {
      std::vector<std::pair<int, int>> id;
      double al = 0;
      for (size_t k = 0; k < n; k++)
        for (size_t i = 0; i < er[k].size(); i++) {
          id.push_back({(int)k, (int)i});
          al += std::hypot(xy[k][i][0] - xy[k][i + 1][0], xy[k][i][1] - xy[k][i + 1][1]);
        }
      tot = id.size();
      if (pass == 0) most = std::max(options_.places, 4 * tot);  // a part of many edges needs many
      if (tot > most) throw TooFine("the part's outline needs too many points");
      al /= std::max<size_t>(1, tot);
      Grid g = grid(std::max(al * 1.5, 1e-3), tot);
      g.build(tot, [&](size_t i, auto emit) {
        auto [k, j] = id[i];
        segcells(g, xy[k][j], xy[k][j + 1], er[k][j] * 4 + flo * 4, emit);
      });
      std::vector<std::atomic<char>> mark(tot);
      for (auto& m : mark) m = 0;
      size_t nc = (size_t)g.nx * g.ny;
      std::vector<std::vector<std::pair<int, int>>> found((nc + 1023) / 1024);
      parallel((nc + 1023) / 1024, options_.threads, [&](size_t b, int) {
        for (size_t c = b * 1024; c < std::min(nc, (b + 1) * 1024); c++)
          for (int x = g.st[c]; x < g.st[c + 1]; x++)
            for (int y = x + 1; y < g.st[c + 1]; y++) {
              int p = g.it[x], q = g.it[y];
              auto [k, i] = id[p];
              auto [l, j] = id[q];
              if (k == l && std::abs(i - j) <= 1) continue;
              double e = er[k][i], f = er[l][j];
              if (e <= flo && f <= flo) continue;
              if (!match && (mark[p] || e <= flo) && (mark[q] || f <= flo)) continue;
              if (alike(k, i, l, j)) continue;
              const Vec2 &A = xy[k][i], &B = xy[k][i + 1], &C = xy[l][j], &D = xy[l][j + 1];
              double ux = B[0] - A[0], uy = B[1] - A[1], chainVertices_ = D[0] - C[0],
                     vy = D[1] - C[1], lu = std::hypot(ux, uy), lv = std::hypot(chainVertices_, vy);
              if (lu == 0 || lv == 0) continue;
              double sn = std::abs(ux * vy - uy * chainVertices_) / (lu * lv);
              if (sn > 8 * (e / lu + f / lv)) continue;
              auto pd = [](const Vec2& P, const Vec2& S, double dx, double dy, double l2) {
                double w = std::clamp(((P[0] - S[0]) * dx + (P[1] - S[1]) * dy) / l2, 0., 1.);
                return std::hypot(S[0] + dx * w - P[0], S[1] + dy * w - P[1]);
              };
              double d = std::min({pd(A, C, chainVertices_, vy, lv * lv),
                                   pd(B, C, chainVertices_, vy, lv * lv), pd(C, A, ux, uy, lu * lu),
                                   pd(D, A, ux, uy, lu * lu)});
              if (d > 4 * (e + f)) continue;
              if (match && sn < .3) {
                found[b].push_back(std::minmax(p, q));
                continue;
              }
              if (e > flo) mark[p] = 1;
              if (f > flo) mark[q] = 1;
            }
      });
      std::vector<std::pair<int, int>> pairs;
      for (auto& f : found) pairs.insert(pairs.end(), f.begin(), f.end());
      std::sort(pairs.begin(), pairs.end());
      pairs.erase(std::unique(pairs.begin(), pairs.end()), pairs.end());
      // A curve that runs to and fro in one place of the map meets itself everywhere.
      if (match && pairs.size() > 100000 + 30 * tot)
        throw TooFine("the part's outline runs over itself");
      std::vector<std::vector<std::pair<int, double>>> cuts(pairs.size());
      std::vector<uint64_t> names(pairs.size());
      parallel(pairs.size(), options_.threads, [&](size_t i, int) {
        names[i] = name(id[pairs[i].first], id[pairs[i].second]);
        if (settled.count(names[i])) return;
        auto chord = [&](int p) {
          auto [k, j] = id[p];
          return Chord{ts[k][j], ts[k][j + 1], xy[k][j], xy[k][j + 1], er[k][j]};
        };
        auto [p, q] = pairs[i];
        sideBySide(curves_[id[p].first], chord(p), curves_[id[q].first], chord(q), cuts[i]);
      });
      for (size_t i = 0; i < pairs.size(); i++)
        if (cuts[i].empty()) settled.insert(names[i]);
      std::vector<std::vector<double>> more(match ? tot : 0);  // per chord: where else to cut it
      for (size_t i = 0; i < pairs.size(); i++)
        for (auto& c : cuts[i])
          more[c.first ? pairs[i].second : pairs[i].first].push_back(c.second);
      // three curves: where two others meet inside the band a chord may stray in, their order along
      // it is not sure yet
      parallel((nc + 1023) / 1024, options_.threads, [&](size_t b, int) {
        std::vector<int> nb;
        auto pd = [](const Vec2& P, const Vec2& S, const Vec2& T) {
          double dx = T[0] - S[0], dy = T[1] - S[1], l2 = dx * dx + dy * dy,
                 w = l2 > 0 ? std::clamp(((P[0] - S[0]) * dx + (P[1] - S[1]) * dy) / l2, 0., 1.)
                            : 0;
          return std::hypot(S[0] + dx * w - P[0], S[1] + dy * w - P[1]);
        };
        for (size_t c = b * 1024; c < std::min(nc, (b + 1) * 1024); c++)
          for (int x = g.st[c]; x < g.st[c + 1]; x++) {
            int p = g.it[x];
            if (mark[p]) continue;
            auto [k, i] = id[p];
            double e = er[k][i];
            if (e <= flo) continue;
            const Vec2 &A_ = xy[k][i], &B_ = xy[k][i + 1];
            const double band = 2 * e;
            nb.clear();
            auto touches = [&](int q) {
              auto [l, j] = id[q];
              const Vec2 &C = xy[l][j], &D = xy[l][j + 1];
              if (C == A_ || C == B_ || D == A_ || D == B_) return false;
              double u = (B_[0] - A_[0]) * (C[1] - A_[1]) - (B_[1] - A_[1]) * (C[0] - A_[0]),
                     v = (B_[0] - A_[0]) * (D[1] - A_[1]) - (B_[1] - A_[1]) * (D[0] - A_[0]),
                     r = (D[0] - C[0]) * (A_[1] - C[1]) - (D[1] - C[1]) * (A_[0] - C[0]),
                     t = (D[0] - C[0]) * (B_[1] - C[1]) - (D[1] - C[1]) * (B_[0] - C[0]);
              if (u * v < 0 && r * t < 0) return true;
              return std::min({pd(C, A_, B_), pd(D, A_, B_), pd(A_, C, D), pd(B_, C, D)}) < band;
            };
            for (int y = g.st[c]; y < g.st[c + 1]; y++) {
              int q = g.it[y];
              if (q == p || id[q].first == k || alike(k, i, id[q].first, id[q].second)) continue;
              if (match && std::binary_search(pairs.begin(), pairs.end(),
                                              std::pair<int, int>(std::minmax(p, q))))
                continue;  // it runs beside this one: that is settled above
              if (touches(q)) nb.push_back(q);
            }
            for (size_t u = 0; u < nb.size() && !mark[p]; u++)
              for (size_t v = u + 1; v < nb.size() && !mark[p]; v++) {
                if (id[nb[u]].first == id[nb[v]].first ||
                    alike(id[nb[u]].first, id[nb[u]].second, id[nb[v]].first, id[nb[v]].second))
                  continue;
                const Vec2 &C = xy[id[nb[u]].first][id[nb[u]].second],
                           &D = xy[id[nb[u]].first][id[nb[u]].second + 1],
                           &G = xy[id[nb[v]].first][id[nb[v]].second],
                           &H = xy[id[nb[v]].first][id[nb[v]].second + 1];
                // the place where the two come together, if it is inside the band
                double dx = D[0] - C[0], dy = D[1] - C[1], ex = H[0] - G[0], ey = H[1] - G[1],
                       den = dx * ey - dy * ex;
                auto inBand = [&](const Vec2& m) { return pd(m, A_, B_) < band; };
                bool hit = false;
                if (den != 0) {
                  double w = ((G[0] - C[0]) * ey - (G[1] - C[1]) * ex) / den,
                         z = ((G[0] - C[0]) * dy - (G[1] - C[1]) * dx) / den;
                  if (w >= 0 && w <= 1 && z >= 0 && z <= 1)
                    hit = inBand({C[0] + dx * w, C[1] + dy * w});
                }
                if (!hit)
                  for (const Vec2* m : {&C, &D})
                    if (pd(*m, G, H) < band && inBand(*m)) hit = true;
                if (!hit)
                  for (const Vec2* m : {&G, &H})
                    if (pd(*m, C, D) < band && inBand(*m)) hit = true;
                if (hit) mark[p] = 1;
              }
          }
      });
      // What is halved on one curve of a circle is halved on all of them.
      std::map<std::array<long long, 3>, std::vector<int>> shared;
      for (size_t p = 0; p < tot; p++) {
        auto [k, i] = id[p];
        if (ring_[k] < 0) continue;
        const Vec2 &A = xy[k][i], &B = xy[k][i + 1];
        shared[{ring_[k], std::llround((A[0] + B[0]) * 1e6), std::llround((A[1] + B[1]) * 1e6)}]
            .push_back((int)p);
      }
      for (auto& c : shared)
        if (std::any_of(c.second.begin(), c.second.end(), [&](int p) { return mark[p] != 0; }))
          for (int p : c.second) mark[p] = 1;
      size_t base = 0, cnt = 0;
      std::vector<size_t> off(n);
      for (size_t k = 0; k < n; k++) {
        off[k] = base;
        base += er[k].size();
      }
      for (auto& m : mark) cnt += m;
      for (auto& m : more) cnt += !m.empty();
      if (!cnt) break;
      std::atomic<size_t> made{0};
      parallel(n, options_.threads, [&](size_t k, int) {
        bool any = false;
        for (size_t i = 0; i < er[k].size(); i++)
          any |= mark[off[k] + i] || (match && !more[off[k] + i].empty());
        if (!any) return;
        std::vector<double> t{ts[k][0]}, r;
        std::vector<Vec2> x{xy[k][0]};
        for (size_t i = 0; i < er[k].size(); i++) {
          if (match && !more[off[k] + i].empty()) {
            auto at = more[off[k] + i];
            if (mark[off[k] + i]) at.push_back(halfway(curves_[k], ts[k][i], ts[k][i + 1]));
            std::sort(at.begin(), at.end());
            auto clear = [&](const Vec2& p, const Vec2& q) {
              return std::hypot(p[0] - q[0], p[1] - q[1]) > options_.snap;
            };
            for (const double m : at) {
              if (!(m > t.back() && m < ts[k][i + 1])) continue;
              const gp_Pnt p = curvePoint(curves_[k], m);
              const Vec2 q{p.X(), p.Y()};
              if (!clear(q, x.back()) || !clear(q, xy[k][i + 1])) continue;
              r.push_back(err(k, t.back(), x.back(), m, q));
              t.push_back(m);
              x.push_back(q);
              made++;
            }
            r.push_back(err(k, t.back(), x.back(), ts[k][i + 1], xy[k][i + 1]));
          } else if (mark[off[k] + i]) {
            double m = halfway(curves_[k], ts[k][i], ts[k][i + 1]);
            gp_Pnt p = curvePoint(curves_[k], m);
            Vec2 q{p.X(), p.Y()};
            r.push_back(err(k, ts[k][i], xy[k][i], m, q));
            r.push_back(err(k, m, q, ts[k][i + 1], xy[k][i + 1]));
            t.push_back(m);
            x.push_back(q);
            made++;
          } else
            r.push_back(er[k][i]);
          t.push_back(ts[k][i + 1]);
          x.push_back(xy[k][i + 1]);
        }
        ts[k].swap(t);
        xy[k].swap(x);
        er[k].swap(r);
      });
      if (!made) break;  // what is left is closer than places can be
    }
  }
  // Curves through one point of a vertical tangent plane leave it tangent to each other in
  // projection. Join such a guest curve to its host where they are clearly apart; the builder later
  // moves that junction back to the point.
  struct Junction {
    int guest, gend, host, hend;
    int v = -1;
    double th;
    Vec2 p;
    double triangleGrid_;
  };
  std::vector<Junction> junctions_;
  void joinTangents(std::vector<std::vector<double>>& ts, std::vector<std::vector<Vec2>>& xy) {
    std::map<int, std::vector<std::pair<int, int>>> at;
    for (size_t i = 0; i < curves_.size(); i++)
      if (xy[i].size() > 1)
        for (int e = 0; e < 2; e++) at[curves_[i].g[e]].push_back({(int)i, e});
    const double thr0 = options_.snap * 3;
    std::vector<double> lim(curves_.size(), thr0);
    struct Cut {
      int i;
      double t;
      Vec2 p;
      int zip;
    };
    std::map<std::pair<int, int>, Cut> cuts;
    for (int round = 0; round < 3; round++) {
      junctions_.clear();
      cuts.clear();
      for (auto& g : at) {
        auto& m = g.second;
        if (m.size() < 2) continue;
        std::stable_sort(m.begin(), m.end(), [&](auto& a, auto& b) {
          return curves_[a.first].type > curves_[b.first].type;
        });
        std::vector<char> guest(m.size(), 0);
        for (size_t h = 0; h < m.size(); h++) {
          if (guest[h]) continue;
          int H = m[h].first, he = m[h].second, hn = (int)xy[H].size();
          double thr = lim[H];
          auto hp = [&](int i) { return he ? hn - 1 - i : i; };
          auto dist = [&](Vec2 p, double& th, Vec2& hq) {
            double bd = 1e300, len = 0;
            for (int i = 0; i + 1 < hn; i++) {
              Vec2 a = xy[H][hp(i)], b = xy[H][hp(i + 1)];
              double dx = b[0] - a[0], dy = b[1] - a[1], l2 = dx * dx + dy * dy,
                     w = l2 > 0 ? std::clamp(((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2, 0., 1.)
                                : 0,
                     d = std::hypot(a[0] + dx * w - p[0], a[1] + dy * w - p[1]);
              if (d < bd) {
                bd = d;
                th = ts[H][hp(i)] + (ts[H][hp(i + 1)] - ts[H][hp(i)]) * w;
                hq = {a[0] + dx * w, a[1] + dy * w};
              }
              len += std::sqrt(l2);
              if (len > 1.5 * std::hypot(p[0] - xy[H][hp(0)][0], p[1] - xy[H][hp(0)][1]) + 10 * thr)
                break;
            }
            return bd;
          };
          for (size_t q = h + 1; q < m.size(); q++) {
            if (guest[q]) continue;
            int G = m[q].first, ge = m[q].second;
            if (G == H) continue;
            int gn = (int)xy[G].size();
            auto gp = [&](int i) { return ge ? gn - 1 - i : i; };
            int i = 1;
            double th;
            Vec2 hq;
            for (; i < gn; i++)
              if (dist(xy[G][gp(i)], th, hq) > thr) break;
            if (i == gn) continue;
            double a = ts[G][gp(i - 1)], b = ts[G][gp(i)];
            for (int r = 0; r < 40; r++) {
              double c = (a + b) / 2;
              gp_Pnt p = curvePoint(curves_[G], c);
              if (dist({p.X(), p.Y()}, th, hq) > thr)
                b = c;
              else
                a = c;
            }
            gp_Pnt p = curvePoint(curves_[G], b);
            Vec2 P{p.X(), p.Y()}, V = xy[G][gp(0)];
            dist(P, th, hq);
            if (std::hypot(hq[0] - V[0], hq[1] - V[1]) < 1.5 * options_.snap) continue;
            double hend = he ? curves_[H].tb : curves_[H].ta,
                   far = he ? curves_[H].ta : curves_[H].tb;
            if (std::abs(th - far) < 1e-6 * std::abs(hend - far)) continue;
            guest[q] = 1;
            gp_Pnt e = curvePoint(curves_[H], th);
            hq = {e.X(), e.Y()};
            cuts[{G, ge}] = {i, b, P, (int)junctions_.size()};
            junctions_.push_back({G, ge, H, he, -1, th, hq, b});
          }
        }
      }
      // stretches from the two ends of one host, or of one guest, must not run into each other
      std::vector<std::array<double, 2>> in(curves_.size(), {-1e300, 1e300});
      for (auto& z : junctions_) {
        auto &h = in[z.host], &g = in[z.guest];
        if (z.hend)
          h[1] = std::min(h[1], z.th);
        else
          h[0] = std::max(h[0], z.th);
        if (z.gend)
          g[1] = std::min(g[1], z.triangleGrid_);
        else
          g[0] = std::max(g[0], z.triangleGrid_);
      }
      int over = 0;
      if (round < 2)
        for (auto& z : junctions_)
          if (in[z.host][0] >= in[z.host][1] || in[z.guest][0] >= in[z.guest][1]) {
            double& l = lim[z.host];
            if (l > options_.snap * 1.3) {
              l = std::max(l * .5, options_.snap * 1.25);
              over++;
            }
          }
      if (!over) break;
    }
    std::vector<std::vector<std::pair<double, Vec2>>> add(curves_.size());
    for (auto& z : junctions_) add[z.host].push_back({z.th, z.p});
    for (auto& c : cuts) {
      int G = c.first.first, ge = c.first.second;
      auto& T = ts[G];
      auto& X = xy[G];
      double end = ge ? curves_[G].tb : curves_[G].ta;
      double b = c.second.t;
      std::vector<double> nt;
      std::vector<Vec2> nx;
      for (size_t i = 0; i < T.size(); i++)
        if (ge ? T[i] < b : T[i] > b) {
          nt.push_back(T[i]);
          nx.push_back(X[i]);
        }
      Vec2 hq = junctions_[c.second.zip].p;
      if (ge) {
        nt.push_back(b);
        nx.push_back(c.second.p);
        nt.push_back(end);
        nx.push_back(hq);
      } else {
        nt.insert(nt.begin(), {end, b});
        nx.insert(nx.begin(), {hq, c.second.p});
      }
      if (nt.size() < 2) continue;
      T = nt;
      X = nx;
    }
    for (size_t h = 0; h < add.size(); h++)
      for (auto& q : add[h]) {
        auto it = std::lower_bound(ts[h].begin(), ts[h].end(), q.first);
        size_t i = it - ts[h].begin();
        if (it != ts[h].end() && *it == q.first) {
          xy[h][i] = q.second;
          continue;
        }
        ts[h].insert(it, q.first);
        xy[h].insert(xy[h].begin() + i, q.second);
      }
  }
  // The other way with curves that leave one place tangent to each other: none is joined to
  // another. Each goes straight from there to where they are clearly apart, all equally far, and
  // the places between, which would run together, are left out. So their order is never in doubt.
  void spreadTangents(std::vector<std::vector<double>>& ts,
                      std::vector<std::vector<Vec2>>& xy) const {
    const double apart = options_.snap * 4, longest = 5e-2;
    auto between = [](const Vec2& a, const Vec2& b) {
      return std::hypot(a[0] - b[0], a[1] - b[1]);
    };
    auto place = [&](int k, double t) {
      const gp_Pnt p = curvePoint(curves_[k], t);
      return Vec2{p.X(), p.Y()};
    };
    // Where curve k, going on from its place i to one side, is r away from p.
    struct Way {
      double t = NAN;
      int last = -1;  // the last of its places before that
    };
    auto away = [&](int k, int i, int step, const Vec2& p, double r) {
      Way w;
      const auto& x = xy[k];
      for (int j = i + step; j >= 0 && j < (int)x.size(); j += step) {
        if (between(x[j], p) <= r) continue;
        double a = ts[k][j - step], b = ts[k][j];
        for (int n = 0; n < 60 && a != b; n++) {
          const double c = (a + b) / 2;
          if (c == a || c == b) break;
          (between(place(k, c), p) > r ? b : a) = c;
        }
        w.t = b;
        w.last = j - step;
        break;
      }
      return w;
    };
    std::vector<Vec2> at;
    Snapper same(options_.snap, at);
    std::vector<std::vector<std::pair<int, int>>> ends;  // place -> curve, end
    for (size_t k = 0; k < curves_.size(); k++) {
      if (xy[k].size() < 2) continue;
      const int a = same.add(xy[k][0][0], xy[k][0][1]),
                b = same.add(xy[k].back()[0], xy[k].back()[1]);
      ends.resize(at.size());
      ends[a].push_back({(int)k, 0});
      ends[b].push_back({(int)k, 1});
    }
    struct Cut {
      double from, to;  // on the curve
      Vec2 p, q;
    };
    std::vector<std::vector<Cut>> cuts(curves_.size());
    for (size_t v = 0; v < ends.size(); v++) {
      const auto& m = ends[v];
      const int n = (int)m.size();
      if (n < 2) continue;
      const Vec2 p = at[v];
      auto from = [&](int i) { return m[i].second ? (int)xy[m[i].first].size() - 1 : 0; };
      auto step = [&](int i) { return m[i].second ? -1 : 1; };
      std::vector<double> reach(n, 0);
      for (int i = 0; i < n; i++) {
        for (const Vec2& x : xy[m[i].first]) reach[i] = std::max(reach[i], between(x, p));
        reach[i] = std::min(reach[i] / 2, longest);
      }
      std::vector<int> group(n);
      std::iota(group.begin(), group.end(), 0);
      std::vector<double> far(n, 0);
      for (int i = 0; i < n; i++)
        for (int j = i + 1; j < n; j++) {
          double r = 10 * options_.snap;
          bool tangent = false, parted = false;
          for (; r < std::min(reach[i], reach[j]); r *= 1.3) {
            const Way a = away(m[i].first, from(i), step(i), p, r),
                      b = away(m[j].first, from(j), step(j), p, r);
            if (std::isnan(a.t + b.t)) break;
            if (between(place(m[i].first, a.t), place(m[j].first, b.t)) > apart) {
              parted = true;
              break;
            }
            tangent = true;
          }
          if (!tangent || !parted) continue;
          far[i] = std::max(far[i], r);
          far[j] = std::max(far[j], r);
          const int a = group[i], b = group[j];
          for (int& g : group)
            if (g == b) g = a;
        }
      for (int g = 0; g < n; g++) {
        double r = 0;
        for (int i = 0; i < n; i++)
          if (group[i] == g) r = std::max(r, far[i]);
        if (r == 0) continue;
        std::vector<Vec2> out;
        for (int i = 0; i < n; i++) {
          if (group[i] != g) continue;
          const int k = m[i].first;
          const Way w = away(k, from(i), step(i), p, r);
          if (std::isnan(w.t)) continue;
          Vec2 q = place(k, w.t);
          for (const Vec2& o : out)
            if (between(o, q) < options_.snap / 2) q = o;
          out.push_back(q);
          cuts[k].push_back({ts[k][from(i)], w.t, p, q});
        }
        // A curve that only passes here, along one of them, takes the same way.
        for (size_t k = 0; k < curves_.size(); k++) {
          const auto& x = xy[k];
          for (size_t j = 0; j + 1 < x.size(); j++) {
            const double dx = x[j + 1][0] - x[j][0], dy = x[j + 1][1] - x[j][1],
                         l2 = dx * dx + dy * dy;
            if (l2 == 0) continue;
            const double w = ((p[0] - x[j][0]) * dx + (p[1] - x[j][1]) * dy) / l2;
            if (w <= 0 || w > 1 || (j + 2 == x.size() && w == 1)) continue;
            if (std::abs((p[0] - x[j][0]) * dy - (p[1] - x[j][1]) * dx) > 1e-3 * std::sqrt(l2))
              continue;
            double a = ts[k][j], b = ts[k][j + 1];
            auto ahead = [&](double t) {
              const Vec2 c = place(k, t);
              return (c[0] - p[0]) * dx + (c[1] - p[1]) * dy > 0;
            };
            for (int i = 0; i < 60; i++) {
              const double c = (a + b) / 2;
              if (c == a || c == b) break;
              (ahead(c) ? b : a) = c;
            }
            if (between(place(k, b), p) > options_.snap / 2 || b == ts[k][0] || b == ts[k].back())
              continue;
            for (int side : {-1, 1}) {
              const Way w2 = away((int)k, side < 0 ? (int)j + 1 : (int)j, side, p, r);
              if (std::isnan(w2.t)) continue;
              const Vec2 q = place(k, w2.t);
              for (const Vec2& o : out)
                if (between(o, q) < options_.snap / 2) {
                  cuts[k].push_back({b, w2.t, p, o});
                  break;
                }
            }
          }
        }
      }
    }
    for (size_t k = 0; k < cuts.size(); k++)
      for (const Cut& c : cuts[k]) {
        const double a = std::min(c.from, c.to), b = std::max(c.from, c.to);
        std::vector<double> t;
        std::vector<Vec2> x;
        bool done = false;
        auto put = [&] {
          if (done) return;
          done = true;
          t.push_back(a);
          x.push_back(c.from < c.to ? c.p : c.q);
          t.push_back(b);
          x.push_back(c.from < c.to ? c.q : c.p);
        };
        for (size_t i = 0; i < ts[k].size(); i++) {
          if (ts[k][i] >= a) put();
          if (ts[k][i] >= a && ts[k][i] <= b) continue;
          t.push_back(ts[k][i]);
          x.push_back(xy[k][i]);
        }
        put();
        ts[k].swap(t);
        xy[k].swap(x);
      }
  }
  void arrange() {
    size_t n = curves_.size();
    std::vector<std::vector<double>> ts(n);
    std::vector<std::vector<Vec2>> xy(n);
    cutRingsAlike();
    parallel(n, options_.threads, [&](size_t i, int) { sample(curves_[i], ts[i], xy[i]); });
    for (size_t i = 0; i < n; i++)
      for (int z = 0; z < 2; z++) {
        auto& g = ends_[curves_[i].g[z]];
        (z ? xy[i].back() : xy[i][0]) = Vec2{g.X(), g.Y()};
      }
    refine(ts, xy);
    if (options_.spread)
      spreadTangents(ts, xy);
    else
      joinTangents(ts, xy);
    Snapper sn(options_.snap, map_.points);
    v0.assign(n, -1);
    v1.assign(n, -1);
    for (size_t i = 0; i < n; i++)
      if (curves_[i].type == 0) {
        v0[i] = sn.add(xy[i][0][0], xy[i][0][1]);
        v1[i] = sn.add(xy[i].back()[0], xy[i].back()[1]);
      }
    for (auto& z : junctions_) z.v = sn.add(z.p[0], z.p[1]);
    std::vector<Segment> segs;
    for (size_t i = 0; i < n; i++) {
      int p = sn.add(xy[i][0][0], xy[i][0][1]);
      double pt = ts[i][0];
      v0[i] = p;
      v1[i] = sn.add(xy[i].back()[0], xy[i].back()[1]);
      for (size_t j = 1; j < xy[i].size(); j++) {
        int q = sn.add(xy[i][j][0], xy[i][j][1]);
        if (q == p) {
          if (j + 1 == xy[i].size() && !segs.empty() && segs.back().tags[0].k == (int)i)
            segs.back().tags[0].t1 = ts[i][j];
          continue;
        }
        segs.push_back({p, q, {{(int)i, pt, ts[i][j]}}});
        p = q;
        pt = ts[i][j];
      }
    }
    dedupe(segs);
    int pass = 0;
    for (; pass < 40; pass++)
      if (!node(segs, sn, options_.snap * std::pow(0.75, std::max(0, pass - 2)))) break;
    if (pass == 40) fail("the projected outline curves could not be separated");
    map_.segments = std::move(segs);
    traceRegions();
    settlePlaces();
    settleCrossings();
    layFolds();
  }
  // Where a chord was cut, its curve's parameter was divided evenly. A curve that stands nearly
  // upright there runs anything but evenly in the map: give each its own nearest place.
  void settlePlaces() {
    const size_t n = map_.segments.size();
    std::vector<std::vector<std::array<double, 2>>> to(n);
    parallel(n, options_.threads, [&](size_t e, int) {
      const Segment& s = map_.segments[e];
      for (const Tag& t : s.tags) {
        std::array<double, 2> r{t.t0, t.t1};
        const Curve& k = curves_[t.k];
        for (int end = 0; end < 2; end++) {
          if (r[end] == k.ta || r[end] == k.tb) continue;
          const Vec2 &p = map_.points[end ? s.b : s.a], q = curveXy(t.k, r[end]);
          const double off = std::hypot(q[0] - p[0], q[1] - p[1]);
          if (off < 2 * options_.snap) continue;
          const double at = closest(t.k, r[end], p);
          const Vec2 x = curveXy(t.k, at);
          if (std::hypot(x[0] - p[0], x[1] - p[1]) < off) r[end] = at;
        }
        to[e].push_back(r);
      }
    });
    // Each stretch must go on running the way it did.
    std::set<std::pair<int, int>> stay;  // curve, point
    for (bool again = true; again;) {
      again = false;
      for (size_t e = 0; e < n; e++)
        for (size_t i = 0; i < to[e].size(); i++) {
          const Segment& s = map_.segments[e];
          const Tag& t = s.tags[i];
          auto& r = to[e][i];
          for (int end = 0; end < 2; end++)
            if (stay.count({t.k, end ? s.b : s.a})) r[end] = end ? t.t1 : t.t0;
          if ((r[1] - r[0]) * (t.t1 - t.t0) > 0 || (r[0] == t.t0 && r[1] == t.t1)) continue;
          stay.insert({t.k, s.a});
          stay.insert({t.k, s.b});
          again = true;
        }
    }
    for (size_t e = 0; e < n; e++)
      for (size_t i = 0; i < to[e].size(); i++) {
        map_.segments[e].tags[i].t0 = to[e][i][0];
        map_.segments[e].tags[i].t1 = to[e][i][1];
      }
  }
  // Two curves that cross at a flat angle do so far from where their chords do: a millionth of a mm
  // aside is then a thousandth along. What lies beside a curve is asked between its crossings, so
  // these must be where they really are along their curves. The map itself, and so which region is
  // where and how wide, stays as it is.
  void settleCrossings() {
    struct Pass {
      int k = -1, n = 0;
      double t = 0;
      std::array<std::pair<int, int>, 2> e;  // its segments there, and which end of them
    };
    struct Crossing {
      int v = -1;
      std::array<Pass, 2> c;
      std::array<double, 2> to{0, 0};
    };
    std::vector<Crossing> all(map_.points.size());
    parallel(map_.points.size(), options_.threads, [&](size_t v, int) {
      if (map_.out[v].size() != 4) return;
      Crossing x;
      for (int h : map_.out[v]) {
        const Segment& e = map_.segments[h / 2];
        if (e.tags.size() != 1) return;
        const Tag& t = e.tags[0];
        auto& p = x.c[0].k < 0 || x.c[0].k == t.k ? x.c[0] : x.c[1];
        if ((p.k >= 0 && p.k != t.k) || p.n == 2) return;
        const double at = h & 1 ? t.t1 : t.t0;
        if (p.n && p.t != at) return;  // the curve does not simply pass here
        p.k = t.k;
        p.t = at;
        p.e[p.n++] = {h / 2, h & 1};
      }
      if (x.c[0].n != 2 || x.c[1].n != 2) return;
      std::array<double, 2> t{x.c[0].t, x.c[1].t};
      bool met = false;
      for (int i = 0; i < 30 && !met; i++) {
        const Vec2 p = curveXy(x.c[0].k, t[0]), q = curveXy(x.c[1].k, t[1]),
                   a = curveDirection(x.c[0].k, t[0]), b = curveDirection(x.c[1].k, t[1]);
        const double rx = q[0] - p[0], ry = q[1] - p[1], det = a[1] * b[0] - a[0] * b[1];
        met = std::hypot(rx, ry) < 1e-11;
        if (met || std::abs(det) < 1e-300) break;
        t[0] += (ry * b[0] - rx * b[1]) / det;
        t[1] += (a[0] * ry - a[1] * rx) / det;
        for (int j = 0; j < 2; j++)
          t[j] = std::clamp(t[j], curves_[x.c[j].k].ta, curves_[x.c[j].k].tb);
      }
      if (!met) return;
      x.v = (int)v;
      x.to = t;
      all[v] = x;
    });
    all.erase(std::remove_if(all.begin(), all.end(), [](auto& x) { return x.v < 0; }), all.end());
    // One after the other, each only as far as the places next to it on its curves allow.
    for (int round = 0; round < 10 && !all.empty(); round++) {
      const size_t before = all.size();
      all.erase(std::remove_if(all.begin(), all.end(),
                               [&](const Crossing& x) {
                                 for (int j = 0; j < 2; j++)
                                   for (auto& e : x.c[j].e) {
                                     const Tag& t = map_.segments[e.first].tags[0];
                                     const double here = e.second ? t.t1 : t.t0,
                                                  next = e.second ? t.t0 : t.t1;
                                     if ((next - x.to[j]) * (next - here) <=
                                         1e-9 * (next - here) * (next - here))
                                       return false;
                                   }
                                 for (int j = 0; j < 2; j++)
                                   for (auto& e : x.c[j].e) {
                                     Tag& t = map_.segments[e.first].tags[0];
                                     (e.second ? t.t1 : t.t0) = x.to[j];
                                   }
                                 return true;
                               }),
                all.end());
      if (all.size() == before) break;
    }
  }
  // Right beside a fold a face has two sheets that lie closer together than its mesh can tell, and
  // a search from the mesh misses both. The fold itself is known: this finds those near a place.
  static constexpr double BESIDE = 3e-4;
  Grid foldGrid_;
  struct FoldPiece {
    int k;
    double t0, t1;
    Vec2 a, b;
  };
  std::vector<FoldPiece> foldPieces_;
  Grid borderGrid_;  // of all segments
  void layFolds() {
    double all = 0;
    for (const Segment& e : map_.segments)
      all += std::hypot(map_.points[e.a][0] - map_.points[e.b][0],
                        map_.points[e.a][1] - map_.points[e.b][1]);
    borderGrid_ = grid(std::max(1.5 * all / std::max<size_t>(1, map_.segments.size()), 1e-3),
                       map_.segments.size());
    borderGrid_.build(map_.segments.size(), [&](size_t i, auto emit) {
      const Segment& e = map_.segments[i];
      segcells(borderGrid_, map_.points[e.a], map_.points[e.b], options_.snap, emit);
    });
    for (const Segment& e : map_.segments)
      for (const Tag& t : e.tags)
        if (curves_[t.k].type)
          foldPieces_.push_back({t.k, t.t0, t.t1, map_.points[e.a], map_.points[e.b]});
    // Beside a fold that is never seen there are two sheets, too.
    for (const Curve& k : gapFolds_) {
      std::vector<double> t;
      std::vector<Vec2> x;
      sample(k, t, x);
      for (size_t i = 0; i + 1 < t.size(); i++)
        foldPieces_.push_back({(int)curves_.size(), t[i], t[i + 1], x[i], x[i + 1]});
      curves_.push_back(k);
    }
    double mean = 0;
    for (const FoldPiece& f : foldPieces_) mean += std::hypot(f.a[0] - f.b[0], f.a[1] - f.b[1]);
    foldGrid_ = grid(std::max(1.5 * mean / std::max<size_t>(1, foldPieces_.size()), 1e-3),
                     foldPieces_.size());
    foldGrid_.build(foldPieces_.size(), [&](size_t i, auto emit) {
      segcells(foldGrid_, foldPieces_[i].a, foldPieces_[i].b, BESIDE, emit);
    });
  }
  // Calls start(face, u, v) with places on both sheets of every fold beside (x, y).
  template <class Start>
  void besideFolds(double x, double y, int only, const Start& start) const {
    if (foldGrid_.st.empty()) return;
    struct Near {
      int k;
      double t, d;
    };
    std::vector<Near> near;
    const int cell = foldGrid_.cy(y) * foldGrid_.nx + foldGrid_.cx(x);
    for (int i = foldGrid_.st[cell]; i < foldGrid_.st[cell + 1]; i++) {
      const FoldPiece& f = foldPieces_[foldGrid_.it[i]];
      if (only >= 0 && curves_[f.k].s[0].face != only) continue;
      const double dx = f.b[0] - f.a[0], dy = f.b[1] - f.a[1],
                   w = std::clamp(((x - f.a[0]) * dx + (y - f.a[1]) * dy) /
                                      std::max(1e-300, dx * dx + dy * dy),
                                  0., 1.),
                   d = std::hypot(f.a[0] + dx * w - x, f.a[1] + dy * w - y);
      if (d > BESIDE) continue;
      const double at = f.t0 + (f.t1 - f.t0) * w;
      auto q = std::find_if(near.begin(), near.end(), [&](const Near& n) { return n.k == f.k; });
      if (q == near.end())
        near.push_back({f.k, at, d});
      else if (d < q->d)
        *q = {f.k, at, d};
    }
    for (const Near& n : near) {
      const Curve& k = curves_[n.k];
      const Surf& S = faces_[k.s[0].face];
      const double t = closest(n.k, n.t, {x, y});
      const gp_Pnt2d q = silUV(k, t);
      gp_Pnt P;
      gp_Vec a, b, aa, bb, ab;
      S.s->D2(q.X(), q.Y(), P, a, b, aa, bb, ab);
      // the way across the fold, along which the surface stands upright and then turns back
      const double na = a.X() * a.X() + a.Y() * a.Y(), nb = b.X() * b.X() + b.Y() * b.Y(),
                   d = a.X() * b.X() + a.Y() * b.Y();
      const double w1 = na > nb ? -d / std::max(na, 1e-300) : 1,
                   w2 = na > nb ? 1 : -d / std::max(nb, 1e-300);
      const gp_Vec bend = aa * (w1 * w1) + ab * (2 * w1 * w2) + bb * (w2 * w2);
      const double back = std::hypot(bend.X(), bend.Y()), off = std::hypot(P.X() - x, P.Y() - y);
      if (back < 1e-300) continue;
      const double step = std::sqrt(2 * off / back);
      for (double f : {1.5, -1.5, .5, -.5})
        start(k.s[0].face, q.X() + f * step * w1, q.Y() + f * step * w2);
    }
  }
  static void dedupe(std::vector<Segment>& s) {
    for (auto& e : s)
      if (e.a > e.b) {
        std::swap(e.a, e.b);
        for (auto& t : e.tags) std::swap(t.t0, t.t1);
      }
    std::vector<int> id(s.size());
    std::iota(id.begin(), id.end(), 0);
    std::sort(id.begin(), id.end(), [&](int x, int y) {
      return std::tie(s[x].a, s[x].b, x) < std::tie(s[y].a, s[y].b, y);
    });
    std::vector<Segment> r;
    for (int i : id) {
      if (!r.empty() && r.back().a == s[i].a && r.back().b == s[i].b) {
        for (auto& t : s[i].tags) {
          bool dup = false;
          for (auto& u : r.back().tags) dup |= u.k == t.k;
          if (!dup) r.back().tags.push_back(t);
        }
      } else
        r.push_back(std::move(s[i]));
    }
    s.swap(r);
  }
  void segcells(const Grid& g, const Vec2& a, const Vec2& b, double m,
                const std::function<void(int)>& emit) const {
    int x0 = g.cx(std::min(a[0], b[0]) - m), x1 = g.cx(std::max(a[0], b[0]) + m),
        y0 = g.cy(std::min(a[1], b[1]) - m), y1 = g.cy(std::max(a[1], b[1]) + m);
    double dx = b[0] - a[0], dy = b[1] - a[1], l = std::hypot(dx, dy);
    for (int i = x0; i <= x1; i++)
      for (int j = y0; j <= y1; j++) {
        if (x1 - x0 > 1 && y1 - y0 > 1) {
          double cx = g.x0 + (i + .5) * g.h, cy = g.y0 + (j + .5) * g.h;
          if (std::abs((cx - a[0]) * dy - (cy - a[1]) * dx) / l > g.h * 0.7072 + m) continue;
        }
        emit(j * g.nx + i);
      }
  }
  // A grid of cells of size `h`, or larger ones: for `n` things some dozens of cells each do.
  Grid grid(double h, size_t n) const {
    const double most = std::clamp(48. * (double)n, 2e5, 3e7);
    Grid g;
    double m = 1;
    while ((X1 - X0 + 2 * m) / h * ((Y1 - Y0 + 2 * m) / h) > most) h *= 1.3;
    g.h = h;
    g.x0 = X0 - m;
    g.y0 = Y0 - m;
    g.nx = (int)((X1 - X0 + 2 * m) / h) + 1;
    g.ny = (int)((Y1 - Y0 + 2 * m) / h) + 1;
    return g;
  }
  bool node(
      std::vector<Segment>& s, Snapper& sn,
      double near) {  // near shrinks per pass, so two close points cannot trade places for ever
    double al = 0;
    for (auto& e : s)
      al += std::hypot(map_.points[e.a][0] - map_.points[e.b][0],
                       map_.points[e.a][1] - map_.points[e.b][1]);
    al /= std::max<size_t>(1, s.size());
    Grid g = grid(std::max(al * 1.5, 1e-3), s.size());
    g.build(s.size(), [&](size_t i, auto emit) {
      segcells(g, map_.points[s[i].a], map_.points[s[i].b], options_.snap, emit);
    });
    Grid vg = g;
    std::vector<char> used(map_.points.size(), 0);
    for (auto& e : s) used[e.a] = used[e.b] = 1;
    vg.build(map_.points.size(), [&](size_t i, auto emit) {
      if (used[i]) emit(g.cy(map_.points[i][1]) * g.nx + g.cx(map_.points[i][0]));
    });
    int nc = g.nx * g.ny, nt = options_.threads;
    struct Cut {
      int seg;
      double t;
      int v;
      int s2;
      double t2;
    };
    std::vector<std::vector<Cut>> cuts((nc + 1023) / 1024);
    parallel(cuts.size(), nt, [&](size_t b, int) {
      for (int c = (int)b * 1024; c < std::min<int>(nc, (int)(b + 1) * 1024); c++) {
        int i0 = g.st[c], i1 = g.st[c + 1];
        for (int i = i0; i < i1; i++) {
          int si = g.it[i];
          const Vec2 &a = map_.points[s[si].a], &e = map_.points[s[si].b];
          double dx = e[0] - a[0], dy = e[1] - a[1], l2 = dx * dx + dy * dy;
          for (int k = vg.st[c]; k < vg.st[c + 1]; k++) {
            int v = vg.it[k];
            if (v == s[si].a || v == s[si].b) continue;
            double t = ((map_.points[v][0] - a[0]) * dx + (map_.points[v][1] - a[1]) * dy) / l2;
            if (t <= 0 || t >= 1) continue;
            double x = a[0] + dx * t - map_.points[v][0], y = a[1] + dy * t - map_.points[v][1];
            if (x * x + y * y < near * near * 0.9999) cuts[b].push_back({si, t, v, -1, 0});
          }
          for (int j = i + 1; j < i1; j++) {
            int sj = g.it[j];
            if (s[sj].a == s[si].a || s[sj].a == s[si].b || s[sj].b == s[si].a ||
                s[sj].b == s[si].b)
              continue;
            const Vec2 &p = map_.points[s[sj].a], &q = map_.points[s[sj].b];
            double ex = q[0] - p[0], ey = q[1] - p[1], den = dx * ey - dy * ex;
            if (den == 0) continue;
            double t = ((p[0] - a[0]) * ey - (p[1] - a[1]) * ex) / den,
                   u = ((p[0] - a[0]) * dy - (p[1] - a[1]) * dx) / den;
            if (t <= 0 || t >= 1 || u <= 0 || u >= 1) continue;
            double x = a[0] + dx * t, y = a[1] + dy * t;
            if (g.cy(y) * g.nx + g.cx(x) != c) continue;
            cuts[b].push_back(
                {std::min(si, sj), si < sj ? t : u, -1, std::max(si, sj), si < sj ? u : t});
          }
        }
      }
    });
    std::vector<Cut> all;
    for (auto& c : cuts) all.insert(all.end(), c.begin(), c.end());
    if (all.empty()) return false;
    std::sort(all.begin(), all.end(), [](const Cut& x, const Cut& y) {
      return std::tie(x.seg, x.t, x.v, x.s2) < std::tie(y.seg, y.t, y.v, y.s2);
    });
    std::map<int, std::vector<std::pair<double, int>>> sp;
    for (auto& c : all)
      if (c.v >= 0) sp[c.seg].push_back({c.t, c.v});
    for (auto& c : all)
      if (c.v < 0) {
        const Vec2 &a = map_.points[s[c.seg].a], &b = map_.points[s[c.seg].b];
        int v = sn.add(a[0] + (b[0] - a[0]) * c.t, a[1] + (b[1] - a[1]) * c.t);
        if (v != s[c.seg].a && v != s[c.seg].b) sp[c.seg].push_back({c.t, v});
        if (v != s[c.s2].a && v != s[c.s2].b) sp[c.s2].push_back({c.t2, v});
      }
    if (sp.empty()) return false;
    std::vector<Segment> r;
    r.reserve(s.size() + all.size());
    for (size_t i = 0; i < s.size(); i++) {
      auto it = sp.find((int)i);
      if (it == sp.end()) {
        r.push_back(std::move(s[i]));
        continue;
      }
      auto& c = it->second;
      std::sort(c.begin(), c.end());
      c.erase(
          std::unique(c.begin(), c.end(), [](auto& x, auto& y) { return x.second == y.second; }),
          c.end());
      int p = s[i].a;
      double pt = 0;
      c.push_back({1, s[i].b});
      for (auto& q : c) {
        if (q.second == p) {
          pt = q.first;
          continue;
        }
        Segment n{p, q.second, s[i].tags};
        for (auto& t : n.tags) {
          double a = t.t0, d = t.t1 - t.t0;
          t.t0 = a + d * pt;
          t.t1 = q.first == 1 ? a + d : a + d * q.first;
        }
        r.push_back(n);
        p = q.second;
        pt = q.first;
      }
    }
    dedupe(r);
    s.swap(r);
    return true;
  }
  void traceRegions() {
    int ne = (int)map_.segments.size(), nv = (int)map_.points.size();
    map_.out.assign(nv, {});
    for (int i = 0; i < ne; i++) {
      map_.out[map_.segments[i].a].push_back(2 * i);
      map_.out[map_.segments[i].b].push_back(2 * i + 1);
    }
    std::vector<int> pos(2 * ne);
    for (int v = 0; v < nv; v++) {
      auto ang = [&](int h) {
        int w = map_.head(h);
        return std::atan2(map_.points[w][1] - map_.points[v][1],
                          map_.points[w][0] - map_.points[v][0]);
      };
      auto& q = map_.out[v];
      std::sort(q.begin(), q.end(), [&](int x, int y) {
        double a = ang(x), b = ang(y);
        return a != b ? a < b : x < y;
      });
      for (size_t i = 0; i < q.size(); i++) pos[q[i]] = (int)i;
    }
    map_.next.resize(2 * ne);
    for (int h = 0; h < 2 * ne; h++) {
      auto& q = map_.out[map_.head(h)];
      int i = pos[h ^ 1];
      map_.next[h] = q[(i + q.size() - 1) % q.size()];
    }
    std::vector<int> loop(2 * ne, -1), start;
    std::vector<double> ar;
    for (int h = 0; h < 2 * ne; h++)
      if (loop[h] < 0) {
        double a = 0;
        int g = h;
        do {
          loop[g] = (int)start.size();
          auto &p = map_.points[map_.tail(g)], &q = map_.points[map_.head(g)];
          a += (p[0] - X0) * (q[1] - Y0) - (q[0] - X0) * (p[1] - Y0);
          g = map_.next[g];
        } while (g != h);
        start.push_back(h);
        ar.push_back(a);
      }
    // holes: cast a ray to the left from the leftmost vertex of every non-positive loop
    double al = 0;
    for (auto& e : map_.segments)
      al += std::hypot(map_.points[e.a][0] - map_.points[e.b][0],
                       map_.points[e.a][1] - map_.points[e.b][1]);
    al /= std::max(1, ne);
    Grid g = grid(std::max(al * 2, 1e-3), ne);
    g.build(ne, [&](size_t i, auto emit) {
      segcells(g, map_.points[map_.segments[i].a], map_.points[map_.segments[i].b], options_.snap,
               emit);
    });
    std::vector<int> paramAt(start.size());
    std::iota(paramAt.begin(), paramAt.end(), 0);
    std::vector<int> hole(start.size(), -2);
    for (size_t l = 0; l < start.size(); l++)
      if (ar[l] <= 0) {
        int h = start[l], best = map_.tail(h), k = h;
        do {
          int v = map_.tail(k);
          if (map_.points[v] < map_.points[best]) best = v;
          k = map_.next[k];
        } while (k != h);
        double y = map_.points[best][1] + 1e-3 * options_.snap * std::sqrt(2.),
               x = map_.points[best][0];
        int bh = -1;
        double bx = -1e300;
        int cy = g.cy(y);
        for (int c = g.cx(x); c >= 0 && bh < 0; c--) {
          for (int q = g.st[cy * g.nx + c]; q < g.st[cy * g.nx + c + 1]; q++) {
            int e = g.it[q];
            auto &p = map_.points[map_.segments[e].a], &r = map_.points[map_.segments[e].b];
            if ((p[1] <= y) == (r[1] <= y)) continue;
            if (loop[2 * e] == (int)l || loop[2 * e + 1] == (int)l) continue;
            double ex = p[0] + (y - p[1]) * (r[0] - p[0]) / (r[1] - p[1]);
            if (ex < x && ex > bx && ex >= g.x0 + c * g.h - 1e-9) {
              bx = ex;
              bh = r[1] < p[1] ? 2 * e : 2 * e + 1;
            }
          }
        }
        // bh runs downward, so its left side faces +x
        hole[l] = bh < 0 ? -1 : loop[bh];
      }
    std::vector<int> fid(start.size(), -1);
    map_.loops.assign(1, {});
    for (size_t l = 0; l < start.size(); l++)
      if (ar[l] > 0) {
        fid[l] = (int)map_.loops.size();
        map_.loops.push_back({start[l]});
      }
    for (size_t l = 0; l < start.size(); l++)
      if (ar[l] <= 0) {
        int k = (int)l, n = 0;
        while (k >= 0 && ar[k] <= 0 && n++ < 100000) k = hole[k];
        int f = k < 0 ? 0 : fid[k];
        fid[l] = f;
        map_.loops[f].push_back(start[l]);
      }
    map_.region.resize(2 * ne);
    for (int h = 0; h < 2 * ne; h++) map_.region[h] = fid[loop[h]];
    map_.inside.assign(map_.loops.size(), {0, 0});
    map_.clearance.assign(map_.loops.size(), 0);
    parallel(map_.loops.size(), options_.threads, [&](size_t f, int) {
      if (f) findInside((int)f);
    });
  }
  void findInside(int f) {
    std::vector<std::pair<Vec2, Vec2>> s;
    double y0 = 1e300, y1 = -1e300;
    for (int h : map_.loops[f]) {
      int k = h;
      do {
        s.push_back({map_.points[map_.tail(k)], map_.points[map_.head(k)]});
        y0 = std::min(y0, s.back().first[1]);
        y1 = std::max(y1, s.back().first[1]);
        k = map_.next[k];
      } while (k != h);
    }
    auto scan = [&](int ax, double c, double near, bool any) {
      std::vector<double> x;
      int b = 1 - ax;
      for (auto& e : s)
        if ((e.first[b] <= c) != (e.second[b] <= c))
          x.push_back(e.first[ax] +
                      (c - e.first[b]) * (e.second[ax] - e.first[ax]) / (e.second[b] - e.first[b]));
      std::sort(x.begin(), x.end());
      double w = -1, m = near;
      for (size_t i = 0; i + 1 < x.size(); i += 2) {
        if (any ? x[i + 1] - x[i] > w : (near >= x[i] && near <= x[i + 1])) {
          w = x[i + 1] - x[i];
          m = (x[i] + x[i + 1]) / 2;
        }
      }
      return std::make_pair(m, w);
    };
    double best = -1;
    Vec2 bp{0, 0};
    for (double q : {.5137, .2719, .7431, .1093, .8921, .03, .97}) {
      double y = y0 + (y1 - y0) * q;
      auto r = scan(0, y, 0, true);
      if (r.second <= 0) continue;
      double x = r.first;
      for (int pas = 0; pas < 2; pas++) {
        if (pas)
          for (int k = 0; k < 3; k++) {
            y = scan(1, x, y, false).first;
            x = scan(0, y, x, false).first;
          }
        double d = 1e300;
        for (auto& e : s) {
          double dx = e.second[0] - e.first[0], dy = e.second[1] - e.first[1],
                 t = std::clamp(
                     ((x - e.first[0]) * dx + (y - e.first[1]) * dy) / (dx * dx + dy * dy), 0., 1.);
          d = std::min(d, std::hypot(e.first[0] + dx * t - x, e.first[1] + dy * t - y));
        }
        if (d > best) {
          best = d;
          bp = {x, y};
        }
      }
      if (s.size() > 2000 && best > 0) break;
    }
    map_.inside[f] = bp;
    map_.clearance[f] = best;
  }
  Vec2 curveXy(int k, double t) const {
    gp_Pnt p = curvePoint(curves_[k], t);
    return {p.X(), p.Y()};
  }
  Vec2 curveDirection(int k, double t) const {
    const Curve& q = curves_[k];
    double h = (q.tb - q.ta) * 1e-5, a = std::max(q.ta, t - h), b = std::min(q.tb, t + h);
    Vec2 x = curveXy(k, a), y = curveXy(k, b);
    return {(y[0] - x[0]) / (b - a), (y[1] - x[1]) / (b - a)};
  }
  double closest(int k, double t, Vec2 p) const {
    const Curve& q = curves_[k];
    for (int i = 0; i < 30; i++) {
      Vec2 x = curveXy(k, t), d = curveDirection(k, t);
      double dd = d[0] * d[0] + d[1] * d[1];
      if (dd < 1e-24) break;
      double s = ((p[0] - x[0]) * d[0] + (p[1] - x[1]) * d[1]) / dd,
             n = std::clamp(t + s, q.ta, q.tb);
      if (std::abs(n - t) < 1e-14 * (q.tb - q.ta)) {
        t = n;
        break;
      }
      t = n;
    }
    return t;
  }
  // ---------- visibility ----------
  std::vector<float>
      bulge_;  // how far the surface may reach past each triangle, from its bulge at five points
  void makeLocator() {
    tm = options_.mesh * 2;
    for (size_t i = 0; i < faces_.size(); i++)
      if (!faces_[i].side)
        for (size_t j = 0; j < faces_[i].t0.size(); j++) tr.push_back({(int)i, (int)j});
    bulge_.assign(tr.size(), 0.f);
    parallel(tr.size(), options_.threads, [&](size_t i, int) {
      auto& S = faces_[tr[i].first];
      auto& q = S.t0[tr[i].second];
      double d = 0;
      const double w[7][3] = {{1. / 3, 1. / 3, 1. / 3},
                              {.5, .5, 0},
                              {0, .5, .5},
                              {.5, 0, .5},
                              {.6, .2, .2},
                              {.2, .6, .2},
                              {.2, .2, .6}};
      for (auto& c : w) {
        gp_XY u(0, 0);
        gp_XYZ p(0, 0, 0);
        for (int k = 0; k < 3; k++) {
          u += S.uv[q[k]].XY() * c[k];
          p += S.p[q[k]].XYZ() * c[k];
        }
        d = std::max(d, S.at(u).Distance(gp_Pnt(p)));
      }
      // The kernel's meshes keep to their deflection, a face's own grid need not. A border that is
      // round reaches past the straight ones of its triangles by as much.
      bulge_[i] = (float)std::max({std::min(tm, 4 * d + 1e-4), std::min(1.2 * d, 25 * tm),
                                   S.rect ? 0. : 1.5 * options_.mesh});
    });
    double al = 0;
    for (auto& t : tr) {
      auto& S = faces_[t.first];
      auto& q = S.t0[t.second];
      al += std::hypot(S.p[q[0]].X() - S.p[q[1]].X(), S.p[q[0]].Y() - S.p[q[1]].Y());
    }
    al /= std::max<size_t>(1, tr.size());
    triangleGrid_ = grid(std::max(al * .5, tm), tr.size());
    triangleGrid_.build(tr.size(), [&](size_t i, auto emit) {
      auto& S = faces_[tr[i].first];
      auto& q = S.t0[tr[i].second];
      double a = 1e300, b = 1e300, c = -1e300, d = -1e300, m = bulge_[i];
      for (int k : q) {
        a = std::min(a, S.p[k].X());
        b = std::min(b, S.p[k].Y());
        c = std::max(c, S.p[k].X());
        d = std::max(d, S.p[k].Y());
      }
      for (int i2 = triangleGrid_.cx(a - m); i2 <= triangleGrid_.cx(c + m); i2++)
        for (int j = triangleGrid_.cy(b - m); j <= triangleGrid_.cy(d + m); j++)
          emit(j * triangleGrid_.nx + i2);
    });
    contexts_.resize(std::max(1, options_.threads));
    for (auto& c : contexts_) c.cl.resize(faces_.size());
  }
  // Newton to the surface point over (x, y). Past a patch's border a point up to lax away counts
  // (neighbours do not meet exactly); past a fold it does not, however little: that is what tells
  // the two sides of a fold apart.
  bool solve(const Surf& S, double x, double y, double& u, double& v, double lim,
             double lax = 1e-8) const {
    gp_Pnt P;
    gp_Vec a, b;
    double su = S.U1 - S.U0, sv = S.V1 - S.V0;
    if (!(su < 1e50)) su = S.u1 - S.u0;
    if (!(sv < 1e50)) sv = S.v1 - S.v0;
    double last = 1e300, best = 1e300;
    int stall = 0;
    auto near = [&](double r) {
      bool border = (!S.up && (u <= S.U0 || u >= S.U1)) || (!S.vp && (v <= S.V0 || v >= S.V1));
      return r < (border ? lax : 1e-11);
    };
    // go on below the sideways tolerance while it still helps: beside a fold 1e-10 sideways is much
    // more in height
    for (int n = 0; n < 70; n++) {
      S.s->D1(u, v, P, a, b);
      double rx = x - P.X(), ry = y - P.Y(), r = std::hypot(rx, ry),
             det = a.X() * b.Y() - a.Y() * b.X();
      if (r < 1e-11 && (r < 3e-14 || r > .7 * last)) return true;
      last = r;
      if (r < .9 * best) {
        best = r;
        stall = 0;
      } else if (++stall > 7)
        return near(r);  // bouncing off a border or a fold
      double jj = std::max(std::hypot(a.X(), a.Y()) * std::hypot(b.X(), b.Y()), 1e-300);
      if (std::abs(det) < 1e-13 * jj) return near(r);
      double du = (rx * b.Y() - ry * b.X()) / det, dv = (a.X() * ry - a.Y() * rx) / det,
             m = std::max(std::abs(du) / su, std::abs(dv) / sv);
      if (m > lim) {
        du *= lim / m;
        dv *= lim / m;
      }
      double pu = u, pv = v;
      u += du;
      v += dv;
      if (!S.up) u = std::clamp(u, S.U0, S.U1);
      if (!S.vp) v = std::clamp(v, S.V0, S.V1);
      if (std::abs(u - pu) < 1e-15 * su && std::abs(v - pv) < 1e-15 * sv) return near(r);
    }
    S.s->D0(u, v, P);
    return near(std::hypot(x - P.X(), y - P.Y()));
  }
  // closest point of the surface in xy (a target may lie just past a fold or a patch border);
  // returns the distance
  double nearest(const Surf& S, double x, double y, double& u, double& v) const {
    gp_Pnt P;
    gp_Vec a, b;
    double lam = 1e-6, su = std::min(S.U1 - S.U0, S.u1 - S.u0),
           sv = std::min(S.V1 - S.V0, S.v1 - S.v0);
    S.s->D1(u, v, P, a, b);
    double r = std::hypot(x - P.X(), y - P.Y());
    for (int n = 0; n < 100 && r > 1e-11; n++) {
      double rx = x - P.X(), ry = y - P.Y(), A0 = (a.X() * a.X() + a.Y() * a.Y()) * su * su,
             B0 = (a.X() * b.X() + a.Y() * b.Y()) * su * sv,
             C0 = (b.X() * b.X() + b.Y() * b.Y()) * sv * sv, g = (a.X() * rx + a.Y() * ry) * su,
             h = (b.X() * rx + b.Y() * ry) * sv, m = lam * (A0 + C0) + 1e-300;
      // hold a parameter that would leave the patch
      bool fu = !S.up && ((u <= S.U0 && g < 0) || (u >= S.U1 && g > 0)),
           fv = !S.vp && ((v <= S.V0 && h < 0) || (v >= S.V1 && h > 0));
      double du = 0, dv = 0;
      if (fu && fv) break;
      if (fu)
        dv = h / (C0 + m);
      else if (fv)
        du = g / (A0 + m);
      else {
        double d = (A0 + m) * (C0 + m) - B0 * B0;
        du = (g * (C0 + m) - B0 * h) / d;
        dv = ((A0 + m) * h - B0 * g) / d;
      }
      double sc = std::max({1., std::abs(du) / .1, std::abs(dv) / .1});
      du /= sc;
      dv /= sc;
      double nu = u + du * su, nv = v + dv * sv;
      if (!S.up) nu = std::clamp(nu, S.U0, S.U1);
      if (!S.vp) nv = std::clamp(nv, S.V0, S.V1);
      gp_Pnt Q;
      gp_Vec a2, b2;
      S.s->D1(nu, nv, Q, a2, b2);
      double q = std::hypot(x - Q.X(), y - Q.Y());
      if (q < r) {
        bool small = r - q < 1e-13;
        u = nu;
        v = nv;
        P = Q;
        a = a2;
        b = b2;
        r = q;
        lam = std::max(1e-12, lam * .2);
        if (small) break;
      } else {
        lam *= 8;
        if (lam > 1e8) break;
      }
    }
    return r;
  }
  bool inside(int f, double u, double v, Ctx& c) const {
    if (faces_[f].rect) return true;
    auto& cl = c.cl[f];
    if (!cl) cl = std::make_unique<BRepTopAdaptor_FClass2d>(faces_[f].f, 0.);
    return cl->Perform(gp_Pnt2d(u, v), false) != TopAbs_OUT;
  }
  // On the edge between two patches both answer: that is one layer.
  static void joinNeighbours(std::vector<Hit>& h) {
    size_t n = 0;
    for (auto& q : h) {
      if (n && h[n - 1].face != q.face && h[n - 1].sgn == q.sgn && q.z - h[n - 1].z < 1e-5)
        continue;
      h[n++] = q;
    }
    h.resize(n, Hit{-1, 0, 0, 0, 0});
  }
  void hits(double x, double y, std::vector<Hit>& h, Ctx& c, int only = -1) const {
    h.clear();
    int cell = triangleGrid_.cy(y) * triangleGrid_.nx + triangleGrid_.cx(x);
    struct Done {
      int f;
      double u, v;
    };
    struct Seen {
      int first;
      gp_Pnt second;
      double u, v;
    };
    std::vector<Seen> seen;
    auto from = [&](int f, double u, double v) {
      const Surf& S = faces_[f];
      if (!S.up) u = std::clamp(u, S.U0, S.U1);
      if (!S.vp) v = std::clamp(v, S.V0, S.V1);
      if (!solve(S, x, y, u, v, 0.2)) return;
      if (S.up) u = ElCLib::InPeriod(u, S.u0, S.u0 + S.s->UPeriod());
      if (S.vp) v = ElCLib::InPeriod(v, S.v0, S.v0 + S.s->VPeriod());
      gp_Pnt P = S.s->Value(u, v);
      for (auto& z : seen)
        if (z.first == f && z.second.Distance(P) < 1e-6) return;
      seen.push_back({f, P, u, v});
      if (!inside(f, u, v, c)) return;
      double gg = S.normalZ(u, v);
      h.push_back({f, u, v, P.Z(), gg < 0 ? -1 : 1});
    };
    for (int i = triangleGrid_.st[cell]; i < triangleGrid_.st[cell + 1]; i++) {
      auto& T = tr[triangleGrid_.it[i]];
      if (only >= 0 && T.first != only) continue;
      const double tm = bulge_[triangleGrid_.it[i]];
      const Surf& S = faces_[T.first];
      auto& q = S.t0[T.second];
      const gp_Pnt* p[3] = {&S.p[q[0]], &S.p[q[1]], &S.p[q[2]]};
      double x0 = std::min({p[0]->X(), p[1]->X(), p[2]->X()}),
             x1 = std::max({p[0]->X(), p[1]->X(), p[2]->X()}),
             y0 = std::min({p[0]->Y(), p[1]->Y(), p[2]->Y()}),
             y1 = std::max({p[0]->Y(), p[1]->Y(), p[2]->Y()});
      if (x < x0 - tm || x > x1 + tm || y < y0 - tm || y > y1 + tm) continue;
      double d = (p[1]->X() - p[0]->X()) * (p[2]->Y() - p[0]->Y()) -
                 (p[1]->Y() - p[0]->Y()) * (p[2]->X() - p[0]->X());
      double w[3] = {1. / 3, 1. / 3, 1. / 3};
      bool out = false;
      if (d != 0)
        for (int k = 0; k < 3; k++) {
          auto &A = *p[(k + 1) % 3], &B = *p[(k + 2) % 3];
          double e = ((A.X() - x) * (B.Y() - y) - (A.Y() - y) * (B.X() - x));
          w[k] = e / d;
          double dist =
              e / std::max(1e-300, std::hypot(A.X() - B.X(), A.Y() - B.Y())) * (d > 0 ? 1 : -1);
          if (dist < -tm) out = true;
        }
      if (out) continue;
      double sum = 0;
      for (double& k : w) {
        k = std::clamp(k, 0., 1.);
        sum += k;
      }
      for (double& k : w) k /= sum;
      gp_XY g = S.uv[q[0]].XY() * w[0] + S.uv[q[1]].XY() * w[1] + S.uv[q[2]].XY() * w[2];
      double mg = std::min({std::abs(S.g[q[0]]), std::abs(S.g[q[1]]), std::abs(S.g[q[2]])});
      bool mixed = S.sn[q[0]] != S.sn[q[1]] || S.sn[q[1]] != S.sn[q[2]];
      if (mg > .02 && !mixed) {
        double u0 = std::min({S.uv[q[0]].X(), S.uv[q[1]].X(), S.uv[q[2]].X()}),
               u1 = std::max({S.uv[q[0]].X(), S.uv[q[1]].X(), S.uv[q[2]].X()}),
               v0_ = std::min({S.uv[q[0]].Y(), S.uv[q[1]].Y(), S.uv[q[2]].Y()}),
               v1_ = std::max({S.uv[q[0]].Y(), S.uv[q[1]].Y(), S.uv[q[2]].Y()}),
               eu = (u1 - u0) * .3, ev = (v1_ - v0_) * .3;
        bool known = false;
        for (auto& z : seen)
          known |= z.first == T.first && z.u > u0 - eu && z.u < u1 + eu && z.v > v0_ - ev &&
                   z.v < v1_ + ev;
        if (known) continue;
      }
      int ns = (mg < 0.3 || mixed) ? 4 : 1;
      for (int k = 0; k < ns; k++) {
        gp_XY s = k ? S.uv[q[k - 1]].XY() * .8 + g * .2 : g;
        from(T.first, s.X(), s.Y());
      }
    }
    besideFolds(x, y, only, from);
    std::sort(h.begin(), h.end(), [](const Hit& a, const Hit& b) {
      return std::tie(a.z, a.face) < std::tie(b.z, b.face);
    });
    if (options_.grown) joinNeighbours(h);
  }
  // every layer over a point, from many starts per face; for the few thin regions where the quick
  // search missed one
  void hitsAll(double x, double y, std::vector<Hit>& h, Ctx& c, int only = -1) const {
    h.clear();
    std::set<int> fs;
    if (only >= 0)
      fs.insert(only);
    else {
      int cx = triangleGrid_.cx(x), cy = triangleGrid_.cy(y);
      for (int i = std::max(0, cx - 1); i <= std::min(triangleGrid_.nx - 1, cx + 1); i++)
        for (int j = std::max(0, cy - 1); j <= std::min(triangleGrid_.ny - 1, cy + 1); j++)
          for (int q = triangleGrid_.st[j * triangleGrid_.nx + i];
               q < triangleGrid_.st[j * triangleGrid_.nx + i + 1]; q++)
            fs.insert(tr[triangleGrid_.it[q]].first);
    }
    for (int f : fs) {
      const Surf& S = faces_[f];
      std::vector<std::pair<double, int>> nr;
      for (size_t k = 0; k < S.p.size(); k++)
        nr.push_back({std::hypot(S.p[k].X() - x, S.p[k].Y() - y), (int)k});
      size_t m = std::min<size_t>(nr.size(), 24);
      std::partial_sort(nr.begin(), nr.begin() + m, nr.end());
      std::vector<gp_XY> st;
      for (size_t k = 0; k < m; k++) st.push_back(S.uv[nr[k].second].XY());
      for (int i = 0; i < 9; i++)
        for (int j = 0; j < 9; j++)
          st.push_back({S.u0 + (S.u1 - S.u0) * (i + .5) / 9, S.v0 + (S.v1 - S.v0) * (j + .5) / 9});
      besideFolds(x, y, f, [&](int, double u, double v) {
        st.push_back({S.up ? u : std::clamp(u, S.U0, S.U1), S.vp ? v : std::clamp(v, S.V0, S.V1)});
      });
      std::vector<gp_Pnt> seen;
      for (auto& g : st) {
        double u = g.X(), v = g.Y();
        if (!solve(S, x, y, u, v, 0.1)) continue;
        if (S.up) u = ElCLib::InPeriod(u, S.u0, S.u0 + S.s->UPeriod());
        if (S.vp) v = ElCLib::InPeriod(v, S.v0, S.v0 + S.s->VPeriod());
        gp_Pnt P = S.s->Value(u, v);
        bool dup = false;
        for (auto& q : seen) dup |= q.Distance(P) < 1e-6;
        if (dup) continue;
        seen.push_back(P);
        if (!inside(f, u, v, c)) continue;
        double gg = S.normalZ(u, v);
        h.push_back({f, u, v, P.Z(), gg < 0 ? -1 : 1});
      }
    }
    std::sort(h.begin(), h.end(), [](const Hit& a, const Hit& b) {
      return std::tie(a.z, a.face) < std::tie(b.z, b.face);
    });
    if (options_.grown) joinNeighbours(h);
  }
  // Whether these can be all layers over a point: a line enters the solid and leaves it in turn. A
  // grown solid can reach into itself, then it only enters as often as it leaves, the first and the
  // last way.
  bool sane(const std::vector<Hit>& h) const {
    if (h.empty()) return true;
    if (options_.grown) {
      int in = 0;
      for (auto& i : h) in -= i.sgn;
      return in == 0 && h.front().sgn < 0 && h.back().sgn > 0;
    }
    if (h.size() % 2) return false;
    for (size_t i = 0; i < h.size(); i++)
      if (h[i].sgn != (i % 2 ? 1 : -1)) return false;
    return true;
  }
  // all layers over a point: the quick search, and the thorough one where its layers do not
  // alternate
  void layers(double x, double y, std::vector<Hit>& h, Ctx& c) const {
    hits(x, y, h, c);
    // Nothing there can also be the splinter between a round border and the grid's straight one.
    if (sane(h) && !h.empty()) return;
    std::vector<Hit> q;
    hitsAll(x, y, q, c);
    if (sane(q) || q.size() > h.size()) h.swap(q);
  }
  void labelRegions() {
    size_t n = map_.loops.size();
    layersIn_.assign(n, {});
    visible_[0].assign(n, {-1, 0, 0, 0, 0});
    visible_[1] = visible_[0];
    covered_.assign(n, 0);
    std::atomic<int> bad{0}, again{0};
    parallel(n, options_.threads, [&](size_t f, int t) {
      if (!f) return;
      auto& h = layersIn_[f];
      hits(map_.inside[f][0], map_.inside[f][1], h, contexts_[t]);
      if (!sane(h) || h.empty()) {
        std::vector<Hit> q;
        hitsAll(map_.inside[f][0], map_.inside[f][1], q, contexts_[t]);
        if (sane(q) || q.size() > h.size()) h = q;
        again++;
      }
      if (!sane(h)) {
        std::vector<Hit> g;
        for (int k = 0; k < 6; k++) {
          double a = k * 1.0471975, r = map_.clearance[f] * .5;
          hits(map_.inside[f][0] + r * std::cos(a), map_.inside[f][1] + r * std::sin(a), g,
               contexts_[t]);
          if (sane(g)) {
            map_.inside[f] = {map_.inside[f][0] + r * std::cos(a),
                              map_.inside[f][1] + r * std::sin(a)};
            h = g;
            break;
          }
        }
        if (!sane(h)) {
          bad++;
        }
      }
      if (h.empty()) return;
      covered_[f] = 1;
      for (auto& q : h)
        if (q.sgn < 0) {
          visible_[0][f] = q;
          break;
        }
      for (size_t i = h.size(); i-- > 0;)
        if (h[i].sgn > 0) {
          visible_[1][f] = h[i];
          break;
        }
    });
    nbad = bad;
  }
  int nbad = 0;
};
}  // namespace datum_occt::sweep
