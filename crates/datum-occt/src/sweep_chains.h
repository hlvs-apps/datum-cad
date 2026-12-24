// Which curves of the map border what is seen from below or above, as chains between branching
// points. (Third step of sweep_volume.cpp, which describes the whole.)
#pragma once

#include "src/sweep_map.h"

namespace datum_occt::sweep {

struct Sample {
  double t;
  gp_Pnt P;
  std::vector<gp_Pnt2d> q;
};
struct Fitted {
  Handle(Geom_Curve) c;
  double t0, t1, dev = 0;
  bool swings = false;
  std::vector<Handle(Geom2d_Curve)> pc;
  gp_Pnt a, b;
  std::vector<gp_Pnt2d> qa, qb;
};
struct Wall {
  int kind = 0;
  Handle(Geom_Surface) S;
  gp_Pnt o;
  gp_Dir dir;
  double sgn = 1, off = 0;
  gp_Pnt2d uv(double t, const gp_Pnt& P) const {
    if (kind == 0) return {(P.X() - o.X()) * dir.X() + (P.Y() - o.Y()) * dir.Y(), P.Z()};
    if (kind == 1) return {sgn * t + off, P.Z() - o.Z()};
    return {t, P.Z()};
  }
  bool flip = false;
};
struct Side {
  int face = -1, k = -1, ks = -1;
};
struct End {
  int reg = 0;
  Hit h{-1, 0, 0, 0, 0};
  Side o;
};
struct Chain {
  int kind = 0, s = 0;
  std::vector<int> h;
  int va, vb, curve;
  double ta, tb;
  End e[2][2];
  bool insideLeft = true;  // e[map][0 left, 1 right]; a wall's 'inside' is the side the solid is on
  Fitted lo, hi;
  Wall w;
  int vlo[2], vhi[2];
  bool flat = false;   // a wall that turned out to have no height
  double split = NAN;  // where a wall's two borders cross
};

struct ChainBuilder : Arrangement {
  std::vector<Chain> chains_;
  std::vector<int> regionOf_[2];
  std::vector<char> border_[2];
  std::vector<signed char> kinds_[2];
  double needed_ = 0;

  Side own(int e, bool left, const Hit& l, int s) const {
    Side r;
    r.face = l.face;
    for (auto& t : map_.segments[e].tags) {
      const Curve& k = curves_[t.k];
      for (size_t j = 0; j < k.s.size(); j++)
        if (k.s[j].face == l.face && k.s[j].sgn == (s ? 1 : -1)) {
          bool lf = sheetIsLeft(k, (int)j, (t.t0 + t.t1) / 2) == (t.t1 > t.t0);
          if (lf == left) {
            r.k = t.k;
            r.ks = (int)j;
            return r;
          }
        }
    }
    return r;
  }
  double tagParam(int e, int k, int v) const {
    for (auto& t : map_.segments[e].tags)
      if (t.k == k) return map_.segments[e].a == v ? t.t0 : t.t1;
    return NAN;
  }
  const Hit& labelOf(int s, int f) const { return visible_[s][f]; }
  // point of a labelRegions's surface above/below an arrangement point; 0 = not found
  bool lift(const Hit& l, int s, double x, double y, gp_Pnt2d& q, gp_Pnt& P, Ctx& c,
            const gp_Pnt* fold = nullptr) const {
    std::vector<Hit> h;
    const Surf& S = faces_[l.face];
    gp_Pnt R = S.s->Value(l.u, l.v);
    double bd = 1e300;
    auto pick = [&](bool skip) {
      for (auto& i : h)
        if (i.sgn == (s ? 1 : -1)) {
          gp_Pnt Q = S.s->Value(i.u, i.v);
          if (skip && fold &&
              Q.Distance(*fold) < (std::abs(S.normalZ(i.u, i.v)) < 1e-5 ? 1e-4 : 1e-5))
            continue;
          double d = Q.Distance(R);
          if (d < bd) {
            bd = d;
            q = {i.u, i.v};
            P = Q;
          }
        }
      return bd < 1e300;
    };
    hits(x, y, h, c, l.face);
    if (pick(true)) return true;
    hitsAll(x, y, h, c, l.face);
    if (pick(true) || pick(false)) return true;
    double u = l.u, v = l.v;
    for (int k = 1; k <= 8; k++)
      if (!solve(S, R.X() + (x - R.X()) * k / 8, R.Y() + (y - R.Y()) * k / 8, u, v, 0.1))
        return false;
    if (S.normalZ(u, v) * (s ? 1 : -1) < -1e-6) return false;
    q = {u, v};
    P = S.s->Value(u, v);
    return true;
  }
  // the visible sheet of a face right beside a curve point, found from a probe a little to that
  // side
  const Hit* visibleHit(const std::vector<Hit>& h, int s) const {
    if (s == 0) {
      for (auto& i : h)
        if (i.sgn < 0) return &i;
    } else
      for (size_t i = h.size(); i-- > 0;)
        if (h[i].sgn > 0) return &h[i];
    return nullptr;
  }
  // how far a sheet may move in space over a step eta beside it: on a parabola the fold lies 2 eta
  // / slope away
  double reach(const Surf& S, const Hit& b, double eta) const {
    return 5 * eta / std::max(std::abs(S.normalZ(b.u, b.v)), 1e-7) + 10 * eta + 1e-7;
  }
  // the place of this sheet nearest to (x, y), on the fold where the sheet ends there; returns the
  // distance
  double stay(const Surf& S, int s, double x, double y, double& u, double& v) const {
    double r = nearest(S, x, y, u, v);
    if (S.normalZ(u, v) * (s ? 1 : -1) >= -1e-6) return r;
    for (int i = 0; i < 40; i++) {
      double gu, gv, mm, G = S.G(u, v, gu, gv, mm), gg = gu * gu + gv * gv;
      if (gg < 1e-30 || std::abs(G) < 1e-13 * mm) break;
      double st = std::min(1., 0.1 * std::min(S.U1 - S.U0, S.V1 - S.V0) /
                                   std::max(1e-300, std::abs(G) / std::sqrt(gg)));
      u -= st * G * gu / gg;
      v -= st * G * gv / gg;
      if (!S.up) u = std::clamp(u, S.U0, S.U1);
      if (!S.vp) v = std::clamp(v, S.V0, S.V1);
    }
    gp_Pnt Q = S.s->Value(u, v);
    return std::hypot(Q.X() - x, Q.Y() - y);
  }
  // How far a sheet rises from one of its places over a step dx sideways: up its slope, or round a
  // fold, where that is less.
  double rise(const Surf& S, const gp_Pnt2d& q, double dx) const {
    gp_Pnt P;
    gp_Vec a, b, aa, bb, ab;
    S.s->D2(q.X(), q.Y(), P, a, b, aa, bb, ab);
    const double na = a.X() * a.X() + a.Y() * a.Y(), nb = b.X() * b.X() + b.Y() * b.Y(),
                 d = a.X() * b.X() + a.Y() * b.Y();
    const double w1 = na > nb ? -d / std::max(na, 1e-300) : 1,
                 w2 = na > nb ? 1 : -d / std::max(nb, 1e-300);
    const gp_Vec bend = aa * (w1 * w1) + ab * (2 * w1 * w2) + bb * (w2 * w2), n = a.Crossed(b);
    const double nl = std::hypot(n.X(), n.Y()),
                 m = nl > 1e-300 ? std::abs(bend.X() * n.X() + bend.Y() * n.Y()) / nl : 0,
                 round = m > 1e-300 ? std::sqrt(2 * dx / m) * (a * w1 + b * w2).Magnitude() : 1e300;
    return std::min(round, dx / std::max(1e-12, std::abs(S.normalZ(q.X(), q.Y()))));
  }
  // how far one sheet can move in space over a step dx sideways: along its slope, or round a fold
  // like a square root
  double jump(const Surf& S, const gp_Pnt2d& q, double g1, double dx) const {
    gp_Pnt P;
    gp_Vec a, b, aa, bb, ab;
    S.s->D2(q.X(), q.Y(), P, a, b, aa, bb, ab);
    double na = a.X() * a.X() + a.Y() * a.Y(), nb = b.X() * b.X() + b.Y() * b.Y(),
           d = a.X() * b.X() + a.Y() * b.Y(), w1, w2;
    if (na > nb) {
      w2 = 1;
      w1 = -d / na;
    } else {
      w1 = 1;
      w2 = -d / std::max(nb, 1e-300);
    }
    gp_Vec ac = aa * (w1 * w1) + ab * (2 * w1 * w2) + bb * (w2 * w2), nn = a.Crossed(b);
    double nl = std::hypot(nn.X(), nn.Y()),
           m = nl > 1e-300 ? std::abs(ac.X() * nn.X() + ac.Y() * nn.Y()) / nl : 0,
           sl = std::min(g1, std::abs(S.normalZ(
                                 q.X(), q.Y())));  // m: how sharply the sheet bends across the fold

    double round = m > 1e-300 ? std::sqrt(2 * dx / m) * (a * w1 + b * w2).Magnitude() : 1e300,
           slope = 5 * dx / std::max(1e-7, sl);
    return std::min(slope, std::max(2.5 * round, 5 * dx / std::max(1e-7, g1))) + 10 * dx + 1e-6;
  }
  // could a hit lie on the sheet a region was labelled with, or is it another sheet of the same
  // face?
  bool same(const Surf& S, const Hit& l, const Hit& b) const {
    gp_Pnt P = S.s->Value(l.u, l.v), Q = S.s->Value(b.u, b.v);
    double dx = std::hypot(P.X() - Q.X(), P.Y() - Q.Y());
    return dx > .1 ||
           P.Distance(Q) < 1e-3 + 3 * jump(S, {l.u, l.v}, std::abs(S.normalZ(b.u, b.v)), dx);
  }
  // How far to step aside from a curve to look at the region beside it, given the free way there: a
  // third of it, then less (between the true curves it may be thinner than between their chords),
  // then more.
  std::vector<double> steps(double wide) const {
    const double e0 = std::clamp(.3 * wide, 1e-2 * options_.snap, 1e-6);
    std::vector<double> r{e0};
    for (double e = e0 / 10; e > .9e-10; e /= 10) r.push_back(e);
    for (double e = e0 * 10; e <= 1.01e-3 && e < .5 * wide; e *= 10) r.push_back(e);
    return r;
  }
  // The free way from the middle of half edge h into the region on its left, straight ahead. Beyond
  // `FAR` it is all the same.
  static constexpr double FAR = 1e-2;
  double room(int h) const {
    if (!map_.region[h]) return 1;
    const Vec2 &p = map_.points[map_.tail(h)], &q = map_.points[map_.head(h)];
    const double mx = (p[0] + q[0]) / 2, my = (p[1] + q[1]) / 2, dx = q[0] - p[0], dy = q[1] - p[1],
                 n = std::hypot(dx, dy), nx = -dy / n, ny = dx / n;
    const Grid& g = borderGrid_;
    double best = FAR;
    for (double way = std::min(g.h, FAR);; way = std::min(4 * way, FAR)) {
      const double ex = mx + nx * way, ey = my + ny * way;
      for (int cy = g.cy(std::min(my, ey)); cy <= g.cy(std::max(my, ey)); cy++)
        for (int cx = g.cx(std::min(mx, ex)); cx <= g.cx(std::max(mx, ex)); cx++)
          for (int i = g.st[cy * g.nx + cx]; i < g.st[cy * g.nx + cx + 1]; i++) {
            if (g.it[i] == h / 2) continue;
            const Segment& e = map_.segments[g.it[i]];
            const Vec2 &a = map_.points[e.a], &b = map_.points[e.b];
            const double sa = ((a[0] - mx) * dx + (a[1] - my) * dy) / n,
                         sb = ((b[0] - mx) * dx + (b[1] - my) * dy) / n;
            if ((sa <= 0) == (sb <= 0)) continue;
            const double ha = (a[0] - mx) * nx + (a[1] - my) * ny,
                         hb = (b[0] - mx) * nx + (b[1] - my) * ny,
                         w = ha + (hb - ha) * (0 - sa) / (sb - sa);
            if (w > 0) best = std::min(best, w);
          }
      if (best <= way || way == FAR) return best;
    }
  }
  bool beside(const Hit& l, int s, double x, double y, double nx, double ny, double wide,
              gp_Pnt2d& q, gp_Pnt& P, Ctx& c) const {
    std::vector<Hit> h;
    const Surf& S = faces_[l.face];
    for (double eta : steps(wide)) {
      double px = x + nx * eta, py = y + ny * eta;
      layers(px, py, h, c);
      const Hit* b = visibleHit(h, s);
      if (!b || b->face != l.face || !same(S, l, *b)) continue;
      double u = b->u, v = b->v;
      gp_Pnt R = S.s->Value(u, v);
      if (!solve(S, x, y, u, v, 0.05)) {
        u = b->u;
        v = b->v;
        if (nearest(S, x, y, u, v) > 1e-5) continue;
        P = S.s->Value(u, v);
        if (P.Distance(R) > reach(S, *b, eta)) continue;
        q = {u, v};
        return true;
      }
      P = S.s->Value(u, v);
      if (P.Distance(R) > reach(S, *b, eta)) continue;
      double bu = u, bv = v;
      if (solve(S, px, py, bu, bv, 0.05) && S.s->Value(bu, bv).Distance(R) > 1e-6) continue;
      q = {u, v};
      return true;
    }
    return false;
  }
  // Whether the way on a surface from one of its places to another stands upright over (x, y).
  // Where an outline is seen end on, a place on the sheet beside it is hardly known along it: a
  // small turn and a long way along cancel out in the map. Such places are one, however far apart.
  bool upright(const Surf& S, const gp_Pnt2d& a, const gp_Pnt2d& b, double x, double y) const {
    gp_Vec2d way(a, b);
    if (S.up) way.SetX(std::remainder(way.X(), S.s->UPeriod()));
    if (S.vp) way.SetY(std::remainder(way.Y(), S.s->VPeriod()));
    const gp_Pnt from = S.at(a);
    const double off = std::max(1e-8, 1.5 * std::hypot(from.X() - x, from.Y() - y));
    for (double w : {.25, .5, .75, 1.}) {
      const gp_Pnt p = S.at(a.Translated(way * w));
      if (std::hypot(p.X() - x, p.Y() - y) > off) return false;
    }
    return true;
  }
  // the border a labelRegions owns on this side of a segment, checked against the sheet that is
  // really visible there
  std::vector<std::array<Side, 2>> owners_[2];

  // from a point a step eta beside a curve along its sheet to the curve; a fold there is where the
  // sheet ends
  bool follow(const Surf& S, const Hit& b, double x, double y, double eta, gp_Pnt2d& q,
              gp_Pnt& P) const {
    gp_Pnt R = S.s->Value(b.u, b.v);
    double far = reach(S, b, eta), u = b.u, v = b.v;
    if (solve(S, x, y, u, v, 0.05) && S.s->Value(u, v).Distance(R) < far) {
      P = S.s->Value(u, v);
      q = {u, v};
      return true;
    }
    u = b.u;
    v = b.v;
    if (nearest(S, x, y, u, v) > std::max(1e-6, .5 * eta)) return false;
    P = S.s->Value(u, v);
    q = {u, v};
    return P.Distance(R) < far;
  }
  bool liftBy(int e, bool left, const Hit& l, int s, double x, double y, gp_Pnt2d& q, gp_Pnt& P,
              Ctx& c) const {
    auto &a = map_.points[map_.segments[e].a], &b = map_.points[map_.segments[e].b];
    double dx = b[0] - a[0], dy = b[1] - a[1], n = std::hypot(dx, dy);
    double nx = -dy / n, ny = dx / n;
    if (!left) {
      nx = -nx;
      ny = -ny;
    }
    return beside(l, s, x, y, nx, ny, room(2 * e + !left), q, P, c) || lift(l, s, x, y, q, P, c);
  }
  void labelSlivers() {  // regions whose layers stayed undecided take the labelRegions of the
                         // neighbour they
                         // share the longest border with
    std::vector<int> bad;
    for (size_t f = 1; f < map_.loops.size(); f++)
      if (covered_[f] && (visible_[0][f].face < 0 || visible_[1][f].face < 0))
        bad.push_back((int)f);
    int rest = 0;
    for (int f : bad) {
      std::map<int, double> w;
      for (int h0 : map_.loops[f]) {
        int h = h0;
        do {
          int g = map_.region[h ^ 1];
          if (g != f && (!covered_[g] || (visible_[0][g].face >= 0 && visible_[1][g].face >= 0)))
            w[g] += std::hypot(map_.points[map_.tail(h)][0] - map_.points[map_.head(h)][0],
                               map_.points[map_.tail(h)][1] - map_.points[map_.head(h)][1]);
          h = map_.next[h];
        } while (h != h0);
      }
      int b = -1;
      double bw = 0;
      for (auto& q : w)
        if (q.second > bw) {
          bw = q.second;
          b = q.first;
        }
      if (b < 0) {
        rest++;
        continue;
      }
      covered_[f] = covered_[b];
      visible_[0][f] = visible_[0][b];
      visible_[1][f] = visible_[1][b];
    }
    if (rest) fail("the part's outline is ambiguous at " + std::to_string(rest) + " places");
  }

  std::vector<std::array<float, 2>> heights_[2];
  double borderHeight(int e, int s, int i) const { return heights_[s][e][i]; }
  // Regions are bounded by chords, labels come from the exact surfaces: a region thinner than the
  // chords stray can lie across the true curve. Ask what is visible right beside its true borders
  // and take that instead.
  void relabelThin() {
    std::vector<int> thin;
    for (size_t f = 1; f < map_.loops.size(); f++)
      if (map_.clearance[f] < 1.5 * options_.chord) thin.push_back((int)f);
    struct New {
      bool set = false;
      bool has;
      Hit h[2];
    };
    std::vector<New> nw(thin.size());
    parallel(thin.size(), options_.threads, [&](size_t i, int th) {
      int f = thin[i];
      std::vector<int> hs;
      for (int h0 : map_.loops[f]) {
        int h = h0;
        do {
          hs.push_back(h);
          h = map_.next[h];
        } while (h != h0);
      }
      auto len = [&](int h) {
        auto &p = map_.points[map_.tail(h)], &q = map_.points[map_.head(h)];
        return std::hypot(p[0] - q[0], p[1] - q[1]);
      };
      {
        double stray = 0;
        for (int h : hs) {
          const Tag& t = map_.segments[h / 2].tags[0];
          auto &p = map_.points[map_.tail(h)], &q = map_.points[map_.head(h)];
          Vec2 m = curveXy(t.k, (t.t0 + t.t1) / 2);
          double l = len(h);
          stray = std::max(stray,
                           std::abs((m[0] - p[0]) * (q[1] - p[1]) - (m[1] - p[1]) * (q[0] - p[0])) /
                               std::max(l, 1e-300));
          if (stray > .1 * map_.clearance[f]) break;
        }
        if (stray <= .1 * map_.clearance[f]) return;
      }
      std::sort(hs.begin(), hs.end(), [&](int x, int y) {
        double a = len(x), b = len(y);
        return a != b ? a > b : x < y;
      });
      {
        std::map<int, int> per;
        std::vector<int> k2;
        for (int h : hs) {
          bool take = false;
          for (auto& t : map_.segments[h / 2].tags) take |= per[t.k]++ < 2;
          if (take) k2.push_back(h);
          if (k2.size() >= 14) break;
        }
        hs.swap(k2);
      }
      struct V {
        double w = 0;
        Hit h{-1, 0, 0, 0, 0};
      };
      std::map<int, V> vote[2], any[2];
      double wd[2] = {0, 0}, wa[2] = {0, 0};
      std::vector<Hit> in, out;
      std::vector<std::pair<double, std::array<Hit, 2>>> full;
      const Hit none{-1, 0, 0, 0, 0};
      for (int h : hs)
        for (auto& t : map_.segments[h / 2].tags) {
          const Curve& k = curves_[t.k];
          double m = (t.t0 + t.t1) / 2;
          gp_Pnt P = curvePoint(k, m);
          Vec2 d = curveDirection(t.k, m);
          double n = std::hypot(d[0], d[1]);
          if (n < 1e-300) continue;
          if ((t.t1 > t.t0) == bool(h & 1)) n = -n;
          double nx = -d[1] / n, ny = d[0] / n;
          const double eta = std::clamp(room(h) * .3, 1e-2 * options_.snap, 2e-6);
          hits(P.X() + nx * eta, P.Y() + ny * eta, in, contexts_[th]);
          hits(P.X() - nx * eta, P.Y() - ny * eta, out, contexts_[th]);
          if (!sane(in)) hitsAll(P.X() + nx * eta, P.Y() + ny * eta, in, contexts_[th]);
          if (!sane(out)) hitsAll(P.X() - nx * eta, P.Y() - ny * eta, out, contexts_[th]);
          if (!sane(in) || !sane(out)) continue;
          for (int s = 0; s < 2; s++) {
            const Hit *a = visibleHit(in, s), *b = visibleHit(out, s);
            int fa = a ? a->face : -1, fb = b ? b->face : -1;
            bool differ = fa != fb;
            if (!differ && a)
              differ = faces_[fa].s->Value(a->u, a->v).Distance(faces_[fb].s->Value(b->u, b->v)) >
                       5 * reach(faces_[fa], *a, 2 * eta) + options_.zeps;
            auto add = [&](V& v) {
              v.w += len(h);
              if (!v.h.sgn && a) v.h = *a;
              if (!a) v.h = none;
            };
            add(any[s][fa]);
            wa[s] += len(h);
            if (differ) {
              add(vote[s][fa]);
              wd[s] += len(h);
            }
          }
        }
      for (int s = 0; s < 2; s++)
        if (wd[s] < .2 * wa[s]) vote[s] = any[s];  // hardly any visible border: go by all of them
      New N;
      N.has = covered_[f];
      N.h[0] = visible_[0][f];
      N.h[1] = visible_[1][f];
      for (int s = 0; s < 2; s++) {
        double bw = 0;
        int bf = -2;
        for (auto& v : vote[s])
          if (v.second.w > bw) {
            bw = v.second.w;
            bf = v.first;
          }
        if (bf == -2 || bf == visible_[s][f].face) continue;
        N.set = true;
        N.h[s] = bf < 0 ? none : vote[s][bf].h;
      }
      if (!N.set) return;
      bool n0 = N.h[0].face < 0, n1 = N.h[1].face < 0;
      if (n0 != n1) {
        if (!covered_[f]) {
          if (vote[0].empty() || vote[1].empty()) {
            N.set = false;
          }
        }
        if (n0 != n1) N.set = false;
      }
      N.has = !n0;
      nw[i] = N;
    });
    int moved = 0;
    for (size_t i = 0; i < thin.size(); i++)
      if (nw[i].set) {
        moved++;
        covered_[thin[i]] = nw[i].has;
        visible_[0][thin[i]] = nw[i].h[0];
        visible_[1][thin[i]] = nw[i].h[1];
      }
  }
  // Everything about a border is the same along a stretch of one curve between the same two
  // regions, as long as nothing else ends on it: decide it once, from a few of its segments, and
  // give it to all of them.
  void findBorders() {
    int ne = (int)map_.segments.size();
    for (int s = 0; s < 2; s++) {
      border_[s].assign(ne, 0);
      kinds_[s].assign(ne, 0);
      owners_[s].assign(ne, {});
      heights_[s].assign(ne, {0, 0});
    }
    struct Key {
      std::array<int, 5> k;
      int e;
    };
    std::vector<Key> ks(ne);
    auto fwd = [&](int e, int& lead) {
      const Tag* b = nullptr;
      for (auto& t : map_.segments[e].tags)
        if (!b || t.k < b->k) b = &t;
      lead = b->k;
      return b->t1 > b->t0;
    };
    parallel(ne, options_.threads, [&](size_t e, int) {
      int l;
      bool w = fwd((int)e, l);
      int f = map_.region[2 * e], g = map_.region[2 * e + 1];
      if (!w) std::swap(f, g);
      int k2 = -1, k3 = 0;
      for (auto& t : map_.segments[e].tags)
        if (t.k != l && (k2 < 0 || t.k < k2)) k2 = t.k;
      for (auto& t : map_.segments[e].tags)
        if (t.k != l && t.k != k2) k3 += t.k + 1;
      ks[e] = {{l, k2, k3, f, g}, (int)e};
    });
    std::sort(ks.begin(), ks.end(),
              [](const Key& x, const Key& y) { return std::tie(x.k, x.e) < std::tie(y.k, y.e); });
    std::vector<int> st;
    auto place = [&](const Key& q) {
      for (auto& t : map_.segments[q.e].tags)
        if (t.k == q.k[0]) return (t.t0 + t.t1) / 2;
      return 0.;
    };
    for (int i = 0; i < ne;) {
      int j = i;
      while (j < ne && ks[j].k == ks[i].k) j++;
      std::vector<std::pair<double, Key>> run;
      for (int x = i; x < j; x++) run.push_back({place(ks[x]), ks[x]});
      std::sort(run.begin(), run.end(), [](auto& x, auto& y) {
        return x.first != y.first ? x.first < y.first : x.second.e < y.second.e;
      });
      for (int x = i; x < j; x++) {
        ks[x] = run[x - i].second;
        bool on = x > i;
        if (on) {
          const Segment &p = map_.segments[ks[x - 1].e], &q = map_.segments[ks[x].e];
          const int v = p.a == q.a || p.a == q.b ? p.a : p.b == q.a || p.b == q.b ? p.b : -1;
          on = v >= 0 && map_.out[v].size() == 2;
        }
        if (!on) st.push_back(x);
      }
      i = j;
    }
    st.push_back(ne);
    std::vector<double> nd(st.size(), 0.);
    parallel(st.size() - 1, options_.threads, [&](size_t gi, int th) {
      int i0 = st[gi], i1 = st[gi + 1];
      std::vector<std::pair<double, int>> by;
      int e0 = ks[i0].e, f = map_.region[2 * e0], g = map_.region[2 * e0 + 1];
      if (!covered_[f] && !covered_[g]) return;
      int lk;
      for (int i = i0; i < i1; i++) by.push_back({place(ks[i]), ks[i].e});
      std::vector<int> pick;
      {  // decide where both sides have the most room: towards a tapering end the regions get
         // thinner than the chords stray
        int n = (int)by.size(), be = by[n / 2].second;
        double br = -1;
        std::vector<int> cand;
        for (int j = 1; j <= 9; j++) cand.push_back(by[std::min(n - 1, n * j / 10)].second);
        for (int e : cand) {
          double l = covered_[map_.region[2 * e]] ? room(2 * e) : 1,
                 r = covered_[map_.region[2 * e + 1]] ? room(2 * e + 1) : 1,
                 w = std::min({l, r, 1e-2});
          auto &p = map_.points[map_.segments[e].a], &q = map_.points[map_.segments[e].b];
          w += 1e-9 * std::hypot(p[0] - q[0], p[1] - q[1]) -
               1e-12 * std::abs(e - cand[4]) / (1. + std::abs(e));
          if (w > br) {
            br = w;
            be = e;
          }
        }
        pick.push_back(be);
      }
      struct R {
        bool keep = false;
        int kind = 0;
        Side o[2];
        double z[2] = {0, 0};
      } res[2];  // sides relative to the lead curve's direction
      const int e = pick[0];
      const bool w = fwd(e, lk);
      const int side[2] = {map_.region[2 * e], map_.region[2 * e + 1]};
      const Tag* lead = &map_.segments[e].tags[0];
      for (auto& t : map_.segments[e].tags)
        if (t.k == lk) lead = &t;
      const double lm = (lead->t0 + lead->t1) / 2;
      gp_Pnt C = curvePoint(curves_[lk], lm);
      Vec2 d = curveDirection(lk, lm);
      double dn = std::hypot(d[0], d[1]);
      if (lead->t1 < lead->t0) dn = -dn;
      if (!(std::abs(dn) > 1e-300)) {
        auto &p = map_.points[map_.segments[e].a], &q = map_.points[map_.segments[e].b];
        d = {q[0] - p[0], q[1] - p[1]};
        dn = std::hypot(d[0], d[1]);
      }
      // the sheet seen on each side, followed to the curve itself
      struct Lim {
        bool ok = false;
        gp_Pnt P;
        gp_Pnt2d q;
      };
      Lim lim[2][2];
      bool sure[2][2] = {{false, false}, {false, false}};
      std::vector<Hit> hh;
      for (int i = 0; i < 2; i++)
        if (covered_[side[i]]) {
          double sign = i ? -1 : 1, nx = -d[1] / dn * sign, ny = d[0] / dn * sign,
                 rm = room(2 * e + i);
          for (int s = 0; s < 2; s++) {
            const Hit& l = labelOf(s, side[i]);
            const Surf& S = faces_[l.face];
            Lim& L_ = lim[s][i];
            for (double eta : steps(rm)) {
              if (L_.ok) break;
              layers(C.X() + nx * eta, C.Y() + ny * eta, hh, contexts_[th]);
              const Hit* b = visibleHit(hh, s);
              if (!b || b->face != l.face || !same(S, l, *b)) continue;
              L_.ok = follow(S, *b, C.X(), C.Y(), eta, L_.q, L_.P);
            }
            sure[s][i] = L_.ok;
            if (!L_.ok) {
              L_.ok = liftBy(e, i == 0, l, s, C.X(), C.Y(), L_.q, L_.P, contexts_[th]);
              if (!L_.ok) {
                L_.P = gp_Pnt(C.X(), C.Y(), l.z);
                L_.q = {l.u, l.v};
              }
            }
          }
        }
      for (int s = 0; s < 2; s++) {
        auto& r = res[s];
        for (int i = 0; i < 2; i++)
          if (covered_[side[i]]) {
            const Hit& l = labelOf(s, side[i]);
            double best = 1e300;
            Side o_;
            o_.face = l.face;
            for (auto& t : map_.segments[e].tags) {
              const Curve& k = curves_[t.k];
              // of two curves that run together in the map, the middles need not lie together
              double m = (t.t0 + t.t1) / 2;
              if (t.k != lk)
                m = std::clamp(closest(t.k, m, {C.X(), C.Y()}), std::min(t.t0, t.t1),
                               std::max(t.t0, t.t1));
              gp_Pnt P = curvePoint(k, m);
              for (size_t j = 0; j < k.s.size(); j++) {
                if (k.s[j].face != l.face || k.s[j].sgn != (s ? 1 : -1)) continue;
                double dd = P.Distance(lim[s][i].P), tol = 2e-4;
                if (!k.type) {
                  // An edge lies on its faces no closer than the kernel says. Where a face is
                  // nearly upright that is much more in height.
                  const double off = BRep_Tool::Tolerance(edges_[k.edge].e);
                  const gp_Pnt2d q = k.s[j].pc->Value(m);
                  const double z = std::abs(faces_[l.face].normalZ(q.X(), q.Y()));
                  tol += 3 * off + std::min(5e-3, 1.5 * off / std::max(z, 1e-7));
                }
                if (dd >= tol &&
                    upright(faces_[l.face], lim[s][i].q, curveUv(k, (int)j, m), C.X(), C.Y()))
                  dd = .5 * tol;
                bool match = (sheetIsLeft(k, (int)j, m) == (t.t1 > t.t0)) == (i == 0);
                if (!match) dd += .5 * tol;  // a seam has the same face on both sides
                if (dd < tol && dd < best) {
                  best = dd;
                  o_.k = t.k;
                  o_.ks = (int)j;
                }
              }
            }
            r.o[(i == 0) != w] = o_;
            r.z[(i == 0) != w] = lim[s][i].P.Z();
          }
        if (!covered_[side[0]] || !covered_[side[1]]) {
          r.keep = true;
          r.kind = 2;
          continue;
        }
        const Hit &a = labelOf(s, side[0]), &b = labelOf(s, side[1]);
        if (a.face != b.face && !(sure[s][0] && sure[s][1])) {
          Side x = own(e, true, a, s), y = own(e, false, b, s);
          if (x.k >= 0 && x.k == y.k) {
            r.keep = true;
            r.kind = 0;
            r.o[!w] = x;
            r.o[w] = y;
            continue;
          }
        }
        double dz = lim[s][0].P.Distance(lim[s][1].P);
        if (a.face == b.face && r.o[0].k < 0 && r.o[1].k < 0)
          continue;  // one face breaks off only where it ends
        if (a.face == b.face && dz < options_.zeps &&
            lim[s][0].q.Distance(lim[s][1].q) <
                .05 * std::max(faces_[a.face].u1 - faces_[a.face].u0,
                               faces_[a.face].v1 - faces_[a.face].v0))
          continue;
        r.keep = true;
        r.kind = dz < options_.zeps && r.o[0].k >= 0 && r.o[0].k == r.o[1].k ? 0 : 1;
      }  // two borders that merely touch here may drift apart further on
      if (covered_[side[0]] && covered_[side[1]])
        nd[gi] = std::max(
            {nd[gi], lim[0][1].P.Z() - lim[1][0].P.Z(), lim[0][0].P.Z() - lim[1][1].P.Z()});
      for (int i = i0; i < i1; i++) {
        int e = ks[i].e;
        bool w = fwd(e, lk);
        for (int s = 0; s < 2; s++)
          if (res[s].keep) {
            border_[s][e] = 1;
            kinds_[s][e] = (signed char)res[s].kind;
            owners_[s][e] = {res[s].o[!w], res[s].o[w]};
            heights_[s][e] = {(float)res[s].z[!w], (float)res[s].z[w]};
          }
      }
    });
    for (double d : nd) needed_ = std::max(needed_, d);
    for (auto& h : layersIn_) {
      int in = 0;
      for (size_t i = 0; i + 1 < h.size(); i++) {
        in -= h[i].sgn;
        if (in <= 0 && h[i + 1].sgn < 0) needed_ = std::max(needed_, h[i + 1].z - h[i].z);
      }
    }
    for (int s = 0; s < 2; s++) {
      auto& r = regionOf_[s];
      r.resize(map_.loops.size());
      std::iota(r.begin(), r.end(), 0);
      std::function<int(int)> fd = [&](int x) {
        while (r[x] != x) x = r[x] = r[r[x]];
        return x;
      };
      for (int e = 0; e < ne; e++)
        if (!border_[s][e]) {
          int a = fd(map_.region[2 * e]), b = fd(map_.region[2 * e + 1]);
          if (a != b) r[std::max(a, b)] = std::min(a, b);
        }
      for (size_t i = 0; i < r.size(); i++) r[i] = fd((int)i);
    }
  }
  using Signature = std::array<int, 12>;
  Signature signature(int e, int s) const {
    int f = map_.region[2 * e], g = map_.region[2 * e + 1];
    int c = kinds_[s][e];
    Signature r;
    r.fill(-1);
    r[0] = c;
    auto put = [&](int i, const Side& x) {
      r[i] = x.face;
      r[i + 1] = x.k;
      r[i + 2] = x.ks;
    };
    if (c == 2) {
      bool l = covered_[f];
      Side a = owners_[0][e][!l], u = owners_[1][e][!l];
      put(l ? 1 : 4, a);
      put(7, u);
      r[10] = a.k >= 0 ? a.k : u.k;
      r[11] = l;
    } else {
      Side a = owners_[s][e][0], b = owners_[s][e][1];
      a.face = labelOf(s, f).face;
      b.face = labelOf(s, g).face;
      put(1, a);
      put(4, b);
      if (c == 0)
        r[10] = a.k >= 0 ? a.k : b.k;
      else {
        bool ax = s ? borderHeight(e, s, 0) > borderHeight(e, s, 1)
                    : borderHeight(e, s, 0) < borderHeight(e, s, 1);
        r[11] = ax;
        r[10] = ax ? (a.k >= 0 ? a.k : b.k) : (b.k >= 0 ? b.k : a.k);
      }
    }
    if (r[10] < 0) r[10] = map_.segments[e].tags[0].k;
    return r;
  }
  static Signature flip(Signature r) {
    std::swap_ranges(r.begin() + 1, r.begin() + 4, r.begin() + 4);
    if (r[0] == 2 || r[0] == 1) r[11] = !r[11];
    return r;
  }

  void makeChains() {
    int ne = (int)map_.segments.size(), nv = (int)map_.points.size();
    std::vector<Signature> sign[2];
    for (int s = 0; s < 2; s++) sign[s].resize(ne);
    parallel(ne, options_.threads, [&](size_t e, int) {
      for (int s = 0; s < 2; s++)
        if (border_[s][e]) {
          sign[s][e] = signature((int)e, s);
        }
    });
    std::vector<char> brk[2];
    for (int s = 0; s < 2; s++) {
      brk[s].assign(nv, 0);
      for (int v = 0; v < nv; v++) {
        int k[2], n = 0;
        for (int h : map_.out[v])
          if (border_[s][h / 2]) {
            if (n < 2) k[n] = h;
            n++;
          }
        if (n == 0) continue;
        if (n != 2) {
          brk[s][v] = 1;
          continue;
        }
        Signature a = sign[s][k[0] / 2], b = sign[s][k[1] / 2];
        if (!(k[0] & 1)) a = flip(a);
        if (k[1] & 1) b = flip(b);  // a arrives at v, b leaves v
        if (a != b) {
          brk[s][v] = 1;
          continue;
        }
        double t0 = tagParam(k[0] / 2, a[10], map_.head(k[0])), t1 = tagParam(k[0] / 2, a[10], v),
               t2 = tagParam(k[1] / 2, a[10], v), t3 = tagParam(k[1] / 2, a[10], map_.head(k[1]));
        double r = curves_[a[10]].tb - curves_[a[10]].ta;
        if (std::abs(t1 - t2) > 1e-3 * r || (t1 - t0) * (t3 - t2) <= 0) brk[s][v] = 1;
      }
    }
    for (int v = 0; v < nv; v++) {
      bool out = false;
      for (int h : map_.out[v]) out |= kinds_[0][h / 2] == 2 && border_[0][h / 2];
      if (out && (brk[0][v] || brk[1][v])) brk[0][v] = brk[1][v] = 1;
    }
    for (int s = 0; s < 2; s++) {
      std::vector<char> used(ne, 0);
      auto run = [&](int h0) {
        Chain c;
        c.s = s;
        c.kind = kinds_[s][h0 / 2];
        int h = h0;
        for (;;) {
          used[h / 2] = 1;
          c.h.push_back(h);
          int v = map_.head(h);
          if (brk[s][v]) break;
          int nx = -1;
          for (int g : map_.out[v])
            if (border_[s][g / 2] && !used[g / 2]) {
              nx = g;
              break;
            }
          if (nx < 0) break;
          h = nx;
        }
        Signature g = sign[s][h0 / 2];
        if (h0 & 1) g = flip(g);
        c.curve = g[10];
        c.va = map_.tail(c.h[0]);
        c.vb = map_.head(c.h.back());
        c.ta = tagParam(c.h[0] / 2, c.curve, c.va);
        c.tb = tagParam(c.h.back() / 2, c.curve, c.vb);
        if (c.ta > c.tb) {
          std::reverse(c.h.begin(), c.h.end());
          for (int& x : c.h) x ^= 1;
          std::swap(c.va, c.vb);
          std::swap(c.ta, c.tb);
          g = flip(g);
        }
        c.insideLeft = g[11] == 1;
        int fl = map_.region[c.h[c.h.size() / 2]], fr = map_.region[c.h[c.h.size() / 2] ^ 1];
        for (int m = 0; m < 2; m++)
          if (c.kind == 2 || m == s) {
            c.e[m][0].reg = regionOf_[m][fl];
            c.e[m][1].reg = regionOf_[m][fr];
            c.e[m][0].h = labelOf(m, fl);
            c.e[m][1].h = labelOf(m, fr);
          }
        if (c.kind == 2) {
          c.e[0][!c.insideLeft].o = c.insideLeft ? Side{g[1], g[2], g[3]} : Side{g[4], g[5], g[6]};
          c.e[1][!c.insideLeft].o = {g[7], g[8], g[9]};
        } else {
          c.e[s][0].o = {g[1], g[2], g[3]};
          c.e[s][1].o = {g[4], g[5], g[6]};
        }
        chains_.push_back(c);
      };
      for (int v = 0; v < nv; v++)
        if (brk[s][v])
          for (int h : map_.out[v])
            if (border_[s][h / 2] && !used[h / 2] && !(s == 1 && kinds_[1][h / 2] == 2)) run(h);
      for (int e = 0; e < ne; e++)
        if (border_[s][e] && !used[e] && !(s == 1 && kinds_[1][e] == 2)) {
          int v = map_.segments[e].a;
          brk[s][v] = 1;
          if (kinds_[s][e] == 2) brk[1][v] = 1;
          run(2 * e);
        }
    }
  }

  // half chains 2c (leaving va) and 2c+1 (leaving vb), counter-clockwise round every node of each
  // map
  std::map<int, std::vector<int>> around_[2];
  void rotations() {
    for (int m = 0; m < 2; m++) {
      std::vector<int> st(2 * map_.segments.size(), -1);
      for (size_t i = 0; i < chains_.size(); i++)
        if (side(i, m)) {
          st[chains_[i].h[0]] = 2 * (int)i;
          st[chains_[i].h.back() ^ 1] = 2 * (int)i + 1;
        }
      std::set<int> vs;
      for (size_t i = 0; i < chains_.size(); i++)
        if (side(i, m)) {
          vs.insert(chains_[i].va);
          vs.insert(chains_[i].vb);
        }
      for (int v : vs)
        for (int h : map_.out[v])
          if (st[h] >= 0) around_[m][v].push_back(st[h]);
    }
  }
  int from(int q) const { return q & 1 ? chains_[q / 2].vb : chains_[q / 2].va; }
  int to(int q) const { return from(q ^ 1); }
  double paramAt(int q, int k) const {
    const Chain& c = chains_[q / 2];
    bool e = q & 1;
    if (k == c.curve) return e ? c.tb : c.ta;
    int h = e ? c.h.back() : c.h[0], v = e ? map_.head(h) : map_.tail(h);
    return tagParam(h / 2, k, v);
  }  // parameter of curve k where half chain q starts
  const End& leftEnd(int q, int m) const { return chains_[q / 2].e[m][q & 1]; }
  const End& rightEnd(int q, int m) const { return chains_[q / 2].e[m][!(q & 1)]; }
  Side ownOf(int k, const Hit& h, int m) const {
    Side r;
    r.face = h.face;
    for (size_t j = 0; j < curves_[k].s.size(); j++)
      if (curves_[k].s[j].face == h.face && curves_[k].s[j].sgn == (m ? 1 : -1)) {
        r.k = k;
        r.ks = (int)j;
      }
    return r;
  }
  std::vector<int> mergedInto_;
  int nodeOf(int v) {
    while (mergedInto_[v] != v) v = mergedInto_[v] = mergedInto_[mergedInto_[v]];
    return v;
  }
  std::vector<char> dead_;
  void kill(size_t i) {
    dead_[i] = 1;
    int a = nodeOf(chains_[i].va), b = nodeOf(chains_[i].vb);
    if (a != b) mergedInto_[std::max(a, b)] = std::min(a, b);
  }
  // Two curves that leave one point tangent to each other ran as one from V to the junction V'.
  // Take them apart again: each gets its own copy of the common stretch, and whatever met the
  // stretch stays on its own side of it.
  void splitJunctions() {
    mergedInto_.resize(map_.points.size());
    std::iota(mergedInto_.begin(), mergedInto_.end(), 0);
    dead_.assign(chains_.size(), 0);
    rotations();
    std::vector<int> ord(junctions_.size());
    std::iota(ord.begin(), ord.end(), 0);
    auto he = [&](const Junction& z) { return z.hend ? curves_[z.host].tb : curves_[z.host].ta; };
    auto ge = [&](const Junction& z) { return z.gend ? curves_[z.guest].tb : curves_[z.guest].ta; };
    std::stable_sort(ord.begin(), ord.end(), [&](int x, int y) {
      return std::abs(junctions_[x].th - he(junctions_[x])) <
             std::abs(junctions_[y].th - he(junctions_[y]));
    });
    int done = 0, copies = 0, tips = 0, tees = 0;
    std::vector<std::array<int, 2>> zv(junctions_.size());
    movedBack_.assign(junctions_.size(), {0, 0});
    std::map<int, std::vector<int>> atv;
    for (size_t i = 0; i < junctions_.size(); i++) {
      zv[i] = {junctions_[i].v, junctions_[i].v};
      atv[junctions_[i].v].push_back((int)i);
    }
    for (int zi : ord)
      for (int m = 0; m < 2; m++) {
        Junction z = junctions_[zi];
        z.v = zv[zi][m];
        double HE = he(z), GE = ge(z);
        int V = z.hend ? v1[z.host] : v0[z.host];
        const int V_ = V;
        auto it = around_[m].find(z.v);
        if (it == around_[m].end()) continue;
        auto& R = it->second;
        int g = -1, o = -1, p = -1;
        for (int q : R) {
          double hs = paramAt(q, z.host), hf = paramAt(q ^ 1, z.host), gs = paramAt(q, z.guest);
          if (!std::isnan(hs) && !std::isnan(hf) && std::abs(hf - HE) < std::abs(hs - HE))
            p = q;
          else if (!std::isnan(hs) && !std::isnan(hf))
            o = q;
          else if (!std::isnan(gs))
            g = q;
        }

        if (g < 0) continue;
        if (p < 0) {
          // Hidden here, and only passing by: whatever is seen along these stretches is another
          // curve's.
          bool theirs = false;
          for (int q : {g, o})
            if (q >= 0)
              for (const End& e : chains_[q / 2].e[m])
                theirs |= e.o.k == z.guest || e.o.k == z.host;
          if (!theirs) continue;
          if (R.size() == 1 && around_[m].count(V) && around_[m][V].size() == 1 &&
              chains_[g / 2].kind != 2) {
            setStart(g, V, GE, z.guest);
            around_[m].erase(z.v);
            around_[m][V].push_back(g);
            done++;
            movedBack_[zi][m] = 1;
            tips++;
            continue;
          }
          if ((int)R.size() == 1 + (o >= 0) && !around_[m].count(V) &&
              (o < 0 || (chains_[o / 2].kind != 2)) && chains_[g / 2].kind != 2) {
            auto r = R;
            setStart(g, V, GE, z.guest);
            if (o >= 0) setStart(o, V, HE, z.host);
            around_[m].erase(z.v);
            around_[m][V] = r;
            done++;
            movedBack_[zi][m] = 1;
            tips++;
            continue;
          }
          {  // the stretch back to the common point is not visible, but it is too short to matter:
             // go on from the common point itself
            auto j = around_[m].find(V);
            Vec2 jv = map_.points[z.v], vv = map_.points[V];
            bool out = false;
            for (int q : R) out |= chains_[q / 2].kind == 2;
            if (j != around_[m].end())
              for (int q : j->second) out |= chains_[q / 2].kind == 2;
            if (j != around_[m].end() && !out && (int)R.size() == 1 + (o >= 0) &&
                std::hypot(jv[0] - vv[0], jv[1] - vv[1]) < 2e-3) {
              auto ang = [&](int q) {
                const Chain& c = chains_[q / 2];
                int h = q & 1 ? c.h.back() ^ 1 : c.h[0];
                auto &a = map_.points[map_.tail(h)], &b = map_.points[map_.head(h)];
                return std::atan2(b[1] - a[1], b[0] - a[0]);
              };
              const double back = std::atan2(vv[1] - jv[1], vv[0] - jv[0]),
                           to_ = std::atan2(jv[1] - vv[1], jv[0] - vv[0]);
              auto after = [&](double a, double ref) {
                double d = a - ref;
                while (d <= 0) d += 2 * M_PI;
                while (d > 2 * M_PI) d -= 2 * M_PI;
                return d;
              };
              std::vector<int> r = R, l = j->second;
              std::sort(r.begin(), r.end(),
                        [&](int x, int y) { return after(ang(x), back) < after(ang(y), back); });
              std::sort(l.begin(), l.end(),
                        [&](int x, int y) { return after(ang(x), to_) < after(ang(y), to_); });
              r.insert(r.end(), l.begin(), l.end());
              setStart(g, V, GE, z.guest);
              if (o >= 0) setStart(o, V, HE, z.host);
              around_[m].erase(z.v);
              around_[m][V] = r;
              done++;
              movedBack_[zi][m] = 1;
              tips++;
              continue;
            }
          }
          continue;
        }
        std::vector<int> path{p};
        bool ok = to(p) == V;
        while (!ok && path.size() < 60) {
          int v = to(path.back()), nx = -1;
          double cur = std::abs(paramAt(path.back() ^ 1, z.host) - HE);
          for (int q : around_[m][v])
            if (q != (path.back() ^ 1)) {
              double a = paramAt(q, z.host), b = paramAt(q ^ 1, z.host);
              if (!std::isnan(a) && !std::isnan(b) && std::abs(b - HE) < cur) nx = q;
            }
          if (nx < 0) break;
          path.push_back(nx);
          ok = to(nx) == V;
        }
        int tee = -1;
        if (!ok) {
          int w = to(path.back());
          auto& r = around_[m][w];
          if (r.size() == 3 && w != z.v && o >= 0)
            tee = w;
          else {
            continue;
          }
        }
        // around V': p, (left side of the path) ..., o/g, ..., (right side)
        auto at = [&](const std::vector<int>& l, int q) {
          return (int)(std::find(l.begin(), l.end(), q) - l.begin());
        };
        int n = (int)R.size(), ip = at(R, p);
        std::vector<int> cyc;
        for (int i = 1; i < n; i++) cyc.push_back(R[(ip + i) % n]);
        int ig = at(cyc, g), io = o < 0 ? -1 : at(cyc, o);
        bool gl = o < 0 ? true : ig < io;  // guest on the left of the path
        if (o >= 0 && std::abs(ig - io) != 1) {
          continue;
        }
        int lf = gl ? g : o, rf = gl ? o : g;
        int il = gl ? ig : io, ir = o < 0 ? ig : (gl ? io : ig);
        if (o < 0) {
          lf = rf = g;
          il = ir = ig;
        }
        bool outer = false;
        for (int q : path) outer |= chains_[q / 2].kind == 2;
        if (outer)
          for (int q : path)
            if (chains_[q / 2].kind != 2) outer = false;
        bool mixed = false;
        for (int q : path) mixed |= (chains_[q / 2].kind == 2) != outer;
        if (mixed) {
          continue;
        }
        int m2 = 1 - m;
        bool outLeft =
            outer && !((p & 1) ? !chains_[p / 2].insideLeft
                               : chains_[p / 2].insideLeft);  // outside lies left of the path
        // the copy on the outside is the outline of both maps
        struct Station {
          int v;
          std::vector<int> a[2];
        };
        std::vector<Station> L, Rr;  // stations with something attached, from V' towards V
        auto split = [&](const std::vector<int>& l, int in, int out, std::vector<int>& lft_,
                         std::vector<int>& rgt_) {
          int k = (int)l.size(), i0 = at(l, out);
          bool left = true;
          for (int i = 1; i < k; i++) {
            int q = l[(i0 + i) % k];
            if (q == in) {
              left = false;
              continue;
            }
            (left ? lft_ : rgt_).push_back(q);
          }
        };
        for (size_t i = 0; i + 1 < path.size() + 0; i++) {
          int v = to(path[i]);
          Station a{v, {}}, b{v, {}};
          split(around_[m][v], path[i] ^ 1, path[i + 1], a.a[m], b.a[m]);
          if (outer) {
            std::vector<int> x, y;
            auto j = around_[m2].find(v);
            if (j != around_[m2].end()) {
              split(j->second, path[i] ^ 1, path[i + 1], x, y);
              (outLeft ? a : b).a[m2] = outLeft ? y : x;
              if (!(outLeft ? x : y).empty()) {
              }
            }
          }
          L.push_back(a);
          Rr.push_back(b);
        }
        Station l0{z.v, {}}, r0{z.v, {}};
        for (int i = 0; i < il; i++) l0.a[m].push_back(cyc[i]);
        for (int i = ir + 1; i < (int)cyc.size(); i++) r0.a[m].push_back(cyc[i]);
        if (outer) {
          auto j = around_[m2].find(z.v);
          if (j != around_[m2].end()) {
            auto& l = j->second;
            int k = (int)l.size(), i0 = at(l, p);
            int far = outLeft ? lf : rf;
            bool hasFar = std::find(l.begin(), l.end(), far) != l.end();
            if (!hasFar) {
              continue;
            }
            std::vector<int> x, y;
            bool left = true;
            for (int i = 1; i < k; i++) {
              int q = l[(i0 + i) % k];
              if (q == far) {
                left = false;
                continue;
              }
              (left ? x : y).push_back(q);
            }
            (outLeft ? l0 : r0).a[m2] = outLeft ? y : x;
          }
        }
        End sl[2];
        bool sliver = o >= 0;
        if (sliver) {
          sl[m] = gl ? leftEnd(g, m) : rightEnd(g, m);
        }
        int teeV[2] = {-1, -1}, teeSide = 0;
        std::vector<int> first[2];  // half chains that now leave V in the path's place, per map:
                                    // left copy then right copy
        auto copy = [&](bool left, int f, std::vector<Station> S, const Station& s0) {
          int V = teeV[0] >= 0 ? teeV[teeSide] : V_;
          int k = f == g ? z.guest : z.host;
          double kend = f == g ? GE : HE;
          bool isOut = outer && left == outLeft;
          S.insert(S.begin(), s0);  // station i sits before path[i]
          int cur =
              f;  // half chain whose start still has to be placed; it leaves towards the far side
          for (size_t i = 0; i < S.size(); i++) {
            bool any = !S[i].a[0].empty() || !S[i].a[1].empty();
            if (!any) continue;
            int nv = (int)map_.points.size();
            Vec2 q0 = map_.points[S[i].v];
            double t = k == z.host ? (i == 0 ? z.th : paramAt(path[i], z.host))
                                   : closest(k, GE + (closestGuess(k, GE, q0) - GE), q0);
            Vec2 xy = curveXy(k, t);
            map_.points.push_back(xy);
            map_.out.emplace_back();
            mergedInto_.push_back(nv);
            setStart(cur, nv, t, k);
            Chain c;
            const Chain& pc = chains_[path[i] / 2];
            bool rv = path[i] & 1;
            c = pc;
            c.curve = k;
            c.kind = isOut ? 2 : c.kind;
            c.s = m;  // new piece runs like path[i]; c direction = increasing parameter
            double t1 = kend;
            bool fwd = t1 > t;
            bool flipd = rv == fwd;
            if (flipd) {
              for (int mm = 0; mm < 2; mm++) std::swap(c.e[mm][0], c.e[mm][1]);
              std::reverse(c.h.begin(), c.h.end());
              for (int& x : c.h) x ^= 1;
              c.insideLeft = !c.insideLeft;
            }
            c.va = fwd ? nv : V;
            c.vb = fwd ? V : nv;
            c.ta = std::min(t, t1);
            c.tb = std::max(t, t1);
            if (sliver) {
              int sd = (left ? 1 : 0) ^ (fwd ? 0 : 1);
              c.e[m][sd] = sl[m];
              c.e[m][sd].o = ownOf(k, sl[m].h, m);
            }
            // class of the copy: an outline stays one; the inner copy is what the far chain is
            if (!isOut) {
              c.kind = chains_[f / 2].kind == 2 ? 1 : chains_[f / 2].kind;
              if (c.kind == 2) c.kind = 1;
              if (c.kind == 1) {
                bool lowLeft = m ? c.e[m][0].h.z > c.e[m][1].h.z : c.e[m][0].h.z < c.e[m][1].h.z;
                if (chains_[f / 2].kind == 1) {
                  bool a = chains_[f / 2].insideLeft;
                  bool fdir = !(f & 1); /* f leaves V' away from V: opposite to the piece */
                  bool pieceDirFwd = fwd;
                  c.insideLeft = (fdir != pieceDirFwd) ? a : !a;
                } else
                  c.insideLeft = lowLeft;
              }
            }
            int ci = (int)chains_.size();
            chains_.push_back(c);
            dead_.push_back(0);
            int out = 2 * ci + (fwd ? 0 : 1);
            copies++;
            for (int mm = 0; mm < 2; mm++)
              if (mm == m || isOut) {
                std::vector<int> r;
                r.push_back(out);
                if ((mm == m) ==
                    left) {  // in the other map the attached curves lie inside, across the outline
                  r.insert(r.end(), S[i].a[mm].begin(), S[i].a[mm].end());
                  r.push_back(cur);
                } else {
                  r.push_back(cur);
                  r.insert(r.end(), S[i].a[mm].begin(), S[i].a[mm].end());
                }
                around_[mm][nv] = r;
                for (int q : S[i].a[mm]) {
                  Chain& w = chains_[q / 2];
                  ((q & 1) ? w.vb : w.va) = nv;
                  for (int y : atv[S[i].v])
                    if (y != zi && zv[y][mm] == S[i].v && junctions_[y].host == z.host &&
                        junctions_[y].hend == z.hend && w.curve == junctions_[y].guest) {
                      zv[y][mm] = nv;
                      atv[nv].push_back(y);
                    }
                }
              }
            cur = out ^ 1;
            cur ^= 1;
            cur = out;  // the next station lies between here and V
            // the piece now ends at V; a later station shortens it
            cur = out ^ 1;
          }
          // cur leaves V (or is the far chain itself) towards the far side
          if (cur == f) {
            setStart(f, V, kend, k);
          }
          first[m].push_back(cur);
          if (isOut) first[m2] = {cur};
        };
        if (o < 0) {
          std::vector<Station> X = L;
          for (size_t i = 0; i < X.size(); i++)
            for (int mm = 0; mm < 2; mm++)
              if (!Rr[i].a[mm].empty()) X[i].a[mm].clear();
          bool both = false;
          for (size_t i = 0; i < L.size(); i++)
            both |= !L[i].a[m].empty() || !Rr[i].a[m].empty() || !L[i].a[m2].empty() ||
                    !Rr[i].a[m2].empty();
          both |= !l0.a[m].empty() || !r0.a[m].empty() || !l0.a[m2].empty() || !r0.a[m2].empty();
          if (both) {
            continue;
          }
          copy(outLeft || !outer, g, L, l0);
        } else {
          if (tee >= 0) {  // the common stretch ends under a covering fold: each copy meets that
                           // fold at its own point
            auto r = around_[m][tee];
            int pe = path.back() ^ 1, i = at(r, pe), fr = r[(i + 1) % 3], fl = r[(i + 2) % 3];
            bool stayLeft = outer ? outLeft : true;
            int f0 = outer ? (outLeft ? fr : fl) : fl;
            if (chains_[f0 / 2].kind != 1) {
              continue;
            }
            tees++;
            int nv = (int)map_.points.size();
            double hT = paramAt(pe, z.host);
            Vec2 q0 = curveXy(z.host, hT);
            double gT = closest(z.guest, closestGuess(z.guest, GE, q0), q0), H0 = HE, G0 = GE;
            map_.points.push_back(q0);
            map_.out.emplace_back();
            mergedInto_.push_back(nv);
            HE = hT;
            GE = gT;
            int vl = stayLeft ? tee : nv, vr = stayLeft ? nv : tee;
            teeV[0] = vl;
            teeV[1] = vr;
            copy(true, lf, L, l0);
            int a = first[m].back();
            first[m].clear();
            teeSide = 1;
            copy(false, rf, Rr, r0);
            int b = first[m].back();
            teeSide = 0;
            HE = H0;
            GE = G0;
            Chain c = chains_[f0 / 2];
            c.ta = c.tb = paramAt(f0, c.curve);
            int st = f0 == fr ? vl : vr, en = f0 == fr ? vr : vl;
            if (f0 & 1) {
              c.vb = st;
              c.va = en;
            } else {
              c.va = st;
              c.vb = en;
            }
            {
              int sd = (f0 == fr) ^ (f0 & 1);
              End& e = c.e[m][sd];
              e = sl[m];
              e.o = ownOf(c.curve, sl[m].h, m);
              if (e.o.k >= 0 && c.e[m][!sd].o.k == e.o.k) e.o = Side{e.h.face, -1, -1};
            }
            chains_.push_back(c);
            dead_.push_back(0);
            int q = 2 * ((int)chains_.size() - 1) + (f0 & 1);
            int lq = f0 == fr ? q : q ^ 1;  // leaves the left point
            around_[m][vl] = {fl, a, lq};
            around_[m][vr] = {lq ^ 1, b, fr};
            for (int f : {fl, fr}) {
              Chain& x = chains_[f / 2];
              ((f & 1) ? x.vb : x.va) = f == fl ? vl : vr;
            }
            if (outer) {
              auto& r2 = around_[m2][tee];
              int j = at(r2, pe);
              if (j < (int)r2.size()) r2[j] = outLeft ? a : b;
            }
            for (size_t j = 0; j < path.size(); j++) {
              dead_[path[j] / 2] = 2;
              int v = from(path[j]);
              around_[m].erase(v);
              if (outer) around_[m2].erase(v);
            }
            done++;
            movedBack_[zi][m] = 1;
            continue;
          }
          copy(true, lf, L, l0);
          copy(false, rf, Rr, r0);
        }
        auto& rv = around_[m][V];
        int pe = path.back() ^ 1;
        int i = at(rv, pe);
        rv.erase(rv.begin() + i);
        rv.insert(rv.begin() + i, first[m].begin(), first[m].end());
        if (outer) {
          auto& r2 = around_[m2][V];
          int j = at(r2, pe);
          if (j < (int)r2.size()) {
            r2.erase(r2.begin() + j);
            r2.insert(r2.begin() + j, first[m2].begin(), first[m2].end());
          }
        }
        for (size_t k = 0; k < path.size(); k++) {
          dead_[path[k] / 2] = 2;
          int v = from(path[k]);
          around_[m].erase(v);
          if (outer) around_[m2].erase(v);
        }
        done++;
        movedBack_[zi][m] = 1;
        if (outer) movedBack_[zi][m2] = 1;
      }

    // a junction that had to stay keeps the guest where it really is
    for (size_t zi = 0; zi < junctions_.size(); zi++)
      for (int m = 0; m < 2; m++) {
        auto& z = junctions_[zi];
        auto it = around_[m].find(zv[zi][m]);
        if (it == around_[m].end()) continue;
        for (int q : it->second) {
          Chain& c = chains_[q / 2];
          if (c.curve == z.guest) {
            double& t = q & 1 ? c.tb : c.ta;
            if (t == (z.gend ? curves_[z.guest].tb : curves_[z.guest].ta)) t = z.triangleGrid_;
          }
        }
      }
  }
  std::vector<std::array<char, 2>>
      movedBack_;  // per junction and map: moved back to the curves' common end
  void setStart(int q, int v, double t, int k) {
    Chain& c = chains_[q / 2];
    if (q & 1) {
      c.vb = v;
      if (c.curve == k) c.tb = t;
    } else {
      c.va = v;
      if (c.curve == k) c.ta = t;
    }
  }
  double closestGuess(int k, double t0, Vec2 p) const {
    const Curve& q = curves_[k];
    double b = 1e300, bt = t0;
    for (int i = 0; i <= 200; i++) {
      double w = i / 200., t = t0 + ((t0 == q.ta ? q.tb : q.ta) - t0) * w * w;
      Vec2 x = curveXy(k, t);
      double d = std::hypot(x[0] - p[0], x[1] - p[1]);
      if (d < b) {
        b = d;
        bt = t;
      }
      if (d > b * 4 + .1) break;
    }
    return bt;
  }
  int side(size_t c, int s) const { return chains_[c].kind == 2 || chains_[c].s == s; }
  // ---------- nodes ----------
  std::vector<Vec2> nodeXy_;
  void placeNodes() {
    std::set<std::array<int, 3>> stay;
    for (size_t i = 0; i < junctions_.size(); i++)
      for (int m = 0; m < 2; m++)
        if (!movedBack_[i][m])
          stay.insert({junctions_[i].guest, junctions_[i].gend,
                       m});  // such an end lies at the junction, not at the curve's own end
    nodeXy_ = map_.points;
    std::vector<std::vector<std::pair<int, int>>> in(map_.points.size());
    for (size_t i = 0; i < chains_.size(); i++)
      if (!dead_[i]) {
        in[nodeOf(chains_[i].va)].push_back({(int)i, 0});
        in[nodeOf(chains_[i].vb)].push_back({(int)i, 1});
      }
    std::vector<int> rt(map_.points.size());
    for (size_t i = 0; i < rt.size(); i++) rt[i] = nodeOf((int)i);
    parallel(map_.points.size(), options_.threads, [&](size_t v, int) {
      auto& L = in[v];
      if (L.empty()) return;
      std::vector<std::pair<int, double>> ks;
      bool end = false;
      Vec2 xy = map_.points[v];
      auto near = [&](Vec2 a, Vec2 b, double m) {
        return std::hypot(a[0] - b[0], a[1] - b[1]) <= m;
      };
      for (auto& q : L) {
        Chain& c = chains_[q.first];
        double& t = q.second ? c.tb : c.ta;
        const Curve& k = curves_[c.curve];
        int ev = rt[q.second ? v1[c.curve] : v0[c.curve]],
            ow = rt[q.second ? v0[c.curve] : v1[c.curve]];
        double e = q.second ? k.tb : k.ta, oe = q.second ? k.ta : k.tb;
        const bool st0 = stay.count({c.curve, q.second, c.s}),
                   st1 = stay.count({c.curve, !q.second, c.s});
        bool he = !st0 && ev == (int)v && std::abs(t - e) <= 0.5 * (k.tb - k.ta);
        if (!he && !st1 && ow == (int)v && std::abs(t - oe) <= 0.5 * (k.tb - k.ta)) {
          he = true;
          e = oe;
        }
        if (he) {
          t = e;
          if (!end) {
            end = true;
            xy = curveXy(c.curve, e);
          }
        }
        bool dup = false;
        for (auto& z : ks) dup |= z.first == c.curve;
        if (!dup) ks.push_back({c.curve, t});
      }
      if (!end) {
        if (ks.size() == 1)
          xy = curveXy(ks[0].first, ks[0].second);
        else {
          double bs = 0;
          int a = 0, b = 1;
          for (size_t i = 0; i < ks.size(); i++)
            for (size_t j = i + 1; j < ks.size(); j++) {
              Vec2 p = curveDirection(ks[i].first, ks[i].second),
                   q = curveDirection(ks[j].first, ks[j].second);
              double s = std::abs(p[0] * q[1] - p[1] * q[0]) /
                         std::max(1e-300, std::hypot(p[0], p[1]) * std::hypot(q[0], q[1]));
              if (s > bs) {
                bs = s;
                a = (int)i;
                b = (int)j;
              }
            }
          double s = ks[a].second, t = ks[b].second;
          bool ok = false;
          for (int i = 0; i < 30; i++) {
            Vec2 p = curveXy(ks[a].first, s), q = curveXy(ks[b].first, t),
                 dp = curveDirection(ks[a].first, s), dq = curveDirection(ks[b].first, t);
            double rx = q[0] - p[0], ry = q[1] - p[1];
            if (std::hypot(rx, ry) < 1e-11) {
              ok = true;
              break;
            }
            double det = dp[0] * -dq[1] + dp[1] * dq[0];
            if (std::abs(det) < 1e-300) break;
            s += (rx * -dq[1] + ry * dq[0]) / det;
            t += (dp[0] * ry - dp[1] * rx) / det;
            s = std::clamp(s, curves_[ks[a].first].ta, curves_[ks[a].first].tb);
            t = std::clamp(t, curves_[ks[b].first].ta, curves_[ks[b].first].tb);
          }
          Vec2 p = curveXy(ks[a].first, s);
          double most = 0, across = 0;
          for (int j : {a, b}) {
            Vec2 c = curveXy(ks[j].first, ks[j].second),
                 d = curveDirection(ks[j].first, ks[j].second);
            double n = std::max(1e-300, std::hypot(d[0], d[1])), rx = map_.points[v][0] - c[0],
                   ry = map_.points[v][1] - c[1];
            across += std::abs(rx * d[1] - ry * d[0]) / n;
            most +=
                4 * (std::abs(rx * d[1] - ry * d[0]) / n + options_.snap) / std::max(bs, 1e-12) +
                4 * std::abs(rx * d[0] + ry * d[1]) / n;
          }  // nearly parallel curves cross more than once: stay at this crossing
          most = std::min(most, 2e-2);
          if (bs < 1e-3 && across < 1e-7)
            most = 0;  // they run together here: any point of either will do
          xy = (ok || near(p, curveXy(ks[b].first, t), 1e-9)) && near(p, map_.points[v], most)
                   ? p
                   : curveXy(ks[a].first, ks[a].second);
        }
      }
      nodeXy_[v] = xy;
      for (auto& q : L) {
        Chain& c = chains_[q.first];
        double& t = q.second ? c.tb : c.ta;
        const Curve& k = curves_[c.curve];
        if (t == k.ta || t == k.tb) continue;
        t = closest(c.curve, t, xy);
      }
      for (size_t i = 0; i < L.size(); i++)
        for (size_t j = 0; j < i; j++) {
          Chain &a = chains_[L[j].first], &b = chains_[L[i].first];
          if (a.curve != b.curve) continue;
          double ta = L[j].second ? a.tb : a.ta, &tb = L[i].second ? b.tb : b.ta;
          const Curve& k = curves_[a.curve];
          if (std::abs(ta - tb) < 1e-2 * (k.tb - k.ta) &&
              near(curveXy(a.curve, ta), curveXy(a.curve, tb), 3e-5)) {
            tb = ta;
            break;
          }
        }
    });
  }
};

}  // namespace datum_occt::sweep
