// The curves of each chain in space and on its surfaces, and the walls over them.
// (Fourth step of sweep_volume.cpp, which describes the whole.)
#pragma once

#include <BSplCLib.hxx>
#include <ElSLib.hxx>
#include <Geom2d_TrimmedCurve.hxx>

#include "src/sweep_chains.h"

namespace datum_occt::sweep {

struct Fitter : ChainBuilder {
  // The spline of odd `degree` through the rows of `d`, one per place of `p`, as its poles in `d`.
  // `kn` and `mu` have room for its knots: two more than there are places, less the degree.
  static bool interp(const std::vector<double>& p, int dim, std::vector<double>& d,
                     TColStd_Array1OfReal& kn, TColStd_Array1OfInteger& mu, int degree = 3) {
    const int n = (int)p.size(), skip = (degree + 1) / 2;
    TColStd_Array1OfReal fk(1, n + degree + 1), pr(1, n);
    TColStd_Array1OfInteger co(1, n);
    co.Init(0);
    for (int i = 0; i < n; i++) pr(i + 1) = p[i];
    for (int i = 1; i <= degree + 1; i++) {
      fk(i) = p[0];
      fk(n + degree + 2 - i) = p[n - 1];
    }
    for (int i = skip; i <= n - 1 - skip; i++) fk(i + skip + 1) = p[i];
    int bad = 0;
    BSplCLib::Interpolate(degree, fk, pr, co, dim, d[0], bad);
    if (bad) return false;
    const int m = kn.Length();
    kn(1) = p[0];
    kn(m) = p[n - 1];
    mu.Init(1);
    mu(1) = mu(m) = degree + 1;
    for (int i = skip; i <= n - 1 - skip; i++) kn(i - skip + 2) = p[i];
    return true;
  }
  using Evaluator = std::function<bool(double, const Sample*, Sample&)>;
  // fit a cubic through exact points; byT keeps the principal parameter, otherwise 3D chord length
  // is used
  // wallAt: the parameter curve that must run straight on along its wall; finer: of the usual
  // distance
  Fitted fit(const Evaluator& ev, double ta, double tb, const std::vector<Handle(Geom_Surface)>& sf,
             bool byT, bool only2d, const Handle(Geom_Curve) & ref, double t0 = NAN,
             const bool* tips = nullptr, int wallAt = -1, double finer = 1) const {
    std::vector<Sample> s;
    const int n0 = 8;
    s.resize(n0 + 1);
    {
      Sample m;
      double tm = std::isnan(t0) ? (ta + tb) / 2 : t0;
      bool ok = ev(tm, nullptr, m);
      int i0 = (int)std::ceil((tm - ta) / (tb - ta) * n0);
      i0 = std::clamp(i0, 0, n0);
      const Sample* p = &m;
      // Into the ends in ever smaller steps: another sheet of the face may pass through the very
      // end, and a long step cannot tell the two apart.
      auto step = [&](int i) {
        const double t = i == n0 ? tb : ta + (tb - ta) * i / n0;
        if (i && i != n0) return ev(t, p, s[i]);
        Sample near = *p;
        for (int k = 0; k < 8 && near.t != t; k++) {
          Sample next;
          if (!ev(t + (near.t - t) / 4, &near, next)) break;
          near = next;
        }
        return ev(t, &near, s[i]);
      };
      for (int i = i0; i <= n0 && ok; i++) {
        ok = step(i);
        p = &s[i];
      }
      p = &m;
      for (int i = i0 - 1; i >= 0 && ok; i--) {
        ok = step(i);
        p = &s[i];
      }
      if (!ok) fail("a curve point could not be placed on a surface");
    }
    // beside a cusp the height of a point is a cube root of its place: leave a little room for the
    // curve itself to close it
    const double calm = .02;
    if (tips) {
      double all = s[0].P.Distance(s.back().P);
      double keep = std::min(calm, all * .2);
      std::vector<Sample> r;
      for (size_t i = 0; i < s.size(); i++) {
        bool e0 = i == 0, e1 = i + 1 == s.size();
        if (!e0 && !e1 &&
            ((tips[0] && s[i].P.Distance(s[0].P) < keep) ||
             (tips[1] && s[i].P.Distance(s.back().P) < keep)))
          continue;
        r.push_back(s[i]);
      }
      while (r.size() < 5) {
        size_t w = 0;
        double b = -1;
        for (size_t i = 0; i + 1 < r.size(); i++) {
          double d = r[i].P.Distance(r[i + 1].P);
          if ((tips[0] && i == 0) || (tips[1] && i + 2 == r.size())) d *= .3;
          if (d > b) {
            b = d;
            w = i;
          }
        }
        Sample m;
        const bool cusp = tips[0] && w == 0;
        const double t = (r[w].t + r[w + 1].t) / 2;
        if (!ev(t, &r[w + cusp], m) && !ev(t, &r[w + !cusp], m)) break;
        r.insert(r.begin() + w + 1, m);
      }
      s.swap(r);
    }
    size_t nq = s[0].q.size();
    Fitted g;
    g.a = s[0].P;
    g.b = s.back().P;
    g.qa = s[0].q;
    g.qb = s.back().q;
    {  // straight?
      gp_XYZ d = s.back().P.XYZ() - s[0].P.XYZ();
      double len = d.Modulus();
      bool line = len > 1e-9;
      for (auto& x : s) {
        if (!line) break;
        double w = byT ? (x.t - ta) / (tb - ta) : (x.P.XYZ() - s[0].P.XYZ()).Dot(d) / (len * len);
        if (!only2d && (s[0].P.XYZ() + d * w - x.P.XYZ()).Modulus() > 1e-8) line = false;
        for (size_t i = 0; i < nq && line; i++) {
          gp_XY e = s[0].q[i].XY() + (s.back().q[i].XY() - s[0].q[i].XY()) * w;
          if (sf[i]->Value(e.X(), e.Y()).Distance(x.P) > 1e-8) line = false;
        }
      }
      if (line) {
        double l = byT ? tb - ta : len;
        g.t0 = byT ? ta : 0;
        g.t1 = byT ? tb : len;
        if (!only2d)
          g.c = byT && !ref.IsNull() ? ref : Handle(Geom_Curve)(new Geom_Line(s[0].P, gp_Dir(d)));
        bool unit = true;
        for (size_t i = 0; i < nq; i++) {
          gp_XY e = s.back().q[i].XY() - s[0].q[i].XY();
          if (std::abs(e.Modulus() - l) > 1e-9 * std::max(1., l)) unit = false;
        }
        for (size_t i = 0; i < nq; i++) {
          gp_XY e = s.back().q[i].XY() - s[0].q[i].XY();
          if (unit) {
            gp_Dir2d dd(e);
            g.pc.push_back(new Geom2d_Line(gp_Pnt2d(s[0].q[i].XY() - dd.XY() * g.t0), dd));
          } else {
            TColgp_Array1OfPnt2d pl(1, 2);
            pl(1) = s[0].q[i];
            pl(2) = s.back().q[i];
            TColStd_Array1OfReal kn(1, 2);
            kn(1) = g.t0;
            kn(2) = g.t1;
            TColStd_Array1OfInteger mu(1, 2);
            mu.Init(2);
            g.pc.push_back(new Geom2d_BSplineCurve(pl, kn, mu, 1));
          }
        }
        return g;
      }
    }
    double tol = options_.fit * finer, best = 1e300;
    int dim = 3 + 2 * (int)nq;
    Fitted bg;
    for (int round = 0; round < 16; round++) {
      int n = (int)s.size();
      std::vector<double> p(n), d;
      if (byT)
        for (int i = 0; i < n; i++) p[i] = s[i].t;
      else {
        p[0] = 0;
        for (int i = 1; i < n; i++) p[i] = p[i - 1] + std::max(1e-9, s[i].P.Distance(s[i - 1].P));
      }
      d.reserve(n * dim);
      for (auto& x : s) {
        d.push_back(x.P.X());
        d.push_back(x.P.Y());
        d.push_back(x.P.Z());
        for (auto& q : x.q) {
          d.push_back(q.X());
          d.push_back(q.Y());
        }
      }
      TColStd_Array1OfReal kn(1, n - 2);
      TColStd_Array1OfInteger mu(1, n - 2);
      if (!interp(p, dim, d, kn, mu)) fail("a curve could not be interpolated");
      TColgp_Array1OfPnt p3(1, n);
      std::vector<Handle(Geom2d_Curve)> pc;
      for (int i = 0; i < n; i++) p3(i + 1) = gp_Pnt(d[i * dim], d[i * dim + 1], d[i * dim + 2]);
      for (size_t j = 0; j < nq; j++) {
        TColgp_Array1OfPnt2d p2(1, n);
        for (int i = 0; i < n; i++)
          p2(i + 1) = gp_Pnt2d(d[i * dim + 3 + 2 * j], d[i * dim + 4 + 2 * j]);
        pc.push_back(new Geom2d_BSplineCurve(p2, kn, mu, 3));
      }
      Handle(Geom_BSplineCurve) c = new Geom_BSplineCurve(p3, kn, mu, 3);
      std::vector<double> base(n, 0.);
      for (int i = 0; i < n; i++)
        for (size_t j = 0; j < nq; j++)
          base[i] = std::max(
              base[i],
              sf[j]
                  ->Value(s[i].q[j].X(), s[i].q[j].Y())
                  .Distance(s[i].P));  // the source's own edge tolerance cannot be fitted away
      // near a steep end the fit may swing past the wall's end line by a hair: a wire that crosses
      // itself
      auto swings = [&](int i) {
        if (wallAt < 0) return false;
        double x0 = s[i].q[wallAt].X(), x1 = s[i + 1].q[wallAt].X(), e = 1e-13 * (1 + std::abs(x0));
        if (x0 > x1) std::swap(x0, x1);
        auto pl = Handle(Geom_Plane)::DownCast(sf[wallAt]);
        for (double w : {.03, .1, .25, .5, .75, .9, .97}) {
          double t = p[i] + (p[i + 1] - p[i]) * w, x;
          if (pl.IsNull())
            x = pc[wallAt]->Value(t).X();
          else {
            double y;
            ElSLib::Parameters(pl->Pln(), c->Value(t), x, y);
            e = 1e-12;
          }
          if (x < x0 - e || x > x1 + e) return true;
        }
        return false;
      };
      int nsw = 0;
      double mx = 0;
      std::vector<char> sp(n, 0);
      int ns = 0;
      for (int i = 0; i + 1 < n; i++) {
        double e = 0;
        for (double w : {.25, .5, .75}) {
          double t = p[i] + (p[i + 1] - p[i]) * w;
          gp_Pnt P = only2d ? ref->Value(t) : c->Value(t);
          for (size_t j = 0; j < nq; j++) {
            auto q = pc[j]->Value(t);
            e = std::max(e, sf[j]->Value(q.X(), q.Y()).Distance(P));
          }
        }
        mx = std::max(mx, e);
        bool atTip = tips && ((tips[0] && i == 0) || (tips[1] && i + 2 == n)) &&
                     s[i].P.Distance(s[i + 1].P) < 2 * calm;
        if (!atTip && e > tol + 1.5 * std::max(base[i], base[i + 1])) {
          sp[i] = 1;
          ns++;
        } else if (swings(i)) {
          nsw++;
          if (n < 400 && p[i + 1] - p[i] > 1e-6) {
            sp[i] = 1;
            ns++;
          }
        }
      }
      g.dev = mx;
      g.swings = nsw > 0;
      for (double x : base) g.dev = std::max(g.dev, x);
      g.t0 = p[0];
      g.t1 = p[n - 1];
      g.pc = pc;
      g.c = only2d ? ref : Handle(Geom_Curve)(c);
      if (bg.c.IsNull() || (g.swings == bg.swings ? g.dev < best
                            : bg.swings           ? g.dev < 1e-3
                                                  : false)) {
        best = g.dev;
        bg = g;
      }
      if (!ns || n > 1500) break;
      std::vector<Sample> r;
      for (int i = 0; i < n; i++) {
        r.push_back(s[i]);
        if (sp[i] && s[i + 1].t - s[i].t > 1e-11 * (tb - ta)) {
          Sample m;
          // A search from a cusp itself has no way to go: come from the other side there, or
          // wherever the first does not get through.
          const double t = (s[i].t + s[i + 1].t) / 2;
          const bool cusp = tips && tips[0] && i == 0;
          if (ev(t, &s[i + cusp], m) || ev(t, &s[i + !cusp], m)) {
            if (byT || (m.P.Distance(s[i].P) > 1e-8 && m.P.Distance(s[i + 1].P) > 1e-8))
              r.push_back(m);
          }
        }
      }
      if (r.size() == s.size()) break;
      s.swap(r);
    }
    if (best > std::max(1e-4, 4 * tol) ||
        bg.swings) {  // kinks or very uneven spacing: a shape-preserving C1 cubic cannot overshoot
      std::vector<Sample> r{s[0]};
      for (size_t i = 1; i < s.size(); i++)
        if (s[i].P.Distance(r.back().P) > 2e-6 || i + 1 == s.size()) {
          if (i + 1 == s.size() && r.size() > 1 && s[i].P.Distance(r.back().P) <= 2e-6)
            r.pop_back();
          r.push_back(s[i]);
        }
      int n = (int)r.size();
      if (n < 2 || byT) return bg;
      std::vector<double> p(n, 0.);
      for (int i = 1; i < n; i++) p[i] = p[i - 1] + std::max(1e-9, r[i].P.Distance(r[i - 1].P));
      std::vector<std::vector<double>> d(dim, std::vector<double>(n)), m = d;
      for (int i = 0; i < n; i++) {
        d[0][i] = r[i].P.X();
        d[1][i] = r[i].P.Y();
        d[2][i] = r[i].P.Z();
        for (size_t j = 0; j < nq; j++) {
          d[3 + 2 * j][i] = r[i].q[j].X();
          d[4 + 2 * j][i] = r[i].q[j].Y();
        }
      }
      for (int c = 0; c < dim; c++)
        for (int i = 0; i < n; i++) {
          auto sl = [&](int k) { return (d[c][k + 1] - d[c][k]) / (p[k + 1] - p[k]); };
          if (i == 0)
            m[c][i] = sl(0);
          else if (i == n - 1)
            m[c][i] = sl(n - 2);
          else {
            double a = sl(i - 1), b = sl(i), h0 = p[i] - p[i - 1], h1 = p[i + 1] - p[i];
            m[c][i] = a * b <= 0 ? 0 : 3 * (h0 + h1) / ((2 * h1 + h0) / a + (h1 + 2 * h0) / b);
          }
        }
      int np = 2 * n;
      TColStd_Array1OfReal kn(1, n);
      TColStd_Array1OfInteger mu(1, n);
      mu.Init(2);
      mu(1) = mu(n) = 4;
      for (int i = 0; i < n; i++) kn(i + 1) = p[i];
      auto pole = [&](int c, int i) {
        int k = i / 2;
        double h = i % 2 ? (k + 1 < n ? p[k + 1] - p[k] : 0) : (k > 0 ? p[k] - p[k - 1] : 0);
        return d[c][k] + (i % 2 ? 1 : -1) * h / 3 * m[c][k];
      };
      TColgp_Array1OfPnt p3(1, np);
      for (int i = 0; i < np; i++) p3(i + 1) = gp_Pnt(pole(0, i), pole(1, i), pole(2, i));
      Fitted g = bg;
      g.c = new Geom_BSplineCurve(p3, kn, mu, 3);
      g.pc.clear();
      for (size_t j = 0; j < nq; j++) {
        TColgp_Array1OfPnt2d p2(1, np);
        for (int i = 0; i < np; i++)
          p2(i + 1) = gp_Pnt2d(pole(3 + 2 * (int)j, i), pole(4 + 2 * (int)j, i));
        g.pc.push_back(new Geom2d_BSplineCurve(p2, kn, mu, 3));
      }
      g.t0 = 0;
      g.t1 = p[n - 1];
      g.dev = 0;
      for (int i = 0; i + 1 < n; i++)
        for (double w : {0., .25, .5, .75}) {
          double t = p[i] + (p[i + 1] - p[i]) * w;
          gp_Pnt P = g.c->Value(t);
          for (size_t j = 0; j < nq; j++) {
            auto q = g.pc[j]->Value(t);
            g.dev = std::max(g.dev, sf[j]->Value(q.X(), q.Y()).Distance(P));
          }
        }
      g.swings = false;
      if (g.dev < best || (bg.swings && g.dev < std::max(1e-4, 4 * best))) {
        return g;
      }
    }
    return bg;
  }
  // sampler of one side of a chain
  Evaluator sampler(const Chain& c, const Side& d, const Hit& l, int s, const Wall* w, double dz,
                    Ctx& cx, bool left) const {
    std::vector<std::pair<double, double>> mp;
    if (d.k >= 0 && d.k != c.curve)
      for (int h : c.h) {
        int e = h / 2, v = map_.tail(h), u = map_.head(h);
        double a = tagParam(e, c.curve, v), b = tagParam(e, d.k, v), a2 = tagParam(e, c.curve, u),
               b2 = tagParam(e, d.k, u);
        if (std::isnan(a + b + a2 + b2)) continue;
        if (mp.empty()) mp.push_back({a, b});
        mp.push_back({a2, b2});
      }
    // The fold itself is also a solution above its own curve: come down to a tip in steps that keep
    // off it.
    const bool selfFold =
        curves_[c.curve].type == 1 && curves_[c.curve].s[0].face == l.face && d.k != c.curve;
    bool borders = false;
    if (d.k != c.curve)
      for (auto& q : curves_[c.curve].s) borders |= q.face == l.face;
    Evaluator step = [this, &c, d, l, s, w, dz, mp, &cx, left, selfFold, borders](
                         double t, const Sample* pr, Sample& r) {
      r.t = t;
      r.q.clear();
      gp_Pnt2d q;
      if (d.k >= 0 && d.k == c.curve) {
        r.P = curvePoint(curves_[d.k], t);
        q = curveUv(curves_[d.k], d.ks, t);
      } else {
        Vec2 x = curveXy(c.curve, t);
        if (d.k >= 0 && mp.empty()) {
          double z = closest(d.k, closestGuess(d.k, curves_[d.k].ta, x), x);
          r.P = curvePoint(curves_[d.k], z);
          q = curveUv(curves_[d.k], d.ks, z);
        } else if (d.k >= 0) {
          size_t i = 1;
          while (i + 1 < mp.size() && mp[i].first < t) i++;
          double f = std::clamp(
              (t - mp[i - 1].first) / std::max(1e-300, mp[i].first - mp[i - 1].first), 0., 1.);
          double z = closest(d.k, mp[i - 1].second + f * (mp[i].second - mp[i - 1].second), x);
          gp_Pnt Q = curvePoint(curves_[d.k], z);
          r.P = Q;
          q = curveUv(curves_[d.k], d.ks, z);
        } else {
          const Surf& S = faces_[l.face];
          bool ok = false;
          double u, v;
          if (pr) {
            u = pr->q[0].X();
            v = pr->q[0].Y();
            ok = solve(S, x[0], x[1], u, v, 0.1);
            if (ok) {
              gp_Pnt Q = S.s->Value(u, v);
              double dx = std::hypot(Q.X() - pr->P.X(), Q.Y() - pr->P.Y());
              double g = S.normalZ(u, v) * (s ? 1 : -1);
              if (g < -1e-6 || Q.Distance(pr->P) > jump(S, pr->q[0], std::abs(S.normalZ(u, v)), dx))
                ok = false;
              if (ok && borders && Q.Distance(curvePoint(curves_[c.curve], t)) < 1e-5 &&
                  pr->P.Distance(curvePoint(curves_[c.curve], pr->t)) > 1e-3)
                ok = false;
            }  // the wall's far side does not drop onto its near side at once
            if (!ok) {  // the sheet ends a hair before this point: stay at its nearest place rather
                        // than change sheets
              double cu = pr->q[0].X(), cv = pr->q[0].Y();
              if (stay(S, s, x[0], x[1], cu, cv) < options_.thin &&
                  S.normalZ(cu, cv) * (s ? 1 : -1) > (selfFold ? -1e-6 : -1e-5) &&
                  S.s->Value(cu, cv).Distance(pr->P) <
                      (selfFold ? 1e-3
                                : std::max(1e-3,
                                           jump(S, pr->q[0], 1,
                                                std::hypot(x[0] - pr->P.X(), x[1] - pr->P.Y()))))) {
                u = cu;
                v = cv;
                ok = true;
              }
            }
          }
          if (!ok && !pr) {
            Vec2 kd = curveDirection(c.curve, t);
            double n = std::hypot(kd[0], kd[1]);
            if (n > 0) {
              double nx = -kd[1] / n, ny = kd[0] / n;
              if (!left) {
                nx = -nx;
                ny = -ny;
              }
              gp_Pnt P;
              gp_Pnt2d g;
              {
                int h = c.h[c.h.size() / 2];
                ok = beside(l, s, x[0], x[1], nx, ny, room(left ? h : h ^ 1), g, P, cx);
              }
              u = g.X();
              v = g.Y();
            }
          }
          if (!ok) {
            gp_Pnt P;
            gp_Pnt2d g;
            gp_Pnt fo;
            if (borders) fo = curvePoint(curves_[c.curve], t);
            ok = lift(l, s, x[0], x[1], g, P, cx, borders && t > c.ta && t < c.tb ? &fo : nullptr);
            u = g.X();
            v = g.Y();
            if (ok && pr) {
              double dx = std::hypot(P.X() - pr->P.X(), P.Y() - pr->P.Y());
              if (P.Distance(pr->P) > jump(S, pr->q[0], std::abs(S.normalZ(u, v)), dx)) ok = false;
            }
          }
          if (!ok) {
            double br = 1e300, bu = 0, bv = 0;
            for (int w = pr ? 0 : 1; w < 2; w++) {
              double cu = w ? l.u : pr->q[0].X(), cv = w ? l.v : pr->q[0].Y();
              if (w) {
                gp_Pnt R = S.s->Value(cu, cv);
                for (int i = 1; i < 16; i++)
                  nearest(S, R.X() + (x[0] - R.X()) * i / 16, R.Y() + (x[1] - R.Y()) * i / 16, cu,
                          cv);
              }
              double r2 = stay(S, s, x[0], x[1], cu, cv);
              if (S.normalZ(cu, cv) * (s ? 1 : -1) < -1e-2) r2 += 1;
              if (w && pr && br < 1e300) {
                gp_Pnt P0 = S.s->Value(bu, bv), P1 = S.s->Value(cu, cv);
                if (P1.Distance(pr->P) > 10 * P0.Distance(pr->P) + 1e-3) break;
              }
              if (r2 < br) {
                br = r2;
                bu = cu;
                bv = cv;
              }
              if (!w && br < 1e-6) break;
            }
            u = bu;
            v = bv;
            ok = br < options_.lax;
          }
          if (!ok) return false;
          q = {u, v};
          r.P = S.s->Value(u, v);
        }
      }
      r.q.push_back(q);
      if (w) {
        gp_Pnt Z(r.P.X(), r.P.Y(), r.P.Z() + dz);
        r.q.push_back(w->uv(t, Z));
      }
      return true;
    };
    if (!selfFold) return step;
    int curve = c.curve;
    return [this, step, curve](double t, const Sample* pr, Sample& r) {
      std::function<bool(double, const Sample&, Sample&, int)> go =
          [&](double t1, const Sample& p, Sample& o1, int depth) -> bool {
        if (!step(t1, &p, o1)) return false;
        double D0 = p.P.Distance(curvePoint(curves_[curve], p.t)),
               D1 = o1.P.Distance(curvePoint(curves_[curve], t1));
        if (depth < 10 && D0 > 1e-3 && (D1 < .55 * D0 || D1 > 2.5 * D0 + .05)) {
          Sample m;
          if (!go((p.t + t1) / 2, p, m, depth + 1)) return false;
          return go(t1, m, o1, depth + 1);
        }
        return true;
      };
      if (!pr) return step(t, pr, r);
      return go(t, *pr, r, 0);
    };
  }
  Wall wall(const Chain& c) const {
    const Curve& k = curves_[c.curve];
    Wall w;
    double z0 = Z0 - 1, z1 = Z1 + travel_ + 1;
    Vec2 a = curveXy(c.curve, c.ta), b = curveXy(c.curve, c.tb);
    double len = std::hypot(b[0] - a[0], b[1] - a[1]);
    // A plane has no parameters of its own for the kernel to compare borders in: it takes their
    // places in space. On a wall of a few hundredths, next to a steep border, a billionth of a mm
    // is then a crossing. Such a wall is a ruled spline.
    bool st = len > 5e-2;
    for (int i = 1; i < 16 && st; i++) {
      Vec2 p = curveXy(c.curve, c.ta + (c.tb - c.ta) * i / 16);
      if (std::abs((p[0] - a[0]) * (b[1] - a[1]) - (p[1] - a[1]) * (b[0] - a[0])) / len > 1e-8)
        st = false;
    }
    if (st) {
      w.dir = gp_Dir(b[0] - a[0], b[1] - a[1], 0);
      w.o = gp_Pnt(a[0], a[1], 0);
      w.S = new Geom_Plane(gp_Ax3(w.o, w.dir.Crossed(gp_Dir(0, 0, 1)), w.dir));
      return w;
    }
    auto ci = Handle(Geom_Circle)::DownCast(k.c);
    if (!ci.IsNull() && std::abs(ci->Position().Direction().Z()) > 1 - 1e-14) {
      w.kind = 1;
      w.flip = ci->Position().Direction().Z() < 0;
      w.sgn = w.flip ? -1 : 1;
      w.off = w.flip ? c.ta + c.tb : 0;
      gp_Dir xd = ci->Position().XDirection();
      if (w.flip) xd = xd.Rotated(gp_Ax1(gp::Origin(), gp::DZ()), -w.off);
      w.o = gp_Pnt(ci->Location().X(), ci->Location().Y(), 0);
      w.S = new Geom_CylindricalSurface(gp_Ax3(w.o, gp::DZ(), xd), ci->Radius());
      return w;
    }
    w.kind = 2;
    Handle(Geom_BSplineCurve) bc = Handle(Geom_BSplineCurve)::DownCast(k.c);
    if (!bc.IsNull()) {
      try {
        bc = GeomConvert::CurveToBSplineCurve(new Geom_TrimmedCurve(bc, c.ta, c.tb));
        if (std::abs(bc->FirstParameter() - c.ta) + std::abs(bc->LastParameter() - c.tb) >
            1e-9 * (c.tb - c.ta))
          bc.Nullify();
      } catch (const Standard_Failure&) {  // the kernel does not trim to a range this short
        bc.Nullify();
      }
    }
    if (bc.IsNull()) {
      bc = basis(c);
    }
    int n = bc->NbPoles();
    TColgp_Array2OfPnt P(1, n, 1, 2);
    TColStd_Array2OfReal W(1, n, 1, 2);
    for (int i = 1; i <= n; i++)
      for (int j = 1; j <= 2; j++) {
        gp_Pnt p = bc->Pole(i);
        P(i, j) = gp_Pnt(p.X(), p.Y(), j == 1 ? z0 : z1);
        W(i, j) = bc->Weight(i);
      }
    TColStd_Array1OfReal vk(1, 2);
    vk(1) = z0;
    vk(2) = z1;
    TColStd_Array1OfInteger vm(1, 2);
    vm.Init(2);
    w.S = bc->IsRational() ? new Geom_BSplineSurface(P, W, bc->Knots(), vk, bc->Multiplicities(),
                                                     vm, bc->Degree(), 1)
                           : new Geom_BSplineSurface(P, bc->Knots(), vk, bc->Multiplicities(), vm,
                                                     bc->Degree(), 1);
    return w;
  }
  Handle(Geom_BSplineCurve)
      basis(const Chain& c) const {  // xy of the principal curve, same parameter
    std::vector<double> p;
    for (int i = 0; i <= 8; i++) p.push_back(c.ta + (c.tb - c.ta) * i / 8);
    Handle(Geom_BSplineCurve) r;
    for (int it = 0; it < 12; it++) {
      int n = (int)p.size();
      std::vector<double> d;
      for (double t : p) {
        Vec2 x = curveXy(c.curve, t);
        d.push_back(x[0]);
        d.push_back(x[1]);
      }
      TColStd_Array1OfReal kn(1, n - 2);
      TColStd_Array1OfInteger mu(1, n - 2);
      if (!interp(p, 2, d, kn, mu)) fail("a wall curve could not be interpolated");
      TColgp_Array1OfPnt q(1, n);
      for (int i = 0; i < n; i++) q(i + 1) = gp_Pnt(d[2 * i], d[2 * i + 1], 0);
      r = new Geom_BSplineCurve(q, kn, mu, 3);
      std::vector<double> x;
      bool more = false;
      for (int i = 0; i < n; i++) {
        x.push_back(p[i]);
        if (i + 1 < n) {
          double e = 0;
          for (double w : {.25, .5, .75}) {
            double t = p[i] + (p[i + 1] - p[i]) * w;
            Vec2 a = curveXy(c.curve, t);
            gp_Pnt b = r->Value(t);
            e = std::max(e, std::hypot(a[0] - b.X(), a[1] - b.Y()));
          }
          // Not without end at a kink: the kernel needs its knots apart.
          if (e > options_.fit * .2 && p[i + 1] - p[i] > 1e-7 * std::max(1., std::abs(p[i]))) {
            x.push_back((p[i] + p[i + 1]) / 2);
            more = true;
          }
        }
      }
      if (!more || n > 1500) break;
      p.swap(x);
    }
    return r;
  }

  static bool standsOnItsHead(const Fitted& lo, const Fitted& hi) {
    double rise = 0;
    for (int i = 1; i < 8; i++)
      rise += hi.c->Value(hi.t0 + (hi.t1 - hi.t0) * i / 8).Z() -
              lo.c->Value(lo.t0 + (lo.t1 - lo.t0) * i / 8).Z();
    return rise < -7 * 1e-2;
  }

  // Where the lower border of a wall rises above the upper one between their ends: the place, along
  // the wall, up to which it does so from the nearer end. Not a number where it does not.
  static double crossing(const Fitted& lo, const Fitted& hi) {
    if (lo.pc.size() < 2 || hi.pc.size() < 2 || lo.pc[1].IsNull() || hi.pc[1].IsNull()) return NAN;
    auto height = [](const Fitted& g, double u) {  // along a wall the parameter only runs one way
      double a = g.t0, b = g.t1;
      const bool up = g.pc[1]->Value(b).X() > g.pc[1]->Value(a).X();
      for (int i = 0; i < 50; i++) {
        const double t = (a + b) / 2;
        ((g.pc[1]->Value(t).X() < u) == up ? a : b) = t;
      }
      return g.pc[1]->Value((a + b) / 2).Y();
    };
    const double u0 = lo.pc[1]->Value(lo.t0).X(), u1 = lo.pc[1]->Value(lo.t1).X();
    auto wrong = [&](double w) {
      const double u = u0 + (u1 - u0) * w;
      return height(hi, u) < height(lo, u);
    };
    std::vector<double> at;
    for (int i = 1; i < 32; i++) at.push_back(i / 32.);
    for (double w = 1 / 64.; w > 1e-4; w /= 2) {
      at.push_back(w);
      at.push_back(1 - w);
    }
    std::sort(at.begin(), at.end());
    double in = NAN,
           out =
               NAN;  // the last wrong place seen from the nearer end, and the right one next to it
    for (size_t i = 0; i < at.size(); i++) {
      if (!wrong(at[i])) continue;
      if (at[i] <= .5) {
        in = at[i];
        out = i + 1 < at.size() ? at[i + 1] : 1;
      } else if (std::isnan(in)) {
        in = at[i];
        out = i > 0 ? at[i - 1] : 0;
        break;
      }
    }
    if (std::isnan(in)) return NAN;
    for (int i = 0; i < 40; i++) {
      const double w = (in + out) / 2;
      (wrong(w) ? in : out) = w;
    }
    return u0 + (u1 - u0) * out;
  }

  struct pin {
    bool on[2] = {false, false};
    gp_Pnt P[2];
    gp_Pnt2d q[2];
  };
  std::map<int, int> alone[2];
  std::vector<int> nodeCache_;
  int cachedNode(int v) const { return nodeCache_[v]; }
  void geometry(const std::vector<char>* which = nullptr) {
    nodeCache_.resize(mergedInto_.size());
    for (size_t i = 0; i < mergedInto_.size(); i++) nodeCache_[i] = nodeOf((int)i);
    for (int m = 0; m < 2; m++) {
      alone[m].clear();
      for (size_t i = 0; i < chains_.size(); i++)
        if (auto& c = chains_[i]; !dead_[i] && (c.kind == 2 || c.s == m)) {
          alone[m][nodeCache_[c.va]]++;
          alone[m][nodeCache_[c.vb]]++;
        }
    }
    parallel(chains_.size(), options_.threads, [&](size_t i, int th) {
      if (dead_[i] || (which && !(*which)[i])) return;
      Chain& c = chains_[i];
      Ctx& cx = contexts_[th];
      const pin* pins = nullptr;
      int m = c.kind == 2 ? 0 : c.s, in = !c.insideLeft;
      // a wall that ends alone at a tip (a cusp) has no height there; near it the height is a cube
      // root, so say it exactly
      auto tip = [&](int end) {
        int v = cachedNode(end ? c.vb : c.va);
        auto it = alone[c.kind == 2 ? 0 : c.s].find(v);
        return c.kind == 1 && it != alone[c.s].end() && it->second == 1;
      };
      double finer = 1;
      auto mk = [&](const Side& d, const Hit& l, int s, const Wall* w, double dz, const Side* d2,
                    const Hit* l2, bool left) {
        std::vector<Handle(Geom_Surface)> sf{faces_[l.face].s};
        if (w) {
          sf.push_back(
              dz == 0 ? w->S : Handle(Geom_Surface)::DownCast(w->S->Translated(gp_Vec(0, 0, -dz))));
        }
        if (d2) sf.push_back(faces_[l2->face].s);
        const Curve& k = curves_[c.curve];
        Evaluator a = sampler(c, d, l, s, w, dz, cx, left), b;
        if (pins) {
          Evaluator a0 = a;
          const pin* pp = pins;
          a = [a0, pp, &c, w, dz](double t, const Sample* pr, Sample& r) {
            for (int e = 0; e < 2; e++)
              if (pp->on[e] && t == (e ? c.tb : c.ta)) {
                r.t = t;
                r.P = pp->P[e];
                r.q = {pp->q[e]};
                if (w) r.q.push_back(w->uv(t, gp_Pnt(r.P.X(), r.P.Y(), r.P.Z() + dz)));
                return true;
              }
            return a0(t, pr, r);
          };
        }
        if (d2) b = sampler(c, *d2, *l2, s, nullptr, 0, cx, !left);
        Evaluator e = !d2 ? a : Evaluator([a, b](double t, const Sample* p, Sample& r) {
          Sample p2, r2;
          if (p) {
            p2 = *p;
            p2.q = {p->q.back()};
          }
          if (!a(t, p, r) || !b(t, p ? &p2 : nullptr, r2)) return false;
          r.q.push_back(r2.q[0]);
          return true;
        });
        if (d.k == c.curve && k.type == 0 && (!d2 || d2->k == c.curve)) {
          Fitted g;
          if (!w) {
            g.c = k.c;
            g.t0 = c.ta;
            g.t1 = c.tb;
          } else {
            Evaluator e2 = [&](double t, const Sample*, Sample& r) {
              r.t = t;
              r.P = k.c->Value(t);
              r.q = {w->uv(t, gp_Pnt(r.P.X(), r.P.Y(), r.P.Z() + dz))};
              return true;
            };
            g = fit(e2, c.ta, c.tb, {sf[1]}, true, true, k.c);
          }
          g.c = k.c;
          std::vector<Handle(Geom2d_Curve)> p{k.s[d.ks].pc};
          if (w) p.push_back(g.pc[0]);
          if (d2) p.push_back(k.s[d2->ks].pc);
          g.pc = p;
          Sample x, y;
          e(c.ta, nullptr, x);
          e(c.tb, nullptr, y);
          g.a = x.P;
          g.b = y.P;
          g.qa = x.q;
          g.qb = y.q;
          return g;
        }
        // circle seen on a horizontal plane stays a circle
        auto ci = Handle(Geom_Circle)::DownCast(k.c);
        if (w && w->kind == 1 && faces_[l.face].plane) {
          Sample x, m, y;
          if (e(c.ta, nullptr, x) && e((c.ta + c.tb) / 2, nullptr, m) && e(c.tb, nullptr, y) &&
              std::abs(x.P.Z() - m.P.Z()) < 1e-10 && std::abs(x.P.Z() - y.P.Z()) < 1e-10) {
            Handle(Geom_Circle) q = Handle(Geom_Circle)::DownCast(ci->Copy());
            q->SetLocation(gp_Pnt(ci->Location().X(), ci->Location().Y(), x.P.Z()));
            Evaluator e2 = [&](double t, const Sample*, Sample& r) {
              r.t = t;
              r.P = q->Value(t);
              r.q = {w->uv(t, gp_Pnt(r.P.X(), r.P.Y(), r.P.Z() + dz))};
              return true;
            };
            Fitted g = fit(e2, c.ta, c.tb, {sf[1]}, true, true, q);
            g.c = q;
            g.pc.insert(g.pc.begin(), Handle(Geom2d_Curve)());
            g.a = x.P;
            g.b = y.P;
            g.qa = x.q;
            g.qb = y.q;
            return g;
          }
        }
        double tm = NAN;
        {
          int h = c.h[c.h.size() / 2];
          double x = tagParam(h / 2, c.curve, map_.segments[h / 2].a),
                 y = tagParam(h / 2, c.curve, map_.segments[h / 2].b);
          if (!std::isnan(x + y)) {
            x = (x + y) / 2;
            if (x > c.ta && x < c.tb) tm = x;
          }
        }
        return fit(e, c.ta, c.tb, sf, false, false, nullptr, tm, pins ? pins->on : nullptr,
                   w ? 1 : -1, finer);
      };
      try {
        if (c.flat) {
          c.kind = 0;
        }
        if (c.kind == 0) {
          c.lo = mk(c.e[m][0].o, c.e[m][0].h, m, nullptr, 0, &c.e[m][1].o, &c.e[m][1].h, true);
        } else {
          c.w = wall(c);
          if (c.kind == 1) {
            const End &e = c.e[m][in], &f = c.e[m][!in];
            Fitted ge = mk(e.o, e.h, m, &c.w, 0, nullptr, nullptr, !in),
                   gf = mk(f.o, f.h, m, &c.w, 0, nullptr, nullptr, in);
            if (e.h.face == f.h.face && (e.o.k == c.curve || f.o.k == c.curve) &&
                ((tip(0) && ge.a.Distance(gf.a) < 5e-3) ||
                 (tip(1) && ge.b.Distance(gf.b) < 5e-3))) {
              const Fitted& own = e.o.k == c.curve ? ge : gf;
              pin p;
              p.on[0] = tip(0) && ge.a.Distance(gf.a) < 5e-3;
              p.on[1] = tip(1) && ge.b.Distance(gf.b) < 5e-3;
              p.P[0] = own.a;
              p.P[1] = own.b;
              p.q[0] = own.qa[0];
              p.q[1] = own.qb[0];
              pins = &p;
              if (e.o.k == c.curve)
                gf = mk(f.o, f.h, m, &c.w, 0, nullptr, nullptr, in);
              else
                ge = mk(e.o, e.h, m, &c.w, 0, nullptr, nullptr, !in);
              pins = nullptr;
            }
            // Where the two leave one point in nearly the same direction they are closer than they
            // are exact: they must not cross for that.
            auto crossed = [&] { return m == 0 ? crossing(ge, gf) : crossing(gf, ge); };
            while (finer > 1e-3 && !std::isnan(crossed())) {
              finer /= 10;
              ge = mk(e.o, e.h, m, &c.w, 0, nullptr, nullptr, !in);
              gf = mk(f.o, f.h, m, &c.w, 0, nullptr, nullptr, in);
            }
            // If they still do, the surfaces themselves cross there: the wall begins at that place.
            c.split = NAN;
            if (const double u = crossed(); !std::isnan(u)) {
              double a = c.ta, b = c.tb;
              auto along = [&](double t) {
                const Vec2 p = curveXy(c.curve, t);
                return c.w.uv(t, gp_Pnt(p[0], p[1], 0)).X();
              };
              const bool up = along(b) > along(a);
              for (int i = 0; i < 60; i++) {
                const double t = (a + b) / 2;
                ((along(t) < u) == up ? a : b) = t;
              }
              c.split = (a + b) / 2;
            }
            if (m == 0) {
              c.lo = ge;
              c.hi = gf;
            } else {
              c.hi = ge;
              c.lo = gf;
            }
            // Which side is the upper one was told by single places. The curves know.
            if (standsOnItsHead(c.lo, c.hi)) {
              std::swap(c.lo, c.hi);
              c.insideLeft = !c.insideLeft;
            }
            {  // a wall without height is no wall
              double h = 0;
              for (int i = 0; i <= 12; i++) {
                double f = i / 12.;
                gp_Pnt a = c.lo.c->Value(c.lo.t0 + (c.lo.t1 - c.lo.t0) * f);
                double best = 1e300;
                for (int j = 0; j <= 48; j++)
                  best = std::min(
                      best, a.Distance(c.hi.c->Value(c.hi.t0 + (c.hi.t1 - c.hi.t0) * j / 48.)));
                double span = c.hi.c->Value(c.hi.t0).Distance(c.hi.c->Value(c.hi.t1)) / 48;
                h = std::max(h, best - span);
              }
              double he = std::max(c.lo.a.Distance(c.hi.a), c.lo.b.Distance(c.hi.b));
              if (he < 2e-3 && h < 3e-3) {
                double top = 0;
                for (int i = 1; i < 12; i++) {
                  double t = c.ta + (c.tb - c.ta) * i / 12;
                  auto z = [&](const Fitted& g) {
                    Vec2 p = curveXy(c.curve, t);
                    double bz = 0, bd = 1e300;
                    for (int j = 0; j <= 96; j++) {
                      gp_Pnt q = g.c->Value(g.t0 + (g.t1 - g.t0) * j / 96.);
                      double d = std::hypot(q.X() - p[0], q.Y() - p[1]);
                      if (d < bd) {
                        bd = d;
                        bz = q.Z();
                      }
                    }
                    return bz;
                  };
                  top = std::max(top, std::abs(z(c.lo) - z(c.hi)));
                }
                if (top < 3e-3) c.flat = true;
              }
            }
          } else {
            c.lo = mk(c.e[0][in].o, c.e[0][in].h, 0, &c.w, 0, nullptr, nullptr, !in);
            c.hi = mk(c.e[1][in].o, c.e[1][in].h, 1, &c.w, travel_, nullptr, nullptr, !in);
          }
        }
      } catch (const std::exception& x) {
        Vec2 p = curveXy(c.curve, (c.ta + c.tb) / 2);
        char b[300];
        std::snprintf(b, 300,
                      "%s (class %d map %d near %.4f %.4f, params %.6g..%.6g, own %d %d %d)",
                      x.what(), c.kind, c.s, p[0], p[1], c.ta, c.tb, c.e[m][0].o.k, c.e[m][1].o.k,
                      c.e[1][in].o.k);
        throw std::runtime_error(b);
      }
    });
    double m = 0;
    for (size_t i = 0; i < chains_.size(); i++)
      if (!dead_[i] && (!which || (*which)[i])) {
        auto& c = chains_[i];
        m = std::max({m, c.lo.dev, c.hi.dev});
      }
  }
};
}  // namespace datum_occt::sweep
