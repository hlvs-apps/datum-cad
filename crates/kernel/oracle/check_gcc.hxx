// Figures for the Gcc oracles that belong together: the next circle, line or point touches, repeats, shares the centre
// of or passes through one of the last ones, exactly or off by about the tolerance; sizes from 1e-6 to 1e8.
#pragma once
#include "gcc_common.hxx"
#include <algorithm>

namespace gcc {
struct Nasty : Gen {
  std::vector<gp_Circ2d> cs;
  std::vector<gp_Lin2d> ls;
  std::vector<gp_Pnt2d> ps;
  double scale = 1;
  int calls = 0;
  explicit Nasty(uint64_t seed) : Gen(seed) {}
  template <class T> const T &last(const std::vector<T> &v) { return v[v.size() - 1 - pick((int)std::min<size_t>(v.size(), 2))]; }
  double off() {
    static const double o[] = {0, 0, 0, 1e-12, 1e-9, 5e-8, 0.99e-7, 1e-7, 1.01e-7, 2e-7, 1e-6, 1e-4, 1e-3};
    return o[pick(13)] * (pick(2) ? 1 : -1);
  }
  /// Starts over now and then, and when chains of touching figures have grown out of all proportion.
  void forget() {
    double far = 0;
    for (const auto &c : cs) far = std::max({far, std::abs(c.Location().X()), std::abs(c.Location().Y()), c.Radius()});
    for (const auto &l : ls) far = std::max({far, std::abs(l.Location().X()), std::abs(l.Location().Y())});
    for (const auto &p : ps) far = std::max({far, std::abs(p.X()), std::abs(p.Y())});
    if (++calls % 24 && far < 1e4 * scale) return;
    static const double s[] = {1, 1, 1, 1, 1, 1e-6, 1e-3, 100, 1e4, 1e8};
    scale = s[pick(10)];
    cs.clear(); ls.clear(); ps.clear();
  }
  double coord() override { return scale * Gen::coord(); }
  gp_Pnt2d on(const gp_Circ2d &c) {
    double a = pick(2) ? pick(8) * M_PI / 4 : r.uniform(-4, 4), R = c.Radius() + off();
    return gp_Pnt2d(c.Location().X() + R * std::cos(a), c.Location().Y() + R * std::sin(a));
  }
  gp_Pnt2d on(const gp_Lin2d &l) {
    double u = coord(), d = off();
    return l.Location().Translated(u * gp_Vec2d(l.Direction()) + d * gp_Vec2d(-l.Direction().Y(), l.Direction().X()));
  }
  gp_Pnt2d pnt() override {
    forget();
    int k = pick(9);
    gp_Pnt2d p = k < 2 && !cs.empty() ? on(last(cs)) : k < 4 && !ls.empty() ? on(last(ls)) : k < 5 && !cs.empty() ? last(cs).Location()
      : k < 6 && !ps.empty() ? last(ps).Translated(gp_Vec2d(off(), off())) : Gen::pnt();
    ps.push_back(p);
    return p;
  }
  double radius() override {
    int k = pick(10);
    double d = 0;
    if (k < 2 && !cs.empty()) d = last(cs).Radius();
    else if (k < 4 && cs.size() > 1) {
      const gp_Circ2d &a = cs[cs.size() - 1], &b = cs[cs.size() - 2];
      double g = a.Location().Distance(b.Location());
      int s = pick(4);
      d = 0.5 * std::abs(g + (s & 1 ? a.Radius() : -a.Radius()) + (s & 2 ? b.Radius() : -b.Radius()));
    } else if (k < 5 && !cs.empty() && !ls.empty()) d = 0.5 * std::abs(last(ls).Distance(last(cs).Location()) + (pick(2) ? 1 : -1) * last(cs).Radius());
    else if (k < 6 && ps.size() > 1) d = 0.5 * ps[ps.size() - 1].Distance(ps[ps.size() - 2]);
    else if (k < 7) { static const double t[] = {1e-9, 1e-7, 1e-4, 1e5, 0}; return t[pick(5)]; }
    if (d <= 0) return scale * Gen::radius();
    return std::abs(d + off());
  }
  gp_Circ2d circ() override {
    forget();
    int k = pick(9);
    gp_Circ2d c = Gen::circ();
    c.SetRadius(scale * c.Radius());
    if (k < 3 && !cs.empty()) {
      const gp_Circ2d &o = last(cs);
      double a = pick(2) ? pick(8) * M_PI / 4 : r.uniform(-4, 4);
      // Outside, inside, around the other one, or about the same centre.
      double d = k == 0 ? o.Radius() + c.Radius() : k == 1 ? std::abs(o.Radius() - c.Radius()) : 0;
      d += off();
      c.SetLocation(gp_Pnt2d(o.Location().X() + d * std::cos(a), o.Location().Y() + d * std::sin(a)));
      if (k == 2 && pick(3) == 0) c.SetRadius(std::abs(o.Radius() + off()));
    } else if (k < 5 && !ls.empty()) {
      c.SetLocation(on(last(ls)));
      if (pick(2)) c.SetLocation(c.Location().Translated((c.Radius() + off()) * gp_Vec2d(-last(ls).Direction().Y(), last(ls).Direction().X())));
    } else if (k < 6 && !ps.empty()) {
      double d = c.Location().Distance(last(ps));
      if (d > 0) c.SetRadius(std::abs(d + off()));
    }
    cs.push_back(c);
    return c;
  }
  gp_Lin2d lin() override {
    forget();
    int k = pick(10);
    gp_Lin2d l = Gen::lin();
    gp_Dir2d d = l.Direction();
    if (k < 2 && !cs.empty()) {
      double R = last(cs).Radius() + off();
      l = gp_Lin2d(last(cs).Location().Translated(gp_Vec2d(-R * d.Y(), R * d.X())), d);
      if (pick(2)) l.Translate(gp_Vec2d(3 * d.X(), 3 * d.Y()));
    } else if (k < 3 && !cs.empty()) l = gp_Lin2d(last(cs).Location(), d);
    else if (k < 6 && !ls.empty()) {
      const gp_Lin2d &o = last(ls);
      static const double t[] = {0, M_PI, M_PI / 2, 1e-13, 1e-9, 1e-6, M_PI / 4};
      double a = t[pick(7)];
      gp_Dir2d e = o.Direction().Rotated(a);
      if (a == M_PI) e = o.Direction().Reversed();
      l = gp_Lin2d(pick(3) ? l.Location() : on(o), e);
    } else if (k < 7 && !ps.empty()) l = gp_Lin2d(last(ps), d);
    ls.push_back(l);
    return l;
  }
  double tol() override { static const double t[] = {1e-7, 1e-7, 1e-7, 1e-4, 1e-3, 1e-10, 0}; return t[pick(7)]; }
};
}  // namespace gcc
