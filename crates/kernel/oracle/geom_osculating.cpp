// Oracle for occt-geom: Geom_OffsetSurface of B-spline and Bezier surfaces with sides that are points
// (Geom_OsculatingSurface): oracle/bin/geom_osculating [number of surfaces]. The cases are those of geom_offset_surface.cpp, at and beside the points.
#define main geom_offset_surface_main
#include "geom_offset_surface.cpp"
#undef main

/// Moves the poles of `rows` rows at one or both ends of one direction to one point each end.
static void collapse(Rng &r, V &e, size_t at, int nu, int nv, bool inU, bool first, bool last, int rows) {
  auto pole = [&](int i, int j, int c) -> double & { return e[at + 3 * (i * nv + j) + c]; };
  int n = inU ? nu : nv, m = inU ? nv : nu;
  for (int end = 0; end < 2; ++end) {
    if (!(end ? last : first)) continue;
    int side = end ? n - 1 : 0;
    double p[3];
    for (int c = 0; c < 3; ++c) p[c] = inU ? pole(side, m / 2, c) : pole(m / 2, side, c);
    for (int k = 0; k < rows && k < n - 1; ++k)
      for (int j = 0; j < m; ++j)
        for (int c = 0; c < 3; ++c) (inU ? pole(end ? n - 1 - k : k, j, c) : pole(j, end ? n - 1 - k : k, c)) = p[c];
  }
}

int main(int argc, char **argv) {
  Writer w("geom_osculating");
  Rng r(0x05C0u);
  int nb = argc > 1 ? std::atoi(argv[1]) : 160;
  for (int n = 0; n < nb; ++n) {
    V a, s;
    put(a, 0.0, 0.0, trsf(r), (double)(r.next() % 4 == 0), 40.0, offsetValue(r), 0.0);
    bool bez = r.next() % 3 == 0;
    size_t at;
    int nu, nv;
    if (bez) {
      genBezierSurface(r, s);
      nu = (int)s[1]; nv = (int)s[2];
      at = 4;
    } else {
      genBSplineSurface(r, s);
      size_t i = 6;
      for (int d = 0; d < 2; ++d) i += 1 + 2 * (size_t)s[i];
      nu = (int)s[i]; nv = (int)s[i + 1];
      at = i + 2;
    }
    bool inU = r.next() % 2, first = r.next() % 3 != 0, last = !first || r.next() % 3 == 0;
    collapse(r, s, at, nu, nv, inU, first, last, r.next() % 5 == 0 ? 2 : 1);
    Rd d{s};
    double u1, u2, v1, v2;
    buildSurface(d)->Bounds(u1, u2, v1, v2);
    static const double near[] = {0, 0, 0, 1e-12, 1e-9, 1e-7, 1e-4};
    for (int k = 0; k < 3; ++k) {
      double e = near[r.next() % 7], t = r.next() % 4 == 0 ? double(r.next() % 2) : r.uniform(0, 1);
      bool end = first && last ? r.next() % 2 : last;
      a[0] = inU ? (end ? u2 - e : u1 + e) : u1 + t * (u2 - u1);
      a[1] = inU ? v1 + t * (v2 - v1) : (end ? v2 - e : v1 + e);
      V b = a;
      b.insert(b.end(), s.begin(), s.end());
      cases(w, bez ? "osc_bez" : "osc_bspl", b);
    }
  }
  return 0;
}
