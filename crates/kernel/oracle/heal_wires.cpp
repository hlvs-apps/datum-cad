// heal_wires <folder> [n]: writes shells of a few faces whose wires are wrong in the ways that ShapeFix_Wire and
// ShapeFix_Face repair: crossing and overlapping edges, loops, tails, notches, gaps, missing and tiny edges, holes that
// overlap, wires that touch themselves, edges in any order. On planes and curved surfaces.
#include <BRepLib.hxx>
#include <BRep_Tool.hxx>
#include <Geom2dAPI_Interpolate.hxx>
#include <Geom2dAPI_PointsToBSpline.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_Line.hxx>
#include <GeomAPI_PointsToBSplineSurface.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Plane.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <NCollection_Array2.hxx>
#include <NCollection_HArray1.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <algorithm>
#include <cmath>
#include <vector>

#include "heal_common.hxx"

using Rng = oracle::Rng;
static BRep_Builder B;
static double pick(Rng &r, std::initializer_list<double> v) { return *(v.begin() + r.next() % v.size()); }

struct Sheet {
  occ::handle<Geom_Surface> s;
  double u, v, w, h;  // the middle and the half sizes of the part that the wires lie in
};

static Sheet sheet(int k, Rng &r) {
  gp_Ax3 a;
  if (r.next() % 2) a = gp_Ax3(gp_Pnt(1, 2, 3), gp_Dir(1, 2, 2), gp_Dir(2, 1, -2));
  switch (k) {
    case 0: return {new Geom_Plane(a), 0, 0, 10, 10};
    case 1: return {new Geom_CylindricalSurface(a, 5), pick(r, {1.0, 0.0, 6.0}), 3, pick(r, {1.0, 2.5}), 6};
    case 2: return {new Geom_ConicalSurface(a, 0.4, 5), pick(r, {2.0, 0.0}), 2, 1.2, 5};
    case 3: return {new Geom_SphericalSurface(a, 8), pick(r, {3.0, 6.2}), pick(r, {0.0, 0.9}), 1.0, 0.6};
    case 4: return {new Geom_ToroidalSurface(a, 12, 4), pick(r, {3.0, 0.0}), pick(r, {1.0, 0.0}), 0.8, 1.2};
    default: {
      NCollection_Array2<gp_Pnt> p(1, 5, 1, 5);
      for (int i = 1; i <= 5; ++i)
        for (int j = 1; j <= 5; ++j) p(i, j) = gp_Pnt(5.0 * i, 5.0 * j, r.uniform(-1.5, 1.5));
      occ::handle<Geom_BSplineSurface> s = GeomAPI_PointsToBSplineSurface(p, 3, 5, GeomAbs_C1, 1e-4).Surface();
      return {s, 0.5, 0.5, 0.42, 0.42};
    }
  }
}

struct Side {
  occ::handle<Geom2d_Curve> c;
  double a, b;
  int from, to;
  bool rev;
};
struct Ring {
  std::vector<gp_Pnt2d> p;   // corners
  std::vector<Side> sides;
};

static Side line(const gp_Pnt2d &p, const gp_Pnt2d &q, int i, int j) {
  gp_Vec2d d(p, q);
  if (d.Magnitude() < 1e-12) d = gp_Vec2d(1, 0);
  return {new Geom2d_Line(p, gp_Dir2d(d)), 0, p.Distance(q), i, j, false};
}
static Side bent(const std::vector<gp_Pnt2d> &p, int i, int j) {
  occ::handle<NCollection_HArray1<gp_Pnt2d>> q = new NCollection_HArray1<gp_Pnt2d>(1, (int)p.size());
  for (size_t k = 0; k < p.size(); ++k) q->SetValue((int)k + 1, p[k]);
  Geom2dAPI_Interpolate g(q, false, 1e-9);
  g.Perform();
  return {g.Curve(), g.Curve()->FirstParameter(), g.Curve()->LastParameter(), i, j, false};
}

/// A star round (0, 0) in units of the sheet, corners between the radii lo and hi.
static Ring star(Rng &r, int n, double lo, double hi, double cx, double cy) {
  Ring g;
  double a = r.uniform(0, 6);
  for (int i = 0; i < n; ++i) {
    double q = r.uniform(lo, hi), t = a + 2 * M_PI * (i + r.uniform(-0.3, 0.3)) / n;
    g.p.push_back(gp_Pnt2d(cx + q * std::cos(t), cy + q * std::sin(t)));
  }
  return g;
}
static void close_up(Ring &g, Rng &r) {
  int n = (int)g.p.size();
  for (int i = 0; i < n; ++i) {
    int j = (i + 1) % n;
    if (r.next() % 4 == 0) {
      gp_Pnt2d m((g.p[i].X() + g.p[j].X()) / 2 + r.uniform(-0.1, 0.1), (g.p[i].Y() + g.p[j].Y()) / 2 + r.uniform(-0.1, 0.1));
      g.sides.push_back(bent({g.p[i], m, g.p[j]}, i, j));
    } else g.sides.push_back(line(g.p[i], g.p[j], i, j));
  }
}

static const char *KINDS[] = {"plain", "cross", "over", "loop", "tail", "notch", "gap", "lack", "holes", "tiny", "eight", "mixed", "seam", "twice"};

static TopoDS_Face face(const Sheet &sh, int kind, Rng &r) {
  std::vector<Ring> rings;
  double vtol = pick(r, {1e-7, 1e-5, 1e-3});
  int n = 3 + (int)(r.next() % 5);
  Ring g = star(r, n, 0.5, 0.95, 0, 0);
  std::string k = KINDS[kind];
  if (k == "cross") std::swap(g.p[r.next() % n], g.p[r.next() % n]);
  if (k == "eight") { g.p.insert(g.p.begin() + n / 2, gp_Pnt2d(0, 0)); g.p.push_back(gp_Pnt2d(0, 0)); }
  if (k == "tail") {
    int i = (int)(r.next() % n);
    gp_Pnt2d a = g.p[i], t(a.X() * 1.4 + r.uniform(-0.1, 0.1), a.Y() * 1.4 + r.uniform(-0.1, 0.1));
    double w = pick(r, {0.0, 1e-6, 1e-4, 1e-3});
    g.p.insert(g.p.begin() + i + 1, {t, gp_Pnt2d(a.X() + w, a.Y() - w)});
  }
  if (k == "notch") {
    int i = (int)(r.next() % n), j = (i + 1) % n;
    double f = r.uniform(0.2, 0.7), w = pick(r, {0.0, 1e-7, 1e-5});
    gp_Pnt2d a = g.p[i], b = g.p[j];
    g.p.insert(g.p.begin() + i + 1, {b, gp_Pnt2d(b.X() + (a.X() - b.X()) * f + w, b.Y() + (a.Y() - b.Y()) * f), gp_Pnt2d(b.X() + 0.3 * (b.Y() - a.Y()), b.Y() - 0.3 * (b.X() - a.X()))});
  }
  if (k == "tiny")
    for (int q = 0; q < 2; ++q) {
      int i = (int)(r.next() % g.p.size());
      double d = pick(r, {1e-9, 1e-7, 1e-6, 1e-5, 1e-4});
      g.p.insert(g.p.begin() + i, gp_Pnt2d(g.p[i].X() + d, g.p[i].Y() - d));
    }
  if (k == "seam") for (auto &q : g.p) q.SetX(q.X() * 1.02);
  close_up(g, r);
  if (k == "loop") {
    int i = (int)(r.next() % g.sides.size());
    Side &s = g.sides[i];
    gp_Pnt2d a = g.p[s.from], b = g.p[s.to];
    gp_Vec2d d(a, b), q(-d.Y(), d.X());
    double z = pick(r, {0.05, 0.15, 1e-3});
    s = bent({a, a.Translated(d * 0.55), a.Translated(d * 0.5 + q * z), a.Translated(d * 0.45), b}, s.from, s.to);
  }
  if (k == "over")
    for (Side &s : g.sides) {
      double d = pick(r, {0.0, 1e-6, 1e-4, 1e-2}) * (s.b - s.a);
      if (!occ::down_cast<Geom2d_Line>(s.c).IsNull()) { s.a -= d * r.uniform(0, 1); s.b += d * r.uniform(0, 1); }
    }
  if (k == "gap" || k == "mixed")
    for (Side &s : g.sides) if (r.next() % 2) s.c = occ::down_cast<Geom2d_Curve>(s.c->Translated(gp_Vec2d(1, -1) * pick(r, {1e-8, 1e-6, 1e-5, 1e-4})));
  if (k == "lack" || k == "mixed") g.sides.erase(g.sides.begin() + r.next() % g.sides.size());
  rings.push_back(g);
  if (k == "holes" || k == "mixed" || r.next() % 5 == 0)
    for (int q = 0; q < 1 + (int)(r.next() % 3); ++q) {
      Ring h = star(r, 3 + (int)(r.next() % 3), 0.1, 0.25, r.uniform(-0.5, 0.5), r.uniform(-0.5, 0.5));
      if (r.next() % 4) std::reverse(h.p.begin(), h.p.end());
      close_up(h, r);
      rings.push_back(h);
    }
  if (k == "twice") {
    Ring h = star(r, 4, 0.2, 0.4, 2.5, 0);
    close_up(h, r);
    rings.push_back(h);
  }

  TopoDS_Face f;
  B.MakeFace(f, sh.s, 1e-7);
  int less = (int)(r.next() % 8);
  auto at = [&](const gp_Pnt2d &p) { return sh.s->Value(sh.u + p.X() * sh.w, sh.v + p.Y() * sh.h); };
  for (Ring &q : rings) {
    std::vector<TopoDS_Vertex> vs;
    for (const gp_Pnt2d &p : q.p) { TopoDS_Vertex v; B.MakeVertex(v, at(p), vtol); vs.push_back(v); }
    if (k == "eight" && &q == &rings[0]) vs.back() = vs[n / 2];
    std::vector<TopoDS_Shape> es;
    for (Side &s : q.sides) {
      // Into the real parameters: the sheet stretches the two directions.
      occ::handle<Geom2d_Curve> c;
      double a = s.a, b = s.b;
      if (!occ::down_cast<Geom2d_Line>(s.c).IsNull()) {
        gp_Pnt2d p = s.c->Value(s.a), t = s.c->Value(s.b);
        p = gp_Pnt2d(sh.u + p.X() * sh.w, sh.v + p.Y() * sh.h);
        t = gp_Pnt2d(sh.u + t.X() * sh.w, sh.v + t.Y() * sh.h);
        if (p.Distance(t) < 1e-13) continue;
        c = new Geom2d_Line(p, gp_Dir2d(gp_Vec2d(p, t)));
        a = 0; b = p.Distance(t);
      } else {
        occ::handle<Geom2d_BSplineCurve> z = occ::down_cast<Geom2d_BSplineCurve>(s.c->Copy());
        for (int i = 1; i <= z->NbPoles(); ++i) z->SetPole(i, gp_Pnt2d(sh.u + z->Pole(i).X() * sh.w, sh.v + z->Pole(i).Y() * sh.h));
        c = z;
      }
      TopoDS_Edge e;
      B.MakeEdge(e);
      B.UpdateEdge(e, c, f, 1e-7);
      B.Add(e, vs[s.from].Oriented(TopAbs_FORWARD));
      B.Add(e, vs[s.to].Oriented(TopAbs_REVERSED));
      B.Range(e, f, a, b);
      if (less != 0) {
        BRepLib::BuildCurve3d(e);
        if (less == 1 && r.next() % 3 == 0) B.UpdateEdge(e, occ::handle<Geom2d_Curve>(), f, 1e-7);
      }
      es.push_back(e);
    }
    if (k == "mixed" || r.next() % 6 == 0)
      for (size_t i = es.size(); i > 1; --i) std::swap(es[i - 1], es[r.next() % i]);
    TopoDS_Wire w;
    B.MakeWire(w);
    for (const auto &e : es) B.Add(w, r.next() % 12 == 0 ? e.Reversed() : e);
    w.Closed(BRep_Tool::IsClosed(w));
    B.Add(f, w);
  }
  return f;
}

int main(int argc, char **argv) {
  if (argc < 2) return 2;
  std::string dir = argv[1];
  int n = argc > 2 ? std::atoi(argv[2]) : 6;
  const char *S[] = {"plane", "cyl", "cone", "sphere", "torus", "spline"};
  uint64_t seed = 77;
  for (int k = 0; k < (int)(sizeof KINDS / sizeof *KINDS); ++k)
    for (int s = 0; s < 6; ++s)
      for (int i = 0; i < n; ++i) {
        Rng r(++seed);
        std::string name = std::string("w_") + KINDS[k] + "_" + S[s] + "_" + std::to_string(i);
        try {
          TopoDS_Shell sh;
          B.MakeShell(sh);
          B.Add(sh, face(sheet(s, r), k, r));
          heal::save(dir + "/" + name + ".brep", heal::text(sh));
        } catch (const Standard_Failure &e) { std::fprintf(stderr, "%s: %s\n", name.c_str(), e.what()); }
      }
}
