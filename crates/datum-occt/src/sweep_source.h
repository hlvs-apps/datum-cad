// The curves of a solid that can border what is seen of it along z: its edges and its folds.
// (First step of sweep_volume.cpp, which describes the whole.)
#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <exception>
#include <functional>
#include <map>
#include <memory>
#include <numeric>
#include <set>
#include <stdexcept>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepLib.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepTools.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <ElCLib.hxx>
#include <Geom2dAPI_Interpolate.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_Curve.hxx>
#include <Geom2d_Line.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <GeomConvert.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_Circle.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Line.hxx>
#include <Geom_Plane.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <IMeshTools_Parameters.hxx>
#include <Poly_PolygonOnTriangulation.hxx>
#include <Poly_Triangulation.hxx>
#include <Standard_Failure.hxx>
#include <TColStd_HArray1OfReal.hxx>
#include <TColgp_Array2OfPnt.hxx>
#include <TColgp_HArray1OfPnt.hxx>
#include <TColgp_HArray1OfPnt2d.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>

namespace datum_occt::sweep {

using Vec2 = std::array<double, 2>;
// What counts as the same place, as straight, as short. All lengths in mm.
struct Options {
  double snap = 1e-8;  // points of the map closer than this are one
  double chord =
      2e-4;  // how far a chord may stray from its curve in the map (less where others are near)
  double gzero = 1e-7;  // a normal whose z is below this is horizontal
  double mesh = 0.02;   // deflection and angle of the mesh that says where to look for points
  double ang = 0.2;
  double fit = 2e-5;        // how far a new curve may be from the surfaces it lies on
  double zeps = 5e-4;       // sheets closer than this meet along their common border
  double lax = 2e-2;        // a sheet that ends short of its border by less is taken to its end
  double small = 2e-4;      // a shorter stretch becomes a point
  double thin = 2e-5;       // and so does one that is narrower than this in the map
  size_t places = 6000000;  // more on all curves together are too many
  bool spread = false;      // how curves that leave a place tangent to each other are kept in order
  int threads = 8;
  bool sketch = false;  // only the layers are asked for, no border: any mesh will do
  bool grown = false;   // the solid was grown: its faces can fold over themselves, and overlap
};
[[noreturn]] inline void fail(const std::string& m) {
  throw std::runtime_error(m);
}
// The solid itself cannot be swept: no other snapping distance helps.
struct Unusable : std::runtime_error {
  using std::runtime_error::runtime_error;
};
// Curves run so close to each other that telling them apart takes too many places.
struct TooFine : std::runtime_error {
  using std::runtime_error::runtime_error;
};
// The solid has a gap along z that the travel does not close.
struct Gap {
  double width;
};

struct Surf {
  TopoDS_Face f;
  Handle(Geom_Surface) s;
  double sign = 1;
  bool side = false, up = false, vp = false, plane = false,
       rect = false;  // rect: the face is the whole patch
  double u0, u1, v0, v1, U0, U1, V0, V1;
  std::vector<gp_Pnt2d> uv;
  std::vector<gp_Pnt> p;
  std::vector<double> g;
  std::vector<signed char> sn;
  std::vector<std::array<int, 3>> t, t0;  // t0: the mesh before slope refinement
  gp_Pnt at(const gp_Pnt2d& q) const { return s->Value(q.X(), q.Y()); }
  // signed z of the outward normal; optionally unnormalised with its gradient
  double normalZ(double u, double v) const {
    gp_Pnt P;
    gp_Vec a, b;
    s->D1(u, v, P, a, b);
    gp_Vec n = a.Crossed(b);
    double m = n.Magnitude();
    if (m > 1e-9 * (a.Magnitude() + b.Magnitude())) return sign * n.Z() / m;
    // a pole or apex has no normal of its own: use the limit along the parameter line into the face
    double hu = (u1 - u0) * 1e-5, hv = (v1 - v0) * 1e-5;
    const double c[4][2] = {{0, hv}, {0, -hv}, {hu, 0}, {-hu, 0}};
    for (auto& q : c) {
      double x = u + q[0], y = v + q[1];
      if (x < u0 - 1e-12 || x > u1 + 1e-12 || y < v0 - 1e-12 || y > v1 + 1e-12) continue;
      s->D1(x, y, P, a, b);
      n = a.Crossed(b);
      m = n.Magnitude();
      if (m > 1e-9 * (a.Magnitude() + b.Magnitude())) return sign * n.Z() / m;
    }
    return 0.;
  }
  double G(double u, double v, double& gu, double& gv, double& m) const {
    gp_Pnt P;
    gp_Vec a, b, aa, bb, ab;
    s->D2(u, v, P, a, b, aa, bb, ab);
    gu = (aa.Crossed(b) + a.Crossed(ab)).Z();
    gv = (ab.Crossed(b) + a.Crossed(bb)).Z();
    gp_Vec n = a.Crossed(b);
    m = n.Magnitude();
    return n.Z();
  }
};
struct CoEdge {
  int face, edge;
  bool rev;
  Handle(Geom2d_Curve) pc;
  std::vector<int> nd;
  std::vector<double> paramAt;
  std::map<int, double> trans;
};
struct EndRef {
  int kind = -1, a = -1;
  double t = 0;
};  // 0 edge parameter, 1 local point of a face
struct SrcEdge {
  int v[2];
  TopoDS_Edge e;
  Handle(Geom_Curve) c;
  double f, l;
  std::vector<int> ce;
};
struct CurveSide {
  int face = -1, sgn = 0;
  Handle(Geom2d_Curve) pc;
  bool left = false;
};
struct Curve {
  int type = 0, edge = -1;
  Handle(Geom_Curve) c;
  double ta, tb;
  std::vector<CurveSide> s;
  std::vector<gp_Pnt2d> uv;
  std::vector<double> ts;
  std::vector<double> base;
  EndRef r[2];
  int g[2] = {-1, -1};
  int lv = 0;
  // An edge of an upright cylinder lies on its circle in the map, also where the kernel's curve is
  // a hair beside it.
  bool held = false;
  // An edge lies on its faces, but the kernel's curve for it is a hair beside them: enough for a
  // seam to come out on the wrong side of an outline that runs along it, and on a steep face a
  // millionth of a mm is much in height. This side's face says where such an edge is.
  int on = -1;
  Vec2 middle{0, 0};
  double radius = 0;
};

struct Tag {
  int k;
  double t0, t1;
};
struct Segment {
  int a, b;
  std::vector<Tag> tags;
};
struct Hit {
  int face;
  double u, v, z;
  int sgn;
};

struct Grid {  // CSR uniform grid of ids
  double x0, y0, h;
  int nx, ny;
  std::vector<int> st, it;
  int cx(double x) const { return std::clamp((int)std::floor((x - x0) / h), 0, nx - 1); }
  int cy(double y) const { return std::clamp((int)std::floor((y - y0) / h), 0, ny - 1); }
  template <class F>
  void build(size_t n, F cells) {  // cells(i, emit(cell))
    st.assign((size_t)nx * ny + 1, 0);
    for (size_t i = 0; i < n; i++) cells(i, [&](int c) { st[c + 1]++; });
    for (size_t i = 1; i < st.size(); i++) st[i] += st[i - 1];
    it.resize(st.back());
    std::vector<int> w(st.begin(), st.end() - 1);
    for (size_t i = 0; i < n; i++) cells(i, [&](int c) { it[w[c]++] = (int)i; });
  }
};
template <class F>
void parallel(size_t n, int nt, F fn) {  // fn(i, thread); chunks are claimed, results are per index
  nt = (int)std::min<size_t>(std::max(1, nt), n / 16 + 1);
  std::atomic<size_t> next{0};
  std::vector<std::exception_ptr> er(nt);
  std::vector<std::thread> th;
  auto run = [&](int k) {
    try {
      for (;;) {
        size_t a = next.fetch_add(16);
        if (a >= n) break;
        for (size_t i = a; i < std::min(n, a + 16); i++) fn(i, k);
      }
    } catch (...) {
      er[k] = std::current_exception();
    }
  };
  for (int k = 1; k < nt; k++) th.emplace_back(run, k);
  run(0);
  for (auto& t : th) t.join();
  for (auto& e : er)
    if (e) std::rethrow_exception(e);
}

struct Source {
  Options options_;
  double travel_ = 0;
  TopoDS_Shape src;
  std::vector<Surf> faces_;
  std::vector<CoEdge> coedges_;
  std::vector<SrcEdge> edges_;
  std::vector<Curve> curves_;
  std::vector<Curve> gapFolds_;  // folds that are never seen: where to look for sheets, no borders
  double X0, Y0, Z0, X1, Y1, Z1, maxlen;
  std::vector<gp_Pnt> ends_;
  std::map<std::pair<int, double>, int> gid;  // shared end points of the curves

  // ---------- source ----------
  void load(const TopoDS_Shape& s) {
    src = s;
    BRepLib::BuildCurves3d(src);
    BRepTools::Clean(src);
    Bnd_Box b;
    BRepBndLib::Add(src, b, false);
    b.Get(X0, Y0, Z0, X1, Y1, Z1);
    maxlen = std::hypot(X1 - X0, Y1 - Y0) / 200.;
    IMeshTools_Parameters mp;
    mp.Deflection = options_.mesh;
    mp.Angle = options_.ang;
    mp.InParallel = true;
    mp.Relative = false;
    mp.MinSize = 1e-5;
    mp.AllowQualityDecrease = false;
    // which faces get a grid of their own
    std::vector<char> laid;
    if (options_.sketch) {
      TopTools_IndexedMapOfShape all;
      TopExp::MapShapes(src, TopAbs_FACE, all);
      laid.assign(all.Extent(), 1);
    } else if (options_.grown) {  // the kernel's mesher does not come back from a face that folds

      TopoDS_Compound rest;
      BRep_Builder B;
      B.MakeCompound(rest);
      TopTools_IndexedMapOfShape all;
      TopExp::MapShapes(src, TopAbs_FACE, all);
      laid.assign(all.Extent(), 1);
      parallel(laid.size(), options_.threads, [&](size_t i, int) {
        Surf S;
        S.f = TopoDS::Face(all(i + 1));
        BRepTools::UVBounds(S.f, S.u0, S.u1, S.v0, S.v1);
        for (TopExp_Explorer q(S.f, TopAbs_EDGE); q.More() && laid[i]; q.Next()) {
          double a, b;
          const auto pc = BRep_Tool::CurveOnSurface(TopoDS::Edge(q.Current()), S.f, a, b);
          laid[i] = !pc.IsNull() && sideOf(S, pc, a, b) >= 0;
        }
      });
      for (size_t i = 0; i < laid.size(); i++)
        if (!laid[i]) B.Add(rest, all(i + 1));
      BRepMesh_IncrementalMesh mesh(rest, mp);
    } else {
      BRepMesh_IncrementalMesh mesh(src, mp);
    }
    TopTools_IndexedMapOfShape fm, em, vm;
    TopExp::MapShapes(src, TopAbs_FACE, fm);
    faces_.resize(fm.Extent());
    for (int i = 0; i < fm.Extent(); i++) {
      Surf& S = faces_[i];
      S.f = TopoDS::Face(fm(i + 1));
      S.s = BRep_Tool::Surface(S.f);
      S.sign = S.f.Orientation() == TopAbs_REVERSED ? -1 : 1;
      if (auto rt = Handle(Geom_RectangularTrimmedSurface)::DownCast(S.s); !rt.IsNull())
        S.s = rt->BasisSurface();
      S.plane = !Handle(Geom_Plane)::DownCast(S.s).IsNull();
      BRepTools::UVBounds(S.f, S.u0, S.u1, S.v0, S.v1);
      S.s->Bounds(S.U0, S.U1, S.V0, S.V1);
      S.up = S.s->IsUPeriodic();
      S.vp = S.s->IsVPeriodic();
      TopLoc_Location l;
      auto T = BRep_Tool::Triangulation(S.f, l);
      // Now and then the mesher leaves out a sound face, and takes it with other settings.
      if (laid.empty() || !laid[i])
        for (const auto& [finer, angle] : {std::pair<double, double>{2.5, 1},
                                           {.5, 1},
                                           {5, 1},
                                           {1, 2.5},
                                           {1, .4},
                                           {.1, .4},
                                           {.02, .1}}) {
          if (!T.IsNull()) break;
          IMeshTools_Parameters other = mp;
          other.Deflection *= finer;
          other.Angle *= angle;
          other.MinSize = 1e-7;
          other.InParallel = false;
          BRepMesh_IncrementalMesh again(S.f, other);
          T = BRep_Tool::Triangulation(S.f, l);
        }
      const bool own = T.IsNull() || !T->HasUVNodes() || (!laid.empty() && laid[i]);
      std::vector<double> gu, gv;
      if (own) layGrid(S, gu, gv);
      int n = own ? 0 : T->NbNodes();
      if (!own) {
        S.uv.resize(n);
        S.p.resize(n);
        S.g.resize(n);
        S.sn.assign(n, 0);
        for (int k = 0; k < n; k++) {
          S.uv[k] = T->UVNode(k + 1);
          S.p[k] = T->Node(k + 1).Transformed(l.Transformation());
        }
        for (int k = 1; k <= T->NbTriangles(); k++) {
          int a, b, c;
          T->Triangle(k).Get(a, b, c);
          S.t.push_back({a - 1, b - 1, c - 1});
        }
      }
      for (TopExp_Explorer q(S.f, TopAbs_EDGE); q.More(); q.Next()) {
        auto e = TopoDS::Edge(q.Current());
        if (BRep_Tool::Degenerated(e)) continue;
        if (e.Orientation() == TopAbs_INTERNAL || e.Orientation() == TopAbs_EXTERNAL) continue;
        int ei = em.FindIndex(e);
        if (!ei) {
          ei = em.Add(e);
          SrcEdge E;
          E.e = TopoDS::Edge(e.Oriented(TopAbs_FORWARD));
          E.c = BRep_Tool::Curve(E.e, E.f, E.l);
          if (E.c.IsNull()) throw Unusable("an edge has no curve");
          while (true) {
            auto tc = Handle(Geom_TrimmedCurve)::DownCast(E.c);
            if (tc.IsNull()) break;
            E.c = tc->BasisCurve();
          }
          TopoDS_Vertex a, b;
          TopExp::Vertices(E.e, a, b);
          if (a.IsNull() || b.IsNull()) throw Unusable("an edge has no end points");
          for (int q = 0; q < 2; q++) {
            int k = vm.FindIndex(q ? b : a);
            if (!k) {
              k = vm.Add(q ? b : a);
              ends_.push_back(BRep_Tool::Pnt(q ? b : a));
            }
            E.v[q] = k - 1;
          }
          gid[{(int)edges_.size(), E.f}] = E.v[0];
          gid[{(int)edges_.size(), E.l}] = E.v[1];
          edges_.push_back(E);
        }
        CoEdge c;
        c.face = i;
        c.edge = ei - 1;
        c.rev = e.Orientation() == TopAbs_REVERSED;
        double a, b2;
        c.pc = BRep_Tool::CurveOnSurface(e, S.f, a, b2);
        if (c.pc.IsNull()) throw Unusable("an edge has no parameter curve");
        edges_[ei - 1].ce.push_back((int)coedges_.size());
        if (own) {
          alongGrid(S, gu, gv, edges_[ei - 1], c);
          coedges_.push_back(c);
          continue;
        }
        auto pg = BRep_Tool::PolygonOnTriangulation(e, T, l);
        if (pg.IsNull() || !pg->HasParameters()) throw Unusable("an edge has no mesh polygon");
        {  // a seam has two polygons: take the one whose nodes lie on this parameter curve
          auto dist = [&](const Handle(Poly_PolygonOnTriangulation) & g) {
            int m = (g->NbNodes() + 1) / 2;
            return c.pc->Value(g->Parameter(m)).Distance(S.uv[g->Node(m) - 1]);
          };
          auto p2 = BRep_Tool::PolygonOnTriangulation(TopoDS::Edge(e.Reversed()), T, l);
          if (!p2.IsNull() && p2->HasParameters() && dist(p2) < dist(pg)) pg = p2;
        }
        for (int k = 1; k <= pg->NbNodes(); k++) {
          c.nd.push_back(pg->Node(k) - 1);
          c.paramAt.push_back(pg->Parameter(k));
        }
        coedges_.push_back(c);
      }
    }
    for (auto& E : edges_)
      if (E.ce.size() != 2) throw Unusable("the part is not a closed manifold solid");
    std::vector<std::vector<int>> fce(faces_.size());
    for (size_t i = 0; i < coedges_.size(); i++) fce[coedges_[i].face].push_back((int)i);
    std::atomic<int> fine{0};
    parallel(faces_.size(), options_.threads, [&](size_t i, int) {
      whole(faces_[i], fce[i]);
      fine += resolve(faces_[i], fce[i]) > 0;
      signs(faces_[i]);
    });
  }
  // The mesher gives up on a face that folds over itself. The mesh only says where to look, so a
  // plain grid over the patch does as well, if all its borders run along the sides of the patch.
  static int sideOf(const Surf& S, const Handle(Geom2d_Curve) & pc, double a, double b) {
    const double tu = 1e-7 * (S.u1 - S.u0), tv = 1e-7 * (S.v1 - S.v0);
    for (int k = 0; k < 4; k++) {
      bool on = true;
      for (int i = 0; i <= 8 && on; i++) {
        const auto q = pc->Value(a + (b - a) * i / 8);
        on = k < 2 ? std::abs(q.X() - (k ? S.u1 : S.u0)) < tu
                   : std::abs(q.Y() - (k == 3 ? S.v1 : S.v0)) < tv;
      }
      if (on) return k;
    }
    return -1;
  }
  void layGrid(Surf& S, std::vector<double>& gu, std::vector<double>& gv) const {
    // As many steps as the turning of the surface asks for: over a few lines each way.
    auto steps = [&](bool alongU) {
      double most = 0;
      const int n = 24;
      for (double w : {.02, .27, .5, .73, .98}) {
        double turn = 0, length = 0;
        gp_Vec was;
        gp_Pnt from;
        for (int i = 0; i <= n; i++) {
          const double t = (i + .01) / (n + .02);
          const double u = S.u0 + (S.u1 - S.u0) * (alongU ? t : w);
          const double v = S.v0 + (S.v1 - S.v0) * (alongU ? w : t);
          gp_Pnt p;
          gp_Vec a, b;
          S.s->D1(u, v, p, a, b);
          const gp_Vec m = a.Crossed(b);
          if (i && m.Magnitude() > 1e-12 && was.Magnitude() > 1e-12) turn += m.Angle(was);
          if (i) length += p.Distance(from);
          was = m;
          from = p;
        }
        most = std::max({most, turn / options_.ang, std::sqrt(length * turn / 8 / options_.mesh)});
      }
      return std::clamp((int)std::ceil(most), 2, options_.sketch ? 48 : 24);
    };
    const int nu = steps(true), nv = steps(false);
    for (int i = 0; i <= nu; i++) gu.push_back(S.u0 + (S.u1 - S.u0) * i / nu);
    for (int i = 0; i <= nv; i++) gv.push_back(S.v0 + (S.v1 - S.v0) * i / nv);
    for (TopExp_Explorer q(S.f, TopAbs_EDGE); q.More(); q.Next()) {
      double a, b;
      const auto pc = BRep_Tool::CurveOnSurface(TopoDS::Edge(q.Current()), S.f, a, b);
      const int k = pc.IsNull() ? -1 : sideOf(S, pc, a, b);
      if (k < 0 && options_.sketch) continue;
      if (k < 0) throw Unusable("a face could not be meshed");
      for (double t : {a, b}) {
        const auto x = pc->Value(t);
        (k < 2 ? gv : gu).push_back(k < 2 ? x.Y() : x.X());
      }
    }
    for (auto* g : {&gu, &gv}) {
      std::sort(g->begin(), g->end());
      const double same = 1e-7 * (g->back() - g->front());
      g->erase(std::unique(g->begin(), g->end(), [&](double x, double y) { return y - x < same; }),
               g->end());
    }
    const int m = (int)gv.size();
    for (double u : gu)
      for (double v : gv) {
        S.uv.push_back(gp_Pnt2d(u, v));
        S.p.push_back(S.s->Value(u, v));
      }
    S.g.resize(S.uv.size());
    S.sn.assign(S.uv.size(), 0);
    for (int i = 0; i + 1 < (int)gu.size(); i++)
      for (int j = 0; j + 1 < m; j++) {
        const int a = i * m + j, b = a + m;
        S.t.push_back({a, b, b + 1});
        S.t.push_back({a, b + 1, a + 1});
      }
  }
  void alongGrid(const Surf& S, const std::vector<double>& gu, const std::vector<double>& gv,
                 const SrcEdge& E, CoEdge& c) const {
    const int k = sideOf(S, c.pc, E.f, E.l), m = (int)gv.size();
    if (k < 0) {
      c.nd = {0, 0};
      c.paramAt = {E.f, E.l};
      return;
    }
    const auto& g = k < 2 ? gv : gu;
    auto along = [&](double t) {
      const auto q = c.pc->Value(t);
      return k < 2 ? q.Y() : q.X();
    };
    const double a = along(E.f), b = along(E.l), same = 1e-6 * (g.back() - g.front());
    for (int i = 0; i < (int)g.size(); i++) {
      if (g[i] < std::min(a, b) - same || g[i] > std::max(a, b) + same) continue;
      double t0 = E.f, t1 = E.l;
      for (int q = 0; q < 60; q++) {
        const double t = (t0 + t1) / 2;
        ((along(t) < g[i]) == (a < b) ? t0 : t1) = t;
      }
      double t = (t0 + t1) / 2;
      if (std::abs(g[i] - a) <= same) t = E.f;
      if (std::abs(g[i] - b) <= same) t = E.l;
      const int last = (int)gu.size() - 1;
      c.nd.push_back(k == 0 ? i : k == 1 ? last * m + i : k == 2 ? i * m : i * m + m - 1);
      c.paramAt.push_back(t);
    }
    if (a > b) {
      std::reverse(c.nd.begin(), c.nd.end());
      std::reverse(c.paramAt.begin(), c.paramAt.end());
    }
  }
  // Split a face's triangles until the normal's z runs nearly straight along every triangle edge
  // that could hide a sign change: a nearly vertical, nearly flat patch gets few triangles from the
  // mesher, whatever its slope does.
  int resolve(Surf& S, const std::vector<int>& ces) {
    S.t0 = S.t;
    S.g.resize(S.p.size());
    for (size_t k = 0; k < S.p.size(); k++) S.g[k] = S.normalZ(S.uv[k].X(), S.uv[k].Y());
    int lv = 0;
    for (; lv < 6 && S.t.size() < 60000; lv++) {
      bool need = false;
      for (auto& t : S.t) {
        for (int j = 0; j < 3 && !need; j++) {
          int a = t[j], b = t[(j + 1) % 3];
          if (a > b && lv) continue;
          double ga = S.g[a], gb = S.g[b];
          if (std::min(std::abs(ga), std::abs(gb)) > .5) continue;
          gp_XY m = (S.uv[a].XY() + S.uv[b].XY()) / 2.;
          double gm = S.normalZ(m.X(), m.Y()), e = std::abs(gm - (ga + gb) / 2),
                 mx = std::max(std::abs(ga), std::abs(gb));
          if (mx < options_.gzero * 10 && std::abs(gm) < options_.gzero * 10) continue;
          bool near = ga * gb <= 0 || gm * ga <= 0 ||
                      std::min({std::abs(ga), std::abs(gb), std::abs(gm)}) < 2 * e;
          need = near && e > .1 * mx;
        }
        if (need) break;
      }
      if (!need) break;
      std::map<std::pair<int, int>, std::pair<int, int>> bd;
      for (int c : ces)
        for (size_t k = 0; k + 1 < coedges_[c].nd.size(); k++)
          bd[std::minmax(coedges_[c].nd[k], coedges_[c].nd[k + 1])] = {c, (int)k};
      std::map<std::pair<int, int>, int> mid;
      auto md = [&](int a, int b) {
        auto key = std::minmax(a, b);
        auto it = mid.find(key);
        if (it != mid.end()) return it->second;
        gp_Pnt2d q((S.uv[a].XY() + S.uv[b].XY()) / 2.);
        auto bi = bd.find(key);
        if (bi != bd.end()) {
          const CoEdge& c = coedges_[bi->second.first];
          q = c.pc->Value((c.paramAt[bi->second.second] + c.paramAt[bi->second.second + 1]) / 2);
        }
        int n = (int)S.uv.size();
        S.uv.push_back(q);
        S.p.push_back(S.at(q));
        S.g.push_back(S.normalZ(q.X(), q.Y()));
        mid[key] = n;
        return n;
      };
      std::vector<std::array<int, 3>> nt;
      nt.reserve(S.t.size() * 4);
      for (auto& t : S.t) {
        int a = md(t[0], t[1]), b = md(t[1], t[2]), c = md(t[2], t[0]);
        nt.push_back({t[0], a, c});
        nt.push_back({a, t[1], b});
        nt.push_back({c, b, t[2]});
        nt.push_back({a, b, c});
      }
      S.t.swap(nt);
      for (int c : ces) {
        auto& C = coedges_[c];
        std::vector<int> nd{C.nd[0]};
        std::vector<double> pr{C.paramAt[0]};
        for (size_t k = 0; k + 1 < C.nd.size(); k++) {
          auto it = mid.find(std::minmax(C.nd[k], C.nd[k + 1]));
          if (it != mid.end()) {
            nd.push_back(it->second);
            pr.push_back((C.paramAt[k] + C.paramAt[k + 1]) / 2);
          }
          nd.push_back(C.nd[k + 1]);
          pr.push_back(C.paramAt[k + 1]);
        }
        C.nd.swap(nd);
        C.paramAt.swap(pr);
      }
    }
    return lv;
  }
  void whole(Surf& S, const std::vector<int>& ces) const {
    if (S.up || S.vp || S.plane) return;
    double su = S.U1 - S.U0, sv = S.V1 - S.V0;
    if (!(su < 1e50) || !(sv < 1e50) || std::abs(S.u0 - S.U0) + std::abs(S.u1 - S.U1) > 1e-7 * su ||
        std::abs(S.v0 - S.V0) + std::abs(S.v1 - S.V1) > 1e-7 * sv)
      return;
    for (int c : ces) {
      const CoEdge& C = coedges_[c];
      const SrcEdge& E = edges_[C.edge];
      int side = 15;
      for (int i = 0; i <= 8; i++) {
        gp_Pnt2d q = C.pc->Value(E.f + (E.l - E.f) * i / 8);
        int m = 0;
        if (std::abs(q.X() - S.U0) < 1e-7 * su) m |= 1;
        if (std::abs(q.X() - S.U1) < 1e-7 * su) m |= 2;
        if (std::abs(q.Y() - S.V0) < 1e-7 * sv) m |= 4;
        if (std::abs(q.Y() - S.V1) < 1e-7 * sv) m |= 8;
        side &= m;
      }
      if (!side) return;
    }
    S.rect = true;
  }
  void signs(Surf& S) {
    std::vector<double> acc(S.p.size(), 0.), cg(S.t.size());
    double mx = 0;
    for (size_t k = 0; k < S.t.size(); k++) {
      auto& t = S.t[k];
      gp_XY c = (S.uv[t[0]].XY() + S.uv[t[1]].XY() + S.uv[t[2]].XY()) / 3.;
      cg[k] = S.normalZ(c.X(), c.Y());
      mx = std::max(mx, std::abs(cg[k]));
      for (int j : t) acc[j] += cg[k];
    }
    for (size_t k = 0; k < S.p.size(); k++) {
      S.g[k] = S.normalZ(S.uv[k].X(), S.uv[k].Y());
      mx = std::max(mx, std::abs(S.g[k]));
    }
    S.side = mx < options_.gzero;
    S.sn.assign(S.p.size(), 0);
    if (S.side) return;
    for (size_t k = 0; k < S.p.size(); k++) {
      double g = std::abs(S.g[k]) < options_.gzero ? acc[k] : S.g[k];
      S.sn[k] = g < 0 ? -1 : 1;
    }
  }
  double edgeNormalZ(const CoEdge& c, double t) const {
    auto q = c.pc->Value(t);
    return faces_[c.face].normalZ(q.X(), q.Y());
  }
  // A rounding that runs into a flat end stands upright all along that border. What its normal does
  // there is what it does just inside: how much the normal's z changes per mm on the way in.
  double inside(const CoEdge& c, double t) const {
    gp_Pnt2d q;
    gp_Vec2d d;
    c.pc->D1(t, q, d);
    const Surf& S = faces_[c.face];
    double gu, gv, m;
    S.G(q.X(), q.Y(), gu, gv, m);
    gp_Pnt p;
    gp_Vec a, b;
    S.s->D1(q.X(), q.Y(), p, a, b);
    const double far = (a * -d.Y() + b * d.X()).Magnitude();  // the step to the left, in mm
    if (m * far < 1e-300) return 0;
    const double g = (-gu * d.Y() + gv * d.X()) / (m * far);
    return c.rev ? -g : g;  // seen from outside the face lies to the left of its border
  }
  double root(const std::function<double(double)>& f, double a, double b) const {
    double fa = f(a), fb = f(b);
    if (std::abs(fa) < 1e-14) return a;
    if (std::abs(fb) < 1e-14) return b;
    if (fa * fb > 0) return std::abs(fa) < std::abs(fb) ? a : b;
    for (int i = 0; i < 80 && std::abs(b - a) > 1e-15 * (std::abs(a) + std::abs(b)); i++) {
      double m = (a + b) / 2;
      if (i % 3) {
        double s = a - fa * (b - a) / (fb - fa);
        if (s > std::min(a, b) && s < std::max(a, b)) m = s;
      }
      double fm = f(m);
      if (fm == 0) return m;
      if (fm * fa < 0) {
        b = m;
        fb = fm;
      } else {
        a = m;
        fa = fm;
      }
      if (std::abs(fm) < 1e-15) return m;
    }
    return std::abs(fa) < std::abs(fb) ? a : b;
  }
  // Which side of an edge has a face so steep all along that the edge must be exactly on it, or -1.
  int steeper(const Curve& k) const {
    double most[2] = {0, 0};
    for (int j = 0; j < 2; j++) {
      const Surf& S = faces_[k.s[j].face];
      if (S.side) return -1;
      for (int i = 0; i < 9; i++) {
        const auto q = k.s[j].pc->Value(k.ta + (k.tb - k.ta) * (i + .5) / 9);
        most[j] = std::max(most[j], std::abs(S.normalZ(q.X(), q.Y())));
      }
    }
    int j = most[1] < most[0];
    if (most[j] >= .05) return -1;
    // A rounding that runs into the face is as steep there: then the one that is no spline.
    auto spline = [&](int i) {
      return !Handle(Geom_BSplineSurface)::DownCast(faces_[k.s[i].face].s).IsNull();
    };
    if (most[1 - j] < 4 * most[j] && spline(j) && !spline(1 - j)) j = 1 - j;
    return j;
  }
  // ---------- candidate curves ----------
  void makeCurves() {
    for (size_t ei = 0; ei < edges_.size(); ei++) {
      auto& E = edges_[ei];
      CoEdge* c[2] = {&coedges_[E.ce[0]], &coedges_[E.ce[1]]};
      auto sgn = [&](int j, size_t k) {
        auto& S = faces_[c[j]->face];
        return S.side ? 0 : (int)S.sn[c[j]->nd[k]];
      };
      bool upright[2] = {false, false};
      for (int j = 0; j < 2; j++) {
        auto& S = faces_[c[j]->face];
        const auto& nd = c[j]->nd;
        if (S.side || !faces_[c[1 - j]->face].side || nd.size() < 3) continue;
        // (a spline that should be upright there is by some 1e-6)
        upright[j] =
            std::all_of(nd.begin(), nd.end(), [&](int k) { return std::abs(S.g[k]) < 1e-5; });
        // A patch of a scan that is nearly flat says nothing there but its noise.
        double most = 0;
        for (double t : c[j]->paramAt) most = std::max(most, std::abs(inside(*c[j], t)));
        upright[j] &= most > 1e-2;
        for (size_t k = 1; k + 1 < nd.size() && upright[j]; k++)
          if (const double g = inside(*c[j], c[j]->paramAt[k]); g != 0)
            S.sn[nd[k]] = g < 0 ? -1 : 1;
      }
      std::vector<double> brk{E.f, E.l};
      std::vector<std::pair<int, double>> tr[2];
      for (int j = 0; j < 2; j++)
        for (size_t k = 0; k + 1 < c[j]->paramAt.size(); k++)
          if (sgn(j, k) * sgn(j, k + 1) < 0) {
            double t = root(
                [&](double x) { return upright[j] ? inside(*c[j], x) : edgeNormalZ(*c[j], x); },
                c[j]->paramAt[k], c[j]->paramAt[k + 1]);
            for (double b : {E.f, E.l})
              if (E.c->Value(b).Distance(E.c->Value(t)) < 1e-6 &&
                  std::abs(b - t) < 0.5 * (E.l - E.f))
                t = b;
            tr[j].push_back({(int)k, t});
          }
      // on a smooth edge both faces turn at the same point
      for (auto& y : tr[1])
        for (auto& x : tr[0])
          if (E.c->Value(x.second).Distance(E.c->Value(y.second)) < 1e-4) {
            y.second = x.second;
            break;
          }
      for (int j = 0; j < 2; j++)
        for (auto& x : tr[j]) {
          c[j]->trans[x.first] = x.second;
          brk.push_back(x.second);
        }
      std::sort(brk.begin(), brk.end());
      brk.erase(std::unique(brk.begin(), brk.end()), brk.end());
      for (size_t q = 0; q + 1 < brk.size(); q++) {
        Curve k;
        k.edge = (int)ei;
        k.c = E.c;
        for (int j = 0; j < 2 && !k.held; j++) {
          auto y = Handle(Geom_CylindricalSurface)::DownCast(faces_[c[j]->face].s);
          if (y.IsNull() || std::abs(y->Axis().Direction().Z()) < 1 - 1e-15) continue;
          k.held = !E.c->IsKind(STANDARD_TYPE(Geom_Line));
          k.middle = {y->Location().X(), y->Location().Y()};
          k.radius = y->Radius();
        }
        k.ta = brk[q];
        k.tb = brk[q + 1];
        for (int z = 0; z < 2; z++) {
          double t = z ? k.tb : k.ta;
          auto it = gid.find({(int)ei, t});
          if (it == gid.end()) {
            it = gid.insert({{(int)ei, t}, (int)ends_.size()}).first;
            ends_.push_back(E.c->Value(t));
          }
          k.g[z] = it->second;
        }
        double m = (k.ta + k.tb) / 2;
        bool any = false;
        for (int j = 0; j < 2; j++) {
          CurveSide s;
          s.face = c[j]->face;
          s.pc = c[j]->pc;
          auto& S = faces_[s.face];
          double g = S.side ? 0 : edgeNormalZ(*c[j], m);
          if (!S.side && std::abs(g) < options_.gzero * 10) {
            size_t b = 0;
            for (size_t r = 0; r < c[j]->paramAt.size(); r++)
              if (std::abs(c[j]->paramAt[r] - m) < std::abs(c[j]->paramAt[b] - m)) b = r;
            g = sgn(j, b);
          }
          s.sgn = S.side ? 0 : (g < 0 ? -1 : 1);
          s.left = s.sgn > 0 ? !c[j]->rev : c[j]->rev;
          any |= s.sgn != 0;
          k.s.push_back(s);
        }
        k.base = {k.ta};
        {
          std::vector<double> kn{E.f, E.l};
          if (auto bs = Handle(Geom_BSplineCurve)::DownCast(E.c); !bs.IsNull())
            for (int z = 1; z <= bs->NbKnots(); z++)
              if (bs->Knot(z) > E.f && bs->Knot(z) < E.l) kn.push_back(bs->Knot(z));
          std::sort(kn.begin(), kn.end());
          int d = !Handle(Geom_Line)::DownCast(E.c).IsNull() ? 1 : options_.grown ? 2 : 8;
          for (size_t z = 0; z + 1 < kn.size(); z++)
            for (int y = z ? 0 : 1; y < d; y++) {
              double t = kn[z] + (kn[z + 1] - kn[z]) * y / d;
              if (t > k.ta + 1e-9 * (E.l - E.f) && t < k.tb - 1e-9 * (E.l - E.f))
                k.base.push_back(t);
            }
        }
        k.base.push_back(k.tb);
        if (k.s[0].face == k.s[1].face)
          k.on = 0;
        else if (faces_.size() <= 5000 && !k.held)
          k.on = steeper(k);
        if (any) curves_.push_back(k);
      }
    }
    std::vector<std::vector<Curve>> sil(faces_.size());
    std::vector<std::map<std::pair<int, int>, std::pair<int, int>>> bm(faces_.size());
    for (size_t i = 0; i < coedges_.size(); i++)
      if (!coedges_[i].trans.empty())
        for (auto& t : coedges_[i].trans) {
          int a = coedges_[i].nd[t.first], b = coedges_[i].nd[t.first + 1];
          bm[coedges_[i].face][std::minmax(a, b)] = {(int)i, t.first};
        }
    parallel(faces_.size(), options_.threads,
             [&](size_t i, int) { silhouettes((int)i, bm[i], sil[i]); });
    for (auto& v : sil) {
      std::map<int, int> loc;
      for (auto& k : v) {
        for (int z = 0; z < 2; z++) {
          auto& r = k.r[z];
          if (r.kind == 0) {
            auto it = gid.find({r.a, r.t});
            if (it == gid.end()) {
              it = gid.insert({{r.a, r.t}, (int)ends_.size()}).first;
              ends_.push_back(edges_[r.a].c->Value(r.t));
            }
            k.g[z] = it->second;
          } else {
            auto it = loc.find(r.a);
            if (it == loc.end()) {
              it = loc.insert({r.a, (int)ends_.size()}).first;
              ends_.push_back(curvePoint(k, z ? k.tb : k.ta));
            }
            k.g[z] = it->second;
          }
        }
        curves_.push_back(k);
      }
    }

    // Where a surface folds with the material outside the fold, its own upper sheet covers the
    // lower one from below and the other way round from above: such a fold bounds a gap, never what
    // is visible from either side.
    {
      std::vector<char> gap(curves_.size(), 0);
      parallel(curves_.size(), options_.threads,
               [&](size_t i, int) { gap[i] = hidden(curves_[i]); });
      size_t w = 0;
      for (size_t i = 0; i < curves_.size(); i++)
        if (!gap[i]) {
          if (w != i) curves_[w] = std::move(curves_[i]);
          w++;
        } else if (curves_[i].type && faces_.size() <= 5000) {
          gapFolds_.push_back(curves_[i]);
        }
      curves_.resize(w);
    }
  }
  void silhouettes(int fi, const std::map<std::pair<int, int>, std::pair<int, int>>& bm,
                   std::vector<Curve>& out) {
    Surf& S = faces_[fi];
    if (S.side) return;
    std::map<std::pair<int, int>, int> id;
    std::vector<gp_Pnt2d> pt;
    std::vector<std::vector<int>> ad;
    std::vector<EndRef> er;
    int locs = 0;
    auto cross = [&](int a, int b) {
      auto key = std::minmax(a, b);
      auto it = id.find(key);
      if (it != id.end()) return it->second;
      gp_Pnt2d q;
      EndRef R;
      auto bi = bm.find(key);
      if (bi != bm.end()) {
        const CoEdge& c = coedges_[bi->second.first];
        double t = c.trans.at(bi->second.second);
        q = c.pc->Value(t);
        R.kind = 0;
        R.a = c.edge;
        R.t = t;
      } else {
        gp_XY A = S.uv[key.first].XY(), D = S.uv[key.second].XY() - A;
        auto g = [&](double x) {
          gp_XY r = A + D * x;
          return S.normalZ(r.X(), r.Y());
        };
        // A border the face stands upright along is no outline: that crosses beside it, inside.
        double from = 0, to = 1;
        for (int end = 0; end < 2; end++) {
          const int k = end ? key.second : key.first;
          if (std::abs(S.g[k]) >= options_.gzero) continue;
          for (double in = 1e-2; in > 1e-8; in /= 4)
            if (const double x = end ? 1 - in : in; g(x) * S.sn[k] > 0) {
              (end ? to : from) = x;
              break;
            }
        }
        const double t = root(g, from, to);
        q = gp_Pnt2d(A + D * t);
      }
      int n = (int)pt.size();
      pt.push_back(q);
      er.push_back(R);
      ad.emplace_back();
      id[key] = n;
      return n;
    };
    for (auto& t : S.t) {
      int e[2], m = 0;
      for (int j = 0; j < 3; j++)
        if (S.sn[t[j]] != S.sn[t[(j + 1) % 3]] && m < 2) e[m++] = cross(t[j], t[(j + 1) % 3]);
      if (m == 2 && e[0] != e[1]) {
        ad[e[0]].push_back(e[1]);
        ad[e[1]].push_back(e[0]);
      }
    }
    std::vector<char> used(pt.size(), 0);
    auto walk = [&](int a, bool closed) {
      std::vector<int> ch{a};
      used[a] = 1;
      int c = a;
      for (;;) {
        int nx = -1;
        for (int b : ad[c])
          if (!used[b]) {
            nx = b;
            break;
          }
        if (nx < 0) break;
        used[nx] = 1;
        ch.push_back(nx);
        c = nx;
      }
      if (closed) ch.push_back(a);
      Curve k;
      k.type = 1;
      k.s.resize(2);
      k.s[0].face = k.s[1].face = fi;
      k.s[0].sgn = -1;
      k.s[1].sgn = 1;
      double len = 0;
      gp_Pnt last;
      for (int c2 : ch) {
        gp_Pnt P = S.at(pt[c2]);
        if (!k.uv.empty()) {
          double d = P.Distance(last);
          if (d < 1e-7) {
            if (c2 == ch.back()) k.uv.back() = pt[c2];
            continue;
          }
          len += d;
        }
        k.uv.push_back(pt[c2]);
        k.ts.push_back(len);
        last = P;
      }
      if (k.uv.size() < 2) return;
      k.ta = 0;
      k.tb = len;
      k.base = k.ts;
      densify(k);
      for (int z = 0; z < 2; z++) {
        k.r[z] = er[z ? ch.back() : ch[0]];
        if (k.r[z].kind != 0) {
          k.r[z].kind = 1;
          if (z && ch.back() == ch[0])
            k.r[1] = k.r[0];
          else
            k.r[z].a = locs++;
        }
      }
      cusps(k, out, locs);
    };
    for (size_t i = 0; i < pt.size(); i++)
      if (!used[i] && ad[i].size() == 1) walk((int)i, false);
    for (size_t i = 0; i < pt.size(); i++)
      if (!used[i] && ad[i].size() == 2) walk((int)i, true);
  }
  // the projected fold turns back at a cusp: keep the two arms as separate curves
  void cusps(Curve& k, std::vector<Curve>& out, int& locs) const {
    sides(k);
    std::vector<double> cut{k.ta};
    size_t n = k.ts.size();
    double pt = 0;
    bool pl = false;
    int m = std::max<int>(1, (int)(24 / n));
    bool first = true;
    std::vector<double> at;
    for (size_t i = 0; i + 1 < n; i++)
      for (int j = 0; j < m; j++) at.push_back(k.ts[i] + (k.ts[i + 1] - k.ts[i]) * (j + .5) / m);
    for (double w = 2e-6; w < .5 * (at[0] - k.ta); w *= 3) at.push_back(k.ta + w);
    for (double w = 2e-6; w < .5 * (k.tb - at[n * m - m - 1]); w *= 3) at.push_back(k.tb - w);
    std::sort(at.begin(), at.end());  // close in on the ends: a cusp may lie right beside one
    for (double t : at) {
      bool l = bendsOut(k, t);
      if (!first && l != pl) {
        double a = pt, b = t;
        for (int q = 0; q < 50; q++) {
          double c = (a + b) / 2;
          if (bendsOut(k, c) == pl)
            a = c;
          else
            b = c;
        }
        cut.push_back((a + b) / 2);
      }
      first = false;
      pl = l;
      pt = t;
    }
    cut.push_back(k.tb);
    if (cut.size() == 2) {
      out.push_back(k);
      return;
    }
    EndRef prev = k.r[0];
    for (size_t c = 0; c + 1 < cut.size(); c++) {
      if (cut[c + 1] - cut[c] < 1e-6 && c + 2 < cut.size()) {
        continue;
      }
      Curve p = k;
      p.r[0] = prev;
      if (c + 2 < cut.size()) {
        p.r[1].kind = 1;
        p.r[1].a = locs++;
        prev = p.r[1];
      }
      p.ts.clear();
      p.uv.clear();
      double a = cut[c], b = cut[c + 1];
      p.ts.push_back(0);
      p.uv.push_back(silUV(k, a));
      for (size_t i = 0; i < n; i++)
        if (k.ts[i] > a + 1e-9 && k.ts[i] < b - 1e-9) {
          p.ts.push_back(k.ts[i] - a);
          p.uv.push_back(k.uv[i]);
        }
      p.ts.push_back(b - a);
      p.uv.push_back(silUV(k, b));
      p.ta = 0;
      p.tb = b - a;
      p.base = p.ts;
      out.push_back(p);
    }
  }
  // sign of (fold curve direction) against (fold side) in xy, from the surface alone
  bool bendsOut(const Curve& k, double t) const {
    const Surf& S = faces_[k.s[0].face];
    auto q = silUV(k, t);
    gp_Pnt P;
    gp_Vec a, b, aa, bb, ab;
    S.s->D2(q.X(), q.Y(), P, a, b, aa, bb, ab);
    double w1, w2, na = a.X() * a.X() + a.Y() * a.Y(), nb = b.X() * b.X() + b.Y() * b.Y(),
                   d = a.X() * b.X() + a.Y() * b.Y();
    if (na > nb) {
      w2 = 1;
      w1 = -d / na;
    } else {
      w1 = 1;
      w2 = -d / std::max(nb, 1e-300);
    }
    gp_Vec ac = aa * (w1 * w1) + ab * (2 * w1 * w2) + bb * (w2 * w2);
    gp_Vec nn = a.Crossed(b);
    return (ac.X() * nn.X() + ac.Y() * nn.Y()) * S.sign > 0;
  }
  bool hidden(const Curve& k) const {
    if (k.type) {
      for (int i = 0; i < 5; i++)
        if (!bendsOut(k, k.ta + (k.tb - k.ta) * (i + .5) / 5)) return false;
      return true;
    }
    if (k.s[0].sgn * k.s[1].sgn >= 0) return false;
    int p = k.s[0].sgn > 0 ? 0 : 1;
    if (k.s[0].left != k.s[1].left) return false;
    for (int i = 0; i < 5; i++) {
      double t = k.ta + (k.tb - k.ta) * (i + .5) / 5;
      gp_Pnt P;
      gp_Vec d;
      k.c->D1(t, P, d);
      double l = std::hypot(d.X(), d.Y());
      if (l < 1e-6 * d.Magnitude()) return false;
      double hx = -d.Y() / l, hy = d.X() / l;
      if (!k.s[0].left) {
        hx = -hx;
        hy = -hy;
      }
      double sl[2];
      for (int j = 0; j < 2; j++) {
        const Surf& S = faces_[k.s[j].face];
        auto q = k.s[j].pc->Value(t);
        gp_Pnt Q;
        gp_Vec a, b;
        S.s->D1(q.X(), q.Y(), Q, a, b);
        gp_Vec n = a.Crossed(b);
        if (std::abs(n.Z()) < 1e-6 * n.Magnitude()) return false;
        sl[j] = -(n.X() * hx + n.Y() * hy) / n.Z();
      }
      if (sl[p] - sl[1 - p] > -1e-3) return false;
    }
    return true;
  }
  gp_Pnt2d silUV(const Curve& k, double t) const {
    if (t <= k.ta) return k.uv.front();
    if (t >= k.tb) return k.uv.back();
    size_t i = std::upper_bound(k.ts.begin(), k.ts.end(), t) - k.ts.begin();
    i = std::clamp<size_t>(i, 1, k.ts.size() - 1);
    double l = (t - k.ts[i - 1]) / (k.ts[i] - k.ts[i - 1]);
    return across(faces_[k.s[0].face], k.uv[i - 1].XY(), k.uv[i].XY(), l, nullptr);
  }
  // the fold point beside the chord a-b: root of the normal's z on the line across the chord (in
  // the surface's own metric)
  gp_Pnt2d across(const Surf& S, const gp_XY& a, const gp_XY& b, double l, bool* ok) const {
    gp_XY q0 = a + (b - a) * l, d = b - a;
    gp_Pnt P;
    gp_Vec u, v;
    S.s->D1(q0.X(), q0.Y(), P, u, v);
    double mu = std::max(u.Magnitude(), 1e-12), mv = std::max(v.Magnitude(), 1e-12);
    double dx = d.X() * mu, dy = d.Y() * mv, len = std::hypot(dx, dy);
    if (len < 1e-300) {
      if (ok) *ok = false;
      return q0;
    }
    gp_XY n(-dy / mu, dx / mv);  // as long as the chord
    double s = 0, lo = -1, hi = 1;
    bool good = false;
    for (int i = 0; i < 40; i++) {
      gp_XY q = q0 + n * s;
      double gu, gv, m, g = S.G(q.X(), q.Y(), gu, gv, m), gs = gu * n.X() + gv * n.Y();
      if (std::abs(g) <= 1e-15 * std::max(m, 1e-30)) {
        good = true;
        break;
      }
      if (gs == 0) break;
      double ds = std::clamp(-g / gs, -.25, .25);
      double ns = std::clamp(s + ds, lo, hi);
      if (std::abs(ns - s) < 1e-15) {
        good = std::abs(g) < 1e-9 * m;
        break;
      }
      s = ns;
    }
    gp_XY q = q0 + n * s;
    if (!S.up) q.SetX(std::clamp(q.X(), S.U0, S.U1));
    if (!S.vp) q.SetY(std::clamp(q.Y(), S.V0, S.V1));
    if (ok) *ok = good && std::abs(s) < .9;
    return q;
  }
  // add points until the fold turns only a little between neighbours
  void densify(Curve& k) const {
    const Surf& S = faces_[k.s[0].face];
    std::vector<gp_Pnt2d> r{k.uv[0]};
    auto turn = [&](const gp_XY& p, const gp_XY& d) {
      double gu, gv, m;
      gp_Pnt P;
      gp_Vec u, v;
      S.s->D1(p.X(), p.Y(), P, u, v);
      S.G(p.X(), p.Y(), gu, gv, m);
      double mu = u.Magnitude(), mv = v.Magnitude(), tx = -gv * mu, ty = gu * mv, cx = d.X() * mu,
             cy = d.Y() * mv, q = std::hypot(tx, ty) * std::hypot(cx, cy);
      return q < 1e-300 ? 0. : std::abs(tx * cy - ty * cx) / q;
    };
    std::function<void(gp_XY, gp_XY, int)> rec = [&](gp_XY a, gp_XY b, int d) {
      gp_XY c = b - a;
      if (d < 10 && S.at(a).Distance(S.at(b)) > 1e-5 && (turn(a, c) > .2 || turn(b, c) > .2)) {
        bool ok;
        gp_Pnt2d m = across(S, a, b, .5, &ok);
        if (ok) {
          rec(a, m.XY(), d + 1);
          rec(m.XY(), b, d + 1);
          return;
        }
      }
      r.push_back(b);
    };
    for (size_t i = 0; i + 1 < k.uv.size(); i++) rec(k.uv[i].XY(), k.uv[i + 1].XY(), 0);
    if (r.size() == k.uv.size()) return;
    k.uv = r;
    k.ts = {0};
    for (size_t i = 1; i < r.size(); i++)
      k.ts.push_back(k.ts.back() + std::max(1e-9, S.at(r[i]).Distance(S.at(r[i - 1]))));
    k.tb = k.ts.back();
    k.base = k.ts;
  }
  gp_Pnt curvePoint(const Curve& k, double t) const {
    if (k.type) return faces_[k.s[0].face].at(silUV(k, t));
    if (k.on >= 0) return faces_[k.s[k.on].face].at(k.s[k.on].pc->Value(t));
    gp_Pnt p = k.c->Value(t);
    if (k.held) {
      const double x = p.X() - k.middle[0], y = p.Y() - k.middle[1],
                   f = k.radius / std::max(1e-300, std::hypot(x, y));
      p.SetCoord(k.middle[0] + x * f, k.middle[1] + y * f, p.Z());
    }
    return p;
  }
  gp_Pnt2d curveUv(const Curve& k, int side, double t) const {
    return k.type ? silUV(k, t) : k.s[side].pc->Value(t);
  }
  // the fold lies on one side of its projected curve all along, cusps included: decide it once, by
  // weight
  void sides(Curve& k) const {
    if (!k.type) return;
    k.lv = 0;
    double w = 0;
    const Surf& S = faces_[k.s[0].face];
    for (int i = 0; i < 15; i++) {
      double t = k.ta + (k.tb - k.ta) * (i + .5) / 15;
      bool l = sheetIsLeft(k, 0, t);
      auto q = silUV(k, t);
      gp_Pnt P;
      gp_Vec a, b, aa, bb, ab;
      S.s->D2(q.X(), q.Y(), P, a, b, aa, bb, ab);
      double na = std::hypot(a.X(), a.Y()), nb = std::hypot(b.X(), b.Y()), w1, w2;
      if (na > nb) {
        w2 = 1;
        w1 = -(a.X() * b.X() + a.Y() * b.Y()) / (na * na);
      } else {
        w1 = 1;
        w2 = -(a.X() * b.X() + a.Y() * b.Y()) / std::max(1e-300, nb * nb);
      }
      gp_Vec ac = aa * (w1 * w1) + ab * (2 * w1 * w2) + bb * (w2 * w2), tz = a * w1 + b * w2;
      double c = std::hypot(ac.X(), ac.Y()) / std::max(1e-300, tz.SquareMagnitude());
      w += l ? c : -c;
    }
    k.lv = w >= 0 ? 1 : -1;
  }
  // which xy side the patch lies on, for increasing t
  bool sheetIsLeft(const Curve& k, int side, double t) const {
    if (!k.type || k.lv) return k.type ? k.lv > 0 : k.s[side].left;
    const Surf& S = faces_[k.s[0].face];
    auto q = silUV(k, t);
    gp_Pnt P;
    gp_Vec a, b, aa, bb, ab;
    S.s->D2(q.X(), q.Y(), P, a, b, aa, bb, ab);
    // null direction of the projected Jacobian
    double w1, w2;
    if (std::hypot(a.X(), a.Y()) > std::hypot(b.X(), b.Y())) {
      w2 = 1;
      w1 = -(a.X() * b.X() + a.Y() * b.Y()) / (a.X() * a.X() + a.Y() * a.Y());
    } else {
      w1 = 1;
      w2 = -(a.X() * b.X() + a.Y() * b.Y()) / std::max(1e-300, b.X() * b.X() + b.Y() * b.Y());
    }
    gp_Vec ac = aa * (w1 * w1) + ab * (2 * w1 * w2) + bb * (w2 * w2);
    double h = (k.tb - k.ta) * 1e-3, t0 = std::max(k.ta, t - h), t1 = std::min(k.tb, t + h);
    gp_Pnt p0 = curvePoint(k, t0), p1 = curvePoint(k, t1);
    return (p1.X() - p0.X()) * ac.Y() - (p1.Y() - p0.Y()) * ac.X() > 0;
  }
};
}  // namespace datum_occt::sweep
