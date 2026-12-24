// The faces, walls and edges of the swept volume, put together to solids.
// (Last step of sweep_volume.cpp, which describes the whole.)
#pragma once

#include "src/sweep_fit.h"

// After the shape types: this header does not include them itself.
#include <BRepLib_CheckCurveOnSurface.hxx>

namespace datum_occt::sweep {

struct Sweeper : Fitter {
  std::vector<std::vector<int>> loops[2];
  std::vector<int> loopreg[2];  // half chains: 2c forward, 2c+1 backward
  // Two points of the map that become one move what ends there by as far as they were apart. On a
  // sheet that stands nearly upright a millionth of a mm sideways can be a hundredth in height. So
  // per point: the places of the sheets that meet there.
  struct Sheet {
    int face;
    gp_Pnt2d q;
  };
  std::vector<std::vector<Sheet>> sheets() {
    std::vector<std::vector<Sheet>> r(mergedInto_.size());
    if (faces_.size() > 5000) return r;
    std::vector<Hit> h;
    for (size_t i = 0; i < chains_.size(); i++) {
      if (dead_[i]) continue;
      const Chain& c = chains_[i];
      for (int m = 0; m < 2; m++)
        for (int side = 0; side < 2; side++) {
          const End& e = c.e[m][side];
          if ((c.kind != 2 && c.s != m) || e.h.face < 0) continue;
          for (int end = 0; end < 2; end++) {
            const double t = end ? c.tb : c.ta;
            auto& here = r[nodeOf(end ? c.vb : c.va)];
            if (e.o.k == c.curve && e.o.k >= 0) {
              here.push_back({e.h.face, curveUv(curves_[c.curve], e.o.ks, t)});
              continue;
            }
            const Vec2 p = curveXy(c.curve, t);
            hits(p[0], p[1], h, contexts_[0], e.h.face);
            for (const Hit& i : h)
              if (i.sgn == (m ? 1 : -1)) here.push_back({e.h.face, {i.u, i.v}});
            if (h.empty()) here.push_back({e.h.face, {e.h.u, e.h.v}});
          }
        }
    }
    return r;
  }
  // Whether the two ends of a stretch that is this wide in the map can become one point.
  // (The edges of a scan are not that exact themselves: there it always may.)
  bool mayMerge(const Chain& c, double wide, const std::vector<std::vector<Sheet>>& at) {
    if (faces_.size() > 5000) return true;
    for (int v : {nodeOf(c.va), nodeOf(c.vb)})
      for (const Sheet& s : at[v])
        if (rise(faces_[s.face], s.q, wide) > 2.5 * options_.small) return false;
    return true;
  }
  int dropPoints() {
    int n = 0;
    const auto steep = sheets();
    for (size_t i = 0; i < chains_.size(); i++)
      if (!dead_[i]) {
        auto& c = chains_[i];
        const Curve& k = curves_[c.curve];
        bool d = c.tb - c.ta <= 1e-12 * (k.tb - k.ta);
        if (!d) {
          double len = 0;
          gp_Pnt p = curvePoint(k, c.ta);
          for (int j = 1; j <= 4; j++) {
            gp_Pnt q = curvePoint(k, c.ta + (c.tb - c.ta) * j / 4);
            len += q.Distance(p);
            p = q;
          }
          d = len < (faces_.size() > 5000 ? 1e-6 : 2e-7);  // shorter is nothing to the kernel
          if (!d) {
            double w = 0;
            Vec2 a = curveXy(c.curve, c.ta);
            for (int j = 1; j <= 8; j++) {
              Vec2 q = curveXy(c.curve, c.ta + (c.tb - c.ta) * j / 8);
              w = std::max(w, std::hypot(q[0] - a[0], q[1] - a[1]));
            }
            d = w < options_.thin && mayMerge(c, w, steep);
          }
        }
        if (d) {
          kill(i);
          n++;
        }
      }
    return n;
  }
  // Stretches without a length join their two ends, and the walk along the borders goes on through
  // them. Where they close a ring, one of them is one too many: it would hide what is attached
  // inside.
  void openRings(int s, std::vector<char>& used) {
    std::map<int, int> to;
    std::function<int(int)> root = [&](int x) {
      if (!to.count(x)) to[x] = x;
      return to[x] == x ? x : to[x] = root(to[x]);
    };
    for (size_t i = 0; i < chains_.size(); i++) {
      if (dead_[i] != 1 || !side(i, s)) continue;
      const int a = root(chains_[i].va), b = root(chains_[i].vb);
      if (a != b) {
        to[a] = b;
        continue;
      }
      for (int v : {chains_[i].va, chains_[i].vb}) {
        auto& l = around_[s][v];
        l.erase(std::remove_if(l.begin(), l.end(), [&](int q) { return q / 2 == (int)i; }),
                l.end());
      }
      used[2 * i] = used[2 * i + 1] = 1;
    }
  }
  void traceLoops() {
    for (int s = 0; s < 2; s++) {
      std::vector<char> used(2 * chains_.size(), 0);
      openRings(s, used);
      for (size_t i = 0; i < 2 * chains_.size(); i++)
        if (!used[i] && side(i / 2, s) && dead_[i / 2] != 2) {
          std::vector<int> l;
          int q = (int)i, r = -1;
          size_t n = 0;
          do {
            used[q] = 1;
            if (!dead_[q / 2]) {
              l.push_back(q);
              int g = leftEnd(q, s).reg;
              if (r < 0) r = g;
            }
            auto& w = around_[s][to(q)];
            auto it = std::find(w.begin(), w.end(), q ^ 1);
            if (it == w.end() || n++ > 2 * chains_.size()) fail("outline chains do not connect");
            q = it == w.begin() ? w.back() : *(it - 1);
          } while (q != (int)i);
          if (l.empty() || leftEnd(l[0], s).h.face < 0) continue;
          loops[s].push_back(l);
          loopreg[s].push_back(r);
        }
    }
  }
  const Fitted& curve(int c, int s, bool left) const {
    const Chain& q = chains_[c];
    if (q.kind == 0) return q.lo;
    if (q.kind == 2) return s ? q.hi : q.lo;
    bool ext = left == q.insideLeft;
    return (s == 0) == ext ? q.lo : q.hi;
  }
  int pcIndex(int c, bool left) const { return chains_[c].kind == 0 && !left ? 1 : 0; }
  // ---------- faces, walls and edges ----------
  TopoDS_Shape result;
  std::vector<std::array<int, 4>>
      chainVertices_;  // chain -> vertex of lo start, lo end, hi start, hi end
  std::vector<gp_Pnt> vertexPoint_;
  std::vector<double> vertexTolerance_;
  std::vector<TopoDS_Vertex> vertex_;
  std::vector<std::vector<int>> nodeVertices_;  // node -> its vertices by z
  double shift(int c, bool hi) const {
    return chains_[c].kind == 2 ? (hi ? travel_ : 0) : (chains_[c].s ? travel_ : 0);
  }
  void makeVertices() {
    size_t n = chains_.size();
    std::vector<int> uf(4 * n);
    std::iota(uf.begin(), uf.end(), 0);
    std::function<int(int)> fd = [&](int x) {
      while (uf[x] != x) x = uf[x] = uf[uf[x]];
      return x;
    };
    auto un = [&](int a, int b) {
      a = fd(a);
      b = fd(b);
      if (a != b) uf[std::max(a, b)] = std::min(a, b);
    };
    auto slot = [&](int q, int s, bool atEnd) {
      int c = q / 2;
      bool left = !(q & 1);
      const Fitted& g = curve(c, s, left);
      int hi = &g == &chains_[c].hi;
      bool e = (q & 1) ? !atEnd : atEnd;
      return 4 * c + 2 * hi + e;
    };
    for (int s = 0; s < 2; s++)
      for (auto& l : loops[s])
        for (size_t i = 0; i < l.size(); i++) {
          int a = slot(l[i], s, true), b = slot(l[(i + 1) % l.size()], s, false);
          auto pq = [&](int k) {
            const Chain& c = chains_[k / 4];
            const Fitted& g = (k & 2) ? c.hi : c.lo;
            return (k & 1) ? g.b : g.a;
          };
          // (Seen edge on, two places of the map that are one can be further apart than that.)
          if (pq(a).Distance(pq(b)) < (faces_.size() > 5000 ? 1 : 2.5) * options_.small) un(a, b);
        }
    auto pt = [&](int k) {
      const Chain& c = chains_[k / 4];
      const Fitted& g = (k & 2) ? c.hi : c.lo;
      gp_Pnt p = (k & 1) ? g.b : g.a;
      p.SetZ(p.Z() + shift(k / 4, k & 2));
      return p;
    };
    std::vector<std::vector<int>> at(map_.points.size());
    for (size_t c = 0; c < n; c++)
      if (!dead_[c])
        for (int k = 0; k < (chains_[c].kind ? 4 : 2); k++)
          at[nodeOf((k & 1) ? chains_[c].vb : chains_[c].va)].push_back(4 * (int)c + k);
    chainVertices_.assign(n, {-1, -1, -1, -1});
    nodeVertices_.assign(map_.points.size(), {});
    for (size_t v = 0; v < at.size(); v++) {
      auto& q = at[v];
      if (q.empty()) continue;
      std::sort(q.begin(), q.end(), [&](int a, int b) {
        double x = pt(a).Z(), y = pt(b).Z();
        return x != y ? x < y : a < b;
      });
      for (size_t i = 0; i + 1 < q.size(); i++)
        if (pt(q[i + 1]).Z() - pt(q[i]).Z() < 1e-5) un(q[i], q[i + 1]);
      std::map<int, int> id;
      for (int k : q) {
        int r = fd(k);
        if (!id.count(r)) {
          id[r] = (int)vertexPoint_.size();
          vertexPoint_.push_back(pt(k));
          vertexTolerance_.push_back(0);
          nodeVertices_[v].push_back(id[r]);
        }
        chainVertices_[k / 4][k & 3] = id[r];
      }
      for (auto& r : id) {
        gp_XYZ m(0, 0, 0);
        int c = 0;
        for (int k : q)
          if (fd(k) == r.first) {
            m += pt(k).XYZ();
            c++;
          }
        m /= c;
        {
          double st = 0;
          for (int k : q)
            if (fd(k) == r.first) {
              const Chain& h = chains_[k / 4];
              const Fitted& g = (k & 2) ? h.hi : h.lo;
              gp_Pnt P;
              gp_Vec d;
              g.c->D1((k & 1) ? g.t1 : g.t0, P, d);
              double x = std::hypot(d.X(), d.Y()), w = x > 0 ? std::abs(d.Z()) / x : 1e300;
              if (w > st && w > 10) {
                st = w;
                m = pt(k).XYZ();
              }
            }
        }
        double t = 0;  // a steep curve ends exactly on the vertical edge below or above it
        for (int k : q)
          if (fd(k) == r.first) t = std::max(t, (pt(k).XYZ() - m).Modulus());
        vertexPoint_[r.second] = m;
        vertexTolerance_[r.second] = t;
      }
      std::sort(nodeVertices_[v].begin(), nodeVertices_[v].end(),
                [&](int a, int b) { return vertexPoint_[a].Z() < vertexPoint_[b].Z(); });
    }
    BRep_Builder B;
    vertex_.resize(vertexPoint_.size());
    for (size_t i = 0; i < vertexPoint_.size(); i++)
      B.MakeVertex(vertex_[i], vertexPoint_[i], std::max(1e-7, vertexTolerance_[i] * 1.01 + 1e-9));
  }
  struct Use {
    TopoDS_Edge e;
    bool fwd;
    gp_Pnt2d a, b;
    bool has2d;
    int va, vb, node;
  };
  TopoDS_Edge edge(const Handle(Geom_Curve) & c, double t0, double t1, int a, int b, double tol) {
    BRep_Builder B;
    TopoDS_Edge e;
    B.MakeEdge(e, c, std::max(1e-7, tol));
    B.Add(e, vertex_[a].Oriented(TopAbs_FORWARD));
    B.Add(e, vertex_[b].Oriented(TopAbs_REVERSED));
    B.Range(e, t0, t1);
    return e;
  }
  // The loops of one region of map `s`, as the faces they bound: mostly one, but a wall that was
  // joined to the crossing beside it can cut a region in two. A face has one loop round it, and its
  // holes.
  std::vector<std::vector<int>> facesOf(int s, const std::vector<int>& ids) const {
    if (ids.size() < 2) return {ids};
    std::vector<std::vector<Vec2>> line(ids.size());
    std::vector<double> area(ids.size(), 0.);
    int round = 0;
    for (size_t i = 0; i < ids.size(); i++) {
      for (int q : loops[s][ids[i]]) {
        const Chain& c = chains_[q / 2];
        const double a = q & 1 ? c.tb : c.ta, b = q & 1 ? c.ta : c.tb;
        for (int j = 0; j < 16; j++) line[i].push_back(curveXy(c.curve, a + (b - a) * j / 16));
      }
      const Vec2 o = line[i][0];
      for (size_t j = 0; j < line[i].size(); j++) {
        const Vec2 &p = line[i][j], &n = line[i][(j + 1) % line[i].size()];
        area[i] += ((p[0] - o[0]) * (n[1] - o[1]) - (n[0] - o[0]) * (p[1] - o[1])) / 2;
      }
      // A slit is walked along both its sides: it has no area, whatever the sum says.
      std::map<int, int> once;
      for (int q : loops[s][ids[i]]) once[q / 2]++;
      if (std::all_of(once.begin(), once.end(), [](auto& c) { return c.second == 2; })) area[i] = 0;
      round += area[i] > 0;
    }
    if (round < 2) return {ids};
    std::vector<std::vector<int>> r;
    std::vector<size_t> outer;
    for (size_t i = 0; i < ids.size(); i++)
      if (area[i] > 0) {
        r.push_back({ids[i]});
        outer.push_back(i);
      }
    for (size_t i = 0; i < ids.size(); i++) {
      if (area[i] > 0) continue;
      const Vec2 p = line[i][line[i].size() / 2];
      int in = -1;  // the smallest one round it
      for (size_t k = 0; k < outer.size(); k++) {
        const auto& l = line[outer[k]];
        bool inside = false;
        for (size_t j = 0; j < l.size(); j++) {
          const Vec2 &a = l[j], &b = l[(j + 1) % l.size()];
          if ((a[1] > p[1]) != (b[1] > p[1]) &&
              p[0] < a[0] + (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1]))
            inside = !inside;
        }
        if (inside && (in < 0 || area[outer[k]] < area[outer[in]])) in = (int)k;
      }
      if (in < 0) fail("a hole of a face lies outside it");
      r[in].push_back(ids[i]);
    }
    return r;
  }
  void makeFaces() {
    BRep_Builder B;
    size_t n = chains_.size();
    std::vector<std::array<TopoDS_Edge, 2>> E(n);
    TopLoc_Location id;
    gp_Vec up(0, 0, travel_);
    auto mk = [&](size_t c, bool hi) {
      const Fitted& g = hi ? chains_[c].hi : chains_[c].lo;
      double z = shift((int)c, hi);
      Handle(Geom_Curve) q =
          z == 0 ? g.c : Handle(Geom_Curve)::DownCast(g.c->Translated(gp_Vec(0, 0, z)));
      double tol = g.dev * 1.5;
      const Curve& k = curves_[chains_[c].curve];
      if (!k.type) tol = std::max(tol, BRep_Tool::Tolerance(edges_[k.edge].e));
      return edge(q, g.t0, g.t1, chainVertices_[c][2 * hi], chainVertices_[c][2 * hi + 1], tol);
    };
    for (size_t c = 0; c < n; c++)
      if (!dead_[c]) {
        E[c][0] = mk(c, false);
        if (chains_[c].kind) E[c][1] = mk(c, true);
      }
    std::vector<TopoDS_Face> fs;
    std::vector<std::vector<int>> fe;  // faces and their edge keys for connectivity
    std::vector<int> cc;               // chain -> face group later
    struct VE {
      TopoDS_Edge first;
      int second;
      int dir;
    };
    std::map<std::pair<int, int>, std::vector<VE>> ve;
    auto vert = [&](int a, int b, int dir) {
      auto& q = ve[{a, b}];
      for (auto& x : q)
        if (x.second == 1 && x.dir == -dir) {
          x.second++;
          return x.first;
        }
      double h = vertexPoint_[a].Distance(vertexPoint_[b]);
      TopoDS_Edge e =
          edge(new Geom_Line(vertexPoint_[a], gp_Dir(gp_Vec(vertexPoint_[a], vertexPoint_[b]))), 0,
               h, a, b, 1e-7);
      q.push_back({e, 1, dir});
      return e;
    };
    // region faces
    for (int s = 0; s < 2; s++) {
      std::map<int, std::vector<int>> byr;
      for (size_t i = 0; i < loops[s].size(); i++) byr[loopreg[s][i]].push_back((int)i);
      std::vector<std::vector<int>> bounds;
      for (auto& r : byr)
        for (auto& face : facesOf(s, r.second)) bounds.push_back(face);
      for (auto& r : bounds) {
        const Hit& l = leftEnd(loops[s][r[0]][0], s).h;
        const Surf& S = faces_[l.face];
        Handle(Geom_Surface) sf =
            Handle(Geom_Surface)::DownCast(s ? S.s->Translated(up) : S.s->Copy());
        TopoDS_Face f;
        B.MakeFace(f, sf, BRep_Tool::Tolerance(S.f));
        bool rev = (S.sign * (s ? 1 : -1)) < 0;  // wire runs against the map direction
        std::map<const TopoDS_TShape*, std::pair<Handle(Geom2d_Curve), bool>> along;
        for (int li : r) {
          std::vector<Use> u;
          for (int q : loops[s][li]) {
            int c = q / 2;
            bool left = !(q & 1);
            const Fitted& g = curve(c, s, left);
            int hi = &g == &chains_[c].hi, pi = pcIndex(c, left);
            Use x;
            x.e = E[c][hi];
            x.fwd = left;
            x.a = left ? g.qa[pi] : g.qb[pi];
            x.b = left ? g.qb[pi] : g.qa[pi];
            x.has2d = !g.pc[pi].IsNull();
            {
              int e0 = left ? 0 : 1;
              x.va = chainVertices_[c][2 * hi + e0];
              x.vb = chainVertices_[c][2 * hi + 1 - e0];
              x.node = nodeOf(left ? chains_[c].vb : chains_[c].va);
            }
            if (!S.plane && x.has2d) {
              bool twice = chains_[c].kind == 0 && chains_[c].e[s][0].reg == chains_[c].e[s][1].reg;
              double tol = BRep_Tool::Tolerance(x.e);
              if (!twice)
                B.UpdateEdge(x.e, g.pc[pi], sf, id, tol);
              else if (left) {
                if (rev)
                  B.UpdateEdge(x.e, g.pc[1], g.pc[0], sf, id, tol);
                else
                  B.UpdateEdge(x.e, g.pc[0], g.pc[1], sf, id, tol);
              }
            }
            u.push_back(x);
          }
          TopoDS_Wire w;
          B.MakeWire(w);
          std::vector<TopoDS_Shape> es;
          for (size_t i = 0; i < u.size(); i++) {
            es.push_back(u[i].e.Oriented(u[i].fwd != rev ? TopAbs_FORWARD : TopAbs_REVERSED));
            const Use& y = u[(i + 1) % u.size()];
            if (u[i].vb !=
                y.va) {  // the two curves end above each other: go up or down along the surface
              auto& lv = nodeVertices_[u[i].node];
              auto p = std::find(lv.begin(), lv.end(), u[i].vb),
                   q = std::find(lv.begin(), lv.end(), y.va);
              if (p == lv.end() || q == lv.end()) fail("a face's border does not close");
              bool upw = p < q;
              gp_Pnt2d a = u[i].b, b = y.a;
              auto uvat = [&](double z) {
                if (S.plane) return a;
                double lo = 0, hi2 = 1;
                for (int it = 0; it < 50; it++) {
                  double f = (lo + hi2) / 2;
                  gp_Pnt2d w(a.XY() + (b.XY() - a.XY()) * f);
                  double zz = S.at(w).Z() + (s ? travel_ : 0);
                  if ((zz < z) == upw)
                    lo = f;
                  else
                    hi2 = f;
                }
                return gp_Pnt2d(a.XY() + (b.XY() - a.XY()) * (lo + hi2) / 2);
              };
              gp_Pnt2d w0 = a;
              for (auto k = p; k != q;) {
                auto n2 = upw ? k + 1 : k - 1;
                const int dir = (upw ? 1 : -1) * (s ? 1 : -1);
                TopoDS_Edge e = upw ? vert(*k, *n2, dir) : vert(*n2, *k, dir);
                gp_Pnt2d w1 = n2 == q ? b : uvat(vertexPoint_[*n2].Z());
                if (!S.plane) {
                  gp_Pnt2d c0 = upw ? w0 : w1, c1 = upw ? w1 : w0;
                  double h = vertexPoint_[*k].Distance(vertexPoint_[*n2]);
                  TColgp_Array1OfPnt2d pl(1, 2);
                  pl(1) = c0;
                  pl(2) = c1;
                  TColStd_Array1OfReal kn(1, 2);
                  kn(1) = 0;
                  kn(2) = h;
                  TColStd_Array1OfInteger mu(1, 2);
                  mu.Init(2);
                  double d = 0;
                  gp_Pnt A0 = vertexPoint_[upw ? *k : *n2], A1 = vertexPoint_[upw ? *n2 : *k];
                  for (int j = 0; j <= 8; j++) {
                    double f = j / 8.;
                    gp_Pnt P = S.at(gp_Pnt2d(c0.XY() + (c1.XY() - c0.XY()) * f));
                    P.SetZ(P.Z() + (s ? travel_ : 0));
                    d = std::max(d, P.Distance(gp_Pnt(A0.XYZ() + (A1.XYZ() - A0.XYZ()) * f)));
                  }
                  Handle(Geom2d_Curve) pc = new Geom2d_BSplineCurve(pl, kn, mu, 1);
                  if (d > BRep_Tool::Tolerance(e)) B.UpdateEdge(e, d * 1.05 + 1e-9);
                  // A face that goes round a seam goes along it twice, on either side of its
                  // surface's parameters.
                  const bool forward = upw != rev;
                  auto was = along.find(e.TShape().get());
                  if (was == along.end()) {
                    along[e.TShape().get()] = {pc, forward};
                    B.UpdateEdge(e, pc, sf, id, BRep_Tool::Tolerance(e));
                  } else if (was->second.second != forward) {
                    B.UpdateEdge(e, forward ? pc : was->second.first,
                                 forward ? was->second.first : pc, sf, id, BRep_Tool::Tolerance(e));
                  }
                }
                es.push_back(e.Oriented(upw != rev ? TopAbs_FORWARD : TopAbs_REVERSED));
                w0 = w1;
                k = n2;
              }
              continue;
            }
            if (S.plane) continue;
            double gap = u[i].b.Distance(y.a), rg = std::max(S.u1 - S.u0, S.v1 - S.v0);
            if (gap > 1e-3 * rg) {
              // A pole or an apex, or a place so near one that the two became one corner: without
              // an edge for it the border is open in the face's own parameters, and the kernel
              // takes the face for all of its surface.
              const gp_Pnt p = S.at(u[i].b);
              double far = 0;
              for (double w : {.25, .5, .75, 1.})
                far =
                    std::max(far, p.Distance(S.at(gp_Pnt2d(u[i].b.XY() * (1 - w) + y.a.XY() * w))));
              if (far < 1e-3) {
                gp_Pnt2d a = u[i].b, b = y.a;
                if (rev) std::swap(a, b);
                gp_Vec2d d(a, b);
                TopoDS_Edge de;
                B.MakeEdge(de);
                B.UpdateEdge(de, new Geom2d_Line(a, gp_Dir2d(d)), sf, id, far + 1e-7);
                TopoDS_Vertex V =
                    TopExp::LastVertex(u[i].fwd ? u[i].e : TopoDS::Edge(u[i].e.Reversed()), true);
                B.Add(de, V.Oriented(TopAbs_FORWARD));
                B.Add(de, V.Oriented(TopAbs_REVERSED));
                B.Range(de, 0, d.Magnitude());
                B.Degenerated(de, true);
                es.push_back(de.Oriented(TopAbs_FORWARD));
              } else if (p.Distance(S.at(y.a)) > 2e-3) {
                fail("a face's border jumps");
              }
            }
          }
          if (rev) std::reverse(es.begin(), es.end());
          for (auto& e : es) B.Add(w, e);
          w.Closed(true);
          B.Add(f, w);
        }
        if (S.sign < 0) f.Orientation(TopAbs_REVERSED);
        fs.push_back(f);
      }
    }
    // walls
    size_t nwall = 0;
    std::vector<int> wallof;
    for (size_t c = 0; c < n; c++)
      if (!dead_[c] && chains_[c].kind) {
        Chain& q = chains_[c];
        double z = q.kind == 1 && q.s ? travel_ : 0;
        Handle(Geom_Surface) sf =
            Handle(Geom_Surface)::DownCast(z ? q.w.S->Translated(gp_Vec(0, 0, z)) : q.w.S->Copy());
        TopoDS_Face f;
        B.MakeFace(f, sf, 1e-7);
        bool pl = q.w.kind == 0;
        for (int hi = 0; hi < 2; hi++) {
          const Fitted& g = hi ? q.hi : q.lo;
          if (!pl) B.UpdateEdge(E[c][hi], g.pc[1], sf, id, BRep_Tool::Tolerance(E[c][hi]));
        }
        bool upw[2] = {true, true};  // from the lower to the upper curve; at a tip the two may have
                                     // changed places by less than their tolerance
        auto col = [&](int end) {
          std::vector<TopoDS_Edge> r;
          int a = chainVertices_[c][end], b = chainVertices_[c][2 + end];
          if (a == b) return r;
          auto& lv = nodeVertices_[nodeOf(end ? q.vb : q.va)];
          auto i = std::find(lv.begin(), lv.end(), a), j = std::find(lv.begin(), lv.end(), b);
          if (i == lv.end() || j == lv.end()) fail("a wall's border does not close");
          upw[end] = i < j;
          for (; i != j;) {
            auto k = upw[end] ? i + 1 : i - 1;
            const int dir = (upw[end] ? 1 : -1) * (end ? 1 : -1) * (q.insideLeft ? 1 : -1);
            r.push_back(upw[end] ? vert(*i, *k, dir) : vert(*k, *i, dir));
            i = k;
          }
          return r;
        };
        std::vector<TopoDS_Edge> r = col(1), l = col(0);
        double t[2] = {q.ta, q.tb};
        auto pcv = [&](const TopoDS_Edge& e, int end) {
          gp_Pnt p = BRep_Tool::Pnt(TopExp::FirstVertex(e));
          gp_Pnt2d a = q.w.uv(t[end], gp_Pnt(p.X(), p.Y(), p.Z() - z));
          return Handle(Geom2d_Curve)(new Geom2d_Line(a, gp_Dir2d(0, 1)));
        };
        if (!pl)
          for (int end = 0; end < 2; end++)
            for (auto& e : end ? r : l) {
              bool both = false;
              for (auto& x : end ? l : r) both |= x.IsSame(e);
              double tl = std::max(1e-7, 1e-7);
              if (both) {
                if (end) {
                  if (q.w.flip)
                    B.UpdateEdge(e, pcv(e, 0), pcv(e, 1), sf, id, tl);
                  else
                    B.UpdateEdge(e, pcv(e, 1), pcv(e, 0), sf, id, tl);
                }
              } else
                B.UpdateEdge(e, pcv(e, end), sf, id, tl);
            }
        for (int end = 0; end < 2; end++)
          for (auto& e : end ? r : l) {
            TopoDS_Vertex x, y;
            TopExp::Vertices(e, x, y);
            double d = 0;
            for (auto& vv : {x, y}) {
              gp_Pnt p = BRep_Tool::Pnt(vv);
              gp_Pnt2d w = q.w.uv(t[end], gp_Pnt(p.X(), p.Y(), p.Z() - z));
              d = std::max(d, sf->Value(w.X(), w.Y()).Distance(p));
            }
            if (d > BRep_Tool::Tolerance(e)) B.UpdateEdge(e, d * 1.05 + 1e-9);
          }
        std::vector<TopoDS_Shape> es{E[c][0].Oriented(TopAbs_FORWARD)};
        for (auto& e : r) es.push_back(e.Oriented(upw[1] ? TopAbs_FORWARD : TopAbs_REVERSED));
        es.push_back(E[c][1].Oriented(TopAbs_REVERSED));
        for (size_t i = l.size(); i-- > 0;)
          es.push_back(l[i].Oriented(upw[0] ? TopAbs_REVERSED : TopAbs_FORWARD));
        if (q.w.flip) {
          std::reverse(es.begin(), es.end());
          for (auto& e : es) e.Reverse();
        }
        TopoDS_Wire w;
        B.MakeWire(w);
        for (auto& e : es) B.Add(w, e);
        w.Closed(true);
        B.Add(f, w);  // the natural normal points right of the curve (left when flipped)
        bool outRight = q.insideLeft, natRight = !q.w.flip;
        if (outRight != natRight) f.Orientation(TopAbs_REVERSED);
        fs.push_back(f);
        nwall++;
        wallof.push_back((int)c);
      }
    int odd = 0;
    for (auto& q : ve)
      for (auto& x : q.second) odd += x.second != 2;

    for (auto& f : fs)
      for (TopExp_Explorer x(f, TopAbs_EDGE); x.More(); x.Next()) {
        auto e = TopoDS::Edge(x.Current());
        double t = BRep_Tool::Tolerance(e);
        for (TopExp_Explorer v(e, TopAbs_VERTEX); v.More(); v.Next())
          if (BRep_Tool::Tolerance(TopoDS::Vertex(v.Current())) < t)
            B.UpdateVertex(TopoDS::Vertex(v.Current()), t);
      }

    // shells by shared edges
    TopTools_IndexedMapOfShape em;
    std::vector<int> uf(fs.size()), own;
    std::iota(uf.begin(), uf.end(), 0);
    std::function<int(int)> fd = [&](int x) {
      while (uf[x] != x) x = uf[x] = uf[uf[x]];
      return x;
    };
    for (size_t i = 0; i < fs.size(); i++)
      for (TopExp_Explorer x(fs[i], TopAbs_EDGE); x.More(); x.Next()) {
        int k = em.Add(x.Current());
        if (k > (int)own.size())
          own.push_back((int)i);
        else {
          int a = fd((int)i), b = fd(own[k - 1]);
          if (a != b) uf[std::max(a, b)] = std::min(a, b);
        }
      }
    std::map<int, TopoDS_Shell> sh;
    for (size_t i = 0; i < fs.size(); i++) {
      int r = fd((int)i);
      if (!sh.count(r)) B.MakeShell(sh[r]);
      B.Add(sh[r], fs[i]);
    }
    std::vector<TopoDS_Solid> so;
    for (auto& x : sh) {
      x.second.Closed(true);
      TopoDS_Solid S;
      B.MakeSolid(S);
      B.Add(S, x.second);
      so.push_back(S);
    }
    if (so.empty()) fail("the sweep is empty");
    if (so.size() == 1)
      result = so[0];
    else {
      TopoDS_Compound c;
      B.MakeCompound(c);
      for (auto& x : so) B.Add(c, x);
      result = c;
    }
  }
  TopoDS_Shape run(const TopoDS_Shape& s, double travel) {
    travel_ = travel;
    load(s);
    makeCurves();
    arrange();
    makeLocator();
    labelRegions();
    labelSlivers();
    relabelThin();
    findBorders();
    if (needed_ > travel_ + 1e-6) throw Gap{needed_};
    makeChains();
    splitJunctions();
    placeNodes();
    // Ends that move to a common point can leave nothing of a short stretch between two of them.
    for (int k = 0; k < 6 && dropPoints(); k++) {
      moveToNodes();
      alignParams();
    }
    geometryLive();
    if (const auto w = joinEnds(); !w.empty()) computeAnew(w);
    if (const auto w = trimOverlaps(); !w.empty()) computeAnew(w);
    for (int k = 0; k < 3; k++) {
      const auto w = divideCrossed();
      if (w.empty()) break;
      computeAnew(w);
    }
    for (int k = 0; k < 6 && dropTiny(); k++) computeAnew(moveToNodes());
    traceLoops();
    makeVertices();
    makeFaces();
    return result;
  }
  // The curves of the chains that `which` names, after their ends moved. What has no length left is
  // dropped first: no curve goes through a single point.
  void computeAnew(std::vector<char> which) {
    for (int k = 0; k < 6 && dropPoints(); k++) {
      const auto moved = moveToNodes();
      for (size_t i = 0; i < which.size(); i++) which[i] |= moved[i];
    }
    for (size_t i = 0; i < chains_.size(); i++)
      if (which[i]) chains_[i].flat = false;
    geometry(&which);
    dropFlat(which);
  }
  // Where a face passes through an edge of the solid by less than the edge is exact, the borders of
  // the wall between them cross. Divide the wall there: one part has no height, the other is a
  // wall. Returns the chains to compute anew, nothing if there are none.
  std::vector<char> divideCrossed() {
    std::vector<char> w(chains_.size(), 0);
    const size_t n = chains_.size();
    for (size_t i = 0; i < n; i++) {
      const double t = chains_[i].split;
      chains_[i].split = NAN;
      if (dead_[i] || chains_[i].kind != 1 || chains_[i].flat || std::isnan(t)) continue;
      const double most = chains_[i].tb - chains_[i].ta;
      if (t < chains_[i].ta + 1e-6 * most || t > chains_[i].tb - 1e-6 * most) continue;
      const Vec2 from = curveXy(chains_[i].curve, chains_[i].ta),
                 to = curveXy(chains_[i].curve, chains_[i].tb);
      if (std::hypot(to[0] - from[0], to[1] - from[1]) < options_.small) continue;
      const int m = chains_[i].s, v = (int)map_.points.size(), j = (int)chains_.size();
      const Vec2 xy = curveXy(chains_[i].curve, t);
      map_.points.push_back(xy);
      map_.out.emplace_back();
      nodeXy_.push_back(xy);
      mergedInto_.push_back(v);
      Chain rest = chains_[i];
      rest.ta = t;
      rest.va = v;
      chains_[i].tb = t;
      chains_[i].vb = v;
      for (int& q : around_[m][rest.vb])
        if (q == 2 * (int)i + 1) q = 2 * j + 1;
      around_[m][v] = {2 * (int)i + 1, 2 * j};
      chains_.push_back(rest);
      dead_.push_back(0);
      w[i] = 1;
      w.push_back(1);
    }
    if (chains_.size() == n) w.clear();
    return w;
  }
  // A wall ends alone only where its height runs out, at a cusp. One that ends alone and high
  // stopped a hair short of the crossing it belongs to: the last bit of its curve was taken for
  // hidden. Join it to that point. Returns the chains to compute anew, nothing if there are none.
  std::vector<char> joinEnds() {
    std::vector<char> w(chains_.size(), 0);
    bool any = false;
    for (int m = 0; m < 2; m++) {
      std::vector<std::pair<int, int>> ends;  // half chain, point
      for (auto& a : around_[m])
        if (a.second.size() == 1) {
          const int q = a.second[0];
          const Chain& c = chains_[q / 2];
          if (dead_[q / 2] || c.kind != 1) continue;
          const Curve& k = curves_[c.curve];
          if (const double t = q & 1 ? c.tb : c.ta; t == k.ta || t == k.tb) continue;  // a cusp
          const double h = q & 1 ? c.lo.b.Distance(c.hi.b) : c.lo.a.Distance(c.hi.a);
          if (h > 5e-3) ends.push_back({q, a.first});
        }
      for (auto& e : ends) {
        const int q = e.first, v = e.second;
        const Vec2 p = nodeXy_[nodeOf(v)];
        int to = -1;
        double near = 1e-3;
        for (auto& a : around_[m]) {
          if (a.first == v || a.second.empty()) continue;
          const Vec2 o = nodeXy_[nodeOf(a.first)];
          const double d = std::hypot(o[0] - p[0], o[1] - p[1]);
          if (d < near) {
            near = d;
            to = a.first;
          }
        }
        if (to < 0) continue;
        // Its place among the others: by where they cross a small circle round the point.
        const Vec2 o = nodeXy_[nodeOf(to)];
        const double r = std::max(20 * near, 1e-5);
        auto angle = [&](int half) {
          const Chain& c = chains_[half / 2];
          const double a = half & 1 ? c.tb : c.ta, b = half & 1 ? c.ta : c.tb;
          double in = 0, out = 1;
          for (int i = 0; i < 40; i++) {
            const double t = (in + out) / 2;
            const Vec2 x = curveXy(c.curve, a + (b - a) * t);
            (std::hypot(x[0] - o[0], x[1] - o[1]) < r ? in : out) = t;
          }
          const Vec2 x = curveXy(c.curve, a + (b - a) * out);
          return std::atan2(x[1] - o[1], x[0] - o[0]);
        };
        auto after = [](double a, double from) {
          double d = a - from;
          while (d < 0) d += 2 * M_PI;
          return d;
        };
        auto& others = around_[m][to];
        const double mine = angle(q);
        int at = -1;  // in a sector of the region it borders
        for (int i = 0; i < (int)others.size(); i++)
          if (leftEnd(others[i], m).reg == leftEnd(q, m).reg &&
              (at < 0 || after(mine, angle(others[i])) < after(mine, angle(others[at]))))
            at = i;
        if (at < 0) continue;
        others.insert(others.begin() + at + 1, q);
        Chain& c = chains_[q / 2];
        (q & 1 ? c.vb : c.va) = to;
        around_[m].erase(v);
        const int a = nodeOf(v), b = nodeOf(to);
        if (a != b) mergedInto_[std::max(a, b)] = std::min(a, b);
        nodeXy_[std::min(a, b)] = o;
        w[q / 2] = 1;
        any = true;
      }
    }
    if (!any) return {};
    const auto moved = moveToNodes();
    for (size_t i = 0; i < w.size(); i++) w[i] |= moved[i];
    return w;
  }
  // Edges that meet in a corner of the part do so no closer than the kernel says, and on a steep
  // face a millionth of a mm is much in height: the border would go up or down to the end of the
  // next edge and come back along that edge. Such an edge begins where the border meets it. Returns
  // the chains to compute anew, nothing if there are none.
  std::vector<char> trimOverlaps() {
    std::vector<char> w(chains_.size(), 0);
    bool any = false;
    for (int m = 0; m < 2; m++)
      for (auto& a : around_[m])
        for (size_t j = 0; j < a.second.size(); j++) {
          const int in = a.second[j] ^ 1,
                    out = a.second[(j + a.second.size() - 1) % a.second.size()];
          if (dead_[in / 2] || dead_[out / 2]) continue;
          auto end = [&](int q, bool last) {
            const Fitted& g = curve(q / 2, m, !(q & 1));
            return (q & 1) != last ? g.b : g.a;
          };
          const gp_Pnt p[2] = {end(in, true), end(out, false)};
          const double apart = p[0].Distance(p[1]);
          if (apart < options_.small || apart > .2) continue;
          for (int k = 0; k < 2; k++) {
            const int q = k ? out : in;
            Chain& c = chains_[q / 2];
            const Curve& e = curves_[c.curve];
            if (e.type || leftEnd(q, m).o.k != c.curve || w[q / 2]) continue;
            // from the end of this one that lies at the corner, along it to the other's place
            const bool upper = (q & 1) != (k == 0);
            const double from = upper ? c.tb : c.ta, to = upper ? c.ta : c.tb;
            if (from != (upper ? e.tb : e.ta)) continue;
            double t = from, near = 1e300;
            for (int i = 1; i <= 200; i++) {
              const double x = from + (to - from) * std::pow(i / 200., 3);
              const gp_Pnt y = curvePoint(e, x);
              if (const double d = y.Distance(p[1 - k]); d < near) {
                near = d;
                t = x;
              }
              if (y.Distance(p[k]) > 2 * apart) break;
            }
            const double step = std::abs(to - from) * .02;
            double lo = std::max(e.ta, t - step), hi = std::min(e.tb, t + step);
            for (int i = 0; i < 60; i++) {
              const double x = lo + (hi - lo) / 3, y = hi - (hi - lo) / 3;
              (curvePoint(e, x).Distance(p[1 - k]) < curvePoint(e, y).Distance(p[1 - k]) ? hi
                                                                                         : lo) =
                  curvePoint(e, x).Distance(p[1 - k]) < curvePoint(e, y).Distance(p[1 - k]) ? y : x;
            }
            t = (lo + hi) / 2;
            const double off = curvePoint(e, t).Distance(p[1 - k]);
            if (off > 2e-5 + 3 * BRep_Tool::Tolerance(edges_[e.edge].e)) continue;
            if ((t - from) * (to - t) <= 0) continue;
            (upper ? c.tb : c.ta) = t;
            w[q / 2] = 1;
            any = true;
            break;
          }
        }
    if (!any) w.clear();
    return w;
  }
  // pieces of one curve that met at a point now merged go on from the same parameter
  void alignParams() {
    std::map<std::pair<int, int>, std::vector<std::pair<int, int>>> at;
    for (size_t i = 0; i < chains_.size(); i++)
      if (!dead_[i]) {
        at[{nodeOf(chains_[i].va), chains_[i].curve}].push_back({(int)i, 0});
        at[{nodeOf(chains_[i].vb), chains_[i].curve}].push_back({(int)i, 1});
      }
    for (auto& g : at)
      if (g.second.size() > 1) {
        const Curve& k = curves_[g.first.second];
        auto t = [&](std::pair<int, int> e) -> double& {
          return e.second ? chains_[e.first].tb : chains_[e.first].ta;
        };
        double t0 = t(g.second[0]);
        for (auto& e : g.second)
          if (e != g.second[0] && std::abs(t(e) - t0) < 1e-2 * (k.tb - k.ta)) {
            Vec2 p = curveXy(g.first.second, t(e)), q = curveXy(g.first.second, t0);
            if (std::hypot(p[0] - q[0], p[1] - q[1]) < 3e-5) t(e) = t0;
          }
      }
  }
  // After points were merged every curve that ends there ends at the same place again, as far as it
  // passes through it.
  std::vector<char> moveToNodes() {
    fixed.resize(mergedInto_.size(), 0);
    std::vector<char> w(chains_.size(), 0);
    std::map<int, std::vector<std::pair<int, int>>> at;
    std::set<int> merged;
    for (size_t v = 0; v < mergedInto_.size(); v++)
      if (nodeOf((int)v) != (int)v && !fixed[v]) {
        merged.insert(nodeOf((int)v));
        fixed[v] = 1;
      }
    for (size_t i = 0; i < chains_.size(); i++)
      if (!dead_[i])
        for (int e = 0; e < 2; e++) {
          int v = nodeOf(e ? chains_[i].vb : chains_[i].va);
          if (merged.count(v)) at[v].push_back({(int)i, e});
        }
    for (auto& g : at) {
      auto t = [&](std::pair<int, int> q) -> double& {
        return q.second ? chains_[q.first].tb : chains_[q.first].ta;
      };
      auto end = [&](std::pair<int, int> q) {
        const Curve& k = curves_[chains_[q.first].curve];
        return t(q) == k.ta || t(q) == k.tb;
      };
      Vec2 xy = nodeXy_[g.first];
      for (auto& q : g.second)
        if (end(q)) {
          xy = curveXy(chains_[q.first].curve, t(q));
          break;
        }
      nodeXy_[g.first] = xy;
      for (auto& q : g.second) {
        if (end(q)) continue;
        auto& c = chains_[q.first];
        Vec2 p0 = curveXy(c.curve, t(q));
        double d0 = std::hypot(p0[0] - xy[0], p0[1] - xy[1]);
        if (d0 < 1e-9) continue;
        double n = closest(c.curve, t(q), xy);
        Vec2 p1 = curveXy(c.curve, n);
        double d1 = std::hypot(p1[0] - xy[0], p1[1] - xy[1]),
               mv = std::hypot(p1[0] - p0[0], p1[1] - p0[1]);
        if (d1 < d0 && mv < 3 * d0 && (q.second ? n > c.ta : n < c.tb)) {
          t(q) = n;
          w[q.first] = 1;
        }
      }
    }
    return w;
  }
  // A chain shorter than the smallest feature we keep (in space, not only in projection) becomes a
  // point, and so does one that is lost in the tolerance of the points at its ends.
  int dropTiny() {
    int n = 0;
    auto len = [&](const Fitted& g) {
      double l = 0;
      gp_Pnt p = g.c->Value(g.t0);
      for (int i = 1; i <= 4; i++) {
        gp_Pnt q = g.c->Value(g.t0 + (g.t1 - g.t0) * i / 4);
        l += p.Distance(q);
        p = q;
      }
      return l;
    };
    const auto steep = sheets();
    std::vector<double> sp(mergedInto_.size(), 0.);
    for (size_t i = 0; i < chains_.size(); i++)
      if (!dead_[i])
        for (int e = 0; e < 2; e++) {
          int v = nodeOf(e ? chains_[i].vb : chains_[i].va);
          Vec2 p = curveXy(chains_[i].curve, e ? chains_[i].tb : chains_[i].ta);
          sp[v] = std::max(sp[v], std::hypot(p[0] - nodeXy_[v][0], p[1] - nodeXy_[v][1]));
        }
    for (size_t i = 0; i < chains_.size(); i++)
      if (!dead_[i]) {
        auto& c = chains_[i];
        double l = len(c.lo);
        if (c.kind) l = std::max(l, len(c.hi));
        const double s = std::max(sp[nodeOf(c.va)], sp[nodeOf(c.vb)]);
        bool d = false;
        if (l < options_.small || s > 1e-6) {
          const Vec2 a = curveXy(c.curve, c.ta);
          double x = 0;
          for (int j = 1; j <= 8; j++) {
            const Vec2 q = curveXy(c.curve, c.ta + (c.tb - c.ta) * j / 8);
            x = std::max(x, std::hypot(q[0] - a[0], q[1] - a[1]));
          }
          d = (l < options_.small && (l < 2e-7 || mayMerge(c, x, steep))) ||
              (s > 1e-6 && x < 3 * s);
        }
        if (d) {
          kill(i);
          n++;
        }
      }
    return n;
  }
  std::vector<char> fixed;  // merged points already dealt with
  void geometryLive() {
    fixed.resize(mergedInto_.size(), 0);
    geometry();
    std::vector<char> all(chains_.size(), 1);
    dropFlat(all);
  }
  // walls that turned out to have no height: a shared edge, or nothing at all inside one face
  void dropFlat(const std::vector<char>& w) {
    int n = 0, g = 0;
    std::vector<char> again(chains_.size(), 0);
    for (size_t i = 0; i < chains_.size(); i++)
      if (!dead_[i] && w[i] && chains_[i].flat && chains_[i].kind == 1) {
        auto& c = chains_[i];
        if (c.e[c.s][0].reg == c.e[c.s][1].reg && c.e[c.s][0].h.face == c.e[c.s][1].h.face) {
          g++;
          dead_[i] = 2;
          for (int v : {c.va, c.vb})
            for (auto& r : around_) {
              auto it = r.find(v);
              if (it == r.end()) continue;
              auto& l = it->second;
              l.erase(std::remove_if(l.begin(), l.end(), [&](int q) { return q / 2 == (int)i; }),
                      l.end());
              if (l.empty()) r.erase(it);
            }
        } else {
          again[i] = 1;
          n++;
        }
      }
    if (n) geometry(&again);
  }
};

// How far the loosest edge or corner of `s` may be from where it says it is.
inline double loosest(const TopoDS_Shape& s) {
  double most = 0;
  for (TopExp_Explorer v(s, TopAbs_VERTEX); v.More(); v.Next())
    most = std::max(most, BRep_Tool::Tolerance(TopoDS::Vertex(v.Current())));
  for (TopExp_Explorer e(s, TopAbs_EDGE); e.More(); e.Next())
    most = std::max(most, BRep_Tool::Tolerance(TopoDS::Edge(e.Current())));
  return most;
}

// Whether the kernel takes `s` for a valid solid. Where it does not, every edge of the faces in
// question first gets the tolerance it needs on both of its faces, as the kernel measures it
// (`most` at most).
inline bool settle(const TopoDS_Shape& s, double most = 1e-3) {
  BRepCheck_Analyzer before(s);
  if (before.IsValid()) return true;
  BRep_Builder B;
  bool any = false;
  for (TopExp_Explorer f(s, TopAbs_FACE); f.More(); f.Next()) {
    if (before.IsValid(f.Current())) continue;
    const TopoDS_Face face = TopoDS::Face(f.Current());
    for (TopExp_Explorer x(face, TopAbs_EDGE); x.More(); x.Next()) {
      const TopoDS_Edge e = TopoDS::Edge(x.Current());
      if (BRep_Tool::Degenerated(e)) continue;
      BRepLib_CheckCurveOnSurface c(e, face);
      c.Perform();
      const double d = c.IsDone() ? c.MaxDistance() : 0.0;
      if (d <= BRep_Tool::Tolerance(e) || d >= most) continue;
      B.UpdateEdge(e, d * 1.01 + 1e-9);
      any = true;
      for (TopExp_Explorer v(e, TopAbs_VERTEX); v.More(); v.Next())
        if (BRep_Tool::Tolerance(TopoDS::Vertex(v.Current())) < d * 1.01 + 1e-9)
          B.UpdateVertex(TopoDS::Vertex(v.Current()), d * 1.01 + 1e-9);
    }
  }
  return any && BRepCheck_Analyzer(s).IsValid();
}

}  // namespace datum_occt::sweep
