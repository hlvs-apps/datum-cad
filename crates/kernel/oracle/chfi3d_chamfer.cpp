// ChFi3d_ChBuilder.cxx, _C2 and _C3: chamfers of every kind along the edges of every body and at its vertices, what the
// contours say, the sections of a simulation, and the shape that Compute makes. Fillets at vertices with many edges for
// ChFi3d_Builder_CnCrn.cxx are here too.
// Modes: none (the bodies of the walk), `more` (bodies with corners of many kinds), `open` (these without one of their
// faces), `random`, `small` (the golden of the repository). A second argument takes one body. All but `small` write a hash of each
// shape unless they get one body.
// Case: a body with its "runs". A run has a kind "k", the indices of its edges "e", its sizes "a" and the number "f" of the
// face of each edge that they belong to: 0 one distance, 1 two distances, 2 distance and angle, 3 a throat, 4 a throat
// that goes into a face, 5 a contour whose distances are set afterwards, 6 one distance on the first edge and two on the
// others, 7 a fillet. "r" is the answer.
#include "chfi3d_compute.hxx"
#include "chfi3d_corner_bodies.hxx"

#include <ChFi3d_ChBuilder.hxx>
#include <ChFi3d_FilBuilder.hxx>
#include <ChFiDS_CircSection.hxx>
#include <ChFiDS_HData.hxx>
#include <set>

using namespace cf;

struct Run {
  int k;
  std::vector<int> e;
  std::vector<double> a;
  int f;
};

static void sections(L &o, ChFi3d_ChBuilder &B) {
  for (int i = 1; i <= B.NbElements(); ++i) {
    L c;
    c.t([&](L &c) {
      B.Simulate(i);
      c.i(B.NbSurf(i));
      for (int k = 1; k <= B.NbSurf(i); ++k) {
        auto s = B.Sect(i, k);
        if (s.IsNull()) { c.raw("null"); continue; }
        c.i(s->Length());
        for (int j = 1; j <= s->Length(); ++j) {
          gp_Lin l;
          double f, t;
          s->Value(j).Get(l, f, t);
          c.p(l.Location()).v(gp_Vec(l.Direction())).n(f).n(t);
        }
      }
    });
    o.raw(c.str());
  }
}

static void chamfer(L &o, const Body &b, const Index &ix, const IMap &m, const Run &r, bool simul) {
  std::vector<TopoDS_Edge> es;
  for (int i : r.e) es.push_back(TopoDS::Edge(m(i)));
  if (r.k == 7) {
    ChFi3d_FilBuilder B(b.s, ChFi3d_Rational, 1.e-2);
    for (auto &e : es) B.Add(r.a[0], e);
    o.i(B.NbElements());
    if (B.NbElements() == 0) return;
    B.Compute();
    cf::made(o, B, b, ix, es);
    return;
  }
  ChFi3d_ChBuilder B(b.s, 1.e-2);
  B.SetMode(r.k == 3 ? ChFiDS_ConstThroatChamfer : r.k == 4 ? ChFiDS_ConstThroatWithPenetrationChamfer : ChFiDS_ClassicChamfer);
  ChFiDS_Map EF;
  EF.Fill(b.s, TopAbs_EDGE, TopAbs_FACE);
  for (size_t j = 0; j < es.size(); ++j) {
    const TopoDS_Edge &e = es[j];
    List::Iterator it(EF(e));
    TopoDS_Face F = TopoDS::Face(it.Value());
    if (r.f == 1) for (; it.More(); it.Next()) if (!it.Value().IsSame(F)) { F = TopoDS::Face(it.Value()); break; }
    int k = r.k == 6 ? (j ? 1 : 0) : r.k;
    if (k == 0 || k == 3) B.Add(r.a[0], e);
    else if (k == 1 || k == 4) B.Add(r.a[0], r.a[1], e, F);
    else if (k == 2) B.AddDA(r.a[0], r.a[1], e, F);
    else {
      B.Add(e);
      int c = B.Contains(e);
      if (c == 0) continue;
      L s;
      s.t([&](L &) { B.SetDist(r.a[0], c, F); });
      s.t([&](L &s) { double d; B.GetDist(c, d); s.n(d).i(B.IsChamfer(c)); });
      s.t([&](L &s) { double d, a; B.GetDistAngle(c, d, a); s.n(d); });
      s.t([&](L &) { B.SetDistAngle(r.a[0], r.a[1], c, F); });
      s.t([&](L &s) { double d, a; B.GetDistAngle(c, d, a); s.n(d).n(a).i(B.IsChamfer(c)); });
      B.ResetContour(c);
      s.t([&](L &) { B.SetDists(r.a[0], r.a[1], c, F); });
      s.t([&](L &s) { double d, a; B.Dists(c, d, a); s.n(d).n(a).i(B.IsChamfer(c)); });
      o.raw(s.str());
    }
  }
  o.i(B.NbElements());
  if (B.NbElements() == 0) return;
  if (simul) { sections(o, B); return; }
  B.Compute();
  cf::made(o, B, b, ix, es);
}

/// The body without one of the faces at a vertex with four edges or more, for each such face: a shell with a free border.
static std::vector<Body> openBodies(const Body &b) {
  IMap fs, vs;
  TopExp::MapShapes(b.s, TopAbs_FACE, fs);
  TopExp::MapShapes(b.s, TopAbs_VERTEX, vs);
  ChFiDS_Map VE;
  VE.Fill(b.s, TopAbs_VERTEX, TopAbs_EDGE);
  Makers r;
  for (int i = 1; i <= fs.Extent(); ++i) {
    bool corner = false;
    for (TopExp_Explorer x(fs(i), TopAbs_VERTEX); x.More(); x.Next()) {
      IMap at;
      for (List::Iterator it(VE(x.Current())); it.More(); it.Next()) at.Add(it.Value());
      corner = corner || at.Extent() > 3;
    }
    if (!corner) continue;
    TopoDS_Shell sh;
    BRep_Builder bb;
    bb.MakeShell(sh);
    for (int j = 1; j <= fs.Extent(); ++j)
      if (j != i) bb.Add(sh, fs(j));
    r.push_back({b.name + "_without_" + std::to_string(i), [sh] { return sh; }});
  }
  return made(r);
}

int main(int argc, char **argv) {
  std::string mode = argc > 1 ? argv[1] : "";
  std::string only = argc > 2 ? argv[2] : "";
  bool small = mode == "small", random = mode == "random", more = mode == "more", open = mode == "open";
  // Of these the whole texts are written. OCCT raises the degree of a surface of them in place, or stores pcurves on their
  // plane faces, so that only the numbers can be compared.
  static const std::set<std::string> CHANGED = {"taper_round", "twist", "narrow_taper"};
  static const std::set<std::string> FEW = {"box", "pyramid4"};
  oracle::Out out;
  out.begin("chfi3d_chamfer");
  std::fflush(stdout);
  std::vector<Body> bs;
  auto add = [&](const std::vector<Body> &x) { for (auto &b : x) if ((only.empty() || b.name == only) && (!small || FEW.count(b.name))) bs.push_back(b); };
  if (random) add(randomBodies(200));
  if (more || small) add(cornerBodies());
  if (open) for (auto &b : cornerBodies()) add(openBodies(b));
  if (!random && !more && !open) { add(allBodies(false)); if (!small) add(walkBodies()); }
  for (auto &b : bs) {
    hashes = !small && only.empty() && !CHANGED.count(b.name) && b.name.rfind("pyramid5_", 0) != 0;
    Index ix(b.s);
    IMap es, vs;
    TopExp::MapShapes(b.s, TopAbs_EDGE, es);
    TopExp::MapShapes(b.s, TopAbs_VERTEX, vs);
    ChFiDS_Map VE;
    VE.Fill(b.s, TopAbs_VERTEX, TopAbs_EDGE);
    auto flat = [&](int i) { return BRep_Tool::Degenerated(TopoDS::Edge(es(i))); };
    std::vector<Run> runs;
    std::vector<int> all;
    for (int i = 1; i <= es.Extent(); ++i) {
      if (flat(i)) continue;
      all.push_back(i);
      if (small && (i != 2 || b.name != "box")) continue;
      runs.push_back({0, {i}, {0.5}, 0});
      runs.push_back({1, {i}, {0.4, 1.3}, i % 2});
      if (random && i % 3) continue;
      runs.push_back({0, {i}, {2}, 0});
      runs.push_back({1, {i}, {0.4, 1.3}, 1 - i % 2});
      runs.push_back({2, {i}, {0.6, 0.6}, i % 2});
      runs.push_back({3, {i}, {0.5}, 0});
      runs.push_back({4, {i}, {0.9, 0.4}, i % 2});
      runs.push_back({5, {i}, {0.8, 0.45}, i % 2});
    }
    if (open) {
      // Fillets and chamfers of all edges with two faces at a vertex of the border, and of all but one.
      runs.clear();
      all.clear();
      ChFiDS_Map EF;
      EF.Fill(b.s, TopAbs_EDGE, TopAbs_FACE);
      auto freeEdge = [&](int i) { return EF(es(i)).Extent() < 2; };
      for (int v = 1; v <= vs.Extent(); ++v) {
        IMap at;
        bool border = false;
        for (List::Iterator it(VE(vs(v))); it.More(); it.Next()) at.Add(it.Value());
        std::vector<int> e;
        for (int i = 1; i <= at.Extent(); ++i) {
          int k = es.FindIndex(at(i));
          border = border || freeEdge(k);
          if (!freeEdge(k) && !flat(k)) e.push_back(k);
        }
        if (!border || e.empty()) continue;
        for (size_t without = 0; without <= e.size(); ++without) {
          std::vector<int> some;
          for (size_t i = 0; i < e.size(); ++i)
            if (i + 1 != without) some.push_back(e[i]);
          if (some.empty()) continue;
          runs.push_back({7, some, {0.5}, 0});
          runs.push_back({0, some, {0.4}, 0});
        }
      }
    }
    for (int v = 1; !open && v <= vs.Extent(); ++v) {
      
      std::vector<int> at;
      for (List::Iterator it(VE(vs(v))); it.More(); it.Next()) {
        int i = es.FindIndex(it.Value());
        if (!flat(i) && std::find(at.begin(), at.end(), i) == at.end()) at.push_back(i);
      }
      int n = (int)at.size();
      if (n < 2 || (small && v != 1 && n < 4)) continue;
      runs.push_back({0, at, {0.5}, 0});
      runs.push_back({6, at, {0.6, 0.9}, v % 2});
      if (n > 3) runs.push_back({7, at, {0.5}, 0});
      if (n > 3) runs.push_back({7, {at[0], at[1], at[2]}, {0.4}, 0});
      for (int j = 0; j < n; ++j) {
        int k = (j + 1) % n;
        if ((n == 2 && j == 1) || (small && j > 0)) continue;
        runs.push_back({0, {at[j], at[k]}, {0.7}, 0});
        if (!random) runs.push_back({6, {at[j], at[k]}, {0.5, 0.8}, j % 2});
      }
    }
    if (!small && !open) runs.push_back({0, all, {0.4}, 0});
    std::string rs;
    for (auto &r : runs) {
      if (!rs.empty()) rs += ",\n";
      std::vector<double> e(r.e.begin(), r.e.end());
      rs += "{\"k\":" + std::to_string(r.k) + ",\"e\":" + oracle::arr(e) + ",\"a\":" + oracle::arr(r.a) + ",\"f\":" + std::to_string(r.f);
      if (r.e.size() == 1 && r.k < 5) rs += ",\"s\":" + cf::apart([&](L &o) { ::chamfer(o, b, ix, es, r, true); }, 6);
      rs += ",\"r\":" + cf::apart([&](L &o) { ::chamfer(o, b, ix, es, r, false); }, 6) + "}";
    }
    out.case_("{\"name\":\"" + b.name + "\",\"brep\":" + jstr(b.text) + ",\"runs\":[" + rs + "]}");
    std::fflush(stdout);
  }
  out.end();
}
