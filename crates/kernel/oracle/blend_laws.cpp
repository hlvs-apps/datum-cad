// The laws of a ChFiDS_FilSpine with several elementary spines, as a contour gets them that known parts cut into pieces:
// open and closed spines over chance edges of the solids of blend_nasty.hxx, constant and changing radii, pieces that
// begin before the origin of a closed spine or go over its end, and radii that are changed after the split.
//   blend_laws <number of the solid> <number of cases>
#define BLEND_OWN_SOLIDS
#include "blend_common.hxx"
#include "blend_nasty.hxx"
#include <Law_Composite.hxx>
#include <Standard_Failure.hxx>
#include <algorithm>
#include <gp_XY.hxx>
#define protected public
#define private public
#include <ChFiDS_FilSpine.hxx>
#undef private
#undef protected

using namespace blend;

int main(int, char** argv) {
  int seed = std::atoi(argv[1]), want = std::atoi(argv[2]);
  oracle::Out out;
  out.begin("blend_laws");
  std::string name;
  TopoDS_Shape s = nasty::solid(seed, name);
  if (s.IsNull()) { out.end(); return 0; }
  Written w = asWritten(s);
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(w.shape, TopAbs_EDGE, edges);
  std::vector<int> good;
  for (int i = 1; i <= edges.Extent(); i++) if (!BRep_Tool::Degenerated(TopoDS::Edge(edges(i)))) good.push_back(i);
  out.case_("{\"kind\":\"solid\",\"name\":" + str(name) + ",\"brep\":" + brep(w) + "}");
  oracle::Rng rng(577ull * seed + 3);
  auto pick = [&](int n) { return (int)(rng.next() % (uint64_t)n); };
  for (int c = 0; c < want; c++) {
    int n = 1 + pick(6);
    bool closed = pick(3) != 0;
    std::vector<double> used, radii, ends, pieces, late, z;
    occ::handle<ChFiDS_FilSpine> sp = new ChFiDS_FilSpine(1e-4);
    for (int i = 0; i < n; i++) {
      int k = good[pick((int)good.size())];
      bool rev = pick(2);
      used.push_back(rev ? -k : k);
      sp->SetEdges(TopoDS::Edge(edges(k).Oriented(rev ? TopAbs_REVERSED : TopAbs_FORWARD)));
    }
    if (closed) { sp->SetFirstStatus(ChFiDS_Closed); sp->SetLastStatus(ChFiDS_Closed); }
    sp->Load();
    double total = sp->LastParameter();
    // Some edges are constant, some get a radius at one place, some none.
    double all = rng.uniform(0.3, 0.9);
    if (pick(4) == 0) { sp->SetRadius(all); radii.insert(radii.end(), {0, 0, all, 0}); }
    for (int i = 1; i <= n; i++) {
      double r = rng.uniform(0.2, 0.9), x = rng.uniform(0.05, 0.95);
      int how = pick(5);
      if (how < 3 || (i == 1 && radii.empty())) { sp->SetRadius(r, sp->Edges(i)); radii.insert(radii.end(), {1, (double)i, r, 0}); }
      else if (how == 3) { sp->SetRadius(gp_XY(x, r), i); radii.insert(radii.end(), {2, (double)i, r, x}); }
    }
    if (!closed && pick(2)) {
      double a = 0.1 * total * rng.uniform(0, 1), b = 0.1 * total * rng.uniform(0, 1);
      sp->SetFirstTgt(0); sp->SetLastTgt(total);
      sp->SetFirstParameter(-a); sp->SetLastParameter(total + b);
      ends = {a, b};
    }
    bool again = pick(2);
    if (again) sp->Reset(false);
    auto num1 = [&](double x) { z.push_back(x); };
    std::vector<occ::handle<ChFiDS_ElSpine>> els;
    auto tell = [&] {
      for (auto& el : els) {
        occ::handle<Law_Composite> l = sp->Law(el);
        double a = el->FirstParameter(), b = el->LastParameter();
        num1(l->ChangeLaws().Extent());
        for (occ::handle<Law_Function>& f : l->ChangeLaws()) { double p, q; f->Bounds(p, q); num1(p); num1(q); }
        for (int k = 0; k <= 6; k++) { double f, d, d2; l->D2(a + (b - a) * k / 6., f, d, d2); num1(f); num1(d); num1(d2); }
      }
      num1(sp->MaxRadFromSeqAndLaws());
    };
    bool raised = false;
    try {
      // The pieces lie between ends of edges, or anywhere.
      double start = closed ? (pick(2) ? sp->FirstParameter(1 + pick(n)) : rng.uniform(0, total)) : sp->FirstParameter(), length = sp->LastParameter() - sp->FirstParameter();
      int m = pick(4);
      std::vector<double> cuts{start, start + length};
      for (int i = 0; i < m; i++) {
        double q = pick(3) ? sp->FirstParameter(1 + pick(n)) : rng.uniform(0, total);
        if (closed && q < start) q += total;
        if (q > start + 1e-3 && q < start + length - 1e-3) cuts.push_back(q);
      }
      std::sort(cuts.begin(), cuts.end());
      bool whole = closed && cuts.size() == 2;
      for (size_t i = 0; i + 1 < cuts.size(); i++) {
        double a = cuts[i], b = cuts[i + 1];
        if (b - a < 1e-3) continue;
        // Over the end of the spine, or from before its origin.
        if (closed && !whole && (a > total - 1e-9 || (b > total && pick(2)))) { a -= total; b -= total; }
        occ::handle<ChFiDS_ElSpine> el = new ChFiDS_ElSpine();
        el->FirstParameter(a);
        el->LastParameter(b);
        bool per = whole && pick(4) != 0;
        if (per) el->SetPeriodic(true);
        for (double x : {a, b, (double)per}) pieces.push_back(x);
        els.push_back(el);
      }
      for (auto& el : els) sp->AppendElSpine(el);
      sp->SplitDone(true);
      tell();
      for (int i = 1; i <= n; i++) {
        occ::handle<ChFiDS_ElSpine> h = sp->ElSpine(sp->Edges(i));
        int at = -1;
        for (size_t k = 0; k < els.size(); k++) if (els[k] == h) at = (int)k;
        num1(at);
        if (h.IsNull()) continue;
        try { occ::handle<Law_Function>& f = sp->ChangeLaw(sp->Edges(i)); double p, q; f->Bounds(p, q); num1(p); num1(q); } catch (Standard_Failure const&) { num1(std::nan("")); }
      }
      try { double r = sp->Radius(); num1(r); } catch (Standard_Failure const&) { num1(std::nan("")); }
      // A radius that is changed when the pieces are there: their laws follow.
      for (int k = 0; k < 2; k++) {
        double r = rng.uniform(0.2, 0.9), x = rng.uniform(0, 1);
        int e = 1 + pick(n);
        bool vertex = pick(3) == 0;
        for (double q : {(double)vertex, r, x, (double)e}) late.push_back(q);
        if (vertex) sp->SetRadius(r, TopExp::FirstVertex(sp->Edges(e)));
        else sp->SetRadius(gp_XY(x, r), e);
        tell();
      }
    } catch (Standard_Failure const&) { raised = true; }
    out.case_("{\"kind\":\"laws\",\"edges\":" + arr(used) + ",\"closed\":" + (closed ? "true" : "false") + ",\"radii\":" + arr(radii) + ",\"ends\":" + arr(ends) +
              ",\"again\":" + (again ? "true" : "false") + ",\"pieces\":" + arr(pieces) + ",\"late\":" + arr(late) + ",\"raised\":" + (raised ? "true" : "false") + ",\"out\":" + arr(z) + "}");
  }
  out.end();
  return 0;
}
