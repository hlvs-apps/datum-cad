// ChFiDS_FilSpine under chance sequences of calls on edges of the solids of blend_nasty.hxx: radii set and taken away on
// edges, vertices and at parameters, resets, tangent ends, references, elementary spines and their laws.
//   blend_ops <number of the solid> <number of cases>
#define BLEND_OWN_SOLIDS
#include "blend_common.hxx"
#include "blend_nasty.hxx"
#include <BRepAdaptor_Curve.hxx>
#include <Law_Composite.hxx>
#include <Standard_Failure.hxx>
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
  out.begin("blend_ops");
  std::string name;
  TopoDS_Shape s = nasty::solid(seed, name);
  if (s.IsNull()) { out.end(); return 0; }
  Written w = asWritten(s);
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(w.shape, TopAbs_EDGE, edges);
  std::vector<int> good;
  for (int i = 1; i <= edges.Extent(); i++) if (!BRep_Tool::Degenerated(TopoDS::Edge(edges(i)))) good.push_back(i);
  out.case_("{\"kind\":\"solid\",\"name\":" + str(name) + ",\"brep\":" + brep(w) + "}");
  oracle::Rng rng(31ull * seed + 7);
  auto pick = [&](int n) { return (int)(rng.next() % (uint64_t)n); };
  for (int c = 0; c < want; c++) {
    int n = 1 + pick(5);
    bool closed = pick(3) == 0;
    std::vector<double> used, ops, z;
    occ::handle<ChFiDS_FilSpine> sp = new ChFiDS_FilSpine(pick(2) ? 1e-4 : 1e-7);
    double tol = sp->tolesp;
    for (int i = 0; i < n; i++) {
      int k = good[pick((int)good.size())];
      bool rev = pick(2);
      used.push_back(rev ? -k : k);
      sp->SetEdges(TopoDS::Edge(edges(k).Oriented(rev ? TopAbs_REVERSED : TopAbs_FORWARD)));
    }
    if (closed) { sp->SetFirstStatus(ChFiDS_Closed); sp->SetLastStatus(ChFiDS_Closed); }
    sp->Load();
    double total = sp->LastParameter();
    auto num1 = [&](double x) { z.push_back(x); };
    auto pnt = [&](const auto& p) { add(z, p); };
    auto state = [&] {
      num1(sp->FirstParameter()); num1(sp->LastParameter()); num1(sp->parandrad.Length());
      for (int i = 1; i <= sp->parandrad.Length(); i++) { num1(sp->parandrad(i).X()); num1(sp->parandrad(i).Y()); }
      num1(sp->SplitDone());
      for (int i = 1; i <= n; i++) { num1(sp->IsConstant(i)); try { double r = sp->Radius(i); num1(r); } catch (Standard_Failure const&) { num1(std::nan("")); } }
      num1(sp->IsConstant());
    };
    state();
    bool stop = false;
    for (int o = 0; o < 14 && !stop; o++) {
      int op = pick(15);
      double r = rng.uniform(0.2, 0.9), x = rng.uniform(0, 1);
      int e = 1 + pick(n);
      if (x < 0.2) x = 0; else if (x > 0.8) x = 1;
      if ((op == 6 || op == 12 || op == 13) && sp->parandrad.IsEmpty()) op = 10;
      for (double q : {(double)op, r, x, (double)e}) ops.push_back(q);
      TopoDS_Edge ed = sp->Edges(e);
      try {
        switch (op) {
          case 0: sp->SetRadius(r); break;
          case 1: sp->SetRadius(r, ed); break;
          case 2: sp->SetRadius(r, x < 0.5 ? TopExp::FirstVertex(ed) : TopExp::LastVertex(ed)); break;
          case 3: sp->SetRadius(gp_XY(x, r), e); break;
          case 4: sp->UnSetRadius(ed); break;
          case 5: sp->UnSetRadius(TopExp::FirstVertex(ed)); break;
          case 6: sp->Reset(false); break;
          case 7: sp->Reset(true); break;
          case 8: if (!closed) { sp->SetFirstTgt(0.2 * r * total); sp->SetFirstParameter(-r * total); } break;
          case 9: if (!closed) { sp->SetLastTgt(total * (1 - 0.2 * r)); sp->SetLastParameter(total * (1 + r)); } break;
          case 10: if (x < 0.5) sp->SetReference(x * total); else sp->SetReference(e); break;
          case 11: sp->UnsetReference(); break;
          case 14: {
            // The queries that read edges and elementary spines.
            num1(sp->Index(ed)); num1(sp->Absc(TopExp::LastVertex(ed))); num1(sp->IsClosed()); num1(sp->IsPeriodic());
            num1(sp->HasFirstTgt()); num1(sp->HasLastTgt()); num1(sp->Resolution(r));
            double u;
            sp->Parameter(e, sp->FirstParameter(e) + x * sp->Length(e), u, r < 0.5);
            num1(u);
            num1(sp->Absc(u, e));
            sp->SetCurrent(e);
            num1((int)sp->GetType());
            if (sp->GetType() == GeomAbs_Line) { gp_Lin l = sp->Line(); pnt(l.Location()); pnt(gp_Vec(l.Direction())); }
            if (sp->GetType() == GeomAbs_Circle) { gp_Circ k = sp->Circle(); pnt(k.Location()); pnt(gp_Vec(k.Axis().Direction())); pnt(gp_Vec(k.XAxis().Direction())); num1(k.Radius()); }
            break;
          }
          default: {
            // One elementary spine over some edges, and its law.
            sp->Reset(false);
            int j = e + pick(n - e + 1);
            double a = op == 12 ? sp->FirstParameter() : sp->FirstParameter(e), b = op == 12 ? sp->LastParameter() : sp->LastParameter(j);
            occ::handle<ChFiDS_ElSpine> el = new ChFiDS_ElSpine();
            el->FirstParameter(a);
            el->LastParameter(b);
            bool per = closed && op == 12;
            if (per) el->SetPeriodic(true);
            for (double q : {a, b, (double)per}) ops.push_back(q);
            stop = true;
            sp->AppendElSpine(el);
            sp->SplitDone(true);
            stop = false;
            occ::handle<Law_Composite> l = sp->Law(el);
            num1(l->ChangeLaws().Extent());
            for (occ::handle<Law_Function>& f : l->ChangeLaws()) { double p, q; f->Bounds(p, q); num1(p); num1(q); }
            for (int k = 0; k <= 9; k++) { double f, d, d2; l->D2(a + (b - a) * k / 9., f, d, d2); num1(f); num1(d); num1(d2); }
            num1(sp->MaxRadFromSeqAndLaws());
            for (GeomAbs_Shape q : {GeomAbs_C0, GeomAbs_C1, GeomAbs_C2}) {
              int m = l->NbIntervals(q);
              NCollection_Array1<double> t(1, m + 1);
              l->Intervals(t, q);
              num1(m);
              for (int k = 1; k <= m + 1; k++) num1(t(k));
            }
            try { occ::handle<Law_Function>& f = sp->ChangeLaw(ed); double p, q; f->Bounds(p, q); num1(p); num1(q); } catch (Standard_Failure const&) { num1(std::nan("")); }
            break;
          }
        }
      } catch (Standard_Failure const&) { num1(std::nan("")); }
      if (stop) break;
      state();
      for (int k = 0; k < 2; k++) {
        double u = k == 0 ? sp->LastParameter(e) : rng.uniform(sp->FirstParameter() - 0.5, sp->LastParameter() + 0.5);
        ops.push_back(u);
        gp_Pnt p;
        gp_Vec v1, v2;
        num1(sp->Index(u, true)); num1(sp->Index(u, false));
        pnt(sp->Value(u));
        sp->D1(u, p, v1); pnt(p); pnt(v1);
        sp->D2(u, p, v1, v2); pnt(p); pnt(v1); pnt(v2);
      }
    }
    out.case_("{\"kind\":\"ops\",\"solid\":" + str(name) + ",\"edges\":" + arr(used) + ",\"closed\":" + (closed ? "true" : "false") + ",\"tol\":" + num(tol) + ",\"ops\":" + arr(ops) + ",\"out\":" + arr(z) + "}");
  }
  out.end();
  return 0;
}
