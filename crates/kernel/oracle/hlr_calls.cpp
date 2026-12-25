// Random sequences of calls on one HLRBRep_Algo: hlr_calls <first seed> <last seed>. Bodies are added and taken away, the
// view is changed with and without forgetting the outlines, shapes are hidden one by one, and after some of the calls
// all compounds are asked for. A case holds the bodies, the views and the calls [code, a, b]; `answers` has one string
// for each call that has an answer. The codes are in occt-hlr/tests/hlr_calls.rs.
#include "hlr_common.hxx"
#include <HLRBRep_Algo.hxx>
#include <HLRBRep_HLRToShape.hxx>
#include <Standard_Failure.hxx>
using namespace oracle;

static std::string sum(const TopoDS_Shape& s) {
  if (s.IsNull()) return "0";
  std::ostringstream o;
  BRepTools::Write(s, o, false, false, TopTools_FormatVersion_VERSION_3);
  uint64_t h = 0xcbf29ce484222325ull;
  for (unsigned char c : o.str()) h = (h ^ c) * 0x100000001b3ull;
  int n = 0;
  for (TopExp_Explorer e(s, TopAbs_EDGE); e.More(); e.Next()) n++;
  char b[60];
  std::snprintf(b, sizeof b, "%d %016llx", n, (unsigned long long)h);
  return b;
}

int main(int argc, char** argv) {
  if (argc < 3) return 2;
  const std::vector<hlr::Body> all = hlr::bodies();
  Out out;
  out.begin("hlr_calls");
  for (long seed = atol(argv[1]); seed <= atol(argv[2]); seed++) {
    std::cerr << "calls " << seed << std::endl;
    Rng r(seed * 7919 + 13);
    auto pick = [&](int n) { return int(r.next() % uint64_t(n)); };
    std::vector<hlr::Body> on;
    for (int k = 2 + pick(3); k > 0; k--) {
      const hlr::Body& b = all[pick(int(all.size()))];
      gp_Trsf t;
      t.SetTranslation(gp_Vec(pick(20) - 10, pick(20) - 10, pick(20) - 10));
      on.push_back(hlr::body(b.name, b.shape.Moved(TopLoc_Location(t))));
    }
    std::vector<gp_Dir> views;
    for (int k = 0; k < 4; k++) {
      static const double c[][3] = {{0, 0, 1}, {0, -1, 0}, {1, 0, 0}, {1, 1, 1}, {1, -1, 1.4142135623730951}, {-0.3, 0.7, -0.6}, {0.9, -0.4, 0.1}};
      const double* d = c[pick(7)];
      views.emplace_back(d[0], d[1], d[2]);
    }
    std::string s = "{\"id\":\"calls-" + std::to_string(seed) + "\",\"bodies\":[";
    for (size_t k = 0; k < on.size(); k++) s += (k ? "," : "") + hlr::quoted(on[k].text);
    s += "],\"views\":[";
    for (size_t k = 0; k < views.size(); k++) s += (k ? "," : "") + arr({views[k].X(), views[k].Y(), views[k].Z()});
    std::string calls, answers;
    occ::handle<HLRBRep_Algo> a = new HLRBRep_Algo();
    std::vector<int> in;
    bool ready = false;
    auto put = [&](int code, int x = 0, int y = 0) {
      calls += (calls.empty() ? "[" : ",[") + std::to_string(code) + "," + std::to_string(x) + "," + std::to_string(y) + "]";
    };
    auto answer = [&](const std::string& t) { answers += (answers.empty() ? "\"" : ",\"") + t + "\""; };
    auto view = [&](int k) { a->Projector(HLRAlgo_Projector(gp_Ax2(gp_Pnt(0, 0, 0), views[k]))); put(2, k); };
    view(0);
    for (int step = 0; step < 24; step++) {
      const int n = int(in.size());
      switch (n == 0 ? 0 : pick(16)) {
        case 0: { const int b = pick(int(on.size())), iso = pick(6) ? 0 : 2; a->Add(on[b].shape, iso); in.push_back(b); put(0, b, iso); ready = false; break; }
        case 1: if (n > 1) { const int i = 1 + pick(n); a->Remove(i); in.erase(in.begin() + i - 1); put(1, i); ready = false; } break;
        case 2: view(pick(4)); if (pick(2)) { a->OutLinedShapeNullify(); put(12); } ready = false; break;
        case 3: case 4: a->Update(); put(3); ready = true; break;
        case 5: case 6: if (ready) { a->Hide(); put(4); } break;
        case 7: if (ready) { const int i = 1 + pick(n); a->Hide(i); put(5, i); } break;
        case 8: if (ready) { const int i = 1 + pick(n), j = 1 + pick(n); a->Hide(i, j); put(6, i, j); } break;
        case 9: if (ready) { a->PartialHide(); put(7); } break;
        case 10: if (ready) { if (pick(2)) { a->ShowAll(); put(8); } else { a->HideAll(); put(9); } } break;
        case 11: if (ready) { const int i = 1 + pick(n); if (pick(2)) { a->ShowAll(i); put(10, i); } else { a->HideAll(i); put(11, i); } } break;
        case 12: { const int b = pick(int(on.size())); put(14, b); answer(std::to_string(a->Index(on[b].shape))); break; }
        default:
          if (ready) {
            const int b = pick(2) ? -1 : in[pick(n)];
            put(13, b);
            HLRBRep_HLRToShape t(a);
            std::string all_of;
            for (int k = 1; k <= 5; k++)
              for (int m = 0; m < 4; m++) all_of += sum(b < 0 ? t.CompoundOfEdges(HLRBRep_TypeOfResultingEdge(k), m < 2, m % 2 == 1) : t.CompoundOfEdges(on[b].shape, HLRBRep_TypeOfResultingEdge(k), m < 2, m % 2 == 1)) + ";";
            answer(all_of);
          }
          break;
      }
    }
    out.case_(s + "],\"calls\":[" + calls + "],\"answers\":[" + answers + "]}");
    std::fflush(stdout);
  }
  out.end();
}
