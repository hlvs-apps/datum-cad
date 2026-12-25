// BRepAlgo_AsDes and BRepAlgo_Image under random calls. A shape is written as 2 * edge + (1 if reversed). After every
// call all lists are written. No call makes a circle of images: Root and LastImage do not end on one. The rows are
// short because LastImage lists a shape as often as there are ways to it.
#include <BRepAlgo_AsDes.hxx>
#include <BRepAlgo_Image.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRep_Builder.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <gp_Pnt.hxx>

#include "oracle.hxx"

static const int N = 8;
static std::vector<TopoDS_Shape> E;
using List = NCollection_List<TopoDS_Shape>;

static TopoDS_Shape shape(int i) { return i % 2 ? E[i / 2].Reversed() : E[i / 2]; }
static int index(const TopoDS_Shape &s) {
  for (int i = 0; i < N; ++i)
    if (E[i].IsSame(s)) return 2 * i + (s.Orientation() == TopAbs_REVERSED);
  return -1;
}
static std::string text(const List &l) {
  std::string s = "[";
  for (List::Iterator it(l); it.More(); it.Next()) s += (s.size() > 1 ? "," : "") + std::to_string(index(it.Value()));
  return s + "]";
}
static List list(const std::vector<int> &v) {
  List l;
  for (int i : v) l.Append(shape(i));
  return l;
}
static std::string text(const std::vector<int> &v) { return text(list(v)); }

template <class F>
static bool throws(F f) {
  try {
    f();
  } catch (const Standard_Failure &) {
    return true;
  }
  return false;
}

static std::string op(int code, int a, int b, const std::vector<int> &l, bool err, const std::string &dump) {
  return "[" + std::to_string(code) + "," + std::to_string(a) + "," + std::to_string(b) + "," + text(l) + "," +
         (err ? "true" : "false") + "," + dump + "]";
}

int main() {
  for (int i = 0; i < N; ++i) {
    TopoDS_Shape e = BRepBuilderAPI_MakeEdge(gp_Pnt(i, 0, 0), gp_Pnt(i, 1, 0)).Edge();
    E.push_back(e);
  }
  oracle::Out out;
  out.begin("brepalgo_maps");
  oracle::Rng rng(20261225);
  auto pick = [&](int n) { return int(rng.next() % n); };
  for (int c = 0; c < 25; ++c) {
    occ::handle<BRepAlgo_AsDes> m = new BRepAlgo_AsDes();
    std::string ops;
    for (int k = 0; k < 40; ++k) {
      const int code = pick(10), a = pick(2 * N), b = pick(2 * N);
      std::vector<int> l;
      if (code == 1)
        for (int i = pick(4); i > 0; --i) l.push_back(pick(2 * N));
      List common;
      const bool err = throws([&] {
        if (code == 1) m->Add(shape(a), list(l));
        else if (code == 2 || code == 3) m->Replace(shape(a), shape(b));
        else if (code == 4) m->Remove(shape(a));
        else if (code == 5) m->HasCommonDescendant(shape(a), shape(b), common);
        else if (code == 6 && k % 20 == 0) m->Clear();
        else m->Add(shape(a), shape(b));
      });
      std::string dump = "[" + text(common);
      for (int i = 0; i < N; ++i) dump += "," + text(m->Ascendant(E[i])) + "," + text(m->Descendant(E[i]));
      ops += (k ? "," : "") + op(code == 6 && k % 20 ? 0 : code, a, b, l, err, dump + "]");
    }
    out.case_("{\"kind\":\"asdes\",\"ops\":[" + ops + "]}");
  }
  for (int c = 0; c < 80; ++c) {
    BRepAlgo_Image m;
    std::string ops;
    for (int k = 0; k < 16; ++k) {
      // An image never has a smaller number than what it is made from.
      int code = pick(12);
      int a = pick(2 * N), b = pick(2 * N);
      if (b < a) std::swap(a, b);
      if (code == 7) std::swap(a, b);
      // ReplaceRoot of a shape by itself reads the list it appends to, without end.
      if (code == 7 && a / 2 == b / 2) code = 0;
      std::vector<int> l;
      if (code == 2 || code == 4 || code == 8)
        for (int i = pick(4); i > 0; --i) l.push_back(code == 8 ? pick(2 * N) : a + pick(2 * N - a));
      const bool err = throws([&] {
        if (code == 0) m.SetRoot(shape(a));
        else if (code == 1 || code >= 10) m.Bind(shape(a), shape(b));
        else if (code == 2) m.Bind(shape(a), list(l));
        else if (code == 3) m.Add(shape(a), shape(b));
        else if (code == 4) m.Add(shape(a), list(l));
        else if (code == 5) m.Remove(shape(a));
        else if (code == 6) m.RemoveRoot(shape(a));
        else if (code == 7) m.ReplaceRoot(shape(a), shape(b));
        else if (code == 8) {
          TopoDS_Compound co;
          BRep_Builder().MakeCompound(co);
          for (int i : l) BRep_Builder().Add(co, shape(i));
          m.Filter(co, TopAbs_EDGE);
        } else m.Compact();
      });
      std::string dump = "[" + text(m.Roots());
      for (int i = 0; i < N; ++i) {
        List last, image, from, root;
        m.LastImage(E[i], last);
        if (m.HasImage(E[i])) image = m.Image(E[i]);
        if (m.IsImage(E[i])) {
          from.Append(m.ImageFrom(E[i]));
          root.Append(m.Root(E[i]));
        }
        dump += "," + text(image) + "," + text(last) + "," + text(from) + "," + text(root);
      }
      ops += (k ? "," : "") + op(code >= 10 ? 1 : code, a, b, l, err, dump + "]");
    }
    out.case_("{\"kind\":\"image\",\"ops\":[" + ops + "]}");
  }
  out.end();
  return 0;
}
