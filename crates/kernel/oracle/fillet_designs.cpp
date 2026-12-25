// Whole calls of BRepFilletAPI_MakeFillet and MakeChamfer on parts as people draw them: plates with bosses, pockets, holes
// and slots, turned shafts, hexagons, ribs, lofts and pipes, put together in a random order with random sizes. The edges:
// all of them, one, those in a random box, the upright ones, or those of the top. For each call OCCT's shape as a hash, its
// volume and area, and Generated, Modified and IsDeleted of every shape of the body, as in fillet_calls.cpp.
//
// Arguments: the first design and how many.
#include "chfi3d_compute.hxx"
#include "chfi3d_corner_bodies.hxx"

#include <BRepAlgoAPI_Common.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepGProp.hxx>
#include <BRepOffsetAPI_MakePipe.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <GProp_GProps.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>

using namespace cf;

struct Pick {
  oracle::Rng g;
  int n(int a, int b) { return a + int(g.next() % (b - a + 1)); }
  double half(int a, int b) { return 0.5 * n(2 * a, 2 * b); }
  double fine(double a, double b) { return std::round(g.uniform(a, b) * 100) / 100; }
};

static TopoDS_Face flat(const TopoDS_Wire &w) { return BRepBuilderAPI_MakeFace(w, true).Face(); }
/// A rectangle with rounded corners about (x, y).
static TopoDS_Shape pad(double x, double y, double z, double w, double d, double r, double h) {
  double a = w / 2, b = d / 2;
  BRepBuilderAPI_MakeWire m;
  auto line = [&](double p, double q, double s, double t) {
    gp_Pnt u(x + p, y + q, z), v(x + s, y + t, z);
    if (u.Distance(v) > 1e-6) m.Add(BRepBuilderAPI_MakeEdge(u, v).Edge());
  };
  auto arc = [&](double cx, double cy, double from) {
    gp_Circ c(gp_Ax2(gp_Pnt(x + cx, y + cy, z), gp_Dir(0, 0, 1)), r);
    m.Add(BRepBuilderAPI_MakeEdge(c, from, from + M_PI / 2).Edge());
  };
  line(-a + r, -b, a - r, -b), arc(a - r, -b + r, -M_PI / 2);
  line(a, -b + r, a, b - r), arc(a - r, b - r, 0);
  line(a - r, b, -a + r, b), arc(-a + r, b - r, M_PI / 2);
  line(-a, b - r, -a, -b + r), arc(-a + r, -b + r, M_PI);
  return BRepPrimAPI_MakePrism(flat(m.Wire()), gp_Vec(0, 0, h)).Shape();
}
static TopoDS_Shape polygon(double x, double y, double z, int n, double r, double h, double turn) {
  BRepBuilderAPI_MakePolygon p;
  for (int i = 0; i < n; ++i) p.Add(gp_Pnt(x + r * std::cos(turn + 2 * M_PI * i / n), y + r * std::sin(turn + 2 * M_PI * i / n), z));
  p.Close();
  return BRepPrimAPI_MakePrism(flat(p.Wire()), gp_Vec(0, 0, h)).Shape();
}
/// A shaft with steps, turned about z.
static TopoDS_Shape shaft(Pick &k) {
  BRepBuilderAPI_MakePolygon p;
  double z = 0;
  p.Add(gp_Pnt(0, 0, 0));
  for (int i = 0, n = k.n(2, 4); i < n; ++i) {
    double r = k.half(3, 12), s = k.n(0, 3) ? r : k.half(3, 12), h = k.half(3, 9);
    p.Add(gp_Pnt(r, 0, z));
    p.Add(gp_Pnt(s, 0, z + h));
    z += h;
  }
  p.Add(gp_Pnt(0, 0, z));
  p.Close();
  return BRepPrimAPI_MakeRevol(flat(p.Wire()), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1))).Shape();
}
static TopoDS_Shape bend(Pick &k) {
  double r = k.half(15, 40), a = 0.1 * k.n(5, 15);
  gp_Circ c(gp_Ax2(gp_Pnt(r, 0, 0), gp_Dir(0, -1, 0), gp_Dir(-1, 0, 0)), r);
  TopoDS_Wire way = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(c, 0, a).Edge()).Wire();
  TopoDS_Shape s = k.n(0, 1) ? polygon(0, 0, 0, k.n(3, 6), k.half(3, 7), 1, 0.3) : pad(0, 0, 0, k.half(8, 14), k.half(8, 14), k.half(1, 3), 1);
  for (TopExp_Explorer e(s, TopAbs_FACE); e.More(); e.Next()) {
    BRepAdaptor_Surface f(TopoDS::Face(e.Current()));
    if (f.GetType() == GeomAbs_Plane && std::abs(f.Plane().Location().Z()) < 1e-9 && std::abs(f.Plane().Axis().Direction().Z()) > 0.9)
      return BRepOffsetAPI_MakePipe(way, e.Current()).Shape();
  }
  return s;
}

static TopoDS_Shape design(int number) {
  Pick k{oracle::Rng(31000 + number)};
  double w = k.half(20, 50), d = k.half(16, 40), h = k.half(3, 14);
  TopoDS_Shape s;
  switch (number % 8) {
    case 0: s = box(-w / 2, -d / 2, 0, w, d, h); break;
    case 1: s = pad(0, 0, 0, w, d, k.half(2, 7), h); break;
    case 2: s = cyl(0, 0, 0, w / 2, h); break;
    case 3: s = polygon(0, 0, 0, k.n(3, 8), w / 2, h, 0.1 * k.n(0, 5)); break;
    case 4: s = shaft(k); break;
    case 5: s = fused(box(-w / 2, -d / 2, 0, w, d, 4), box(-w / 2, -d / 2, 0, 4, d, 6 + h)); break;
    case 6: s = bend(k); break;
    default: s = loft({square(0, w / 2), square(h + 4, k.half(6, 16), 0.1 * k.n(0, 4))}, true, k.n(0, 1));
  }
  for (int i = 0, steps = k.n(1, 5); i < steps; ++i) {
    double x = k.half(int(-w / 2) + 2, int(w / 2) - 2), y = k.half(int(-d / 2) + 2, int(d / 2) - 2), r = k.half(1, 6);
    TopoDS_Shape t;
    switch (k.n(0, 9)) {
      case 0: s = fused(s, cyl(x, y, h / 2, r, k.half(4, 12))); break;
      case 1: s = cut(s, cyl(x, y, -5, r, 60)); break;
      case 2: s = cut(s, cyl(x, y, k.half(1, int(h) + 1), r, 60)); break;
      case 3: s = fused(s, pad(x, y, h / 2, r + k.half(4, 9), r + k.half(4, 9), k.half(1, 2), k.half(4, 10))); break;
      case 4: s = cut(s, pad(x, y, k.half(0, int(h)), r + k.half(4, 9), r + k.half(4, 9), k.half(1, 2), 60)); break;
      case 5: s = cut(s, cyl(-60, y, h / 2 + k.half(0, 2), k.fine(1, 4), 120, gp_Dir(1, 0, 0))); break;
      case 6: s = cut(s, BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(x, y, h - r), gp_Dir(0, 0, 1)), 0.5, r + 1, r + 0.5).Shape()); break;
      case 7: s = fused(s, box(x, -d / 2, 0, k.half(2, 5), d, h + k.half(2, 8))); break;
      case 8: s = cut(s, polygon(x, y, k.half(0, int(h)), k.n(3, 6), r + 1, 60, 0.2 * k.n(0, 4))); break;
      default: s = cut(s, moved(box(-100, -100, 0, 200, 200, 90), 0, 0, k.half(int(h) - 1, int(h) + 4), 0.05 * k.n(-6, 6)));
    }
  }
  if (number % 3 == 0) {
    ShapeUpgrade_UnifySameDomain u(s, true, true, false);
    u.Build();
    s = u.Shape();
  }
  return s;
}

struct Call {
  bool chamfer;
  double size;
  std::vector<int> edges;
};

static std::string answer(const std::string &text, const Call &c) {
  // The tolerances of a body may grow: each call takes a new one.
  const TopoDS_Shape s = fromText(text);
  IMap es, all;
  TopExp::MapShapes(s, TopAbs_EDGE, es);
  TopExp::MapShapes(s, all);
  BRepFilletAPI_MakeFillet f(s);
  BRepFilletAPI_MakeChamfer b(s);
  for (int i : c.edges) {
    const TopoDS_Edge &e = TopoDS::Edge(es(i));
    if (c.chamfer) b.Add(c.size, e);
    else f.Add(c.size, e);
  }
  BRepBuilderAPI_MakeShape &m = c.chamfer ? static_cast<BRepBuilderAPI_MakeShape &>(b) : f;
  m.Build();
  if (!m.IsDone()) return "[\"not done\"]";
  const TopoDS_Shape r = m.Shape();
  IMap rm;
  TopExp::MapShapes(r, rm);
  std::string h;
  auto list = [&](const List &l) {
    h += "[";
    for (const TopoDS_Shape &x : l) h += std::to_string(rm.FindIndex(x)) + ",";
    h += "]";
  };
  for (int i = 1; i <= all.Extent(); ++i) {
    list(m.Generated(all(i)));
    list(m.Modified(all(i)));
    h += m.IsDeleted(all(i)) ? "x" : "o";
  }
  GProp_GProps v, a;
  BRepGProp::VolumeProperties(r, v);
  BRepGProp::SurfaceProperties(r, a);
  return "[\"done\"," + brep(r) + "," + oracle::num(v.Mass()) + "," + oracle::num(a.Mass()) + "," + (BRepCheck_Analyzer(r).IsValid() ? "1" : "0") + ",\"" + h + "\"]";
}

int main(int argc, char **argv) {
  int first = argc > 1 ? std::atoi(argv[1]) : 0, count = argc > 2 ? std::atoi(argv[2]) : 20;
  hashes = true;
  oracle::Out out;
  out.begin("fillet_designs");
  std::fflush(stdout);
  for (int number = first; number < first + count; ++number) {
    std::string text;
    try {
      text = o3::text(design(number));
    } catch (const Standard_Failure &) {
      continue;
    }
    const TopoDS_Shape s = fromText(text);
    if (!BRepCheck_Analyzer(s).IsValid()) continue;
    IMap es;
    TopExp::MapShapes(s, TopAbs_EDGE, es);
    if (es.Extent() < 1 || es.Extent() > 120) continue;
    Pick k{oracle::Rng(77000 + number)};
    std::vector<int> all, upright, top;
    std::vector<std::pair<gp_Pnt, gp_Pnt>> ends(es.Extent() + 1);
    double high = -1e9;
    for (int i = 1; i <= es.Extent(); ++i) {
      const TopoDS_Edge &e = TopoDS::Edge(es(i));
      if (BRep_Tool::Degenerated(e)) continue;
      BRepAdaptor_Curve c(e);
      gp_Pnt p = c.Value(c.FirstParameter()), q = c.Value(c.LastParameter());
      ends[i] = {p, q};
      all.push_back(i);
      high = std::max({high, p.Z(), q.Z()});
      if (c.GetType() == GeomAbs_Line && std::abs(c.Line().Direction().Z()) > 0.999) upright.push_back(i);
    }
    for (int i : all)
      if (std::abs(ends[i].first.Z() - high) < 1e-6 && std::abs(ends[i].second.Z() - high) < 1e-6) top.push_back(i);
    std::vector<Call> calls;
    auto add = [&](const std::vector<int> &e) {
      static const double SIZES[] = {0.2, 0.3, 0.5, 0.75, 1, 1.5, 2, 3};
      if (!e.empty()) calls.push_back({k.n(0, 1) == 1, SIZES[k.n(0, 7)], e});
    };
    add(all), add(all), add(upright), add(upright), add(top), add(top);
    for (int i = 0; i < 4; ++i) add({all[k.n(0, int(all.size()) - 1)]});
    for (int i = 0; i < 3; ++i) {
      gp_Pnt at = ends[all[k.n(0, int(all.size()) - 1)]].first;
      double x = k.half(3, 15), y = k.half(3, 15), z = k.half(3, 15);
      auto in = [&](const gp_Pnt &p) { return std::abs(p.X() - at.X()) <= x && std::abs(p.Y() - at.Y()) <= y && std::abs(p.Z() - at.Z()) <= z; };
      std::vector<int> e;
      for (int j : all)
        if (in(ends[j].first) && in(ends[j].second)) e.push_back(j);
      add(e);
    }
    std::string cs;
    for (const Call &c : calls) {
      if (!cs.empty()) cs += ",\n";
      cs += "[" + std::to_string(int(c.chamfer)) + "," + oracle::num(c.size) + "," + oracle::arr(std::vector<double>(c.edges.begin(), c.edges.end())) + ",";
      cs += o3::apart([&] {
        try {
          return answer(text, c);
        } catch (const Standard_Failure &) {
          return std::string("[\"throw\"]");
        }
      }) + "]";
    }
    out.case_("{\"n\":" + std::to_string(number) + ",\"brep\":" + jstr(text) + ",\"calls\":[" + cs + "]}");
    std::fflush(stdout);
  }
  out.end();
}
