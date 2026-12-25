// Random designs in the language of the bench (occt-probe/src/shape_text.rs): plates with bores, bosses and ribs, tubes
// with cross bores, housings, rounded bodies pushed into each other, chains of booleans; much of it tangent, coaxial or
// flush, some of it turned, mirrored, or turned into splines. "occt" is what OCCT says about each: body, gap, ray.
#include "oracle.hxx"
#include <BOPAlgo_BOP.hxx>
#include <BOPAlgo_PaveFiller.hxx>
#include <BRepAlgoAPI_BooleanOperation.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_NurbsConvert.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepGProp.hxx>
#include <BRepIntCurveSurface_Inter.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <Geom_Ellipse.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Lin.hxx>
#include <NCollection_IndexedMap.hxx>
#include <NCollection_List.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <algorithm>
#include <functional>

using std::string;
using std::vector;
static oracle::Rng *rng;

// ---- texts
static string n(double x) { char b[40]; std::snprintf(b, sizeof b, "%.10g", std::round(x * 1e6) / 1e6); return b; }
static double between(double a, double b) { return rng->uniform(a, b); }
static bool chance(double p) { return between(0, 1) < p; }
template <class T> static T one(std::initializer_list<T> l) { return l.begin()[rng->next() % l.size()]; }
static double pick(std::initializer_list<double> l) { return one(l); }
static string op(const char *name, std::initializer_list<double> x, const string &kids = "") { string s = string("(") + name; for (double v : x) s += " " + n(v); return s + (kids.empty() ? "" : " " + kids) + ")"; }
static string at(double x, double y, double z, const string &s) { return op("move", {x, y, z}, s); }

static string plate() {
  const double w = pick({20, 30, 40.5}), d = pick({12, 20, 25.25}), h = pick({2, 3, 5});
  string s = op("box", {w, d, h}), cuts, adds;
  for (int i = rng->next() % 4; i >= 0; --i) {
    const double r = pick({1, 1.5, 2, 2.65}), x = pick({r, w - r, w / 2, between(r, w - r), 0, w}), y = pick({r, d - r, d / 2, between(r, d - r), 0, d}), k = between(0, 1);
    if (k < .4) cuts += " " + at(x, y, -1, op("cyl", {r, h + 2}));
    else if (k < .55) cuts += " " + at(x, y, h / 2, op("cyl", {r, h / 2}));
    else if (k < .7) cuts += " " + at(x, y, 0, op("cone", {r, r + h / 2, h}));
    else if (k < .85) adds += " " + at(x, y, pick({0, h}), op("cyl", {r, h + 4}));
    else adds += " " + at(x, y, h, op("sphere", {r}));
  }
  if (chance(.4)) adds += " " + at(pick({0, w / 2}), 0, h, op("box", {pick({1, 2}), d, pick({3, h})}));
  if (!adds.empty()) s = op("fuse", {}, s + adds);
  return cuts.empty() ? s : op("cut", {}, s + cuts);
}
static string tube() {
  const double r = pick({5, 8, 10}), h = pick({10, 16}), t = pick({1, 2});
  string s = op("cut", {}, op("cyl", {r, h}) + " " + at(0, 0, pick({-1, 0, t}), op("cyl", {r - t, h + 2})));
  for (int i = rng->next() % 3; i >= 0; --i) {
    const double q = pick({1, 2, r - t, r / 2}), a = pick({0, 90, 45, 30, 180, between(0, 360)});
    const string across = op("rot", {0, 0, 1, a}, at(0, 0, pick({h / 2, q, h / 3}), op("rot", {0, 1, 0, 90}, op("cyl", {q, r + 3}))));
    s = op(one({"cut", "cut", "fuse"}), {}, s + " " + across);
  }
  return s;
}
static string housing() {
  const double b = pick({8, 9, 6}), h = pick({6, 5, 4});
  string s = chance(.5) ? op("ellext", {b * pick({1, 1.5, 3}), b, h}) : op("ngon", {pick({3, 5, 6, 8}), b, h}), cuts;
  s = op("fuse", {}, s + " " + at(0, 0, h, one<string>({op("cone", {b, b / 2, 3}), op("cyl", {b, 3}), op("sphere", {b / 2}), op("torus", {b / 2 + 1, 1})})));
  for (int i = rng->next() % 3; i >= 0; --i)
    cuts += " " + at(pick({0, b / 2}), pick({0, between(-2, 2)}), pick({-1, 1}), one<string>({op("cyl", {b / 3, h + 9}), op("ngon", {6, b / 3, h + 9}), op("box", {2, 2 * b, 2})}));
  return op("cut", {}, s + cuts);
}
static string round_body() { return one<string>({op("sphere", {pick({4, 5})}), op("torus", {7, pick({2, 3})}), op("cone", {5, pick({0, 2}), 8}), op("cyl", {4, 9})}); }
static string rounds() {
  string b = round_body();
  if (chance(.3)) b = op("rot", {1, 0, 0, 90}, b); else if (chance(.5)) b = op("rot", {1, 2, 3, between(0, 180)}, b);
  b = at(pick({0, 4, between(-6, 6)}), pick({0, between(-4, 4)}), pick({0, 4, between(-4, 4)}), b);
  return op(one({"fuse", "cut", "common"}), {}, round_body() + " " + b);
}
static string chain() {
  string s = plate();
  for (int i = 0; i < 3; ++i)
    s = op(one({"cut", "fuse"}), {}, s + " " + at(between(0, 20), between(0, 12), between(-1, 4), one<string>({op("cyl", {1.5, 4}), op("sphere", {2}), op("box", {3, 3, 3}), op("cone", {2, 1, 4}), op("ngon", {6, 1.5, 3})})));
  return s;
}
static string design(int kind) {
  const string s = kind == 0 ? plate() : kind == 1 ? tube() : kind == 2 ? housing() : kind == 3 ? rounds() : chain();
  const double k = between(0, 1);
  return k < .6 ? s : k < .7 ? op("mirrorx", {}, s) : k < .8 ? op("rot", {1, 1, 0, 33}, at(100, 0, -50, s)) : k < .9 ? op("nurbs", {}, s) : op("rot", {0, 0, 1, 90}, op("mirrorx", {}, s));
}

// ---- the shapes of the texts
static TopoDS_Shape boolean(BOPAlgo_Operation what, const vector<TopoDS_Shape> &s) {
  NCollection_List<TopoDS_Shape> a, t;
  a.Append(s[0]);
  for (size_t i = 1; i < s.size(); ++i) t.Append(s[i]);
  BRepAlgoAPI_BooleanOperation b;
  b.SetOperation(what); b.SetArguments(a); b.SetTools(t); b.SetNonDestructive(true); b.SetRunParallel(false);
  b.Build();
  if (!b.IsDone() || b.HasErrors()) throw Standard_Failure("boolean");
  return b.Shape();
}
static TopoDS_Shape build(const char *&s) {
  while (*s == ' ' || *s == '(') ++s;
  string o; vector<double> x; vector<TopoDS_Shape> kid;
  while (*s != ' ' && *s != ')') o += *s++;
  for (;;) {
    while (*s == ' ') ++s;
    if (*s == ')') { ++s; break; }
    if (*s == '(') kid.push_back(build(s)); else { char *e; x.push_back(std::strtod(s, &e)); s = e; }
  }
  const gp_Ax2 home(gp::Origin(), gp::DZ(), gp::DX());
  const auto up = [](const TopoDS_Shape &f, double h) { return BRepPrimAPI_MakePrism(f, gp_Vec(0, 0, h)).Shape(); };
  const auto face = [&](const TopoDS_Wire &w) { return BRepBuilderAPI_MakeFace(gp_Pln(gp_Ax3(home)), w, true).Face(); };
  gp_Trsf t;
  if (o == "sphere") return BRepPrimAPI_MakeSphere(x[0]).Shape();
  if (o == "cyl") return BRepPrimAPI_MakeCylinder(home, x[0], x[1]).Shape();
  if (o == "cone") return BRepPrimAPI_MakeCone(home, x[0], x[1], x[2]).Shape();
  if (o == "torus") return BRepPrimAPI_MakeTorus(x[0], x[1]).Shape();
  if (o == "box") return BRepPrimAPI_MakeBox(x[0], x[1], x[2]).Shape();
  if (o == "ellext") return up(face(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(new Geom_Ellipse(home, x[0], x[1]), 0, 2 * M_PI).Edge()).Wire()), x[2]);
  if (o == "ngon") {
    BRepBuilderAPI_MakePolygon p;
    for (int i = 0; i < int(x[0]); ++i) { const double w = M_PI / 2 + 2 * M_PI * i / x[0], r = x[1] / std::cos(M_PI / x[0]); p.Add(gp_Pnt(r * std::cos(w), r * std::sin(w), 0)); }
    p.Close();
    return up(face(p.Wire()), x[2]);
  }
  if (o == "move") { t.SetTranslation(gp_Vec(x[0], x[1], x[2])); return kid[0].Moved(TopLoc_Location(t)); }
  if (o == "rot") { t.SetRotation(gp_Ax1(gp::Origin(), gp_Dir(x[0], x[1], x[2])), x[3] * M_PI / 180); return kid[0].Moved(TopLoc_Location(t)); }
  if (o == "mirrorx") { t.SetMirror(gp_Ax2(gp::Origin(), gp::DX(), gp::DY())); return BRepBuilderAPI_Transform(kid[0], t, true).Shape(); }
  if (o == "nurbs") return BRepBuilderAPI_NurbsConvert(kid[0], true).Shape();
  return boolean(o == "fuse" ? BOPAlgo_FUSE : o == "common" ? BOPAlgo_COMMON : BOPAlgo_CUT, kid);
}
static TopoDS_Shape shape(const string &s) { const char *p = s.c_str(); return build(p); }

// ---- the answers
static int count(const TopoDS_Shape &s, TopAbs_ShapeEnum k) { NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> m; TopExp::MapShapes(s, k, m); return m.Extent(); }
static string body(const vector<string> &a) {
  const TopoDS_Shape s = shape(a[0]);
  int open = 0;
  for (TopExp_Explorer e(s, TopAbs_SHELL); e.More(); e.Next()) open += !BRep_Tool::IsClosed(e.Current());
  GProp_GProps plain, fine, area;
  BRepGProp::VolumeProperties(s, plain); BRepGProp::VolumeProperties(s, fine, 1e-6); BRepGProp::SurfaceProperties(s, area);
  return "{\"solids\":" + n(count(s, TopAbs_SOLID)) + ",\"faces\":" + n(count(s, TopAbs_FACE)) + ",\"open_shells\":" + n(open) + ",\"valid\":" + n(BRepCheck_Analyzer(s).IsValid()) +
         ",\"volume_plain\":" + oracle::num(plain.Mass()) + ",\"volume\":" + oracle::num(fine.Mass()) + ",\"area\":" + oracle::num(area.Mass()) + "}";
}
static string gap(const vector<string> &a) { return "{\"gap\":" + oracle::num(BRepExtrema_DistShapeShape(shape(a[0]), shape(a[1])).Value()) + "}"; }
static string ray(const vector<string> &a) {
  double v[6]; for (int i = 0; i < 6; ++i) v[i] = std::strtod(a[i + 1].c_str(), nullptr);
  vector<double> w;
  BRepIntCurveSurface_Inter r;
  for (r.Init(shape(a[0]), gp_Lin(gp_Pnt(v[0], v[1], v[2]), gp_Dir(v[3], v[4], v[5])), 1e-7); r.More(); r.Next()) w.push_back(r.W());
  std::sort(w.begin(), w.end());
  w.erase(std::unique(w.begin(), w.end(), [](double p, double q) { return std::abs(p - q) < 1e-7; }), w.end());
  return "{\"hits\":" + oracle::arr(w) + "}";
}
static void ask(oracle::Out &out, const char *word, const vector<string> &a, string (*answer)(const vector<string> &)) {
  if (oracle::tooSlow([&] { answer(a); }, 20)) return;
  string args, said;
  for (auto &x : a) args += (args.empty() ? "" : ",") + oracle::str(x);
  try { said = answer(a); } catch (Standard_Failure const &) { said = "null"; }
  out.case_("{\"word\":\"" + string(word) + "\",\"args\":[" + args + "],\"occt\":" + said + "}");
}

int main() {
  oracle::Rng r(0xDE5160); rng = &r;
  oracle::Out out; out.begin("bench_designs");
  for (int i = 0; i < 400; ++i) ask(out, "body", {design(i % 5)}, body);
  for (int i = 0; i < 100; ++i) { const string a = design(i % 5), b = design(r.next() % 5); ask(out, "gap", {a, at(pick({40, 60, 0}), pick({0, 45}), pick({0, 30, -30}), b)}, gap); }
  for (int i = 0; i < 150; ++i) {
    double d[3] = {pick({1, 0, 0}), pick({0, 1, between(-1, 1)}), pick({0, 1, between(-1, 1)})}; if (std::abs(d[0]) + std::abs(d[1]) + std::abs(d[2]) < .1) d[2] = 1;
    vector<string> a = {design(i % 5)};
    for (int k = 0; k < 3; ++k) a.push_back(n(pick({0, 0, 1, 4, between(-8, 8)}) - 40 * d[k]));
    for (double x : d) a.push_back(n(x));
    ask(out, "ray", a, ray);
  }
  out.end();
}
