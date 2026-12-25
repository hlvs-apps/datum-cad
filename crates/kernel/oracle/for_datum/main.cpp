// What the C++ shim of datum gets of STEP files and what it writes, see build.sh.
#include "src/shim.h"

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <GeomAPI_PointsToBSpline.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_OffsetCurve.hxx>
#include <Geom_OffsetSurface.hxx>
#include <Geom_SurfaceOfLinearExtrusion.hxx>
#include <Geom_SurfaceOfRevolution.hxx>
#include <TColStd_Array1OfInteger.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <Message.hxx>
#include <Message_Messenger.hxx>
#include <Message_Printer.hxx>
#include <TColgp_Array1OfPnt.hxx>
#include <TopExp.hxx>
#include <TopLoc_Location.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Iterator.hxx>
#include <fstream>
#include <gp_Trsf.hxx>
#include <iostream>
#include <set>
#include <sstream>

#include "oracle.hxx"
#include "step_common.hxx"

using namespace datum_occt;
using step::bytes;

static std::string measure(const TopoDS_Shape& s) {
  std::string out = "[" + std::to_string(s.ShapeType()) + "," + std::to_string(s.Orientation());
  for (const TopAbs_ShapeEnum t : {TopAbs_SOLID, TopAbs_FACE, TopAbs_EDGE, TopAbs_VERTEX}) {
    TopTools_IndexedMapOfShape all;
    TopExp::MapShapes(s, t, all);
    out += "," + std::to_string(all.Extent());
  }
  const gp_Trsf t = s.Location().Transformation();
  for (int i = 1; i <= 3; ++i)
    for (int j = 1; j <= 4; ++j) out += "," + oracle::num(t.Value(i, j));
  return out + "]";
}

static std::string file(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  std::stringstream text;
  text << in.rdbuf();
  return text.str();
}

static void read(oracle::Out& out, const std::string& path) {
  const std::string text = file(path);
  const rust::Slice<const std::uint8_t> bytes_(reinterpret_cast<const std::uint8_t*>(text.data()), text.size());
  OcctCtx ctx;
  std::string line = "{\"file\":" + step::json(path.substr(path.rfind('/') + 1)) + ",\"text\":" + bytes(text);
  try {
    line += ",\"step\":" + measure(ctx.at(ctx.import_step("main.stp", bytes_)));
  } catch (const std::exception& e) {
    line += ",\"step\":" + step::json(e.what());
  }
  try {
    rust::Vec<rust::String> left_out;
    std::string all, names;
    for (const std::size_t h : ctx.import_assembly("main.stp", bytes_, left_out)) all += (all.empty() ? "" : ",") + measure(ctx.at(h));
    for (const auto& n : left_out) names += (names.empty() ? "" : ",") + step::json(n);
    line += ",\"members\":[" + all + "],\"left_out\":[" + names + "]";
  } catch (const std::exception& e) {
    line += ",\"members\":" + step::json(e.what()) + ",\"left_out\":null";
  }
  std::set<std::string> wanted{"nothing of this name"};
  try {
    rust::Vec<std::size_t> handles;
    const auto names = ctx.inspect_step(path, handles);
    std::string all;
    for (std::size_t i = 0; i < handles.size(); ++i) {
      all += (all.empty() ? "[" : ",[") + step::json(names[i]) + "," + measure(ctx.at(handles[i])) + "]";
      std::stringstream parts(names[i]);
      for (std::string part; std::getline(parts, part, '/');) wanted.insert(part);
    }
    line += ",\"bodies\":[" + all + "]";
  } catch (const std::exception& e) {
    line += ",\"bodies\":" + step::json(e.what());
  }
  std::string products;
  for (const auto& w : wanted) {
    if (w.empty()) continue;
    std::string error;
    const TopoDS_Shape s = product_of(path, w, error);
    products += (products.empty() ? "[" : ",[") + step::json(w) + "," + (error.empty() ? measure(s) : step::json(error)) + "]";
  }
  out.case_(line + ",\"products\":[" + products + "]}");
}

struct Chance {
  oracle::Rng rng;
  int below(int n) { return static_cast<int>(rng.next() % static_cast<uint64_t>(n)); }
  bool one_in(int n) { return below(n) == 0; }
  double size() { return 1. + below(40) * 0.25; }
};

// Faces on surfaces that are swept from the offset of a curve: extruded, turned, and offset once more. One in three curves has
// a step between two close knots.
static TopoDS_Shape swept_from_an_offset(Chance& c) {
  Handle(Geom_Curve) basis;
  if (c.one_in(3)) {
    TColgp_Array1OfPnt poles(1, 7);
    for (int i = 1; i <= 7; ++i) poles(i) = gp_Pnt(8. + 2.5 * i, i == 4 ? 0.01 * (1 + c.below(9)) : 0., 0);
    TColStd_Array1OfReal knots(1, 5);
    TColStd_Array1OfInteger times(1, 5);
    const double narrow = 0.002 * (1 + c.below(9));
    const double at[] = {0., 0.5 - narrow, 0.5, 0.5 + narrow, 1.};
    for (int i = 1; i <= 5; ++i) { knots(i) = at[i - 1]; times(i) = i == 1 || i == 5 ? 4 : 1; }
    basis = new Geom_BSplineCurve(poles, knots, times, 3);
  } else if (c.one_in(2)) {
    TColgp_Array1OfPnt p(1, 6);
    for (int i = 1; i <= 6; ++i) p(i) = gp_Pnt(8. + 3. * i, (i % 2 ? 1. : -1.) + c.size() / 5., 0);
    basis = GeomAPI_PointsToBSpline(p).Curve();
  } else {
    basis = new Geom_Ellipse(gp_Ax2(gp_Pnt(30, 0, 0), gp::DZ()), 10. + c.size(), 5.);
  }
  const Handle(Geom_Curve) line = new Geom_OffsetCurve(basis, 0.2 + 0.1 * c.below(4), gp::DZ());
  const double first = line->FirstParameter(), last = first + (line->LastParameter() - first) * (0.5 + 0.1 * c.below(6));
  const TopoDS_Edge edge = BRepBuilderAPI_MakeEdge(line, first, last).Edge();
  const double turn = 0.5 * (1 + c.below(8));
  switch (c.below(4)) {
    case 0: return BRepPrimAPI_MakePrism(edge, gp_Vec(0, 0, 5)).Shape();
    case 1: return BRepPrimAPI_MakeRevol(edge, gp::OY(), turn).Shape();
    case 2: {
      const Handle(Geom_Surface) wall = new Geom_SurfaceOfLinearExtrusion(line, gp::DZ());
      return BRepBuilderAPI_MakeFace(new Geom_OffsetSurface(wall, 0.3), first, last, 0., 5., 1e-7).Face();
    }
    default: {
      const Handle(Geom_Surface) round = new Geom_SurfaceOfRevolution(line, gp::OY());
      return BRepBuilderAPI_MakeFace(new Geom_OffsetSurface(round, 0.3), 0., turn, first, last, 1e-7).Face();
    }
  }
}

// From this seed on all bodies are swept from offsets.
static const std::uint64_t kSwept = 1000000;

static TopoDS_Shape body(Chance& c) {
  switch (c.below(8)) {
    case 0: return BRepPrimAPI_MakeBox(c.size(), c.size(), c.size()).Shape();
    case 1: return BRepPrimAPI_MakeCylinder(c.size(), c.size()).Shape();
    case 2: return BRepPrimAPI_MakeCone(c.size(), 0.5, c.size()).Shape();
    case 3: return BRepPrimAPI_MakeSphere(c.size()).Shape();
    case 4: {
      // Extruded from the offset of an ellipse.
      const Handle(Geom_Curve) e = new Geom_Ellipse(gp_Ax2(), 10. + c.size(), 5.);
      const Handle(Geom_Curve) o = new Geom_OffsetCurve(e, 0.5, gp::DZ());
      return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(o)).Wire()).Face(), gp_Vec(0, 0, 5)).Shape();
    }
    case 5: {
      TColgp_Array1OfPnt p(1, 6);
      for (int i = 1; i <= 6; ++i) p(i) = gp_Pnt(3. * i, (i % 2 ? 1. : -1.) + c.size() / 5., 0);
      const Handle(Geom_Curve) s = GeomAPI_PointsToBSpline(p).Curve();
      const Handle(Geom_Curve) o = new Geom_OffsetCurve(s, 0.2, gp::DZ());
      return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeEdge(o).Edge(), gp_Vec(0, 0, 5)).Shape();
    }
    default:
      return BRepAlgoAPI_Cut(BRepPrimAPI_MakeBox(12., 12., c.size()).Shape(),
                             BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(6, 6, -1), gp::DZ()), 3., 20.).Shape()).Shape();
  }
}

static gp_Trsf some_place(Chance& c) {
  gp_Trsf t, move;
  if (!c.one_in(3)) t.SetRotation(gp_Ax1(gp_Pnt(1, 2, 3), gp_Dir(1, c.below(3), 2)), 0.25 * (1 + c.below(9)));
  move.SetTranslation(gp_Vec(10. * c.below(9), -3. * c.below(9), c.below(9)));
  return move * t;
}

struct Tree {
  std::vector<std::uint32_t> counts;
  std::string names;
  void add(std::uint32_t n, const std::string& name) {
    counts.push_back(n);
    names += (counts.size() > 1 ? "\n" : "") + name;
  }
};

static void grow(Chance& c, TopoDS_Shape into, std::vector<TopoDS_Shape>& pool, Tree& tree, int depth, int& number) {
  BRep_Builder b;
  const int nb = 1 + c.below(4);
  tree.add(static_cast<std::uint32_t>(nb), depth == 0 ? "top" : (c.one_in(3) ? "group\tgroup " + std::to_string(number) : "group_" + std::to_string(number)));
  for (int i = 0; i < nb; ++i) {
    ++number;
    if (depth < 2 && c.one_in(4)) {
      TopoDS_Compound below;
      b.MakeCompound(below);
      grow(c, below, pool, tree, depth + 1, number);
      b.Add(into, below);
      continue;
    }
    const int k = c.below(static_cast<int>(pool.size()));
    // A copy with geometry of its own, or one that only lies elsewhere.
    TopoDS_Shape s = c.one_in(3) ? pool[k] : BRepBuilderAPI_Transform(pool[k], some_place(c), !c.one_in(4)).Shape();
    if (c.one_in(6)) {
      TopoDS_Compound two;
      b.MakeCompound(two);
      b.Add(two, s);
      b.Add(two, BRepPrimAPI_MakeBox(gp_Pnt(100, 0, 0), 1., 2., 3.).Shape());
      s = two;
    }
    const char* const names[] = {"bolt ", "plate_", "M6\tbolt ", "Kopf \xc3\xa4 "};
    tree.add(0, names[k % 4] + std::to_string(number));
    b.Add(into, s);
  }
}

static std::string attempt(const std::string& folder, const std::function<void(const std::string&)>& write) {
  const std::string path = folder + "/out part.x.stp";
  try {
    write(path);
    return step::json(file(path));
  } catch (const std::exception& e) {
    return "[" + step::json(e.what()) + "]";
  }
}

static void write(oracle::Out& out, std::uint64_t seed, const std::string& folder) {
  Chance c{oracle::Rng(seed * 104729 + 7)};
  std::vector<TopoDS_Shape> pool;
  for (int i = 1 + c.below(3); i > 0; --i) pool.push_back(seed < kSwept ? body(c) : swept_from_an_offset(c));
  BRep_Builder b;
  TopoDS_Compound all;
  b.MakeCompound(all);
  Tree tree;
  int number = 0;
  grow(c, all, pool, tree, 0, number);
  // As it is once it was text.
  std::ostringstream o;
  BRepTools::Write(all, o);
  TopoDS_Shape whole;
  std::istringstream in(o.str());
  BRepTools::Read(whole, in, b);
  if (c.one_in(8)) tree.counts[0] += 1;

  OcctCtx ctx;
  const std::size_t h = ctx.push(whole);
  std::string names, line = "{\"seed\":" + std::to_string(seed) + ",\"shape\":" + step::json(o.str()) + ",\"counts\":[";
  for (std::size_t i = 0; i < tree.counts.size(); ++i) line += (i ? "," : "") + std::to_string(tree.counts[i]);
  line += "],\"names\":" + step::json(tree.names);
  const auto contents = ctx.step_contents(h);
  line += ",\"contents\":[" + std::to_string(contents[0]) + "," + std::to_string(contents[1]) + "," + std::to_string(contents[2]) + "," + std::to_string(contents[3]) + "]";
  line += ",\"plain\":" + attempt(folder, [&](const std::string& p) { ctx.write_step(h, p); });
  line += ",\"named\":" + attempt(folder, [&](const std::string& p) {
    ctx.write_step_named(h, rust::Slice<const std::uint32_t>(tree.counts.data(), tree.counts.size()), tree.names, p);
  });
  std::vector<std::size_t> handles;
  std::vector<double> rgb;
  std::string items;
  for (TopoDS_Iterator it(whole); it.More(); it.Next()) {
    handles.push_back(ctx.push(it.Value()));
    items += (items.empty() ? "" : "\n") + (handles.size() % 2 ? "part " + std::to_string(handles.size()) : "wheel\twheel " + std::to_string(handles.size()));
    for (int k = 0; k < 3; ++k) rgb.push_back(0.1 * ((handles.size() * (k + 3)) % 11));
  }
  line += ",\"items\":" + step::json(items) + ",\"rgb\":" + oracle::arr(rgb);
  line += ",\"assembly\":" + attempt(folder, [&](const std::string& p) {
    ctx.write_step_assembly(rust::Slice<const std::size_t>(handles.data(), handles.size()), items,
                            rust::Slice<const double>(rgb.data(), rgb.size()), "machine", p);
  });
  out.case_(line + "}");
}

int main(int argc, char** argv) {
  Message::DefaultMessenger()->ChangePrinters().Clear();
  oracle::Out out;
  out.begin("step_for_datum");
  if (std::string(argv[1]) == "read") {
    for (int i = 2; i < argc; ++i) read(out, argv[i]);
  } else {
    for (int seed = std::atoi(argv[2]); seed <= std::atoi(argv[3]); ++seed) write(out, static_cast<std::uint64_t>(seed), argv[4]);
  }
  out.end();
}
