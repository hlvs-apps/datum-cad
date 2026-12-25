// BRepOffsetAPI_MakeDraft: skins at an angle from wires, faces and shells, up to a length, a surface or a shape.
#include "brepfill_common.hxx"

#include <BRepOffsetAPI_MakeDraft.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Plane.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <gp_Pln.hxx>

static oracle::Out out;

static void run(const string& name, const TopoDS_Shape& from, double angle, int style, bool internal, double length, const occ::handle<Geom_Surface>& surf,
                const TopoDS_Shape& stop, bool keep) {
  std::fflush(stdout);
  std::fprintf(stderr, "%s\n", name.c_str());
  const TopoDS_Shape s = reread(from);
  // A surface travels as the surface of a face.
  TopoDS_Shape carrier;
  if (!surf.IsNull()) {
    TopoDS_Face f;
    BRep_Builder().MakeFace(f, surf, 1e-7);
    carrier = reread(f);
  }
  const TopoDS_Shape end = stop.IsNull() ? stop : reread(stop);
  string j = "{\"name\":" + oracle::str(name) + ",\"shape\":" + shape_json(s) + ",\"angle\":" + oracle::num(angle) + ",\"style\":" + std::to_string(style) + ",\"internal\":" + yes(internal);
  j += ",\"length\":" + oracle::num(length) + ",\"surface\":" + shape_json(carrier) + ",\"stop\":" + shape_json(end) + ",\"keep\":" + yes(keep);
  started = j;
  try {
    BRepOffsetAPI_MakeDraft mk(s, gp_Dir(0, 0, 1), angle);
    mk.SetOptions(style ? BRepBuilderAPI_RoundCorner : BRepBuilderAPI_RightCorner, 0.01, 3.0);
    mk.SetDraft(internal);
    if (!carrier.IsNull()) mk.Perform(BRep_Tool::Surface(TopoDS::Face(carrier)), keep);
    else if (!end.IsNull()) mk.Perform(end, keep);
    else mk.Perform(length);
    j += ",\"done\":" + string(yes(mk.IsDone()));
    if (mk.IsDone()) {
      j += ",\"result\":" + shape_json(mk.Shape()) + ",\"shell\":" + shape_json(mk.Shell());
      string gen;
      NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> m;
      TopExp::MapShapes(s, TopAbs_EDGE, m);
      for (int i = 1; i <= m.Extent(); ++i) {
        const auto& l = mk.Generated(m(i));
        gen += string(gen.empty() ? "" : ",") + (l.IsEmpty() ? "null" : shape_json(l.First()));
      }
      j += ",\"generated\":[" + gen + "]";
      j += ",\"valid\":" + string(yes(BRepCheck_Analyzer(mk.Shape()).IsValid()));
    }
    out.case_(j + "}");
  } catch (const Standard_Failure& e) {
    out.case_(j + ",\"error\":" + esc(e.what()) + "}");
  }
}

int main() {
  out.begin("brepfill_draft");
  auto face = [](const TopoDS_Wire& w) -> TopoDS_Shape { return BRepBuilderAPI_MakeFace(w, true).Face(); };
  const std::pair<string, TopoDS_Shape> from[] = {{"circle", circle(5)}, {"rect", rect(8, 5)}, {"slot", slot(8, 6, 1.5)}, {"blob", blob(2)}, {"open", polygon({{0, 0, 0}, {6, 0, 0}, {9, 4, 0}}, false)},
                                                  {"disk", face(circle(5))}, {"plate", face(rect(8, 5))}, {"slab", face(slot(8, 6, 1.5))}};
  const occ::handle<Geom_Surface> none;
  for (const auto& f : from)
    for (int k = 0; k < 6; ++k) run(f.first + "-length-" + std::to_string(k), f.second, k % 3 == 0 ? 0.0 : k % 3 == 1 ? 0.12 : 0.35, k >= 3, k % 2, 6, none, TopoDS_Shape(), false);
  const occ::handle<Geom_Surface> flat = new Geom_Plane(gp_Pln(gp_Pnt(0, 0, 7), gp_Dir(0, 0, 1))), below = new Geom_Plane(gp_Pln(gp_Pnt(0, 0, -5), gp_Dir(0, 0, 1)));
  const occ::handle<Geom_Surface> ends[] = {new Geom_RectangularTrimmedSurface(flat, -20.0, 20.0, -20.0, 20.0), new Geom_RectangularTrimmedSurface(new Geom_Plane(gp_Pln(gp_Pnt(0, 0, 8), gp_Dir(0.28, 0, 0.96))), -20.0, 20.0, -20.0, 20.0),
                                            new Geom_RectangularTrimmedSurface(new Geom_CylindricalSurface(gp_Ax3(gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0), gp_Dir(1, 0, 0)), 12), -3.0, 0.0, -20.0, 20.0),
                                            new Geom_RectangularTrimmedSurface(below, -20.0, 20.0, -20.0, 20.0)};
  for (const auto& f : from)
    for (int e = 0; e < 4; ++e) run(f.first + "-surface-" + std::to_string(e), f.second, 0.1 + 0.05 * e, 0, e == 1, 0, ends[e], TopoDS_Shape(), e % 2);
  const TopoDS_Shape stops[] = {BRepPrimAPI_MakeBox(gp_Pnt(-15, -15, 8), gp_Pnt(15, 15, 14)).Solid(), BRepPrimAPI_MakeSphere(gp_Pnt(0, 0, 20), 11).Solid(),
                                BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(0, 0, 9), gp_Dir(0, 0, 1)), -20.0, 20.0, -20.0, 20.0).Face()};
  for (const auto& f : from)
    for (int e = 0; e < 3; ++e)
      for (int k = 0; k < 2; ++k) run(f.first + "-shape-" + std::to_string(2 * e + k), f.second, 0.1, 0, false, 0, none, stops[e], k);
  out.end();
}
