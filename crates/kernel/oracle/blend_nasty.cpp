// The walkers, the ways of a fillet, the sections and ChFiKPart on one solid of blend_nasty.hxx:
//   blend_nasty <walk|ways|sections|kpart|kfree|name> <number of the solid>
// BLEND_THIN=n prints one case of n. The tests that read blend_walk_all.json read these files, too.
#define BLEND_OWN_SOLIDS
#include "blend_common.hxx"
#include "blend_line.hxx"
#include "blend_nasty.hxx"
#include <BRepCheck_Analyzer.hxx>

static int theSeed = 0;
namespace blend {
std::vector<std::pair<std::string, TopoDS_Shape>> solids() {
  std::string name;
  TopoDS_Shape s = nasty::solid(theSeed, name);
  std::vector<std::pair<std::string, TopoDS_Shape>> r;
  if (!s.IsNull()) r.push_back({name, s});
  return r;
}
}  // namespace blend

#define main mainWalk
#include "blend_walk.cpp"
#undef main
#define main mainWays
#include "blend_ways.cpp"
#undef main
#define side sideKPart
#define turned turnedKPart
#define main mainKPart
#include "blend_kpart.cpp"
#undef main

/// ChFiKPart_ComputeData with chance numbers: radii as large as the cylinder or the foot of the cone, or larger, any
/// distances and angles, every orientation, bodies of any size. Prints the 2D points of a sphere, too. On the solids of
/// blend_more.hxx also welds with a penetration, and modes that do not belong to the distances.
static int mainKFree(int want) {
  oracle::Out out;
  out.begin("blend_kfree");
  oracle::Rng rng(977ull * theSeed + 3);
  auto pick = [&](int n) { return (int)(rng.next() % (uint64_t)n); };
  auto all = blend::solids();
  if (all.empty()) { out.end(); return 0; }
  TopoDS_Shape built = all[0].second;
  const double sizes[] = {1, 1, 0.02, 0.1, 50, 1000};
  double size = sizes[pick(6)];
  if (size != 1) {
    gp_Trsf t;
    t.SetScale(gp_Pnt(0, 0, 0), size);
    built = BRepBuilderAPI_Transform(built, t, true).Shape();
  }
  Written w = asWritten(built);
  TopTools_IndexedMapOfShape faces, edges;
  TopExp::MapShapes(w.shape, TopAbs_FACE, faces);
  TopExp::MapShapes(w.shape, TopAbs_EDGE, edges);
  TopTools_IndexedDataMapOfShapeListOfShape ef;
  TopExp::MapShapesAndAncestors(w.shape, TopAbs_EDGE, TopAbs_FACE, ef);
  std::vector<int> good;
  for (int i = 1; i <= edges.Extent(); i++) {
    TopoDS_Edge e = TopoDS::Edge(edges(i));
    if (BRep_Tool::Degenerated(e)) continue;
    const auto& l = ef.FindFromKey(e);
    if (l.Extent() != 2 || l.First().IsSame(l.Last())) continue;
    BRepAdaptor_Surface a(TopoDS::Face(l.First())), b(TopoDS::Face(l.Last()));
    if (a.GetType() > GeomAbs_Cone || b.GetType() > GeomAbs_Cone || (a.GetType() != GeomAbs_Plane && b.GetType() != GeomAbs_Plane)) continue;
    good.push_back(i);
  }
  out.case_("{\"kind\":\"solid\",\"name\":" + str(all[0].first) + ",\"brep\":" + brep(w) + "}");
  for (int c = 0; c < want && !good.empty(); c++) {
    int i = good[pick((int)good.size())];
    TopoDS_Edge e = TopoDS::Edge(edges(i));
    const auto& l = ef.FindFromKey(e);
    bool swap = pick(2), o1 = pick(2), o2 = pick(2), of1 = pick(2), of2 = pick(2), rev = pick(2);
    TopoDS_Face a = TopoDS::Face(swap ? l.Last() : l.First()), b = TopoDS::Face(swap ? l.First() : l.Last());
    auto turn = [](bool x) { return x ? TopAbs_REVERSED : TopAbs_FORWARD; };
    a.Orientation(turn(of1));
    b.Orientation(turn(of2));
    occ::handle<BRepAdaptor_Surface> s1 = new BRepAdaptor_Surface(a), s2 = new BRepAdaptor_Surface(b);
    double foot = 0;
    for (const auto& s : {s1, s2}) if (s->GetType() == GeomAbs_Cylinder) foot = s->Cylinder().Radius();
    BRepAdaptor_Curve ec(e);
    if (ec.GetType() == GeomAbs_Circle) foot = ec.Circle().Radius();
    int what = pick(theSeed >= nasty::kMore ? 12 : 8);
    double d1 = size * std::pow(10, rng.uniform(-2, 1)), d2 = d1 * rng.uniform(0.2, 3), angle = rng.uniform(0.02, 1.55);
    if (foot > 0 && pick(3) == 0) d1 = foot * (pick(2) ? 1 : pick(2) ? 1 + 1e-9 : rng.uniform(0.9, 1.1));
    // The ball that just fits into the bottom of a cone.
    for (const auto& s : {s1, s2})
      if (foot > 0 && what < 4 && s->GetType() == GeomAbs_Cone && pick(2)) d1 = foot * std::tan(0.5 * (0.5 * M_PI + (pick(2) ? 1 : -1) * s->Cone().SemiAngle()));
    TopoDS_Edge se = TopoDS::Edge(e.Oriented(turn(rev)));
    std::string s = "{\"kind\":\"free\",\"solid\":" + str(all[0].first) + ",\"edge\":" + std::to_string(i) + ",\"reversed\":" + (rev ? "true" : "false") + ",\"faces\":[" +
                    std::to_string(faces.FindIndex(a)) + "," + std::to_string(faces.FindIndex(b)) + "],\"what\":" + std::to_string(what) + ",\"num\":" + arr({d1, d2, angle}) + ",\"turned\":" +
                    arr({(double)o1, (double)o2, (double)of1, (double)of2}) + ",\"out\":";
    try {
      occ::handle<ChFiDS_Spine> sp;
      if (what < 4) {
        occ::handle<ChFiDS_FilSpine> f = new ChFiDS_FilSpine();
        f->SetEdges(se);
        f->Load();
        f->SetRadius(d1);
        sp = f;
      } else {
        occ::handle<ChFiDS_ChamfSpine> f = new ChFiDS_ChamfSpine();
        f->SetEdges(se);
        f->Load();
        if (what == 4) f->SetDist(d1);
        else if (what == 5) f->SetDists(d1, d2);
        else if (what == 6) f->SetDistAngle(d1, angle);
        else if (what == 8 || what == 9) { f->SetDists(d1, d2); f->SetMode(what == 8 ? ChFiDS_ConstThroatWithPenetrationChamfer : ChFiDS_ConstThroatChamfer); }
        else if (what == 10) { f->SetDist(d1); f->SetMode(ChFiDS_ConstThroatWithPenetrationChamfer); }
        else if (what == 11) { f->SetDistAngle(d1, angle); f->SetMode(ChFiDS_ConstThroatChamfer); }
        else { f->SetDist(d1); f->SetMode(ChFiDS_ConstThroatChamfer); }
        sp = f;
      }
      TopOpeBRepDS_DataStructure ds;
      occ::handle<ChFiDS_SurfData> d = new ChFiDS_SurfData();
      bool ok = ChFiKPart_ComputeData::Compute(ds, d, s1, s2, turn(o1), turn(o2), sp, 1);
      std::string nums = dump(ds, d, ok);
      std::vector<double> q;
      if (ok) for (bool first : {true, false}) {
        gp_Pnt2d p1, p2;
        p1 = d->Get2dPoints(first, 1);
        p2 = d->Get2dPoints(first, 2);
        for (double x : {p1.X(), p1.Y(), p2.X(), p2.Y()}) q.push_back(x);
      }
      out.case_(s + nums + ",\"points\":" + arr(q) + "}");
    } catch (std::exception const&) { out.case_(s + "\"raised\"}"); }
  }
  // Corners between a plane face and any other face, whatever its surface is.
  std::vector<int> planes;
  for (int i = 1; i <= faces.Extent(); i++) if (BRepAdaptor_Surface(TopoDS::Face(faces(i))).GetType() == GeomAbs_Plane) planes.push_back(i);
  for (int c = 0; c < want && !planes.empty(); c++) {
    int f1 = planes[pick((int)planes.size())], f2 = 1 + pick(faces.Extent()), f3 = planes[pick((int)planes.size())], f4 = planes[pick((int)planes.size())];
    auto at = [&](int k) { TopoDS_Face f = TopoDS::Face(faces(k)); f.Orientation(TopAbs_FORWARD); return new BRepAdaptor_Surface(f); };
    occ::handle<BRepAdaptor_Surface> s1 = at(f1), s2 = at(f2);
    std::vector<double> q;
    for (int k : {f1, f1, f2, f2}) {
      double a, b, d, e;
      BRepTools::UVBounds(TopoDS::Face(faces(k)), a, b, d, e);
      double u = rng.uniform(a, b), v = rng.uniform(d, e);
      if (pick(8) == 0) u = a;
      if (pick(8) == 0) v = e;
      q.push_back(u);
      q.push_back(v);
    }
    if (pick(3) == 0) q[7] = q[5];
    double r = size * std::pow(10, rng.uniform(-1.5, 0.8)), R = pick(4) == 0 ? r : size * std::pow(10, rng.uniform(-1, 1));
    if (pick(3) == 0) R = s1->Value(q[0], q[1]).Distance(s2->Value(q[4], q[5]));
    int bits = pick(16), kind = pick(4) == 0 ? 2 : pick(2);
    auto ori = [&](int b) { return bits >> b & 1 ? TopAbs_REVERSED : TopAbs_FORWARD; };
    std::string s = "{\"kind\":\"corner_free\",\"solid\":" + str(all[0].first) + ",\"what\":" + std::to_string(kind) + ",\"faces\":[" + std::to_string(f1) + "," + std::to_string(f2) + "," +
                    std::to_string(f3) + "," + std::to_string(f4) + "],\"bits\":" + std::to_string(bits) + ",\"num\":" + arr({r, R}) + ",\"uv\":" + arr(q) + ",\"out\":";
    auto P = [&](int k) { return gp_Pnt2d(q[2 * k], q[2 * k + 1]); };
    try {
      TopOpeBRepDS_DataStructure ds;
      occ::handle<ChFiDS_SurfData> d = new ChFiDS_SurfData();
      bool ok;
      if (kind == 0) ok = ChFiKPart_ComputeData::ComputeCorner(ds, d, s1, s2, ori(0), ori(1), ori(2), ori(3), r, R, P(0), P(1), P(2), P(3));
      else if (kind == 1) ok = ChFiKPart_ComputeData::ComputeCorner(ds, d, s1, s2, ori(0), ori(1), ori(2), ori(3), r, P(0), P(2), P(3));
      else ok = ChFiKPart_ComputeData::ComputeCorner(ds, d, s1, at(f3), at(f4), ori(0), ori(1), ori(2), ori(3), r);
      out.case_(s + dump(ds, d, ok) + "}");
    } catch (std::exception const&) { out.case_(s + "\"raised\"}"); }
  }
  out.end();
  return 0;
}

int main(int argc, char** argv) {
  if (argc < 3) return 2;
  std::string what = argv[1];
  theSeed = std::atoi(argv[2]);
  if (what == "name") {
    auto l = blend::solids();
    if (l.empty()) { std::printf("%d -\n", theSeed); return 0; }
    TopTools_IndexedMapOfShape f, e;
    TopExp::MapShapes(l[0].second, TopAbs_FACE, f);
    TopExp::MapShapes(l[0].second, TopAbs_EDGE, e);
    std::printf("%d %s faces %d edges %d valid %d\n", theSeed, l[0].first.c_str(), f.Extent(), e.Extent(), (int)BRepCheck_Analyzer(l[0].second).IsValid());
    return 0;
  }
  char all[] = "all", sections[] = "sections", own[] = "own";
  char* args[] = {argv[0], what == "sections" ? sections : what == "kpart" ? own : all, nullptr};
  if (what == "kfree") return mainKFree(argc > 3 ? std::atoi(argv[3]) : 100);
  if (what == "walk") return mainWalk(2, args);
  if (what == "kpart") return mainKPart(2, args);
  return mainWays(2, args);
}
