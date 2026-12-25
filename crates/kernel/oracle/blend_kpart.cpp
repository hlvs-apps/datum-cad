// ChFiKPart_ComputeData on the faces beside the edges of the solids: fillets and the three kinds of chamfer between
// planes, cylinders and cones, with all orientations, and the corners as sphere, torus and joint of three planes.
#include "blend_common.hxx"
#include <ChFiDS_ChamfSpine.hxx>
#include <ChFiDS_FilSpine.hxx>
#include <ChFiDS_SurfData.hxx>
#include <ChFiKPart_ComputeData.hxx>
#include <Geom2d_Curve.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Plane.hxx>
#include <Standard_Failure.hxx>
#include <TopOpeBRepDS_DataStructure.hxx>

using namespace blend;

static void curve2d(std::vector<double>& v, const occ::handle<Geom2d_Curve>& c) {
  v.push_back(c.IsNull() ? 0 : 1);
  if (c.IsNull()) return;
  v.push_back(c->FirstParameter());
  v.push_back(c->LastParameter());
  for (double t : {0.2, 1.1}) {
    gp_Pnt2d p;
    gp_Vec2d d;
    c->D1(t, p, d);
    v.push_back(p.X()); v.push_back(p.Y()); v.push_back(d.X()); v.push_back(d.Y());
  }
}

static void side(std::vector<double>& v, TopOpeBRepDS_DataStructure& ds, const ChFiDS_FaceInterference& i) {
  v.push_back(i.LineIndex());
  v.push_back((int)i.Transition());
  v.push_back(i.FirstParameter());
  v.push_back(i.LastParameter());
  if (i.LineIndex() > 0 && !ds.Curve(i.LineIndex()).Curve().IsNull()) {
    occ::handle<Geom_Curve> c = ds.Curve(i.LineIndex()).Curve();
    for (double t : {0.2, 1.1}) {
      gp_Pnt p;
      gp_Vec d;
      c->D1(t, p, d);
      add(v, p);
      add(v, d);
    }
  }
  curve2d(v, i.PCurveOnFace());
  curve2d(v, i.PCurveOnSurf());
}

static std::string dump(TopOpeBRepDS_DataStructure& ds, const occ::handle<ChFiDS_SurfData>& d, bool ok) {
  std::vector<double> v{(double)ok};
  if (!ok) return arr(v);
  occ::handle<Geom_Surface> s = ds.Surface(d->Surf()).Surface();
  v.push_back((int)d->Orientation());
  for (double t : {0.3, 1.9}) {
    gp_Pnt p;
    gp_Vec a, b;
    s->D1(t, 0.4 - t, p, a, b);
    add(v, p); add(v, a); add(v, b);
  }
  side(v, ds, d->InterferenceOnS1());
  side(v, ds, d->InterferenceOnS2());
  for (int i = 0; i < 2; i++)
    for (int on = 1; on <= 2; on++) {
      const ChFiDS_CommonPoint& c = d->Vertex(i == 0, on);
      add(v, c.Point());
      v.push_back(c.Tolerance());
      v.push_back(c.IsOnArc());
    }
  return arr(v);
}

static TopoDS_Shape turned(const TopoDS_Shape& s) {
  gp_Trsf t, m;
  t.SetRotation(gp_Ax1(gp_Pnt(1, 2, 3), gp_Dir(0.3, -0.5, 0.8)), 0.7);
  m.SetTranslation(gp_Vec(3, -2, 5));
  return s.Moved(TopLoc_Location(m * t));
}

int main(int argc, char** argv) {
  bool small = argc > 1 && std::string(argv[1]) == "small";
  oracle::Out out;
  out.begin("blend_kpart");
  int n = 0;
  std::vector<std::pair<std::string, TopoDS_Shape>> all;
  bool own = argc > 1 && std::string(argv[1]) == "own";
  for (auto& [name, s] : solids())
    if (own || name == "box" || name == "cylinder" || name == "cone" || name == "boss" || name == "cone_cut" || name == "wedge") all.push_back({name, s});
  if (!own) {
  // Cylinder walls that meet planes in lines, from inside and outside, at right and at other angles.
  TopoDS_Shape cyl = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 5, 9).Solid();
  all.push_back({"flat_out", BRepAlgoAPI_Cut(cyl, boxAt(3, -10, -1, 10, 20, 20)).Shape()});
  all.push_back({"flat_mid", BRepAlgoAPI_Cut(cyl, boxAt(-1.5, -10, -1, 20, 20, 20)).Shape()});
  all.push_back({"groove", BRepAlgoAPI_Cut(boxAt(-8, -3, 0, 16, 12, 9), cyl).Shape()});
  all.push_back({"rail", BRepAlgoAPI_Fuse(boxAt(-8, -9, 0, 16, 12, 9), cyl).Shape()});
  size_t plain = all.size();
  for (size_t i = 0; i < plain; i++) all.push_back({all[i].first + "_turned", turned(all[i].second)});
  }
  for (auto& [name, built] : all) {
    Written w = asWritten(built);
    TopTools_IndexedMapOfShape faces, edges;
    TopExp::MapShapes(w.shape, TopAbs_FACE, faces);
    TopExp::MapShapes(w.shape, TopAbs_EDGE, edges);
    TopTools_IndexedDataMapOfShapeListOfShape ef;
    TopExp::MapShapesAndAncestors(w.shape, TopAbs_EDGE, TopAbs_FACE, ef);
    bool used = !small || name == "box" || name == "boss" || name == "groove" || name == "cone_cut_turned";
    if (!used) continue;
    out.case_("{\"kind\":\"solid\",\"name\":" + str(name) + ",\"brep\":" + brep(w) + "}");
    for (int i = 1; i <= edges.Extent(); i++) {
      TopoDS_Edge e = TopoDS::Edge(edges(i));
      if (BRep_Tool::Degenerated(e)) continue;
      const auto& l = ef.FindFromKey(e);
      if (l.Extent() != 2 || l.First().IsSame(l.Last())) continue;
      for (int c = 0; c < 128; c++) {
        bool swap = c & 1, o1 = c & 2, o2 = c & 4, of = c & 8;
        int what = c >> 4;
        n++;
        if (n % (small ? 37 : thin())) continue;
        TopoDS_Face a = TopoDS::Face(swap ? l.Last() : l.First()), b = TopoDS::Face(swap ? l.First() : l.Last());
        a.Orientation(of ? TopAbs_REVERSED : TopAbs_FORWARD);
        b.Orientation(o1 ? TopAbs_REVERSED : TopAbs_FORWARD);
        occ::handle<BRepAdaptor_Surface> s1 = new BRepAdaptor_Surface(a), s2 = new BRepAdaptor_Surface(b);
        TopAbs_Orientation or1 = o1 ? TopAbs_REVERSED : TopAbs_FORWARD, or2 = o2 ? TopAbs_REVERSED : TopAbs_FORWARD;
        occ::handle<ChFiDS_Spine> sp;
        TopoDS_Edge se = TopoDS::Edge(e.Oriented(c % 3 == 0 ? TopAbs_REVERSED : TopAbs_FORWARD));
        if (what < 2) {
          occ::handle<ChFiDS_FilSpine> f = new ChFiDS_FilSpine();
          f->SetEdges(se);
          f->Load();
          f->SetRadius(what == 0 ? 0.7 : 1.4);
          sp = f;
        } else {
          occ::handle<ChFiDS_ChamfSpine> f = new ChFiDS_ChamfSpine();
          f->SetEdges(se);
          f->Load();
          if (what == 2) f->SetDist(0.8);
          else if (what == 3) f->SetDists(0.6, 1.1);
          else if (what == 4) f->SetDistAngle(0.7, 0.6);
          else if (what == 5) f->SetDistAngle(0.5, 1.0);
          else if (what == 6) { f->SetDist(0.5); f->SetMode(ChFiDS_ConstThroatChamfer); }
          else { f->SetDists(0.5, 0.9); f->SetMode(ChFiDS_ConstThroatWithPenetrationChamfer); }
          sp = f;
        }
        TopOpeBRepDS_DataStructure ds;
        occ::handle<ChFiDS_SurfData> d = new ChFiDS_SurfData();
        std::string s = "{\"kind\":\"edge\",\"solid\":" + str(name) + ",\"edge\":" + std::to_string(i) + ",\"reversed\":" + (c % 3 == 0 ? "true" : "false") + ",\"faces\":[" +
                        std::to_string(faces.FindIndex(a)) + "," + std::to_string(faces.FindIndex(b)) + "],\"c\":" + std::to_string(c) + ",\"out\":";
        try {
          bool ok = ChFiKPart_ComputeData::Compute(ds, d, s1, s2, or1, or2, sp, 1);
          out.case_(s + dump(ds, d, ok) + "}");
        } catch (std::exception const&) { out.case_(s + "\"raised\"}"); }
      }
    }
  }
  // Corners. The surfaces are made from numbers, so that the test can build the same ones.
  oracle::Rng rng(77);
  for (int c = 0; c < (small ? 24 : own ? 0 : 600); c++) {
    int kind = c % 3;
    std::vector<double> in;
    // Location, main direction and X direction, as they go into the constructors.
    auto place = [&]() {
      double q[9];
      for (int i = 0; i < 3; i++) q[i] = rng.uniform(-2, 2);
      q[3] = rng.uniform(-1, 1); q[4] = rng.uniform(-1, 1); q[5] = rng.uniform(0.2, 1);
      q[6] = 1; q[7] = rng.uniform(-0.5, 0.5); q[8] = rng.uniform(-0.5, 0.5);
      in.insert(in.end(), q, q + 9);
      return gp_Ax3(gp_Pnt(q[0], q[1], q[2]), gp_Dir(q[3], q[4], q[5]), gp_Dir(q[6], q[7], q[8]));
    };
    int bits = (int)(rng.next() % 16);
    auto ori = [&](int b) { return bits >> b & 1 ? TopAbs_REVERSED : TopAbs_FORWARD; };
    TopOpeBRepDS_DataStructure ds;
    occ::handle<ChFiDS_SurfData> d = new ChFiDS_SurfData();
    std::string s;
    try {
      gp_Ax3 a = place();
      occ::handle<GeomAdaptor_Surface> s1 = new GeomAdaptor_Surface(new Geom_Plane(gp_Pln(a)));
      double r = rng.uniform(0.3, 1.2);
      bool ok;
      if (kind == 0) {
        // A torus round a cylinder on the plane.
        double R = rng.uniform(2, 4), u1 = rng.uniform(0, 3), u2 = u1 + rng.uniform(0.3, 2);
        occ::handle<GeomAdaptor_Surface> s2 = new GeomAdaptor_Surface(new Geom_CylindricalSurface(a, R), 0, 2 * M_PI, -5, 5);
        std::vector<double> x{R, r, u1, u2, (double)bits};
        double k = bits & 4 ? R + r : R - r;
        gp_Pnt2d p1(k * std::cos(u1), k * std::sin(u1)), p2(k * std::cos(u2), k * std::sin(u2));
        ok = ChFiKPart_ComputeData::ComputeCorner(ds, d, s1, s2, ori(0), TopAbs_FORWARD, ori(1), ori(2), r, k, p1, p2, gp_Pnt2d(u1, r), gp_Pnt2d(u2, r));
        in.insert(in.end(), x.begin(), x.end());
        in.push_back(k); in.push_back(p1.X()); in.push_back(p1.Y()); in.push_back(p2.X()); in.push_back(p2.Y());
      } else if (kind == 1) {
        gp_Ax3 b = place();
        occ::handle<GeomAdaptor_Surface> s2 = new GeomAdaptor_Surface(new Geom_Plane(gp_Pln(b)));
        gp_Pnt2d p(rng.uniform(-2, 2), rng.uniform(-2, 2)), q1(rng.uniform(-2, 2), rng.uniform(-2, 2)), q2(rng.uniform(-2, 2), rng.uniform(-2, 2));
        for (double x : {r, (double)bits, p.X(), p.Y(), q1.X(), q1.Y(), q2.X(), q2.Y()}) in.push_back(x);
        ok = ChFiKPart_ComputeData::ComputeCorner(ds, d, s1, s2, ori(0), ori(1), ori(2), ori(3), r, p, q1, q2);
      } else {
        gp_Ax3 b = place(), e = place();
        occ::handle<GeomAdaptor_Surface> s2 = new GeomAdaptor_Surface(new Geom_Plane(gp_Pln(b))), s3 = new GeomAdaptor_Surface(new Geom_Plane(gp_Pln(e)));
        in.push_back(r);
        in.push_back(bits);
        ok = ChFiKPart_ComputeData::ComputeCorner(ds, d, s1, s2, s3, ori(0), ori(1), ori(2), ori(3), r);
      }
      s = dump(ds, d, ok);
    } catch (std::exception const&) { s = "\"raised\""; }
    out.case_("{\"kind\":\"corner\",\"what\":" + std::to_string(kind) + ",\"in\":" + arr(in) + ",\"out\":" + s + "}");
  }
  out.end();
  return 0;
}
