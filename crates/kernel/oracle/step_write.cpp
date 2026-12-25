// What STEPControl_Writer writes, as the text of a file, and what became of each part of the shape.
//   step_write             some of the shapes made here, each with settings of its own
//   step_write all         all of them
//   step_write validation  bodies with the properties for a check beside them (setting "validation": how often)
//   step_write FILE...     the shapes of .brep files, each with a few settings that depend on its place in the list
// {"name":N,"input":[BREP,..],"modes":[M,..],"set":{NAME:VALUE,..},"status":[S,..],"output":TEXT,"parts":[TEXT,..],"messages":[TEXT,..]}: the
// shapes are transferred one after the other into one file. PARTS: for each part of the first shape, in the order of
// TopExp::MapShapes, its results: `v` if there was a message before the first one, then CLASS#NUMBER for an entity, `S` for
// a shape, `L` for a list.
#include <APIHeaderSection_MakeHeader.hxx>
#include <BOPAlgo_Builder.hxx>
#include <BRepAlgoAPI_BuilderAlgo.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRep_TEdge.hxx>
#include <BRep_Tool.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <GeomAPI_PointsToBSpline.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_Circle.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_Hyperbola.hxx>
#include <Geom_Line.hxx>
#include <Geom_OffsetCurve.hxx>
#include <Geom_OffsetSurface.hxx>
#include <Geom_Parabola.hxx>
#include <Geom_Plane.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <HeaderSection_FileName.hxx>
#include <Interface_Static.hxx>
#include <NCollection_HArray1.hxx>
#include <StepData_Factors.hxx>
#include <STEPConstruct_ValidationProps.hxx>
#include <STEPControl_Writer.hxx>
#include <StepData_StepModel.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_CompSolid.hxx>
#include <TopoDS_Iterator.hxx>
#include <TransferBRep.hxx>
#include <gp_Lin.hxx>
#include <gp_Pln.hxx>
#include <TransferBRep_ShapeBinder.hxx>
#include <TransferBRep_ShapeMapper.hxx>
#include <Transfer_FinderProcess.hxx>
#include <Transfer_SimpleBinderOfTransient.hxx>
#include <Transfer_TransientListBinder.hxx>
#include <Transfer_VoidBinder.hxx>
#include <XSControl_TransferWriter.hxx>
#include <XSControl_WorkSession.hxx>
#include <functional>
#include <map>
#include <set>
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>

#include "heal_common.hxx"
#include "step_common.hxx"

typedef std::map<std::string, double> Settings;
struct Case {
  std::string name;
  std::vector<TopoDS_Shape> shapes;
  std::vector<int> modes;
  Settings set;
};

static DESTEP_Parameters parameters(const Settings &set) {
  DESTEP_Parameters p;
  p.InitFromStatic();
  for (const auto &[name, v] : set) {
    const int i = int(v);
    if (name == "schema") p.WriteSchema = DESTEP_Parameters::WriteMode_StepSchema(i);
    else if (name == "unit") p.WriteUnit = UnitsMethods_LengthUnit(i);
    else if (name == "assembly") p.WriteAssembly = DESTEP_Parameters::WriteMode_Assembly(i);
    else if (name == "pcurves") p.WriteSurfaceCurMode = i != 0;
    else if (name == "vertex") p.WriteVertexMode = DESTEP_Parameters::WriteMode_VertexMode(i);
    else if (name == "nonmanifold") p.WriteNonmanifold = i != 0;
    else if (name == "tessellated") p.WriteTessellated = DESTEP_Parameters::RWMode_Tessellated(i);
    else if (name == "precision") p.WritePrecisionMode = DESTEP_Parameters::WriteMode_PrecisionMode(i);
    else if (name == "precision_val") p.WritePrecisionVal = v;
    else if (name == "angle") p.AngleUnit = DESTEP_Parameters::AngleUnitMode(i);
    else if (name == "scaling") p.WriteScalingTrsf = i != 0;
    else if (name == "clean") p.CleanDuplicates = i != 0;
    else if (name == "validation") continue;
    else std::fprintf(stderr, "no setting %s\n", name.c_str()), std::exit(2);
  }
  return p;
}

static std::string results(const occ::handle<Transfer_FinderProcess> &fp, const occ::handle<Interface_InterfaceModel> &model, const TopoDS_Shape &s) {
  std::string all;
  const occ::handle<TransferBRep_ShapeMapper> mapper = new TransferBRep_ShapeMapper(s);
  bool first = true;
  for (occ::handle<Transfer_Binder> b = fp->Find(mapper); !b.IsNull(); b = b->NextResult(), first = false) {
    if (const auto simple = occ::down_cast<Transfer_SimpleBinderOfTransient>(b); !simple.IsNull()) {
      const occ::handle<Standard_Transient> e = simple->Result();
      all += std::string(" ") + e->DynamicType()->Name() + "#" + std::to_string(model->Number(e));
    } else if (b->IsKind(STANDARD_TYPE(TransferBRep_ShapeBinder))) {
      all += " S";
    } else if (b->IsKind(STANDARD_TYPE(Transfer_TransientListBinder))) {
      all += " L";
    } else if (first && !b->HasResult() && !b->NextResult().IsNull()) {
      all += " v";
    }
  }
  return all.empty() ? all : all.substr(1);
}

// With the triangles, which heal::text leaves out.
static std::string text(const TopoDS_Shape &s, bool normals) {
  std::ostringstream o;
  o.imbue(std::locale(std::locale::classic(), new heal::AllDigits));
  BRepTools::Write(s, o, true, normals, TopTools_FormatVersion_VERSION_3);
  return o.str();
}

static std::string run(const Case &c) {
  std::vector<std::string> texts;
  std::vector<TopoDS_Shape> shapes;
  std::string out = "{\"name\":" + step::json(c.name) + ",\"input\":[";
  for (size_t i = 0; i < c.shapes.size(); ++i) {
    // Shapes that share parts have to share them after reading, too: they are written as one compound.
    if (i > 0) out += ",";
    texts.push_back(text(c.shapes[i], c.name.find("normals") != std::string::npos));
    out += step::json(texts.back());
    shapes.push_back(heal::read(texts.back()));
  }
  out += "],\"modes\":[";
  for (size_t i = 0; i < c.modes.size(); ++i) out += (i ? "," : "") + std::to_string(c.modes[i]);
  out += "],\"set\":{";
  const char *sep = "";
  for (const auto &[name, v] : c.set) out += sep + step::json(name) + ":" + oracle::num(v), sep = ",";
  out += "}";
  // Each case runs in a process of its own: OCCT counts products and links for as long as a process lives, and may crash.
  int ends[2];
  if (pipe(ends) != 0) std::exit(3);
  std::fflush(stdout);
  const pid_t child = fork();
  if (child == 0) {
    close(ends[0]);
    const rlimit none = {0, 0};
    setrlimit(RLIMIT_CORE, &none);
    // The messages of the transfer go to stdout.
    if (std::freopen("/dev/null", "w", stdout) == nullptr) _exit(5);
    STEPControl_Writer writer;
    const DESTEP_Parameters p = parameters(c.set);
    std::string answer = ",\"status\":[";
    for (size_t i = 0; i < shapes.size(); ++i) answer += (i ? "," : "") + std::to_string(int(writer.Transfer(shapes[i], STEPControl_StepModelType(c.modes[i]), p)));
    if (p.CleanDuplicates) writer.CleanDuplicateEntities();
    if (const auto times = c.set.find("validation"); times != c.set.end()) {
      for (int k = 0; k < int(times->second); ++k) {
        writer.WS()->ComputeGraph(true);
        STEPConstruct_ValidationProps props(writer.WS());
        for (const TopAbs_ShapeEnum t : {TopAbs_COMPOUND, TopAbs_SOLID, TopAbs_SHELL, TopAbs_FACE, TopAbs_EDGE}) {
          TopTools_IndexedMapOfShape of;
          TopExp::MapShapes(shapes[0], t, of);
          for (int i = 1; i <= of.Extent() && i <= 2; ++i) {
            const bool volume = props.AddVolume(of(i), 1.5 * i), area = props.AddArea(of(i), 2.5 * i);
            answer += "," + std::to_string(volume + 2 * area + 4 * props.AddCentroid(of(i), gp_Pnt(i, 2, 3)));
          }
        }
      }
    }
    const occ::handle<StepData_StepModel> model = writer.Model();
    APIHeaderSection_MakeHeader().Apply(model);
    APIHeaderSection_MakeHeader header(model);
    header.SetTimeStamp(new TCollection_HAsciiString("2026-12-25T12:00:00"));
    std::ostringstream text;
    writer.WriteStream(text);
    answer += "],\"output\":" + step::json(text.str()) + ",\"parts\":[";
    TopTools_IndexedMapOfShape map;
    TopExp::MapShapes(shapes[0], map);
    const occ::handle<Transfer_FinderProcess> fp = writer.WS()->TransferWriter()->FinderProcess();
    for (int i = 1; i <= map.Extent(); ++i) answer += (i > 1 ? "," : "") + step::json(results(fp, model, map(i)));
    answer += "],\"messages\":[";
    const char *comma = "";
    for (int i = 1; i <= fp->NbMapped(); ++i)
      for (int k = 1; k <= fp->MapItem(i)->Check()->NbFails(); ++k) answer += comma + step::json(fp->MapItem(i)->Check()->CFail(k)), comma = ",";
    answer += "]";
    for (size_t at = 0; at < answer.size();) {
      const ssize_t n = write(ends[1], answer.data() + at, answer.size() - at);
      if (n <= 0) _exit(4);
      at += size_t(n);
    }
    close(ends[1]);
    _exit(0);
  }
  close(ends[1]);
  std::string answer;
  char buffer[65536];
  for (ssize_t n; (n = read(ends[0], buffer, sizeof buffer)) > 0;) answer.append(buffer, size_t(n));
  close(ends[0]);
  int status = 0;
  waitpid(child, &status, 0);
  return out + (status == 0 ? answer : ",\"crash\":true") + "}";
}

static BRep_Builder B;
static gp_Ax2 ax(double x, double y, double z, double dx, double dy, double dz) { return gp_Ax2(gp_Pnt(x, y, z), gp_Dir(dx, dy, dz)); }
static TopoDS_Compound compound(std::initializer_list<TopoDS_Shape> parts) {
  TopoDS_Compound c;
  B.MakeCompound(c);
  for (const TopoDS_Shape &s : parts) B.Add(c, s);
  return c;
}
static gp_Trsf place(double x, double angle) {
  gp_Trsf t, r;
  t.SetTranslation(gp_Vec(x, 2, 3));
  r.SetRotation(gp_Ax1(gp_Pnt(1, 0, 0), gp_Dir(1, 2, 2)), angle);
  return t * r;
}
static TopoDS_Shape moved(const TopoDS_Shape &s, const gp_Trsf &t) { return s.Moved(TopLoc_Location(t), false); }
static occ::handle<Geom_BSplineCurve> ring(double r) {
  occ::handle<NCollection_HArray1<gp_Pnt>> p = new NCollection_HArray1<gp_Pnt>(1, 7);
  for (int i = 1; i <= 7; ++i) {
    const double a = 2 * M_PI * (i - 1) / 7, q = r * (1 + 0.15 * std::cos(3 * a));
    p->SetValue(i, gp_Pnt(q * std::cos(a), q * std::sin(a), 0));
  }
  GeomAPI_Interpolate g(p, true, 1e-7);
  g.Perform();
  return g.Curve();
}

static std::vector<Case> own() {
  std::vector<Case> all;
  auto add = [&](const std::string &name, const std::function<TopoDS_Shape()> &make, int mode = 0, Settings set = {}) {
    try {
      all.push_back({name, {make()}, {mode}, set});
    } catch (const Standard_Failure &e) {
      std::fprintf(stderr, "no %s: %s\n", name.c_str(), e.what());
    }
  };
  const TopoDS_Shape box = BRepPrimAPI_MakeBox(10, 20, 30).Shape();
  const TopoDS_Shape cube = BRepPrimAPI_MakeBox(gp_Pnt(1, 1, 1), 2, 2, 2).Shape();
  const TopoDS_Shape ball = BRepPrimAPI_MakeSphere(7).Shape();
  const TopoDS_Shape rod = BRepPrimAPI_MakeCylinder(5, 12).Shape();
  auto hollow = [&] { return BRepAlgoAPI_Cut(BRepAlgoAPI_Cut(box, cube).Shape(), BRepPrimAPI_MakeSphere(gp_Pnt(6, 12, 20), 2).Shape()).Shape(); };
  auto shell_of = [](const TopoDS_Shape &s) { return TopExp_Explorer(s, TopAbs_SHELL).Current(); };
  auto face_of = [](const TopoDS_Shape &s, int i) {
    TopExp_Explorer e(s, TopAbs_FACE);
    while (i-- > 0) e.Next();
    return e.Current();
  };
  auto open_box = [&] {
    TopoDS_Shell shell;
    B.MakeShell(shell);
    for (int i = 0; i < 5; ++i) B.Add(shell, face_of(box, i));
    return TopoDS_Shape(shell);
  };
  auto on = [](const occ::handle<Geom_Surface> &s, double u1, double u2, double v1, double v2) { return BRepBuilderAPI_MakeFace(s, u1, u2, v1, v2, 1e-7).Shape(); };

  // Solids.
  add("box", [&] { return box; });
  add("cylinder", [&] { return rod; });
  add("ball", [&] { return ball; });
  add("cone", [&] { return BRepPrimAPI_MakeCone(6, 0, 10).Shape(); });
  add("torus", [&] { return BRepPrimAPI_MakeTorus(9, 3).Shape(); });
  add("ball part", [&] { return BRepPrimAPI_MakeSphere(7, -0.6, 1.1, 4.0).Shape(); });
  add("hollow", hollow);
  add("mirrored", [&] {
    gp_Trsf t;
    t.SetMirror(ax(1, 2, 3, 1, 2, 2));
    return BRepBuilderAPI_Transform(BRepAlgoAPI_Cut(rod, BRepPrimAPI_MakeCone(ax(0, 0, -1, 1, 0, 0), 1, 3, 10).Shape()).Shape(), t, true).Shape();
  });
  add("reversed", [&] { return BRepPrimAPI_MakeBox(1, 2, 3).Shape().Reversed(); });
  add("spline", [&] { return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(ring(8)).Edge()).Wire(), true).Shape(), gp_Vec(1, 2, 10)).Shape(); });
  add("revolved", [&] {
    const TopoDS_Edge a = BRepBuilderAPI_MakeEdge(occ::handle<Geom_Curve>(new Geom_Ellipse(gp_Ax2(gp_Pnt(10, 0, 0), gp_Dir(0, 1, 0)), 3, 2)));
    return BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeWire(a).Wire(), true).Shape(), gp_Ax1(gp_Pnt(), gp_Dir(0, 0, 1)), 2.).Shape();
  });
  add("inch", [&] { return rod; }, 0, {{"unit", 1}});
  add("micron degrees", [&] { return rod; }, 0, {{"unit", 9}, {"angle", 2}});
  add("no pcurves", [&] { return rod; }, 0, {{"pcurves", 0}});
  add("greatest", [&] { return rod; }, 0, {{"precision", 1}, {"schema", 1}});
  add("least", [&] { return rod; }, 0, {{"precision", -1}, {"schema", 2}});
  add("given precision", [&] { return rod; }, 0, {{"precision", 2}, {"precision_val", 0.03}, {"schema", 5}});

  // The kinds of representation.
  for (const int mode : {1, 2, 3, 4, 5, 6, 7})
    for (const auto &[name, s] : std::vector<std::pair<std::string, TopoDS_Shape>>{{"box", cube}, {"rod", rod}, {"hollow", hollow()}, {"shell", shell_of(cube)}, {"face", face_of(rod, 0)}, {"edge", TopExp_Explorer(rod, TopAbs_EDGE).Current()}})
      if (mode != 7 || name == "box") add(name + " as " + std::to_string(mode), [&s = s] { return s; }, mode);

  // Shells, faces, edges, vertices.
  add("closed shell", [&] { return shell_of(box); });
  add("open shell", open_box);
  add("open solid", [&] { return BRepBuilderAPI_MakeSolid(TopoDS::Shell(open_box())).Shape(); });
  add("face", [&] { return face_of(rod, 0); });
  add("reversed face", [&] { return face_of(rod, 0).Reversed(); });
  add("internal face", [&] { return face_of(box, 0).Oriented(TopAbs_INTERNAL); });
  add("wire", [&] { return TopExp_Explorer(rod, TopAbs_WIRE).Current(); });
  add("edge", [&] { return TopExp_Explorer(rod, TopAbs_EDGE).Current(); });
  add("vertex", [&] { return TopExp_Explorer(rod, TopAbs_VERTEX).Current(); });
  add("line without ends", [&] { return BRepBuilderAPI_MakeEdge(gp_Lin(gp_Pnt(1, 2, 3), gp_Dir(1, 1, 0))).Shape(); });
  add("half line", [&] {
    TopoDS_Edge e;
    B.MakeEdge(e, occ::handle<Geom_Curve>(new Geom_Line(gp_Pnt(1, 2, 3), gp_Dir(1, 1, 0))), 1e-7);
    B.Range(e, 0, 5);
    return e;
  });
  add("offset curve", [&] { return BRepBuilderAPI_MakeEdge(occ::handle<Geom_Curve>(new Geom_OffsetCurve(ring(5), 1, gp_Dir(0, 0, 1)))).Shape(); });
  add("conics", [&] {
    const occ::handle<Geom_Curve> h = new Geom_Hyperbola(ax(0, 0, 0, 0, 1, 1), 3, 2), p = new Geom_Parabola(ax(1, 0, 0, 0, 1, 1), 3), e = new Geom_Ellipse(ax(1, 0, 5, 0, 1, 1), 3, 2);
    return compound({BRepBuilderAPI_MakeEdge(h, -1, 1).Shape(), BRepBuilderAPI_MakeEdge(p, -1, 2).Shape(), BRepBuilderAPI_MakeEdge(e, 0.5, 2).Shape(), BRepBuilderAPI_MakeEdge(e).Shape(),
                     BRepBuilderAPI_MakeEdge(occ::handle<Geom_Curve>(new Geom_TrimmedCurve(ring(4), 0.2, 0.7))).Shape(), BRepBuilderAPI_MakeEdge(gp_Pnt(1, 2, 3), gp_Pnt(3, 4, 5)).Shape()});
  });
  add("edge without curve", [&] {
    TopoDS_Shape s = BRepPrimAPI_MakeCylinder(5, 12).Shape();
    for (TopExp_Explorer e(s, TopAbs_EDGE); e.More(); e.Next()) B.UpdateEdge(TopoDS::Edge(e.Current()), occ::handle<Geom_Curve>(), 1e-7);
    return s;
  });
  add("edge without curve, as curves", [&] {
    TopoDS_Shape s = BRepPrimAPI_MakeCylinder(5, 12).Shape();
    for (TopExp_Explorer e(s, TopAbs_EDGE); e.More(); e.Next()) B.UpdateEdge(TopoDS::Edge(e.Current()), occ::handle<Geom_Curve>(), 1e-7);
    return s;
  }, 6);

  add("box without curves", [&] {
    const TopoDS_Shape s = heal::read(heal::text(box));
    for (TopExp_Explorer e(s, TopAbs_EDGE); e.More(); e.Next()) B.UpdateEdge(TopoDS::Edge(e.Current()), occ::handle<Geom_Curve>(), 1e-7);
    return s;
  });
  add("box without curves, as curves", [&] {
    const TopoDS_Shape s = heal::read(heal::text(box));
    for (TopExp_Explorer e(s, TopAbs_EDGE); e.More(); e.Next()) B.UpdateEdge(TopoDS::Edge(e.Current()), occ::handle<Geom_Curve>(), 1e-7);
    return s;
  }, 6);

  // Two arcs that make up a closed curve. The vertices of short ones may lie on one another, and may be mixed up.
  const occ::handle<Geom_Curve> loops[] = {ring(4), new Geom_Circle(ax(1, 2, 0, 0, 0, 1), 4), new Geom_Ellipse(ax(1, 2, 0, 0, 0, 1), 4, 3)};
  for (int i = 0; i < 3; ++i)
    for (const double part : {0.3, 0.08, 0.001, 1e-9})
      for (const double tol : {1e-7, 0.1})
        for (const bool mixed : {false, true}) {
          const occ::handle<Geom_Curve> c = loops[i];
          const double period = c->LastParameter() - c->FirstParameter(), a = c->FirstParameter() + 0.4 * period, b = a + part * period;
          add("arcs " + std::to_string(i) + " " + oracle::num(part) + " " + oracle::num(tol) + (mixed ? " mixed" : ""), [&] {
            TopoDS_Vertex v, w;
            B.MakeVertex(v, c->Value(mixed ? b : a), tol);
            B.MakeVertex(w, c->Value(mixed ? a : b), tol);
            TopoDS_Edge e, f;
            B.MakeEdge(e, c, 1e-7);
            B.Add(e, v.Oriented(TopAbs_FORWARD));
            B.Add(e, w.Oriented(TopAbs_REVERSED));
            B.Range(e, a, b);
            B.MakeEdge(f, c, 1e-7);
            B.Add(f, w.Oriented(TopAbs_FORWARD));
            B.Add(f, v.Oriented(TopAbs_REVERSED));
            B.Range(f, b, a + period);
            TopoDS_Wire wire;
            B.MakeWire(wire);
            B.Add(wire, e);
            B.Add(wire, f);
            wire.Closed(true);
            TopoDS_Face face;
            B.MakeFace(face, occ::handle<Geom_Surface>(new Geom_Plane(gp_Ax3(gp_Pnt(1, 0, 0), gp_Dir(0, 0, 1), gp_Dir(3, 4, 0)))), 1e-7);
            B.Add(face, wire);
            return face;
          });
        }

  // What does not belong into a manifold.
  auto with_internal = [&](TopAbs_Orientation edge, TopAbs_Orientation wire) {
    const TopoDS_Shape s = heal::read(heal::text(box));
    const TopoDS_Shape face = face_of(s, 0);
    double u1, u2, v1, v2;
    BRepTools::UVBounds(TopoDS::Face(face), u1, u2, v1, v2);
    const occ::handle<Geom_Surface> plane = BRep_Tool::Surface(TopoDS::Face(face));
    const TopoDS_Edge e = BRepBuilderAPI_MakeEdge(plane->Value(0.7 * u1 + 0.3 * u2, 0.5 * (v1 + v2)), plane->Value(0.3 * u1 + 0.7 * u2, 0.5 * (v1 + v2)));
    TopoDS_Wire w;
    B.MakeWire(w);
    B.Add(w, e.Oriented(edge));
    TopoDS_Shape changed = face.Oriented(TopAbs_FORWARD);
    changed.TShape()->Free(true);
    B.Add(changed, w.Oriented(wire));
    return s;
  };
  add("internal edge", [&] { return with_internal(TopAbs_INTERNAL, TopAbs_FORWARD); });
  add("internal wire", [&] { return with_internal(TopAbs_FORWARD, TopAbs_INTERNAL); });
  add("internal edge as curves", [&] { return with_internal(TopAbs_INTERNAL, TopAbs_FORWARD); }, 6);
  add("face twice", [&] {
    TopoDS_Shell shell;
    B.MakeShell(shell);
    B.Add(shell, face_of(box, 0));
    B.Add(shell, face_of(box, 1));
    B.Add(shell, face_of(box, 0).Reversed());
    return shell;
  });
  add("wire twice", [&] {
    const TopoDS_Shape one = face_of(box, 0);
    TopoDS_Face other;
    B.MakeFace(other, BRep_Tool::Surface(TopoDS::Face(one)), 1e-7);
    B.Add(other, TopExp_Explorer(one.Oriented(TopAbs_FORWARD), TopAbs_WIRE).Current());
    TopoDS_Shell shell;
    B.MakeShell(shell);
    B.Add(shell, one);
    B.Add(shell, other);
    return shell;
  });
  add("face without surface", [&] {
    TopoDS_Face f;
    B.MakeFace(f);
    B.Add(f, TopExp_Explorer(box, TopAbs_WIRE).Current());
    return f;
  });
  add("inside out", [&] {
    TopoDS_Solid s;
    B.MakeSolid(s);
    B.Add(s, shell_of(box).Reversed());
    B.Add(s, shell_of(cube));
    return s;
  });
  for (const int schema : {4, 5}) {
    const Settings set = {{"clean", 1}, {"schema", double(schema)}};
    add("cleaned box " + std::to_string(schema), [&] { return box; }, 0, set);
    add("cleaned hollow " + std::to_string(schema), hollow, 0, set);
    add("cleaned tree " + std::to_string(schema), [&] { return compound({moved(box, place(40, 1)), moved(box, place(80, 2)), rod}); }, 0, set);
  }

  // Surfaces that are written as something else.
  const occ::handle<Geom_Surface> spindle = new Geom_ToroidalSurface(gp_Ax3(gp_Pnt(1, 2, 3), gp_Dir(1, 2, 2)), 3, 5);
  gp_Ax3 left(gp_Pnt(1, 2, 3), gp_Dir(1, 2, 2));
  left.YReverse();
  add("spindle", [&] { return on(spindle, 0, 2 * M_PI, -2, 2); });
  add("whole spindle", [&] { return on(spindle, 0, 2 * M_PI, 0, 2 * M_PI); });
  add("left spindle", [&] { return on(new Geom_ToroidalSurface(left, 3, 5), 0, 1, -2, 2); });
  add("offset spindle", [&] { return on(new Geom_OffsetSurface(spindle, 0.5), 0, 1, -2, 2); });
  add("offset ball", [&] { return on(new Geom_OffsetSurface(new Geom_SphericalSurface(left, 5), 0.5), 0, 1, -1, 1); });
  add("trimmed surface", [&] { return on(new Geom_RectangularTrimmedSurface(new Geom_SphericalSurface(left, 5), 0., 2., -1., 1.), 0, 1, -1, 1); });
  add("cone against its axis", [&] { return on(new Geom_ConicalSurface(left, -0.4, 5), 0, 1, -1, 1); });
  add("curved pcurves", [&] {
    // Sections of a cone lie on it as curves that are no lines.
    return BRepAlgoAPI_Cut(BRepPrimAPI_MakeCone(6, 2, 10).Shape(), BRepPrimAPI_MakeBox(gp_Pnt(1, -10, -10), 30, 30, 30).Shape()).Shape();
  });

  // Assemblies.
  const TopoDS_Shape two = compound({moved(box, place(40, 1)), moved(box, place(80, 2)), rod});
  for (const int assembly : {0, 1, 2}) {
    const std::string n = " " + std::to_string(assembly);
    const Settings set = {{"assembly", double(assembly)}};
    add("instances" + n, [&] { return two; }, 0, set);
    add("tree" + n, [&] { return compound({moved(two, place(5, 1)), moved(two, place(9, 2)), compound({ball}), compound({})}); }, 0, set);
    add("one" + n, [&] { return compound({compound({box})}); }, 0, set);
    add("mixed" + n, [&] {
      return compound({BRepBuilderAPI_MakeVertex(gp_Pnt(1, 2, 3)).Shape(), box, BRepBuilderAPI_MakeVertex(gp_Pnt(4, 2, 3)).Shape(), face_of(rod, 1), TopExp_Explorer(ball, TopAbs_WIRE).Current(),
                       BRepBuilderAPI_MakeEdge(gp_Pnt(1, 2, 3), gp_Pnt(3, 4, 5)).Shape(), compound({BRepBuilderAPI_MakeVertex(gp_Pnt(7, 2, 3)).Shape()}), open_box()});
    }, 0, set);
  }
  add("mixed as curves", [&] { return compound({BRepBuilderAPI_MakeVertex(gp_Pnt(1, 2, 3)).Shape(), cube, BRepBuilderAPI_MakeEdge(gp_Pnt(1, 2, 3), gp_Pnt(3, 4, 5)).Shape()}); }, 6);
  add("vertices", [&] { return compound({BRepBuilderAPI_MakeVertex(gp_Pnt(1, 2, 3)).Shape(), compound({BRepBuilderAPI_MakeVertex(gp_Pnt(4, 2, 3)).Shape()})}); });
  add("single vertices", [&] { return compound({BRepBuilderAPI_MakeVertex(gp_Pnt(1, 2, 3)).Shape(), BRepBuilderAPI_MakeVertex(gp_Pnt(4, 2, 3)).Shape(), box}); }, 0, {{"vertex", 1}});
  add("empty", [&] { return compound({}); });
  add("shared face", [&] { return compound({box, face_of(box, 2), face_of(box, 2).Reversed()}); });
  gp_Trsf scale = place(4, 1);
  scale.SetScaleFactor(2.5);
  add("scaled", [&] { return compound({moved(box, scale), rod}); });
  add("scaled, skipped", [&] { return compound({moved(box, scale), rod}); }, 0, {{"scaling", 0}});
  gp_Trsf mirror;
  mirror.SetMirror(ax(1, 2, 3, 1, 2, 2));
  add("instance mirrored", [&] { return compound({moved(rod, mirror), rod}); });
  add("located", [&] { return moved(rod, place(3, 1)); });
  add("schema 5", [&] { return two; }, 0, {{"schema", 5}});

  // Two solids with a face between them.
  auto cells = [&](bool connected) {
    BRepAlgoAPI_BuilderAlgo f;
    NCollection_List<TopoDS_Shape> l;
    l.Append(BRepPrimAPI_MakeBox(1, 1, 1).Shape());
    l.Append(BRepPrimAPI_MakeBox(gp_Pnt(1, 0, 0), 2, 1, 1).Shape());
    f.SetArguments(l);
    f.Build();
    if (!connected) return f.Shape();
    TopoDS_CompSolid c;
    B.MakeCompSolid(c);
    for (TopExp_Explorer e(f.Shape(), TopAbs_SOLID); e.More(); e.Next()) B.Add(c, e.Current());
    return TopoDS_Shape(c);
  };
  for (const int assembly : {0, 2})
    for (const int nm : {0, 1}) {
      const Settings set = {{"assembly", double(assembly)}, {"nonmanifold", double(nm)}};
      const std::string n = " " + std::to_string(assembly) + std::to_string(nm);
      add("cells" + n, [&] { return cells(false); }, 0, set);
      add("compsolid" + n, [&] { return cells(true); }, 0, set);
      add("cells and more" + n, [&] { return compound({cells(false), rod, compound({ball, cells(false)}), face_of(box, 1)}); }, 0, set);
      add("cells as shells" + n, [&] { return cells(false); }, 5, set);
    }

  // Faces that meet in one edge, solids whose surfaces are turned over by the healing, solids that lie in place.
  auto sheets = [&](bool shells) {
    BRepAlgoAPI_BuilderAlgo f;
    NCollection_List<TopoDS_Shape> l;
    l.Append(BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(), gp_Dir(0, 0, 1)), 0, 1, 0, 1).Shape());
    l.Append(BRepBuilderAPI_MakeFace(gp_Pln(gp_Ax3(gp_Pnt(0.5, 0, 0), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0))), 0, 1, 0, 1).Shape());
    f.SetArguments(l);
    f.Build();
    if (!shells) return f.Shape();
    TopoDS_Compound c;
    B.MakeCompound(c);
    for (TopExp_Explorer e(f.Shape(), TopAbs_FACE); e.More(); e.Next()) {
      TopoDS_Shell shell;
      B.MakeShell(shell);
      B.Add(shell, e.Current());
      B.Add(c, shell);
    }
    return TopoDS_Shape(c);
  };
  auto rods = [&] {
    BRepAlgoAPI_BuilderAlgo f;
    NCollection_List<TopoDS_Shape> l;
    l.Append(BRepPrimAPI_MakeCylinder(2, 3).Shape());
    l.Append(BRepAlgoAPI_Cut(BRepPrimAPI_MakeCylinder(3, 3).Shape(), BRepPrimAPI_MakeCylinder(2, 3).Shape()).Shape());
    f.SetArguments(l);
    f.Build();
    return f.Shape();
  };
  for (const int assembly : {0, 2})
    for (const int mode : {0, 5}) {
      const Settings set = {{"assembly", double(assembly)}, {"nonmanifold", 1}};
      const std::string n = " " + std::to_string(assembly) + std::to_string(mode);
      add("sheets" + n, [&] { return sheets(false); }, mode, set);
      add("sheets as shells" + n, [&] { return sheets(true); }, mode, set);
      add("rods" + n, rods, mode, set);
      add("mirrored rods" + n, [&] {
        gp_Trsf t;
        t.SetMirror(ax(1, 2, 3, 1, 2, 2));
        return BRepBuilderAPI_Transform(rods(), t, true).Shape();
      }, mode, set);
      add("moved rods" + n, [&] { return compound({moved(rods(), place(4, 1)), moved(rods(), place(14, 2))}); }, mode, set);
    }

  // Triangles.
  auto meshed = [](const TopoDS_Shape &s) {
    const TopoDS_Shape copy = heal::read(heal::text(s));
    BRepMesh_IncrementalMesh(copy, 1.5, false, 0.9);
    return copy;
  };
  auto only_triangles = [&](const TopoDS_Shape &s) {
    TopoDS_Shell shell;
    B.MakeShell(shell);
    for (TopExp_Explorer e(meshed(s), TopAbs_FACE); e.More(); e.Next()) {
      TopLoc_Location loc;
      TopoDS_Face f;
      B.MakeFace(f, BRep_Tool::Triangulation(TopoDS::Face(e.Current()), loc));
      B.Add(shell, f.Oriented(e.Current().Orientation()));
    }
    return shell;
  };
  for (const int schema : {4, 5})
    for (const int t : {0, 1, 2}) {
      const Settings set = {{"schema", double(schema)}, {"tessellated", double(t)}, {"unit", schema == 4 ? 2. : 1.}};
      const std::string n = " " + std::to_string(schema) + std::to_string(t);
      add("meshed rod" + n, [&] { return meshed(rod); }, 0, set);
      add("meshed hollow" + n, [&] { return meshed(BRepAlgoAPI_Cut(cube, BRepPrimAPI_MakeSphere(gp_Pnt(2, 2, 2), 0.5).Shape()).Shape()); }, 0, set);
      add("meshed shell" + n, [&] { return meshed(shell_of(cube)); }, 0, set);
      add("meshed face" + n, [&] { return meshed(face_of(cube, 1)); }, 0, set);
      add("meshed as shells" + n, [&] { return meshed(cube); }, 5, set);
      add("meshed facets" + n, [&] { return meshed(cube); }, 3, set);
      add("triangles" + n, [&] { return only_triangles(cube); }, 0, set);
      add("triangle face" + n, [&] { return face_of(only_triangles(cube), 1); }, 0, set);
      add("triangle solid" + n, [&] { return BRepBuilderAPI_MakeSolid(only_triangles(cube)).Shape(); }, 0, set);
      add("triangles with normals" + n, [&] {
        const TopoDS_Shape s = only_triangles(cube);
        for (TopExp_Explorer e(s, TopAbs_FACE); e.More(); e.Next()) {
          TopLoc_Location loc;
          const occ::handle<Poly_Triangulation> mesh = BRep_Tool::Triangulation(TopoDS::Face(e.Current()), loc);
          mesh->ComputeNormals();
          mesh->SetNormal(1, gp_Dir(1, 2, 2));
        }
        return s;
      }, 0, set);
      add("triangles moved" + n, [&] { return compound({moved(only_triangles(cube), place(3, 1)), cube}); }, 0, set);
    }

  // One shape after the other.
  auto then = [&](const std::string &name, std::vector<TopoDS_Shape> shapes, std::vector<int> modes, Settings set = {}) { all.push_back({name, shapes, modes, set}); };
  then("two products", {box, rod}, {0, 0});
  then("two trees", {two, two}, {0, 0});
  then("two kinds", {rod, box, face_of(rod, 1)}, {5, 6, 0});
  return all;
}

int main(int argc, char **argv) {
  std::printf("{\"oracle\":\"step_write\",\"occt\":\"8.0.2\",\"cases\":[");
  const char *sep = "\n";
  auto print = [&](const Case &c) { std::printf("%s%s", sep, run(c).c_str()), sep = ",\n"; };
  const std::set<std::string> few = {"edge as 1", "box as 3", "empty", "line without ends", "offset curve", "internal face", "ball", "whole spindle", "no pcurves", "triangles with normals 51",
                                     "triangle solid 52", "meshed facets 51", "vertices", "mixed 2", "scaled", "cells 01", "spindle", "meshed shell 51", "tree 2", "mirrored"};
  const bool is_all = argc == 2 && std::string(argv[1]) == "all";
  if (argc == 1 || is_all)
    for (const Case &c : own())
      if (is_all || few.count(c.name)) print(c);
  if (is_all) argc = 1;
  if (argc == 2 && std::string(argv[1]) == "validation") {
    argc = 1;
    int schema = 4;
    for (Case c : own())
      if (c.name == "box" || c.name == "tree 0" || c.name == "tree 1" || c.name == "mixed 1") {
        c.set["validation"] = schema - 3;
        c.set["schema"] = schema;
        schema = 9 - schema;
        print(c);
      }
  }
  const Settings turns[] = {{}, {{"unit", 1}}, {{"schema", 5}, {"assembly", 0}}, {{"pcurves", 0}}, {{"nonmanifold", 1}}, {{"assembly", 1}}, {{"precision", 1}}};
  const int modes[] = {0, 0, 0, 5, 0, 0, 1, 0, 6, 0, 0};
  for (int i = 1; i < argc; ++i) {
    const std::string path = argv[i];
    const TopoDS_Shape s = heal::read(heal::slurp(path));
    if (!s.IsNull()) print({path.substr(path.rfind('/') + 1), {s}, {modes[i % 11]}, turns[i % 7]});
  }
  std::printf("\n]}\n");
}
