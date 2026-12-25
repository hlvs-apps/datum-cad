// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Oracle for TopOpeBRepBuild_HBuilder: makes fillets and chamfers, and prints the data structure that ChFi3d gives to
// Perform(HDS), and what Perform and MergeSolid make of it. The two functions are defined here, so that the calls of
// TKFillet come here; they do what those of TKBool do, and print.
//
// With `pairs` it is the data structure that TopOpeBRep_DSFiller makes of two bodies: it has edges of the section and
// shapes with the same domain, which ChFi3d never makes, and goes to the same functions.
//
// With `approx` it does the same and approximates the curves of the section.
//
// With `parts` the two are shells, open shells, faces, compounds or solids, and often lie on one cylinder. The faces of
// the edges are prepared (FDSCNX_Prepare), as TopOpeBRep_DSFiller leaves them. Then GFillPointTopologyPVS is called too
// for edges that are not of the section, which Perform and MergeShapes never do.
//
// With `bounded` it is a fillet or chamfer again, on a body whose faces are B-splines: ChFi3d extends the surface of a
// face at the end of the fillet and gives it to the data structure.
//
// Arguments: [pairs|approx|parts|bounded] the first and the number of the cases.
#include "oracle.hxx"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_NurbsConvert.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRepTools.hxx>
#include <BRepTools_ShapeSet.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <GeomAPI_PointsToBSpline.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_Plane.hxx>
#include <Geom_Surface.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopOpeBRepBuild_EdgeBuilder.hxx>
#include <TopOpeBRepBuild_GTool.hxx>
#include <TopOpeBRepBuild_GTopo.hxx>
#include <TopOpeBRepBuild_Pave.hxx>
#include <TopOpeBRepBuild_PaveSet.hxx>
// For the reference edge and face of the builder.
#define protected public
#include <TopOpeBRepBuild_Builder1.hxx>
#undef protected
#include <TopOpeBRepBuild_HBuilder.hxx>
#include <TopOpeBRepTool_2d.hxx>
#include <TopOpeBRep_DSFiller.hxx>
#include <TopOpeBRepDS_CurvePointInterference.hxx>
#include <TopOpeBRepDS_DataStructure.hxx>
#include <TopOpeBRepDS_EdgeVertexInterference.hxx>
#include <TopOpeBRepDS_connex.hxx>
#include <TopOpeBRepDS_HDataStructure.hxx>
#include <TopOpeBRepDS_ShapeShapeInterference.hxx>
#include <TopOpeBRepDS_SolidSurfaceInterference.hxx>
#include <TopOpeBRepDS_SurfaceCurveInterference.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Iterator.hxx>
#include <gp_Circ.hxx>

#include <cstdlib>
#include <functional>
#include <map>
#include <sstream>
#include <sys/wait.h>
#include <unistd.h>

using oracle::num;

static std::string esc(const std::string& t) {
  std::string s = "\"";
  for (char c : t) {
    if (c == '\n') s += "\\n";
    else if (c == '"' || c == '\\') { s += '\\'; s += c; }
    else s += c;
  }
  return s + "\"";
}
// BRepTools::Write with every digit also of points, ranges and tolerances.
struct AllDigits : BRepTools_ShapeSet {
  AllDigits() : BRepTools_ShapeSet(false) {}
  void WriteGeometry(const TopoDS_Shape& s, Standard_OStream& os) const override {
    std::streamsize p = os.precision(17);
    BRepTools_ShapeSet::WriteGeometry(s, os);
    os.precision(p);
  }
};
static std::string text_of(const TopoDS_Shape& s) {
  std::ostringstream os;
  AllDigits set;
  set.Add(s);
  set.Write(os);
  static_cast<const BRepTools_ShapeSet&>(set).Write(s, os);
  return os.str();
}
static std::string b(bool x) { return x ? "true" : "false"; }
static std::string n(int i) { return std::to_string(i); }

// The shapes and the geometry of the data structure as children of one compound, so that what they share stays shared:
// a curve as an edge, a surface as a face, a pcurve as an edge on a plane.
struct Pack {
  BRep_Builder B;
  TopoDS_Compound all;
  int count = 0;
  occ::handle<Geom_Plane> plane = new Geom_Plane(gp_Pln());
  Pack() { B.MakeCompound(all); }
  int add(const TopoDS_Shape& s) {
    if (s.IsNull()) return 0;
    B.Add(all, s);
    return ++count;
  }
  int add(const occ::handle<Geom_Surface>& s) {
    if (s.IsNull()) return 0;
    TopoDS_Face f;
    B.MakeFace(f, s, 1e-7);
    return add(f);
  }
  int add(const occ::handle<Geom_Curve>& c) {
    if (c.IsNull()) return 0;
    TopoDS_Edge e;
    B.MakeEdge(e, c, 1e-7);
    return add(e);
  }
  int add(const occ::handle<Geom2d_Curve>& c) {
    if (c.IsNull()) return 0;
    TopoDS_Edge e;
    B.MakeEdge(e);
    B.UpdateEdge(e, c, plane, TopLoc_Location(), 1e-7);
    return add(e);
  }
};

// Goes through a data structure once to print it, and once more to build a copy of it on the shapes and geometry that
// were read back from the text: what is printed then is all that the copy knows.
struct Copy {
  Pack pack;
  std::string text;
  std::vector<TopoDS_Shape> read{TopoDS_Shape()};
  occ::handle<TopOpeBRepDS_HDataStructure> HDS = new TopOpeBRepDS_HDataStructure();
  std::map<const TopOpeBRepDS_Interference*, int> ids;
  std::vector<occ::handle<TopOpeBRepDS_Interference>> originals, copies;
  std::string interferences = "[";

  int id(const occ::handle<TopOpeBRepDS_Interference>& I) {
    if (I.IsNull()) return 0;
    auto it = ids.find(I.get());
    if (it != ids.end()) return it->second;
    originals.push_back(I);
    int k = int(originals.size());
    ids[I.get()] = k;
    const TopOpeBRepDS_Transition& T = I->Transition();
    std::string s = n(T.Before()) + "," + n(T.After()) + "," + n(T.ShapeBefore()) + "," + n(T.ShapeAfter()) + "," + n(T.IndexBefore()) + "," +
                    n(T.IndexAfter()) + "," + n(I->SupportType()) + "," + n(I->Support()) + "," + n(I->GeometryType()) + "," + n(I->Geometry());
    int pc = 0;
    if (auto x = occ::down_cast<TopOpeBRepDS_CurvePointInterference>(I)) s = "\"CPI\"," + s + "," + num(x->Parameter());
    else if (auto x = occ::down_cast<TopOpeBRepDS_EdgeVertexInterference>(I))
      s = "\"EVI\"," + s + "," + num(x->Parameter()) + "," + b(x->GBound()) + "," + n(x->Config());
    else if (auto x = occ::down_cast<TopOpeBRepDS_SurfaceCurveInterference>(I)) s = "\"SCI\"," + s + "," + n(pc = pack.add(x->PCurve()));
    else if (auto x = occ::down_cast<TopOpeBRepDS_SolidSurfaceInterference>(I)) s = "\"SSI\"," + s;
    else if (auto x = occ::down_cast<TopOpeBRepDS_ShapeShapeInterference>(I)) s = "\"SHI\"," + s + "," + b(x->GBound()) + "," + n(x->Config());
    else throw Standard_Failure("an interference of no known class");
    pcurves.push_back(pc);
    interferences += std::string(k == 1 ? "" : ",\n") + "[" + s + "]";
    return k;
  }
  std::vector<int> pcurves;
  using List = NCollection_List<occ::handle<TopOpeBRepDS_Interference>>;
  std::string list(const List& l) {
    std::string s = "[";
    bool first = true;
    for (auto it = l.begin(); it != l.end(); ++it) { s += (first ? "" : ",") + n(id(*it)); first = false; }
    return s + "]";
  }

  // The copies, once the text is read back.
  occ::handle<TopOpeBRepDS_Interference> copy(const occ::handle<TopOpeBRepDS_Interference>& I) {
    return I.IsNull() ? I : copies[size_t(ids.at(I.get()) - 1)];
  }
  List copy(const List& l) {
    List r;
    for (auto it = l.begin(); it != l.end(); ++it) r.Append(copy(*it));
    return r;
  }
  occ::handle<Geom2d_Curve> pcurve(int k) {
    double f, l;
    occ::handle<Geom2d_Curve> c;
    occ::handle<Geom_Surface> s;
    TopLoc_Location L;
    if (k) BRep_Tool::CurveOnSurface(TopoDS::Edge(read[size_t(k)]), c, s, L, f, l);
    return c;
  }
  void copy_interferences() {
    for (size_t i = 0; i < originals.size(); i++) {
      const auto& I = originals[i];
      const TopOpeBRepDS_Transition& T = I->Transition();
      TopOpeBRepDS_Kind ST = I->SupportType(), GT = I->GeometryType();
      int S = I->Support(), G = I->Geometry();
      occ::handle<TopOpeBRepDS_Interference> r;
      if (auto x = occ::down_cast<TopOpeBRepDS_CurvePointInterference>(I)) r = new TopOpeBRepDS_CurvePointInterference(T, ST, S, GT, G, x->Parameter());
      else if (auto x = occ::down_cast<TopOpeBRepDS_EdgeVertexInterference>(I))
        r = new TopOpeBRepDS_EdgeVertexInterference(T, ST, S, G, x->GBound(), x->Config(), x->Parameter());
      else if (occ::down_cast<TopOpeBRepDS_SurfaceCurveInterference>(I)) r = new TopOpeBRepDS_SurfaceCurveInterference(T, ST, S, GT, G, pcurve(pcurves[i]));
      else if (occ::down_cast<TopOpeBRepDS_SolidSurfaceInterference>(I)) r = new TopOpeBRepDS_SolidSurfaceInterference(T, ST, S, GT, G);
      else if (auto x = occ::down_cast<TopOpeBRepDS_ShapeShapeInterference>(I))
        r = new TopOpeBRepDS_ShapeShapeInterference(T, ST, S, GT, G, x->GBound(), x->Config());
      copies.push_back(r);
    }
  }

  std::string json;
  explicit Copy(const occ::handle<TopOpeBRepDS_HDataStructure>& from) {
    TopOpeBRepDS_DataStructure &DS = from->ChangeDS(), &TO = HDS->ChangeDS();
    std::string shapes = "[", surfaces = "[", curves = "[", points = "[", sections = "[";
    std::vector<int> surface(1), curve(1), section(1);
    std::vector<std::vector<int>> domain(size_t(DS.NbShapes() + 1));
    // The shapes are the first children of the compound.
    for (int i = 1; i <= DS.NbShapes(); i++) pack.add(DS.Shape(i, false));
    for (int i = 1; i <= DS.NbShapes(); i++) {
      std::string same = "[";
      bool first = true;
      for (TopoDS_Shape s : DS.ShapeSameDomain(i)) {
        domain[size_t(i)].push_back(pack.add(s));
        same += (first ? "" : ",") + n(pack.count);
        first = false;
      }
      shapes += std::string(i == 1 ? "" : ",\n") + "[" + b(DS.KeepShape(i, false)) + "," + list(DS.ShapeInterferences(i, false)) + "," + same + "]," +
                n(DS.SameDomainRef(i)) + "," + n(DS.SameDomainInd(i)) + "," + n(DS.SameDomainOri(i)) + "," + n(DS.AncestorRank(i)) + "]";
    }
    for (int i = 1; i <= DS.NbSurfaces(); i++) {
      const TopOpeBRepDS_Surface& s = DS.Surface(i);
      surface.push_back(pack.add(s.Surface()));
      surfaces += std::string(i == 1 ? "" : ",\n") + "[" + n(surface.back()) + "," + num(s.Tolerance()) + "," + b(s.Keep()) + "," +
                  list(DS.SurfaceInterferences(i)) + "]";
    }
    for (int i = 1; i <= DS.NbCurves(); i++) {
      const TopOpeBRepDS_Curve& c = DS.Curve(i);
      double f = 0, l = 0;
      bool def = c.Range(f, l);
      curve.push_back(pack.add(c.Curve()));
      curves += std::string(i == 1 ? "" : ",\n") + "[" + n(curve.back()) + "," + num(c.Tolerance()) + "," + b(c.IsWalk()) + "," +
                (def ? num(f) + "," + num(l) : "null,null") + "," + n(c.Shape1().IsNull() ? 0 : DS.Shape(c.Shape1(), false)) + "," +
                n(c.Shape2().IsNull() ? 0 : DS.Shape(c.Shape2(), false)) + "," + n(id(c.GetSCI1())) + "," + n(id(c.GetSCI2())) + "," + b(c.Keep()) + "," +
                n(c.Mother()) + "," + n(c.DSIndex()) + "," + list(DS.CurveInterferences(i)) + "]";
    }
    for (int i = 1; i <= DS.NbPoints(); i++) {
      const TopOpeBRepDS_Point& p = DS.Point(i);
      points += std::string(i == 1 ? "" : ",\n") + "[" + num(p.Point().X()) + "," + num(p.Point().Y()) + "," + num(p.Point().Z()) + "," +
                num(p.Tolerance()) + "," + b(p.Keep()) + "," + list(DS.PointInterferences(i)) + "]";
    }
    for (int i = 1; i <= DS.NbSectionEdges(); i++) {
      section.push_back(pack.add(DS.SectionEdge(i, false)));
      sections += (i == 1 ? "" : ",") + n(section.back());
    }
    std::string extended;
    std::vector<int> extension(size_t(DS.NbShapes() + 1));
    for (int i = 1; i <= DS.NbShapes(); i++) {
      if (!DS.HasNewSurface(DS.Shape(i, false))) continue;
      extension[size_t(i)] = pack.add(DS.NewSurface(DS.Shape(i, false)));
      extended += (extended.empty() ? "" : ",") + std::string("[") + n(i) + "," + n(extension[size_t(i)]) + "]";
    }
    text = text_of(pack.all);
    json = "\"interferences\":" + interferences + "],\"shapes\":" + shapes + "],\"surfaces\":" + surfaces + "],\"curves\":" + curves + "],\"points\":" +
           points + "],\"sections\":" + sections + "],\"isfafa\":" + b(DS.Isfafa()) + (extended.empty() ? "" : ",\"new_surfaces\":[" + extended + "]") + ",\"text\":" + esc(text);

    std::istringstream is(text);
    TopoDS_Shape all;
    BRepTools::Read(all, is, pack.B);
    for (TopoDS_Iterator it(all); it.More(); it.Next()) read.push_back(it.Value());
    copy_interferences();
    for (int i = 1; i <= DS.NbShapes(); i++) TO.AddShape(read[size_t(i)]);
    for (int i = 1; i <= DS.NbShapes(); i++) {
      TO.ChangeShapeInterferences(i) = copy(DS.ShapeInterferences(i, false));
      TO.ChangeShapeSameDomain(i).Clear();
      for (int k : domain[size_t(i)]) TO.ChangeShapeSameDomain(i).Append(read[size_t(k)]);
      TO.SameDomainRef(i, DS.SameDomainRef(i));
      TO.SameDomainInd(i, DS.SameDomainInd(i));
      TO.SameDomainOri(i, DS.SameDomainOri(i));
      TO.AncestorRank(i, DS.AncestorRank(i));
      TO.ChangeKeepShape(i, DS.KeepShape(i, false));
      TopLoc_Location L;
      if (int k = extension[size_t(i)]) TO.SetNewSurface(read[size_t(i)], BRep_Tool::Surface(TopoDS::Face(read[size_t(k)]), L));
    }
    for (int i = 1; i <= DS.NbSurfaces(); i++) {
      const TopOpeBRepDS_Surface& s = DS.Surface(i);
      occ::handle<Geom_Surface> g;
      TopLoc_Location L;
      if (surface[size_t(i)]) g = BRep_Tool::Surface(TopoDS::Face(read[size_t(surface[size_t(i)])]), L);
      TO.AddSurface(TopOpeBRepDS_Surface(g, s.Tolerance()));
      TO.ChangeKeepSurface(i, s.Keep());
      TO.ChangeSurfaceInterferences(i) = copy(DS.SurfaceInterferences(i));
    }
    for (int i = 1; i <= DS.NbCurves(); i++) {
      const TopOpeBRepDS_Curve& c = DS.Curve(i);
      occ::handle<Geom_Curve> g;
      TopLoc_Location L;
      double f, l;
      if (curve[size_t(i)]) g = BRep_Tool::Curve(TopoDS::Edge(read[size_t(curve[size_t(i)])]), L, f, l);
      TopOpeBRepDS_Curve d(g, c.Tolerance(), c.IsWalk());
      if (c.Range(f, l)) d.SetRange(f, l);
      auto shape = [&](const TopoDS_Shape& s) { return s.IsNull() ? s : read[size_t(DS.Shape(s, false))]; };
      d.SetShapes(shape(c.Shape1()), shape(c.Shape2()));
      d.SetSCI(copy(c.GetSCI1()), copy(c.GetSCI2()));
      TO.AddCurve(d);
      TO.ChangeCurve(i).ChangeKeep(c.Keep());
      TO.ChangeCurve(i).ChangeMother(c.Mother());
      TO.ChangeCurve(i).ChangeDSIndex(c.DSIndex());
      TO.ChangeCurveInterferences(i) = copy(DS.CurveInterferences(i));
    }
    for (int i = 1; i <= DS.NbPoints(); i++) {
      TO.AddPoint(TopOpeBRepDS_Point(DS.Point(i).Point(), DS.Point(i).Tolerance()));
      TO.ChangeKeepPoint(i, DS.Point(i).Keep());
      TO.ChangePointInterferences(i) = copy(DS.PointInterferences(i));
    }
    for (int i = 1; i <= DS.NbSectionEdges(); i++) TO.AddSectionEdge(TopoDS::Edge(read[size_t(section[size_t(i)])]));
    TO.Isfafa(DS.Isfafa());
  }
};

static std::string record;
static Copy* copied = nullptr;
static TopOpeBRepBuild_HBuilder* on_copy = nullptr;

// The shapes of some lists in one compound, and how many each list has.
struct Lists {
  BRep_Builder B;
  TopoDS_Compound all;
  std::string counts = "[";
  Lists() { B.MakeCompound(all); }
  void add(const NCollection_List<TopoDS_Shape>& l) {
    counts += (counts.size() > 1 ? "," : "") + n(l.Extent());
    for (TopoDS_Shape s : l) B.Add(all, s);
  }
  std::string json() { return "[" + counts + "]," + esc(text_of(all)) + "]"; }
};

// `Perform(HDS)` on the copy, and what it makes.
static std::string perform_on_copy() {
  try {
    on_copy->Perform(copied->HDS);
    Lists l;
    const TopOpeBRepDS_DataStructure& DS = copied->HDS->DS();
    for (int i = 1; i <= DS.NbCurves(); i++) l.add(on_copy->NewEdges(i));
    for (int i = 1; i <= DS.NbSurfaces(); i++) l.add(on_copy->NewFaces(i));
    for (int i = 1; i <= DS.NbShapes(); i++)
      if (DS.Shape(i, false).ShapeType() == TopAbs_EDGE)
        for (TopAbs_State st : {TopAbs_ON, TopAbs_IN, TopAbs_OUT}) l.add(on_copy->Splits(DS.Shape(i, false), st));
    return ",\"perform\":" + l.json();
  } catch (const Standard_Failure& x) {
    return ",\"perform\":" + esc(std::string("raises ") + x.what());
  }
}

// The call of ChFi3d: first on a copy, which is recorded.
void TopOpeBRepBuild_HBuilder::Perform(const occ::handle<TopOpeBRepDS_HDataStructure>& HDS) {
  if (this != on_copy) {
    copied = new Copy(HDS);
    record = copied->json;
    on_copy = new TopOpeBRepBuild_HBuilder(BuildTool());
    record += perform_on_copy() + ",\"merged\":[";
  }
  myBuilder.Perform(HDS);
}

void TopOpeBRepBuild_HBuilder::MergeSolid(const TopoDS_Shape& S, const TopAbs_State ToBuild) {
  int is = DataStructure()->DS().Shape(S, false);
  record += (record.back() == '[' ? "" : ",") + std::string("[") + n(is) + ",";
  const TopOpeBRepDS_DataStructure& DS = copied->HDS->DS();
  try {
    on_copy->myBuilder.MergeSolid(DS.Shape(is, false), ToBuild);
    Lists l;
    l.add(on_copy->Merged(DS.Shape(is, false), ToBuild));
    for (int i = 1; i <= DS.NbShapes(); i++) l.add(on_copy->Splits(DS.Shape(i, false), ToBuild));
    record += l.json() + "]";
  } catch (const Standard_Failure& x) {
    record += esc(std::string("raises ") + x.what()) + "]";
  }
  myBuilder.MergeSolid(S, ToBuild);
}

// The two shapes are those with these indices, in the copy.
static void merge_shapes(int i1, TopAbs_State T1, int i2, TopAbs_State T2) {
  const TopOpeBRepDS_DataStructure& DS = copied->HDS->DS();
  record += "[" + n(T1) + "," + n(T2) + ",";
  try {
    on_copy->MergeShapes(DS.Shape(i1, false), T1, DS.Shape(i2, false), T2);
    Lists l;
    l.add(on_copy->Merged(DS.Shape(i1, false), T1));
    l.add(on_copy->Merged(DS.Shape(i2, false), T2));
    for (int i = 1; i <= DS.NbShapes(); i++)
      for (TopAbs_State st : {TopAbs_ON, TopAbs_IN, TopAbs_OUT}) l.add(on_copy->Splits(DS.Shape(i, false), st));
    record += l.json() + "]";
  } catch (const Standard_Failure& x) {
    record += esc(std::string("raises ") + x.what()) + "]";
  }
}

extern bool GLOBAL_faces2d;

// The paves on edges that are not of the section, on the edge itself and with another edge of its face as reference.
static std::string paves(const TopOpeBRepDS_BuildTool& BT) {
  std::string r;
  TopOpeBRepBuild_Builder1 B(BT);
  B.Perform(copied->HDS);
  const TopOpeBRepDS_DataStructure& DS = copied->HDS->DS();
  int edges = 0;
  for (int i = 1; i <= DS.NbShapes() && edges < 4; i++) {
    const TopoDS_Shape E = DS.Shape(i, false).Oriented(TopAbs_FORWARD);
    if (E.ShapeType() != TopAbs_EDGE || DS.IsSectionEdge(TopoDS::Edge(E), false) || DS.ShapeInterferences(i, false).IsEmpty()) continue;
    int face = 0, other = 0;
    for (int j = 1; j <= DS.NbShapes() && !other; j++) {
      if (DS.Shape(j, false).ShapeType() != TopAbs_FACE) continue;
      bool has = false;
      int beside = 0;
      for (TopExp_Explorer x(DS.Shape(j, false), TopAbs_EDGE); x.More(); x.Next()) {
        if (x.Current().IsSame(E)) has = true;
        else if (!BRep_Tool::Degenerated(TopoDS::Edge(x.Current()))) beside = DS.Shape(x.Current(), false);
      }
      if (has) face = j, other = beside;
    }
    if (!face) continue;
    edges++;
    for (int ref : {i, other}) for (int table = 0; table < 3; table++) for (int faces2d = 0; faces2d < 2; faces2d++)
      for (TopAbs_ShapeEnum t : {TopAbs_EDGE, TopAbs_FACE}) {
        if (!ref) continue;
        TopOpeBRepBuild_GTopo G = table == 0 ? TopOpeBRepBuild_GTool::GCutUnsh(t, t) : table == 1 ? TopOpeBRepBuild_GTool::GComUnsh(t, t) : TopOpeBRepBuild_GTool::GFusUnsh(t, t);
        if (table == 2) G.ChangeConfig(TopOpeBRepDS_DIFFORIENTED, TopOpeBRepDS_SAMEORIENTED);
        B.myEdgeReference = TopoDS::Edge(DS.Shape(ref, false).Oriented(TopAbs_FORWARD));
        B.myFaceReference = TopoDS::Face(DS.Shape(face, false));
        GLOBAL_faces2d = faces2d;
        r += (r.empty() ? "[" : ",[") + n(i) + "," + n(ref) + "," + n(face) + "," + n(table) + "," + n(faces2d) + "," + n(t) + ",";
        try {
          TopOpeBRepBuild_PaveSet PVS(B.myEdgeReference);
          B.GFillPointTopologyPVS(E, G, PVS);
          std::string l;
          for (PVS.InitLoop(); PVS.MoreLoop(); PVS.NextLoop()) {
            occ::handle<TopOpeBRepBuild_Pave> P = occ::down_cast<TopOpeBRepBuild_Pave>(PVS.Loop());
            l += (l.empty() ? "" : ",") + num(P->Parameter()) + "," + n(P->Vertex().Orientation()) + "," + b(P->HasSameDomain()) + "," + b(P->IsShape()) + "," + n(P->InterferenceType());
          }
          r += "[" + l + "]]";
        } catch (const Standard_Failure& x) {
          r += esc(std::string("raises ") + x.what()) + "]";
        }
      }
  }
  GLOBAL_faces2d = false;
  return r;
}

// ---------------------------------------------------------------------------------------------------------------------

static TopoDS_Shape prism(std::initializer_list<gp_Pnt> p, const gp_Vec& v) {
  BRepBuilderAPI_MakePolygon w;
  for (const gp_Pnt& x : p) w.Add(x);
  w.Close();
  return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(w.Wire()).Face(), v).Shape();
}
static TopoDS_Shape spline_prism() {
  NCollection_Array1<gp_Pnt> p(1, 5);
  p(1) = gp_Pnt(0, 0, 0);
  p(2) = gp_Pnt(6, 2, 0);
  p(3) = gp_Pnt(11, 1, 0);
  p(4) = gp_Pnt(16, 3, 0);
  p(5) = gp_Pnt(20, 0, 0);
  occ::handle<Geom_BSplineCurve> c = GeomAPI_PointsToBSpline(p).Curve();
  BRepBuilderAPI_MakeWire w;
  w.Add(BRepBuilderAPI_MakeEdge(c));
  w.Add(BRepBuilderAPI_MakeEdge(p(5), gp_Pnt(20, 12, 0)));
  w.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(20, 12, 0), gp_Pnt(0, 12, 0)));
  w.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(0, 12, 0), p(1)));
  return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(w.Wire()).Face(), gp_Vec(0, 0, 7)).Shape();
}
// A piece of the cylinder of radius 6 whose face goes over the end of the period.
static TopoDS_Shape sector() {
  gp_Circ c(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 6);
  TopoDS_Edge arc = BRepBuilderAPI_MakeEdge(c, 4.0, 8.0);
  TopoDS_Vertex a = TopExp::FirstVertex(arc), z = TopExp::LastVertex(arc);
  BRepBuilderAPI_MakeWire w(arc, BRepBuilderAPI_MakeEdge(z, a));
  return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(w.Wire()).Face(), gp_Vec(0, 0, 11)).Shape();
}
static std::vector<std::pair<std::string, TopoDS_Shape>> bodies() {
  std::vector<std::pair<std::string, TopoDS_Shape>> l;
  auto box = [](double x, double y, double z, double dx, double dy, double dz) { return BRepPrimAPI_MakeBox(gp_Pnt(x, y, z), dx, dy, dz).Shape(); };
  auto cyl = [](double x, double y, double z, double r, double h) { return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, y, z), gp_Dir(0, 0, 1)), r, h).Shape(); };
  auto fuse = [](const TopoDS_Shape& a, const TopoDS_Shape& c) { return BRepAlgoAPI_Fuse(a, c).Shape(); };
  auto cut = [](const TopoDS_Shape& a, const TopoDS_Shape& c) { return BRepAlgoAPI_Cut(a, c).Shape(); };
  TopoDS_Shape plate = box(-10, -10, 0, 20, 20, 6);
  l.push_back({"box", box(0, 0, 0, 12, 9, 7)});
  l.push_back({"boss", fuse(plate, cyl(0, 0, 0, 4, 14))});
  l.push_back({"hole", cut(plate, cyl(1, 2, -1, 4, 14))});
  l.push_back({"blind", cut(plate, cyl(1, 2, 2, 4, 14))});
  l.push_back({"step", fuse(plate, box(-10, -4, 5, 14, 8, 9))});
  l.push_back({"pocket", cut(plate, box(-5, -4, 2, 9, 8, 9))});
  l.push_back({"notch", cut(plate, box(2, -20, 2, 20, 40, 9))});
  l.push_back({"wedge", prism({gp_Pnt(0, 0, 0), gp_Pnt(14, 0, 0), gp_Pnt(9, 8, 0), gp_Pnt(1, 6, 0)}, gp_Vec(1, 0.5, 9))});
  l.push_back({"cylinder", cyl(0, 0, 0, 6, 11)});
  l.push_back({"frustum", BRepPrimAPI_MakeCone(8, 4, 10).Shape()});
  l.push_back({"rod", cut(cyl(0, 0, 0, 6, 15), cyl(0, 0, -1, 3, 20))});
  l.push_back({"flat", cut(cyl(0, 0, 0, 6, 15), box(3, -10, -1, 10, 20, 30))});
  l.push_back({"cross", fuse(cyl(0, 0, -10, 4, 20), BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0)), 2.5, 12).Shape())});
  l.push_back({"cap", fuse(plate, BRepPrimAPI_MakeSphere(gp_Pnt(0, 0, 5), 5).Shape())});
  l.push_back({"spline", spline_prism()});
  l.push_back({"slot", cut(plate, fuse(fuse(box(-4, -2, -1, 8, 4, 9), cyl(-4, 0, -1, 2, 9)), cyl(4, 0, -1, 2, 9)))});
  l.push_back({"ring", BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakePolygon(gp_Pnt(6, 0, 0), gp_Pnt(11, 0, 0), gp_Pnt(10, 0, 5), gp_Pnt(7, 0, 4), true).Wire()).Face(), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1))).Shape()});
  l.push_back({"cavity", cut(plate, box(-3, -3, 2, 4, 4, 2))});
  l.push_back({"part_turn", BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakePolygon(gp_Pnt(6, 0, 0), gp_Pnt(11, 0, 0), gp_Pnt(11, 0, 5), gp_Pnt(6, 0, 5), true).Wire()).Face(), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 1.9).Shape()});
  return l;
}

static void make(const std::string& name, const TopoDS_Shape& s, uint64_t seed) {
  oracle::Rng r(seed);
  NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> edges;
  NCollection_IndexedDataMap<TopoDS_Shape, NCollection_List<TopoDS_Shape>, TopTools_ShapeMapHasher> faces;
  TopExp::MapShapes(s, TopAbs_EDGE, edges);
  TopExp::MapShapesAndAncestors(s, TopAbs_EDGE, TopAbs_FACE, faces);
  double size[] = {0.4, 0.8, 1.3, 2.0};
  double radius = size[r.next() % 4];
  int how = int(r.next() % 6);  // 0, 1: one edge; 2: two; 3: some; 4: all; 5: one, evolving or two distances
  std::vector<int> chosen;
  int ne = edges.Extent();
  auto usable = [&](int i) {
    const TopoDS_Edge& e = TopoDS::Edge(edges(i));
    return !BRep_Tool::Degenerated(e) && !BRep_Tool::IsClosed(e, TopoDS::Face(faces.FindFromKey(e).First()));
  };
  if (how == 4) for (int i = 1; i <= ne; i++) chosen.push_back(i);
  else for (int k = how == 2 ? 2 : how == 3 ? 3 + int(r.next() % 3) : 1; k > 0; k--) chosen.push_back(1 + int(r.next() % uint64_t(ne)));
  bool chamfer = r.next() % 3 == 0;
  std::string what = name + " " + (chamfer ? "chamfer " : "fillet ") + num(radius);
  record.clear();
  try {
    if (chamfer) {
      BRepFilletAPI_MakeChamfer m(s);
      for (int i : chosen) {
        if (!usable(i)) continue;
        const TopoDS_Edge& e = TopoDS::Edge(edges(i));
        what += " " + n(i);
        if (how == 5) m.Add(radius, 0.6 * radius, e, TopoDS::Face(faces.FindFromKey(e).First()));
        else m.Add(radius, e);
      }
      m.Build();
      what += m.IsDone() ? " done" : " not done";
    } else {
      BRepFilletAPI_MakeFillet m(s);
      for (int i : chosen) {
        if (!usable(i)) continue;
        what += " " + n(i);
        if (how == 5) m.Add(radius, 1.4 * radius, TopoDS::Edge(edges(i)));
        else m.Add(radius, TopoDS::Edge(edges(i)));
      }
      m.Build();
      what += m.IsDone() ? " done" : " not done";
    }
  } catch (const Standard_Failure& x) {
    what += std::string(" raises ") + x.what();
  }
  if (!record.empty()) std::printf("{\"name\":%s,%s]}", esc(what).c_str(), record.c_str());
}

// A shape of another type made from a solid.
static std::pair<std::string, TopoDS_Shape> part_of(const std::pair<std::string, TopoDS_Shape>& body, oracle::Rng& r) {
  const TopoDS_Shape shell = TopExp_Explorer(body.second, TopAbs_SHELL).Current();
  NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> faces;
  TopExp::MapShapes(shell, TopAbs_FACE, faces);
  int chosen = 1 + int(r.next() % uint64_t(faces.Extent()));
  BRep_Builder B;
  switch (r.next() % 5) {
    case 0: return {"shell of " + body.first, shell};
    case 1: {
      TopoDS_Shell open;
      B.MakeShell(open);
      for (int i = 1; i <= faces.Extent(); i++)
        if (i != chosen) B.Add(open, faces(i));
      return {"open " + body.first, open};
    }
    case 2: return {"face of " + body.first, faces(chosen)};
    case 3: {
      gp_Trsf t;
      t.SetTranslation(gp_Vec(100, 0, 0));
      TopoDS_Compound two;
      B.MakeCompound(two);
      B.Add(two, body.second);
      B.Add(two, BRepBuilderAPI_Transform(body.second, t, true).Shape());
      return {"two " + body.first, two};
    }
    default: return body;
  }
}

// Two bodies whose faces and edges often lie on each other.
static void pair(const std::string& name, const std::vector<std::pair<std::string, TopoDS_Shape>>& l, uint64_t seed, bool approx, bool parts) {
  oracle::Rng r(seed);
  // Bodies around the axis z, most of radius 6.
  bool round = parts && r.next() % 2;
  auto pick = [&]() -> std::pair<std::string, TopoDS_Shape> {
    // Cylinder, frustum, rod, flat, cap and sector.
    const size_t on_the_axis[] = {8, 9, 10, 11, 13, l.size() - 1, l.size() - 1};
    const auto& body = l[round ? on_the_axis[r.next() % 7] : size_t(r.next() % l.size())];
    return parts ? part_of(body, r) : body;
  };
  auto [na, a] = pick();
  auto [nb, c0] = pick();
  double steps[] = {-6, -4, 0, 0, 2, 4, 6, 9};
  auto step = [&] { return r.next() % 4 == 0 ? r.uniform(-7, 7) : steps[r.next() % 8]; };
  gp_Trsf t, u;
  t.SetTranslation(gp_Vec(step(), step(), step()));
  if (round) t.SetTranslation(gp_Vec(0, 0, step()));
  if (r.next() % 3 == 0 || round) u.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), M_PI / 2 * double(r.next() % 4));
  TopoDS_Shape c = BRepBuilderAPI_Transform(c0, t * u, true).Shape();
  occ::handle<TopOpeBRepDS_HDataStructure> HDS = new TopOpeBRepDS_HDataStructure();
  TopOpeBRep_DSFiller filler;
  record.clear();
  int i1 = 0, i2 = 0;
  try {
    filler.Insert(a, c, HDS);
    TopOpeBRepDS_BuildTool BT(TopOpeBRepTool_GeomTool(approx ? TopOpeBRepTool_APPROX : TopOpeBRepTool_BSPLINE1, true, true, true));
    TopOpeBRepBuild_HBuilder* hb = new TopOpeBRepBuild_HBuilder(BT);
    copied = new Copy(HDS);
    record = copied->json;
    const TopOpeBRepDS_DataStructure& DS = copied->HDS->DS();
    i1 = HDS->DS().Shape(a, false);
    i2 = HDS->DS().Shape(c, false);
    FC2D_Prepare(DS.Shape(i1, false), DS.Shape(i2, false));
    if (parts) FDSCNX_Prepare(DS.Shape(i1, false), DS.Shape(i2, false), copied->HDS);
    on_copy = hb;
    record += perform_on_copy() + ",\"merged\":[";
    TopAbs_State ops[3][2] = {{TopAbs_OUT, TopAbs_OUT}, {TopAbs_IN, TopAbs_IN}, {TopAbs_OUT, TopAbs_IN}};
    int op = int(r.next() % 3);
    if (record.find("\"perform\":\"raises") != std::string::npos) throw Standard_Failure("Perform");
    merge_shapes(i1, ops[op][0], i2, ops[op][1]);
    if (parts) record += "],\"paves\":[" + paves(BT);
  } catch (const Standard_Failure&) {
  }
  if (!record.empty())
    std::printf("{\"name\":%s,\"approx\":%s,\"s1\":%s,\"s2\":%s,%s]}", esc(name + " " + na + " " + nb).c_str(), b(approx).c_str(), n(i1).c_str(), n(i2).c_str(), record.c_str());
}

int main(int argc, char** argv) {
  bool approx = argc > 1 && std::string(argv[1]) == "approx";
  bool parts = argc > 1 && std::string(argv[1]) == "parts";
  bool bounded = argc > 1 && std::string(argv[1]) == "bounded";
  bool pairs = approx || parts || (argc > 1 && std::string(argv[1]) == "pairs");
  if (pairs || bounded) argc--, argv++;
  std::vector<int> cases;
  for (int i = 0; argc > 2 && i < std::atoi(argv[2]); i++) cases.push_back(std::atoi(argv[1]) + i);
  auto l = bodies();
  if (parts) l.push_back({"sector", sector()});
  if (bounded) for (auto& [name, body] : l) body = BRepBuilderAPI_NurbsConvert(body, true).Shape();
  std::printf("{\"oracle\":\"tob_hbuilder\",\"occt\":\"8.0.2\",\"cases\":[\n");
  bool first = true;
  for (int c : cases) {
    // Each case in a process of its own: OCCT ends or hangs in some.
    int fd[2];
    if (pipe(fd) != 0) return 1;
    std::fflush(stdout);
    pid_t pid = fork();
    if (pid == 0) {
      close(fd[0]);
      dup2(fd[1], 1);
      alarm(20);
      if (pairs) pair(n(c), l, (parts ? 9000 : 5000) + uint64_t(c), approx, parts);
      else make(n(c) + " " + l[size_t(c) % l.size()].first, l[size_t(c) % l.size()].second, 1000 + uint64_t(c));
      std::fflush(stdout);
      _exit(0);
    }
    close(fd[1]);
    std::string out;
    char buf[65536];
    for (ssize_t k; (k = read(fd[0], buf, sizeof buf)) > 0;) out.append(buf, size_t(k));
    close(fd[0]);
    int status = 0;
    waitpid(pid, &status, 0);
    if (status != 0) std::fprintf(stderr, "case %d: status %d\n", c, status);
    else if (out.empty()) std::fprintf(stderr, "case %d: Perform is not reached\n", c);
    else { std::printf("%s%s", first ? "" : ",\n", out.c_str()); first = false; }
  }
  std::printf("\n]}\n");
}
