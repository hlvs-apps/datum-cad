// heal_ops <operation> <out folder> <in.brep> ...: runs one healing operation on each body; writes <out>/<name>.brep
// and <out>/<name>.txt (what the operation reports). Every body in a process of its own.
// heal_ops --json <name> <operation>:<in.brep> ...: the same as a golden, each body in it once.
#include <BRepTools_History.hxx>
#include <BRep_Tool.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Message.hxx>
#include <Message_Messenger.hxx>
#include <Message_Msg.hxx>
#include <Message_MsgFile.hxx>
#include <Message_PrinterOStream.hxx>
#include <ShapeAlgo.hxx>
#include <ShapeAlgo_AlgoContainer.hxx>
#include <ShapeAnalysis.hxx>
#include <ShapeExtend_MsgRegistrator.hxx>
#include <ShapeExtend_WireData.hxx>
#include <GeomConvert_CurveToAnaCurve.hxx>
#include <GeomConvert_SurfToAnaSurf.hxx>
#include <ShapeAnalysis_CanonicalRecognition.hxx>
#include <ShapeAnalysis_CheckSmallFace.hxx>
#include <ShapeAnalysis_Curve.hxx>
#include <ShapeAnalysis_FreeBounds.hxx>
#include <ShapeAnalysis_Shell.hxx>
#include <ShapeAnalysis_Surface.hxx>
#include <ShapeAnalysis_Wire.hxx>
#include <ShapeBuild_ReShape.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <ShapeConstruct.hxx>
#include <ShapeConstruct_MakeTriangulation.hxx>
#include <ShapeConstruct_ProjectCurveOnSurface.hxx>
#include <ShapeCustom.hxx>
#include <ShapeCustom_RestrictionParameters.hxx>
#include <ShapeFix.hxx>
#include <ShapeFix_EdgeConnect.hxx>
#include <ShapeFix_EdgeProjAux.hxx>
#include <ShapeFix_Face.hxx>
#include <ShapeFix_ShapeTolerance.hxx>
#include <ShapeFix_FixSmallFace.hxx>
#include <ShapeFix_FixSmallSolid.hxx>
#include <ShapeFix_FreeBounds.hxx>
#include <ShapeFix_Shape.hxx>
#include <ShapeFix_Shell.hxx>
#include <ShapeFix_Solid.hxx>
#include <ShapeFix_SplitCommonVertex.hxx>
#include <ShapeFix_Wire.hxx>
#include <ShapeFix_Wireframe.hxx>
#include <ShapeProcess.hxx>
#include <ShapeProcess_OperLibrary.hxx>
#include <ShapeProcess_ShapeContext.hxx>
#include <Resource_Manager.hxx>
#include <ShapeUpgrade_FaceDivideArea.hxx>
#include <ShapeUpgrade_RemoveInternalWires.hxx>
#include <ShapeUpgrade_RemoveLocations.hxx>
#include <ShapeUpgrade_ShapeConvertToBezier.hxx>
#include <ShapeUpgrade_ShapeDivideAngle.hxx>
#include <ShapeUpgrade_ShapeDivideArea.hxx>
#include <ShapeUpgrade_ShapeDivideClosed.hxx>
#include <ShapeUpgrade_ShapeDivideClosedEdges.hxx>
#include <ShapeUpgrade_ShapeDivideContinuity.hxx>
#include <ShapeUpgrade_ShellSewing.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_MapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Iterator.hxx>
#include <sys/wait.h>
#include <unistd.h>

#include <set>

#include <BRep_Builder.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <Geom2d_Curve.hxx>
#include <gp_Pnt.hxx>
#include <ShapeAnalysis_Edge.hxx>
#include <ShapeAnalysis_WireOrder.hxx>
#include <Standard_ErrorHandler.hxx>
#include <Standard_Failure.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <TopoDS_Shape.hxx>
#include <NCollection_Array1.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <NCollection_DataMap.hxx>
#include <NCollection_List.hxx>
#include <NCollection_Map.hxx>

#include "heal_common.hxx"

// ShapeFix_FaceConnect walks through maps in the order of addresses, so its answer changes from run to run. Its own
// source is compiled here once more with maps that keep the order in which things came in.
template <class K, class V, class H> struct OrderedMap : NCollection_IndexedDataMap<K, V, H> {
  using Base = NCollection_IndexedDataMap<K, V, H>;
  using Base::operator();
  NCollection_DataMap<K, V, H> plain;
  operator NCollection_DataMap<K, V, H> &() { return plain; }
  void Bind(const K &k, const V &v) { if (Base::Contains(k)) Base::ChangeFromKey(k) = v; else Base::Add(k, v); }
  void UnBind(const K &k) { Base::RemoveKey(k); }
  bool IsBound(const K &k) const { return Base::Contains(k); }
  V &operator()(const K &k) { return Base::ChangeFromKey(k); }
  const V &operator()(const K &k) const { return Base::FindFromKey(k); }
};
#define ShapeFix_FaceConnect OrderedFaceConnect
#define NCollection_DataMap OrderedMap
#include <ShapeFix_FaceConnect.hxx>
#include <ShapeFix/ShapeFix_FaceConnect.cxx>
#undef NCollection_DataMap
#undef ShapeFix_FaceConnect

static std::ostringstream said;
template <class T> static void flags(const char *n, const T &f) {
  int v = 0;
  for (int i = 0; i < 18; ++i) if (f(static_cast<ShapeExtend_Status>(i))) v |= 1 << i;
  said << n << "=" << v << " ";
}
#define STATUS(name, x, method) flags(name, [&](ShapeExtend_Status s) { return x->method(s); })

static void wire_status(const occ::handle<ShapeFix_Wire> &w) {
  STATUS("reorder", w, StatusReorder); STATUS("small", w, StatusSmall); STATUS("connected", w, StatusConnected);
  STATUS("curves", w, StatusEdgeCurves); STATUS("degenerated", w, StatusDegenerated); STATUS("selfint", w, StatusSelfIntersection);
  STATUS("lacking", w, StatusLacking); STATUS("closed", w, StatusClosed); STATUS("gaps3d", w, StatusGaps3d);
  STATUS("gaps2d", w, StatusGaps2d); STATUS("notches", w, StatusNotches); STATUS("tails", w, StatusFixTails);
}

// divide-<angle, angle1, closed, closed2, edges, area, parts, squares, c1, c2, bezier, beziercurves, beziersurfaces, bezierconics>
static TopoDS_Shape divide(const std::string &k, const TopoDS_Shape &s) {
  std::unique_ptr<ShapeUpgrade_ShapeDivide> d;
  if (k == "angle") d.reset(new ShapeUpgrade_ShapeDivideAngle(M_PI / 2., s));
  if (k == "angle1") d.reset(new ShapeUpgrade_ShapeDivideAngle(1., s));
  if (k == "closed" || k == "closed2") {
    auto c = new ShapeUpgrade_ShapeDivideClosed(s);
    if (k == "closed2") c->SetNbSplitPoints(2);
    d.reset(c);
  }
  if (k == "edges") d.reset(new ShapeUpgrade_ShapeDivideClosedEdges(s));
  if (k == "area" || k == "parts" || k == "squares") {
    auto c = new ShapeUpgrade_ShapeDivideArea(s);
    if (k == "area") {
      GProp_GProps g;
      BRepGProp::SurfaceProperties(s, g);
      c->MaxArea() = g.Mass() / 20.;
    }
    else { c->MaxArea() = -1.; c->NbParts() = 5; }
    if (k == "squares") c->SetSplittingByNumber(true);
    d.reset(c);
  }
  if (k == "c1" || k == "c2") {
    auto c = new ShapeUpgrade_ShapeDivideContinuity(s);
    if (k == "c2") {
      c->SetBoundaryCriterion(GeomAbs_C2); c->SetPCurveCriterion(GeomAbs_C2); c->SetSurfaceCriterion(GeomAbs_C2);
      c->SetTolerance(1e-3); c->SetTolerance2d(1e-4);
    }
    d.reset(c);
  }
  if (k.rfind("bezier", 0) == 0) {
    auto c = new ShapeUpgrade_ShapeConvertToBezier(s);
    if (k != "beziersurfaces") { c->Set2dConversion(true); c->Set3dConversion(true); }
    if (k != "beziercurves") c->SetSurfaceConversion(true);
    if (k == "bezierconics") { c->Set3dCircleConversion(false); c->SetPlaneMode(false); c->SetRevolutionMode(false); c->SetExtrusionMode(false); }
    d.reset(c);
  }
  said << d->Perform() << " ";
  STATUS("divide", d, Status);
  return d->Result();
}

// custom-<direct, scale, revolution, elementary, bspline, planes, restrict, segments, elementaries, untrimmed, conics>
static TopoDS_Shape custom(const std::string &k, const TopoDS_Shape &s) {
  if (k == "direct") return ShapeCustom::DirectFaces(s);
  if (k == "scale") return ShapeCustom::ScaleShape(s, 2.5);
  if (k == "revolution") return ShapeCustom::ConvertToRevolution(s);
  if (k == "elementary") return ShapeCustom::SweptToElementary(ShapeCustom::ConvertToRevolution(s));
  if (k == "bspline") return ShapeCustom::ConvertToBSpline(s, true, true, true);
  if (k == "planes") return ShapeCustom::ConvertToBSpline(s, true, false, false, true);
  occ::handle<ShapeCustom_RestrictionParameters> p = new ShapeCustom_RestrictionParameters;
  if (k == "elementaries") {
    p->ConvertPlane() = p->ConvertConicalSurf() = p->ConvertSphericalSurf() = p->ConvertCylindricalSurf() = p->ConvertToroidalSurf() = true;
    p->ConvertBezierSurf() = true;
  }
  if (k == "untrimmed") p->SegmentSurfaceMode() = p->ConvertExtrusionSurf() = p->ConvertRevolutionSurf() = false;
  if (k == "conics") p->ConvertCurve3d() = p->ConvertCurve2d() = p->ConvertOffsetSurf() = p->ConvertOffsetCurv3d() = false;
  bool seg = k == "segments";
  return ShapeCustom::BSplineRestriction(s, 1e-3, 1e-4, seg ? 3 : 5, seg ? 20 : 200, GeomAbs_C1, GeomAbs_C1, !seg, k == "conics", p);
}

// Sets of operators: name, operators, down to which kind of shape changes are recorded, parameters. In tests/ops too.
struct Process { const char *name, *operators; int until; const char *parameters; };
static const Process PROCESSES[] = {
  {"step", "FixShape", 7, "FixShape.Tolerance3d:1e-6|FixShape.MaxTolerance3d:1|FixShape.MinTolerance3d:1e-7|FixShape.CreateOpenSolidMode:0|FixShape.FixEdgeSameParameterMode:0"},
  {"write", "DirectFaces SplitCommonVertex", 4, ""},
  {"split", "SplitAngle SplitContinuity SplitClosedFaces SplitClosedEdges", 6, "SplitAngle.Angle:1.5707963267948966|SplitClosedFaces.NbSplitPoints:2|SplitContinuity.Tolerance3d:1e-5"},
  {"convert", "ElementaryToRevolution SurfaceToBSpline BSplineRestriction", 4, "SurfaceToBSpline.RevolutionMode:0|BSplineRestriction.RequiredDegree:5|BSplineRestriction.Tolerance3d:1e-3|BSplineRestriction.Tolerance2d:1e-4|BSplineRestriction.PlaneMode:1"},
  {"bezier", "ToBezier", 8, "ToBezier.Curve3dMode:1|ToBezier.Curve2dMode:1|ToBezier.SurfaceMode:1|ToBezier.PlaneMode:0|ToBezier.Conic3dMode:0|ToBezier.EdgeMode:1|ToBezier.MinCurveLength:1e-3"},
  {"small", "SameParameter SetTolerance FixWireGaps FixFaceSize DropSmallSolids DropSmallEdges", 7, "SameParameter.Force:1|SetTolerance.Mode:1|SetTolerance.Value:1e-4|SetTolerance.Ratio:10|SetTolerance.Regularity:0.01|FixWireGaps.Tolerance3d:1e-4|FixFaceSize.Tolerance:1e-3|DropSmallSolids.VolumeThreshold:20|DropSmallSolids.MergeSolids:1|DropSmallEdges.Tolerance3d:& FixFaceSize.Tolerance"},
  {"tails", "FixShape DropSmallEdges", 6, "FixShape.FixTailMode:1|FixShape.MaxTailAngle:5|FixShape.MaxTailWidth:1e-2|FixShape.FixSmallAreaWireMode:1|FixShape.RemoveSmallAreaFaceMode:1|FixShape.FixSplitFaceMode:1|FixShape.FixVertexPositionMode:1|FixShape.FixSelfIntersectingEdgeMode:1|FixShape.FixIntersectingEdgesMode:1|FixShape.FixNonAdjacentIntersectingEdgesMode:1|FixShape.MaxTolerance3d:1e-2|DropSmallEdges.Tolerance3d:2e-3"},
  {"elementary", "SweptToElementary DirectFaces", 8, ""},
  {"sequence", "", 4, "s.exec.op:SplitAngle,FixShape;nothing DirectFaces|s.SplitAngle.Angle:2|s.FixShape.FixFaceMode:0"},
};

// The messages are told by their names, not by their texts.
static const char *const MESSAGES[] = {
    "FixEdge.SameParameter.MSG0",
    "BSplineRestriction.NewCurve.MSG0", "BSplineRestriction.NewCurve.MSG1", "BSplineRestriction.NewSurface.MSG0",
    "BSplineRestriction.NewSurface.MSG1", "ConvertToBSpline.NewCurve.MSG0", "ConvertToBSpline.NewSurface.MSG0",
    "ConvertToRevolution.NewSurface.MSG0", "DirectModification.NewSurface.MSG0", "Fix.SplitCommonVertex.MSG0",
    "FixAdvFace.FixLoopWire.MSG0", "FixAdvFace.FixMissingSeam.MSG0", "FixAdvFace.FixOrientation.MSG0",
    "FixAdvFace.FixOrientation.MSG11", "FixAdvFace.FixOrientation.MSG5", "FixAdvFace.FixSmallAreaWire.MSG0",
    "FixAdvFace.FixSpotFace.MSG0", "FixAdvFace.FixStripFace.MSG0", "FixAdvShell.FixClosedFlag.MSG0",
    "FixAdvShell.FixOrientation.MSG0", "FixAdvShell.FixOrientation.MSG20", "FixAdvShell.FixOrientation.MSG30",
    "FixAdvSolid.FixOrientation.MSG20", "FixAdvSolid.FixOrientation.MSG30", "FixAdvSolid.FixShell.MSG10",
    "FixAdvWire.FixIntersection.MSG10", "FixAdvWire.FixIntersection.MSG5", "FixAdvWire.FixSmall.MSG0",
    "FixWire.FixCurve3d.Removed", "FixWireframe.FixFixWireGaps.MSG0", "FixWireframe.FixSmallEdges.MSG0",
    "FixWireframe.FixSmallEdges.MSG1", "FixWireframe.FixSmallEdges.MSG2", "ShapeDivide.EdgeConvertToBezier.MSG0",
    "ShapeDivide.EdgeDivide.MSG0", "ShapeDivide.FaceConvertToBezier.MSG0", "ShapeDivide.FaceDivide.MSG0",
    "ShapeDivide.WireConvertToBezier.MSG0", "ShapeDivide.WireDivide.MSG0", "ShapeFix.FixSmallSolid.MSG0",
    "ShapeFix.FixSmallSolid.MSG1", "SweptToElementary.NewSurface.MSG0",
};
static void say_messages(const occ::handle<ShapeExtend_MsgRegistrator> &r, const TopoDS_Shape &s) {
  said << r->MapShape().Extent();
  TopTools_IndexedMapOfShape m;
  TopExp::MapShapes(s, m);
  for (int i = 1; i <= m.Extent(); ++i) {
    const NCollection_List<Message_Msg> *l = r->MapShape().Seek(m(i));
    if (!l) continue;
    said << "\n" << i;
    for (const Message_Msg &x : *l) said << " " << TCollection_AsciiString(x.Original()).ToCString();
  }
}

static TopoDS_Shape process(const std::string &k, const TopoDS_Shape &s, bool messages) {
  ShapeProcess_OperLibrary::Init();
  for (const char *x : MESSAGES) Message_MsgFile::AddMsg(x, TCollection_ExtendedString(x));
  for (const Process &p : PROCESSES) {
    if (k != p.name) continue;
    occ::handle<ShapeProcess_ShapeContext> c = new ShapeProcess_ShapeContext(s, nullptr);
    c->SetDetalisation(static_cast<TopAbs_ShapeEnum>(p.until));
    std::istringstream all(p.parameters);
    for (std::string one; std::getline(all, one, '|');) {
      size_t colon = one.find(':');
      c->ResourceManager()->SetResource(one.substr(0, colon).c_str(), one.substr(colon + 1).c_str());
    }
    bool done;
    if (k == "sequence") done = ShapeProcess::Perform(c, "s");
    else {
      ShapeProcess::OperationsFlags f;
      std::istringstream names(p.operators);
      for (std::string n; names >> n;) f.set(ShapeProcess::ToOperationFlag(n.c_str()).first);
      done = ShapeProcess::Perform(c, f);
    }
    said << done << " ";
    if (messages) { say_messages(c->Messages(), s); return c->Result(); }
    TopTools_IndexedMapOfShape m;
    TopExp::MapShapes(s, m);
    for (int i = 1; i <= m.Extent(); ++i) {
      const TopoDS_Shape *r = c->Map().Seek(m(i));
      if (!r) said << ".";
      else if (r->IsNull()) said << "x";
      else {
        int n = 0;
        for (TopExp_Explorer e(*r, m(i).ShapeType()); e.More(); e.Next()) ++n;
        said << r->ShapeType() << "/" << n << (r->Orientation() == TopAbs_REVERSED ? "-" : "") << " ";
      }
    }
    return c->Result();
  }
  throw Standard_Failure("unknown process");
}

// algo-<approx, homo, connect, c1>: ShapeAlgo_AlgoContainer
static TopoDS_Shape algo(const std::string &k, const TopoDS_Shape &s) {
  occ::handle<ShapeAlgo_AlgoContainer> a = new ShapeAlgo_AlgoContainer;
  if (k == "c1") return a->C0ShapeToC1Shape(s, 1e-4);
  TopoDS_Compound all;
  BRep_Builder b;
  b.MakeCompound(all);
  if (k == "approx") {
    // Polylines along the edges, every third one with a pole that stands twice.
    int i = 0;
    for (TopExp_Explorer f(s, TopAbs_FACE); f.More(); f.Next())
      for (TopExp_Explorer e(f.Current(), TopAbs_EDGE); e.More(); e.Next(), ++i) {
        double u, v;
        const int n = 3 + i * 7 % 40;
        NCollection_Array1<double> knots(1, n);
        NCollection_Array1<int> mults(1, n);
        for (int j = 1; j <= n; ++j) { knots(j) = j; mults(j) = j == 1 || j == n ? 2 : 1; }
        auto at = [&](int j) { return u + (v - u) * (i % 3 == 2 && j > n / 2 ? j - 2 : j - 1) / (n - 1); };
        occ::handle<Geom_Curve> c = BRep_Tool::Curve(TopoDS::Edge(e.Current()), u, v);
        if (!c.IsNull()) {
          NCollection_Array1<gp_Pnt> p(1, n);
          for (int j = 1; j <= n; ++j) p(j) = c->Value(at(j));
          NCollection_Sequence<occ::handle<Geom_Curve>> r;
          a->ApproxBSplineCurve(new Geom_BSplineCurve(p, knots, mults, 1), r);
          for (const occ::handle<Geom_Curve> &x : r) b.Add(all, BRepBuilderAPI_MakeEdge(x).Edge());
        }
        occ::handle<Geom2d_Curve> d = BRep_Tool::CurveOnSurface(TopoDS::Edge(e.Current()), TopoDS::Face(f.Current()), u, v);
        if (!d.IsNull()) {
          NCollection_Array1<gp_Pnt2d> p(1, n);
          for (int j = 1; j <= n; ++j) p(j) = d->Value(at(j));
          NCollection_Sequence<occ::handle<Geom2d_Curve>> r;
          a->ApproxBSplineCurve(new Geom2d_BSplineCurve(p, knots, mults, 1), r);
          said << "\n" << n << ":" << r.Length();
          for (const occ::handle<Geom2d_Curve> &x : r)
            for (int j = 0; j < 4; ++j) {
              gp_Pnt2d q = x->Value(x->FirstParameter() + (x->LastParameter() - x->FirstParameter()) * j / 3.);
              said << " " << oracle::arr({q.X(), q.Y()});
            }
        }
      }
    return all;
  }
  std::vector<TopoDS_Wire> wires;
  for (TopExp_Explorer w(s, TopAbs_WIRE); w.More(); w.Next()) wires.push_back(TopoDS::Wire(w.Current()));
  for (size_t i = 0; i + 1 < wires.size() && i < 12; ++i) {
    if (k == "homo") {
      TopoDS_Wire x, y;
      const bool ok = a->HomoWires(wires[i], wires[i + 1], x, y, false);
      said << ok << " ";
      if (ok) { b.Add(all, x); b.Add(all, y); }
      continue;
    }
    occ::handle<ShapeExtend_WireData> whole = new ShapeExtend_WireData(wires[i]);
    occ::handle<ShapeExtend_WireData> parts[2] = {new ShapeExtend_WireData, new ShapeExtend_WireData};
    const int half = (whole->NbEdges() + static_cast<int>(i % 2)) / 2;
    for (int j = 1; j <= whole->NbEdges(); ++j) parts[j > half]->Add(whole->Edge(j));
    if (i % 3) parts[0]->Reverse();
    if (i % 4 > 1) parts[1]->Reverse();
    occ::handle<ShapeAnalysis_Wire> q = new ShapeAnalysis_Wire;
    q->Load(parts[0]);
    q->SetPrecision(1e-5);
    double d = 0;
    bool r1, r2;
    said << a->ConnectNextWire(q, parts[1], 1e-2, d, r1, r2) << r1 << r2 << oracle::arr({d}) << " ";
    b.Add(all, q->WireData()->Wire());
  }
  return all;
}

static void say_place(const gp_Ax3 &a) {
  const gp_Pnt &p = a.Location();
  const gp_Dir &d = a.Direction(), &x = a.XDirection();
  said << oracle::arr({p.X(), p.Y(), p.Z(), d.X(), d.Y(), d.Z(), x.X(), x.Y(), x.Z()});
}

// canonical, canonicaledges: ShapeAnalysis_CanonicalRecognition on shells and faces, or on wires and edges, and the
// converters below it
static TopoDS_Shape canonical(const std::string &op, const TopoDS_Shape &s) {
  for (TopAbs_ShapeEnum k : {TopAbs_SHELL, TopAbs_FACE, TopAbs_WIRE, TopAbs_EDGE}) {
    if ((k == TopAbs_WIRE || k == TopAbs_EDGE) != (op == "canonicaledges")) continue;
    int n = 0;
    for (TopExp_Explorer e(s, k); e.More() && n < (k == TopAbs_FACE ? 12 : 4); e.Next(), ++n) {
      ShapeAnalysis_CanonicalRecognition c(e.Current());
      const double tol = n % 2 ? 1e-3 : 1e-1;
      gp_Pln p;
      gp_Cylinder y(gp_Ax3(gp_Pnt(0.1, -0.2, 0.3), gp_Dir(0, 0, 1)), 4.5);
      gp_Cone o(gp_Ax3(gp_Pnt(0.1, -0.2, 0.3), gp_Dir(0, 0, 1)), 0.4, 4.);
      gp_Sphere h(gp_Ax3(gp_Pnt(0.1, -0.2, 0.3), gp_Dir(0, 0, 1)), 6.5);
      said << "\n" << k << n << ":";
      if (c.IsPlane(tol, p)) { said << "p"; say_place(p.Position()); }
      said << c.GetStatus() << oracle::arr({c.GetGap()});
      c.SetShape(e.Current());
      if (c.IsCylinder(tol, y)) { said << "y" << oracle::arr({y.Radius()}); say_place(y.Position()); }
      said << c.GetStatus() << oracle::arr({c.GetGap()});
      c.SetShape(e.Current());
      if (c.IsCone(tol, o)) { said << "o" << oracle::arr({o.SemiAngle(), o.RefRadius()}); say_place(o.Position()); }
      said << c.GetStatus() << oracle::arr({c.GetGap()});
      c.SetShape(e.Current());
      if (c.IsSphere(tol, h)) { said << "h" << oracle::arr({h.Radius()}); say_place(h.Position()); }
      said << c.GetStatus() << oracle::arr({c.GetGap()});
      if (k == TopAbs_WIRE || k == TopAbs_EDGE) {
        gp_Lin l;
        gp_Circ r;
        gp_Elips q;
        c.SetShape(e.Current());
        if (c.IsLine(tol, l)) said << "l" << oracle::arr({l.Location().X(), l.Location().Y(), l.Direction().X(), l.Direction().Z()});
        c.SetShape(e.Current());
        if (c.IsCircle(tol, r)) { said << "r" << oracle::arr({r.Radius()}); say_place(gp_Ax3(r.Position())); }
        c.SetShape(e.Current());
        if (c.IsEllipse(tol, q)) { said << "e" << oracle::arr({q.MajorRadius(), q.MinorRadius()}); say_place(gp_Ax3(q.Position())); }
        said << c.GetStatus() << oracle::arr({c.GetGap()});
      }
      if (k == TopAbs_FACE)
        for (GeomConvert_ConvType t : {GeomConvert_Simplest, GeomConvert_MinGap}) {
          GeomConvert_SurfToAnaSurf a(BRep_Tool::Surface(TopoDS::Face(e.Current())));
          a.SetConvType(t);
          occ::handle<Geom_Surface> r = a.ConvertToAnalytical(tol);
          said << " s" << !r.IsNull();
          if (!r.IsNull()) said << r->DynamicType()->Name() << oracle::arr({a.Gap()}) << GeomConvert_SurfToAnaSurf::IsSame(r, BRep_Tool::Surface(TopoDS::Face(e.Current())), tol);
        }
      if (k == TopAbs_EDGE) {
        double f, l, nf, nl;
        occ::handle<Geom_Curve> r, g = BRep_Tool::Curve(TopoDS::Edge(e.Current()), f, l);
        if (g.IsNull()) continue;
        GeomConvert_CurveToAnaCurve a(g);
        const bool ok = a.ConvertToAnalytical(tol, r, f, l, nf, nl);
        said << " c" << ok;
        if (ok) said << r->DynamicType()->Name() << oracle::arr({a.Gap(), nf, nl});
      }
    }
  }
  return s;
}

// in-<operation>: what the operation leaves of the body it was given
static TopoDS_Shape run(const std::string &op, const TopoDS_Shape &s) {
  if (op.rfind("in-", 0) == 0) { run(op.substr(3), s); return s; }
  if (op == "canonical" || op == "canonicaledges") return canonical(op, s);
  if (op == "faceconnect" || op == "faceconnect2") {
    // the first faces, each copied so that nothing is shared, joined with the next ones
    BRep_Builder b;
    TopoDS_Shell sh;
    b.MakeShell(sh);
    std::vector<TopoDS_Face> fs;
    for (TopExp_Explorer e(s, TopAbs_FACE); e.More() && fs.size() < 6; e.Next()) {
      fs.push_back(TopoDS::Face(BRepBuilderAPI_Copy(e.Current(), true, false).Shape()));
      b.Add(sh, fs.back());
    }
    OrderedFaceConnect c;
    for (size_t i = 0; i < fs.size(); ++i)
      for (size_t j = i; j < fs.size(); ++j)
        if (op == "faceconnect" ? j > i : j == i + 1 || (i == j && i % 2)) said << c.Add(fs[i], fs[j]);
    return c.Build(sh, op == "faceconnect" ? 1e-4 : 1e-2, 1e-5);
  }
  if (op == "joinpcurves") {
    for (TopExp_Explorer f(s, TopAbs_FACE); f.More(); f.Next())
      for (TopoDS_Iterator w(f.Current()); w.More(); w.Next()) {
        occ::handle<NCollection_HSequence<TopoDS_Shape>> es = new NCollection_HSequence<TopoDS_Shape>;
        for (TopoDS_Iterator e(w.Value()); e.More() && es->Length() < 5; e.Next()) {
          es->Append(e.Value());
          TopoDS_Edge n;
          BRep_Builder().MakeEdge(n);
          said << "\n" << ShapeConstruct::JoinPCurves(es, TopoDS::Face(f.Current()), n);
          double a = 0, b = 0;
          occ::handle<Geom2d_Curve> c = BRep_Tool::CurveOnSurface(n, TopoDS::Face(f.Current()), a, b);
          said << !c.IsNull() << oracle::arr({a, b});
          if (!c.IsNull())
            for (int i = 0; i <= 6; ++i) {
              const gp_Pnt2d q = c->Value(a + (b - a) * i / 6.);
              said << oracle::arr({q.X(), q.Y()});
            }
        }
      }
    return s;
  }
  if (op == "triangulation") {
    // the polygon through the vertices of each wire, and through points of its edges
    BRep_Builder b;
    TopoDS_Compound c;
    b.MakeCompound(c);
    for (TopExp_Explorer w(s, TopAbs_WIRE); w.More(); w.Next()) {
      NCollection_Sequence<gp_Pnt> ps;
      for (TopoDS_Iterator e(w.Current()); e.More(); e.Next()) {
        double f, l;
        occ::handle<Geom_Curve> g = BRep_Tool::Curve(TopoDS::Edge(e.Value()), f, l);
        if (g.IsNull()) continue;
        const bool r = e.Value().Orientation() == TopAbs_REVERSED;
        for (int i = 0; i < 3; ++i) ps.Append(g->Value(r ? l + (f - l) * i / 3. : f + (l - f) * i / 3.));
      }
      if (ps.Length() > 40) continue;
      ShapeConstruct_MakeTriangulation m(TopoDS::Wire(w.Current()), 1e-3);
      if (m.IsDone()) b.Add(c, m.Shape());
      if (ps.IsEmpty()) continue;
      NCollection_Array1<gp_Pnt> a(1, ps.Length());
      for (int i = 1; i <= ps.Length(); ++i) a(i) = ps(i);
      ShapeConstruct_MakeTriangulation n(a, 0.);
      said << m.IsDone() << n.IsDone() << " ";
      if (n.IsDone()) b.Add(c, n.Shape());
    }
    return c;
  }
  if (op.rfind("algo-", 0) == 0) return algo(op.substr(5), s);
  if (op.rfind("process-", 0) == 0) return process(op.substr(8), s, false);
  if (op.rfind("messages-", 0) == 0) return process(op.substr(9), s, true);
  if (op.rfind("custom-", 0) == 0) return custom(op.substr(7), s);
  if (op.rfind("divide-", 0) == 0) return divide(op.substr(7), s);
  if (op == "internalwires") {
    ShapeUpgrade_RemoveInternalWires r(s);
    r.MinArea() = 8.;
    said << r.Perform() << " " << r.RemovedWires().Length() << " " << r.RemovedFaces().Length() << " ";
    STATUS("removed", (&r), Status);
    return r.GetResult();
  }
  if (op == "locations" || op == "locationsface") {
    ShapeUpgrade_RemoveLocations r;
    r.SetRemoveLevel(op == "locations" ? TopAbs_SHAPE : TopAbs_FACE);
    said << r.Remove(s) << " ";
    return r.GetResult();
  }
  if (op == "shellsewing") return ShapeUpgrade_ShellSewing().ApplySewing(s, 1e-4);
  occ::handle<ShapeBuild_ReShape> ctx = new ShapeBuild_ReShape;
  if (op == "shape" || op == "shape_all" || op == "shape_step") {
    occ::handle<ShapeFix_Shape> f = new ShapeFix_Shape(s);
    if (op == "shape_step") { f->SetPrecision(1e-5); f->SetMaxTolerance(1.0); f->SetMinTolerance(1e-7); f->FixFaceTool()->FixSmallAreaWireMode() = 1; }
    if (op == "shape_all") {
      f->SetMaxTolerance(1e-2);
      f->FixVertexPositionMode() = 1;
      occ::handle<ShapeFix_Face> q = f->FixFaceTool();
      q->FixSmallAreaWireMode() = 1; q->RemoveSmallAreaFaceMode() = 1; q->FixSplitFaceMode() = 1;
      occ::handle<ShapeFix_Wire> w = f->FixWireTool();
      w->FixGaps3dMode() = 1; w->FixGaps2dMode() = 1; w->FixNotchedEdgesMode() = 1; w->FixTailMode() = 1; w->SetMaxTailAngle(0.1); w->SetMaxTailWidth(1e-2);
      w->FixSelfIntersectingEdgeMode() = 1; w->FixIntersectingEdgesMode() = 1; w->FixNonAdjacentIntersectingEdgesMode() = 1;
    }
    said << f->Perform() << " ";
    STATUS("shape", f, Status); STATUS("solid", f->FixSolidTool(), Status); STATUS("shell", f->FixShellTool(), Status); STATUS("face", f->FixFaceTool(), Status);
    wire_status(f->FixWireTool());
    return f->Shape();
  }
  if (op == "faces") {
    for (TopExp_Explorer e(s, TopAbs_FACE); e.More(); e.Next()) {
      occ::handle<ShapeFix_Face> f = new ShapeFix_Face(TopoDS::Face(e.Current()));
      f->SetContext(ctx);
      said << f->Perform() << " ";
      STATUS("face", f, Status);
      wire_status(f->FixWireTool());
      ctx->Replace(e.Current(), f->Result());
    }
    return ctx->Apply(s);
  }
  if (op == "shell") {
    for (TopExp_Explorer e(s, TopAbs_SHELL); e.More(); e.Next()) {
      occ::handle<ShapeFix_Shell> f = new ShapeFix_Shell;
      f->SetContext(ctx);
      said << f->FixFaceOrientation(TopoDS::Shell(e.Current())) << " " << f->NbShells() << " ";
      STATUS("shell", f, Status);
    }
    return ctx->Apply(s);
  }
  if (op == "gaps" || op == "smalledges" || op == "smalledgesdrop") {
    occ::handle<ShapeFix_Wireframe> f = new ShapeFix_Wireframe(s);
    f->SetContext(ctx); f->SetPrecision(1e-4); f->SetMaxTolerance(1e-2);
    if (op == "gaps") { said << f->FixWireGaps() << " "; STATUS("gaps", f, StatusWireGaps); }
    else { f->SetPrecision(2e-3); f->ModeDropSmallEdges() = op == "smalledgesdrop"; f->SetLimitAngle(0.1); said << f->FixSmallEdges() << " "; STATUS("small", f, StatusSmallEdges); }
    return f->Shape();
  }
  if (op == "smallfaces") {
    ShapeFix_FixSmallFace f;
    f.Init(s); f.SetContext(ctx); f.SetPrecision(1e-3); f.SetMaxTolerance(1e-2);
    f.Perform();
    return f.FixShape();
  }
  if (op == "splitfaces") {
    // ShapeAnalysis_CheckSmallFace leaves its precision unset: here it finds -1, which means that of the vertices.
    static double room[sizeof(ShapeFix_FixSmallFace) / sizeof(double) + 1];
    std::fill(std::begin(room), std::end(room), -1.);
    ShapeFix_FixSmallFace &f = *new (room) ShapeFix_FixSmallFace;
    f.Init(s); f.SetContext(ctx);
    return f.FixSplitFace(s);
  }
  if (op == "smallcheck") {
    // ShapeAnalysis_CheckSmallFace on every face, with the tolerances of the vertices and with a wide one.
    for (TopExp_Explorer e(s, TopAbs_FACE); e.More(); e.Next()) {
      TopoDS_Face f = TopoDS::Face(e.Current());
      for (double tol : {-1., 1e-3, 3.}) {
        ShapeAnalysis_CheckSmallFace q;
        q.SetTolerance(tol);
        gp_Pnt p; double t = 0, u = 0, v = 0; int row = 0, sense = 0; TopoDS_Edge a, b;
        int k = q.IsSpotFace(f, p, t, tol);
        said << "\nspot " << k << " ";
        if (k) said << oracle::arr({p.X(), p.Y(), p.Z(), t});
        said << "support " << q.IsStripSupport(f, tol) << " strip " << q.CheckStripFace(f, a, b, tol) << " ";
        STATUS("strip", (&q), StatusStrip);
        if (q.CheckPin(f, row, sense)) said << "pin " << row << sense << " ";
        STATUS("pin", (&q), StatusPin);
        if (q.CheckTwisted(f, u, v)) said << "twisted " << oracle::arr({u, v});
        NCollection_DataMap<TopoDS_Shape, NCollection_List<TopoDS_Shape>, TopTools_ShapeMapHasher> me; NCollection_DataMap<TopoDS_Shape, NCollection_List<double>, TopTools_ShapeMapHasher> mp; TopoDS_Compound all; BRep_Builder().MakeCompound(all);
        said << "splitting " << q.CheckSplittingVertices(f, me, mp, all) << " ";
        for (TopoDS_Iterator i(all); i.More(); i.Next()) for (double x : mp(i.Value())) said << oracle::num(x) << " ";
        NCollection_DataMap<TopoDS_Shape, TopoDS_Shape, TopTools_ShapeMapHasher> pins;
        if (TopExp_Explorer(f, TopAbs_WIRE).More()) said << "pins " << q.CheckPinFace(f, pins, tol) << pins.Extent() << " ";
      }
    }
    return s;
  }
  if (op == "projaux") {
    for (TopExp_Explorer e(s, TopAbs_FACE); e.More(); e.Next())
      for (TopExp_Explorer k(e.Current(), TopAbs_EDGE); k.More(); k.Next()) {
        occ::handle<ShapeFix_EdgeProjAux> q = new ShapeFix_EdgeProjAux(TopoDS::Face(e.Current()), TopoDS::Edge(k.Current()));
        q->Compute(1e-5);
        said << q->IsFirstDone() << q->IsLastDone() << oracle::arr({q->FirstParam(), q->LastParam()}) << " ";
      }
    return s;
  }
  if (op == "connect") { ShapeFix_EdgeConnect c; c.Add(s); c.Build(); return s; }
  if (op == "tolerance") {
    ShapeFix_ShapeTolerance t;
    said << t.LimitTolerance(s, 1e-6, 1e-4) << t.LimitTolerance(s, 5e-6, 5e-5, TopAbs_WIRE) << t.LimitTolerance(s, 2e-6, 0, TopAbs_FACE);
    t.SetTolerance(s, 1e-3, TopAbs_VERTEX);
    return s;
  }
  if (op == "freebounds" || op == "freeboundssew") {
    ShapeFix_FreeBounds f = op == "freebounds" ? ShapeFix_FreeBounds(s, 0.5, true, false) : ShapeFix_FreeBounds(s, 1e-4, 0.5, true, false);
    TopoDS_Compound c;
    BRep_Builder b;
    b.MakeCompound(c);
    if (!f.GetClosedWires().IsNull()) b.Add(c, f.GetClosedWires());
    if (!f.GetOpenWires().IsNull()) b.Add(c, f.GetOpenWires());
    return c;
  }
  if (op == "smallsolids") {
    ShapeFix_FixSmallSolid f;
    f.SetFixMode(0); f.SetVolumeThreshold(100); f.SetWidthFactorThreshold(1);
    return f.Merge(s, ctx);
  }
  if (op == "splitvertex") {
    ShapeFix_SplitCommonVertex f;
    f.Init(s); f.SetContext(ctx); f.Perform();
    return f.Shape();
  }
  if (op == "sameparameter") { said << ShapeFix::SameParameter(s, false) << " "; return s; }
  if (op.rfind("unify", 0) == 0) {
    // unify[-e][-f][-b][-i][-u][-t]: no edges, no faces, spline concatenation, internal edges, unsafe input, wide tolerances
    auto has = [&](const char *k) { return op.find(k) != std::string::npos; };
    ShapeUpgrade_UnifySameDomain u(s, !has("-e"), !has("-f"), has("-b"));
    u.AllowInternalEdges(has("-i"));
    u.SetSafeInputMode(!has("-u"));
    if (has("-t")) { u.SetLinearTolerance(1e-3); u.SetAngularTolerance(1e-3); }
    if (has("-k")) { int k = 0; for (TopExp_Explorer e(s, TopAbs_EDGE); e.More(); e.Next()) if (k++ % 3 == 0) u.KeepShape(e.Current()); }
    u.Build();
    for (TopAbs_ShapeEnum t : {TopAbs_FACE, TopAbs_EDGE, TopAbs_VERTEX}) {
      TopTools_IndexedMapOfShape m, r;
      TopExp::MapShapes(s, t, m);
      TopExp::MapShapes(u.Shape(), t, r);
      for (int i = 1; i <= m.Extent(); ++i) {
        said << (u.History()->IsRemoved(m(i)) ? "x" : "");
        for (const TopoDS_Shape &q : u.History()->Modified(m(i))) said << (r.Contains(q) ? "m" : "?");
        said << (u.History()->Generated(m(i)).Extent() ? "g" : "") << ",";
      }
      said << " ";
    }
    return u.Shape();
  }
  if (op == "analyze") {
    // Every check of ShapeAnalysis_Wire, and the measures of ShapeAnalysis, for each wire of each face.
    int nf = 0;
    for (TopExp_Explorer e(s, TopAbs_FACE); e.More(); e.Next()) {
      TopoDS_Face f = TopoDS::Face(e.Current());
      double a, b, c, d;
      ShapeAnalysis::GetFaceUVBounds(f, a, b, c, d);
      said << "\nface" << ++nf << " outer=" << ShapeAnalysis::IsOuterBound(f) << " " << oracle::arr({a, b, c, d}) << " ";
      for (TopoDS_Iterator w(f.Oriented(TopAbs_FORWARD)); w.More(); w.Next()) {
        TopoDS_Wire wire = TopoDS::Wire(w.Value());
        occ::handle<ShapeAnalysis_Wire> q = new ShapeAnalysis_Wire(wire, f, 1e-6);
        said << "\n  wire " << q->Perform() << " ";
        STATUS("order", q, StatusOrder); STATUS("connected", q, StatusConnected); STATUS("curves", q, StatusEdgeCurves);
        STATUS("degenerated", q, StatusDegenerated); STATUS("closed", q, StatusClosed); STATUS("small", q, StatusSmall);
        STATUS("selfint", q, StatusSelfIntersection); STATUS("lacking", q, StatusLacking);
        q->CheckGaps3d(); said << oracle::num(q->MinDistance3d()) << " ";
        q->CheckGaps2d(); said << oracle::num(q->MinDistance2d()) << " ";
        q->CheckCurveGaps(); said << oracle::num(q->MinDistance3d()) << " ";
        STATUS("gaps3d", q, StatusGaps3d); STATUS("gaps2d", q, StatusGaps2d); STATUS("curvegaps", q, StatusCurveGaps);
        said << "bound=" << q->CheckOuterBound() << " smallarea=" << q->CheckSmallArea(wire) << " area=" << oracle::num(ShapeAnalysis::ContourArea(wire)) << " ";
        for (int i = 1; i <= q->NbEdges(); ++i) {
          int n = 0; double p = 0;
          bool r = q->CheckNotchedEdges(i, n, p, 1e-4);
          if (r) said << "notch" << i << ":" << n << "," << oracle::num(p) << " ";
          TopoDS_Edge c1, c2, c3, c4;
          int j = i == q->NbEdges() ? 1 : i + 1;
          if (q->CheckTail(q->WireData()->Edge(i), q->WireData()->Edge(j), std::sin(0.1), 1e-2, 1e-2, c1, c2, c3, c4)) said << "tail" << i << ":" << !c1.IsNull() << !c2.IsNull() << !c3.IsNull() << !c4.IsNull() << " ";
        }
        TopTools_IndexedMapOfShape lv; NCollection_DataMap<TopoDS_Shape, NCollection_List<TopoDS_Shape>, TopTools_ShapeMapHasher> ve; TopTools_MapOfShape se, sm;
        said << "loop=" << q->CheckLoop(lv, ve, sm, se) << lv.Extent() << ve.Extent() << sm.Extent() << se.Extent() << " ";
      }
    }
    return s;
  }
  if (op == "projection") {
    // ShapeAnalysis_Surface and ShapeAnalysis_Curve: points of each edge on the surface and on the curves of each face.
    for (TopExp_Explorer e(s, TopAbs_FACE); e.More(); e.Next()) {
      TopoDS_Face f = TopoDS::Face(e.Current());
      occ::handle<ShapeAnalysis_Surface> q = new ShapeAnalysis_Surface(BRep_Tool::Surface(f));
      said << "\nface " << q->IsUClosed() << q->IsVClosed() << q->IsUClosed(1e-3) << q->IsVClosed(1e-3) << " " << q->NbSingularities(1e-4) << " ";
      for (int i = 1; i <= q->NbSingularities(1e3); ++i) { double p, x, y; gp_Pnt z; gp_Pnt2d m, n; bool u; q->Singularity(i, p, z, m, n, x, y, u); said << oracle::arr({p, z.X(), z.Y(), z.Z(), m.X(), m.Y(), n.X(), n.Y(), x, y}) << u << " "; }
      gp_Pnt2d last(0, 0);
      for (TopExp_Explorer k(f, TopAbs_EDGE); k.More(); k.Next()) {
        double a, b;
        occ::handle<Geom_Curve> c = BRep_Tool::Curve(TopoDS::Edge(k.Current()), a, b);
        if (c.IsNull()) continue;
        for (int i = 0; i < 5; ++i) {
          gp_Pnt p = c->Value(a + (b - a) * i / 4.);
          p.Translate(gp_Vec(1e-3 * i, 2e-3 * i, -1e-3 * i));
          gp_Pnt2d m = q->ValueOfUV(p, 1e-6);
          said << "\n v " << oracle::arr({m.X(), m.Y(), q->Gap()});
          last = q->NextValueOfUV(last, p, 1e-6, i % 2 ? -1 : 1e-2);
          said << " n " << oracle::arr({last.X(), last.Y(), q->Gap()});
          gp_Pnt z; double t;
          double g = ShapeAnalysis_Curve().Project(c, p, 1e-6, z, t, a, b);
          said << " c " << oracle::arr({g, t, z.X()});
          g = ShapeAnalysis_Curve().Project(c, p, 1e-6, z, t);
          said << " w " << oracle::arr({g, t, z.X()});
        }
      }
    }
    return s;
  }
  if (op == "project") {
    // ShapeConstruct_ProjectCurveOnSurface: the curve of each edge on the surface of each face around it.
    for (TopExp_Explorer e(s, TopAbs_FACE); e.More(); e.Next()) {
      TopoDS_Face f = TopoDS::Face(e.Current());
      for (int mode = 1; mode >= -1; --mode) {
        struct Open : ShapeConstruct_ProjectCurveOnSurface { using ShapeConstruct_ProjectCurveOnSurface::PerformByProjLib; } q;
        q.Init(BRep_Tool::Surface(f), mode == 0 ? 1e-3 : 1e-7);
        q.AdjustOverDegenMode() = mode;
        said << "\nface " << mode;
        for (TopExp_Explorer k(f, TopAbs_EDGE); k.More(); k.Next()) {
          double a, b;
          occ::handle<Geom_Curve> c = BRep_Tool::Curve(TopoDS::Edge(k.Current()), a, b);
          if (c.IsNull()) continue;
          for (int lib = 0; lib < 2; ++lib) {
            occ::handle<Geom2d_Curve> d;
            try { if (lib) q.PerformByProjLib(c, a, b, d); else q.Perform(c, a, b, d, -1, -1); } catch (const Standard_Failure &x) { said << " threw"; continue; }
            said << "\n " << lib;
            flags("", [&](ShapeExtend_Status x) { return q.Status(x); });
            if (d.IsNull()) continue;
            occ::handle<Geom2d_BSplineCurve> bs = occ::down_cast<Geom2d_BSplineCurve>(d);
            said << (bs.IsNull() ? 0 : bs->NbPoles());
            for (int i = 0; i <= 4; ++i) { gp_Pnt2d m = d->Value(a + (b - a) * i / 4.); said << oracle::arr({m.X(), m.Y()}); }
          }
        }
      }
    }
    return s;
  }
  if (op == "bounds" || op == "boundssew") {
    std::unique_ptr<ShapeAnalysis_FreeBounds> f(op == "bounds" ? new ShapeAnalysis_FreeBounds(s, true, false, false) : new ShapeAnalysis_FreeBounds(s, 1e-4, true, false));
    TopoDS_Compound c;
    BRep_Builder b;
    b.MakeCompound(c);
    if (!f->GetClosedWires().IsNull()) b.Add(c, f->GetClosedWires());
    if (!f->GetOpenWires().IsNull()) b.Add(c, f->GetOpenWires());
    return c;
  }
  said << "unknown operation";
  return s;
}

static std::string safe(const std::string &op, const TopoDS_Shape &s) {
  try {
    return heal::text(run(op, s));
  } catch (const Standard_Failure &e) {
    said << "threw " << e.ExceptionType();
    return "";
  }
}

static std::string in_quotes(const std::string &s) {
  std::string o = "\"";
  for (char c : s) if (c == '\n') o += "\\n"; else o += c;
  return o + "\"";
}

int main(int argc, char **argv) {
  Message::DefaultMessenger()->RemovePrinters(STANDARD_TYPE(Message_PrinterOStream));
  std::string first = argv[1];
  if (first == "--json") {
    oracle::Out out;
    out.begin(argv[2]);
    std::set<std::string> bodies;
    for (int i = 3; i < argc; ++i) {
      std::string a = argv[i], op = a.substr(0, a.find(':')), file = a.substr(a.find(':') + 1), in = heal::slurp(file);
      std::string name = file.substr(file.rfind('/') + 1);
      name = in_quotes(name.substr(0, name.rfind('.')));
      if (bodies.insert(name).second) out.case_("{\"body\":" + name + ",\"text\":" + in_quotes(in) + "}");
      said.str("");
      std::string r = safe(op, heal::read(in));
      out.case_("{\"op\":" + in_quotes(op) + ",\"on\":" + name + ",\"out\":" + in_quotes(r) + ",\"says\":" + in_quotes(said.str()) + "}");
    }
    out.end();
    return 0;
  }
  std::string dir = argv[2];
  for (int i = 3; i < argc; ++i) {
    std::string name = argv[i];
    name = name.substr(name.rfind('/') + 1);
    std::string to = dir + "/" + name.substr(0, name.rfind('.'));
    pid_t p = fork();
    if (p == 0) {
      alarm(std::getenv("SECS") ? std::atoi(std::getenv("SECS")) : 20);
      std::string r = safe(first, heal::read(heal::slurp(argv[i])));
      heal::save(to + ".brep", r);
      heal::save(to + ".txt", said.str() + "\n");
      _exit(0);
    }
    int st = 0;
    waitpid(p, &st, 0);
    if (WIFSIGNALED(st)) { heal::save(to + ".brep", ""); heal::save(to + ".txt", "died of signal " + std::to_string(WTERMSIG(st)) + "\n"); }
  }
}
