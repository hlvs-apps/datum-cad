// The viewer's display meshes, face by face (`src/display_meshes.rs` says what is kept and why
// the result does not depend on it).
//
// A body's edges are discretised first, all together, as BRepMesh does it. That settles the
// points neighbouring faces share. Then every face is meshed for itself, from its LOCAL FACE: a
// copy of the face and of its border as they would be with the surface's own reference point at
// the origin, every coordinate rounded to a fine grid. A face that only stands elsewhere in the
// body has the same local face, although moving it rounded each of its numbers anew. What is made
// of a local face (`face_part`) is a function of its bytes alone, and they are its key.

#include "src/measure.h"
#include "src/viewer.h"

#include "datum-occt/src/viewer.rs.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <mutex>
#include <sstream>
#include <stdexcept>

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepGProp.hxx>
#include <BRepMeshData_Model.hxx>
#include <BRepMesh_EdgeDiscret.hxx>
#include <BRepMesh_MeshAlgoFactory.hxx>
#include <BRepMesh_ModelHealer.hxx>
#include <BRepMesh_ModelPreProcessor.hxx>
#include <BRepMesh_ShapeVisitor.hxx>
#include <BRepTools_CopyModification.hxx>
#include <BRepTools_Modifier.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <BinTools_ShapeSet.hxx>
#include <Bnd_Box.hxx>
#include <GCPnts_AbscissaPoint.hxx>
#include <GCPnts_QuasiUniformDeflection.hxx>
#include <GProp_GProps.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_BezierSurface.hxx>
#include <Geom_Conic.hxx>
#include <Geom_ElementarySurface.hxx>
#include <Geom_Line.hxx>
#include <IMeshData_Curve.hxx>
#include <IMeshData_Edge.hxx>
#include <IMeshData_Face.hxx>
#include <IMeshData_PCurve.hxx>
#include <IMeshData_Wire.hxx>
#include <IMeshTools_MeshAlgo.hxx>
#include <OSD_Parallel.hxx>
#include <Poly_Triangulation.hxx>
#include <Precision.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopoDS.hxx>
#include <gp_Circ.hxx>
#include <gp_Cone.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Pln.hxx>
#include <gp_Sphere.hxx>
#include <gp_Torus.hxx>

namespace datum_occt {

namespace {

// Two faces whose normals differ by less than this along their common edge (1 degree) meet
// smoothly.
const double SMOOTH_ANGLE = 0.0174532925199433;

// The grid of a local face's coordinates, mm: far below any tolerance a mesh is made with, far
// above what a move leaves in the last digits.
const double GRID = 1.0 / (1 << 24);

// The shortest side of a triangle BRepMesh splits, as it chooses it for a deflection.
double smallest_link(double deflection) {
  return std::max(IMeshTools_Parameters::RelMinSize() * deflection, Precision::Confusion());
}

double on_grid(double v, double grid) {
  return std::round(v / grid) * grid + 0.0;  // no negative zero
}

// `v` rounded up to a number of nine binary digits.
double rounded_up(double v) {
  int e = 0;
  const double m = std::frexp(v, &e);
  return std::ldexp(std::ceil(m * 512.0) / 512.0, e);
}

// `out[k] = make(k)` for `k` in `0 .. n` on OCCT's threads; `make` only reads what is shared.
template <typename T, typename Make>
std::vector<T> in_parallel(int n, const Make& make) {
  std::vector<T> out(static_cast<std::size_t>(n));
  // The failure reported is that of the first one, whichever thread met its own first.
  std::mutex lock;
  std::pair<int, std::string> failure{n, std::string()};
  OSD_Parallel::For(0, n, [&](int k) {
    try {
      out[static_cast<std::size_t>(k)] = make(k);
    } catch (...) {
      const std::string why = kernel_error("display_mesh");
      const std::lock_guard<std::mutex> hold(lock);
      if (k < failure.first) {
        failure = {k, why};
      }
    }
  });
  if (failure.first < n) {
    throw std::runtime_error(failure.second);
  }
  return out;
}

template <typename Do>
auto named_errors(const Do& run) {
  try {
    return run();
  } catch (...) {
    throw std::runtime_error(std::string("display_mesh: ") + kernel_error("display_mesh"));
  }
}

// ---- the local face ------------------------------------------------------------------------

// The point of `face` that is the origin of its local face: it moves with the surface.
gp_XYZ anchor_of(const TopoDS_Face& face) {
  TopLoc_Location loc;
  const Handle(Geom_Surface) s = BRep_Tool::Surface(face, loc);
  gp_XYZ p(0.0, 0.0, 0.0);
  if (const auto e = Handle(Geom_ElementarySurface)::DownCast(s)) {
    p = e->Location().XYZ();
  } else if (const auto b = Handle(Geom_BSplineSurface)::DownCast(s)) {
    p = b->Pole(1, 1).XYZ();
  } else if (const auto z = Handle(Geom_BezierSurface)::DownCast(s)) {
    p = z->Pole(1, 1).XYZ();
  } else {
    TopExp_Explorer vertex(face, TopAbs_VERTEX);
    return vertex.More() ? BRep_Tool::Pnt(TopoDS::Vertex(vertex.Current())).XYZ() : p;
  }
  loc.Transformation().Transforms(p);
  return p;
}

// Copies a face to where `anchor` is the origin, its coordinates on the grid. The poles and
// reference points of the usual curves and surfaces are rounded; any other keeps the digits it
// has, and is then found again only where it stood before.
class ToLocal : public BRepTools_CopyModification {
 public:
  explicit ToLocal(const gp_XYZ& anchor)
      : BRepTools_CopyModification(/*copyGeom=*/Standard_True, /*copyMesh=*/Standard_False),
        anchor_(anchor) {}

  gp_Pnt point(const gp_Pnt& p) const {
    const gp_XYZ q = p.XYZ() - anchor_;
    return gp_Pnt(on_grid(q.X(), GRID), on_grid(q.Y(), GRID), on_grid(q.Z(), GRID));
  }

  Standard_Boolean NewSurface(const TopoDS_Face& face, Handle(Geom_Surface)& s,
                              TopLoc_Location& loc, Standard_Real& tol,
                              Standard_Boolean& rev_wires, Standard_Boolean& rev_face) override {
    BRepTools_CopyModification::NewSurface(face, s, loc, tol, rev_wires, rev_face);
    tol = rounded_up(tol);
    s->Transform(loc.Transformation());
    loc = TopLoc_Location();
    if (const auto e = Handle(Geom_ElementarySurface)::DownCast(s)) {
      e->SetLocation(point(e->Location()));
    } else if (const auto b = Handle(Geom_BSplineSurface)::DownCast(s)) {
      poles(*b);
    } else if (const auto z = Handle(Geom_BezierSurface)::DownCast(s)) {
      poles(*z);
    } else {
      s->Translate(gp_Vec(anchor_.Reversed()));
    }
    return Standard_True;
  }

  Standard_Boolean NewCurve(const TopoDS_Edge& edge, Handle(Geom_Curve)& c, TopLoc_Location& loc,
                            Standard_Real& tol) override {
    BRepTools_CopyModification::NewCurve(edge, c, loc, tol);
    tol = rounded_up(tol);
    if (c.IsNull()) {
      return Standard_True;
    }
    c->Transform(loc.Transformation());
    loc = TopLoc_Location();
    if (const auto l = Handle(Geom_Line)::DownCast(c)) {
      l->SetLocation(point(l->Position().Location()));
    } else if (const auto k = Handle(Geom_Conic)::DownCast(c)) {
      k->SetLocation(point(k->Location()));
    } else if (const auto b = Handle(Geom_BSplineCurve)::DownCast(c)) {
      for (int i = 1; i <= b->NbPoles(); ++i) {
        b->SetPole(i, point(b->Pole(i)));
      }
    } else if (const auto z = Handle(Geom_BezierCurve)::DownCast(c)) {
      for (int i = 1; i <= z->NbPoles(); ++i) {
        z->SetPole(i, point(z->Pole(i)));
      }
    } else {
      c->Translate(gp_Vec(anchor_.Reversed()));
    }
    return Standard_True;
  }

  Standard_Boolean NewPoint(const TopoDS_Vertex& v, gp_Pnt& p, Standard_Real& tol) override {
    p = point(BRep_Tool::Pnt(v));
    tol = rounded_up(BRep_Tool::Tolerance(v));
    return Standard_True;
  }

  Standard_Boolean NewCurve2d(const TopoDS_Edge& edge, const TopoDS_Face& face,
                              const TopoDS_Edge& new_edge, const TopoDS_Face& new_face,
                              Handle(Geom2d_Curve)& c, Standard_Real& tol) override {
    const bool has = BRepTools_CopyModification::NewCurve2d(edge, face, new_edge, new_face, c, tol);
    tol = rounded_up(tol);
    return has;
  }

  Standard_Boolean NewParameter(const TopoDS_Vertex& v, const TopoDS_Edge& edge, Standard_Real& p,
                                Standard_Real& tol) override {
    const bool has = BRepTools_CopyModification::NewParameter(v, edge, p, tol);
    tol = rounded_up(tol);
    return has;
  }

 private:
  template <typename Net>
  void poles(Net& s) const {
    for (int i = 1; i <= s.NbUPoles(); ++i) {
      for (int j = 1; j <= s.NbVPoles(); ++j) {
        s.SetPole(i, j, point(s.Pole(i, j)));
      }
    }
  }

  gp_XYZ anchor_;
};

// A face and its discretised border, all a mesh and the facts of the face are made of.
struct LocalFace {
  // The points of an edge on one side of it, in the parameters of the surface.
  struct Side {
    TopAbs_Orientation orientation;
    std::vector<gp_Pnt2d> points;
  };
  // An edge of the border, once even if the face lies on both sides of it.
  struct Edge {
    std::vector<gp_Pnt> points;
    std::vector<Side> sides;
  };
  struct Wire {
    int status;
    std::vector<std::pair<int, TopAbs_Orientation>> edges;  // of `edges`, in their order
  };
  TopoDS_Face face;
  double deflection = 0.0;  // to mesh the interior with first
  double limit = 0.0;       // what the mesh may lie off the surface, measured
  std::vector<Edge> edges;
  std::vector<Wire> wires;
};

// The edges of the border of `face`, each once, in the order the wires come to them.
std::vector<const IMeshData_Edge*> border_of(const IMeshData::IFaceHandle& face) {
  std::vector<const IMeshData_Edge*> out;
  for (int w = 0; w < face->WiresNb(); ++w) {
    const IMeshData::IWireHandle& wire = face->GetWire(w);
    for (int e = 0; e < wire->EdgesNb(); ++e) {
      const IMeshData_Edge* edge = wire->GetEdge(e);
      if (std::find(out.begin(), out.end(), edge) == out.end()) {
        out.push_back(edge);
      }
    }
  }
  return out;
}

LocalFace local_face(const DisplayModel& m, int k) {
  const IMeshData::IFaceHandle& from = m.model->GetFace(k);
  if (from->IsSet(IMeshData_Failure)) {
    fail_at("face", k, "could not be meshed");
  }
  const TopoDS_Face face = TopoDS::Face(m.faces(k + 1));
  LocalFace out;
  const Handle(ToLocal) local = new ToLocal(anchor_of(face));
  out.face = TopoDS::Face(BRepTools_Modifier(face, local).ModifiedShape(face));
  out.deflection = rounded_up(from->GetDeflection());
  out.limit = std::max(m.deflection - 4.0 * GRID, 0.99 * m.deflection);

  const std::vector<const IMeshData_Edge*> border = border_of(from);
  // The grid of the surface's parameters goes with how far the border reaches in them.
  double lo[2] = {RealLast(), RealLast()}, hi[2] = {RealFirst(), RealFirst()};
  for (const IMeshData_Edge* edge : border) {
    LocalFace::Edge e;
    for (int i = 0; i < edge->GetCurve()->ParametersNb(); ++i) {
      e.points.push_back(local->point(edge->GetCurve()->GetPoint(i)));
    }
    for (int s = 0; s < edge->PCurvesNb(); ++s) {
      const IMeshData::IPCurveHandle& side = edge->GetPCurve(s);
      if (side->GetFace() != from.get()) {
        continue;
      }
      e.sides.push_back({side->GetOrientation(), {}});
      for (int i = 0; i < side->ParametersNb(); ++i) {
        const gp_Pnt2d& uv = side->GetPoint(i);
        e.sides.back().points.push_back(uv);
        for (int c = 0; c < 2; ++c) {
          lo[c] = std::min(lo[c], uv.Coord(c + 1));
          hi[c] = std::max(hi[c], uv.Coord(c + 1));
        }
      }
    }
    out.edges.push_back(std::move(e));
  }
  double grid[2];
  for (int c = 0; c < 2; ++c) {
    // 0.7: so that a range of a whole number does not fall on the step between two grids.
    const double range = 0.7 * (hi[c] - lo[c]);
    grid[c] = range > 0.0 && std::isfinite(range) ? std::ldexp(1.0, std::ilogb(range) - 30) : 0.0;
  }
  for (LocalFace::Edge& e : out.edges) {
    for (LocalFace::Side& side : e.sides) {
      for (gp_Pnt2d& uv : side.points) {
        for (int c = 0; c < 2; ++c) {
          if (grid[c] > 0.0) {
            uv.SetCoord(c + 1, on_grid(uv.Coord(c + 1), grid[c]));
          }
        }
      }
    }
  }
  for (int w = 0; w < from->WiresNb(); ++w) {
    const IMeshData::IWireHandle& wire = from->GetWire(w);
    LocalFace::Wire to{wire->GetStatusMask(), {}};
    for (int e = 0; e < wire->EdgesNb(); ++e) {
      const IMeshData_Edge* edge = wire->GetEdge(e);
      const auto at = std::find(border.begin(), border.end(), edge);
      to.edges.emplace_back(static_cast<int>(at - border.begin()), wire->GetEdgeOrientation(e));
    }
    out.wires.push_back(std::move(to));
  }
  return out;
}

// Everything `face_part` reads of `f`, bit by bit.
std::string bytes_of(const LocalFace& f) {
  std::ostringstream os(std::ios::out | std::ios::binary);
  BinTools_ShapeSet set;
  set.SetWithTriangles(Standard_False);
  set.SetFormatNb(BinTools_FormatVersion_VERSION_3);
  set.Add(f.face);
  set.Write(os);
  set.Write(f.face, os);
  const auto put = [&os](const auto& v) { os.write(reinterpret_cast<const char*>(&v), sizeof v); };
  const auto count = [&put](std::size_t n) { put(static_cast<std::uint64_t>(n)); };
  put(f.deflection);
  put(f.limit);
  count(f.edges.size());
  for (const LocalFace::Edge& e : f.edges) {
    count(e.points.size());
    for (const gp_Pnt& p : e.points) {
      put(p.X());
      put(p.Y());
      put(p.Z());
    }
    count(e.sides.size());
    for (const LocalFace::Side& side : e.sides) {
      count(static_cast<std::size_t>(side.orientation));
      count(side.points.size());
      for (const gp_Pnt2d& uv : side.points) {
        put(uv.X());
        put(uv.Y());
      }
    }
  }
  count(f.wires.size());
  for (const LocalFace::Wire& w : f.wires) {
    count(static_cast<std::size_t>(w.status));
    count(w.edges.size());
    for (const auto& [edge, orientation] : w.edges) {
      count(static_cast<std::size_t>(edge));
      count(static_cast<std::size_t>(orientation));
    }
  }
  if (!os) {
    throw std::runtime_error("writing a face failed");
  }
  return os.str();
}

// ---- the mesh and the facts of a local face ------------------------------------------------

// The one-face model of `f`, for BRepMesh to mesh.
Handle(BRepMeshData_Model) model_of(const LocalFace& f) {
  const Handle(BRepMeshData_Model) model = new BRepMeshData_Model(f.face);
  // Always forward, as BRepMesh takes the faces of a shape.
  const IMeshData::IFaceHandle face =
      model->AddFace(TopoDS::Face(f.face.Oriented(TopAbs_FORWARD)));
  BRep_Builder build;
  std::vector<IMeshData::IEdgeHandle> edges;
  for (const LocalFace::Edge& e : f.edges) {
    // The algorithms look at the points of an edge and its sides, not at the edge itself.
    TopoDS_Edge none;
    build.MakeEdge(none);
    const IMeshData::IEdgeHandle edge = model->AddEdge(none);
    for (std::size_t i = 0; i < e.points.size(); ++i) {
      edge->GetCurve()->AddPoint(e.points[i], static_cast<double>(i));
    }
    for (const LocalFace::Side& side : e.sides) {
      const IMeshData::IPCurveHandle& to = edge->AddPCurve(face.get(), side.orientation);
      for (std::size_t i = 0; i < side.points.size(); ++i) {
        to->AddPoint(side.points[i], static_cast<double>(i));
      }
    }
    edges.push_back(edge);
  }
  for (const LocalFace::Wire& w : f.wires) {
    TopoDS_Wire none;
    build.MakeWire(none);
    const IMeshData::IWireHandle& wire =
        face->AddWire(none, static_cast<int>(w.edges.size()));
    wire->SetStatus(static_cast<IMeshData_Status>(w.status));
    for (const auto& [edge, orientation] : w.edges) {
      wire->AddEdge(edges[static_cast<std::size_t>(edge)].get(), orientation);
    }
  }
  return model;
}

// Mesh `f` and hold it to its limit, MEASURED. BRepMesh keeps to a deflection only roughly. The
// border does: the links of an edge are chosen by how far they are from the faces beside it too. So
// what is over the limit is split inside the face.
void mesh_face(const LocalFace& f, int ordinal, const Handle(BRepMeshData_Model)& model,
               IMeshTools_Parameters params) {
  const IMeshData::IFaceHandle& face = model->GetFace(0);
  face->SetDeflection(f.deflection);
  params.DeflectionInterior = f.deflection;
  params.MinSize = smallest_link(f.deflection);
  BRepMesh_MeshAlgoFactory()
      .GetAlgo(face->GetSurface()->GetType(), params)
      ->Perform(face, params, Message_ProgressRange());
  if (face->IsSet(IMeshData_Failure)) {
    fail_at("face", ordinal, "could not be meshed");
  }
  const double off = face_mesh_deviation(f.face, f.limit, /*split_any=*/true);
  if (off > f.limit) {
    char why[120];
    std::snprintf(why, sizeof why, "cannot be meshed closer to its surface than %.4f mm", off);
    fail_at("face", ordinal, why);
  }
}

std::array<double, 3> put(const gp_XYZ& v) { return {v.X(), v.Y(), v.Z()}; }

// The smallest box of `face`, without its tolerance.
Bnd_Box tight_box(const TopoDS_Shape& face) {
  Bnd_Box box;
  BRepBndLib::AddOptimal(face, box, /*useTriangulation=*/Standard_False,
                         /*useShapeTolerance=*/Standard_False);
  if (box.IsVoid()) {
    throw std::runtime_error("a face could not be measured");
  }
  return box;
}

// The exact facts of `face`. Which side of a round wall the material is on is read from the
// normals of its mesh.
FaceRaw face_facts(const TopoDS_Face& face, const FaceDrawing& mesh) {
  const BRepAdaptor_Surface s(face, Standard_False);
  FaceRaw out{};
  out.kind = static_cast<std::uint8_t>(s.GetType());
  gp_Ax3 frame;
  bool round = false;  // has a middle the wall can face
  switch (s.GetType()) {
    case GeomAbs_Plane: {
      frame = s.Plane().Position();
      gp_XYZ n = frame.Direction().XYZ();
      if (frame.Direct() == (face.Orientation() == TopAbs_REVERSED)) {
        n.Reverse();
      }
      out.axis = put(n);
      break;
    }
    case GeomAbs_Cylinder:
      frame = s.Cylinder().Position();
      out.radius = s.Cylinder().Radius();
      round = true;
      break;
    case GeomAbs_Cone:
      frame = s.Cone().Position();
      out.radius = s.Cone().RefRadius();
      out.second = s.Cone().SemiAngle();
      round = true;
      break;
    case GeomAbs_Sphere:
      frame = s.Sphere().Position();
      out.radius = s.Sphere().Radius();
      round = true;
      break;
    case GeomAbs_Torus:
      frame = s.Torus().Position();
      out.radius = s.Torus().MajorRadius();
      out.second = s.Torus().MinorRadius();
      break;
    default:
      break;
  }
  out.origin = put(frame.Location().XYZ());
  if (s.GetType() != GeomAbs_Plane) {
    out.axis = put(frame.Direction().XYZ());
  }
  if (round) {
    const gp_XYZ o = frame.Location().XYZ(), a = frame.Direction().XYZ();
    double away = 0.0;  // how far the normals point away from the middle, over the mesh
    for (std::size_t i = 0; i < mesh.points.size(); ++i) {
      gp_XYZ from = mesh.points[i] - o;
      if (s.GetType() != GeomAbs_Sphere) {
        from -= a * from.Dot(a);
      }
      away += from.Dot(mesh.normals[i]);
    }
    out.internal = away < 0.0;
  }

  GProp_GProps mass;
  BRepGProp::SurfaceProperties(face, mass);
  out.area = area_integral(face).value;
  const gp_XYZ c = mass.CentreOfMass().XYZ();
  out.centroid = put(c);
  if (!std::isfinite(out.area) || !std::isfinite(c.Modulus())) {
    throw std::runtime_error("a face could not be measured");
  }
  tight_box(face).Get(out.bbox_min[0], out.bbox_min[1], out.bbox_min[2], out.bbox_max[0],
                      out.bbox_max[1], out.bbox_max[2]);
  return out;
}

FacePartRaw part_of(const LocalFace& f, int ordinal, const IMeshTools_Parameters& params) {
  const Handle(BRepMeshData_Model) model = model_of(f);
  FacePartRaw out{};
  mesh_face(f, ordinal, model, params);
  // The mesh knows its nodes by number: which of them are points of the border?
  std::map<int, std::uint32_t> border;
  std::uint32_t first = 0;
  for (std::size_t e = 0; e < f.edges.size(); ++e) {
    const IMeshData::IEdgeHandle& edge = model->GetEdge(static_cast<int>(e));
    for (int s = 0; s < edge->PCurvesNb(); ++s) {
      const IMeshData::IPCurveHandle& side = edge->GetPCurve(s);
      for (int i = 0; i < side->ParametersNb(); ++i) {
        border.emplace(side->GetIndex(i), first + static_cast<std::uint32_t>(i));
      }
    }
    first += static_cast<std::uint32_t>(f.edges[e].points.size());
  }
  out.border = first;
  const FaceDrawing mesh = draw_face(f.face, ordinal);
  const auto single = [](rust::Vec<float>& to, const gp_XYZ& v) {
    for (int c = 1; c <= 3; ++c) {
      to.push_back(static_cast<float>(v.Coord(c)));
    }
  };
  std::uint32_t inner = first;
  for (std::size_t i = 0; i < mesh.points.size(); ++i) {
    const auto at = border.find(mesh.nodes[i]);
    if (at != border.end()) {
      out.nodes.push_back(at->second);
    } else {
      out.nodes.push_back(inner++);
      single(out.inner, mesh.points[i]);
    }
    single(out.normals, mesh.normals[i]);
  }
  for (const auto& t : mesh.tris) {
    for (std::uint32_t v : t) {
      out.tris.push_back(v);
    }
  }
  out.facts = face_facts(f.face, mesh);
  return out;
}

// ---- the edges -----------------------------------------------------------------------------

bool meets_smoothly(const TopoDS_Edge& edge, const TopoDS_Face& f1, const TopoDS_Face& f2) {
  for (double at : {0.25, 0.5, 0.75}) {
    gp_Vec n1, n2;
    if (!face_normal_on_edge(edge, f1, at, n1) || !face_normal_on_edge(edge, f2, at, n2) ||
        !(n1.Angle(n2) < SMOOTH_ANGLE)) {
      return false;
    }
  }
  return true;
}

// The exact facts of an edge between the faces `on`.
EdgeRaw edge_facts(const DisplayModel& m, int k, const std::vector<std::uint32_t>& on) {
  const TopoDS_Edge edge = TopoDS::Edge(m.edges(k + 1));
  EdgeRaw out{};
  if (BRep_Tool::Degenerated(edge)) {
    out.degenerate = true;
    return out;
  }
  const BRepAdaptor_Curve c(edge);
  const double first = c.FirstParameter(), last = c.LastParameter();
  out.kind = static_cast<std::uint8_t>(c.GetType());
  if (c.GetType() == GeomAbs_Line) {
    out.axis = put(c.Line().Direction().XYZ());
  } else if (c.GetType() == GeomAbs_Circle) {
    const gp_Circ circle = c.Circle();
    out.center = put(circle.Location().XYZ());
    out.axis = put(circle.Axis().Direction().XYZ());
    out.radius = circle.Radius();
    out.full = last - first > 2.0 * M_PI - 1e-9;
  }
  out.first = put(c.Value(first).XYZ());
  out.last = put(c.Value(last).XYZ());
  out.length = GCPnts_AbscissaPoint::Length(c, first, last);
  if (!std::isfinite(out.length)) {
    fail_at("edge", k, "could not be measured");
  }
  out.smooth = on.size() == 2 && meets_smoothly(edge, TopoDS::Face(m.faces(on[0] + 1)),
                                                TopoDS::Face(m.faces(on[1] + 1)));
  return out;
}

// The points of an edge no face knows.
std::vector<gp_Pnt> sampled(const TopoDS_Edge& edge, int ordinal, double deflection) {
  const BRepAdaptor_Curve curve(edge);
  const GCPnts_QuasiUniformDeflection samples(curve, deflection);
  if (!samples.IsDone()) {
    fail_at("edge", ordinal, "could not be sampled");
  }
  std::vector<gp_Pnt> out;
  for (int i = 1; i <= samples.NbPoints(); ++i) {
    out.push_back(samples.Value(i));
  }
  return out;
}

}  // namespace

std::unique_ptr<DisplayModel> new_display_model(const OcctCtx& ctx, std::size_t h,
                                                double deflection) {
  return named_errors([&] {
    if (!std::isfinite(deflection) || deflection <= 0.0) {
      throw std::runtime_error("mesh: linear deflection must be positive and finite");
    }
    auto m = std::make_unique<DisplayModel>();
    m->deflection = deflection;
    m->params = mesh_parameters(deflection, /*parallel=*/true);
    m->params.MinSize = smallest_link(deflection);
    const TopoDS_Shape own = ctx.at(h).Located(TopLoc_Location());
    m->shape = private_operand(own, "the display mesh");
    // The copy keeps the order of the sub-shapes: its ordinals are the shape's.
    TopTools_IndexedMapOfShape faces, edges;
    TopExp::MapShapes(own, TopAbs_FACE, faces);
    TopExp::MapShapes(own, TopAbs_EDGE, edges);
    TopExp::MapShapes(m->shape, TopAbs_FACE, m->faces);
    TopExp::MapShapes(m->shape, TopAbs_EDGE, m->edges);
    if (faces.IsEmpty()) {
      throw std::runtime_error("the shape has no face");
    }
    if (faces.Extent() != m->faces.Extent() || edges.Extent() != m->edges.Extent()) {
      throw std::runtime_error("the copy to mesh lost a face or an edge");
    }
    m->model = new BRepMeshData_Model(m->shape);
    BRepMesh_ShapeVisitor visitor(m->model);
    for (int k = 1; k <= m->faces.Extent(); ++k) {
      const TopoDS_Face face = TopoDS::Face(m->faces(k));
      if (!BRep_Tool::IsGeometric(face)) {
        fail_at("face", k - 1, "could not be meshed");
      }
      for (TopExp_Explorer e(face, TopAbs_EDGE); e.More(); e.Next()) {
        visitor.Visit(TopoDS::Edge(e.Current()));
      }
      visitor.Visit(TopoDS::Face(face.Oriented(TopAbs_FORWARD)));
    }
    BRepMesh_EdgeDiscret().Perform(m->model, m->params, Message_ProgressRange());
    // Joins the ends of the edges around a face, and makes edges finer that cross each other.
    BRepMesh_ModelHealer().Perform(m->model, m->params, Message_ProgressRange());
    BRepMesh_ModelPreProcessor().Perform(m->model, m->params, Message_ProgressRange());
    return m;
  });
}

rust::Vec<std::uint8_t> face_keys(const DisplayModel& m) {
  return named_errors([&] {
    using Key = std::array<std::uint8_t, 32>;
    const std::vector<Key> keys = in_parallel<Key>(m.faces.Extent(), [&](int k) {
      const std::string bytes = bytes_of(local_face(m, k));
      return face_key(rust::Slice<const std::uint8_t>(
          reinterpret_cast<const std::uint8_t*>(bytes.data()), bytes.size()));
    });
    rust::Vec<std::uint8_t> out;
    out.reserve(32 * keys.size());
    for (const Key& key : keys) {
      for (std::uint8_t b : key) {
        out.push_back(b);
      }
    }
    return out;
  });
}

FacePartRaw face_part(const DisplayModel& m, std::uint32_t k) {
  return named_errors([&] {
    const int face = static_cast<int>(k);
    return part_of(local_face(m, face), face, m.params);
  });
}

BodyRaw display_body(const DisplayModel& m) {
  return named_errors([&] {
    BodyRaw out;
    std::map<int, const IMeshData_Edge*> lines;
    for (int i = 0; i < m.model->EdgesNb(); ++i) {
      const IMeshData::IEdgeHandle& edge = m.model->GetEdge(i);
      lines[m.edges.FindIndex(edge->GetEdge()) - 1] = edge.get();
    }
    std::vector<bool> seam(static_cast<std::size_t>(m.edges.Extent()));
    for (int k = 0; k < m.faces.Extent(); ++k) {
      for (double c : put(anchor_of(TopoDS::Face(m.faces(k + 1))))) {
        out.anchors.push_back(c);
      }
      const std::vector<const IMeshData_Edge*> border = border_of(m.model->GetFace(k));
      out.border_counts.push_back(static_cast<std::uint32_t>(border.size()));
      for (const IMeshData_Edge* edge : border) {
        const int at = m.edges.FindIndex(edge->GetEdge()) - 1;
        out.border_edges.push_back(static_cast<std::uint32_t>(at));
        seam[static_cast<std::size_t>(at)] =
            seam[static_cast<std::size_t>(at)] ||
            BRep_Tool::IsClosed(edge->GetEdge(), TopoDS::Face(m.faces(k + 1)));
      }
    }
    TopTools_IndexedDataMapOfShapeListOfShape around;
    TopExp::MapShapesAndAncestors(m.shape, TopAbs_EDGE, TopAbs_FACE, around);
    std::vector<std::vector<std::uint32_t>> on(static_cast<std::size_t>(m.edges.Extent()));
    for (int k = 0; k < m.edges.Extent(); ++k) {
      if (const TopTools_ListOfShape* list = around.Seek(m.edges(k + 1))) {
        for (const TopoDS_Shape& f : *list) {
          on[k].push_back(static_cast<std::uint32_t>(m.faces.FindIndex(f) - 1));
        }
        std::sort(on[k].begin(), on[k].end());
        on[k].erase(std::unique(on[k].begin(), on[k].end()), on[k].end());
      }
    }
    std::vector<EdgeRaw> edges = in_parallel<EdgeRaw>(
        m.edges.Extent(), [&](int k) { return edge_facts(m, k, on[static_cast<std::size_t>(k)]); });
    for (int k = 0; k < m.edges.Extent(); ++k) {
      EdgeRaw& e = edges[static_cast<std::size_t>(k)];
      std::vector<gp_Pnt> points;
      if (const auto line = lines.find(k); line != lines.end()) {
        for (int i = 0; i < line->second->GetCurve()->ParametersNb(); ++i) {
          points.push_back(line->second->GetCurve()->GetPoint(i));
        }
      } else if (!e.degenerate) {
        points = sampled(TopoDS::Edge(m.edges(k + 1)), k, m.deflection);
      }
      e.drawn = !e.degenerate && !(seam[k] && on[k].size() == 1);
      e.points = static_cast<std::uint32_t>(points.size());
      e.faces = static_cast<std::uint32_t>(on[k].size());
      for (const gp_Pnt& p : points) {
        for (int c = 1; c <= 3; ++c) {
          out.edge_points.push_back(static_cast<float>(p.Coord(c)));
        }
      }
      for (std::uint32_t f : on[k]) {
        out.edge_faces.push_back(f);
      }
      out.edges.push_back(e);
    }
    return out;
  });
}

// ---- where a body stands --------------------------------------------------------------------

OwnFrameRaw own_frame(const OcctCtx& ctx, std::size_t h) {
  return named_errors([&] {
    const TopoDS_Shape& shape = ctx.at(h);
    if (shape.IsNull()) {
      throw std::runtime_error("the shape is null");
    }
    // Not the box of a mesh an export left on the shape.
    Bnd_Box box;
    BRepBndLib::Add(shape.Located(TopLoc_Location()), box, /*useTriangulation=*/Standard_False);
    if (box.IsVoid()) {
      throw std::runtime_error("the shape has no surface");
    }
    OwnFrameRaw out{};
    out.diagonal = std::sqrt(box.SquareExtent());
    if (!std::isfinite(out.diagonal)) {
      throw std::runtime_error("the shape has no end");
    }
    const gp_Trsf root = shape.Location().Transformation();
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 4; ++c) {
        out.pose[static_cast<std::size_t>(4 * r + c)] = root.Value(r + 1, c + 1);
      }
    }
    return out;
  });
}

rust::Vec<double> turned_face_boxes(const OcctCtx& ctx, std::size_t h,
                                    const std::array<double, 9>& rot) {
  return named_errors([&] {
    gp_Trsf turn;
    turn.SetValues(rot[0], rot[1], rot[2], 0.0, rot[3], rot[4], rot[5], 0.0, rot[6], rot[7],
                   rot[8], 0.0);
    TopTools_IndexedMapOfShape faces;
    TopExp::MapShapes(ctx.at(h).Located(TopLoc_Location()), TopAbs_FACE, faces);
    using Box = std::array<double, 6>;
    const std::vector<Box> boxes = in_parallel<Box>(faces.Extent(), [&](int k) {
      Box b;
      tight_box(faces(k + 1).Moved(TopLoc_Location(turn)))
          .Get(b[0], b[1], b[2], b[3], b[4], b[5]);
      return b;
    });
    rust::Vec<double> out;
    out.reserve(6 * boxes.size());
    for (const Box& b : boxes) {
      for (double v : b) {
        out.push_back(v);
      }
    }
    return out;
  });
}

}  // namespace datum_occt
