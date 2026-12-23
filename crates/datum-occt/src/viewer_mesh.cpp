// `display_mesh`: a shape as triangles that know their face, with the exact facts of every
// face and edge (`datum_core::geom::display::DisplayMesh`).

#include "src/measure.h"
#include "src/viewer.h"

#include "datum-occt/src/viewer.rs.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <stdexcept>

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepGProp.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GCPnts_AbscissaPoint.hxx>
#include <GCPnts_QuasiUniformDeflection.hxx>
#include <GProp_GProps.hxx>
#include <OSD_Parallel.hxx>
#include <Poly_Polygon3D.hxx>
#include <Poly_PolygonOnTriangulation.hxx>
#include <Poly_Triangulation.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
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

[[noreturn]] void fail_at(const char* what, int ordinal, const char* why) {
  char msg[160];
  std::snprintf(msg, sizeof msg, "%s %d %s", what, ordinal, why);
  throw std::runtime_error(msg);
}

// The unit normal of the surface at (u, v) on the side out of the material (`reversed`: the
// face uses its surface the other way round); false where the surface has none (the apex of
// a cone, a collapsed side of a spline patch).
bool outward_normal(const BRepAdaptor_Surface& s, const gp_Pnt2d& uv, bool reversed,
                    gp_XYZ& out) {
  gp_XYZ n;
  if (s.GetType() == GeomAbs_Sphere) {
    // Also at the poles, where the parametrization collapses.
    const gp_Sphere sphere = s.Sphere();
    n = s.Value(uv.X(), uv.Y()).XYZ() - sphere.Location().XYZ();
    if (!sphere.Position().Direct()) {
      n.Reverse();
    }
  } else {
    gp_Pnt p;
    gp_Vec du, dv;
    s.D1(uv.X(), uv.Y(), p, du, dv);
    const double lu = du.Magnitude(), lv = dv.Magnitude();
    if (!(lu > 1e-9) || !(lv > 1e-9)) {
      return false;
    }
    n = du.Divided(lu).Crossed(dv.Divided(lv)).XYZ();
  }
  const double len = n.Modulus();
  if (!(len > 1e-9)) {
    return false;
  }
  out = n / (reversed ? -len : len);
  return true;
}

// Append the triangles of `face`. Vertices on a point without a surface normal are repeated
// per triangle, each with its triangle's normal.
void append_face(const TopoDS_Face& face, int ordinal, Tessellation& out) {
  TopLoc_Location loc;
  const Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);
  if (tri.IsNull() || tri->NbTriangles() == 0) {
    fail_at("face", ordinal, "could not be meshed");
  }
  const gp_Trsf& trsf = loc.Transformation();
  const bool reversed = face.Orientation() == TopAbs_REVERSED;
  const BRepAdaptor_Surface surface(face, Standard_False);
  const std::size_t tris_before = out.tris.size();

  const std::uint32_t NONE = 0xFFFFFFFFu;
  std::vector<gp_XYZ> nodes(static_cast<std::size_t>(tri->NbNodes()) + 1);
  std::vector<std::uint32_t> vertex(nodes.size(), NONE);
  for (int i = 1; i <= tri->NbNodes(); ++i) {
    nodes[i] = tri->Node(i).Transformed(trsf).XYZ();
    gp_XYZ n;
    if (tri->HasUVNodes() && outward_normal(surface, tri->UVNode(i), reversed, n)) {
      vertex[i] = static_cast<std::uint32_t>(out.points.size());
      out.points.push_back(nodes[i]);
      out.normals.push_back(n);
    }
  }
  for (int i = 1; i <= tri->NbTriangles(); ++i) {
    int n[3];
    tri->Triangle(i).Get(n[0], n[1], n[2]);
    if (reversed) {
      std::swap(n[1], n[2]);
    }
    const gp_XYZ ab = nodes[n[1]] - nodes[n[0]], ac = nodes[n[2]] - nodes[n[0]];
    const gp_XYZ cross = ab.Crossed(ac);
    const double longest =
        std::max({ab.Modulus(), ac.Modulus(), (nodes[n[2]] - nodes[n[1]]).Modulus()});
    if (!(cross.Modulus() > 1e-12 * longest)) {
      continue;  // collapsed (several nodes on a sphere's pole): nothing to draw
    }
    std::array<std::uint32_t, 3> v;
    for (int k = 0; k < 3; ++k) {
      v[k] = vertex[n[k]];
      if (v[k] == NONE) {
        v[k] = static_cast<std::uint32_t>(out.points.size());
        out.points.push_back(nodes[n[k]]);
        out.normals.push_back(cross.Normalized());
      }
    }
    out.tris.push_back(v);
  }
  if (out.tris.size() == tris_before) {
    fail_at("face", ordinal, "has only collapsed triangles");
  }
}

// The polyline of `edge`: the nodes of the face meshes it bounds, so it never leaves them. An
// edge of no face is sampled on its curve.
std::vector<gp_XYZ> edge_polyline(const TopoDS_Edge& edge, int ordinal,
                                  const std::vector<std::uint32_t>& on,
                                  const TopTools_IndexedMapOfShape& faces, double deflection) {
  std::vector<gp_XYZ> out;
  for (std::uint32_t f : on) {
    TopLoc_Location loc;
    const Handle(Poly_Triangulation) tri =
        BRep_Tool::Triangulation(TopoDS::Face(faces(static_cast<int>(f) + 1)), loc);
    const Handle(Poly_PolygonOnTriangulation) line =
        BRep_Tool::PolygonOnTriangulation(edge, tri, loc);
    if (!line.IsNull()) {
      for (int i = 1; i <= line->NbNodes(); ++i) {
        out.push_back(tri->Node(line->Node(i)).Transformed(loc.Transformation()).XYZ());
      }
      return out;
    }
  }
  if (!on.empty()) {
    fail_at("edge", ordinal, "has no line on the mesh of its faces");
  }
  const BRepAdaptor_Curve curve(edge);
  const GCPnts_QuasiUniformDeflection samples(curve, deflection);
  if (!samples.IsDone()) {
    fail_at("edge", ordinal, "could not be sampled");
  }
  for (int i = 1; i <= samples.NbPoints(); ++i) {
    out.push_back(samples.Value(i).XYZ());
  }
  return out;
}

std::array<double, 3> put(const gp_XYZ& v) { return {v.X(), v.Y(), v.Z()}; }

// The smallest box of `face` as it stands, without its tolerance and whatever mesh it has.
Bnd_Box tight_box(const TopoDS_Shape& face, int ordinal) {
  Bnd_Box box;
  BRepBndLib::AddOptimal(face, box, /*useTriangulation=*/Standard_False,
                         /*useShapeTolerance=*/Standard_False);
  if (box.IsVoid()) {
    fail_at("face", ordinal, "could not be measured");
  }
  return box;
}

// The exact facts of face `k`. `t` has its mesh: which side of a round wall the material is
// on is read from the normals there.
FaceRaw face_facts(const Tessellation& t, int k) {
  const TopoDS_Face face = TopoDS::Face(t.faces(k + 1));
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
    for (std::uint32_t i = t.first_point[k]; i < t.first_point[k + 1]; ++i) {
      gp_XYZ from = t.points[i] - o;
      if (s.GetType() != GeomAbs_Sphere) {
        from -= a * from.Dot(a);
      }
      away += from.Dot(t.normals[i]);
    }
    out.internal = away < 0.0;
  }

  GProp_GProps mass;
  BRepGProp::SurfaceProperties(face, mass);
  out.area = area_integral(face).value;
  const gp_XYZ c = mass.CentreOfMass().XYZ();
  out.centroid = put(c);
  if (!std::isfinite(out.area) || !std::isfinite(c.Modulus())) {
    fail_at("face", k, "could not be measured");
  }
  tight_box(face, k).Get(out.bbox_min[0], out.bbox_min[1], out.bbox_min[2], out.bbox_max[0], out.bbox_max[1],
          out.bbox_max[2]);
  return out;
}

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

EdgeRaw edge_facts(const Tessellation& t, int k) {
  const TopoDS_Edge edge = TopoDS::Edge(t.edges(k + 1));
  EdgeRaw out{};
  out.points = static_cast<std::uint32_t>(t.edge_points[k].size());
  out.faces = static_cast<std::uint32_t>(t.edge_faces[k].size());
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
  const std::vector<std::uint32_t>& on = t.edge_faces[k];
  out.smooth = on.size() == 2 && meets_smoothly(edge, TopoDS::Face(t.faces(on[0] + 1)),
                                                TopoDS::Face(t.faces(on[1] + 1)));
  return out;
}

// `out[k] = facts(k)` for `k` in `0 .. n` on OCCT's threads. The facts only read the shape.
template <typename T, typename Facts>
std::vector<T> in_parallel(int n, const Facts& facts) {
  std::vector<T> out(static_cast<std::size_t>(n));
  // The failure reported is that of the first one, whichever thread met its own first.
  std::mutex lock;
  std::pair<int, std::string> failure{n, std::string()};
  OSD_Parallel::For(0, n, [&](int k) {
    try {
      out[static_cast<std::size_t>(k)] = facts(k);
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

}  // namespace

void tessellate(const TopoDS_Shape& shape, double deflection, Tessellation& out) {
  if (shape.IsNull()) {
    throw std::runtime_error("the shape is null");
  }
  TopExp::MapShapes(shape, TopAbs_FACE, out.faces);
  TopExp::MapShapes(shape, TopAbs_EDGE, out.edges);
  if (out.faces.IsEmpty()) {
    throw std::runtime_error("the shape has no face");
  }
  const TopoDS_Shape copy = private_operand(shape, "the display mesh");
  mesh_for_export(copy, deflection, /*parallel=*/true);
  // The copy keeps the order of the sub-shapes: its ordinals are the shape's.
  TopTools_IndexedMapOfShape faces, edges;
  TopExp::MapShapes(copy, TopAbs_FACE, faces);
  TopExp::MapShapes(copy, TopAbs_EDGE, edges);
  if (faces.Extent() != out.faces.Extent() || edges.Extent() != out.edges.Extent()) {
    throw std::runtime_error("the copy to mesh lost a face or an edge");
  }
  for (int i = 1; i <= faces.Extent(); ++i) {
    out.first_point.push_back(static_cast<std::uint32_t>(out.points.size()));
    out.first_tri.push_back(static_cast<std::uint32_t>(out.tris.size()));
    append_face(TopoDS::Face(faces(i)), i - 1, out);
  }
  out.first_point.push_back(static_cast<std::uint32_t>(out.points.size()));
  out.first_tri.push_back(static_cast<std::uint32_t>(out.tris.size()));

  TopTools_IndexedDataMapOfShapeListOfShape around;
  TopExp::MapShapesAndAncestors(copy, TopAbs_EDGE, TopAbs_FACE, around);
  for (int i = 1; i <= edges.Extent(); ++i) {
    const TopoDS_Edge edge = TopoDS::Edge(edges(i));
    std::vector<std::uint32_t> on;
    bool seam = false;
    if (const TopTools_ListOfShape* list = around.Seek(edge)) {
      for (const TopoDS_Shape& f : *list) {
        on.push_back(static_cast<std::uint32_t>(faces.FindIndex(f) - 1));
        seam = seam || BRep_Tool::IsClosed(edge, TopoDS::Face(f));
      }
      std::sort(on.begin(), on.end());
      on.erase(std::unique(on.begin(), on.end()), on.end());
    }
    seam = seam && on.size() == 1;
    out.edge_points.push_back(BRep_Tool::Degenerated(edge) || seam
                                  ? std::vector<gp_XYZ>()
                                  : edge_polyline(edge, i - 1, on, faces, deflection));
    out.edge_faces.push_back(std::move(on));
  }
}

OwnFrameRaw own_frame(const OcctCtx& ctx, std::size_t h) {
  try {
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
    const gp_Trsf root = shape.Location().Transformation();
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 4; ++c) {
        out.pose[static_cast<std::size_t>(4 * r + c)] = root.Value(r + 1, c + 1);
      }
    }
    return out;
  } catch (...) {
    throw std::runtime_error(std::string("display_mesh: ") + kernel_error("display_mesh"));
  }
}

rust::Vec<double> turned_face_boxes(const OcctCtx& ctx, std::size_t h,
                                    const std::array<double, 9>& rot) {
  try {
    gp_Trsf turn;
    turn.SetValues(rot[0], rot[1], rot[2], 0.0, rot[3], rot[4], rot[5], 0.0, rot[6], rot[7],
                   rot[8], 0.0);
    TopTools_IndexedMapOfShape faces;
    TopExp::MapShapes(ctx.at(h).Located(TopLoc_Location()), TopAbs_FACE, faces);
    using Box = std::array<double, 6>;
    const std::vector<Box> boxes = in_parallel<Box>(faces.Extent(), [&](int k) {
      Box b;
      tight_box(faces(k + 1).Moved(TopLoc_Location(turn)), k)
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
  } catch (...) {
    throw std::runtime_error(std::string("display_mesh: ") + kernel_error("display_mesh"));
  }
}

MeshRaw display_mesh(const OcctCtx& ctx, std::size_t h, double deflection) {
  try {
    Tessellation t;
    tessellate(ctx.at(h).Located(TopLoc_Location()), deflection, t);
    MeshRaw out;
    auto put_all = [](rust::Vec<float>& to, const std::vector<gp_XYZ>& from) {
      to.reserve(to.size() + 3 * from.size());
      for (const gp_XYZ& p : from) {
        to.push_back(static_cast<float>(p.X()));
        to.push_back(static_cast<float>(p.Y()));
        to.push_back(static_cast<float>(p.Z()));
      }
    };
    put_all(out.positions, t.points);
    put_all(out.normals, t.normals);
    const std::vector<FaceRaw> faces =
        in_parallel<FaceRaw>(t.faces.Extent(), [&](int k) { return face_facts(t, k); });
    const std::vector<EdgeRaw> edges =
        in_parallel<EdgeRaw>(t.edges.Extent(), [&](int k) { return edge_facts(t, k); });
    for (int k = 0; k < t.faces.Extent(); ++k) {
      for (std::uint32_t i = t.first_tri[k]; i < t.first_tri[k + 1]; ++i) {
        for (std::uint32_t v : t.tris[i]) {
          out.tris.push_back(v);
        }
        out.tri_face.push_back(static_cast<std::uint32_t>(k));
      }
      out.faces.push_back(faces[k]);
    }
    for (int k = 0; k < t.edges.Extent(); ++k) {
      out.edges.push_back(edges[k]);
      put_all(out.edge_points, t.edge_points[k]);
      for (std::uint32_t f : t.edge_faces[k]) {
        out.edge_faces.push_back(f);
      }
    }
    return out;
  } catch (...) {
    throw std::runtime_error(std::string("display_mesh: ") + kernel_error("display_mesh"));
  }
}

}  // namespace datum_occt
