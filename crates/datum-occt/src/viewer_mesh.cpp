// `draw_face`: the triangles of one meshed face with the normals of its exact surface.

#include "src/viewer.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>

#include <BRepAdaptor_Surface.hxx>
#include <BRep_Tool.hxx>
#include <Poly_Triangulation.hxx>
#include <gp_Sphere.hxx>

namespace datum_occt {

void fail_at(const char* what, int ordinal, const char* why) {
  char msg[160];
  std::snprintf(msg, sizeof msg, "%s %d %s", what, ordinal, why);
  throw std::runtime_error(msg);
}

namespace {

// A side of a surface is collapsed where it is shorter than this part of the other one. A display
// mesh has its parameters on a grid of at least 2^-31 of what the face takes up of them
// (`viewer_faces.cpp`, `local_face`), so its points at the tip of a cone lie that far off the tip.
const double COLLAPSED = 1e-7;

// The unit normal of the surface at (u, v) on the side out of the material (`reversed`: the
// face uses its surface the other way round); false where the surface has none (the apex of
// a cone, a collapsed side of a spline patch). `reach`: how much of each parameter the face takes up.
bool outward_normal(const BRepAdaptor_Surface& s, const gp_Pnt2d& uv, const gp_XY& reach,
                    bool reversed,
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
    // How long the face would be along each parameter with the surface as it is here. Where a side
    // is collapsed that is nothing, but for the rounding of the point's parameters.
    const double along_u = lu * reach.X(), along_v = lv * reach.Y();
    if (!(lu > 1e-9) || !(lv > 1e-9) || !(along_u > COLLAPSED * along_v) ||
        !(along_v > COLLAPSED * along_u)) {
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

}  // namespace

// Vertices on a point without a surface normal are repeated per triangle, each with its
// triangle's normal.
FaceDrawing draw_face(const TopoDS_Face& face, int ordinal) {
  TopLoc_Location loc;
  const Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);
  if (tri.IsNull() || tri->NbTriangles() == 0) {
    fail_at("face", ordinal, "could not be meshed");
  }
  FaceDrawing out;
  const gp_Trsf& trsf = loc.Transformation();
  const bool reversed = face.Orientation() == TopAbs_REVERSED;
  const BRepAdaptor_Surface surface(face, Standard_False);

  const std::uint32_t NONE = 0xFFFFFFFFu;
  std::vector<gp_XYZ> nodes(static_cast<std::size_t>(tri->NbNodes()) + 1);
  std::vector<std::uint32_t> vertex(nodes.size(), NONE);
  const auto add = [&](int node, const gp_XYZ& normal) {
    out.nodes.push_back(node);
    out.points.push_back(nodes[node]);
    out.normals.push_back(normal);
    return static_cast<std::uint32_t>(out.points.size() - 1);
  };
  gp_XY least(RealLast(), RealLast()), most(RealFirst(), RealFirst());
  for (int i = 1; tri->HasUVNodes() && i <= tri->NbNodes(); ++i) {
    const gp_Pnt2d uv = tri->UVNode(i);
    least.SetCoord(std::min(least.X(), uv.X()), std::min(least.Y(), uv.Y()));
    most.SetCoord(std::max(most.X(), uv.X()), std::max(most.Y(), uv.Y()));
  }
  const gp_XY reach = most - least;
  for (int i = 1; i <= tri->NbNodes(); ++i) {
    nodes[i] = tri->Node(i).Transformed(trsf).XYZ();
    gp_XYZ n;
    if (tri->HasUVNodes() && outward_normal(surface, tri->UVNode(i), reach, reversed, n)) {
      vertex[i] = add(i, n);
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
      v[k] = vertex[n[k]] == NONE ? add(n[k], cross.Normalized()) : vertex[n[k]];
    }
    out.tris.push_back(v);
  }
  if (out.tris.empty()) {
    fail_at("face", ordinal, "has only collapsed triangles");
  }
  return out;
}

}  // namespace datum_occt
