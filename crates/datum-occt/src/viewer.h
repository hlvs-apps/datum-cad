// What the viewer asks of the kernel: a mesh that knows its faces, exact distances between
// sub-shapes, exact points of them, and pictures. Declared for the bridge in `viewer.rs`; defined
// in `viewer_mesh.cpp`, `viewer_closest.cpp`, `viewer_point.cpp` and `viewer_render.cpp`, apart
// from the modelling operations in `shim.cpp`.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "src/shim.h"

#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS_Edge.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#if defined(__linux__) || defined(__FreeBSD__)
// OCCT's OpenGL driver is GLX here: a render needs an X display.
#define DATUM_RENDER_XW 1
#endif

namespace datum_occt {

// Defined by the bridge (`viewer.rs`).
struct MeshRaw;
struct OwnFrameRaw;
struct SubShapeRaw;
struct ClosestRaw;
struct PointRuleRaw;
struct PointRaw;
struct RenderViewRaw;

// A shape's OWN FRAME is the one of its geometry, without the shape's location. `own_frame` tells
// the location and the diagonal of the box there, `display_mesh` gives the mesh there, and
// `turned_face_boxes` the box of every face of the shape turned by `rot` (row-major) in it.
OwnFrameRaw own_frame(const OcctCtx& ctx, std::size_t h);
MeshRaw display_mesh(const OcctCtx& ctx, std::size_t h, double deflection);
rust::Vec<double> turned_face_boxes(const OcctCtx& ctx, std::size_t h,
                                    const std::array<double, 9>& rot);
ClosestRaw closest_points(const OcctCtx& ctx, const SubShapeRaw& a, const SubShapeRaw& b);
PointRaw point_on(const OcctCtx& ctx, const SubShapeRaw& on, const PointRuleRaw& rule,
                  const std::array<double, 3>& near);

// The meshes pictures are drawn from, kept while the same shapes are drawn again from other
// sides: a big machine takes many seconds to mesh and a moment to draw. A handle never names
// another shape, and nothing changes an arena shape, so a kept mesh stays right.
struct PictureMeshes;
// `picture_deflection` says how finely a view needs its shapes, `picture_mesh` makes one
// shape's mesh unless it is kept (several threads may), `render_ids` draws the meshes.
std::unique_ptr<PictureMeshes> new_picture_meshes();
double picture_deflection(const OcctCtx& ctx, rust::Slice<const std::size_t> handles,
                          const RenderViewRaw& view, std::size_t w, std::size_t hgt);
void picture_mesh(const OcctCtx& ctx, const PictureMeshes& meshes, std::size_t h,
                  double deflection);
rust::Vec<std::uint8_t> render_ids(const OcctCtx& ctx, const PictureMeshes& meshes,
                                   rust::Slice<const std::size_t> handles,
                                   rust::Slice<const std::uint8_t> colors,
                                   rust::Slice<const std::uint32_t> color_counts,
                                   const RenderViewRaw& view, double deflection, std::size_t w,
                                   std::size_t hgt, rust::Str display);

// A shape's triangles and edge polylines by ordinal (`TopExp::MapShapes` order, from 0).
struct Tessellation {
  TopTools_IndexedMapOfShape faces;  // of the shape itself, not of the copy that was meshed
  TopTools_IndexedMapOfShape edges;
  std::vector<gp_XYZ> points;
  std::vector<gp_XYZ> normals;  // unit, out of the material
  std::vector<std::array<std::uint32_t, 3>> tris;  // counter-clockwise seen from outside
  // The vertices and triangles of face `k` are [first[k], first[k + 1]).
  std::vector<std::uint32_t> first_point;
  std::vector<std::uint32_t> first_tri;
  // Per edge: its polyline (none for a seam or a degenerate edge) and the faces it bounds.
  std::vector<std::vector<gp_XYZ>> edge_points;
  std::vector<std::vector<std::uint32_t>> edge_faces;
};

// What `s` names: a whole shape, one of its faces or edges by ordinal, or a point as a vertex.
TopoDS_Shape sub_shape(const OcctCtx& ctx, const SubShapeRaw& s);

// Mesh `shape` to `deflection` mm. A private copy is meshed, so what an export writes later
// never depends on what was displayed before. A face that does not mesh throws.
void tessellate(const TopoDS_Shape& shape, double deflection, Tessellation& out);

struct PictureMeshes {
  struct Kept {
    std::shared_ptr<const Tessellation> mesh;
    std::uint64_t used = 0;  // the picture it was last drawn in
  };
  mutable std::mutex lock;
  mutable std::map<std::pair<std::size_t, double>, Kept> kept;  // by handle and deflection
  mutable std::uint64_t pictures = 0;
};

// ---- defined in shim.cpp ---------------------------------------------------------------

struct BoundaryIndex;

double mesh_for_export(const TopoDS_Shape& shape, double deflection, bool parallel = false);
TopoDS_Shape private_operand(const TopoDS_Shape& s, const char* what);
bool face_normal_on_edge(const TopoDS_Edge& edge, const TopoDS_Face& face, double frac,
                         gp_Vec& normal);
bool sound_atom_box(const TopoDS_Shape& x, int kind, std::array<double, 6>& r);
double box_distance(const std::array<double, 6>& a, const std::array<double, 6>& b);
void collect_piece_probes(const TopoDS_Shape& s, std::vector<gp_Pnt>& probes);
bool holds_inside(const TopoDS_Shape& outer, const TopoDS_Shape& inner,
                  const BoundaryIndex* outer_index);
std::string kernel_error(const char* op);

}  // namespace datum_occt
