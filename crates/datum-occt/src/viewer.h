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

#include <IMeshData_Model.hxx>
#include <IMeshTools_Parameters.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#if defined(__linux__) || defined(__FreeBSD__)
// OCCT's OpenGL driver is GLX here: a render needs an X display.
#define DATUM_RENDER_XW 1
#endif

namespace datum_occt {

// Defined by the bridge (`viewer.rs`).
struct BodyRaw;
struct FacePartRaw;
struct OwnFrameRaw;
struct SubShapeRaw;
struct ClosestRaw;
struct PointRuleRaw;
struct PointRaw;
struct RenderViewRaw;

// A shape's OWN FRAME is the one of its geometry, without the shape's location. `own_frame` tells
// the location and the diagonal of the box there, and `turned_face_boxes` the box of every face of
// the shape turned by `rot` (row-major) in it.
OwnFrameRaw own_frame(const OcctCtx& ctx, std::size_t h);
rust::Vec<double> turned_face_boxes(const OcctCtx& ctx, std::size_t h,
                                    const std::array<double, 9>& rot);

// A body in its own frame on the way to its display mesh, made face by face (`viewer_faces.cpp`).
struct DisplayModel {
  double deflection = 0.0;
  IMeshTools_Parameters params;
  TopoDS_Shape shape;  // a private copy: the mesher writes to what it is given
  TopTools_IndexedMapOfShape faces;
  TopTools_IndexedMapOfShape edges;
  Handle(IMeshData_Model) model;  // its face `k` is `faces(k + 1)`
};
// The body with its edges discretised.
std::unique_ptr<DisplayModel> new_display_model(const OcctCtx& ctx, std::size_t h,
                                                double deflection);
// 32 bytes per face: two faces with the same key have the same part.
rust::Vec<std::uint8_t> face_keys(const DisplayModel& m);
// The mesh and the facts of face `k`, from its anchor. It only reads the model.
FacePartRaw face_part(const DisplayModel& m, std::uint32_t k);
// What else the mesh of the body needs: the edges, and where its faces are anchored.
BodyRaw display_body(const DisplayModel& m);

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

// The triangles of one meshed face, without those that have no area.
struct FaceDrawing {
  std::vector<int> nodes;  // by vertex: which node of the face's triangulation it is
  std::vector<gp_XYZ> points;
  std::vector<gp_XYZ> normals;  // unit, out of the material
  std::vector<std::array<std::uint32_t, 3>> tris;  // counter-clockwise seen from outside
};
FaceDrawing draw_face(const TopoDS_Face& face, int ordinal);
[[noreturn]] void fail_at(const char* what, int ordinal, const char* why);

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

IMeshTools_Parameters mesh_parameters(double deflection, bool parallel);
double face_mesh_deviation(const TopoDS_Face& face, double limit, bool split_any = false);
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
