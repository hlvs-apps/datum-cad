// C++ shim exposing a minimal, exception-safe OpenCascade surface to Rust via cxx.
//
// An `OcctCtx` owns an arena of `TopoDS_Shape`s; Rust names results by their
// `size_t` index, so no kernel pointer crosses the FFI. Every method validates
// its inputs and translates OCCT's `Standard_Failure` into a `std::runtime_error`
// (which cxx converts into a Rust `Err`), so an OCCT failure can never abort the
// process or cross the boundary as undefined behavior.
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <utility>
#include <vector>

#include "rust/cxx.h"
#include "src/measure.h"
#include "src/overlap.h"
#include "src/rays.h"

#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Trsf.hxx>

namespace datum_occt {

// The shared `ImportResult` struct (handle + content hash) is DEFINED by the cxx
// bridge (lib.rs.h); forward-declare it here so the free-function import readers can
// be DECLARED returning it by value (a declaration needs only the incomplete type;
// the complete definition is included where they are defined / called).
struct ImportResult;
struct MateResult;
struct FaceIndex;  // a shape's face map, in shim.cpp

// Where the faces of one arena shape come from, recorded by the operation that built it
// while its OCCT builder is alive (the builder holds the history, and dies with the call).
// Operands are arena handles: an operand is always older than its result, so it is live as
// long as the result is. A face is named by its position in the shape's face map
// (TopExp::MapShapes(FACE)). Recording reads what the operation computed; it never changes a
// shape.
struct FaceHist {
  enum Kind : std::uint8_t {
    Unknown = 0,  // no history (an import, a read-back shape, a failed recording)
    New = 1,      // every face was made by the operation
    Same = 2,     // the faces of `of`, in its order (a move, a mirror)
    Shared = 3,   // every face IS a face of an operand (a compound); which one is looked up
                  // when asked, so grouping shapes stays free
    Table = 4,    // per face, the operand face it was taken over from, or made here
    Piece = 5,    // every face IS a face of `of`, a compound this was taken out of; looked up
                  // when asked
  };
  struct Sources {
    std::vector<std::size_t> operands;
    // Table: per face 0 (made here) or 1 + the position of its source among the faces of
    // all operands, one operand after the other; `starts[i]` is operand i's first position.
    std::vector<std::uint32_t> starts;
    std::vector<std::uint32_t> faces;
  };
  Kind kind = Unknown;
  std::size_t of = 0;
  std::unique_ptr<Sources> sources;
  // This shape's own face map, kept once a piece of it was looked up: a compound may have
  // thousands of pieces, and each has only a few of its faces.
  mutable std::shared_ptr<const FaceIndex> index;

  static FaceHist made() {
    FaceHist h;
    h.kind = New;
    return h;
  }
  static FaceHist same(std::size_t operand) {
    FaceHist h;
    h.kind = Same;
    h.of = operand;
    return h;
  }
  static FaceHist piece(std::size_t whole) {
    FaceHist h;
    h.kind = Piece;
    h.of = whole;
    return h;
  }
  static FaceHist shared(std::vector<std::size_t> operands) {
    FaceHist h;
    h.kind = Shared;
    h.sources = std::make_unique<Sources>();
    h.sources->operands = std::move(operands);
    return h;
  }
};

// Shapes MOVED out of one context's arena (`OcctCtx::arena_export`) into another's
// (`OcctCtx::arena_import`): how a parallel lowering's worker hands the shapes it built
// to the context that lowers the design. The bundle owns its shapes exclusively — the
// exporting arena no longer holds them — so it may cross threads.
struct ShapeBundle {
  std::vector<TopoDS_Shape> shapes;
  // `OcctCtx::hists` of those shapes, an operand named by its position in `shapes`.
  std::vector<FaceHist> hists;
};

// What `common_volume`'s booleans learn about their operands that depends on the operand alone
// — whether a solid is inverted, an operand's volume — kept per exact shape for as long as no
// operand can change: one batch of `pair_query` calls (made by the batch, shared by its
// threads: internally locked), one `exact_pairs` batch, one `common_volume` call. A batch's
// facts hold only the shapes its queries share; what one query makes for itself (a placed
// operand, a mesh's solids) has the call's own. Defined in shim.cpp (`SolidFacts::Impl`, with
// the exactness argument).
struct SolidFacts {
  SolidFacts();
  ~SolidFacts();
  SolidFacts(const SolidFacts&) = delete;
  SolidFacts& operator=(const SolidFacts&) = delete;
  struct Impl;
  std::unique_ptr<Impl> impl;
};
std::unique_ptr<SolidFacts> new_solid_facts();

struct BBoxResult;
struct CentroidResult;
struct PairAnswerRaw;

// A checked boolean's result (`shim.cpp`).
struct CheckedBoolean;

// The shares of a shape's faces in its volume, in the order of its face map (`FaceIndex`), and the
// volume they give together. A share is computed from its face alone, so a boolean's result has
// those of the faces it took over from its operands.
struct ShapeShares {
  std::vector<FaceShare> faces;
  Integral volume;
  bool upright = false;  // each solid of the shape has a positive one, beyond doubt
};

struct OcctCtx {
  // The shape arena. A handle is `(generation << 32) | slot`: `slot` indexes `shapes`,
  // and `generation` must equal `gens[slot]` (see `push` / `at` / `arena_truncate`).
  // Before the first truncate every generation is 0, so a handle IS the slot index.
  std::vector<TopoDS_Shape> shapes;
  // Per-slot generation: the `epoch` current when the slot was filled.
  std::vector<std::uint32_t> gens;
  // Per-slot volume once measured (NaN: not yet), behind `volumes_lock` (the batches measure
  // from several threads). A boolean needs its operands' volumes and measures its own, and its
  // caller asks for both again.
  mutable std::vector<Integral> volumes;
  mutable std::mutex volumes_lock;
  // Per-slot shares of the faces in that volume (null: not needed yet), behind the same lock.
  mutable std::vector<std::shared_ptr<const ShapeShares>> shares;
  // Per-slot handle of the shape this one is a rigid copy of, and the move that took it here:
  // their volumes are the same but for rounding, which is all a bound needs (`bound_volume`,
  // `shares_of`).
  struct MovedFrom {
    std::size_t shape;
    gp_Trsf by;
  };
  std::vector<MovedFrom> moved_from;
  std::size_t push_moved(const TopoDS_Shape& s, std::size_t from, const gp_Trsf& by,
                         FaceHist hist = FaceHist());
  // Whether the shape that slot `slot` was moved from is still there.
  bool origin_lives(std::size_t slot) const;
  Integral bound_volume(std::size_t h) const;
  Integral measured_volume(std::size_t h) const;
  // The shares of `h`, computed if need be, or as they are known (null when they are not).
  std::shared_ptr<const ShapeShares> shares_of(std::size_t h) const;
  std::shared_ptr<const ShapeShares> known_shares(std::size_t h) const;
  // Per-slot face history, released with the slot.
  std::vector<FaceHist> hists;
  // Advances once per (non-empty) `arena_truncate`; new slots are stamped with it.
  std::uint32_t epoch = 0;

  // Append `s` to the arena and return its (generation-tagged) handle. Without `hist` the
  // shape's faces have no known history.
  std::size_t push(const TopoDS_Shape& s, FaceHist hist = FaceHist());
  // The same for a checked boolean, whose volume and face history are known.
  std::size_t push(CheckedBoolean b);
  // The face history of `h`: the kind (`FaceHist::Kind`; a `Shared` or `Piece` one is looked
  // up here and told as a `Table`), its operands and, for a `Table`, two numbers per face: the
  // operand's position and the face's position in that operand, or 0xFFFFFFFF twice for a face
  // made by the operation.
  std::uint8_t face_history(std::size_t h, rust::Vec<std::size_t>& operands,
                            rust::Vec<std::uint32_t>& faces) const;
  // The number of faces of `h` (the size of its face map).
  std::size_t face_total(std::size_t h) const;

  // Arena mark / truncate (P3 — bounded memory in long sampling loops). A MARK is the
  // pair (`arena_len()`, `arena_epoch()`). `arena_truncate(len, epoch)` releases every
  // shape created after that mark (their B-rep memory is freed) and advances the epoch,
  // so every handle to a released shape is STALE: `at` refuses it with an error, even
  // after its slot is reused. Handles created before the mark stay valid. A stale mark
  // (an earlier truncate already released part of the prefix it names) throws.
  std::size_t arena_len() const;
  std::uint64_t arena_epoch() const;
  // Whether a mark (len, epoch) taken earlier still names live shapes: no truncate has
  // released part of the arena below it since (the same rule `arena_truncate` refuses a
  // stale mark by).
  bool arena_mark_live(std::size_t len, std::uint64_t mark_epoch) const;
  void arena_truncate(std::size_t len, std::uint64_t epoch);

  // Geometry memo (P2 — reuse structurally identical unplaced geometry). Kept shapes live
  // in `memo_shapes`, OUTSIDE the truncatable arena: `arena_truncate` never releases one,
  // so a memo slot can never go stale. `memo_keep(h)` stores a PRISTINE deep copy of
  // `at(h)` (geometry copied, no mesh) and returns its slot; `memo_instance(slot)` pushes
  // a FRESH deep copy of the kept shape into the arena and returns its handle, so two
  // instances never share kernel topology (exactly like two independent builds).
  std::vector<TopoDS_Shape> memo_shapes;
  std::vector<std::size_t> memo_from;  // the handle each was kept from
  std::size_t memo_keep(std::size_t h);
  std::size_t memo_instance(std::size_t slot);
  // The persistent geometry cache: a shape as binary BRep bytes (no mesh) and back.
  rust::Vec<std::uint8_t> brep_bytes(std::size_t h) const;
  // With `check`, only a shape that writes these very bytes again (else it throws): what
  // `brep_bytes` makes sure of before it returns any, and `brep_write` leaves to the reader.
  std::size_t brep_load(rust::Slice<const std::uint8_t> bytes, bool check);
  rust::Vec<std::uint8_t> brep_write(std::size_t h) const;
  // Whether shape `h` holds triangles or polygons, which `brep_bytes` leaves out.
  bool has_mesh(std::size_t h) const;
  // Parallel lowering: MOVE every shape created since the mark (len, epoch) out of the
  // arena into a bundle, in arena order, and write their handles to `handles`; the arena
  // is then truncated to the mark (every one of those handles is stale here afterwards).
  // A stale mark throws, like `arena_truncate`.
  std::unique_ptr<ShapeBundle> arena_export(std::size_t len, std::uint64_t epoch,
                                            rust::Vec<std::size_t>& handles);
  // Push every shape of `bundle` into the arena, in its order; their new handles.
  rust::Vec<std::size_t> arena_import(std::unique_ptr<ShapeBundle> bundle);

  // Primitives.
  std::size_t cylinder(double diameter, double height);
  // A solid right circular cone/frustum: base radius `base_r`, top radius
  // `top_r`, `height` along +Z, base on the Z = 0 plane. An ANALYTIC primitive
  // (BRepPrimAPI_MakeCone) — smooth side, not a faceted loft. One radius may be
  // ZERO (a true point-tip cone), but not both, and `base_r != top_r` (an
  // equal-radii cone is a cylinder; the lowerer rejects it with E0469). The
  // analog of `cylinder` for tapers/countersinks.
  std::size_t cone(double base_r, double top_r, double height);
  std::size_t box3(double dx, double dy, double dz);
  // Revolve a `width` x `height` rectangular section about the global Z axis by
  // `angle` radians. The section lies in the X-Z half-plane with its inner edge on
  // the axis: corners (0,0), (width,0), (width,height), (0,height) (radial X, axial
  // Z). A full 2*pi revolution is a solid disc/cylinder of radius `width` and
  // height `height` (volume pi*width^2*height); a partial angle is a wedge of it.
  std::size_t revolve(double width, double height, double angle);
  // A solid SPHERE of `diameter` centred on the origin (BRepPrimAPI_MakeSphere). A
  // non-positive / non-finite diameter throws.
  std::size_t sphere(double diameter);
  // GENERAL revolve: revolve the planar z = 0 profile FACE `h` about the in-plane axis
  // through (ax, ay) along (dx, dy) by `angle` radians in (0, 2*pi]. The result is
  // RE-SEATED so that axis is the global +Z axis: the axis point maps to the origin, the
  // axis direction to +Z, its right-hand perpendicular (dy, -dx) to +X (radial), so the
  // profile sits in the X-Z half-plane exactly like `revolve`'s rectangle (a profile on the
  // far side of its axis is first turned half a revolution about it, into +X) and the
  // partial revolution starts there, turning counter-clockwise about +Z. Throws for: a non-face /
  // non-planar / off-z=0 profile; a zero or non-finite axis; an angle outside (0, 2*pi];
  // a profile that CROSSES the axis (reaches > 1e-6 mm to both sides — touching it is
  // fine); a kernel failure or an invalid / empty result.
  std::size_t revolve_profile(std::size_t h, double ax, double ay, double dx, double dy,
                              double angle);
  // A gear (or any prismatic solid): extrude a closed 2D profile polygon (given as
  // flat [x0,y0,x1,y1,...] in the z=0 plane) by `height` along +Z. A non-zero
  // `twist` (radians, total over the height) produces a HELICAL solid by lofting
  // progressively rotated copies of the profile; zero twist is a straight prism.
  std::size_t gear_prism(rust::Slice<const double> pts, double height, double twist);

  // Booleans.
  std::size_t cut(std::size_t a, std::size_t b);
  // Boolean intersection a ∩ b (BRepAlgoAPI_Common), REQUIRING IsDone + a non-null
  // result. An empty result is returned (the lowerer measures it -> E0490).
  std::size_t intersect(std::size_t a, std::size_t b);
  // Reflect `h` across the plane through the origin with normal (nx, ny, nz)
  // (gp_Trsf::SetMirror). Requires a non-zero finite normal and a VALID result of
  // positive volume (an inside-out solid is re-oriented); throws otherwise.
  std::size_t trim_surface(std::size_t h, double u0, double u1, double v0, double v1);
  std::size_t mirror(std::size_t h, double nx, double ny, double nz);
  std::size_t fuse(std::size_t a, std::size_t b);
  std::size_t fuse_many(rust::Slice<const std::size_t> parts);
  // The same booleans for the lowering (`op`: 0 cut, 1 intersect, 2 fuse; the first part against
  // the rest), the same shape and the same errors. The volume of the result is only bounded
  // (`volume_bounds`) where that is enough to check it, and measured when `volume` asks.
  std::size_t construct(std::uint8_t op, rust::Slice<const std::size_t> parts);

  // Placement.
  std::size_t translate(std::size_t h, double dx, double dy, double dz);
  // Rotate a copy of `h` about the global Z axis (through the origin) by `angle`
  // radians. Used to PHASE a meshing gear (seat a tooth into the mate's gap).
  std::size_t rotate_z(std::size_t h, double angle);
  // Rotate a copy of `h` about the arbitrary axis direction `(ax, ay, az)`
  // (through the origin) by `angle` radians. The general-axis counterpart of
  // rotate_z. The direction need not be unit length (gp_Dir normalizes it) but
  // MUST be non-zero; a zero direction or a non-finite argument throws (-> a Rust
  // Err), never a crash.
  std::size_t rotate(std::size_t h, double ax, double ay, double az,
                     double angle);
  // `h` moved RIGIDLY — rotated by `angle` about the axis (ax, ay, az) through the
  // origin, then translated by (dx, dy, dz) — WITHOUT copying its geometry: a
  // TopLoc_Location on the shared shape (cheap; every query honours locations).
  // A zero axis with a zero angle is a pure translation; non-finite arguments throw.
  std::size_t locate(std::size_t h, double ax, double ay, double az, double angle,
                     double dx, double dy, double dz);

  // Modification.
  // Round ALL edges of solid `h` with a single uniform `radius` (mm). Adds every
  // edge of the solid to a BRepFilletAPI_MakeFillet at the given radius and
  // REQUIRES the operation to report success (IsDone) before returning. A
  // non-positive/non-finite radius, or a radius too large for the smallest edge
  // (the fillet fails to converge), throws (-> a Rust Err), never a crash.
  std::size_t fillet(std::size_t h, double radius);

  // Bevel ALL edges of solid `h` with a single uniform setback `distance` (mm).
  // Adds every edge of the solid to a BRepFilletAPI_MakeChamfer at the given
  // distance and REQUIRES the operation to report success (IsDone) before
  // returning. A non-positive/non-finite distance, or a distance too large for the
  // smallest edge (the chamfer fails to converge), throws (-> a Rust Err), never a
  // crash.
  std::size_t chamfer(std::size_t h, double distance);

  // Profile + extrude (Pillar 2 Phase 0).
  // Build a planar FACE from a closed 2D polygon — interleaved [x0, y0, x1, y1, …]
  // mm vertices in the z = 0 plane, CCW, the first point NOT repeated (the wire is
  // closed here). Uses a BRepBuilderAPI_MakePolygon (closed) -> MakeFace, REQUIRING
  // success (IsDone) before returning. The DETERMINISTIC discretization (a circle ->
  // a fixed polygon) is done in datum-core; this only builds the face.
  std::size_t profile(rust::Slice<const double> pts);

  std::size_t surface_patch(std::size_t cols, rust::Slice<const double> poles);
  std::size_t profile_ellipse(double rx, double ry);
  std::size_t profile_spline(rust::Slice<const double> pts);

  // Build a planar FACE in the z = 0 plane from a closed outline, CCW, the first vertex NOT
  // repeated. Per vertex [x, y, kind, ax, ay, bx, by]: the edge leaving it is a straight
  // segment (kind 0), the circular arc through a (1, one GC_MakeArcOfCircle edge — a true
  // circle, so a revolve of it is a true torus / sphere and an extrude a true cylinder), or
  // the Bezier curve with the control points a (2) or a and b (3). Adjacent edges share their
  // vertex. REQUIRES a closed wire, a valid planar face and a positive area, else it throws.
  std::size_t profile_outline(rust::Slice<const double> pts);

  // The same with holes: the vertices of all loops one after the other, and how many each
  // loop has. The first loop is the outer one, CCW; the holes are CW.
  std::size_t profile_area(rust::Slice<const double> pts, rust::Slice<const std::size_t> loops);

  // The surface type of every face of `h` in its canonical face map
  // (TopExp::MapShapes(FACE) order — the index of `faces_in_region`): the
  // GeomAbs_SurfaceType value (0 plane, 1 cylinder, 2 cone, 3 sphere, 4 torus, 5 Bezier,
  // 6 B-spline, 7 revolution, 8 extrusion, 9 offset, 10 other).
  void face_surface_types(std::size_t h, rust::Vec<std::uint8_t>& out);

  // Offset the planar profile FACE `h` by `distance` mm in its plane (outward for a
  // positive distance, with ROUND joins — BRepOffsetAPI_MakeOffset/GeomAbs_Arc).
  // REQUIRES exactly one closed result wire, a valid +Z face and a positive area: a
  // collapsing (no loop) or splitting (several loops) inward offset throws.
  std::size_t offset_profile(std::size_t h, double distance);

  // Round corners of the planar profile FACE `h` (BRepFilletAPI_MakeFillet2d).
  // `corners` is interleaved [x0, y0, r0, …]: the vertex at (x, y) is rounded at r
  // (it must exist exactly once). EMPTY = round every NON-TANGENT vertex at the
  // uniform `radius`. Every fillet must report ChFi2d_IsDone and the result must be a
  // valid +Z face with a positive area, else it throws.
  std::size_t fillet_profile(std::size_t h, double radius, rust::Slice<const double> corners);

  // Extrude a planar profile face `h` straight along +Z by `height` mm (a prism).
  // Uses BRepPrimAPI_MakePrism and REQUIRES a non-null solid before returning. A
  // non-positive/non-finite height, or a kernel build failure, throws (-> a Rust
  // Err), never a crash.
  std::size_t extrude(std::size_t h, double height);

  // Sweep the SOLID `h` along the vector `(dx, dy, dz)` (mm) — the swept-channel
  // cutter. Unlike `extrude` (which prisms a profile FACE), this prisms a SOLID, so
  // the result is the volume the insert sweeps out along the insertion axis. Uses
  // BRepPrimAPI_MakePrism(solid, gp_Vec(dx,dy,dz)) and REQUIRES: all of dx,dy,dz
  // finite; a non-degenerate vector (length >= 1e-9, else nothing is swept); the
  // build reports success (IsDone); a non-null result; the result is a VALID solid
  // (BRepCheck_Analyzer) — a self-intersecting sweep is rejected; and a positive
  // volume. Any failure throws (-> a Rust Err), never a crash.
  std::size_t prism_solid(std::size_t h, double dx, double dy, double dz);

  // The EXACT swept SILHOUETTE of solid `h` along the unit direction `(dx, dy, dz)`,
  // grown by `clearance` (mm) and extruded by `length` (mm) — the insertion-channel
  // cutter. The swept volume of a solid along an axis equals the projection (shadow) of
  // the solid onto the plane perpendicular to the axis, extruded along the axis: a
  // CYLINDER yields a ROUND channel, a spool its exact square — NOT a bounding box.
  // Method: EXACT HLR-project the solid along `d` (HLRBRep_Algo), collect the visible
  // sharp-edge contour (VCompound) AND the smooth silhouette (OutLineVCompound),
  // ConnectEdgesToWires them, pick the OUTER wire (largest enclosed area), grow it
  // outward by `clearance` (BRepOffsetAPI_MakeOffset, arc joins; skipped when 0), build a
  // planar face, position it at the insert's DEEP end along `d` (the min projection of
  // the Bnd_Box corners), and BRepPrimAPI_MakePrism it by `length` along `+d`. Guards:
  // finite non-zero direction; length > 0; clearance >= 0; non-empty silhouette; a closed
  // outer wire of positive area; IsDone on every step; a VALID solid (BRepCheck_Analyzer)
  // of positive volume. ONE projection + ONE prism — no loop of booleans, so it is fast.
  // Any failure throws (-> a Rust Err), never a crash.
  std::size_t swept_outline(std::size_t h, double dx, double dy, double dz,
                            double length, double clearance);

  // HLR-project solid `h` along the view direction `(dx, dy, dz)`, oriented so the
  // page-UP is `(ux, uy, uz)` (the projector's page-X = up × dir, so views are
  // consistently oriented — third-angle alignment), and return its VISIBLE 2D edges as
  // flat segments [x1,y1,x2,y2, …] (mm). A page-up ~parallel to the view direction (or a
  // zero up) falls back to OCCT's default x-reference, never throwing. The headline of the M11
  // drawings slice — the orthographic vector projection an AI reads back to verify
  // intent. Method: EXACT HLR-project the solid along `d` (HLRBRep_Algo, the same
  // machinery as `swept_outline`), then collect the visible edges from BOTH
  // VCompound() (sharp) AND OutLineVCompound() (silhouette). HLRBRep_HLRToShape lays
  // the projected edges out in the global XY plane with Z≈0, so each vertex's (X, Y)
  // IS the 2D drawing coordinate — read directly, no re-projection. A straight edge
  // becomes ONE segment (its two endpoints); a curved edge is tessellated into a
  // FIXED point count (DRAW_ARC_POINTS, for cross-kernel-reproducible segment counts).
  // The C++ side emits the segments in raw TopExp order — NO sort, NO rounding here;
  // ALL canonicalization (quantize + orient + sort + dedup) happens in the Rust
  // wrapper (datum_core::geom::canonicalize_segments), the single ordering authority.
  // Guards: finite, non-zero direction; a non-null solid; the same process-wide HLR
  // mutex `swept_outline` uses (HLRBRep_Algo touches OCCT process-global state and
  // faults on parallel calls). An edge-free projection returns an EMPTY Vec (the
  // all-views-empty case is handled upstream as E0470); a genuine OCCT failure throws
  // (-> a Rust Err), never a crash. Hidden edges are NOT returned in Phase 1.
  rust::Vec<double> project_hlr(std::size_t h, double dx, double dy, double dz,
                                double ux, double uy, double uz);

  // The same for several solids that hide each other, each with its own edges, and for
  // straight lines between them (`lines`: x,y,z of both ends of each), which are hidden by
  // the solids and hide nothing. For every solid, then for all lines together when there are
  // any: how many numbers follow, then its segments as above.
  rust::Vec<double> project_hlr_bodies(rust::Slice<const std::size_t> bodies,
                                       rust::Slice<const double> lines, double dx,
                                       double dy, double dz, double ux, double uy,
                                       double uz);

  // Grow solid `h` OUTWARD by a uniform 3D skin offset of `dist` (mm) — adds the fit
  // clearance. Uses BRepOffsetAPI_MakeOffsetShape::PerformByJoin (OCCT 7.9 empty-ctor
  // form) with a positive (outward) offset, BRepOffset_Skin, GeomAbs_Arc joins. Guard
  // chain MIRRORS the shell volume-sanity guard: `dist` finite and > 0; IsDone();
  // a non-null, single VALID solid (BRepCheck_Analyzer); a finite volume; and the
  // output volume STRICTLY GREATER than the input within tolerance — an outward
  // offset MUST add material, so a no-op/collapse is rejected (the geometry was too
  // complex to offset). Any failure throws (-> a Rust Err), never a crash.
  std::size_t offset_shape(std::size_t h, double dist);

  // OFFSCREEN SHADED RENDER of solid `h` along the view direction `(dx, dy, dz)`,
  // page-up `(ux, uy, uz)`, into a `w` x `hgt` RGB raster (`w*hgt*3` bytes, ROW-MAJOR
  // top-down, exactly R,G,B per pixel). The `--color` path of `datum draw`: OCCT's REAL
  // renderer (V3d_View::ToPixMap over an OpenGl_GraphicDriver), so holes, shading, and
  // hidden-surface removal are all correct in ONE pass — replacing the broken
  // painter's-fill `project_faces`. Each SOLID (TopExp_Explorer; the shape itself when it
  // has none) is displayed as its own AIS_Shape in AIS_Shaded with a soft palette color
  // (indexed by solid order, so a 2-gear compound shows 2 colors) and crisp BLACK
  // face-boundary edges; the camera is orthographic on a WHITE background, framed by
  // FitAll. Pixels are read format-agnostically via Image_PixMap::PixelColor (RGB vs
  // RGBA is handled transparently) and emitted as RGB. GL / V3d is NOT thread-safe, so
  // the whole body runs under a process-wide mutex (cargo test runs in parallel). Guards:
  // finite non-zero direction; w > 0 && hgt > 0; a non-null solid. Any GL/OCCT failure
  // throws (-> a Rust Err), never a crash. Determinism caveat: a GPU render is
  // per-machine reproducible, NOT byte-identical across drivers — the SAME category the
  // OCCT measurements already accept (tests assert structure, never cross-platform bytes).
  rust::Vec<std::uint8_t> render_shaded(std::size_t h, double dx, double dy,
                                        double dz, double ux, double uy, double uz,
                                        std::size_t w, std::size_t hgt, rust::Str display);

  // HOLLOW solid `h` to a uniform wall `thickness` (mm), removing the faces named by
  // `open_faces` so the cavity opens. `open_faces` is interleaved
  // [px,py,pz, nx,ny,nz, …] — each a centroid + outward normal RESOLVED by
  // datum-core's §3 rule. For each key, the shim selects the kernel face whose own
  // centroid is NEAREST (a pure, TopExp-order-INDEPENDENT lookup — the deterministic
  // selection already happened upstream), then runs BRepOffsetAPI_MakeThickSolid
  // (negative offset = hollow inward) with those faces removed, REQUIRING IsDone()
  // before returning. A thickness too large for the wall, a key that matches no
  // face, or a kernel failure throws (-> a Rust Err), never a crash.
  std::size_t shell(std::size_t h, rust::Slice<const double> open_faces,
                    double thickness);

  // Round ONLY the named edges of solid `h` with a uniform `radius` (mm) — the
  // SELECTIVE fillet (Pillar 2 Phase 2). `edges` is interleaved [px,py,pz, len, …]
  // (4 doubles each): an edge MIDPOINT + length RESOLVED by datum-core's §3 rule. For
  // each key, the shim selects the kernel edge whose own midpoint is NEAREST (a pure,
  // TopExp-order-INDEPENDENT lookup — the deterministic selection already happened
  // upstream), then adds ONLY those edges to the SAME BRepFilletAPI_MakeFillet the
  // all-edges fillet uses, REQUIRING IsDone() before returning. A radius too large for
  // the smallest selected edge, a key matching no edge, or a kernel failure throws
  // (-> a Rust Err), never a crash.
  std::size_t fillet_edges(std::size_t h, rust::Slice<const double> edges,
                           double radius);

  // Bevel ONLY the named edges of solid `h` with a uniform setback `distance` (mm) —
  // the SELECTIVE chamfer. Same edge-key encoding and matching as fillet_edges; adds
  // the selected edges to a BRepFilletAPI_MakeChamfer, REQUIRING IsDone() before
  // returning. A distance too large for the smallest selected edge, a key matching no
  // edge, or a kernel failure throws (-> a Rust Err), never a crash.
  std::size_t chamfer_edges(std::size_t h, rust::Slice<const double> edges,
                            double distance);

  // REGION-SELECTED edge treatment (`fillet_in` / `chamfer_in`). Selects the edges of
  // solid `h` lying ENTIRELY inside-or-on the `region` solid(s) — a sharp manifold edge
  // (two distinct adjacent faces > ~0.1 rad from tangent) lying IN/ON one region solid
  // (BRepClass3d_SolidClassifier, tol 1e-4 mm: 9/33 samples + the midpoint of every
  // piece between its exact crossings with the solid's boundary) — then rounds them with
  // BRepFilletAPI_MakeFillet (`chamfer` false) or bevels them with
  // BRepFilletAPI_MakeChamfer (`chamfer` true) at `size`, REQUIRING IsDone() and (for a
  // valid input) a valid result. An empty selection throws "E0483: …" (the Rust wrapper
  // lifts the code); a kernel failure throws a message naming the selected edge count.
  std::size_t round_in(std::size_t h, std::size_t region, double size, bool chamfer);

  // The NUMBER of edges of `h` the region selection above would pick (no kernel op) —
  // a measurement for tests / diagnostics. Throws on a null shape or an empty region.
  std::size_t edges_in_region(std::size_t h, std::size_t region);

  // FEM REGION QUERIES (on the same BRepClass3d region classifier as round_in).
  // Classify each point of `pts` (interleaved [x,y,z, …] mm) against the region solid(s)
  // `region` at tolerance `tol` (> 0, mm): 2 = IN, 1 = ON (within `tol` of the boundary),
  // 0 = OUT; over several region solids IN wins over ON over OUT. In a solid with a free-form
  // face the classifier's word is checked with rays (rays.h). Throws for: a region
  // with no solid / a solid without positive volume, a non-finite point or tolerance, a
  // point the classifier cannot decide.
  rust::Vec<std::uint8_t> classify_points(std::size_t region, rust::Slice<const double> pts,
                                          double tol);
  // The FACES of `h` lying inside-or-on ONE solid of `region` by a SAMPLED test (boundary
  // edges by the fillet_in edge rule, exact at region-boundary crossings + a 9x9 interior
  // (u, v) grid — a region hole the face's interior passes over between grid samples is
  // missed; facet-level selection should use classify_points), tolerance 1e-4 mm, appended to
  // `out` as [index, cx, cy, cz, area, how far that may be off] per face (6 doubles), `index` the
  // face's 0-based position in TopExp::MapShapes(h, FACE) order, (cx, cy, cz) its area centroid,
  // ascending index. An empty selection is NOT an error (the caller decides). Throws for a null
  // shape, a shape without faces, or an unusable region (as classify_points).
  void faces_in_region(std::size_t h, std::size_t region, rust::Vec<double>& out);
  // The EXACT overlap of shape `h`'s surface with the region solid(s) `region` (FEM
  // region emptiness, W4b): the part's faces COMMON each region solid (BRepAlgoAPI_Common
  // of the face compound with the solid; a face lying ON the region boundary counts),
  // summed over the region's solids. Appends [area_mm2, how far it may be off, xmin, ymin,
  // zmin, xmax, ymax, zmax] (the tight box of the overlap; zeros when the area is 0). Throws for a null /
  // face-less shape, an unusable region (as classify_points) or a failed boolean.
  void region_overlap(std::size_t h, std::size_t region, rust::Vec<double>& out);
  // The CURVATURE of `h`'s surface around the point (x, y, z) — a FEM stress peak that grows
  // under refinement (W0802 guidance) — over its faces / edges within `reach` mm: appends
  // [radius, sharp]: the smallest radius of curvature of a CURVED face within reach (0 = every
  // face within reach is flat), and 1 when a SHARP RE-ENTRANT edge (two distinct faces, not
  // tangent, material angle > 180°) lies within reach, else 0. Throws for a null / face-less
  // shape or a non-finite point / reach <= 0.
  void surface_curvature_near(std::size_t h, double x, double y, double z, double reach,
                              rust::Vec<double>& out);

  // SECTION solid `h` by the axis-aligned plane p[axis] = offset (`datum draw
  // --section`). Keeps the material at p[axis] >= offset when `keep_above`, else
  // <= offset: each SOLID of `h` is classified by its tight bbox (kept whole / dropped /
  // Commoned with a half-space box — compound-safe, non-destructive, serial) and the
  // kept pieces are compounded into a new arena shape (the returned handle). The CUT
  // faces (BOP history of the box face on the plane) have their boundary loops
  // tessellated (deflection-bounded, vertex-exact endpoints, oriented along the face
  // wires) into `out_faces` as flat [face_idx, x1,y1,z1, x2,y2,z2, …] (7 doubles per
  // segment). A plane cutting no material, or coinciding with a planar face of the
  // part, throws "E0484: …"; any other failure throws a plain message.
  std::size_t section(std::size_t h, std::size_t axis, double offset, bool keep_above,
                      rust::Vec<double>& out_faces);

  // True iff the plane p[axis] = offset lies ON a planar face of `h` (the face's tight
  // trimmed extent along `axis` within 1e-6 mm of the plane at both ends) — the probe
  // `datum draw --section` uses to nudge such a plane off the face. Builds nothing.
  bool section_plane_on_face(std::size_t h, std::size_t axis, double offset);

  // Sweep + loft (Pillar 2 Phase 3).
  // Drag the planar profile FACE `h` along an EXACT spine the lowerer parameterized:
  //   `kind` 0 = ARC: a true circular-arc edge of `radius` swept through `angle`
  //     (rad), in the X-Z plane, starting at the origin tangent to +Z, centre at
  //     (radius, 0, 0). Built as one Geom_Circle arc edge (a true torus segment — a
  //     polyline spine would mis-measure on the kinks); Frenet frame.
  //   `kind` 1 = HELIX of `radius` about the axis through (-radius, 0, 0) parallel to
  //     +Z, rising `pitch` per turn for `turns` turns from the origin: an EXACT helix (a
  //     line on the cylinder's parameter plane). The profile is its AXIAL section — local
  //     +X radially outward, local +Y along the axis — held in the plane through the axis
  //     (fixed +Z binormal), so a V profile sweeps a true screw thread. A profile reaching
  //     the axis or taller than the pitch (turns would overlap) throws. `path_pts` is the
  //     §3 sampling; it must hold at least two points (the PathSpec contract).
  // Runs BRepOffsetAPI_MakePipeShell + MakeSolid, REQUIRING IsDone() (and a non-null,
  // for the helix a valid positive-volume, solid) before returning. A self-intersecting
  // sweep, or a kernel failure, throws (-> a Rust Err), never a crash.
  std::size_t sweep(std::size_t h, std::size_t kind, double radius, double angle,
                    double pitch, double turns, rust::Slice<const double> path_pts);

  // POINT-PATH sweep (W3): drag the planar z = 0 profile FACE `h` (one outline, no holes)
  // along a smooth spine through `path_pts` (interleaved [x0,y0,z0, …] mm, the first
  // point NOT repeated for a loop): a C2 cubic interpolation through every point at its
  // chord-length parameter (GeomAPI_Interpolate; periodic when `closed`). `up_dirs` is ONE
  // direction [x,y,z] or ONE PER POINT (blended between points by a C1 Catmull-Rom on the
  // same parameters). Frame: the profile's local +Z runs along the TRUE tangent and its
  // local +Y along `up` with the tangential part removed, at every station (an auxiliary
  // spine in normal-plane mode — never Frenet), so every section stays perpendicular to
  // the path and never twists or flips. Unless it is short (turning <= 1.5 rad over <= 64
  // spine spans) — and always for a loop — it is built from stretches (each within both
  // limits, seated at both ends with the same station frames) sewn into one solid, plus
  // planar end caps for an open path: OCCT's guide law cannot sweep a closed spine or many
  // turns in one pipe, and one surface over a long straight plus a tight bend is inaccurate.
  // Throws for: too few points (open < 2, closed < 3),
  // a non-finite point, consecutive (or last/first) points closer than 1e-4 mm, collinear
  // loop points, a zero/non-finite `up`, a wrong `up` count, consecutive per-point `up`s
  // more than 90 deg apart, a path running within 1 deg of `up`, a bend tighter than the
  // profile's reach toward it (a local FOLD), a sweep that passes through itself
  // (non-adjacent pieces of the solid touch), a bad profile, or a kernel failure / invalid
  // result.
  // Multiple profiles spaced evenly in angle. A zero pitch denotes a circular arc.
  std::size_t analytic_sweep_sections(rust::Slice<const std::size_t> profiles,
                                      double radius, double angle, double pitch);
  // `u_from` / `u_to`: sweep only that stretch of the spine parameter (NaN, NaN: the whole
  // path) — the same curve and `up` field, an open tube capped at both ends.
  std::size_t sweep_point_path(rust::Slice<const std::size_t> profiles, rust::Slice<const double> path_pts,
                               bool closed, rust::Slice<const double> up_dirs, double u_from,
                               double u_to);

  // Sweep the z = 0 `profile` along a segment path (datum-core's SegmentSweepSpec): `joints`
  // holds 9 numbers per section frame (origin, local +X, tangent), one more than `kinds`;
  // `kinds` each piece between two joints, its numbers in `data` in order: 0 a line (none);
  // 1 an arc (centre, unit axis, angle); 2 a spline (point count, its stretch from / to, the
  // derivatives at both ends, then parameter + point each). A line's walls are a prism's and
  // an arc's a solid of revolution's (exact), a spline's a guided pipe's, sewn on the shared
  // sections. Throws like sweep_point_path.
  std::size_t sweep_segment_path(std::size_t profile, rust::Slice<const double> joints,
                                 rust::Slice<const std::size_t> kinds,
                                 rust::Slice<const double> data);

  // SAMPLE the spine sweep_point_path fits for these points (W6 cross-check of the pure-Rust
  // route): [x, y, z, dx/du, dy/du, dz/du] at each spine parameter in `params` (chord length,
  // 0..U). Read-only. Throws for a malformed point list, a parameter outside the spine, or a
  // failed fit.
  rust::Vec<double> sample_point_path_spine(rust::Slice<const double> path_pts, bool closed,
                                            rust::Slice<const double> params) const;

  // Blend between the ordered profile-face sections `sections` (handles, each already
  // PLACED at its height by datum-core) into a lofted solid. Runs
  // BRepOffsetAPI_ThruSections (isSolid) over the section wires, REQUIRING IsDone()
  // (and a non-null solid) before returning. Needs >= 2 sections (the caller enforces
  // it; the shim re-guards). An incompatible/non-coplanar set, or a kernel failure,
  // throws (-> a Rust Err), never a crash.
  std::size_t stitch(rust::Slice<const std::size_t> faces);
  std::size_t thicken(std::size_t face, double distance);
  std::size_t loft(rust::Slice<const std::size_t> sections, bool check_intersections);

  // Assembly.
  std::size_t compound(rust::Slice<const std::size_t> parts);
  // `interference(x)`: every pair of distinct solids of `h` that share volume (flat: per
  // pair volume, its error, centre, box, the volumes of the two, their compound paths).
  rust::Vec<double> interference_within(std::size_t h);
  // The same over all that `volume` of `h` adds up: however little a pair shares, and the
  // bodies of one mesh too. A pair that cannot be measured is one that may share anything up to all
  // of the smaller one: `unknown` says why, per pair (else empty).
  rust::Vec<double> volume_overlaps(std::size_t h, rust::Vec<rust::String>& unknown) const;
  // The direct children of compound `h`, in order, each pushed as a fresh arena shape.
  rust::Vec<std::size_t> compound_children(std::size_t h);
  // A union deliverable as one named, grouped, coloured STEP (XCAF), its product tree in
  // pre-order (child counts, names); the plain export when the tree does not match.
  void write_step_named(std::size_t h, rust::Slice<const std::uint32_t> counts, rust::Str names,
                        rust::Str path);

  // Read a foreign MULTI-BODY STEP from `path` and EXPLODE it into its N DISTINCT,
  // NON-FUSED solids (assembly-motion inference M0), pushing each into the arena and
  // returning their handles in a STABLE CANONICAL order — sorted by centroid (z, then
  // y, then x), with volume as the tie-break — NEVER the kernel's `TopExp` order, so the
  // SAME file yields the SAME order across OCCT versions / re-exports (mirroring
  // `measure_mate`'s canonical discipline). Reads via STEPControl_Reader (gated on
  // IFSelect_RetDone + a non-null OneShape), then collects every `TopAbs_SOLID`
  // (`explode_solids`). A STEP that reads but has NO separable solid throws "E0448: …"
  // (nothing to explode); a pair of solids whose canonical keys (centroid AND volume)
  // agree within tolerance — symmetric twins that cannot be deterministically ordered —
  // throws "E0466: …" rather than an arbitrary order. A missing/malformed file throws
  // (-> a Rust Err), never a crash. Returns the member handles (a `rust::Vec`, which a
  // member method may return); the content hash is computed Rust-side.
  // `left_out` receives the names of the products that have a surface beside the solids: that is no
  // member. (`path` and `bytes` as in `import_step`.)
  rust::Vec<std::size_t> import_assembly(rust::Str path, rust::Slice<const std::uint8_t> bytes,
                                         rust::Vec<rust::String>& left_out);

  // `datum inspect` (measurements only, nothing is built).
  // Every solid of a STEP file at its place in the file, pushed in file order (free shapes,
  // then depth first); returns one name per pushed handle: the path of instance / product
  // names above it (`asm/part`, `part #2` for the second solid of one product).
  rust::Vec<rust::String> inspect_step(rust::Str path, rust::Vec<std::size_t>& out_handles);
  // The solids of `h`, each pushed; a shape without a solid (an STL shell) is pushed whole.
  rust::Vec<std::size_t> solids_of(std::size_t h);
  // Mass properties (unit density), tight box, topology counts and face kinds of `h` (flat,
  // see the definition).
  rust::Vec<double> survey(std::size_t h);
  // The EXACT B-rep of `h` as kernel-neutral data (`datum_core::geom::BrepDesc`), flat — the
  // record layout is documented at the definition and decoded by `lib.rs`
  // (`decode_brep`). Every surface / curve kind is described exactly or converted by an
  // exact conversion; any other kind throws "E0511: …" naming it. Measurement only.
  rust::Vec<double> describe_brep(std::size_t h);
  // Build a shape from the same flat record (`lib.rs` `encode_brep`) — the completeness
  // self-check: the rebuilt solid must measure like the one described. Pushes it.
  std::size_t brep_rebuild(rust::Slice<const double> data);
  // Whether `h` passes `BRepCheck_Analyzer` (a measurement).
  bool brep_check_valid(std::size_t h);
  // Boundary crossings of rays `[ox, oy, oz, dx, dy, dz]*` with `h`: per ray its count, then
  // the ray parameters (t >= 0).
  rust::Vec<double> ray_hits(std::size_t h, rust::Slice<const double> rays);
  // The curves where the plane `p[axis] = offset` cuts `h` (flat, see the definition).
  rust::Vec<double> laser_profile(std::size_t h);
  rust::Vec<double> section_curves(std::size_t h, std::uint8_t axis, double offset);
  // What casts rays at `s`. Preparing it takes a look at every face, and a proof asks the same few
  // bodies in turn, so the last ones are kept, the latest first.
  RayCaster& caster_of(const TopoDS_Shape& s);
  std::vector<std::shared_ptr<RayCaster>> ray_casters;

  // Measurement (M2 detail checkers).
  // Minimal distance between two solids (0 when touching/overlapping).
  double distance(std::size_t a, std::size_t b);

  // `distance`, but also 0 when one shape lies wholly INSIDE a solid of the other (also
  // a solid inside a compound): a positive value proves the two share no volume.
  double separation(std::size_t a, std::size_t b);
  // `separation(a, b) > eps` for `eps >= 1e-7`: the boundary gap decided from the sub-shape
  // pairs whose boxes come within `eps` only (`boundaries_apart`).
  bool separation_exceeds(std::size_t a, std::size_t b, double eps);
  // Volume of the boolean intersection (common part) of two solids.
  // `const`: it only READS the arena and its operands (every boolean is non-destructive),
  // so a measurement batch (`measure_batch.rs`) may call it on several threads at once.
  double common_volume(std::size_t a, std::size_t b) const;
  // TESTS: what `Overlap` measures of two shapes, and how far that may be off (infinite: not told).
  double overlap(std::size_t a, std::size_t b, double& error) const;
  // TESTS: where their faces cross (`Crosser`), x, y and z one after the other.
  rust::Vec<double> face_crossings(std::size_t a, std::size_t b) const;
  // TESTS: how near they come (`Crosser::nearer`), where the kernel says `gap`. -1: not everything could be
  // looked at.
  double nearer_than(std::size_t a, std::size_t b, double gap) const;
  // ONE INDEPENDENT PAIR QUERY of a batch (`OcctBackend::pair_queries_until`): shape `a`,
  // moved like `locate` when `place[0] != 0` (`place[1..8]`: axis, angle, translation),
  // against `b` (likewise `place[8..16]`), measured by `measure` — 0 `distance`,
  // 1 `separation`, 2 `common_volume`, 3 `separation` and then, unless it is a finite value
  // above `apart_above`, `common_volume`. The answer is EXACTLY what `locate` + those
  // methods give (the same values bit for bit, the same error messages), but nothing is
  // pushed: the arena is only READ, so any number of calls may run CONCURRENTLY on one
  // context while nothing else touches it. That holds for the kernel work too: the
  // distance (BRepExtrema), the classifiers, the box and mass properties only read the
  // shared TShapes, every boolean is non-destructive and single-threaded (it copies what
  // it would modify), and nothing meshes (BRepMesh writes triangulations into shared faces
  // — never run here). Never throws: an error is the answer's message.
  // `inner_parallel`: whether its distances may also spread over OCCT's thread pool (no
  // when the batch's workers keep every core busy already; the answer is the same).
  // `facts`: the BATCH's operand facts (`SolidFacts`, one per batch, shared by its queries:
  // nothing writes to the operands while the batch runs; the answer is the same).
  PairAnswerRaw pair_query(std::size_t a, std::size_t b, rust::Slice<const double> place,
                           std::uint8_t measure, double apart_above, bool inner_parallel,
                           const SolidFacts& facts) const;
  // FREEZE every live shape of `handles` before a batch of `pair_query` calls over them:
  // clear its top-level TShape's `Free` flag, the one shared-state write a query makes
  // (`TopoDS_Builder::Add` clears it on a shape it puts into a compound — `boundary_gap`
  // wraps a bare solid, the booleans build their own compounds; every sub-shape is frozen
  // already, as a member of its parent). Frozen beforehand, every query of the batch writes
  // back only the value already there, and the shapes end the batch in the same state
  // whichever queries ran (an early stop skips some by schedule). No result reads the flag.
  // Stale and out-of-range handles are skipped (their queries answer with the error).
  // Never throws.
  void freeze_operands(rust::Slice<const std::size_t> handles);
  // `separation_exceeds` then `common_volume` of many pairs, on up to `threads` threads.
  void exact_pairs(rust::Slice<const std::size_t> a, rust::Slice<const std::size_t> b,
                   rust::Slice<const std::uint8_t> apart_first, double eps, std::size_t threads,
                   rust::Vec<double>& codes, rust::Vec<rust::String>& errors);
  // `cut` (op 0) or `intersect` (op 1) of many pairs, on up to `threads` threads, each
  // result pushed into the arena in pair order once all are built (exactly the serial
  // calls' shapes and messages). Per pair `ok` gets 1 (its handle next in `handles`) or 0
  // (its message in `errors`; an empty message for a success).
  void booleans(rust::Slice<const std::uint8_t> ops, rust::Slice<const std::size_t> a,
                rust::Slice<const std::size_t> b, std::size_t threads,
                rust::Vec<std::uint8_t>& ok, rust::Vec<std::size_t>& handles,
                rust::Vec<rust::String>& errors);
  // `cut` and then `volume` and `surface_area` of the difference (never kept) of many pairs,
  // on up to `threads` threads.
  void cut_measures(rust::Slice<const std::size_t> a, rust::Slice<const std::size_t> b,
                    std::size_t threads, rust::Vec<double>& codes,
                    rust::Vec<rust::String>& errors);
  // `volume` and `surface_area` of many shapes, on up to `threads` threads.
  void shape_measures(rust::Slice<const std::size_t> h, std::size_t threads,
                      rust::Vec<double>& codes, rust::Vec<rust::String>& errors);
  bool valid_single_solid(std::size_t body);
  std::size_t planar_bearing(std::size_t coil, std::size_t seat, rust::Slice<const double> plane,
                             double tolerance, double& area, double& offset);
  // `planar_bearing`'s area and offset without its mask (every prism built from private
  // copies of the coil's pads and the seat's patches, never pushed): EXACTLY its values and
  // errors. `const` — it pushes nothing — for a measurement batch: `coil` and `seat` are only
  // read (two `locate` placements of one coil share their edges).
  bool planar_bearing_measure(std::size_t coil, std::size_t seat, rust::Slice<const double> plane,
                              double tolerance, double& area, double& offset) const;
  // `const` (measurement batches): reads the arena and `member` only.
  rust::Vec<double> cylindrical_spans(std::size_t member, double nominal_radius, bool bore) const;
  // The FULL-RING conical faces of `member` (a guide's lead-ins): 9 numbers each (the radius
  // at the low and at the high axial limit, the axis' crossing of Z = 0 in x and y, the axis,
  // the two axial limits). A trimmed cone face is not reported. `const` (measurement
  // batches): reads the arena and `member` only.
  rust::Vec<double> conical_spans(std::size_t member, double nominal_radius, bool bore) const;
  // Volume of a single solid (M5 mass objective). Finite and non-negative. `const`
  // (measurement batches): reads the arena and the shape only.
  double volume(std::size_t h) const;
  // Bounds of what `volume` of `h` returns, [low, high], when they are known without measuring it
  // (of a boolean's operands and its result); empty otherwise.
  rust::Vec<double> volume_bounds(std::size_t h) const;
  // Whether shape `h` has an open surface outside its solids, whose `volume` is none.
  bool open_surface(std::size_t h) const;
  // TESTS: how far (mm^3) `volume` may be off (infinite: not known).
  double volume_error(std::size_t h) const;
  // An error where `volume` of `h` is no sum over its bodies (one of `volume_overlaps`, by itself).
  void volume_adds_up(std::size_t h) const;
  // Total face area of shape `h` (mm^2, on the exact geometry: no triangulation, so the
  // shape is not touched). Finite and
  // non-negative; the FEM automatic mesh size uses volume / area (W4b).
  double surface_area(std::size_t h);
  // The number of separate PIECES of material in shape `h` (the retained-joint
  // attachment proof): its solids are first fused together (one multi-argument
  // BRepAlgoAPI_Fuse — solids that overlap or share a face become one), then every
  // resulting SOLID counts once per OUTER shell (a further shell lying inside the outer
  // one is a void, not a piece), and every shell / face outside any solid counts as a
  // piece of its own. Solids touching only along an edge or at a point stay separate.
  // A null shape or a failed fuse throws (-> a Rust Err).
  std::size_t connected_pieces(std::size_t h);
  // The extent (mm) of solid `h` along the unit direction `(dx, dy, dz)` — the sweep
  // length L for the swept-channel cutter. Builds the axis-aligned bounding box
  // (Bnd_Box + BRepBndLib::Add), projects its 8 corners onto the direction, and
  // returns (max - min). Guards: finite, non-zero direction; a non-void box. A
  // measurement (returns f64): a failure throws (-> a Rust Err), like `volume`.
  double bounding_extent(std::size_t h, double dx, double dy, double dz);

  // Every shape of a STEP file (Pillar 5), read from its `bytes` (`path` only names it).
  // Gates on STEPControl_Reader's done-flag + a non-null OneShape: a malformed file, or one
  // without a shape, throws (-> a Rust Err), never a crash or a half/null shape.
  std::size_t import_step(rust::Str path, rust::Slice<const std::uint8_t> bytes);
  // (`import_step_product` / `import_stl` are FREE functions in the cxx bridge, not members
  // here, because they return the shared `ImportResult` struct, which is only defined AFTER
  // this header is included in the generated bridge.)

  // Export.
  void write_step(std::size_t h, rust::Str path);
  // How much a STEP file of shape `h` has to hold: its solids, their shells, faces and outlines of
  // faces (`datum_core::step_count::Contents`), copies counted one by one (step_file.cpp).
  rust::Vec<std::uint64_t> step_contents(std::size_t h) const;
  // Assembled multi-body STEP (XCAF): one named, coloured product per handle under a
  // top assembly product; header pinned for byte-determinism.
  void write_step_assembly(rust::Slice<const std::size_t> handles, rust::Str names,
                           rust::Slice<const double> rgb, rust::Str top_name, rust::Str path);
  std::size_t write_stl(std::size_t h, rust::Str path, double deflection);

  // TRIANGULATE solid `h` into an in-memory triangle mesh — the SAME deflection-based meshing as
  // `write_stl`, but the triangles are returned as DATA instead of written to an STL
  // file. Meshes the shape with BRepMesh_IncrementalMesh(`deflection`) (smaller is
  // finer), then walks every face's Poly_Triangulation IN KERNEL INDEX ORDER (TopExp
  // order over faces; node/triangle index order within each face — deterministic for a
  // given deflection), applying each face's TopLoc_Location transform to its nodes and
  // respecting face orientation (a REVERSED face's triangle winding is flipped) so all
  // outward normals are consistent. Fills `out_positions` with the flat coords
  // [x0,y0,z0, x1,y1,z1, …] (mm) and `out_indices` with the triangle indices
  // [i0,j0,k0, …] into those vertices, each face's node indices rebased onto the
  // growing global vertex list. Guards: `deflection` finite and > 0; a non-null shape;
  // a null/empty triangulation (no meshable faces) throws (-> a Rust Err), matching how
  // write_stl handles failures. The flat buffers are reassembled into a
  // `datum_core::geom::TriMesh` in the Rust wrapper. A single method meshes ONCE and
  // fills both out-params (a struct-with-Vec return would force a copy across cxx).
  void triangulate(std::size_t h, double deflection,
                   rust::Vec<double>& out_positions,
                   rust::Vec<std::uint32_t>& out_indices);

  // The COLLISION MESH of shape `h` (datum_core::collide): a COPY of the shape at the
  // identity location is meshed (the arena shape gets no triangulation, so a later STL
  // export meshes exactly as before), its triangles come back in the shape's OWN frame
  // (outward winding), `out_pose` receives the shape's location as a row-major 3x4
  // matrix, and the result is the MEASURED deviation (mm) of the mesh from the surface.
  // `out_faces` receives each face's PROVEN band (`datum_core::collide::FaceBand`) as
  // [1 proven / 0 not, normal, inplane, tol], and `out_tri_faces` each triangle's face.
  // Reads only the arena and the shape (it meshes a private copy), so meshes of several
  // handles may be built at once from several threads.
  double collision_mesh(std::size_t h, double deflection,
                        rust::Vec<double>& out_positions,
                        rust::Vec<std::uint32_t>& out_indices,
                        rust::Vec<double>& out_pose,
                        rust::Vec<double>& out_faces,
                        rust::Vec<std::uint32_t>& out_tri_faces) const;
  // Per face of shape `h` meshed for collision at `deflection` (as `collision_mesh` meshes
  // it), 10 values: kind (0 no proven bound, 1 planar, 2 curved), BRepMesh's figure, the own
  // sampled measure, the proven bound (or -1), the dense same-parameter distance, the nodes'
  // distance from the surface, the dense interior value, the surface type, and the sampled
  // real distances surface -> triangles and triangles -> surface (-1 past 3000 triangles) —
  // for the tests of the bounds (the real distances must never exceed the bound).
  rust::Vec<double> collision_face_bounds(std::size_t h, double deflection) const;
  // The faces of every handle of `hs` (0 for a stale one): a meshing batch's cost estimate.
  rust::Vec<std::size_t> face_counts(rust::Slice<const std::size_t> hs) const;
  // The CONTENT KEY of every handle's collision mesh (src/shared_meshes.rs), on up to
  // `threads` threads: per handle `digests` gets 32 bytes (the SHA-256 of the exact bytes
  // of the shape at the identity, `exact_brep_write`), `poses` its location as
  // `collision_mesh` returns it (row-major 3x4) and `ok` 1 — or 0 (zeros in its slots) for
  // a handle without a key. Reads the shapes only.
  // With `checked`, only for a shape whose bytes read back EXACTLY (`brep_bytes`' check).
  void mesh_keys(rust::Slice<const std::size_t> hs, bool checked, std::size_t threads,
                 rust::Vec<std::uint8_t>& digests, rust::Vec<double>& poses,
                 rust::Vec<std::uint8_t>& ok) const;
  // The exact bytes of the shapes of `hs` as placed (the exact pairs' memo contents): none for
  // a shape without a face or with a mesh; with `checked`, only when they read back exactly.
  void shape_contents(rust::Slice<const std::size_t> hs, bool checked, std::size_t threads,
                      rust::Vec<std::uint8_t>& bytes, rust::Vec<std::uint64_t>& lens) const;
  // Per pair, whether its two shapes share a TShape (or either cannot be read).
  void pairs_share(rust::Slice<const std::size_t> a, rust::Slice<const std::size_t> b,
                   std::size_t threads, rust::Vec<std::uint8_t>& shared) const;
  // The NON-SOLID geometry of shape `h` (faces outside its solids, edges outside its faces,
  // vertices outside its edges): [1 any / 0, 1 every atom has a proven box / 0, the union of
  // those boxes (xmin, ymin, zmin, xmax, ymax, zmax) where the shape is placed]. Reads the shape
  // only.
  void loose_geometry(std::size_t h, rust::Vec<double>& out) const;
  // `collision_mesh` of the SOLIDS of shape `h` alone (a compound of them at the shape's
  // location; the same outputs); an error for a shape without a solid. Reads only the arena and
  // the shape (it meshes a private copy), like `collision_mesh`.
  double solids_collision_mesh(std::size_t h, double deflection,
                               rust::Vec<double>& out_positions,
                               rust::Vec<std::uint32_t>& out_indices,
                               rust::Vec<double>& out_pose,
                               rust::Vec<double>& out_faces,
                               rust::Vec<std::uint32_t>& out_tri_faces) const;

  // Bounds- and generation-checked arena access (throws std::runtime_error if the
  // handle is out of range or stale).
  const TopoDS_Shape& at(std::size_t h) const;

  // Validate a profile-op result face (one wire, planar in z = 0, valid, positive
  // area), turn its normal to +Z, push it and return its handle (throws otherwise).
  std::size_t finish_profile_face(TopoDS_Face face, const char* what);
};

std::unique_ptr<OcctCtx> new_ctx();
// TESTS: `true` sends this thread's boundary gaps and distances to BRepExtrema_DistShapeShape
// itself instead of the shim's gap engine (the same values, bit for bit).
void set_gap_reference(bool on);
// TESTS: how many queries the gap engine has measured on this thread (0 where OCCT's version
// has no engine).
std::uint64_t gap_engine_queries();
// TESTS: how many times the check of a boolean on this thread asked the kernel's point classifier.
std::uint64_t boolean_witnesses();
// TESTS: `true` measures this thread's commons without operand facts (`SolidFacts`): every
// boolean checks its solids for inversion itself, every operand volume is measured anew; and
// also intersects the faces and edges that are proven apart (`NearFiller`). The same values, bit
// for bit.
void set_common_reference(bool on);
// TESTS: `false` runs this thread's booleans without the section lines `boolean_of` draws
// into twisted walls: the kernel's own, wrong, result then meets the consistency check.
void set_imprint_crossings(bool on);
void set_crossing_looks(std::size_t most);
void check_boolean_volume(std::uint8_t kind, rust::Slice<const double> values,
                          rust::Slice<const double> errors);
// TESTS: whether `construct` passes a result by bounds of the volumes given like that.
bool boolean_volume_allowed(std::uint8_t kind, rust::Slice<const double> values,
                            rust::Slice<const double> errors);
// TESTS: how many booleans on this thread left their inverted-solid check to the facts.
std::uint64_t common_checks_skipped();
// TESTS: how many pairs of sub-shapes the commons on this thread left out as apart (`NearFiller`).
std::uint64_t common_pairs_left_out();
// TESTS: how many pairs of sub-shapes `separation_exceeds` measured on this thread, without those of
// a corner and an edge or another corner.
std::uint64_t separation_pairs_measured();
// TESTS: how far (mm) samples of a spline lie outside the boxes of its pieces, up to `most` of them
// (`Pieces::outside`). `poles` are x, y, z and weight each, row by row with `columns` in a row: 1 for a
// curve. It runs over [0, 1] with single knots at `inner_u` and `inner_v` (none: a Bezier one), and
// `part` cuts [u1, u2] x [v1, v2] out of it. A curve is measured as an edge (`form` 0), or as the face
// it makes extruded along Z (1) or turned about it (2), `part` telling how far.
double spline_outside(rust::Slice<const double> poles, std::size_t columns,
                      rust::Slice<const double> inner_u, rust::Slice<const double> inner_v,
                      rust::Slice<const double> part, std::uint8_t form, std::int32_t most);
// TESTS: how far (mm) the curve of such numbers, or its offset by `aside` about Z, lies beside its chord
// from one parameter to another at most (`Chords`).
double beside_chord(rust::Slice<const double> poles, rust::Slice<const double> inner, double from,
                    double to, double aside);
// TESTS: how many shapes the operand facts (`SolidFacts`) last dropped on this thread held.
std::uint64_t last_facts_shapes();
rust::String occt_version();
// Whether `render_shaded` draws through X11 / GLX (`DATUM_RENDER_XW`: Linux, FreeBSD) and so
// needs an X display; false where OCCT's GL driver uses the platform's own (macOS: Cocoa).
bool render_uses_x11();
// The XCAF documents open in the process-wide application session (the tests' leak check:
// every STEP read / named or assembly write closes its document, also when it throws).
std::size_t xcaf_open_documents();
// The MIT-MAGIC-COOKIE-1 every later X connection of the process presents (Xlib's
// XSetAuthorization): datum's private Xvfb requires it (`display.rs`). A no-op without Xlib.
void set_x_authorization(rust::Slice<const std::uint8_t> cookie);

// Import readers (Pillar 5) — FREE functions (see the note in `OcctCtx`). Read a
// foreign B-rep from `path` into `ctx`'s arena, returning {handle, content_hash}:
// the imported solid's arena index + a deterministic FNV-1a hash of the file BYTES.
// `import_stl` reads the mesh into a TopoDS_Shape via StlAPI_Reader. A missing/
// malformed file, or a reader yielding no solid, throws (-> a Rust Err), never a
// crash or half/null shape.
// One product / sub-assembly of a STEP file, by name (`import_geometry x "f.stp#name";`).
ImportResult import_step_product(OcctCtx& ctx, rust::Str path, rust::Str product,
                                 rust::Slice<const std::uint8_t> snapshot, bool& reusable);
// `import_step_product` of `product` that ALSO reads each product named in `others` from
// the SAME transfer of the snapshot: for each other product its exact B-rep bytes (the
// `brep_bytes` format, an exact round trip) are appended to `other_bytes` and their length
// to `other_lens` — or u64::MAX where that product is not found, holds no solid, is not
// reusable (as `reusable` is decided for `product`) or does not read back exactly. One
// transfer of the file instead of one per product; the caller stores each under its
// product's cache key, so a later import of it reads back what its own import would build.
ImportResult import_step_product_with(OcctCtx& ctx, rust::Str path, rust::Str product,
                                      rust::Slice<const std::uint8_t> snapshot,
                                      rust::Slice<const rust::String> others, bool& reusable,
                                      rust::Vec<std::uint8_t>& other_bytes,
                                      rust::Vec<std::uint64_t>& other_lens);
ImportResult import_stl(OcctCtx& ctx, rust::Str path);

// Resolve + measure a foreign part's dominant MATE feature (Pillar 5 Phase 3). A FREE
// function (returns the shared `MateResult` struct, like the importers). `mate_code` 0 =
// the largest analytic OUTER cylinder (mate_outer), 1 = the dominant INNER cylinder
// (mate_bore), 2 = the largest planar SEATING face (mate_face). Resolves by the
// DETERMINISTIC §3 rule: among the candidate analytic faces, pick the one of MAXIMUM
// area, breaking a tie (within 0.1 %) by the centroid, lowest z, then y, then x, those within
// 1e-4 mm standing level (so two parts of one outline name the same corner at every angle, and
// never by TopExp order; a part that is turned may name another of its equal features). Returns {diameter, depth} measured off the
// resolved feature. A zero-match (no such feature) throws "E0450: …"; an ambiguous tie
// (two equally-dominant features at the same place) throws "E0451: …"; a part with no analytic
// cylinder/plane at all (an STL mesh) throws "E0448: …". The Rust side maps each tag to
// its localized E-code.
MateResult measure_mate(OcctCtx& ctx, std::size_t h, std::uint8_t mate_code);

// Measure a solid's AXIS-ALIGNED BOUNDING BOX (mm). A FREE function (returns the
// shared `BBoxResult` struct, like the importers / `measure_mate`). Builds the
// exact-geometry box (Bnd_Box + BRepBndLib::Add, like `bounding_extent`, falling back
// to the triangulation for a mesh-only STL) and returns its {min,max} corners. A null /
// void-box shape throws (-> a Rust Err), never a fabricated box.
BBoxResult measure_bbox(OcctCtx& ctx, std::size_t h);

// The TIGHT axis-aligned bounding box (mm) — what a REPORTED dimension uses (the drawing
// title block, the section extent check). BRepBndLib::AddOptimal on the exact geometry,
// no tolerance inflation (measure_bbox's BRepBndLib::Add boxes B-spline poles / planar UV
// rectangles / tolerances and can be millimetres loose); a mesh-only STL falls back to its
// triangulation. A null / void-box shape throws (-> a Rust Err).
BBoxResult measure_bbox_tight(OcctCtx& ctx, std::size_t h);

// Measure a solid's VOLUMETRIC centroid (center of mass, mm). A FREE function (returns
// the shared `CentroidResult` struct, like `measure_bbox`). Measured over the same closed
// surface as `volume` (measure.cpp), so it is the true centroid, NOT the AABB midpoint. Feeds
// the assembly-motion inference mating-axis sign. A null / zero-volume shape, one with an open
// surface (it encloses nothing that has a middle), or a centroid not known to 1e-4 mm throws
// (-> a Rust Err), never a fabricated point.
CentroidResult centroid(OcctCtx& ctx, std::size_t h);

} // namespace datum_occt
