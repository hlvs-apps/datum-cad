// The volume two shapes share, measured without a boolean.
//
// OCCT finds a common by intersecting every face of one solid with every face of the other. Where
// it loses the line in which two faces cross (two rings one above the other, two cylinders or two
// triangle meshes nearly in one place), it splits neither of them, and all or a part of what the
// solids share is missing, or too much. No error says so. The nearest points of two solids have the
// same gap: faces that cross in a ring within both have none there. So what the kernel says is held
// against a measurement that takes no decision a lost line could spoil:
//
// Both surfaces are cut into triangles and looked at along one direction, w. A point lies in as
// many bodies of a surface as there are triangles above it that face up, less those that face down.
// So the volume that two surfaces hold together is a sum over the pairs of a triangle of one and a
// triangle of the other: plus or minus what lies below both, over the part of the plane where they
// cover each other. No pair decides anything for another, and the sum changes only a little when a
// triangle moves a little: triangles that coincide, touch or meet in an edge need no special case.
//
// A triangle of a curved face is not the face. How far the face lies above the middle of each edge
// is measured, and the quadratic through the three goes into the sum. What is left is `rest`. The
// error is what the rests can add up to where two surfaces come closer than they tell apart. Where
// that is too much, the triangles there are cut in four, on the faces, and the sum is taken again.
// Over some thousand random pairs of solids whose common is known, the most it said too much was
// 0.014 mm^3. It can be off by more than its error where a curved face passes a flat one at a small
// gap: the bulge of a triangle that stands steep to w reaches far along w, and across the gap. So it
// is no judge of contacts and gaps (`interference`, `clearance`), only of what a volume counts twice,
// which such an amount does not change; or it is asked along several directions, as no triangle stands
// steep to all of them (triangle_bodies.cpp). It can also miss a round edge that reaches into the other
// solid between two corners of its triangles, by less than they leave out there (`COARSEST` at most).
// The kernel does not lose such a common: an edge that enters a face is what it looks for first.

#include "src/overlap.h"

#include "src/shim.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <numeric>
#include <utility>
#include <vector>

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <ElSLib.hxx>
#include <IMeshTools_Parameters.hxx>
#include <GeomAdaptor_Surface.hxx>
#include <Geom_Surface.hxx>
#include <Poly_Triangulation.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Vertex.hxx>
#include <gp_Trsf.hxx>

namespace datum_occt {

// No surface is known better than this (mm): the kernel joins what is closer than 1e-7.
static constexpr double LEAST_REST = 1e-6;

// One triangle, counterclockwise seen from outside, and the face above it.
struct Patch {
  std::array<gp_XYZ, 3> at;
  // How far the face lies outside the middle of edge 0-1, 1-2 and 2-0.
  std::array<double, 3> bulge{0.0, 0.0, 0.0};
  double own = LEAST_REST;   // how far the solid may be from the face
  double rest = LEAST_REST;  // how far it may be from the quadratic through these
  double lean = 0.0;         // the same, where a line meets it askew: times 1 / cos
  int face = -1;  // of a curved face: its surface in `Skin::surfaces`, and where on it the
  std::array<gp_XY, 3> uv;  // corners lie
};

// The closed surface of one solid, or of faces that make none, where its TShape stands.
struct Skin {
  std::vector<Patch> patches;
  std::vector<Handle(Geom_Surface)> surfaces;
  double open = 0.0;  // the area (mm^2) by which it does not close
  double off = 0.0;   // how far (mm^3) its volume is from the kernel's beyond both errors
  bool usable = false;
  bool sheet = false;  // it is open
};

namespace {

constexpr double INF = std::numeric_limits<double>::infinity();

// How fine the triangles are: a part of the shape's size, between two bounds (mm), and the turn
// (rad) one of them may take.
constexpr double FINE = 1e-3, FINEST = 0.01, COARSEST = 0.05, TURN = 0.5;

// The surface of what two shapes share is to be known to within this (mm): a shape may deviate as
// much from its own surface (`BOOLEAN_SIDE_TOL`).
constexpr double SHARP = 1e-3;

// How often a triangle is cut in four, and how many there may be of one body. (Each cut leaves an
// eighth of what is not known. Two spheres in one place take three.)
constexpr int MOST_CUTS = 4;
constexpr std::size_t MOST_TRIANGLES = 400000;
// Nor may a measurement take more than some seconds and some 100 MB: then nothing is told.
constexpr std::size_t MOST_ENTRIES = 20000000;
constexpr double MOST_VISITS = 5e8;

// The point of the surface `s` nearest to `p`, or where that has no formula the one at `uv`.
gp_XYZ on_surface(const GeomAdaptor_Surface& s, const gp_XYZ& p, const gp_XY& uv) {
  double u = uv.X(), v = uv.Y();
  gp_Pnt foot;
  const auto nearest = [&](const auto& surface) {
    ElSLib::Parameters(surface, gp_Pnt(p), u, v);
    foot = ElSLib::Value(u, v, surface);
  };
  switch (s.GetType()) {
    case GeomAbs_Plane: nearest(s.Plane()); break;
    case GeomAbs_Cylinder: nearest(s.Cylinder()); break;
    case GeomAbs_Cone: nearest(s.Cone()); break;
    case GeomAbs_Sphere: nearest(s.Sphere()); break;
    case GeomAbs_Torus: nearest(s.Torus()); break;
    default: s.D0(u, v, foot);
  }
  return foot.XYZ();
}

// How far the face lies above the triangle of `patch`: `bulge`, `rest` and `lean`, from the points
// of the face at the middle of the edges and of the triangle.
void bend(Patch& patch, const GeomAdaptor_Surface& surface) {
  gp_XYZ normal = (patch.at[1] - patch.at[0]).Crossed(patch.at[2] - patch.at[0]);
  const double twice = normal.Modulus();
  normal /= twice;
  // A point of the face at the coordinates `c` of the triangle lies above others, as unevenly as
  // the surface runs: where, and how high.
  struct Seen {
    std::array<double, 3> terms;  // 4 l0 l1, 4 l1 l2, 4 l2 l0 there: what each bulge adds
    double height;
  };
  const auto see = [&](double a, double b, double c) {
    const gp_XYZ p = patch.at[0] * a + patch.at[1] * b + patch.at[2] * c;
    const gp_XYZ q = on_surface(surface, p, patch.uv[0] * a + patch.uv[1] * b + patch.uv[2] * c);
    const double x = (patch.at[1] - q).Crossed(patch.at[2] - q).Dot(normal) / twice;
    const double y = (patch.at[2] - q).Crossed(patch.at[0] - q).Dot(normal) / twice;
    const double z = 1.0 - x - y;
    return Seen{{4.0 * x * y, 4.0 * y * z, 4.0 * z * x}, (q - patch.at[0]).Dot(normal)};
  };
  const std::array<Seen, 3> sides{see(0.5, 0.5, 0.0), see(0.0, 0.5, 0.5), see(0.5, 0.0, 0.5)};
  const auto row = [&](int k) {
    return gp_XYZ(sides[k].terms[0], sides[k].terms[1], sides[k].terms[2]);
  };
  // The bulges that give the three heights.
  const double det = row(0).Dot(row(1).Crossed(row(2)));
  double most = 0.0, slope = 0.0;
  if (std::fabs(det) > 0.1) {
    const gp_XYZ bulge = (row(1).Crossed(row(2)) * sides[0].height +
                          row(2).Crossed(row(0)) * sides[1].height +
                          row(0).Crossed(row(1)) * sides[2].height) / det;
    patch.bulge = {bulge.X(), bulge.Y(), bulge.Z()};
  }
  for (int k = 0; k < 3; ++k) {
    most = std::max({most, std::fabs(patch.bulge[k]), std::fabs(sides[k].height)});
    slope = std::max(slope, std::fabs(patch.bulge[k]) /
                                std::max((patch.at[(k + 1) % 3] - patch.at[k]).Modulus(),
                                         LEAST_REST));
  }
  const auto missed = [&](const Seen& seen) {
    return std::fabs(seen.height - patch.bulge[0] * seen.terms[0] -
                     patch.bulge[1] * seen.terms[1] - patch.bulge[2] * seen.terms[2]);
  };
  const double third = 1.0 / 3.0;
  double off = missed(see(third, third, third));
  if (surface.GetType() > GeomAbs_Torus) {
    // A free-form face may bend more towards one end, which no middle shows.
    off = std::max({off, missed(see(0.75, 0.25, 0.0)), missed(see(0.0, 0.75, 0.25)),
                    missed(see(0.25, 0.0, 0.75))});
  }
  for (const Seen& side : sides) {
    off = std::max(off, missed(side));  // (where the three do not tell the bulges)
  }
  patch.rest += off + 0.02 * most;
  // Seen askew, a point of the face lies beside the point of the triangle below it, by its height,
  // and the face is as much higher or lower there as it is inclined to the triangle (by 4 `slope`
  // at an edge, where the height is 0; the product is largest between).
  patch.lean = 1.6 * most * slope;
}

// The largest tolerance of the edges and corners of `face`.
double loosest_end(const TopoDS_Face& face) {
  double tol = 0.0;
  for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next()) {
    tol = std::max(tol, BRep_Tool::Tolerance(TopoDS::Edge(ex.Current())));
  }
  for (TopExp_Explorer ex(face, TopAbs_VERTEX); ex.More(); ex.Next()) {
    tol = std::max(tol, BRep_Tool::Tolerance(TopoDS::Vertex(ex.Current())));
  }
  return tol;
}

// The triangles of the faces of `shape`. False when a face has none.
bool cut_up(const TopoDS_Shape& shape, Skin& skin) {
  std::vector<Patch>& out = skin.patches;
  bool facets = true;
  for (TopExp_Explorer ex(shape, TopAbs_FACE); facets && ex.More(); ex.Next()) {
    const TopoDS_Face& face = TopoDS::Face(ex.Current());
    Patch p;
    facets = facet(face, p.at);
    p.rest = p.own = std::max({LEAST_REST, BRep_Tool::Tolerance(face), loosest_end(face)});
    out.push_back(p);
  }
  if (facets) {
    return true;
  }
  out.clear();
  Bnd_Box box;
  BRepBndLib::Add(shape, box);
  if (box.IsVoid() || box.IsOpen()) {
    return false;
  }
  // The mesh goes into the faces: into those of a copy (of the topology alone).
  const TopoDS_Shape copy = BRepBuilderAPI_Copy(shape, Standard_False, Standard_False).Shape();
  IMeshTools_Parameters params;
  params.Deflection = std::clamp(FINE * std::sqrt(box.SquareExtent()), FINEST, COARSEST);
  params.Angle = TURN;
  params.Relative = Standard_False;
  params.InParallel = Standard_False;
  BRepMesh_IncrementalMesh mesher(copy, params);
  for (TopExp_Explorer ex(copy, TopAbs_FACE); ex.More(); ex.Next()) {
    const TopoDS_Face& face = TopoDS::Face(ex.Current());
    TopLoc_Location loc;
    const Handle(Poly_Triangulation) mesh = BRep_Tool::Triangulation(face, loc);
    if (mesh.IsNull() || !mesh->HasUVNodes()) {
      return false;
    }
    const gp_Trsf place = loc.Transformation();
    const Handle(Geom_Surface) geometry = BRep_Tool::Surface(face);
    if (geometry.IsNull()) {
      return false;
    }
    const GeomAdaptor_Surface surface(geometry);
    const bool flat = surface.GetType() == GeomAbs_Plane;
    const double own = std::max(LEAST_REST, BRep_Tool::Tolerance(face));
    if (!flat) {
      skin.surfaces.push_back(geometry);
    }
    // The corners of the triangles at an edge lie on the edge, which may leave the surface.
    const bool loose = loosest_end(face) > 1e-5;
    for (int i = 1; i <= mesh->NbTriangles(); ++i) {
      std::array<int, 3> n;
      mesh->Triangle(i).Get(n[0], n[1], n[2]);
      if (face.Orientation() == TopAbs_REVERSED) {
        std::swap(n[1], n[2]);
      }
      Patch p;
      std::array<gp_XY, 3> uv;
      for (int k = 0; k < 3; ++k) {
        p.at[k] = mesh->Node(n[k]).Transformed(place).XYZ();
        uv[k] = mesh->UVNode(n[k]).XY();
      }
      if (!((p.at[1] - p.at[0]).Crossed(p.at[2] - p.at[0]).Modulus() > 0.0)) {
        continue;
      }
      p.rest = p.own = own;
      if (!flat) {
        p.face = static_cast<int>(skin.surfaces.size()) - 1;
        p.uv = uv;
        bend(p, surface);
      }
      if (loose) {
        double end = 0.0;
        for (int k = 0; k < 3; ++k) {
          end = std::max(end, (on_surface(surface, p.at[k], uv[k]) - p.at[k]).Modulus());
        }
        p.rest += end;
        p.own += end;
      }
      out.push_back(p);
    }
  }
  return true;
}

std::shared_ptr<const Skin> make_skin(const TopoDS_Shape& shape) {
  auto skin = std::make_shared<Skin>();
  if (!cut_up(shape, *skin)) {
    return skin;
  }
  double volume = 0.0, error = 0.0, area = 0.0;
  gp_XYZ sum(0.0, 0.0, 0.0);
  // (From a corner of it: far from the origin the sum would be lost in the rounding.)
  const gp_XYZ from = skin->patches.empty() ? gp_XYZ() : skin->patches.front().at[0];
  for (const Patch& p : skin->patches) {
    const gp_XYZ twice = (p.at[1] - p.at[0]).Crossed(p.at[2] - p.at[0]);
    const double here = 0.5 * twice.Modulus();
    volume += (p.at[0] - from).Dot(twice) / 6.0 +
              here * (p.bulge[0] + p.bulge[1] + p.bulge[2]) / 3.0;
    error += here * p.rest;
    area += here;
    sum += twice * 0.5;
  }
  skin->open = sum.Modulus();
  const Integral exact = volume_integral(shape);
  skin->sheet = !std::isfinite(exact.error) || skin->open > 1e-4 * area;
  if (skin->sheet) {
    return skin;
  }
  // (A feature that no triangle and no point of the measurement met shows here.)
  skin->off = std::max(0.0, std::fabs(volume - exact.value) - error - exact.error);
  skin->usable = skin->off <= 0.01 * std::fabs(exact.value);
  if (volume < 0.0 && shape.ShapeType() == TopAbs_SOLID) {
    // A solid turned inside out holds what it bounds.
    for (Patch& p : skin->patches) {
      std::swap(p.at[1], p.at[2]);
      std::swap(p.uv[1], p.uv[2]);
      std::swap(p.bulge[0], p.bulge[2]);
      for (double& b : p.bulge) {
        b = -b;
      }
    }
  }
  return skin;
}

// ---- the sum over the pairs of triangles ---------------------------------------------------

// The directions u, v and w: turned so that no wall of a usual part stands upright along w, where
// it would cover nothing.
using Frame = std::array<gp_XYZ, 3>;
const Frame& frame(Along along) {
  static const std::array<Frame, 3> all = [] {
    std::array<Frame, 3> out;
    for (int k = 0; k < 3; ++k) {
      // (X, Y and Z change places.)
      const auto turned = [&](double x, double y, double z) {
        const double c[3] = {x, y, z};
        return gp_XYZ(c[k], c[(k + 1) % 3], c[(k + 2) % 3]);
      };
      const gp_XYZ w = turned(0.38196601, 0.27639320, 0.88167787).Normalized();
      const gp_XYZ u = turned(0.92387953, -0.31783725, 0.21356).Crossed(w).Normalized();
      out[k] = {u, w.Crossed(u), w};
    }
    return out;
  }();
  return all[static_cast<std::size_t>(along)];
}

struct Point {
  double u, v;
};

Point middle(const Point& a, const Point& b) { return {0.5 * (a.u + b.u), 0.5 * (a.v + b.v)}; }

// A convex polygon, counterclockwise. A triangle cut to a box has at most 8 corners, and two of
// those cut to each other and between two lines at most 20.
struct Polygon {
  int n = 0;
  std::array<Point, 24> at;

  // Keeps what lies where a * u + b * v + c >= 0.
  void cut(double a, double b, double c) {
    std::array<double, 24> d;
    bool all = true, none = true;
    for (int k = 0; k < n; ++k) {
      d[k] = a * at[k].u + b * at[k].v + c;
      all = all && d[k] >= 0.0;
      none = none && d[k] <= 0.0;
    }
    if (all) {
      return;
    }
    if (none) {
      n = 0;
      return;
    }
    Polygon out;
    for (int k = 0; k < n; ++k) {
      const int l = k + 1 == n ? 0 : k + 1;
      if (d[k] >= 0.0) {
        out.at[out.n++] = at[k];
      }
      if ((d[k] > 0.0 && d[l] < 0.0) || (d[k] < 0.0 && d[l] > 0.0)) {
        const double t = d[k] / (d[k] - d[l]);
        out.at[out.n++] = {at[k].u + t * (at[l].u - at[k].u), at[k].v + t * (at[l].v - at[k].v)};
      }
    }
    *this = out;
  }
};

using Triangle = std::array<Point, 3>;

double area_of(const Triangle& t) {
  return 0.5 * ((t[1].u - t[0].u) * (t[2].v - t[0].v) - (t[2].u - t[0].u) * (t[1].v - t[0].v));
}

// One body where it stands.
struct Placed {
  std::shared_ptr<const Skin> skin;
  std::vector<Patch> cut;                 // the patches, once those in doubt are cut finer
  std::vector<std::array<gp_XYZ, 3>> at;  // the corners of the patches, along u, v and w
  std::vector<char> doubted;              // those to cut next
  std::array<double, 3> lo{INF, INF, INF}, hi{-INF, -INF, -INF};
  double most = 0.0;  // no face is further from its triangle
  Bnd_Box box;        // of the corners, along the axes of the world
  gp_Trsf stand;      // from where the skin is to where the body stands
  gp_XYZ from;        // the point all of the above is measured from, one for both shapes
  const Frame* axes;  // u, v and w

  const std::vector<Patch>& patches() const { return cut.empty() ? skin->patches : cut; }

  void add(const Patch& p) {
    std::array<gp_XYZ, 3> corners;
    for (int k = 0; k < 3; ++k) {
      gp_XYZ x = p.at[k];
      stand.Transforms(x);
      x -= from;
      box.Add(gp_Pnt(x));
      for (int c = 0; c < 3; ++c) {
        const double q = x.Dot((*axes)[c]);
        corners[k].SetCoord(c + 1, q);
        lo[c] = std::min(lo[c], q);
        hi[c] = std::max(hi[c], q);
      }
      most = std::max(most, 4.0 / 3.0 * std::fabs(p.bulge[k]) + p.rest);
    }
    at.push_back(corners);
    doubted.push_back(0);
  }
};

Placed place(const TopoDS_Shape& body, std::shared_ptr<const Skin> skin, const gp_XYZ& from,
             const Frame& axes) {
  Placed out;
  out.axes = &axes;
  out.from = from;
  out.stand = body.Location().Transformation();
  out.skin = std::move(skin);
  for (const Patch& p : out.skin->patches) {
    out.add(p);
  }
  return out;
}

// Cuts the triangles in doubt in four, with the new corners on their face. False when there is none,
// or too many. What lies between an edge and the point of the face above its middle is a triangle
// too: it closes the surface where the neighbour stays whole, and where that is cut as well, the two
// that face each other there add up to nothing.
bool cut_doubted(Placed& body) {
  const std::vector<Patch>& patches = body.patches();
  const std::size_t before = patches.size();
  const auto doubted = std::count(body.doubted.begin(), body.doubted.end(), 1);
  if (before + 7 * static_cast<std::size_t>(doubted) > MOST_TRIANGLES) {
    return false;
  }
  Placed out;
  out.stand = body.stand;
  out.from = body.from;
  out.axes = body.axes;
  out.skin = body.skin;
  const auto keep = [&](const Patch& p) {
    out.cut.push_back(p);
    out.add(p);
  };
  std::map<int, GeomAdaptor_Surface> faces;
  for (std::size_t i = 0; i < before; ++i) {
    const Patch& p = patches[i];
    if (!body.doubted[i]) {
      keep(p);
      continue;
    }
    const auto at_face = faces.try_emplace(p.face, body.skin->surfaces[p.face]).first;
    const GeomAdaptor_Surface& face = at_face->second;
    std::array<gp_XYZ, 3> middle;
    std::array<gp_XY, 3> uv;
    for (int k = 0; k < 3; ++k) {
      const int l = (k + 1) % 3;
      uv[k] = (p.uv[k] + p.uv[l]) * 0.5;
      middle[k] = on_surface(face, (p.at[k] + p.at[l]) * 0.5, uv[k]);
    }
    const auto add = [&](const std::array<gp_XYZ, 3>& at, const std::array<gp_XY, 3>& where,
                         bool curved) {
      if (!((at[1] - at[0]).Crossed(at[2] - at[0]).Modulus() > 0.0)) {
        return;
      }
      Patch part;
      part.at = at;
      part.rest = p.own;
      part.own = p.own;
      if (curved) {
        part.face = p.face;
        part.uv = where;
        bend(part, face);
      }
      keep(part);
    };
    for (int k = 0; k < 3; ++k) {
      const int l = (k + 1) % 3, m = (k + 2) % 3;
      add({p.at[k], middle[k], middle[m]}, {p.uv[k], uv[k], uv[m]}, true);
      add({p.at[k], p.at[l], middle[k]}, {}, false);
    }
    add(middle, uv, true);
  }
  const bool any = out.cut.size() > before;
  body = std::move(out);
  return any;
}

// What is seen of one triangle along w, inside the box that is looked at.
struct Tile {
  Polygon outline;
  double umin, umax, vmin, vmax;
  gp_XYZ normal;                // outward, along u, v and w
  double sign;                  // 1 where it faces up, -1 where it faces down
  double a, b, c;               // its plane: w = a u + b v + c
  bool lid = false;             // the part above the box, laid onto it: nothing there is near it
  bool curved = false;
  std::array<double, 3> l0, l1; // the barycentric coordinates 0 and 1, as a u + b v + c
  std::array<double, 3> bulge;  // all heights from here on along w
  double up;                    // the length along w of a height of 1, and the area seen as 1
  double most;                  // the face is no further from the plane
  double rest;                  // `Patch::rest` and `lean`: heights as they are, not along w
  const Patch* patch;
  std::size_t index;            // its triangle

  double height(const Point& p) const {
    double w = a * p.u + b * p.v + c;
    if (curved) {
      const double x = l0[0] * p.u + l0[1] * p.v + l0[2];
      const double y = l1[0] * p.u + l1[1] * p.v + l1[2];
      const double z = 1.0 - x - y;
      w += 4.0 * (bulge[0] * x * y + bulge[1] * y * z + bulge[2] * z * x);
    }
    return w;
  }
};

// What lies below the lower one of two tiles, and where each of them is that one.
struct Below {
  double volume = 0.0;
  gp_XYZ moment;            // of the volume, along u, v and w
  double error = 0.0;
  double p = 0.0, q = 0.0;  // the areas, seen along w
  double close = 0.0;       // the area where the two are too close to tell, not as it is seen
};

// Adds what lies between `floor` and the heights `top` over a triangle of the area `area`, given at
// the middles `at` of its sides: exactly, as those give the integral of a quadratic (the moment of what
// lies below a curved face is only near).
void add_column(double area, const std::array<Point, 3>& at, const std::array<double, 3>& top,
                double floor, Below& out) {
  for (int k = 0; k < 3; ++k) {
    const double here = area / 3.0 * (top[k] - floor);
    out.volume += here;
    out.moment += gp_XYZ(at[k].u, at[k].v, 0.5 * (top[k] + floor)) * here;
  }
}

// Adds what lies below `tile` and above `floor` over the triangle `t`; returns the area.
double add_below(const Tile& tile, const Triangle& t, double floor, Below& out) {
  const double area = area_of(t);
  const std::array<Point, 3> at{middle(t[0], t[1]), middle(t[1], t[2]), middle(t[2], t[0])};
  add_column(area, at, {tile.height(at[0]), tile.height(at[1]), tile.height(at[2])}, floor, out);
  return area;
}

// What is not known of two tiles where they come close, as heights along w.
struct Doubt {
  double slack;  // the one that is lower by more than this is the lower one
  double error;  // of what lies below the lower one, else
};
Doubt doubt(const Tile& p, const Tile& q) {
  const double up = std::max(p.up, q.up);
  if (std::fabs(p.normal.Dot(q.normal)) > 0.7) {
    const double rest = (p.rest + q.rest) * up;
    return {rest, rest};
  }
  // Where the two cross at an angle, their bulges change the volume by their square alone, however
  // steep one of them stands.
  const double most = p.most / p.up + q.most / q.up;
  return {most * std::min(p.up, q.up), most * up};
}

// The same for the lower one of `p` and `q`, where the two come close: `t` is cut in four until
// one of them is the lower one all over it for certain, or until both may be, all over it.
void add_lower(const Tile& p, const Tile& q, const Triangle& t, double floor, const Doubt& doubt,
               int cuts, Below& out) {
  const double slack = doubt.slack;
  const std::array<Point, 6> at{t[0], t[1], t[2], middle(t[0], t[1]), middle(t[1], t[2]),
                                middle(t[2], t[0])};
  std::array<double, 6> low;
  double least = INF, most = -INF;  // of q over p
  for (int k = 0; k < 6; ++k) {
    const double wp = p.height(at[k]), wq = q.height(at[k]);
    low[k] = std::min(wp, wq);
    least = std::min(least, wq - wp);
    most = std::max(most, wq - wp);
  }
  const bool told = least > slack || most < -slack, open = least > -slack && most < slack;
  if (!told && !open && cuts > 0) {
    for (const Triangle& part : {Triangle{at[0], at[3], at[5]}, Triangle{at[3], at[1], at[4]},
                                 Triangle{at[5], at[4], at[2]}, Triangle{at[3], at[4], at[5]}}) {
      add_lower(p, q, part, floor, doubt, cuts - 1, out);
    }
    return;
  }
  const double area = area_of(t);
  add_column(area, {at[3], at[4], at[5]}, {low[3], low[4], low[5]}, floor, out);
  (least + most > 0.0 ? out.p : out.q) += area;
  if (!told) {
    out.error += area * (doubt.error + std::max(0.0, std::min(most, -least)));
    out.close += area * std::max(p.up, q.up);
  }
}

// The tiles of `body` in the box from `lo` to `hi`, those that `wanted` takes by their extent along
// u and v. What lies below the box counts for nothing.
template <class Wanted>
std::vector<Tile> tiles_in(const Placed& body, const std::array<double, 3>& lo,
                           const std::array<double, 3>& hi, const Wanted& wanted) {
  std::vector<Tile> out;
  const auto keep = [&](Tile& t) {
    if (t.outline.n < 3) {
      return;
    }
    t.umin = t.vmin = INF;
    t.umax = t.vmax = -INF;
    for (int k = 0; k < t.outline.n; ++k) {
      t.umin = std::min(t.umin, t.outline.at[k].u);
      t.umax = std::max(t.umax, t.outline.at[k].u);
      t.vmin = std::min(t.vmin, t.outline.at[k].v);
      t.vmax = std::max(t.vmax, t.outline.at[k].v);
    }
    out.push_back(t);
  };
  for (std::size_t i = 0; i < body.at.size(); ++i) {
    const std::array<gp_XYZ, 3>& q = body.at[i];
    const auto [u0, u1] = std::minmax({q[0].X(), q[1].X(), q[2].X()});
    const auto [v0, v1] = std::minmax({q[0].Y(), q[1].Y(), q[2].Y()});
    const auto [w0, w1] = std::minmax({q[0].Z(), q[1].Z(), q[2].Z()});
    if (u1 <= lo[0] || u0 >= hi[0] || v1 <= lo[1] || v0 >= hi[1] || w1 <= lo[2] ||
        !wanted(u0, u1, v0, v1)) {
      continue;
    }
    const gp_XYZ n = (q[1] - q[0]).Crossed(q[2] - q[0]);
    if (std::fabs(n.Z()) <= 1e-12 * n.Modulus()) {
      continue;  // upright: nothing is seen of it
    }
    const Patch& patch = body.patches()[i];
    const double up = n.Modulus() / n.Z();  // of a height outside: down, where it faces down
    Tile t;
    t.patch = &patch;
    t.index = i;
    t.normal = n / n.Modulus();
    t.sign = n.Z() > 0.0 ? 1.0 : -1.0;
    t.a = -n.X() / n.Z();
    t.b = -n.Y() / n.Z();
    t.c = q[0].Z() - t.a * q[0].X() - t.b * q[0].Y();
    t.up = std::fabs(up);
    double bulge = 0.0;
    for (int k = 0; k < 3; ++k) {
      t.bulge[k] = patch.bulge[k] * up;
      bulge = std::max(bulge, std::fabs(t.bulge[k]));
    }
    t.curved = bulge > 0.0;
    t.most = 4.0 / 3.0 * bulge + patch.rest * t.up;
    t.rest = patch.rest + std::min(patch.lean * t.up, 4.0 / 3.0 * bulge / t.up);
    // The coordinate that is 1 at corner k and 0 at the other two.
    const auto coordinate = [&](int k) -> std::array<double, 3> {
      const gp_XYZ &x = q[k], &y = q[(k + 1) % 3], &z = q[(k + 2) % 3];
      const double a = (y.Y() - z.Y()) / n.Z(), b = (z.X() - y.X()) / n.Z();
      return {a, b, 1.0 - a * x.X() - b * x.Y()};
    };
    t.l0 = coordinate(0);
    t.l1 = coordinate(1);
    t.outline.n = 3;
    for (int k = 0; k < 3; ++k) {
      const gp_XYZ& corner = q[n.Z() > 0.0 ? k : 2 - k];
      t.outline.at[k] = {corner.X(), corner.Y()};
    }
    t.outline.cut(1.0, 0.0, -lo[0]);
    t.outline.cut(-1.0, 0.0, hi[0]);
    t.outline.cut(0.0, 1.0, -lo[1]);
    t.outline.cut(0.0, -1.0, hi[1]);
    t.outline.cut(t.a, t.b, t.c - lo[2]);
    if (w1 > hi[2]) {
      Tile lid = t;
      lid.outline.cut(t.a, t.b, t.c - hi[2]);
      lid.lid = true;
      lid.curved = false;
      lid.a = lid.b = 0.0;
      lid.c = hi[2];
      lid.rest = lid.most = 0.0;
      keep(lid);
      t.outline.cut(-t.a, -t.b, hi[2] - t.c);
    }
    keep(t);
  }
  return out;
}

// The tiles that reach into each cell of a grid of `n` by `n` over a part of the plane.
struct Grid {
  int n;
  double u, v, du, dv;
  std::vector<std::vector<int>> cells;

  Grid(const std::vector<Tile>& tiles, std::size_t size) {
    double u1 = -INF, v1 = -INF;
    u = v = INF;
    for (const Tile& t : tiles) {
      u = std::min(u, t.umin);
      v = std::min(v, t.vmin);
      u1 = std::max(u1, t.umax);
      v1 = std::max(v1, t.vmax);
    }
    n = std::clamp(static_cast<int>(std::sqrt(0.5 * static_cast<double>(size))), 1, 256);
    const double wide = u1 - u, high = v1 - v;
    // (Long thin tiles, the fan of a round end face, would reach into most cells each.)
    for (;; n /= 2) {
      du = std::max(wide / n, 1e-9);
      dv = std::max(high / n, 1e-9);
      if (n < 2 || entries(tiles) <= 8 * tiles.size() + 1000000) {
        break;
      }
    }
    fill(tiles);
  }
  // Fewer cells, `n` by `n`, over the same part of the plane, none filled.
  Grid(const Grid& finer, int n)
      : n(n), u(finer.u), v(finer.v), du(finer.du * finer.n / n), dv(finer.dv * finer.n / n) {}

  // How many pairs of one of `ps` and one of `qs` meet in a cell.
  double visits(const std::vector<Tile>& ps, const std::vector<Tile>& qs) const {
    if (entries(ps) + entries(qs) > MOST_ENTRIES) {
      return INF;
    }
    const std::vector<double> p = counts(ps), q = counts(qs);
    return std::inner_product(p.begin(), p.end(), q.begin(), 0.0);
  }
  std::vector<double> counts(const std::vector<Tile>& tiles) const {
    std::vector<double> out(static_cast<std::size_t>(n) * n, 0.0);
    each(tiles, [&](std::size_t cell, int) { out[cell] += 1.0; });
    return out;
  }
  // How many entries `fill` makes.
  std::size_t entries(const std::vector<Tile>& tiles) const {
    std::size_t sum = 0;
    for (const Tile& t : tiles) {
      sum += static_cast<std::size_t>(column(t.umax) - column(t.umin) + 1) *
             static_cast<std::size_t>(row(t.vmax) - row(t.vmin) + 1);
    }
    return sum;
  }
  void fill(const std::vector<Tile>& tiles) {
    cells.assign(static_cast<std::size_t>(n) * n, {});
    each(tiles, [&](std::size_t cell, int i) { cells[cell].push_back(i); });
  }
  // Every cell that one of `tiles` reaches into, with its index.
  template <class Use>
  void each(const std::vector<Tile>& tiles, const Use& use) const {
    for (std::size_t i = 0; i < tiles.size(); ++i) {
      const Tile& t = tiles[i];
      for (int x = column(t.umin); x <= column(t.umax); ++x) {
        for (int y = row(t.vmin); y <= row(t.vmax); ++y) {
          use(static_cast<std::size_t>(x) * n + y, static_cast<int>(i));
        }
      }
    }
  }
  int column(double x) const {
    return static_cast<int>(std::clamp((x - u) / du, 0.0, n - 1.0));
  }
  int row(double y) const { return static_cast<int>(std::clamp((y - v) / dv, 0.0, n - 1.0)); }
  bool holds(double u0, double u1, double v0, double v1) const {
    if (u1 < u || v1 < v || u0 > u + n * du || v0 > v + n * dv) {
      return false;
    }
    for (int x = column(u0); x <= column(u1); ++x) {
      for (int y = row(v0); y <= row(v1); ++y) {
        if (!cells[static_cast<std::size_t>(x) * n + y].empty()) {
          return true;
        }
      }
    }
    return false;
  }
};

// What two bodies hold together.
struct Shared {
  double volume = 0.0, error = 0.0;
  gp_XYZ moment;       // of the volume, along u, v and w
  double close = 0.0;  // the area of the places where the two come too close to tell
  double area = 0.0;   // of those and of the surface of what is shared
  bool open = false;   // one of those that meet is an open surface

  // The centre of mass, where the bodies were measured from `from` along `axes`.
  gp_XYZ centre(const gp_XYZ& from, const Frame& axes) const {
    gp_XYZ out = from;
    for (int c = 0; c < 3; ++c) {
      out += axes[c] * (moment.Coord(c + 1) / volume);
    }
    return out;
  }
};

// Adds what `a` and `b` share, and marks the triangles that leave it in doubt.
void add_shared(Placed& a, Placed& b, Shared& out) {
  // It lies in the box that both reach into, along the axes of the world and along u, v and w.
  const double room = 2.0 * (a.most + b.most);
  std::array<double, 6> p, q;
  a.box.Get(p[0], p[1], p[2], p[3], p[4], p[5]);
  b.box.Get(q[0], q[1], q[2], q[3], q[4], q[5]);
  std::array<double, 3> lo, hi;
  for (int c = 0; c < 3; ++c) {
    double from = 0.0, to = 0.0;
    for (int k = 0; k < 3; ++k) {
      const double d = (*a.axes)[c].Coord(k + 1);
      const double x = std::max(p[k], q[k]) - room, y = std::min(p[k + 3], q[k + 3]) + room;
      if (!(x < y)) {
        return;
      }
      from += std::min(d * x, d * y);
      to += std::max(d * x, d * y);
    }
    lo[c] = std::max({a.lo[c] - room, b.lo[c] - room, from});
    hi[c] = std::min({a.hi[c] + room, b.hi[c] + room, to});
    if (!(lo[c] < hi[c])) {
      return;
    }
  }
  const bool a_first = a.at.size() <= b.at.size();
  Placed &few = a_first ? a : b, &many = a_first ? b : a;
  const std::vector<Tile> ps =
      tiles_in(few, lo, hi, [](double, double, double, double) { return true; });
  if (ps.empty()) {
    return;
  }
  Grid grid(ps, std::max(ps.size(), many.at.size()));
  const std::vector<Tile> qs =
      tiles_in(many, lo, hi, [&](double u0, double u1, double v0, double v1) {
        return grid.holds(u0, u1, v0, v1);
      });
  // (The long triangles of a round end face reach into most cells: the more there are, the more
  // often each pair of them meets.)
  double visits = grid.visits(ps, qs);
  const int finest = grid.n;
  for (int n = finest / 2; n > 0; n /= 2) {
    Grid coarser(grid, n);
    const double fewer = coarser.visits(ps, qs);
    if (fewer < visits) {
      visits = fewer;
      grid = std::move(coarser);
    } else if (visits <= MOST_VISITS) {
      break;
    }
  }
  if (visits > MOST_VISITS) {
    out.error = INF;  // too much work to say: not told
    return;
  }
  if (grid.n != finest) {
    grid.fill(ps);
  }
  const std::vector<std::vector<int>> in_p = std::move(grid.cells);
  grid.fill(qs);
  double volume = 0.0, error = 0.0, rest = 0.0, area = 0.0, close = 0.0, gross = 0.0;
  gp_XYZ moment;
  for (int x = 0; x < grid.n; ++x) {
    for (int y = 0; y < grid.n; ++y) {
      const std::size_t cell = static_cast<std::size_t>(x) * grid.n + y;
      for (const int i : in_p[cell]) {
        const Tile& p = ps[i];
        for (const int j : grid.cells[cell]) {
          const Tile& q = qs[j];
          const double u = std::max(p.umin, q.umin), v = std::max(p.vmin, q.vmin);
          // (A pair that meets in several cells counts in the first. Above the box ends one body.)
          if (u >= std::min(p.umax, q.umax) || v >= std::min(p.vmax, q.vmax) ||
              grid.column(u) != x || grid.row(v) != y || (p.lid && q.lid)) {
            continue;
          }
          Polygon both = p.outline;
          for (int k = 0; k < q.outline.n && both.n > 0; ++k) {
            const Point& s = q.outline.at[k];
            const Point& t = q.outline.at[k + 1 == q.outline.n ? 0 : k + 1];
            both.cut(s.v - t.v, t.u - s.u, s.u * t.v - t.u * s.v);
          }
          if (both.n < 3) {
            continue;
          }
          // How far q lies above p.
          const double da = q.a - p.a, db = q.b - p.b, dc = q.c - p.c;
          const double near = p.most + q.most;
          Below below;
          const auto fan = [](const Polygon& polygon, const auto& use) {
            for (int k = 2; k < polygon.n; ++k) {
              use(Triangle{polygon.at[0], polygon.at[k - 1], polygon.at[k]});
            }
          };
          Polygon part = both;
          part.cut(da, db, dc - near);
          fan(part, [&](const Triangle& t) { below.p += add_below(p, t, lo[2], below); });
          part = both;
          part.cut(-da, -db, -dc - near);
          fan(part, [&](const Triangle& t) { below.q += add_below(q, t, lo[2], below); });
          both.cut(da, db, dc + near);
          both.cut(-da, -db, near - dc);
          const Doubt unsure = doubt(p, q);
          fan(both, [&](const Triangle& t) { add_lower(p, q, t, lo[2], unsure, 4, below); });
          const bool unclear = below.error > 0.2 * SHARP * below.close;
          if (p.patch->face >= 0 && (unclear || (below.p > 0.0 && p.patch->rest > 0.5 * SHARP))) {
            few.doubted[p.index] = 1;
          }
          if (q.patch->face >= 0 && (unclear || (below.q > 0.0 && q.patch->rest > 0.5 * SHARP))) {
            many.doubted[q.index] = 1;
          }
          volume += p.sign * q.sign * below.volume;
          moment += below.moment * (p.sign * q.sign);
          gross += std::fabs(below.volume);
          error += below.error;
          close += below.close;
          // Over the whole surface of q the signs leave what of p lies inside it, and the reverse.
          rest += q.sign * below.p * p.up * p.patch->rest + p.sign * below.q * q.up * q.patch->rest;
          area += q.sign * below.p * p.up + p.sign * below.q * q.up;
        }
      }
    }
  }
  out.volume += volume;
  out.moment += moment;
  out.error += error + std::fabs(rest) + a.skin->off + b.skin->off +
               (hi[2] - lo[2]) * (a.skin->open + b.skin->open) + 1e-14 * gross;
  out.close += close;
  out.area += std::fabs(area) + close;
}

// One body of the two shapes; `placed` is made when it meets one of the other shape.
struct Body {
  TopoDS_Shape shape;
  Bnd_Box box;
  std::unique_ptr<Placed> placed;
};

std::vector<Body> boxed(const TopoDS_Shape& s, const Bnd_Box* known) {
  std::vector<Body> out;
  if (known != nullptr) {
    out.push_back({s, *known, nullptr});
    return out;
  }
  for (const TopoDS_Shape& x : bodies_of(s)) {
    out.push_back({x, Bnd_Box(), nullptr});
    BRepBndLib::Add(x, out.back().box);
  }
  return out;
}

// What the bodies `a` and `b` hold together. An infinite error: one of those that meet cannot be
// measured.
Shared look(std::vector<Body>& a, std::vector<Body>& b, const gp_XYZ& from, const Frame& axes,
            Skins& skins) {
  Shared shared;
  for (Body& x : a) {
    for (Body& y : b) {
      if (x.box.IsOut(y.box)) {
        continue;
      }
      for (Body* body : {&x, &y}) {
        if (!body->placed) {
          body->placed =
              std::make_unique<Placed>(place(body->shape, skins.of(body->shape), from, axes));
        }
      }
      const Skin &p = *x.placed->skin, &q = *y.placed->skin;
      if (!p.usable || !q.usable) {
        shared.error = INF;
        shared.open = p.sheet || q.sheet;
        return shared;
      }
      add_shared(*x.placed, *y.placed, shared);
    }
  }
  return shared;
}

}  // namespace

std::vector<TopoDS_Shape> bodies_of(const TopoDS_Shape& s) {
  std::vector<TopoDS_Shape> out;
  for (TopExp_Explorer ex(s, TopAbs_SOLID); ex.More(); ex.Next()) {
    out.push_back(ex.Current());
  }
  TopExp_Explorer loose(s, TopAbs_FACE, TopAbs_SOLID);
  if (loose.More() && out.empty()) {
    out.push_back(s);
  } else if (loose.More()) {
    TopoDS_Compound faces;
    BRep_Builder builder;
    builder.MakeCompound(faces);
    for (; loose.More(); loose.Next()) {
      builder.Add(faces, loose.Current());
    }
    out.push_back(faces);
  }
  return out;
}

bool facet(const TopoDS_Face& face, std::array<gp_XYZ, 3>& at) {
  const BRepAdaptor_Surface surface(face, Standard_False);
  if (surface.GetType() != GeomAbs_Plane) {
    return false;
  }
  int n = 0;
  for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next(), ++n) {
    const TopoDS_Edge& edge = TopoDS::Edge(ex.Current());
    if (n == 3 || BRep_Tool::Degenerated(edge) ||
        BRepAdaptor_Curve(edge).GetType() != GeomAbs_Line) {
      return false;
    }
    at[n] = BRep_Tool::Pnt(TopExp::FirstVertex(edge, Standard_True)).XYZ();
  }
  if (n != 3) {
    return false;
  }
  const gp_Ax3 plane = surface.Plane().Position();
  gp_XYZ out = plane.XDirection().XYZ().Crossed(plane.YDirection().XYZ());
  if (face.Orientation() == TopAbs_REVERSED) {
    out.Reverse();
  }
  if ((at[1] - at[0]).Crossed(at[2] - at[0]).Dot(out) < 0.0) {
    std::swap(at[1], at[2]);
  }
  return true;
}

bool Skins::flat(const TopoDS_Shape& s) {
  for (const TopoDS_Shape& body : bodies_of(s)) {
    if (!of(body)->surfaces.empty()) {
      return false;
    }
  }
  return true;
}

std::shared_ptr<const Skin> Skins::of(const TopoDS_Shape& s) {
  // About 110 MB; whoever still looks at one of those let go keeps it.
  constexpr std::size_t MOST_PATCHES = 600000;
  std::shared_ptr<Entry> entry;
  {
    const std::lock_guard<std::mutex> lock(lock_);
    const auto known = made_.find(s.TShape().get());
    if (known != made_.end()) {
      entry = known->second;
    } else {
      // (Those of a shape that nobody else holds any more are never asked for again.)
      for (auto it = made_.begin(); it != made_.end();) {
        const Entry& other = *it->second;
        if (patches_ > MOST_PATCHES || other.shape.TShape()->GetRefCount() == 1) {
          patches_ -= other.patches;
          it = made_.erase(it);
        } else {
          ++it;
        }
      }
      entry = std::make_shared<Entry>();
      entry->shape = s.Located(TopLoc_Location()).Oriented(TopAbs_FORWARD);
      made_[s.TShape().get()] = entry;
    }
  }
  const std::lock_guard<std::mutex> making(entry->making);
  if (!entry->skin) {
    entry->skin = make_skin(entry->shape);
    const std::lock_guard<std::mutex> lock(lock_);
    const auto kept = made_.find(s.TShape().get());
    if (kept != made_.end() && kept->second == entry) {
      entry->patches = entry->skin->patches.size();
      patches_ += entry->patches;
    }
  }
  return entry->skin;
}

Overlap::Overlap(const TopoDS_Shape& a, const TopoDS_Shape& b, Skins& skins, Along along,
                 const Bnd_Box* a_box, const Bnd_Box* b_box) {
  const Frame& axes = frame(along);
  std::vector<Body> as = boxed(a, a_box), bs = boxed(b, b_box);
  // Measured from the middle of `a`: far from the origin, the rounding of the lines that the
  // triangles are cut along would be a volume.
  Bnd_Box all;
  for (const Body& body : as) {
    all.Add(body.box);
  }
  gp_XYZ from;
  if (!all.IsVoid() && !all.IsOpen()) {
    from = (all.CornerMin().XYZ() + all.CornerMax().XYZ()) * 0.5;
  }
  Shared shared = look(as, bs, from, axes, skins);
  // (1e-4 mm^3 is nothing in a volume.)
  const auto sharp = [&] { return shared.error <= SHARP * shared.area + 1e-4; };
  for (int cuts = 0; cuts < MOST_CUTS && std::isfinite(shared.error) && !sharp(); ++cuts) {
    bool finer = false;
    for (std::vector<Body>* side : {&as, &bs}) {
      for (Body& body : *side) {
        finer = (body.placed && cut_doubted(*body.placed)) || finer;
      }
    }
    if (!finer) {
      break;
    }
    shared = look(as, bs, from, axes, skins);
  }
  measured_ = {shared.volume, shared.error};
  surface_ = shared.area;
  open_ = shared.open;
  if (shared.volume != 0.0) {
    centre_ = shared.centre(from, axes);
  }
  told_ = sharp();
}

bool Overlap::can_be(double volume) const {
  // (Less than a cube of 0.01 mm is nothing.)
  return told_ && std::fabs(volume - measured_.value) <= measured_.error + 1e-6;
}

// The volume (mm^3) that can lie between the faces of `body` and its triangles, and in `other`, the
// box of the other shape: over each triangle no more than its area times the farthest the face is from
// it (`Tile::most`). Marks the triangles of curved faces it comes from.
static double between(Placed& body, const Bnd_Box& other) {
  std::array<double, 6> o;
  other.Get(o[0], o[1], o[2], o[3], o[4], o[5]);
  double sum = 0.0;
  const std::vector<Patch>& patches = body.patches();
  for (std::size_t i = 0; i < patches.size(); ++i) {
    const Patch& p = patches[i];
    const double bulge =
        std::max({std::fabs(p.bulge[0]), std::fabs(p.bulge[1]), std::fabs(p.bulge[2])});
    const double most = 4.0 / 3.0 * bulge + p.rest;
    std::array<gp_XYZ, 3> at = p.at;
    for (gp_XYZ& x : at) {
      body.stand.Transforms(x);
    }
    bool meets = true;
    for (int k = 0; k < 3; ++k) {
      const auto [low, high] =
          std::minmax({at[0].Coord(k + 1), at[1].Coord(k + 1), at[2].Coord(k + 1)});
      meets = meets && low - most <= o[k + 3] && high + most >= o[k];
    }
    body.doubted[i] = meets && p.face >= 0;
    if (meets) {
      sum += 0.5 * (p.at[1] - p.at[0]).Crossed(p.at[2] - p.at[0]).Modulus() * most;
    }
  }
  return sum;
}

std::optional<Bounds> shared_bounds(const TopoDS_Shape& a, const TopoDS_Shape& b, Skins& skins) {
  // How finely a curved face is cut up here: until so little (mm^3) lies between, or into so many.
  constexpr double LITTLE = 0.01;
  constexpr std::size_t ENOUGH = 10000;
  const Frame& axes = frame(Along::First);
  std::vector<Body> as = boxed(a, nullptr), bs = boxed(b, nullptr);
  Bnd_Box box_a, box_b;
  BRepBndLib::Add(a, box_a);
  BRepBndLib::Add(b, box_b);
  if (box_a.IsVoid() || box_a.IsOpen() || box_b.IsVoid() || box_b.IsOpen()) {
    return std::nullopt;
  }
  const gp_XYZ from = box_a.CornerMin().XYZ();
  double error = 0.0;
  for (std::vector<Body>* side : {&as, &bs}) {
    const Bnd_Box& other = side == &as ? box_b : box_a;
    for (Body& body : *side) {
      const std::shared_ptr<const Skin> skin = skins.of(body.shape);
      if (!skin->usable) {
        return std::nullopt;
      }
      Placed cut = place(body.shape, skin, from, axes);
      double left = between(cut, other);
      while (left > LITTLE && cut.at.size() < ENOUGH && cut_doubted(cut)) {
        left = between(cut, other);
      }
      error += left + skin->off;
      auto flat = std::make_shared<Skin>(Skin{cut.patches(), {}, skin->open, 0.0, true, false});
      for (Patch& p : flat->patches) {
        p.bulge = {0.0, 0.0, 0.0};
        p.rest = p.own;
        p.lean = 0.0;
        p.face = -1;
      }
      body.placed = std::make_unique<Placed>(place(body.shape, flat, from, axes));
    }
  }
  const Shared shared = look(as, bs, from, axes, skins);
  if (!std::isfinite(shared.error)) {
    return std::nullopt;
  }
  error += shared.error;
  Bounds out;
  out.least = std::max(0.0, shared.volume - error);
  out.most = std::max(0.0, shared.volume + error);
  out.centre = shared.volume != 0.0 ? shared.centre(from, axes) : from;
  return out;
}

double least_shared(const OcctCtx& ctx, std::size_t a, std::size_t b, double& most) {
  Skins skins;
  const std::optional<Bounds> bounds = shared_bounds(ctx.at(a), ctx.at(b), skins);
  most = bounds ? bounds->most : INF;
  return bounds ? bounds->least : 0.0;
}

}  // namespace datum_occt
