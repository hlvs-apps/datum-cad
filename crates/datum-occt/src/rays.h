// Where rays cross the faces of a shape, every crossing of every face (see rays.cpp).
#pragma once

#include <array>
#include <memory>
#include <vector>

#include <TopAbs_State.hxx>

class TopoDS_Face;
class TopoDS_Shape;
class gp_Lin;
class gp_Pnt;

namespace datum_occt {

// Whether `s` has a face that OCCT does not cross in closed form. What OCCT says of a point
// (`BRepClass3d_SolidClassifier`) rests on crossings with the faces, so it can be wrong there.
bool has_free_form_face(const TopoDS_Shape& s);

// The faces of one shape, prepared once for many rays.
class RayCaster {
 public:
  // Throws like the kernel does, and when a face's surface cannot be read exactly enough.
  explicit RayCaster(const TopoDS_Shape& s);
  ~RayCaster();
  RayCaster(const RayCaster&) = delete;
  RayCaster& operator=(const RayCaster&) = delete;

  // Whether this is the caster of `s` (it keeps its shape, so no other shape can take its place
  // in memory).
  bool casts_at(const TopoDS_Shape& s) const;

  // The parameters t >= 0, ascending, at which `ray` crosses a face. A crossing on an edge may
  // come once per face; a free-form face that is only touched is not crossed. Throws where the
  // crossings cannot be told: it never leaves one out.
  std::vector<double> crossings(const gp_Lin& ray);

  // Whether `p` lies in the material of the solid this is, `ON` a face when one is found within
  // `tol`: seen from inside, the number of faces is odd in every direction. `guess` is what
  // another method says of it. Throws where the directions do not agree.
  TopAbs_State side(const gp_Pnt& p, double tol, TopAbs_State guess);

 private:
  struct Faces;
  std::unique_ptr<Faces> faces_;
};

// A polynomial piece of a surface over [u0, u1] x [v0, v1]: a Bezier patch of `nu` by `nv` poles
// (x, y, z, weight), v running fastest.
struct BezierPatch {
  double u0, u1, v0, v1;
  int nu, nv;
  std::vector<std::array<double, 4>> poles;
};

// A free-form face as the polynomials its rays are cast at.
class FreeFormFace {
 public:
  // Throws where the surface cannot be read exactly enough.
  explicit FreeFormFace(const TopoDS_Face& face);
  ~FreeFormFace();
  FreeFormFace(const FreeFormFace&) = delete;
  FreeFormFace& operator=(const FreeFormFace&) = delete;

  std::vector<BezierPatch> patches() const;

  // Whether the face can be told from its edges, as they are drawn in the parameters of its surface: the
  // patches cover it, but for whole turns of a surface that closes on itself. How long these are, along u
  // and v (0: it does not close).
  bool drawn() const;
  std::array<double, 2> turns() const;

  // Whether the patches have those parameters themselves. If not, `parameters` has them for a place of the
  // patches; what is a rectangle there is one here.
  bool own_parameters() const;
  std::array<double, 2> parameters(double u, double v) const;

  // Whether the point `p` at (u, v) of the patches lies on the face, its edges included.
  bool holds(const gp_Pnt& p, double u, double v);

 private:
  struct Read;
  std::unique_ptr<Read> read_;
};

}  // namespace datum_occt
