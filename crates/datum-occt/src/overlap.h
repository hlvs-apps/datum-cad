// The volume two shapes share, measured without a boolean (see overlap.cpp), and
// where it is (see shared_box.cpp).
#pragma once

#include <array>
#include <cstddef>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <vector>

#include <TopoDS_Shape.hxx>
#include <gp_XYZ.hxx>

#include "src/measure.h"

class Bnd_Box;
class TopoDS_Face;

namespace datum_occt {

struct OcctCtx;
struct Skin;

// The corners of a flat face with three straight edges (a facet of an STL), counterclockwise seen from
// outside. False for any other face.
bool facet(const TopoDS_Face& face, std::array<gp_XYZ, 3>& at);

// The bodies of a shape: each solid, and what the faces outside any solid bound together.
std::vector<TopoDS_Shape> bodies_of(const TopoDS_Shape& s);

// The surfaces of the solids that measurements look at, each cut into triangles once. Several threads
// may ask at the same time.
class Skins {
 public:
  std::shared_ptr<const Skin> of(const TopoDS_Shape& s);

  // Whether no face of `s` is curved: then its triangles are its surface, and an `Overlap` is off by
  // no more than the tolerances of the faces.
  bool flat(const TopoDS_Shape& s);

 private:
  struct Entry {
    TopoDS_Shape shape;  // holds the TShape: no other gets its address
    std::mutex making;
    std::shared_ptr<const Skin> skin;
    std::size_t patches = 0;  // of it, as far as `patches_` counts them
  };
  std::mutex lock_;  // of what follows
  std::map<const void*, std::shared_ptr<Entry>> made_;
  std::size_t patches_ = 0;
};

// The direction along which two surfaces are looked at: three that stand nearly upright on each other.
enum class Along { First, Second, Third };

// What the closed surfaces of `a` and those of `b` hold together: what the kernel's booleans are held
// against where a volume counts twice what solids share. Reads only the shapes.
class Overlap {
 public:
  // The direction it looks along: such that no wall of a usual part stands upright along it (that of
  // `Along::First`).
  static const gp_XYZ VIEW;

  // (An open surface bounds nothing: then nothing can be told.) `a_box`, `b_box`: the box of a shape that
  // is one body (`bodies_of`), from who holds it against many others.
  Overlap(const TopoDS_Shape& a, const TopoDS_Shape& b, Skins& skins, Along along = Along::First,
          const Bnd_Box* a_box = nullptr, const Bnd_Box* b_box = nullptr);

  // The same along `view`: a thin lens between two faces is not seen well where they stand nearly along it.
  Overlap(const TopoDS_Shape& a, const TopoDS_Shape& b, Skins& skins, const gp_XYZ& view);

  // The volume (mm^3) that the two share, and how far it may be off.
  const Integral& measured() const { return measured_; }

  // The area (mm^2) of the surface of what they share, and of where the two only touch.
  double surface() const { return surface_; }

  // Its centre of mass.
  const gp_XYZ& centre() const { return centre_; }

  // Whether it was measured closely enough to say anything.
  bool told() const { return told_; }

  // Whether the two can share `volume`, as far as can be seen. False when nothing is told.
  bool can_be(double volume) const;

  // Whether one of those that meet is an open surface, which holds nothing: then nothing is told.
  bool open() const { return open_; }

 private:
  // Along the directions u, v and w.
  void measure(const TopoDS_Shape& a, const TopoDS_Shape& b, Skins& skins,
               const std::array<gp_XYZ, 3>& axes, const Bnd_Box* a_box, const Bnd_Box* b_box);

  Integral measured_;
  double surface_ = 0.0;
  gp_XYZ centre_;
  bool told_ = false;
  bool open_ = false;
};

// A box (xmin, ymin, zmin, xmax, ymax, zmax) that holds what the bodies `a` and `b` share, tightly.
// Neither may have a curved face (`Skins::flat`). Nothing where that would take long.
std::optional<std::array<double, 6>> shared_box(const TopoDS_Shape& a, const TopoDS_Shape& b,
                                                Skins& skins);

// Between which volumes (mm^3) lies what the solids `a` and `b` share, and near which centre: for two
// that no boolean can take. Their triangles alone bound two bodies that share a volume known as closely
// as that of any flat ones, and what lies between the triangles and the faces is all that the solids can
// share more or less. Wider than what an `Overlap` says, but true wherever the two come close.
struct Bounds {
  double least = 0.0, most = 0.0;
  gp_XYZ centre;
};

// Nothing when that takes too much work.
std::optional<Bounds> shared_bounds(const TopoDS_Shape& a, const TopoDS_Shape& b, Skins& skins);

// TESTS: the same of two handles: `least`, and `most` (infinite: nothing is known).
double least_shared(const OcctCtx& ctx, std::size_t a, std::size_t b, double& most);

}  // namespace datum_occt
