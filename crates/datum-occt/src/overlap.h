// The volume two shapes share, measured without a boolean (see overlap.cpp).
#pragma once

#include <array>
#include <cstddef>
#include <map>
#include <memory>

#include <TopoDS_Shape.hxx>
#include <gp_XYZ.hxx>

#include "src/measure.h"

class TopoDS_Face;

namespace datum_occt {

struct Skin;

// The corners of a flat face with three straight edges (a facet of an STL), counterclockwise seen from
// outside. False for any other face.
bool facet(const TopoDS_Face& face, std::array<gp_XYZ, 3>& at);

// The surfaces of the solids that one measurement looks at, each cut into triangles once.
class Skins {
 public:
  std::shared_ptr<const Skin> of(const TopoDS_Shape& s);

  // Whether no face of `s` is curved: then its triangles are its surface, and an `Overlap` is off by
  // no more than the tolerances of the faces.
  bool flat(const TopoDS_Shape& s);

 private:
  struct Entry {
    TopoDS_Shape shape;  // holds the TShape: no other gets its address
    std::shared_ptr<const Skin> skin;
  };
  std::map<const void*, Entry> made_;
  std::size_t patches_ = 0;
};

// What the closed surfaces of `a` and those of `b` hold together: what the kernel's booleans are held
// against where a volume counts twice what solids share. Reads only the shapes.
class Overlap {
 public:
  // (An open surface bounds nothing: then nothing can be told.)
  Overlap(const TopoDS_Shape& a, const TopoDS_Shape& b, Skins& skins);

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

 private:
  Integral measured_;
  double surface_ = 0.0;
  gp_XYZ centre_;
  bool told_ = false;
};

}  // namespace datum_occt
