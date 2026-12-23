// The volume two shapes share, measured without a boolean (see overlap.cpp).
#pragma once

#include <cstddef>
#include <map>
#include <memory>

#include <TopoDS_Shape.hxx>

#include "src/measure.h"

namespace datum_occt {

struct Skin;

// The surfaces of the solids that one measurement looks at, each cut into triangles once.
class Skins {
 public:
  std::shared_ptr<const Skin> of(const TopoDS_Shape& s);

 private:
  struct Entry {
    TopoDS_Shape shape;  // holds the TShape: no other gets its address
    std::shared_ptr<const Skin> skin;
  };
  std::map<const void*, Entry> made_;
  std::size_t patches_ = 0;
};

// What the closed surfaces of `a` and those of `b` hold together: what the kernel's booleans and
// distances are held against where an obligation is decided. Reads only the shapes.
class Overlap {
 public:
  // An open surface bounds nothing: with `sheets` it is passed over, else nothing can be told.
  Overlap(const TopoDS_Shape& a, const TopoDS_Shape& b, Skins& skins, bool sheets = false);

  // The volume (mm^3) that the two share, and how far it may be off.
  const Integral& measured() const { return measured_; }

  // Whether it was measured closely enough to say anything.
  bool told() const { return told_; }

  // Whether the two can share `volume`, as far as can be seen. False when nothing is told.
  bool can_be(double volume) const;

 private:
  Integral measured_;
  bool told_ = false;
};

}  // namespace datum_occt
