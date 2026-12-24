// A moved copy of a shape (see moved.cpp).
#pragma once

class TopoDS_Shape;
class gp_Trsf;

namespace datum_occt {

// `shape` moved by `by` as a shape of its own: it shares neither geometry nor triangles with the
// one it was made from. Throws like the kernel does.
TopoDS_Shape moved_copy(const TopoDS_Shape& shape, const gp_Trsf& by);

}  // namespace datum_occt
