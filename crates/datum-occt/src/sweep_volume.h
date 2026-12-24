// The volume a solid passes through on a straight move (see sweep_volume.cpp).
#pragma once

#include <TopoDS_Shape.hxx>
#include <gp_Dir.hxx>

namespace datum_occt {

// The space `solid` passes through when it moves `travel` mm along `direction`, a valid solid with
// the solid's own surfaces. With a clearance the solid is taken larger by it on every side. Throws
// std::runtime_error with a message for the user where there is
// none.
TopoDS_Shape sweep_volume(const TopoDS_Shape& solid, const gp_Dir& direction, double travel,
                          double clearance = 0.0);

}  // namespace datum_occt
