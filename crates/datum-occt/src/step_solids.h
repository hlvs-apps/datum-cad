// Whether the solids of a STEP file are solids once they are read (see step_solids.cpp).
#pragma once

#include <string>
#include <vector>

class STEPControl_Reader;
class TopoDS_Shape;

namespace datum_occt {

class Facets;

// Throws where nothing is left after `facets` of a body in `read`, a shape as `reader` made it. The error
// starts with `code` and names the product it belongs to.
void require_bodies(const TopoDS_Shape& read, const Facets& facets,
                    const STEPControl_Reader& reader, const char* code);

// Throws, in the same way, also where a solid in `read` is none any more.
void require_solids(const TopoDS_Shape& read, const Facets& facets,
                    const STEPControl_Reader& reader, const char* code);

// The products, each once, in the file's order, that have a surface beside the solids in `read`: `name`, or
// what stands for one. Who takes only the solids leaves those surfaces out, and has to say so.
std::vector<std::string> products_with_surfaces(const TopoDS_Shape& read,
                                                const STEPControl_Reader& reader);

}  // namespace datum_occt
