// The value that OCCT's splines write into themselves when they are first used (see splines.cpp).
#pragma once

#include <cstddef>

#include "rust/cxx.h"

class TopoDS_Shape;

namespace datum_occt {

struct OcctCtx;

// Has every spline of `s` compute that value now, so that nothing writes to it when several
// threads read the shape. `OcctCtx::push` does it for every shape of the arena. A copy that is
// made to be meshed on several threads needs it as well.
void settle_splines(const TopoDS_Shape& s);

// TESTS: how many splines shape `h` holds, and how many of them have yet to compute it.
rust::Vec<std::size_t> spline_counts(const OcctCtx& ctx, std::size_t h);

}  // namespace datum_occt
