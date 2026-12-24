// Where a cone crosses another cone, without the pieces of the crossing that have no length (see
// cone_crossing.cpp, which stands in for a constructor of OCCT).
#pragma once

namespace datum_occt {

// TESTS: whether the kernel's libraries call that constructor, and not their own.
bool cone_crossings_end();

}  // namespace datum_occt
