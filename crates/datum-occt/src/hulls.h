// How far the hulls of two sets of points are apart (see hulls.cpp).
#pragma once

#include <gp_XYZ.hxx>

namespace datum_occt {

// No point of the hull of the `n` points at `a` is nearer to one of the hull of the `m` points at `b` than
// this (mm), and hardly less than how near they come; or, where they come nearer than `wanted`, some number
// below that. `axis` is a direction from `a` to `b`, any one to begin with, and then that in which they are
// so far apart. Meeting hulls give 0 or less. `met` receives how near two of their points were seen to come.
double hulls_apart(const gp_XYZ* a, int n, const gp_XYZ* b, int m, double wanted, gp_XYZ& axis,
                   double* met = nullptr);

}  // namespace datum_occt
