// The box of a shape, one that holds it (see boxes.cpp).
#pragma once

#include <Bnd_Box.hxx>
#include <Standard_Boolean.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Torus.hxx>

namespace datum_occt {

// Adds to `box` what holds all of `s`. As `BRepBndLib::Add`, but no face sticks out of it.
void add_box(const TopoDS_Shape& s, Bnd_Box& box, Standard_Boolean of_triangles = Standard_True);

// Adds to `box` what is missing there of the face `f`, where the kernel's own box of it can be too small.
void add_missing(const TopoDS_Shape& f, Bnd_Box& box);

// Adds the box of `t` over [u1, u2] x [v1, v2], no larger than it is.
void add_torus(const gp_Torus& t, double u1, double u2, double v1, double v2, Bnd_Box& box);

}  // namespace datum_occt
