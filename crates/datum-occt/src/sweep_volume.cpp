// The volume a solid passes through on a straight move, with the solid's own surfaces.
//
// Move a solid along +z by `travel`. Over every point of the plane below, the space it passes
// through reaches from the lowest place of the solid there to its highest place plus the travel (as
// long as the travel closes every gap the solid has along z). So its boundary is known without a
// single boolean:
//
//   - what is seen of the solid from below, where it is;
//   - what is seen of it from above, moved up by the travel;
//   - upright walls where one of the two ends or jumps: at the outline, and where a part of the
//     solid stands in front of another.
//
// The seen parts lie on the solid's own surfaces, untouched: a B-spline face stays that B-spline
// face, with a new border. A wall is ruled along z over its border curve: a plane, a cylinder or a
// B-spline of degree one along z. Nothing is triangulated in the result. (A mesh of the solid is
// made, but only to know where to start looking for points on the exact surfaces.)
//
// The steps, one header each:
//
//   sweep_source.h  The curves where what is seen can change: the solid's edges, and the folds of
//                   its faces, where the normal is horizontal. A fold is split at its cusps.
//   sweep_map.h     These curves seen along z, cut at their crossings: a map of the plane. For
//   every
//                   region of the map, the faces above it in order.
//   sweep_chains.h  Which stretches of the curves are borders of what is seen from below, from
//   above
//                   or of both, joined to chains from one branching point to the next.
//   sweep_fit.h     For each chain the exact points on the surfaces to its left and right, and the
//                   curves and parameter curves through them (to 2e-5 mm).
//   sweep_solid.h   Faces, walls and their edges, each edge shared by its two faces.
//
// Where a surface stands nearly upright, a step of 1e-8 mm sideways can be a tenth of a millimetre
// in height. Several curves then run into each other in the map though they are far apart in space.
// Which of them come out as one depends on how close points are taken as one. So a sweep that does
// not come out as a valid solid is made again with another such distance; it never passes
// unchecked.

#include "src/sweep_volume.h"

#include <algorithm>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <thread>

#include <BRepBuilderAPI_Transform.hxx>
#include <Standard_Failure.hxx>
#include <gp_Ax3.hxx>
#include <gp_Trsf.hxx>

#include "src/sweep_solid.h"

namespace datum_occt {

TopoDS_Shape sweep_volume(const TopoDS_Shape& solid, const gp_Dir& direction, double travel) {
  // Look along the move: turn it onto +z, and the result back.
  gp_Trsf turn;
  const bool turned = direction.Z() < 1.0 - 1e-15;
  if (turned) turn.SetTransformation(gp_Ax3(gp::Origin(), direction));
  const TopoDS_Shape source = turned ? BRepBuilderAPI_Transform(solid, turn, true).Shape() : solid;

  // The kernel calls a solid valid however loose an edge says it is. What the source leaves loose
  // cannot be tighter here; beyond that a loose place is a wrong one.
  const double loose = std::max(5e-3, 4 * sweep::loosest(source));
  const int threads = static_cast<int>(std::clamp(std::thread::hardware_concurrency(), 1u, 16u));
  std::string why;
  for (const double snap : {1e-8, 1e-9, 3e-8, 1e-7, 1e-6}) {
    try {
      sweep::Sweeper sweeper;
      sweeper.options_.snap = snap;
      sweeper.options_.threads = threads;
      TopoDS_Shape result = sweeper.run(source, travel);
      if (!sweep::settle(result)) {
        why = "the result is not a valid solid";
        continue;
      }
      if (sweep::loosest(result) > loose) {
        why = "an edge of the result does not lie on its faces";
        continue;
      }
      if (turned) result = BRepBuilderAPI_Transform(result, turn.Inverted(), true).Shape();
      return result;
    } catch (const sweep::Gap& gap) {
      char text[160];
      std::snprintf(
          text, sizeof text,
          "the part has a gap of %.4g mm along the move; it must travel at least that far",
          gap.width);
      throw std::runtime_error(text);
    } catch (const sweep::Unusable&) {
      throw;
    } catch (const Standard_Failure& e) {
      why = e.GetMessageString();
    } catch (const std::exception& e) {
      why = e.what();
    }
  }
  throw std::runtime_error("the swept volume could not be built exactly: " + why);
}

}  // namespace datum_occt
