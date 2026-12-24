// The lines a boolean of the kernel lost, and how it is made to find them (see lost_lines.cpp).
#pragma once

#include <cstddef>
#include <limits>
#include <optional>
#include <vector>

#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS_Shape.hxx>

#include "src/crossings.h"

class BRepAlgoAPI_BuilderAlgo;

namespace datum_occt {

// One boolean, made again until it has lost no line.
class LineSearch {
 public:
  // A place where faces of two of the `operands` cross and the boolean `op` of them has no edge: it
  // lost the line there. Null when there is none.
  const Crossing* lost(BRepAlgoAPI_BuilderAlgo& op, const std::vector<TopoDS_Shape>& operands);

  // A face of the `operands` that `op` cut into pieces and lost one of.
  std::optional<TopoDS_Face> torn(BRepAlgoAPI_BuilderAlgo& op,
                                  const std::vector<TopoDS_Shape>& operands) const;

  // After a boolean that was wrong, whatever showed it (`lost` was asked about it): the same operands
  // with the poles of their balls elsewhere, or with edges drawn across the faces that cross, where a
  // line was lost or else somewhere. The kernel does not lose a line that meets an edge. The next
  // boolean may lose another part of it, so this is asked again. Empty when nothing crosses, or it was
  // asked often enough.
  std::vector<TopoDS_Shape> draw();

  // Whether faces of the operands were seen to cross.
  bool cross() const { return !all_.empty(); }

  // Whether everything was looked at. If not, a line may be lost that `lost` did not see.
  bool complete() const { return complete_; }

  // Whether any edge was drawn into the operands.
  bool drawn() const { return !lines_.IsEmpty(); }

  // `result`, the shape of `op`, without the edges that were drawn; as it is where they cannot be
  // taken out.
  TopoDS_Shape without_lines(BRepAlgoAPI_BuilderAlgo& op, const TopoDS_Shape& result) const;

  // A place where faces of two operands cross, and which two of the operands these are.
  struct Place : Crossing {
    int pair;
  };

 private:
  std::vector<TopoDS_Shape> turn_balls() const;
  std::vector<TopoDS_Shape> drawn_across(const std::vector<Crossing>& places, bool both);

  Crosser crosser_;
  std::vector<TopoDS_Shape> operands_;  // of the last boolean
  std::vector<Place> all_;              // where they cross
  std::vector<Place> lost_;             // and it lost a line
  bool complete_ = true;
  int rounds_ = 0;  // of drawing
  int tries_ = 0;   // since the last one that lost less than any before
  std::size_t least_ = std::numeric_limits<std::size_t>::max();
  TopTools_IndexedMapOfShape lines_;
};

}  // namespace datum_occt
