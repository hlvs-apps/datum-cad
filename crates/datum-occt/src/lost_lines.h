// The lines a boolean of the kernel lost, and how it is made to find them (see lost_lines.cpp).
#pragma once

#include <cstddef>
#include <limits>
#include <optional>
#include <vector>

#include <TopoDS_Shape.hxx>

#include "src/crossings.h"

class BRepAlgoAPI_BuilderAlgo;

namespace datum_occt {

// One boolean, made again until it has lost no line.
class LineSearch {
 public:
  // The boolean is one of solids, the `operands`.
  explicit LineSearch(const std::vector<TopoDS_Shape>& operands);
  ~LineSearch();
  LineSearch(const LineSearch&) = delete;
  LineSearch& operator=(const LineSearch&) = delete;

  // The operands for the boolean: as given, or with edges drawn into them.
  const std::vector<TopoDS_Shape>& operands() const { return now_; }

  // What the boolean `op` of `operands()` got wrong, and where: where two faces cross it has no line,
  // or does not tell the one side of it from the other; or it cut a face into pieces and lost one.
  // Nothing: it did not, as far as `complete` goes. `common`: it is what all of them share.
  struct Fault {
    const char* what;
    gp_Pnt at;
  };
  std::optional<Fault> fault(BRepAlgoAPI_BuilderAlgo& op, bool common);

  // After a boolean that was wrong, whatever showed it (`fault` was asked about it): puts the poles of
  // the balls elsewhere, or draws edges across the faces that cross, where a line was lost or else
  // somewhere. The kernel does not lose a line that meets an edge. The next boolean may lose another
  // part of it, so this is asked again. False when nothing crosses, or it was asked often enough.
  bool draw();

  // Takes the edges out of the operands again.
  void undraw();

  // Whether the last boolean lost a line.
  bool lost() const { return !lost_.empty(); }

  // Whether faces of the operands were seen to cross.
  bool cross() const { return !places_.empty(); }

  // Whether everything was looked at. If not, a line may be lost that `fault` did not see.
  bool complete() const { return complete_; }

  // Whether any edge is drawn into the operands.
  bool drawn() const;

  // `result`, the shape of `op`, without the edges that were drawn; as it is where they cannot be
  // taken out.
  TopoDS_Shape without_lines(BRepAlgoAPI_BuilderAlgo& op, const TopoDS_Shape& result) const;

  // A place where a face of operand `i` crosses one of operand `j`, both as they are given, and whether
  // an edge was drawn there.
  struct Place : Crossing {
    int i, j;
    bool drawn;
  };

 private:
  struct Operand;
  bool covered(const Place& p) const;
  static std::optional<Fault> torn(BRepAlgoAPI_BuilderAlgo& op,
                                   const std::vector<TopoDS_Shape>& operands);
  bool turn_balls();
  bool split();

  Crosser crosser_;
  std::vector<Operand> operands_;
  std::vector<TopoDS_Shape> now_;
  std::vector<Place> places_;
  std::vector<std::size_t> lost_;  // those of the last boolean where a line is lost
  bool complete_ = true;
  std::size_t pairs_ = 0;  // of faces that come near each other
  int rounds_ = 0;  // of drawing
  int tries_ = 0;   // since the last one that lost less than any before
  std::size_t least_ = std::numeric_limits<std::size_t>::max();
};

}  // namespace datum_occt
