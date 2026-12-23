#pragma once
#include <vector>

#include "fleet/parameters.hpp"

namespace fleet {

constexpr double kNever = 1e18;

// A straight move of a number of cells, in seconds after the robot sets off. Cell 0 is where it
// starts.
struct Move {
  int cells = 0;
  double duration = 0;
  std::vector<double> enter;    // starts to cover the cell
  std::vector<double> leave;    // has left it when all goes to plan
  std::vector<double> cleared;  // has left it at the latest, even if it brakes for the next cell
  std::vector<double> last;     // last moment at which it can still stop on the cell
};

// The reduced robot: constant acceleration, constant speed, constant braking.
class Motion {
 public:
  explicit Motion(const Parameters& parameters);
  const Move& move(int cells) const { return moves_[cells]; }
  int longest() const { return int(moves_.size()) - 1; }
  double duration(int cells) const { return cells ? moves_[cells].duration : 0; }

  // Meters covered `time` seconds into a move of `cells` that brakes for cell `stop` instead of the
  // last one.
  double position(int cells, int stop, double time) const;
  // When that move comes to rest.
  double rest(int cells, int stop) const;

 private:
  double travelled(const Move& move, double time) const;
  double speedAt(const Move& move, double time) const;
  double timeAt(const Move& move, double distance) const;

  double pitch_, speed_, acceleration_;
  std::vector<Move> moves_;
};

}  // namespace fleet
