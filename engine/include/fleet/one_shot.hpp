#pragma once
#include <vector>

#include "fleet/planner.hpp"

namespace fleet {

// Every robot drives once, from its start to its own goal, and stays there.
struct OneShot {
  std::vector<int> starts, goals;
};

struct OneShotResult {
  bool solved = false;
  double total = 0;  // s, sum of the arrival times
  int searched = 0;  // plans of the whole fleet looked at
};

// Sum of the drives if no robot were in another's way. No plan can beat it.
double lowerBound(const Parameters& parameters, const OneShot& problem);
// The rule the warehouse uses: one robot after another, each around those before it.
OneShotResult planInTurn(const Parameters& parameters, const OneShot& problem);
// Conflict-based search: plan every robot alone, then split on the first two that collide,
// forbidding one or the other.
OneShotResult planByConflict(const Parameters& parameters, const OneShot& problem, int limit);

}  // namespace fleet
