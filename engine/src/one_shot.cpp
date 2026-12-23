#include "fleet/one_shot.hpp"

#include <algorithm>
#include <memory>
#include <numeric>
#include <optional>
#include <queue>

namespace fleet {
namespace {
constexpr double kStay = kNever / 2;

struct Claim {
  int cell;
  Booking booking;
};

Place at(int cell) {
  Place place;
  place.cell = cell;
  return place;
}

// The cells a plan claims, read back from an otherwise empty planner.
std::vector<Claim> claims(const Parameters& parameters, int start, const Leg& leg, int robot) {
  Planner alone(parameters);
  Planner::Journal journal;
  alone.remember(&journal);
  alone.book(at(start), leg, robot);
  alone.hold(leg.end, kNever, robot);
  std::vector<Claim> out;
  for (const auto& [cell, booking] : journal) {
    out.push_back({cell, booking});
  }
  std::sort(out.begin(), out.end(), [](const Claim& a, const Claim& b) { return a.cell < b.cell; });
  return out;
}
}  // namespace

double lowerBound(const Parameters& parameters, const OneShot& problem) {
  const Planner planner(parameters);
  double total = 0;
  for (size_t n = 0; n < problem.starts.size(); ++n) {
    total += planner.emptyDrive(problem.starts[n], problem.goals[n]);
  }
  return total;
}

OneShotResult planInTurn(const Parameters& parameters, const OneShot& problem) {
  Planner planner(parameters);
  const int count = int(problem.starts.size());
  // Everyone holds its start until it has a plan, and robots without a route try again after the
  // others.
  for (int n = 0; n < count; ++n) {
    planner.hold(at(problem.starts[size_t(n)]), kNever, n);
  }
  std::vector<int> waiting(static_cast<size_t>(count));
  std::iota(waiting.begin(), waiting.end(), 0);
  OneShotResult out;
  out.searched = 1;
  while (!waiting.empty()) {
    std::vector<int> again;
    for (const int n : waiting) {
      const Place start = at(problem.starts[size_t(n)]);
      planner.release(start.cell, n);
      const auto leg = planner.plan(start, problem.goals[size_t(n)], kStay);
      if (!leg) {
        planner.hold(start, kNever, n);
        again.push_back(n);
        continue;
      }
      planner.book(start, *leg, n);
      planner.hold(leg->end, kNever, n);
      out.total += leg->end.time;
    }
    if (again.size() == waiting.size()) {
      return out;
    }
    waiting = again;
  }
  out.solved = true;
  return out;
}

namespace {
// In the search tree every node adds one rule: this robot must stay clear of that claim.
struct Rule {
  int robot;
  Claim claim;
  std::shared_ptr<const Rule> before;
};
struct JointPlan {
  double total = 0;
  std::vector<double> arrivals;
  std::vector<std::vector<Claim>> claims;
  std::shared_ptr<const Rule> rules;
};
struct Conflict {
  Claim first, second;
};

class ConflictSearch {
 public:
  ConflictSearch(const Parameters& parameters, const OneShot& problem)
      : parameters_(parameters),
        problem_(problem),
        planner_(parameters),
        reaction_(parameters.can_always_stop ? parameters.reaction : 0),
        claims_by_cell_(size_t(parameters.width * parameters.height)) {}

  int robots() const { return int(problem_.starts.size()); }

  // Plans one robot alone, around the claims it has to stay clear of.
  bool replan(JointPlan& plan, int robot) {
    const size_t index = size_t(robot);
    planner_.clear();
    for (const Rule* rule = plan.rules.get(); rule; rule = rule->before.get()) {
      if (rule->robot == robot) {
        planner_.claim(rule->claim.cell, rule->claim.booking);
      }
    }
    const auto leg = planner_.plan(at(problem_.starts[index]), problem_.goals[index], kStay);
    if (!leg) {
      return false;
    }
    plan.arrivals[index] = leg->end.time;
    plan.claims[index] = claims(parameters_, problem_.starts[index], *leg, robot);
    plan.total = std::accumulate(plan.arrivals.begin(), plan.arrivals.end(), 0.0);
    return true;
  }

  std::optional<Conflict> earliestConflict(const JointPlan& plan) {
    for (auto& claims : claims_by_cell_) {
      claims.clear();
    }
    double soonest = kNever;
    std::optional<Conflict> out;
    for (int robot = 0; robot < robots(); ++robot) {
      for (const Claim& mine : plan.claims[size_t(robot)]) {
        auto& others = claims_by_cell_[size_t(mine.cell)];
        for (const Claim& other : others) {
          const double when = std::max(mine.booking.enter, other.booking.enter);
          if (other.booking.robot != robot && when < soonest &&
              overlap(mine.booking, other.booking)) {
            soonest = when;
            out = Conflict{mine, other};
          }
        }
        others.push_back(mine);
      }
    }
    return out;
  }

 private:
  bool passesBefore(const Booking& earlier, const Booking& later) const {
    return earlier.leave <= later.enter + kTolerance &&
           earlier.last + reaction_ <= later.commit + kTolerance;
  }
  bool overlap(const Booking& one, const Booking& two) const {
    return !passesBefore(one, two) && !passesBefore(two, one);
  }

  static constexpr double kTolerance = 1e-6;
  const Parameters& parameters_;
  const OneShot& problem_;
  Planner planner_;
  double reaction_;
  std::vector<std::vector<Claim>> claims_by_cell_;
};
}  // namespace

OneShotResult planByConflict(const Parameters& parameters, const OneShot& problem, int limit) {
  ConflictSearch search(parameters, problem);
  OneShotResult out;
  JointPlan root;
  root.arrivals.resize(problem.starts.size());
  root.claims.resize(problem.starts.size());
  for (int robot = 0; robot < search.robots(); ++robot) {
    if (!search.replan(root, robot)) {
      return out;
    }
  }

  // The cheapest plan comes first. Its earliest conflict can be resolved in two ways, and both
  // are searched.
  const auto costs_more = [](const JointPlan& one, const JointPlan& two) {
    return one.total > two.total;
  };
  std::vector<JointPlan> open{root};
  while (!open.empty() && out.searched < limit) {
    std::pop_heap(open.begin(), open.end(), costs_more);
    const JointPlan plan = std::move(open.back());
    open.pop_back();
    ++out.searched;
    const auto conflict = search.earliestConflict(plan);
    if (!conflict) {
      out.solved = true;
      out.total = plan.total;
      return out;
    }
    const auto& [first, second] = *conflict;
    for (const auto& [yields, keeps] : {std::pair{first, second}, std::pair{second, first}}) {
      JointPlan child = plan;
      const int robot = yields.booking.robot;
      child.rules = std::make_shared<const Rule>(Rule{robot, keeps, plan.rules});
      if (search.replan(child, robot)) {
        open.push_back(std::move(child));
        std::push_heap(open.begin(), open.end(), costs_more);
      }
    }
  }
  return out;
}

}  // namespace fleet
