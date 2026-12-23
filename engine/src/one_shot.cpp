#include "fleet/one_shot.hpp"

#include <algorithm>
#include <memory>
#include <numeric>
#include <queue>

namespace fleet {
namespace {
constexpr double kStay = kNever / 2;

struct Claim { int cell; Booking booking; };

Place at(int cell) {
  Place place;
  place.cell = cell;
  return place;
}

// The cells a plan claims, read back from an otherwise empty planner.
std::vector<Claim> claims(const Parameters& p, int start, const Leg& leg, int robot) {
  Planner alone(p);
  Planner::Journal journal;
  alone.remember(&journal);
  alone.book(at(start), leg, robot);
  alone.hold(leg.end, kNever, robot);
  std::vector<Claim> out;
  for (const auto& [cell, booking] : journal) out.push_back({cell, booking});
  std::sort(out.begin(), out.end(), [](const Claim& a, const Claim& b) { return a.cell < b.cell; });
  return out;
}
}  // namespace

double lowerBound(const Parameters& p, const OneShot& problem) {
  const Planner planner(p);
  double total = 0;
  for (size_t n = 0; n < problem.starts.size(); ++n) total += planner.emptyDrive(problem.starts[n], problem.goals[n]);
  return total;
}

OneShotResult planInTurn(const Parameters& p, const OneShot& problem) {
  Planner planner(p);
  const int count = int(problem.starts.size());
  // Everyone holds its start until it has a plan, and robots without a route try again after the others.
  for (int n = 0; n < count; ++n) planner.hold(at(problem.starts[size_t(n)]), kNever, n);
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
    if (again.size() == waiting.size()) return out;
    waiting = again;
  }
  out.solved = true;
  return out;
}

OneShotResult planByConflict(const Parameters& p, const OneShot& problem, int limit) {
  struct Rule { int robot; Claim claim; std::shared_ptr<const Rule> before; };
  struct Node { double total; std::vector<double> arrivals; std::vector<std::vector<Claim>> claims; std::shared_ptr<const Rule> rules; };
  const size_t count = problem.starts.size();
  const double reaction = p.can_always_stop ? p.reaction : 0;
  Planner planner(p);
  const auto replan = [&](Node& node, size_t n) {
    planner.clear();
    for (const Rule* rule = node.rules.get(); rule; rule = rule->before.get())
      if (rule->robot == int(n)) planner.claim(rule->claim.cell, rule->claim.booking);
    const auto leg = planner.plan(at(problem.starts[n]), problem.goals[n], kStay);
    if (!leg) return false;
    node.arrivals[n] = leg->end.time;
    node.claims[n] = claims(p, problem.starts[n], *leg, int(n));
    node.total = std::accumulate(node.arrivals.begin(), node.arrivals.end(), 0.0);
    return true;
  };
  const auto clash = [&](const Booking& a, const Booking& b) {
    const bool first = a.leave <= b.enter + 1e-6 && a.last + reaction <= b.commit + 1e-6;
    const bool second = b.leave <= a.enter + 1e-6 && b.last + reaction <= a.commit + 1e-6;
    return !first && !second;
  };

  OneShotResult out;
  Node root{0, std::vector<double>(count), std::vector<std::vector<Claim>>(count), nullptr};
  for (size_t n = 0; n < count; ++n)
    if (!replan(root, n)) return out;
  const auto later = [](const Node& a, const Node& b) { return a.total > b.total; };
  std::vector<Node> open{root};
  std::vector<std::vector<std::pair<int, Booking>>> by_cell(size_t(p.width * p.height));
  while (!open.empty() && out.searched < limit) {
    std::pop_heap(open.begin(), open.end(), later);
    const Node node = std::move(open.back());
    open.pop_back();
    ++out.searched;
    // The earliest conflict of the cheapest plan.
    for (auto& cell : by_cell) cell.clear();
    double soonest = kNever;
    Claim one{}, two{};
    for (size_t n = 0; n < count; ++n)
      for (const Claim& mine : node.claims[n]) {
        for (const auto& [other, booking] : by_cell[size_t(mine.cell)])
          if (other != int(n) && clash(mine.booking, booking)) {
            const double when = std::max(mine.booking.enter, booking.enter);
            if (when < soonest) soonest = when, one = mine, two = {mine.cell, booking};
          }
        by_cell[size_t(mine.cell)].push_back({int(n), mine.booking});
      }
    if (soonest >= kNever) {
      out.solved = true;
      out.total = node.total;
      return out;
    }
    for (const auto& [loser, winner] : {std::pair{one, two}, std::pair{two, one}}) {
      Node child = node;
      child.rules = std::make_shared<const Rule>(Rule{loser.booking.robot, winner, node.rules});
      if (!replan(child, size_t(loser.booking.robot))) continue;
      open.push_back(std::move(child));
      std::push_heap(open.begin(), open.end(), later);
    }
  }
  return out;
}

}  // namespace fleet
