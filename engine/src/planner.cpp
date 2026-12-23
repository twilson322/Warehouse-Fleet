#include "fleet/planner.hpp"

#include <algorithm>
#include <cmath>
#include <queue>

namespace fleet {
namespace {
constexpr double kTiny = 1e-7;
}

Planner::Planner(const Parameters& p)
    : width_(p.width), height_(p.height), swap_(p.wheel_swap), reaction_(p.can_always_stop ? p.reaction : 0),
      can_always_stop_(p.can_always_stop), motion_(p), tables_(p.width * p.height), best_(p.width * p.height) {}

Booking Planner::occupancy(const Move& move, int k, double depart) const {
  Booking out;
  out.enter = depart + move.enter[k];
  if (!can_always_stop_) {
    out.leave = depart + move.leave[k];
    out.commit = kNever;
    out.last = -kNever;
    return out;
  }
  out.leave = depart + move.cleared[k];
  out.commit = depart + (k > 0 ? move.last[k - 1] : 0);
  out.last = depart + move.last[k];
  return out;
}

Planner::Gap Planner::gapAt(int cell, size_t index) const {
  const auto& table = tables_[cell];
  Gap gap{-kNever, -kNever, kNever, kNever};
  if (index > 0) gap.from = table[index - 1].leave, gap.commit = table[index - 1].last + reaction_;
  if (index < table.size()) gap.until = table[index].enter, gap.last = table[index].commit - reaction_;
  return gap;
}

double Planner::emptyDrive(int from, int to, int axis) const {
  const int dx = std::abs(x(from) - x(to)), dy = std::abs(y(from) - y(to));
  const int swaps = (dx > 0 && dy > 0) + ((axis == 2 && dx > 0 && dy == 0) || (axis == 1 && dy > 0 && dx == 0));
  return motion_.duration(dx) + motion_.duration(dy) + swaps * swap_;
}

// Earliest departure at which the move passes every cell between other robots' bookings and arrives in the given gap
// of the last cell, or kNever if that takes longer than `latest`.
double Planner::earliest(const std::vector<int>& path, const Move& move, double depart, double latest, size_t gap) const {
  for (size_t k = 1; k < path.size();) {
    if (depart > latest) return kNever;
    const Booking mine = occupancy(move, int(k), depart);
    const auto& table = tables_[path[k]];
    // The last cell is occupied from here on, so only its entrance matters now.
    const bool final_cell = k + 1 == path.size();
    size_t index = 0;
    double later = depart;
    bool blocked = false;
    if (final_cell) {
      const Gap open = gapAt(path[k], gap);
      if (mine.enter < open.from - kTiny) later = std::max(later, depart + open.from - mine.enter), blocked = true;
      if (can_always_stop_ && mine.commit < open.commit - kTiny) later = std::max(later, depart + open.commit - mine.commit), blocked = true;
    } else {
      while (index < table.size()) {
        const Booking& other = table[index];
        const bool before = mine.leave <= other.enter + kTiny && mine.last + reaction_ <= other.commit + kTiny;
        if (before) break;
        const bool after = mine.enter >= other.leave - kTiny && mine.commit >= other.last + reaction_ - kTiny;
        if (!after) {
          if (other.leave >= kNever) return kNever;
          later = std::max({later, depart + other.leave - mine.enter, can_always_stop_ ? depart + other.last + reaction_ - mine.commit : -kNever});
          blocked = true;
          break;
        }
        ++index;
      }
    }
    if (blocked) {
      depart = std::max(later, std::nextafter(depart, kNever));
      k = 1;
      continue;
    }
    ++k;
  }
  return depart > latest ? kNever : depart;
}

double Planner::opensAt(int cell, double after, double stay) const {
  for (size_t index = 0; index <= tables_[cell].size(); ++index) {
    const Gap gap = gapAt(cell, index);
    const double from = std::max(gap.from, after);
    if (std::min(gap.until, gap.last) - from >= stay) return from;
  }
  return kNever;
}

std::optional<Leg> Planner::plan(const Place& start, int goal, double stay, int effort) {
  struct Node { int cell, gap, axis, parent; double time, depart, since, commit; };
  std::vector<Node> nodes;
  using Entry = std::pair<double, int>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<>> open;
  for (const int cell : touched_) best_[cell].clear();
  touched_.clear();

  const auto& home = tables_[start.cell];
  size_t home_gap = 0;
  while (home_gap < home.size() && home[home_gap].enter <= start.time) ++home_gap;
  nodes.push_back({start.cell, int(home_gap), start.axis, -1, start.time, start.time, start.since, start.commit});
  // No drive can end before the goal's first gap that is long enough. Without this bound, a robot due in a queue would
  // search every way of passing the time first. Among routes that look equally early, the one nearest the goal goes first.
  const double opening = opensAt(goal, start.time + emptyDrive(start.cell, goal, start.axis), stay);
  const auto estimate = [&](int cell, int axis, double time) {
    const double left = emptyDrive(cell, goal, axis);
    return std::max(time + left, opening) + 1e-3 * left;
  };
  open.push({estimate(start.cell, start.axis, start.time), 0});
  if (opening >= kNever) return std::nullopt;
  if (start.cell == goal && gapAt(goal, home_gap).until - start.time >= stay) return Leg{{}, {start.cell, start.since, start.commit, start.time, start.axis}};

  std::vector<int> path;
  while (!open.empty()) {
    const int at = open.top().second;
    open.pop();
    const Node node = nodes[at];
    if (at > 0) {
      const size_t slot = 2 * node.gap + node.axis - 1;
      if (node.time > best_[node.cell][slot] + kTiny) continue;
    }
    if (node.cell == goal && at > 0) {
      Leg leg;
      leg.end = {goal, node.since, node.commit, node.time, node.axis};
      for (int n = at; nodes[n].parent >= 0; n = nodes[n].parent) leg.runs.push_back({nodes[nodes[n].parent].cell, nodes[n].cell, nodes[n].depart});
      std::reverse(leg.runs.begin(), leg.runs.end());
      return leg;
    }
    if (--effort < 0) return std::nullopt;
    const Gap here = gapAt(node.cell, node.gap);
    for (int direction = 0; direction < 4; ++direction) {
      const int step_x = direction == 0 ? 1 : direction == 1 ? -1 : 0, step_y = direction == 2 ? 1 : direction == 3 ? -1 : 0;
      const int axis = step_y == 0 ? 1 : 2;
      const double ready = node.time + (node.axis != 0 && node.axis != axis ? swap_ : 0);
      path.assign(1, node.cell);
      for (int cells = 1;; ++cells) {
        const int nx = x(node.cell) + step_x * cells, ny = y(node.cell) + step_y * cells;
        if (nx < 0 || nx >= width_ || ny < 0 || ny >= height_) break;
        const int next = cell(nx, ny);
        const auto& table = tables_[next];
        if (!table.empty() && table.back().leave >= kNever && table.back().enter <= ready) break;
        path.push_back(next);
        const Move& move = motion_.move(cells);
        const Booking leaving = occupancy(move, 0, 0);
        const double latest = std::min(here.until - leaving.leave, can_always_stop_ ? here.last : kNever);
        for (size_t gap = 0; gap <= table.size(); ++gap) {
          const Gap there = gapAt(next, gap);
          if (there.until < ready + move.duration || there.until - there.from < move.duration - move.enter[cells]) continue;
          if (there.from - move.enter[cells] > latest) break;
          const size_t slot = 2 * gap + axis - 1;
          auto& best = best_[next];
          if (slot < best.size() && best[slot] <= ready + move.duration + kTiny) continue;
          const double depart = earliest(path, move, ready, latest, gap);
          if (depart >= kNever) continue;
          const double arrival = depart + move.duration;
          if (arrival > there.until || (can_always_stop_ && arrival > there.last)) continue;
          if (next == goal && std::min(there.until, there.last) - arrival < stay) continue;
          if (best.empty()) touched_.push_back(next);
          if (best.size() <= slot) best.resize(slot + 1, kNever);
          if (best[slot] <= arrival + kTiny) continue;
          best[slot] = arrival;
          const Booking entering = occupancy(move, cells, depart);
          nodes.push_back({next, int(gap), axis, at, arrival, depart, entering.enter, can_always_stop_ ? entering.commit : kNever});
          open.push({estimate(next, axis, arrival), int(nodes.size()) - 1});
        }
      }
    }
  }
  return std::nullopt;
}

void Planner::insert(int cell, const Booking& booking) {
  auto& table = tables_[cell];
  const auto at = std::upper_bound(table.begin(), table.end(), booking, [](const Booking& a, const Booking& b) { return a.enter < b.enter; });
  table.insert(at, booking);
  if (journal_) journal_->push_back({cell, booking});
}

void Planner::undo(const Journal& journal) {
  for (auto it = journal.rbegin(); it != journal.rend(); ++it) {
    auto& table = tables_[it->first];
    for (size_t i = table.size(); i-- > 0;)
      if (table[i].robot == it->second.robot && table[i].enter == it->second.enter && table[i].leave == it->second.leave) {
        table.erase(table.begin() + long(i));
        break;
      }
  }
}

void Planner::book(const Place& start, const Leg& leg, int robot) {
  double since = start.since, commit = start.commit;
  for (const Run& run : leg.runs) {
    const int offset = run.to - run.from;
    const bool along_y = std::abs(offset) >= width_;
    const int cells = along_y ? std::abs(offset) / width_ : std::abs(offset), step = offset / cells;
    const Move& move = motion_.move(cells);
    Booking stay = occupancy(move, 0, run.depart);
    stay.enter = since, stay.commit = commit, stay.robot = robot;
    insert(run.from, stay);
    for (int k = 1; k < cells; ++k) {
      Booking pass = occupancy(move, k, run.depart);
      pass.robot = robot;
      insert(run.from + k * step, pass);
    }
    const Booking entering = occupancy(move, cells, run.depart);
    since = entering.enter, commit = entering.commit;
  }
}

void Planner::hold(const Place& at, double until, int robot) { insert(at.cell, {at.since, until, at.commit, until, robot}); }

void Planner::release(int cell, int robot) {
  auto& table = tables_[cell];
  table.erase(std::remove_if(table.begin(), table.end(), [&](const Booking& b) { return b.robot == robot && b.leave >= kNever; }), table.end());
}

void Planner::clear() { for (auto& table : tables_) table.clear(); }

void Planner::forget(double before) {
  for (auto& table : tables_)
    table.erase(std::remove_if(table.begin(), table.end(), [&](const Booking& b) { return b.leave < before && b.last < before; }), table.end());
}

}  // namespace fleet
