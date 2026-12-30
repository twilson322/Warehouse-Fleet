#include "fleet/planner.hpp"

#include <algorithm>
#include <cmath>
#include <queue>

namespace fleet {
namespace {
constexpr double kTiny = 1e-7;
constexpr double kUnreachable = 1e9;
}

Planner::Planner(const Parameters& parameters)
    : width_(parameters.width),
      height_(parameters.height),
      turn_(parameters.wheel_turn),
      reaction_(parameters.can_always_stop ? parameters.reaction : 0),
      can_always_stop_(parameters.can_always_stop),
      motion_(parameters),
      tables_(parameters.width * parameters.height),
      shelf_(size_t(parameters.width * parameters.height), 0),
      drives_(std::make_shared<std::vector<std::vector<double>>>(parameters.width * parameters.height)),
      best_(parameters.width * parameters.height) {}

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
  if (index > 0) {
    gap.from = table[index - 1].leave;
    gap.commit = table[index - 1].last + reaction_;
  }
  if (index < table.size()) {
    gap.until = table[index].enter;
    gap.last = table[index].commit - reaction_;
  }
  return gap;
}

double Planner::emptyDrive(int from, int to, int axis) const {
  const double time = drivesTo(to)[size_t(3 * from + axis)];
  return time < kUnreachable ? time : kNever;
}

void Planner::standShelf(int cell) {
  shelf_[size_t(cell)] = 1;
  drives_ = std::make_shared<std::vector<std::vector<double>>>(size_t(cells()));
}

// Searches outward from the goal, one straight run at a time. The wheels may point any way at the
// goal, and a robot whose wheels point across the next run turns them first.
const std::vector<double>& Planner::drivesTo(int goal) const {
  std::vector<double>& times = (*drives_)[size_t(goal)];
  if (!times.empty()) {
    return times;
  }
  std::vector<double> best(size_t(3 * cells()), kUnreachable);
  using Entry = std::pair<double, int>;  // time, and 3 * cell + axis
  std::priority_queue<Entry, std::vector<Entry>, std::greater<>> open;
  const auto offer = [&](int state, double time) {
    if (time < best[size_t(state)] - kTiny) {
      best[size_t(state)] = time;
      open.push({time, state});
    }
  };
  for (int axis = 0; axis < 3; ++axis) {
    offer(3 * goal + axis, 0);
  }
  constexpr int kSteps[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
  while (!open.empty()) {
    const auto [time, state] = open.top();
    open.pop();
    if (time > best[size_t(state)] + kTiny) {
      continue;
    }
    const int here = state / 3;
    const int axis_after = state % 3;  // the run that ends here left the wheels this way
    if (axis_after == 0) {
      continue;
    }
    for (const auto& step : kSteps) {
      if ((step[1] == 0 ? 1 : 2) != axis_after) {
        continue;
      }
      for (int count = 1;; ++count) {
        const int from_x = x(here) + step[0] * count;
        const int from_y = y(here) + step[1] * count;
        if (from_x < 0 || from_x >= width_ || from_y < 0 || from_y >= height_ ||
            isShelf(cell(from_x, from_y))) {
          break;
        }
        const int from = cell(from_x, from_y);
        const double whole = time + motion_.duration(count);
        for (int axis = 0; axis < 3; ++axis) {
          offer(3 * from + axis, whole + (axis != 0 && axis != axis_after ? turn_ : 0));
        }
      }
    }
  }
  times = std::move(best);
  return times;
}

// Earliest departure at which the move passes every cell between other robots' bookings and arrives
// in the given gap of the last cell, or kNever if that takes longer than `latest`.
double Planner::earliest(const std::vector<int>& path, const Move& move, double depart,
                         double latest, size_t gap) const {
  for (size_t k = 1; k < path.size();) {
    if (depart > latest) {
      return kNever;
    }
    const Booking mine = occupancy(move, int(k), depart);
    const auto& table = tables_[path[k]];
    // The last cell is occupied from here on, so only its entrance matters now.
    const bool final_cell = k + 1 == path.size();
    size_t index = 0;
    double later = depart;
    bool blocked = false;
    if (final_cell) {
      const Gap open = gapAt(path[k], gap);
      if (mine.enter < open.from - kTiny) {
        later = std::max(later, depart + open.from - mine.enter);
        blocked = true;
      }
      if (can_always_stop_ && mine.commit < open.commit - kTiny) {
        later = std::max(later, depart + open.commit - mine.commit);
        blocked = true;
      }
    } else {
      while (index < table.size()) {
        const Booking& other = table[index];
        const bool before =
            mine.leave <= other.enter + kTiny && mine.last + reaction_ <= other.commit + kTiny;
        if (before) {
          break;
        }
        const bool after =
            mine.enter >= other.leave - kTiny && mine.commit >= other.last + reaction_ - kTiny;
        if (!after) {
          if (other.leave >= kNever) {
            return kNever;
          }
          later = std::max(
              {later, depart + other.leave - mine.enter,
               can_always_stop_ ? depart + other.last + reaction_ - mine.commit : -kNever});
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
    if (std::min(gap.until, gap.last) - from >= stay) {
      return from;
    }
  }
  return kNever;
}

size_t Planner::gapHolding(int cell, double time) const {
  const auto& table = tables_[cell];
  size_t index = 0;
  while (index < table.size() && table[index].enter <= time) {
    ++index;
  }
  return index;
}

void Planner::startSearch(const Place& start, int goal, double stay) {
  for (const int cell : touched_) {
    best_[cell].clear();
  }
  touched_.clear();
  nodes_.clear();
  open_ = {};
  goal_ = goal;
  stay_ = stay;
  // No drive can end before the goal's first gap that is long enough. Without this bound, a robot
  // due in a queue would search every way of passing the time first.
  goal_opens_ = opensAt(goal, start.time + emptyDrive(start.cell, goal, start.axis), stay);
  addNode({start.cell, int(gapHolding(start.cell, start.time)), start.axis, kNoParent, start.time,
           start.time, start.since, start.commit});
}

void Planner::addNode(const Node& node) {
  // Among routes that look equally early, the one nearest the goal goes first.
  constexpr double kTieBreak = 1e-3;
  const double left = emptyDrive(node.cell, goal_, node.axis);
  const double estimate = std::max(node.time + left, goal_opens_) + kTieBreak * left;
  nodes_.push_back(node);
  open_.push({estimate, int(nodes_.size()) - 1});
}

// Keeps an arrival if none before it reached the same gap along the same axis as early.
bool Planner::improves(int cell, size_t slot, double arrival) {
  auto& best = best_[cell];
  if (slot < best.size() && best[slot] <= arrival + kTiny) {
    return false;
  }
  if (best.empty()) {
    touched_.push_back(cell);
  }
  if (best.size() <= slot) {
    best.resize(slot + 1, kNever);
  }
  best[slot] = arrival;
  return true;
}

// Adds every useful way of ending a straight drive, whose cells are in `path`, in a gap of its last
// cell.
void Planner::reachGaps(int parent, int axis, double ready, const std::vector<int>& path) {
  const Node from = nodes_[parent];
  const int cells = int(path.size()) - 1;
  const int target = path.back();
  const Move& move = motion_.move(cells);
  const Gap here = gapAt(from.cell, from.gap);
  const double latest =
      std::min(here.until - occupancy(move, 0, 0).leave, can_always_stop_ ? here.last : kNever);
  for (size_t gap = 0; gap <= tables_[target].size(); ++gap) {
    const Gap there = gapAt(target, gap);
    const bool closes_too_soon = there.until < ready + move.duration;
    const bool too_short = there.until - there.from < move.duration - move.enter[cells];
    if (closes_too_soon || too_short) {
      continue;
    }
    if (there.from - move.enter[cells] > latest) {
      break;
    }
    const size_t slot = slotOf(gap, axis);
    const auto& best = best_[target];
    if (slot < best.size() && best[slot] <= ready + move.duration + kTiny) {
      continue;
    }
    const double depart = earliest(path, move, ready, latest, gap);
    if (depart >= kNever) {
      continue;
    }
    const double arrival = depart + move.duration;
    const bool too_late = arrival > there.until || (can_always_stop_ && arrival > there.last);
    const bool cannot_stay = target == goal_ && std::min(there.until, there.last) - arrival < stay_;
    if (too_late || cannot_stay || !improves(target, slot, arrival)) {
      continue;
    }
    const Booking entering = occupancy(move, cells, depart);
    addNode({target, int(gap), axis, parent, arrival, depart, entering.enter,
             can_always_stop_ ? entering.commit : kNever});
  }
}

// Tries drives of every length in all four directions.
void Planner::expand(int index) {
  struct Direction {
    int x, y;
  };
  constexpr Direction kDirections[] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
  const Node node = nodes_[index];
  for (const Direction& direction : kDirections) {
    const int axis = direction.y == 0 ? 1 : 2;
    const bool has_to_turn = node.axis != 0 && node.axis != axis;
    const double ready = node.time + (has_to_turn ? turn_ : 0);
    path_.assign(1, node.cell);
    for (int cells = 1;; ++cells) {
      const int next_x = x(node.cell) + direction.x * cells;
      const int next_y = y(node.cell) + direction.y * cells;
      if (next_x < 0 || next_x >= width_ || next_y < 0 || next_y >= height_) {
        break;
      }
      const int next = cell(next_x, next_y);
      if (isShelf(next)) {
        break;
      }
      const auto& table = tables_[next];
      const bool closed_for_good =
          !table.empty() && table.back().leave >= kNever && table.back().enter <= ready;
      if (closed_for_good) {
        break;
      }
      path_.push_back(next);
      reachGaps(index, axis, ready, path_);
    }
  }
}

Leg Planner::traceBack(int last) const {
  const Node& end = nodes_[last];
  Leg leg;
  leg.end = {end.cell, end.since, end.commit, end.time, end.axis};
  for (int index = last; nodes_[index].parent != kNoParent; index = nodes_[index].parent) {
    const Node& node = nodes_[index];
    leg.runs.push_back({nodes_[node.parent].cell, node.cell, node.depart});
  }
  std::reverse(leg.runs.begin(), leg.runs.end());
  return leg;
}

std::optional<Leg> Planner::plan(const Place& start, int goal, double stay, int effort) {
  startSearch(start, goal, stay);
  if (goal_opens_ >= kNever) {
    return std::nullopt;
  }
  const bool already_there = start.cell == goal;
  if (already_there && gapAt(goal, nodes_[0].gap).until - start.time >= stay) {
    return Leg{{}, {start.cell, start.since, start.commit, start.time, start.axis}};
  }

  while (!open_.empty()) {
    const int index = open_.top().second;
    open_.pop();
    const Node node = nodes_[index];
    const bool is_start = node.parent == kNoParent;
    if (!is_start && node.time > best_[node.cell][slotOf(node.gap, node.axis)] + kTiny) {
      continue;  // a better way to the same place was found since
    }
    if (!is_start && node.cell == goal) {
      return traceBack(index);
    }
    if (--effort < 0) {
      return std::nullopt;
    }
    expand(index);
  }
  return std::nullopt;
}

void Planner::insert(int cell, const Booking& booking) {
  auto& table = tables_[cell];
  const auto at =
      std::upper_bound(table.begin(), table.end(), booking,
                       [](const Booking& a, const Booking& b) { return a.enter < b.enter; });
  table.insert(at, booking);
  if (journal_) {
    journal_->push_back({cell, booking});
  }
}

void Planner::undo(const Journal& journal) {
  for (auto it = journal.rbegin(); it != journal.rend(); ++it) {
    auto& table = tables_[it->first];
    for (size_t i = table.size(); i-- > 0;) {
      if (table[i].robot == it->second.robot && table[i].enter == it->second.enter &&
          table[i].leave == it->second.leave) {
        table.erase(table.begin() + long(i));
        break;
      }
    }
  }
}

void Planner::book(const Place& start, const Leg& leg, int robot) {
  double since = start.since;
  double commit = start.commit;
  for (const Run& run : leg.runs) {
    const int offset = run.to - run.from;
    const bool along_y = std::abs(offset) >= width_;
    const int cells = along_y ? std::abs(offset) / width_ : std::abs(offset);
    const int step = offset / cells;
    const Move& move = motion_.move(cells);
    Booking stay = occupancy(move, 0, run.depart);
    stay.enter = since;
    stay.commit = commit;
    stay.robot = robot;
    insert(run.from, stay);
    for (int k = 1; k < cells; ++k) {
      Booking pass = occupancy(move, k, run.depart);
      pass.robot = robot;
      insert(run.from + k * step, pass);
    }
    const Booking entering = occupancy(move, cells, run.depart);
    since = entering.enter;
    commit = entering.commit;
  }
}

void Planner::hold(const Place& at, double until, int robot) {
  insert(at.cell, {at.since, until, at.commit, until, robot});
}

void Planner::release(int cell, int robot) {
  auto& table = tables_[cell];
  table.erase(
      std::remove_if(table.begin(), table.end(),
                     [&](const Booking& b) { return b.robot == robot && b.leave >= kNever; }),
      table.end());
}

void Planner::clear() {
  for (auto& table : tables_) {
    table.clear();
  }
}

void Planner::forget(double before) {
  for (auto& table : tables_) {
    table.erase(
        std::remove_if(table.begin(), table.end(),
                       [&](const Booking& b) { return b.leave < before && b.last < before; }),
        table.end());
  }
}

}  // namespace fleet
