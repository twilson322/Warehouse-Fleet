#include "fleet/warehouse.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "../data/move_energy.hpp"

namespace fleet {
namespace {
constexpr double kGravity = 9.81;
constexpr double kForGood = kNever / 2;  // a stay without an end, small enough to add seconds to
constexpr double kRetry = 4;       // s before a robot without a route asks again
constexpr size_t kOptions = 3;  // ports and return stacks tried for one drive
constexpr int kQuick = 300, kThorough = 1 << 20;  // search steps for a drive that has alternatives, and for one that has none
constexpr double kSetAside = 30;   // s an order without a route is left alone
constexpr double kStagger = 0.5;   // s between the robots' first starts
constexpr double kCritical = 0.05; // battery share below which a robot takes no more orders

// Spreads cells evenly over two opposite edges, along x at the bottom and top or along y at the left and right.
std::vector<int> onEdges(int count, int width, int height, bool along_x) {
  std::vector<int> out;
  const int first = (count + 1) / 2, length = along_x ? width : height;
  for (int i = 0; i < count; ++i) {
    const bool second = i >= first;
    const int at = int((second ? i - first + 0.5 : i + 0.5) * length / (second ? count - first : first));
    out.push_back(along_x ? at + (second ? (height - 1) * width : 0) : at * width + (second ? width - 1 : 0));
  }
  return out;
}
}  // namespace

Warehouse::Warehouse(const Parameters& p)
    : p_(p), planner_(p), random_(p.seed), ports_(onEdges(p.ports, p.width, p.height, true)),
      chargers_(onEdges(p.chargers, p.width, p.height, false)), reserved_cell_(planner_.cells(), 0),
      stacks_(planner_.cells()), stack_busy_(planner_.cells(), -kNever), robots_(p.robots), latest_run_(size_t(p.robots), -1) {
  for (const int cell : ports_) reserved_cell_[cell] = 1;
  for (const int cell : chargers_) reserved_cell_[cell] = 1;
  std::vector<int> places;
  for (int cell = 0; cell < planner_.cells(); ++cell)
    if (!reserved_cell_[cell]) places.insert(places.end(), p.stack_height, cell);
  std::shuffle(places.begin(), places.end(), random_);
  places.resize(size_t(p.fill * double(places.size())));
  for (const int cell : places) {
    stacks_[cell].push_back(int(stack_of_.size()));
    stack_of_.push_back(cell);
  }
  ranked_.resize(stack_of_.size());
  for (size_t i = 0; i < ranked_.size(); ++i) ranked_[i] = int(i);
  std::shuffle(ranked_.begin(), ranked_.end(), random_);
  double total = 0;
  for (size_t i = 0; i < ranked_.size(); ++i) popularity_.push_back(total += std::pow(double(i + 1), -p.popularity));

  std::vector<int> starts;
  for (int cell = 0; cell < planner_.cells(); ++cell)
    if (!reserved_cell_[cell]) starts.push_back(cell);
  std::shuffle(starts.begin(), starts.end(), random_);
  std::uniform_real_distribution<double> charge(p.charge_below + 0.05, 1);
  for (int n = 0; n < p.robots; ++n) {
    robots_[n].place.cell = starts[n];
    robots_[n].place.time = kStagger * n;
    robots_[n].charge = charge(random_) * p.battery;
    homes_.push_back(starts[n]);
    planner_.hold(robots_[n].place, kNever, n);
  }
  if (p.failure_interval > 0) next_failure_ = std::exponential_distribution<double>(1 / p.failure_interval)(random_);
}

double Warehouse::hoistTime(int bins_left_in_stack) const {
  const double depth = (p_.stack_height - bins_left_in_stack) * p_.bin_height;
  return p_.grip_time + 2 * depth / p_.hoist_speed;
}

int Warehouse::drawBin() {
  const double at = std::uniform_real_distribution<double>(0, popularity_.back())(random_);
  return ranked_[size_t(std::lower_bound(popularity_.begin(), popularity_.end(), at) - popularity_.begin())];
}

void Warehouse::refillOrders(double now) {
  if (p_.order_rate <= 0) {
    while (int(orders_.size()) < std::max(3 * p_.lookahead, 3 * p_.robots)) orders_.push_back({drawBin(), now, 0});
    return;
  }
  std::exponential_distribution<double> wait(p_.order_rate);
  while (next_order_ <= now) {
    orders_.push_back({drawBin(), next_order_, 0});
    next_order_ += wait(random_);
  }
}

// The ports that could serve the robot soonest, best first.
std::vector<Stop::Option> Warehouse::closestPorts(int from, double now) const {
  const double stay = 2 * p_.port_hoist + p_.service;
  std::vector<std::pair<double, int>> ready;
  for (const int port : ports_) {
    const double away = planner_.emptyDrive(from, port);
    ready.push_back({planner_.opensAt(port, now + away, stay + p_.slack) + 1e-3 * away, port});
  }
  const size_t count = std::min(kOptions, ready.size());
  std::partial_sort(ready.begin(), ready.begin() + long(count), ready.end());
  std::vector<Stop::Option> out;
  for (size_t i = 0; i < count; ++i) out.push_back({ready[i].second, stay});
  return out;
}

// The closest stack with room that nobody is using.
int Warehouse::parkingFor(int stack, int from, double now, const std::vector<int>& taken) const {
  int best = -1;
  double nearest = kNever;
  for (int cell = 0; cell < planner_.cells(); ++cell) {
    if (reserved_cell_[cell] || cell == stack || stack_busy_[cell] > now || planner_.heldForGood(cell)) continue;
    if (std::find(taken.begin(), taken.end(), cell) != taken.end()) continue;
    if (int(stacks_[cell].size()) >= p_.stack_height) continue;
    const double away = planner_.emptyDrive(from, cell);
    if (away < nearest) nearest = away, best = cell;
  }
  return best;
}

int Warehouse::cellsOf(const Run& run) const {
  const int offset = std::abs(run.to - run.from);
  return offset >= p_.width ? offset / p_.width : offset;
}

double Warehouse::legEnergy(const Leg& leg) const {
  double joules = 0;
  for (const Run& run : leg.runs) {
    joules += kMoveEnergy[leg.stop.carries][std::min(cellsOf(run), kLongestTabulatedMove) - 1];
  }
  if (leg.stop.task != Task::kCharge) {
    const double height = leg.stop.stay * p_.hoist_speed / 4;  // half of the stay goes up, the bin's half of that loaded
    joules += p_.hoist_mass * kGravity * std::min(height, p_.stack_height * p_.bin_height) / p_.hoist_efficiency;
  }
  return joules;
}

bool Warehouse::planPending(int number, double slack, int effort) {
  Robot& robot = robots_[number];
  const Place before = robot.place;
  const auto pending = robot.pending;
  const size_t legs_before = robot.legs.size();
  planner_.release(before.cell, number);
  Planner::Journal journal;
  planner_.remember(&journal);
  bool possible = true;
  while (!robot.pending.empty()) {
    Stop stop = robot.pending.front();
    const bool last = robot.pending.size() == 1;
    auto options = stop.options;
    if (stop.task == Task::kPort) options = closestPorts(robot.place.cell, robot.place.time);
    else if (options.empty()) options = {{stop.cell, stop.stay}};
    std::optional<fleet::Leg> leg;
    for (size_t i = 0; i < options.size() && !leg; ++i) {
      stop.cell = options[i].cell, stop.stay = options[i].stay;
      leg = planner_.plan(robot.place, stop.cell, last ? kForGood : stop.stay + slack, effort);
    }
    stop.options.clear();
    if (!leg) {
      possible = false;
      break;
    }
    planner_.book(robot.place, *leg, number);
    Leg done{leg->runs, robot.place, leg->end, stop, robot.place.time, leg->end.time + stop.stay};
    robot.place = leg->end;
    robot.place.time = done.done;
    robot.legs.push_back(done);
    robot.pending.pop_front();
  }
  planner_.remember(nullptr);
  if (!possible) {
    planner_.undo(journal);
    robot.place = before;
    robot.pending = pending;
    robot.legs.resize(legs_before);
    planner_.hold(before, kNever, number);
    return false;
  }
  planner_.hold(robot.place, kNever, number);
  return true;
}

// Keeps other robots off the stacks of a mission until it has finished with them.
void Warehouse::reserveStacks(const Robot& robot) {
  for (const Leg& leg : robot.legs)
    if (!reserved_cell_[size_t(leg.stop.cell)]) stack_busy_[size_t(leg.stop.cell)] = leg.done;
}

bool Warehouse::startCharge(int number) {
  Robot& robot = robots_[number];
  int best = -1;
  double nearest = kNever;
  for (const int cell : chargers_) {
    if (planner_.heldForGood(cell)) continue;
    const double away = planner_.emptyDrive(robot.place.cell, cell, robot.place.axis);
    if (away < nearest) nearest = away, best = cell;
  }
  if (best < 0) return false;
  const double wanted = std::max(p_.charge_until * p_.battery - robot.charge, 0.0);
  robot.pending = {{Task::kCharge, best, wanted / (p_.charger_power - p_.standby_power), false}};
  if (planPending(number, p_.slack, kQuick)) return true;
  robot.pending.clear();
  return false;
}

bool Warehouse::startOrder(double now, int number) {
  Robot& robot = robots_[number];
  refillOrders(now);
  // Among the first orders in line, the one this robot can finish soonest.
  const int from = robot.place.cell;
  std::vector<std::pair<double, size_t>> choices;
  for (size_t i = 0; i < orders_.size() && int(choices.size()) < p_.lookahead; ++i) {
    const int stack = stack_of_[size_t(orders_[i].bin)];
    if (orders_[i].not_before > now || stack < 0 || stack_busy_[size_t(stack)] > now || (planner_.heldForGood(stack) && stack != from)) continue;
    const auto& bins = stacks_[size_t(stack)];
    const int above = int(bins.end() - std::find(bins.begin(), bins.end(), orders_[i].bin)) - 1;
    const double effort = planner_.emptyDrive(from, stack, robot.place.axis) + above * 2 * (hoistTime(int(bins.size())) + planner_.motion().duration(1));
    choices.push_back({effort, i});
  }
  std::sort(choices.begin(), choices.end());
  constexpr size_t kTries = 2;
  for (size_t c = 0; c < std::min(choices.size(), kTries); ++c) {
    const Order order = orders_[choices[c].second];
    const int stack = stack_of_[size_t(order.bin)];
    auto& bins = stacks_[size_t(stack)];
    const int above = int(bins.end() - std::find(bins.begin(), bins.end(), order.bin)) - 1;
    std::deque<Stop> stops;
    std::vector<int> parked;
    bool room = true;
    int level = int(bins.size());
    for (int i = 0; i < above && room; ++i, --level) {
      const int cell = parkingFor(stack, stack, now, parked);
      if (cell < 0) { room = false; break; }
      parked.push_back(cell);
      stops.push_back({Task::kDig, stack, hoistTime(level), false});
      stops.push_back({Task::kPark, cell, hoistTime(int(stacks_[size_t(cell)].size()) + 1), true});
    }
    if (!room) continue;
    stops.push_back({Task::kLift, stack, hoistTime(level), false});
    stops.push_back({Task::kPort, -1, 2 * p_.port_hoist + p_.service, true});
    // Where the bin goes back: between its old stack and the place closest to a port, whichever is free when it gets there.
    const int port_cell = closestPorts(stack, now).front().cell;
    std::vector<std::pair<double, int>> backs;
    for (int cell = 0; cell < planner_.cells(); ++cell) {
      if (reserved_cell_[size_t(cell)] || std::find(parked.begin(), parked.end(), cell) != parked.end()) continue;
      if (cell != stack && (stack_busy_[size_t(cell)] > now || planner_.heldForGood(cell) || int(stacks_[size_t(cell)].size()) >= p_.stack_height)) continue;
      backs.push_back({p_.return_pull * planner_.emptyDrive(port_cell, cell) + (1 - p_.return_pull) * planner_.emptyDrive(stack, cell), cell});
    }
    const size_t count = std::min(kOptions, backs.size());
    std::partial_sort(backs.begin(), backs.begin() + long(count), backs.end());
    Stop put{Task::kReturn, -1, 0, true};
    for (size_t i = 0; i < count; ++i)
      put.options.push_back({backs[i].second, hoistTime(backs[i].second == stack ? level : int(stacks_[size_t(backs[i].second)].size()) + 1)});
    stops.push_back(put);
    robot.pending = stops;
    robot.ordered = order.placed;
    robot.dug = above;
    if (!planPending(number, p_.slack, kQuick)) {
      robot.pending.clear();
      orders_[choices[c].second].not_before = now + kSetAside;
      ++failed_plans_;
      continue;
    }
    for (const int cell : parked) {
      const int bin = bins.back();
      bins.pop_back();
      stacks_[size_t(cell)].push_back(bin);
      stack_of_[size_t(bin)] = cell;
    }
    const int back = robot.legs.back().stop.cell;
    bins.pop_back();
    stacks_[size_t(back)].push_back(order.bin);
    stack_of_[size_t(order.bin)] = back;
    reserveStacks(robot);
    orders_.erase(orders_.begin() + long(choices[c].second));
    return true;
  }
  return false;
}

// Turns legs that nothing can cancel any more into the log.
void Warehouse::finishLegs(Robot& robot, int number, double now) {
  while (!robot.legs.empty() && robot.legs.front().done <= now) {
    const Leg leg = robot.legs.front();
    robot.legs.erase(robot.legs.begin());
    double moving = 0;
    for (const Run& run : leg.runs) {
      const int cells = cellsOf(run);
      runs_.push_back({number, run.from, run.to, run.depart, cells, leg.stop.carries});
      latest_run_[size_t(number)] = int(runs_.size()) - 1;
      activities_.push_back({run.depart, run.depart + planner_.motion().duration(cells), leg.stop.task, true});
      moving += planner_.motion().duration(cells);
    }
    activities_.push_back({leg.end.time, leg.done, leg.stop.task, false});
    robot.charge -= legEnergy(leg) + p_.standby_power * (leg.done - leg.start);
    if (leg.stop.task == Task::kCharge) robot.charge = std::min(robot.charge + p_.charger_power * leg.stop.stay, p_.charge_until * p_.battery);
    lowest_charge_ = std::min(lowest_charge_, robot.charge / p_.battery);
    if (leg.stop.task == Task::kPort) deliveries_.push_back({robot.ordered, leg.done - p_.port_hoist, robot.dug});
  }
}

void Warehouse::step(double now, int number) {
  Robot& robot = robots_[number];
  finishLegs(robot, number, now);
  bool busy = false;
  if (!robot.pending.empty()) {
    busy = planPending(number, p_.slack, kThorough) || planPending(number, kForGood, kThorough);
    if (busy) reserveStacks(robot);
  } else {
    const double share = robot.charge / p_.battery;
    if (share < p_.charge_below) busy = startCharge(number);
    if (!busy && share > kCritical) busy = startOrder(now, number);
  }
  if (!busy) {
    double again = now + kRetry;
    if (p_.order_rate > 0 && robot.pending.empty() && orders_.empty()) again = std::max(now + 1e-3, next_order_);
    robot.charge -= p_.standby_power * (again - now);
    robot.place.time = again;
  }
  if (now > purged_ + 30) {
    planner_.forget(now - 1);
    purged_ = now;
  }
}

void Warehouse::runUntil(double time) {
  while (true) {
    int next = 0;
    for (int n = 1; n < p_.robots; ++n)
      if (robots_[n].place.time < robots_[next].place.time) next = n;
    const double now = robots_[next].place.time;
    if (next_failure_ < std::min(now, time)) {
      const double failure = next_failure_;
      next_failure_ = failure + std::exponential_distribution<double>(1 / p_.failure_interval)(random_);
      breakRobot(failure, std::uniform_int_distribution<int>(0, p_.robots - 1)(random_));
      continue;
    }
    if (now >= time) break;
    step(now, next);
  }
  for (int n = 0; n < p_.robots; ++n) finishLegs(robots_[size_t(n)], n, time);
}

void Warehouse::breakRobot(double time, int broken) {
  double stopped = time;
  const Motion& motion = planner_.motion();
  for (int n = 0; n < p_.robots; ++n) {
    Robot& robot = robots_[n];
    finishLegs(robot, n, time);
    if (robot.legs.empty()) {
      robot.place.time = std::max(robot.place.time, time);
      robot.place.since = robot.place.commit = -kNever;
      continue;
    }
    Leg& leg = robot.legs.front();
    std::deque<Stop> left;
    Place rest = leg.from;
    rest.time = time;
    if (time >= leg.end.time) {
      // Standing at its stop, it finishes what it is doing there. The others need not wait for that.
      const Leg current = leg;
      std::deque<Stop> after;
      for (size_t i = 1; i < robot.legs.size(); ++i) after.push_back(robot.legs[i].stop);
      robot.legs.resize(1);
      finishLegs(robot, n, current.done);
      rest = current.end;
      rest.time = current.done;
      left = after;
    } else {
      for (const Run& run : leg.runs) {
        if (run.depart > time) break;
        const int offset = run.to - run.from;
        const bool along_y = std::abs(offset) >= p_.width;
        const int cells = along_y ? std::abs(offset) / p_.width : std::abs(offset), step = offset / cells;
        int stop = cells;
        for (int k = 1; k < cells; ++k)
          if (motion.move(cells).last[size_t(k)] >= time + p_.reaction - run.depart) { stop = k; break; }
        runs_.push_back({n, run.from, run.to, run.depart, stop, leg.stop.carries});
        latest_run_[size_t(n)] = int(runs_.size()) - 1;
        const double at_rest = run.depart + motion.rest(cells, stop);
        activities_.push_back({run.depart, at_rest, leg.stop.task, true});
        robot.charge -= kMoveEnergy[leg.stop.carries][std::min(stop, kLongestTabulatedMove) - 1];
        rest.cell = run.from + stop * step;
        rest.axis = along_y ? 2 : 1;
        rest.time = std::max(time, at_rest);
      }
      robot.charge -= p_.standby_power * std::max(0.0, rest.time - leg.start);
      stopped = std::max(stopped, rest.time);
      for (const Leg& planned : robot.legs) left.push_back(planned.stop);
    }
    robot.legs.clear();
    left.insert(left.end(), robot.pending.begin(), robot.pending.end());
    robot.pending = left;
    robot.place = rest;
    robot.place.since = robot.place.commit = -kNever;
  }
  // Everyone stands still, so every booking starts over from where they are.
  const double resume = stopped + p_.restart_delay;
  planner_.clear();
  for (int n = 0; n < p_.robots; ++n) {
    Robot& robot = robots_[n];
    robot.place.time = std::max(robot.place.time, resume);
    planner_.hold(robot.place, kNever, n);
    for (const Stop& stop : robot.pending)
      if (stop.cell >= 0 && stop.task != Task::kCharge) stack_busy_[size_t(stop.cell)] = kNever;
  }
  robots_[broken].place.time = std::max(robots_[broken].place.time, stopped + p_.repair_time);
  outages_.push_back({stopped, robots_[broken].place.time});
  breakdowns_.push_back({time, stopped, resume, broken, robots_[broken].place.cell});
}

std::vector<DrivenRun> Warehouse::bookedRuns() const {
  std::vector<DrivenRun> out;
  for (int n = 0; n < p_.robots; ++n)
    for (const Leg& leg : robots_[size_t(n)].legs)
      for (const Run& run : leg.runs) out.push_back({n, run.from, run.to, run.depart, cellsOf(run), leg.stop.carries});
  return out;
}

Sight Warehouse::look(int number, double time) const {
  const Robot& robot = robots_[size_t(number)];
  Sight out;
  int cell = homes_[size_t(number)];
  const auto follow = [&](int from, int to, int stop, double depart) {
    const int offset = to - from;
    const bool along_y = std::abs(offset) >= p_.width;
    const int cells = along_y ? std::abs(offset) / p_.width : std::abs(offset);
    const double driven = planner_.motion().position(cells, stop, time - depart) / p_.pitch * (offset > 0 ? 1 : -1);
    out.x = planner_.x(from) + (along_y ? 0 : driven);
    out.y = planner_.y(from) + (along_y ? driven : 0);
    out.drives = time - depart < planner_.motion().rest(cells, stop);
  };
  out.x = planner_.x(cell), out.y = planner_.y(cell);
  if (const int last = latest_run_[size_t(number)]; last >= 0) {
    const DrivenRun& run = runs_[size_t(last)];
    follow(run.from, run.to, run.stopped_after, run.depart);
  }
  // A robot stopped by a breakdown still holds the bin its next stop is for.
  out.carries = !robot.pending.empty() && robot.pending.front().carries;
  for (const Leg& leg : robot.legs) {
    if (leg.start > time) break;
    out.task = leg.stop.task, out.carries = leg.stop.carries, out.busy = true;
    for (const Run& run : leg.runs)
      if (run.depart <= time) follow(run.from, run.to, cellsOf(run), run.depart);
    if (time < leg.end.time || leg.stop.task == Task::kPort || leg.stop.task == Task::kCharge) continue;
    // Half of the stay goes into lowering the gripper and half into raising it. The bin changes hands in between.
    const double part = std::min(1.0, (time - leg.end.time) / (leg.done - leg.end.time));
    out.hoist = 1 - std::abs(2 * part - 1);
    if (part >= 0.5) out.carries = !leg.stop.carries;
  }
  if (!breakdowns_.empty())
    for (size_t i = 0; i < breakdowns_.size(); ++i)
      out.broken = out.broken || (breakdowns_[i].robot == number && time >= breakdowns_[i].time && time < outages_[i].second);
  return out;
}

double Warehouse::throughput(double from, double to) const {
  const auto count = std::count_if(deliveries_.begin(), deliveries_.end(), [&](const Delivery& d) { return d.picked >= from && d.picked < to; });
  return 3600 * double(count) / (to - from);
}

Shares Warehouse::shares(double from, double to) const {
  Shares out;
  const double whole = p_.robots * (to - from);
  double known = 0;
  const auto add = [&](const Activity& a) {
    const double span = std::min(a.to, to) - std::max(a.from, from);
    if (span <= 0) return;
    known += span;
    (a.drive ? out.drive : a.task == Task::kPort ? out.port : a.task == Task::kCharge ? out.charge : out.hoist) += span / whole;
  };
  for (const Activity& a : activities_) add(a);
  for (const Robot& robot : robots_)
    for (const Leg& leg : robot.legs) {
      for (const Run& run : leg.runs) add({run.depart, run.depart + planner_.motion().duration(cellsOf(run)), leg.stop.task, true});
      add({leg.end.time, leg.done, leg.stop.task, false});
    }
  for (const auto& [begin, end] : outages_) out.broken += std::max(0.0, std::min(end, to) - std::max(begin, from)) / whole;
  out.wait = std::max(0.0, 1 - known / whole - out.broken);
  return out;
}

}  // namespace fleet
