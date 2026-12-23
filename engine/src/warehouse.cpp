#include "fleet/warehouse.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "../data/move_energy.hpp"

namespace fleet {
namespace {
constexpr double kGravity = 9.81;
constexpr double kForGood = kNever / 2;  // a stay without an end, small enough to add seconds to
constexpr double kRetry = 4;             // s before a robot without a route asks again
constexpr size_t kOptions = 3;           // ports and return stacks tried for one drive
constexpr int kQuick = 300, kThorough = 1 << 20;  // search steps for a drive that has alternatives,
                                                  // and for one that has none
constexpr double kSetAside = 30;                  // s an order without a route is left alone
constexpr double kStagger = 0.5;                  // s between the robots' first starts
constexpr double kCritical = 0.05;  // battery share below which a robot takes no more orders

// Spreads cells evenly over two opposite edges, along x at the bottom and top or along y at the
// left and right.
std::vector<int> onEdges(int count, int width, int height, bool along_x) {
  std::vector<int> out;
  const int first = (count + 1) / 2;
  const int length = along_x ? width : height;
  for (int i = 0; i < count; ++i) {
    const bool second = i >= first;
    const int at =
        int((second ? i - first + 0.5 : i + 0.5) * length / (second ? count - first : first));
    out.push_back(along_x ? at + (second ? (height - 1) * width : 0)
                          : at * width + (second ? width - 1 : 0));
  }
  return out;
}
}  // namespace

Warehouse::Warehouse(const Parameters& parameters)
    : parameters_(parameters),
      planner_(parameters),
      random_(parameters.seed),
      ports_(onEdges(parameters.ports, parameters.width, parameters.height, true)),
      chargers_(onEdges(parameters.chargers, parameters.width, parameters.height, false)),
      reserved_cell_(planner_.cells(), 0),
      stacks_(planner_.cells()),
      stack_busy_(planner_.cells(), -kNever),
      robots_(parameters.robots),
      latest_run_(size_t(parameters.robots), -1) {
  for (const int cell : ports_) {
    reserved_cell_[cell] = 1;
  }
  for (const int cell : chargers_) {
    reserved_cell_[cell] = 1;
  }
  std::vector<int> places;
  for (int cell = 0; cell < planner_.cells(); ++cell) {
    if (!reserved_cell_[cell]) {
      places.insert(places.end(), parameters.stack_height, cell);
    }
  }
  std::shuffle(places.begin(), places.end(), random_);
  places.resize(size_t(parameters.fill * double(places.size())));
  for (const int cell : places) {
    stacks_[cell].push_back(int(stack_of_.size()));
    stack_of_.push_back(cell);
  }
  ranked_.resize(stack_of_.size());
  for (size_t i = 0; i < ranked_.size(); ++i) {
    ranked_[i] = int(i);
  }
  std::shuffle(ranked_.begin(), ranked_.end(), random_);
  double total = 0;
  for (size_t i = 0; i < ranked_.size(); ++i) {
    popularity_.push_back(total += std::pow(double(i + 1), -parameters.popularity));
  }

  std::vector<int> starts;
  for (int cell = 0; cell < planner_.cells(); ++cell) {
    if (!reserved_cell_[cell]) {
      starts.push_back(cell);
    }
  }
  std::shuffle(starts.begin(), starts.end(), random_);
  std::uniform_real_distribution<double> charge(parameters.charge_below + 0.05, 1);
  for (int number = 0; number < parameters.robots; ++number) {
    robots_[number].place.cell = starts[number];
    robots_[number].place.time = kStagger * number;
    robots_[number].charge = charge(random_) * parameters.battery;
    homes_.push_back(starts[number]);
    planner_.hold(robots_[number].place, kNever, number);
  }
  if (parameters.failure_interval > 0) {
    next_failure_ = std::exponential_distribution<double>(1 / parameters.failure_interval)(random_);
  }
}

double Warehouse::hoistTime(int bins_left_in_stack) const {
  const double depth = (parameters_.stack_height - bins_left_in_stack) * parameters_.bin_height;
  return parameters_.grip_time + 2 * depth / parameters_.hoist_speed;
}

int Warehouse::drawBin() {
  const double at = std::uniform_real_distribution<double>(0, popularity_.back())(random_);
  return ranked_[size_t(std::lower_bound(popularity_.begin(), popularity_.end(), at) -
                        popularity_.begin())];
}

void Warehouse::refillOrders(double now) {
  if (parameters_.order_rate <= 0) {
    while (int(orders_.size()) < std::max(3 * parameters_.lookahead, 3 * parameters_.robots)) {
      orders_.push_back({drawBin(), now, 0});
    }
    return;
  }
  std::exponential_distribution<double> wait(parameters_.order_rate);
  while (next_order_ <= now) {
    orders_.push_back({drawBin(), next_order_, 0});
    next_order_ += wait(random_);
  }
}

// The ports that could serve the robot soonest, best first.
std::vector<Stop::Option> Warehouse::closestPorts(int from, double now) const {
  const double stay = 2 * parameters_.port_hoist + parameters_.service;
  std::vector<std::pair<double, int>> ready;
  for (const int port : ports_) {
    const double away = planner_.emptyDrive(from, port);
    ready.push_back(
        {planner_.opensAt(port, now + away, stay + parameters_.slack) + 1e-3 * away, port});
  }
  const size_t count = std::min(kOptions, ready.size());
  std::partial_sort(ready.begin(), ready.begin() + long(count), ready.end());
  std::vector<Stop::Option> out;
  for (size_t i = 0; i < count; ++i) {
    out.push_back({ready[i].second, stay});
  }
  return out;
}

// The closest stack with room that nobody is using.
int Warehouse::parkingFor(int stack, int from, double now, const std::vector<int>& taken) const {
  int best = -1;
  double nearest = kNever;
  for (int cell = 0; cell < planner_.cells(); ++cell) {
    if (reserved_cell_[cell] || cell == stack || stack_busy_[cell] > now ||
        planner_.heldForGood(cell)) {
      continue;
    }
    if (std::find(taken.begin(), taken.end(), cell) != taken.end()) {
      continue;
    }
    if (int(stacks_[cell].size()) >= parameters_.stack_height) {
      continue;
    }
    const double away = planner_.emptyDrive(from, cell);
    if (away < nearest) {
      nearest = away;
      best = cell;
    }
  }
  return best;
}

int Warehouse::cellsOf(const Run& run) const {
  const int offset = std::abs(run.to - run.from);
  return offset >= parameters_.width ? offset / parameters_.width : offset;
}

double Warehouse::legEnergy(const Leg& leg) const {
  double joules = 0;
  for (const Run& run : leg.runs) {
    joules += kMoveEnergy[leg.stop.carries][std::min(cellsOf(run), kLongestTabulatedMove) - 1];
  }
  if (leg.stop.task != Task::kCharge) {
    const double height = leg.stop.stay * parameters_.hoist_speed /
                          4;  // half of the stay goes up, the bin's half of that loaded
    joules += parameters_.hoist_mass * kGravity *
              std::min(height, parameters_.stack_height * parameters_.bin_height) /
              parameters_.hoist_efficiency;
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
    if (stop.task == Task::kPort) {
      options = closestPorts(robot.place.cell, robot.place.time);
    } else if (options.empty()) {
      options = {{stop.cell, stop.stay}};
    }
    std::optional<fleet::Leg> leg;
    for (size_t i = 0; i < options.size() && !leg; ++i) {
      stop.cell = options[i].cell;
      stop.stay = options[i].stay;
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
  for (const Leg& leg : robot.legs) {
    if (!reserved_cell_[size_t(leg.stop.cell)]) {
      stack_busy_[size_t(leg.stop.cell)] = leg.done;
    }
  }
}

bool Warehouse::startCharge(int number) {
  Robot& robot = robots_[number];
  int best = -1;
  double nearest = kNever;
  for (const int cell : chargers_) {
    if (planner_.heldForGood(cell)) {
      continue;
    }
    const double away = planner_.emptyDrive(robot.place.cell, cell, robot.place.axis);
    if (away < nearest) {
      nearest = away;
      best = cell;
    }
  }
  if (best < 0) {
    return false;
  }
  const double wanted =
      std::max(parameters_.charge_until * parameters_.battery - robot.charge, 0.0);
  robot.pending = {{Task::kCharge, best,
                    wanted / (parameters_.charger_power - parameters_.standby_power), false}};
  if (planPending(number, parameters_.slack, kQuick)) {
    return true;
  }
  robot.pending.clear();
  return false;
}

int Warehouse::binsAbove(int bin) const {
  const auto& bins = stacks_[size_t(stack_of_[size_t(bin)])];
  return int(bins.end() - std::find(bins.begin(), bins.end(), bin)) - 1;
}

// Positions in the line of the orders that a robot could take now, the quickest to finish first.
std::vector<size_t> Warehouse::rankOrders(double now, const Place& robot) const {
  std::vector<std::pair<double, size_t>> by_effort;
  for (size_t i = 0; i < orders_.size() && int(by_effort.size()) < parameters_.lookahead; ++i) {
    const Order& order = orders_[i];
    const int stack = stack_of_[size_t(order.bin)];
    const bool bin_is_away = stack < 0;
    if (order.not_before > now || bin_is_away || stack_busy_[size_t(stack)] > now ||
        (planner_.heldForGood(stack) && stack != robot.cell)) {
      continue;
    }
    const double dig_one =
        2 * (hoistTime(int(stacks_[size_t(stack)].size())) + planner_.motion().duration(1));
    const double effort =
        planner_.emptyDrive(robot.cell, stack, robot.axis) + binsAbove(order.bin) * dig_one;
    by_effort.push_back({effort, i});
  }
  std::sort(by_effort.begin(), by_effort.end());
  std::vector<size_t> ranked;
  for (const auto& [effort, position] : by_effort) {
    ranked.push_back(position);
  }
  return ranked;
}

// Where a bin can go back to: between its old stack and the place closest to a port, whichever is
// free when the robot gets there.
std::vector<Stop::Option> Warehouse::returnOptions(int stack, int level, double now,
                                                   const std::vector<int>& parked) const {
  const int port_cell = closestPorts(stack, now).front().cell;
  std::vector<std::pair<double, int>> by_distance;
  for (int cell = 0; cell < planner_.cells(); ++cell) {
    const bool gets_a_dug_bin = std::find(parked.begin(), parked.end(), cell) != parked.end();
    if (reserved_cell_[size_t(cell)] || gets_a_dug_bin) {
      continue;
    }
    const bool in_use = stack_busy_[size_t(cell)] > now || planner_.heldForGood(cell);
    const bool full = int(stacks_[size_t(cell)].size()) >= parameters_.stack_height;
    if (cell != stack && (in_use || full)) {
      continue;
    }
    const double distance = parameters_.return_pull * planner_.emptyDrive(port_cell, cell) +
                            (1 - parameters_.return_pull) * planner_.emptyDrive(stack, cell);
    by_distance.push_back({distance, cell});
  }
  const size_t count = std::min(kOptions, by_distance.size());
  std::partial_sort(by_distance.begin(), by_distance.begin() + long(count), by_distance.end());
  std::vector<Stop::Option> options;
  for (size_t i = 0; i < count; ++i) {
    const int cell = by_distance[i].second;
    const int new_level = cell == stack ? level : int(stacks_[size_t(cell)].size()) + 1;
    options.push_back({cell, hoistTime(new_level)});
  }
  return options;
}

// The stops that dig out a bin, take it to a port and bring it back. `parked` receives the cells
// that the bins above it move to. Without room for those there is no mission.
std::optional<std::deque<Stop>> Warehouse::missionFor(int bin, double now,
                                                      std::vector<int>& parked) const {
  const int stack = stack_of_[size_t(bin)];
  std::deque<Stop> stops;
  int level = int(stacks_[size_t(stack)].size());
  for (int dug = 0; dug < binsAbove(bin); ++dug, --level) {
    const int cell = parkingFor(stack, stack, now, parked);
    if (cell < 0) {
      return std::nullopt;
    }
    parked.push_back(cell);
    stops.push_back({Task::kDig, stack, hoistTime(level), false});
    stops.push_back({Task::kPark, cell, hoistTime(int(stacks_[size_t(cell)].size()) + 1), true});
  }
  stops.push_back({Task::kLift, stack, hoistTime(level), false});
  stops.push_back({Task::kPort, -1, 2 * parameters_.port_hoist + parameters_.service, true});
  Stop put_back{Task::kReturn, -1, 0, true};
  put_back.options = returnOptions(stack, level, now, parked);
  stops.push_back(put_back);
  return stops;
}

void Warehouse::moveTopBin(int from, int to) {
  const int bin = stacks_[size_t(from)].back();
  stacks_[size_t(from)].pop_back();
  stacks_[size_t(to)].push_back(bin);
  stack_of_[size_t(bin)] = to;
}

bool Warehouse::startOrder(double now, int number) {
  constexpr size_t kTries = 2;
  Robot& robot = robots_[number];
  refillOrders(now);
  std::vector<size_t> candidates = rankOrders(now, robot.place);
  candidates.resize(std::min(candidates.size(), kTries));

  for (const size_t position : candidates) {
    const Order order = orders_[position];
    const int stack = stack_of_[size_t(order.bin)];
    std::vector<int> parked;
    const auto mission = missionFor(order.bin, now, parked);
    if (!mission) {
      continue;
    }
    robot.pending = *mission;
    robot.ordered = order.placed;
    robot.dug = int(parked.size());
    if (!planPending(number, parameters_.slack, kQuick)) {
      robot.pending.clear();
      orders_[position].not_before = now + kSetAside;
      ++failed_plans_;
      continue;
    }
    for (const int cell : parked) {
      moveTopBin(stack, cell);
    }
    moveTopBin(stack, robot.legs.back().stop.cell);
    reserveStacks(robot);
    orders_.erase(orders_.begin() + long(position));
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
      activities_.push_back(
          {run.depart, run.depart + planner_.motion().duration(cells), leg.stop.task, true});
      moving += planner_.motion().duration(cells);
    }
    activities_.push_back({leg.end.time, leg.done, leg.stop.task, false});
    robot.charge -= legEnergy(leg) + parameters_.standby_power * (leg.done - leg.start);
    if (leg.stop.task == Task::kCharge) {
      robot.charge = std::min(robot.charge + parameters_.charger_power * leg.stop.stay,
                              parameters_.charge_until * parameters_.battery);
    }
    lowest_charge_ = std::min(lowest_charge_, robot.charge / parameters_.battery);
    if (leg.stop.task == Task::kPort) {
      deliveries_.push_back({robot.ordered, leg.done - parameters_.port_hoist, robot.dug});
    }
  }
}

void Warehouse::step(double now, int number) {
  Robot& robot = robots_[number];
  finishLegs(robot, number, now);
  bool busy = false;
  if (!robot.pending.empty()) {
    busy = planPending(number, parameters_.slack, kThorough) ||
           planPending(number, kForGood, kThorough);
    if (busy) {
      reserveStacks(robot);
    }
  } else {
    const double share = robot.charge / parameters_.battery;
    if (share < parameters_.charge_below) {
      busy = startCharge(number);
    }
    if (!busy && share > kCritical) {
      busy = startOrder(now, number);
    }
  }
  if (!busy) {
    double again = now + kRetry;
    if (parameters_.order_rate > 0 && robot.pending.empty() && orders_.empty()) {
      again = std::max(now + 1e-3, next_order_);
    }
    robot.charge -= parameters_.standby_power * (again - now);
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
    for (int number = 1; number < parameters_.robots; ++number) {
      if (robots_[number].place.time < robots_[next].place.time) {
        next = number;
      }
    }
    const double now = robots_[next].place.time;
    if (next_failure_ < std::min(now, time)) {
      const double failure = next_failure_;
      next_failure_ = failure + std::exponential_distribution<double>(
                                    1 / parameters_.failure_interval)(random_);
      breakRobot(failure, std::uniform_int_distribution<int>(0, parameters_.robots - 1)(random_));
      continue;
    }
    if (now >= time) {
      break;
    }
    step(now, next);
  }
  for (int number = 0; number < parameters_.robots; ++number) {
    finishLegs(robots_[size_t(number)], number, time);
  }
}

// Brakes a robot on its way at the nearest cell it can still stop at. Returns where it comes to
// rest.
Place Warehouse::brake(int number, const Leg& leg, double time) {
  Robot& robot = robots_[size_t(number)];
  const Motion& motion = planner_.motion();
  Place rest = leg.from;
  rest.time = time;
  for (const Run& run : leg.runs) {
    if (run.depart > time) {
      break;
    }
    const int cells = cellsOf(run);
    const bool along_y = std::abs(run.to - run.from) >= parameters_.width;
    const int step = (run.to - run.from) / cells;
    int driven = 1;
    while (driven < cells &&
           motion.move(cells).last[size_t(driven)] < time + parameters_.reaction - run.depart) {
      ++driven;
    }
    runs_.push_back({number, run.from, run.to, run.depart, driven, leg.stop.carries});
    latest_run_[size_t(number)] = int(runs_.size()) - 1;
    const double at_rest = run.depart + motion.rest(cells, driven);
    activities_.push_back({run.depart, at_rest, leg.stop.task, true});
    robot.charge -= kMoveEnergy[leg.stop.carries][std::min(driven, kLongestTabulatedMove) - 1];
    rest.cell = run.from + driven * step;
    rest.axis = along_y ? 2 : 1;
    rest.time = std::max(time, at_rest);
  }
  robot.charge -= parameters_.standby_power * std::max(0.0, rest.time - leg.start);
  return rest;
}

// Takes away a robot's plans, but not its tasks. Returns when it stops moving.
double Warehouse::interrupt(int number, double time) {
  Robot& robot = robots_[size_t(number)];
  finishLegs(robot, number, time);
  double stopped = time;
  if (robot.legs.empty()) {
    robot.place.time = std::max(robot.place.time, time);
  } else {
    const Leg current = robot.legs.front();
    const bool at_its_stop = time >= current.end.time;
    std::deque<Stop> tasks;
    for (size_t i = at_its_stop ? 1 : 0; i < robot.legs.size(); ++i) {
      tasks.push_back(robot.legs[i].stop);
    }
    if (at_its_stop) {
      // It finishes what it is doing there. The others need not wait for that.
      robot.legs.resize(1);
      finishLegs(robot, number, current.done);
      robot.place = current.end;
      robot.place.time = current.done;
    } else {
      robot.place = brake(number, current, time);
      stopped = robot.place.time;
    }
    robot.legs.clear();
    robot.pending.insert(robot.pending.begin(), tasks.begin(), tasks.end());
  }
  robot.place.since = robot.place.commit = -kNever;
  return stopped;
}

void Warehouse::breakRobot(double time, int broken) {
  double stopped = time;
  for (int number = 0; number < parameters_.robots; ++number) {
    stopped = std::max(stopped, interrupt(number, time));
  }
  // Everyone stands still, so every booking starts over from where they are.
  const double resume = stopped + parameters_.restart_delay;
  planner_.clear();
  for (int number = 0; number < parameters_.robots; ++number) {
    Robot& robot = robots_[size_t(number)];
    robot.place.time = std::max(robot.place.time, resume);
    planner_.hold(robot.place, kNever, number);
    for (const Stop& stop : robot.pending) {
      if (stop.cell >= 0 && stop.task != Task::kCharge) {
        stack_busy_[size_t(stop.cell)] = kNever;
      }
    }
  }
  Place& repair = robots_[size_t(broken)].place;
  repair.time = std::max(repair.time, stopped + parameters_.repair_time);
  outages_.push_back({stopped, repair.time});
  breakdowns_.push_back({time, stopped, resume, broken, repair.cell});
}

std::vector<DrivenRun> Warehouse::bookedRuns() const {
  std::vector<DrivenRun> out;
  for (int number = 0; number < parameters_.robots; ++number) {
    for (const Leg& leg : robots_[size_t(number)].legs) {
      for (const Run& run : leg.runs) {
        out.push_back({number, run.from, run.to, run.depart, cellsOf(run), leg.stop.carries});
      }
    }
  }
  return out;
}

Sight Warehouse::look(int number, double time) const {
  const Robot& robot = robots_[size_t(number)];
  Sight out;
  int cell = homes_[size_t(number)];
  const auto follow = [&](int from, int to, int stop, double depart) {
    const int offset = to - from;
    const bool along_y = std::abs(offset) >= parameters_.width;
    const int cells = along_y ? std::abs(offset) / parameters_.width : std::abs(offset);
    const double driven = planner_.motion().position(cells, stop, time - depart) /
                          parameters_.pitch * (offset > 0 ? 1 : -1);
    out.x = planner_.x(from) + (along_y ? 0 : driven);
    out.y = planner_.y(from) + (along_y ? driven : 0);
    out.drives = time - depart < planner_.motion().rest(cells, stop);
  };
  out.x = planner_.x(cell);
  out.y = planner_.y(cell);
  if (const int last = latest_run_[size_t(number)]; last >= 0) {
    const DrivenRun& run = runs_[size_t(last)];
    follow(run.from, run.to, run.stopped_after, run.depart);
  }
  // A robot stopped by a breakdown still holds the bin its next stop is for.
  out.carries = !robot.pending.empty() && robot.pending.front().carries;
  for (const Leg& leg : robot.legs) {
    if (leg.start > time) {
      break;
    }
    out.task = leg.stop.task;
    out.carries = leg.stop.carries;
    out.busy = true;
    for (const Run& run : leg.runs) {
      if (run.depart <= time) {
        follow(run.from, run.to, cellsOf(run), run.depart);
      }
    }
    if (time < leg.end.time || leg.stop.task == Task::kPort || leg.stop.task == Task::kCharge) {
      continue;
    }
    // Half of the stay goes into lowering the gripper and half into raising it. The bin changes
    // hands in between.
    const double part = std::min(1.0, (time - leg.end.time) / (leg.done - leg.end.time));
    out.hoist = 1 - std::abs(2 * part - 1);
    if (part >= 0.5) {
      out.carries = !leg.stop.carries;
    }
  }
  if (!breakdowns_.empty()) {
    for (size_t i = 0; i < breakdowns_.size(); ++i) {
      out.broken = out.broken || (breakdowns_[i].robot == number && time >= breakdowns_[i].time &&
                                  time < outages_[i].second);
    }
  }
  return out;
}

double Warehouse::throughput(double from, double to) const {
  const auto count = std::count_if(deliveries_.begin(), deliveries_.end(), [&](const Delivery& d) {
    return d.picked >= from && d.picked < to;
  });
  return 3600 * double(count) / (to - from);
}

Shares Warehouse::shares(double from, double to) const {
  Shares out;
  const double whole = parameters_.robots * (to - from);
  double known = 0;
  const auto add = [&](const Activity& a) {
    const double span = std::min(a.to, to) - std::max(a.from, from);
    if (span <= 0) {
      return;
    }
    known += span;
    (a.drive                   ? out.drive
     : a.task == Task::kPort   ? out.port
     : a.task == Task::kCharge ? out.charge
                               : out.hoist) += span / whole;
  };
  for (const Activity& a : activities_) {
    add(a);
  }
  for (const Robot& robot : robots_) {
    for (const Leg& leg : robot.legs) {
      for (const Run& run : leg.runs) {
        add({run.depart, run.depart + planner_.motion().duration(cellsOf(run)), leg.stop.task,
             true});
      }
      add({leg.end.time, leg.done, leg.stop.task, false});
    }
  }
  for (const auto& [begin, end] : outages_) {
    out.broken += std::max(0.0, std::min(end, to) - std::max(begin, from)) / whole;
  }
  out.wait = std::max(0.0, 1 - known / whole - out.broken);
  return out;
}

}  // namespace fleet
