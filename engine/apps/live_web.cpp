// The engine behind the project page, compiled to WebAssembly by tools/build_web.sh. The page keeps
// a few warehouses at once, each in its own slot.
#include <algorithm>
#include <memory>

#include "fleet/warehouse.hpp"
#include "replay.hpp"

using namespace fleet;

namespace {
constexpr int kSlots = 6, kMostRobots = 128, kValues = 4;
std::unique_ptr<Warehouse> slots[kSlots];
float sights[kMostRobots * kValues];
float hoists[kMostRobots * 2];
int edge_cells[256];

enum Look { kDrivingEmpty, kDrivingLoaded, kAtStack, kAtPort, kCharging, kBroken, kWaiting };

Look lookOf(const Sight& shares) {
  if (shares.broken)
    return kBroken;
  if (shares.drives)
    return shares.carries ? kDrivingLoaded : kDrivingEmpty;
  if (!shares.busy)
    return shares.carries ? kDrivingLoaded : kWaiting;
  return shares.task == Task::kPort ? kAtPort : shares.task == Task::kCharge ? kCharging : kAtStack;
}
}  // namespace

extern "C" {

void live_create(int slot, int size, int robots, int ports, int chargers, int seed,
                 int room_to_stop, int stack_height) {
  Parameters parameters;
  parameters.width = parameters.height = size;
  parameters.robots = std::min(robots, kMostRobots);
  parameters.ports = ports;
  parameters.chargers = chargers;
  parameters.seed = unsigned(seed);
  parameters.can_always_stop = room_to_stop;
  parameters.stack_height = stack_height;
  slots[slot] = std::make_unique<Warehouse>(parameters);
}

void live_run(int slot, double time) {
  slots[slot]->runUntil(time);
}

// Fills x, y, what the robot is doing and whether it touches another one, for every robot.
int live_look(int slot, double time) {
  const Warehouse& warehouse = *slots[slot];
  const int robots = warehouse.parameters().robots;
  for (int n = 0; n < robots; ++n) {
    const Sight shares = warehouse.look(n, time);
    hoists[n * 2] = float(shares.hoist);
    hoists[n * 2 + 1] = shares.carries;
    sights[n * kValues] = float(shares.x);
    sights[n * kValues + 1] = float(shares.y);
    sights[n * kValues + 2] = float(lookOf(shares));
    sights[n * kValues + 3] = 0;
  }
  constexpr float kTouching = 1 - 1e-3f;  // cells between centers
  for (int a = 0; a < robots; ++a)
    for (int b = 0; b < a; ++b)
      if (std::max(std::abs(sights[a * kValues] - sights[b * kValues]),
                   std::abs(sights[a * kValues + 1] - sights[b * kValues + 1])) < kTouching)
        sights[a * kValues + 3] = sights[b * kValues + 3] = 1;
  return robots;
}
float* live_sights() {
  return sights;
}
// How far each robot's gripper is lowered, and whether it holds a bin, as of the last look.
float* live_hoists() {
  return hoists;
}
int live_stack(int slot, int cell) {
  return slots[slot]->stackSize(cell);
}

double live_throughput(int slot, double from, double to) {
  return slots[slot]->throughput(from, to);
}

double live_waiting(int slot, double from, double to) {
  return slots[slot]->shares(from, to).wait;
}

// Breaks a robot, which stops the fleet, and returns when the last robot stands still.
double live_break(int slot, double time, int robot) {
  slots[slot]->breakRobot(time, robot);
  return slots[slot]->breakdowns().back().stopped;
}

void live_copy(int from, int to) {
  slots[to] = std::make_unique<Warehouse>(*slots[from]);
}

int live_ports(int slot) {
  std::copy(slots[slot]->ports().begin(), slots[slot]->ports().end(), edge_cells);
  return int(slots[slot]->ports().size());
}
int live_chargers(int slot) {
  std::copy(slots[slot]->chargers().begin(), slots[slot]->chargers().end(), edge_cells);
  return int(slots[slot]->chargers().size());
}
int* live_cells() {
  return edge_cells;
}

// Closest any two robots come between two times, in cells between their centers.
double live_closest(int slot, double from, double to) {
  const Warehouse& warehouse = *slots[slot];
  replay::Shift shift{warehouse.parameters().width, warehouse.parameters().height,
                      warehouse.homes(),
                      std::vector<std::vector<replay::Run>>(warehouse.homes().size())};
  for (const auto& runs : {warehouse.runs(), warehouse.bookedRuns()})
    for (const DrivenRun& r : runs)
      shift.runs[size_t(r.robot)].push_back({r.from, r.to, r.depart, r.stopped_after});
  return replay::closestApproach(shift, from, to).cells;
}
}
