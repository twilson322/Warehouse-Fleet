// The engine behind the project page, compiled to WebAssembly by tools/build_web.sh. The page keeps a few warehouses
// at once, each in its own slot.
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

Look lookOf(const Sight& s) {
  if (s.broken) return kBroken;
  if (s.drives) return s.carries ? kDrivingLoaded : kDrivingEmpty;
  if (!s.busy) return s.carries ? kDrivingLoaded : kWaiting;
  return s.task == Task::kPort ? kAtPort : s.task == Task::kCharge ? kCharging : kAtStack;
}
}  // namespace

extern "C" {

void live_create(int slot, int size, int robots, int ports, int chargers, int seed, int room_to_stop, int stack_height) {
  Parameters p;
  p.width = p.height = size;
  p.robots = std::min(robots, kMostRobots);
  p.ports = ports;
  p.chargers = chargers;
  p.seed = unsigned(seed);
  p.can_always_stop = room_to_stop;
  p.stack_height = stack_height;
  slots[slot] = std::make_unique<Warehouse>(p);
}

void live_run(int slot, double time) { slots[slot]->runUntil(time); }

// Fills x, y, what the robot is doing and whether it touches another one, for every robot.
int live_look(int slot, double time) {
  const Warehouse& w = *slots[slot];
  const int robots = w.parameters().robots;
  for (int n = 0; n < robots; ++n) {
    const Sight s = w.look(n, time);
    hoists[n * 2] = float(s.hoist), hoists[n * 2 + 1] = s.carries;
    sights[n * kValues] = float(s.x), sights[n * kValues + 1] = float(s.y), sights[n * kValues + 2] = float(lookOf(s)), sights[n * kValues + 3] = 0;
  }
  constexpr float kTouching = 1 - 1e-3f;  // cells between centers
  for (int a = 0; a < robots; ++a)
    for (int b = 0; b < a; ++b)
      if (std::max(std::abs(sights[a * kValues] - sights[b * kValues]), std::abs(sights[a * kValues + 1] - sights[b * kValues + 1])) < kTouching)
        sights[a * kValues + 3] = sights[b * kValues + 3] = 1;
  return robots;
}
float* live_sights() { return sights; }
// How far each robot's gripper is lowered, and whether it holds a bin, as of the last look.
float* live_hoists() { return hoists; }
int live_stack(int slot, int cell) { return slots[slot]->stackSize(cell); }

double live_throughput(int slot, double from, double to) { return slots[slot]->throughput(from, to); }

double live_waiting(int slot, double from, double to) { return slots[slot]->shares(from, to).wait; }

// Breaks a robot, which stops the fleet, and returns when the last robot stands still.
double live_break(int slot, double time, int robot) {
  slots[slot]->breakRobot(time, robot);
  return slots[slot]->breakdowns().back().stopped;
}

void live_copy(int from, int to) { slots[to] = std::make_unique<Warehouse>(*slots[from]); }

int live_ports(int slot) {
  std::copy(slots[slot]->ports().begin(), slots[slot]->ports().end(), edge_cells);
  return int(slots[slot]->ports().size());
}
int live_chargers(int slot) {
  std::copy(slots[slot]->chargers().begin(), slots[slot]->chargers().end(), edge_cells);
  return int(slots[slot]->chargers().size());
}
int* live_cells() { return edge_cells; }

// Closest any two robots come between two times, in cells between their centers.
double live_closest(int slot, double from, double to) {
  const Warehouse& w = *slots[slot];
  replay::Shift shift{w.parameters().width, w.parameters().height, w.homes(), std::vector<std::vector<replay::Run>>(w.homes().size())};
  for (const auto& runs : {w.runs(), w.bookedRuns()})
    for (const DrivenRun& r : runs) shift.runs[size_t(r.robot)].push_back({r.from, r.to, r.depart, r.stopped_after});
  return replay::closestApproach(shift, from, to).cells;
}
}
