#pragma once
#include <deque>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include "fleet/planner.hpp"

namespace fleet {

enum class Task { kFetch, kPort, kReturn, kCharge };

// One place for a bin.
struct Slot {
  int shelf = -1;  // cell
  int level = 0;   // from 0 at the floor
};

// Something a robot does while standing on a cell.
struct Stop {
  Task task = Task::kFetch;
  int cell =
      -1;  // -1 until the drive there is planned, when any port or one of the options will do
  double stay = 0;       // s
  bool carries = false;  // holds a bin on the way there
  Slot slot = {};        // where it takes or leaves the bin
  struct Option {
    int cell;
    double stay;
    Slot slot = {};
  };
  std::vector<Option> options = {};
};

// A run as it was driven, cut short if the fleet stopped during it.
struct DrivenRun {
  int robot = 0, from = 0, to = 0;
  double depart = 0;
  int stopped_after = 0;  // cells, equal to the whole run unless it was cut short
  bool loaded = false;
};

// Where a robot is and what it is doing, for drawing.
struct Sight {
  double x = 0, y = 0;  // cells
  bool drives = false, carries = false, broken = false, busy = false;
  Task task = Task::kFetch;
  double lift = 0;   // m that the fork is raised
  double reach = 0;  // from -1 to 1, how far the fork is out along x
};

struct Delivery {
  double ordered = 0, picked = 0;
  double away = 0;  // s of drive between the bin's shelf and the closest port
};

struct Shares {
  double drive = 0, reach = 0, port = 0, charge = 0, wait = 0, broken = 0;
};

struct Breakdown {
  double time = 0, stopped = 0,
         resumed = 0;  // s: the fault, the last robot at rest, the first one moving again
  int robot = 0, cell = 0;
};

class Warehouse {
 public:
  explicit Warehouse(const Parameters& parameters);

  // Plans until every robot has something to do up to `time`.
  void runUntil(double time);
  // Stops the whole fleet at `time`. The given robot stays where it stops until it is repaired.
  void breakRobot(double time, int robot);

  const Parameters& parameters() const { return parameters_; }
  const Planner& planner() const { return planner_; }
  const std::vector<int>& ports() const { return ports_; }
  const std::vector<int>& chargers() const { return chargers_; }
  const std::vector<DrivenRun>& runs() const { return runs_; }
  std::vector<DrivenRun> bookedRuns() const;  // planned, but not in the log above yet
  const std::vector<int>& homes() const { return homes_; }
  const std::vector<Delivery>& deliveries() const { return deliveries_; }
  const std::vector<Breakdown>& breakdowns() const { return breakdowns_; }
  double charge(int robot) const { return robots_[robot].charge / parameters_.battery; }
  double lowestCharge() const { return lowest_charge_; }
  int failedPlans() const { return failed_plans_; }

  // Bins handed over per hour between two times, and what the robots spent them on.
  double throughput(double from, double to) const;
  Shares shares(double from, double to) const;
  Sight look(int robot,
             double time) const;  // at a time that has been planned and not yet passed by much
  // The bin in a place, or -1.
  int binAt(const Slot& slot) const { return bins_[index(slot)]; }

 private:
  struct Leg {
    std::vector<Run> runs;
    Place from, end;
    Stop stop;
    double start = 0, done = 0;
  };
  struct Robot {
    Place place;
    double charge = 0;         // J, at the end of everything planned
    std::deque<Stop> pending;  // stops not planned yet
    std::vector<Leg> legs;     // planned and not finished
    double ordered = 0;
    double away = 0;  // of the order it is on
  };
  struct Activity {
    double from, to;
    Task task;
    bool drive;
  };

  void step(double now, int robot);
  bool startOrder(double now, int robot);
  std::vector<size_t> rankOrders(double now, const Place& robot) const;
  std::deque<Stop> missionFor(int bin, double now) const;
  std::vector<Stop::Option> returnOptions(const Slot& home, double now) const;
  size_t index(const Slot& slot) const {
    return size_t(slot.shelf * parameters_.levels + slot.level);
  }
  // The aisle cell in front of a shelf.
  int front(int shelf) const { return front_[size_t(shelf)]; }
  double interrupt(int robot, double time);
  Place brake(int robot, const Leg& leg, double time);
  bool startCharge(int robot);
  void reserveSlots(const Robot& robot);
  bool planPending(int robot, double slack, int effort);
  std::vector<Stop::Option> closestPorts(int from, double now) const;
  double reachTime(int level) const;
  int cellsOf(const Run& run) const;
  double legEnergy(const Leg& leg) const;
  void finishLegs(Robot& robot, int number, double now);
  int drawBin();
  void refillOrders(double now);

  Parameters parameters_;
  Planner planner_;
  std::mt19937 random_;
  std::vector<int> ports_, chargers_, homes_;
  std::vector<int> front_;          // by cell, -1 where no shelf stands
  std::vector<Slot> slots_;         // every place for a bin
  std::vector<int> bins_;           // by place, -1 where it is empty
  std::vector<Slot> slot_of_;       // by bin, already the next one while it is away
  std::vector<double> slot_busy_;   // until when a mission is still using a place
  std::vector<double> to_port_;     // by shelf cell, s of drive to the closest port
  std::vector<double> popularity_;        // cumulative weights
  std::vector<int> ranked_;               // bins by popularity
  struct Order {
    int bin;
    double placed, not_before;
  };
  std::deque<Order> orders_;
  double next_order_ = 0, next_failure_ = kNever, lowest_charge_ = 1, purged_ = 0;
  int failed_plans_ = 0;
  std::vector<Robot> robots_;
  std::vector<DrivenRun> runs_;
  std::vector<int> latest_run_;  // by robot, index into runs_
  std::vector<Delivery> deliveries_;
  std::vector<Breakdown> breakdowns_;
  std::vector<Activity> activities_;
  std::vector<std::pair<double, double>> outages_;
};

}  // namespace fleet
