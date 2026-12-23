#pragma once
#include <deque>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include "fleet/planner.hpp"

namespace fleet {

enum class Task { kDig, kPark, kLift, kPort, kReturn, kCharge };

// Something a robot does while standing on a cell.
struct Stop {
  Task task = Task::kDig;
  int cell =
      -1;  // -1 until the drive there is planned, when any port or one of the options will do
  double stay = 0;       // s
  bool carries = false;  // holds a bin on the way there
  struct Option {
    int cell;
    double stay;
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
  Task task = Task::kDig;
  double hoist =
      0;  // how far the gripper is lowered, from 0 inside the robot to 1 on top of the stack
};

struct Delivery {
  double ordered = 0, picked = 0;
  int dug = 0;
};

struct Shares {
  double drive = 0, hoist = 0, port = 0, charge = 0, wait = 0, broken = 0;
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
  int stackSize(int cell) const { return int(stacks_[cell].size()); }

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
    int dug = 0;  // of the order it is on
  };
  struct Activity {
    double from, to;
    Task task;
    bool drive;
  };

  void step(double now, int robot);
  bool startOrder(double now, int robot);
  int binsAbove(int bin) const;
  std::vector<size_t> rankOrders(double now, const Place& robot) const;
  std::optional<std::deque<Stop>> missionFor(int bin, double now, std::vector<int>& parked) const;
  std::vector<Stop::Option> returnOptions(int stack, int level, double now,
                                          const std::vector<int>& parked) const;
  void moveTopBin(int from, int to);
  double interrupt(int robot, double time);
  Place brake(int robot, const Leg& leg, double time);
  bool startCharge(int robot);
  void reserveStacks(const Robot& robot);
  bool planPending(int robot, double slack, int effort);
  std::vector<Stop::Option> closestPorts(int from, double now) const;
  int parkingFor(int stack, int from, double now, const std::vector<int>& taken) const;
  double hoistTime(int bins_left_in_stack) const;
  int cellsOf(const Run& run) const;
  double legEnergy(const Leg& leg) const;
  void finishLegs(Robot& robot, int number, double now);
  int drawBin();
  void refillOrders(double now);

  Parameters parameters_;
  Planner planner_;
  std::mt19937 random_;
  std::vector<int> ports_, chargers_, homes_;
  std::vector<char> reserved_cell_;       // ports and chargers hold no bins
  std::vector<std::vector<int>> stacks_;  // bins from the bottom up
  std::vector<int> stack_of_;             // by bin, -1 while it is away
  std::vector<double> stack_busy_;        // until when a mission is still using a stack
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
