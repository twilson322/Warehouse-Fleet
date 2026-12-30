#pragma once
#include <functional>
#include <memory>
#include <optional>
#include <queue>
#include <vector>

#include "fleet/motion.hpp"

namespace fleet {

// One robot's claim on a cell. `commit` is the last moment it could choose not to enter, and `last`
// the last moment it could choose to stay. Whoever comes next must not be committed before `last`.
struct Booking {
  double enter = 0, leave = 0, commit = 0, last = 0;
  int robot = -1;
};

struct Run {
  int from = 0, to = 0;  // cells
  double depart = 0;
};

struct Place {
  int cell = 0;
  double since = -kNever,
         commit = -kNever;  // when it began to cover the cell, and could last have avoided it
  double time = 0;          // free to go from here on
  int axis = 0;             // way its wheels point: 0 either, 1 along x, 2 along y
};

struct Leg {
  std::vector<Run> runs;
  Place end;  // time holds the arrival
};

// Finds the earliest drive around every booking, by safe-interval path planning over straight runs
// of any length.
class Planner {
 public:
  explicit Planner(const Parameters& parameters);

  int cells() const { return width_ * height_; }
  int cell(int x, int y) const { return x + y * width_; }
  int x(int cell) const { return cell % width_; }
  int y(int cell) const { return cell / width_; }
  const Motion& motion() const { return motion_; }

  // The goal has to stay free for `stay` seconds after arrival, which is for good when stay is half
  // of kNever. Gives up after `effort` search steps, which few drives need.
  std::optional<Leg> plan(const Place& start, int goal, double stay, int effort = 1 << 30);
  // Books the leg's cells. The stop at its end stays open until the next leg or a hold closes it.
  void book(const Place& start, const Leg& leg, int robot);
  void hold(const Place& at, double until, int robot);
  void claim(int cell, const Booking& booking) { insert(cell, booking); }
  void release(int cell, int robot);  // removes the robot's claims on the cell
  void clear();
  void forget(double before);
  // While a journal is set, every new booking is noted in it, so that a mission that turns out
  // impossible can be undone.
  using Journal = std::vector<std::pair<int, Booking>>;
  void remember(Journal* journal) { journal_ = journal; }
  void undo(const Journal& journal);

  bool heldForGood(int cell) const {
    return !tables_[cell].empty() && tables_[cell].back().leave >= kNever;
  }
  // The first moment from `after` on at which the cell is free for `stay` seconds, or kNever.
  double opensAt(int cell, double after, double stay) const;
  // s on a floor without other robots, or kNever if shelves are in the way everywhere
  double emptyDrive(int from, int to, int axis = 0) const;
  void standShelf(int cell);  // no robot can drive here from now on
  bool isShelf(int cell) const { return shelf_[size_t(cell)]; }
  const std::vector<Booking>& bookings(int cell) const { return tables_[cell]; }

 private:
  struct Gap {
    double from, commit, until, last;
  };  // enter and commit after the first two, leave and decide to by the others
  Booking occupancy(const Move& move, int k, double depart) const;
  Gap gapAt(int cell, size_t index) const;
  double earliest(const std::vector<int>& path, const Move& move, double depart, double latest,
                  size_t gap) const;
  void insert(int cell, const Booking& booking);

  // The search. Every node is an arrival in one gap of one cell.
  static constexpr int kNoParent = -1;
  struct Node {
    int cell, gap, axis, parent;
    double time, depart, since, commit;
  };
  static size_t slotOf(size_t gap, int axis) { return 2 * gap + size_t(axis) - 1; }
  size_t gapHolding(int cell, double time) const;
  void startSearch(const Place& start, int goal, double stay);
  void addNode(const Node& node);
  bool improves(int cell, size_t slot, double arrival);
  void expand(int index);
  void reachGaps(int parent, int axis, double ready, const std::vector<int>& path);
  Leg traceBack(int last) const;

  // Drive times to one cell from every cell and way the wheels can point.
  const std::vector<double>& drivesTo(int goal) const;

  int width_, height_;
  double turn_, reaction_;
  bool can_always_stop_;
  Motion motion_;
  std::vector<std::vector<Booking>> tables_;
  std::vector<char> shelf_;
  std::shared_ptr<std::vector<std::vector<double>>> drives_;  // by goal, filled when first asked for
  std::vector<Node> nodes_;
  using Estimate = std::pair<double, int>;  // of the arrival, and the node it belongs to
  std::priority_queue<Estimate, std::vector<Estimate>, std::greater<>> open_;
  std::vector<std::vector<double>> best_;  // earliest arrival by cell and slotOf(gap, axis)
  std::vector<int> touched_;               // cells with an entry in best_
  std::vector<int> path_;
  int goal_ = 0;
  double stay_ = 0, goal_opens_ = 0;
  Journal* journal_ = nullptr;
};

}  // namespace fleet
