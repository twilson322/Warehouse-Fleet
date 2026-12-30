// Tests of the fleet engine. Each result is compared with something computed another way.
// Prints a summary and saves it to results/tests_engine.txt, where tools/export_web_data.py reads
// it.
#include <chrono>
#include <cstdio>
#include <fstream>
#include <numeric>
#include <stdexcept>
#include <string>

#include "../engine/apps/replay.hpp"
#include "../engine/data/move_energy.hpp"
#include "fleet/one_shot.hpp"
#include "fleet/warehouse.hpp"

using namespace fleet;

namespace {
void expect(bool condition, const std::string& message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

Place at(int cell) {
  Place place;
  place.cell = cell;
  return place;
}

Parameters smallWarehouse() {
  Parameters parameters;
  parameters.width = parameters.height = 20;
  parameters.robots = 18;
  parameters.ports = 8;
  parameters.chargers = 6;
  return parameters;
}

replay::Shift logOf(const Warehouse& warehouse) {
  replay::Shift shift{warehouse.parameters().width, warehouse.parameters().height,
                      warehouse.homes(),
                      std::vector<std::vector<replay::Run>>(warehouse.homes().size())};
  for (const auto& runs : {warehouse.runs(), warehouse.bookedRuns()}) {
    for (const DrivenRun& r : runs) {
      shift.runs[size_t(r.robot)].push_back({r.from, r.to, r.depart, r.stopped_after});
    }
  }
  return shift;
}

void moveTimesMatchTheRobotModel() {
  const Motion motion{Parameters{}};
  for (int cells = 1; cells <= motion.longest(); ++cells) {
    expect(std::abs(motion.duration(cells) - kMoveSeconds[cells - 1]) < 1e-6,
           std::to_string(cells) + " cells take another time than in the robot model");
  }
}

void aloneTheRobotDrivesTheShortestTime() {
  const Parameters parameters = smallWarehouse();
  Planner planner(parameters);
  for (const auto& [from, to] : {std::pair{0, 399}, std::pair{45, 58}, std::pair{210, 10}}) {
    const auto leg = planner.plan(at(from), to, kNever / 2);
    const int across = std::abs(from % 20 - to % 20);
    const int along = std::abs(from / 20 - to / 20);
    const double shortest = planner.motion().duration(across) + planner.motion().duration(along) +
                            (across && along ? parameters.wheel_turn : 0);
    expect(leg && std::abs(leg->end.time - shortest) < 1e-9, "the drive is not the shortest");
  }
}

// Around a wall of shelves with one opening, the route is known by hand.
void theRobotDrivesAroundShelves() {
  const Parameters parameters = smallWarehouse();
  Planner planner(parameters);
  for (int y = 0; y < parameters.height; ++y) {
    if (y != 15) {
      planner.standShelf(planner.cell(10, y));
    }
  }
  const int from = planner.cell(8, 5);
  const int to = planner.cell(12, 5);
  const auto leg = planner.plan(at(from), to, kNever / 2);
  const double by_hand =
      2 * planner.motion().duration(10) + planner.motion().duration(4) + 2 * parameters.wheel_turn;
  expect(leg && std::abs(leg->end.time - by_hand) < 1e-9, "the way around is not the shortest");
  expect(std::abs(planner.emptyDrive(from, to) - by_hand) < 1e-4, "the estimate is wrong");
}

void nobodyDrivesThroughAShelf() {
  Parameters parameters = smallWarehouse();
  parameters.failure_interval = 600;
  Warehouse warehouse(parameters);
  warehouse.runUntil(3600);
  int cells = 0;
  for (const DrivenRun& run : warehouse.runs()) {
    const int offset = std::abs(run.to - run.from);
    const int step = (run.to > run.from ? 1 : -1) * (offset >= parameters.width ? parameters.width : 1);
    for (int cell = run.from;; cell += step) {
      expect(!warehouse.planner().isShelf(cell), "a run crosses a shelf");
      ++cells;
      if (cell == run.to) {
        break;
      }
    }
  }
  expect(cells > 10000, "too few runs to test anything");
}

void aClosedRowIsCrossedOnlyAfterItOpens() {
  const Parameters parameters = smallWarehouse();
  Planner planner(parameters);
  for (int x = 0; x < parameters.width; ++x) {
    planner.claim(planner.cell(x, 9), {0, 30, -kNever, 30, 99});
  }
  const Place start = at(planner.cell(5, 2));
  const auto leg = planner.plan(start, planner.cell(5, 16), kNever / 2);
  expect(bool(leg), "no route found");
  Planner::Journal journal;
  planner.remember(&journal);
  planner.book(start, *leg, 1);
  for (const auto& [cell, booking] : journal) {
    expect(planner.y(cell) != 9 || booking.enter >= 30 - 1e-9,
           "the robot covers the closed row too early");
  }
  expect(leg->end.time < 40, "the robot waits longer than it has to");
}

void aStopAtAnyMomentIsSafe() {
  Warehouse warehouse(smallWarehouse());
  for (double t = 200; t < 500; t += 7.3) {
    warehouse.runUntil(t);
    Warehouse stopped = warehouse;
    stopped.breakRobot(t, int(t) % 18);
    const auto closest =
        replay::closestApproach(logOf(stopped), t, stopped.breakdowns().back().stopped + 0.1);
    expect(closest.touching == 0, "robots touch after a stop at " + std::to_string(t) + " s");
  }
}

void aShiftWithBreakdownsHasNoCollisions() {
  Parameters parameters = smallWarehouse();
  parameters.failure_interval = 300;
  Warehouse warehouse(parameters);
  warehouse.runUntil(3600);
  expect(warehouse.breakdowns().size() > 4, "too few breakdowns to test anything");
  expect(replay::closestApproach(logOf(warehouse), 0, 3600).touching == 0, "robots touch");
}

void oneBreakdownHoldsTheFleetForSeconds() {
  for (unsigned seed = 1; seed <= 6; ++seed) {
    Parameters parameters = smallWarehouse();
    parameters.seed = seed;
    Warehouse warehouse(parameters);
    warehouse.runUntil(900);
    warehouse.breakRobot(900, 3);
    warehouse.runUntil(3600);
    expect(warehouse.breakdowns()[0].resumed - 900 < 15, "the fleet stands still for too long");
    expect(warehouse.throughput(1200, 3600) > 0.6 * warehouse.throughput(300, 900),
           "the warehouse does not recover");
  }
}

void theCheckerFindsAPlantedCollision() {
  replay::Shift shift{20, 20, {100, 5}, {{{100, 110, 2, 10}}, {{5, 205, 2, 10}}}};
  expect(replay::closestApproach(shift, 0, 20).touching > 0, "the planted collision was missed");
  shift.runs[1][0].depart = 12;
  expect(replay::closestApproach(shift, 0, 30).touching == 0,
         "a collision was reported that is not there");
}

void theSameSeedGivesTheSameShift() {
  Warehouse at_once(smallWarehouse());
  Warehouse in_steps(smallWarehouse());
  at_once.runUntil(900);
  for (double t = 10; t <= 900; t += 10) {
    in_steps.runUntil(t);
  }
  const auto inOrder = [](std::vector<DrivenRun> runs) {
    std::sort(runs.begin(), runs.end(), [](const DrivenRun& first, const DrivenRun& second) {
      return std::pair(first.robot, first.depart) < std::pair(second.robot, second.depart);
    });
    return runs;
  };
  const auto one = inOrder(at_once.runs());
  const auto two = inOrder(in_steps.runs());
  expect(one.size() > 100 && one.size() == two.size(), "the shifts differ in length");
  for (size_t i = 0; i < one.size(); ++i) {
    expect(one[i].from == two[i].from && one[i].to == two[i].to && one[i].depart == two[i].depart,
           "run " + std::to_string(i) + " differs");
  }
}

void noBinIsLost() {
  Parameters parameters = smallWarehouse();
  Warehouse warehouse(parameters);
  const auto inShelves = [&] {
    std::vector<int> bins;
    for (int cell = 0; cell < parameters.width * parameters.height; ++cell) {
      for (int level = 0; level < parameters.levels; ++level) {
        if (const int bin = warehouse.binAt({cell, level}); bin >= 0) {
          bins.push_back(bin);
        }
      }
    }
    std::sort(bins.begin(), bins.end());
    return bins;
  };
  const auto before = inShelves();
  warehouse.runUntil(3600);
  expect(before.size() > 500 && before == inShelves(), "bins are missing or in two places");
}

void searchNeverLosesToPlanningInTurn() {
  Parameters parameters = smallWarehouse();
  std::mt19937 random(4);
  std::vector<int> cells(400);
  std::iota(cells.begin(), cells.end(), 0);
  for (int k = 0; k < 20; ++k) {
    std::shuffle(cells.begin(), cells.end(), random);
    const OneShot problem{{cells.begin(), cells.begin() + 6},
                          {cells.begin() + 6, cells.begin() + 12}};
    const auto turn = planInTurn(parameters, problem);
    const auto search = planByConflict(parameters, problem, 2000);
    if (!turn.solved || !search.solved) {
      continue;
    }
    expect(
        search.total <= turn.total + 1e-6 && search.total >= lowerBound(parameters, problem) - 1e-6,
        "the totals are out of order");
  }
}

void batteriesLastTheDay() {
  Warehouse warehouse(smallWarehouse());
  warehouse.runUntil(8 * 3600);
  expect(warehouse.lowestCharge() > 0.05,
         "a battery fell to " + std::to_string(warehouse.lowestCharge()));
  expect(warehouse.shares(4 * 3600, 8 * 3600).charge > 0.01, "nobody charged");
}
}  // namespace

int main() {
  const std::pair<const char*, void (*)()> tests[] = {
      {"moveTimesMatchTheRobotModel", moveTimesMatchTheRobotModel},
      {"aloneTheRobotDrivesTheShortestTime", aloneTheRobotDrivesTheShortestTime},
      {"theRobotDrivesAroundShelves", theRobotDrivesAroundShelves},
      {"nobodyDrivesThroughAShelf", nobodyDrivesThroughAShelf},
      {"aClosedRowIsCrossedOnlyAfterItOpens", aClosedRowIsCrossedOnlyAfterItOpens},
      {"aStopAtAnyMomentIsSafe", aStopAtAnyMomentIsSafe},
      {"aShiftWithBreakdownsHasNoCollisions", aShiftWithBreakdownsHasNoCollisions},
      {"oneBreakdownHoldsTheFleetForSeconds", oneBreakdownHoldsTheFleetForSeconds},
      {"theCheckerFindsAPlantedCollision", theCheckerFindsAPlantedCollision},
      {"theSameSeedGivesTheSameShift", theSameSeedGivesTheSameShift},
      {"noBinIsLost", noBinIsLost},
      {"searchNeverLosesToPlanningInTurn", searchNeverLosesToPlanningInTurn},
      {"batteriesLastTheDay", batteriesLastTheDay}};
  std::ofstream summary("results/tests_engine.txt");
  int passed = 0;
  for (const auto& [name, test] : tests) {
    const auto began = std::chrono::steady_clock::now();
    std::string message;
    try {
      test();
    } catch (const std::exception& caught) {
      message = caught.what();
    }
    passed += message.empty();
    char line[400];
    std::snprintf(line, sizeof line, "%-48s %s  (%.1f s) %s", name,
                  message.empty() ? "PASS" : "FAIL",
                  std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count(),
                  message.c_str());
    std::printf("%s\n", line);
    summary << line << '\n';
  }
  std::printf("%d of %zu tests passed\n", passed, std::size(tests));
  return passed != int(std::size(tests));
}
