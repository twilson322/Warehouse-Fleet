// Checks a log written by shift --log for collisions, see replay.hpp.
#include <cstdio>
#include <fstream>

#include "replay.hpp"

int main(int argc, char** argv) {
  std::ifstream in(argc > 1 ? argv[1] : "");
  replay::Shift shift;
  int robots;
  double end;
  if (!(in >> shift.width >> shift.height >> robots >> end)) {
    return std::fprintf(stderr, "usage: check_log <log>\n"), 1;
  }
  shift.home.resize(size_t(robots));
  shift.runs.resize(size_t(robots));
  for (int& cell : shift.home) {
    in >> cell;
  }
  int robot;
  replay::Run run;
  while (in >> robot >> run.from >> run.to >> run.depart >> run.stop) {
    shift.runs[size_t(robot)].push_back(run);
  }
  const replay::Closest closest = replay::closestApproach(shift, 0, end);
  std::printf("closest %.6f cells at %.2f s between robots %d and %d, %ld samples touching\n",
              closest.cells, closest.time, closest.first, closest.second, closest.touching);
  return closest.touching > 0;
}
