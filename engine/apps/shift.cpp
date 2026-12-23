// Runs one shift and prints what came of it. Example: shift --robots 60 --hours 2 --failure-minutes 30
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>

#include "fleet/warehouse.hpp"

using namespace fleet;

int main(int argc, char** argv) {
  Parameters p;
  double hours = 1;
  const char* log = nullptr;
  for (int i = 1; i < argc; ++i) {
    const auto is = [&](const char* name) { return std::strcmp(argv[i], name) == 0; };
    const auto number = [&] { return i + 1 < argc ? std::atof(argv[++i]) : 0.0; };
    if (is("--robots")) p.robots = int(number());
    else if (is("--ports")) p.ports = int(number());
    else if (is("--chargers")) p.chargers = int(number());
    else if (is("--size")) p.width = p.height = int(number());
    else if (is("--hours")) hours = number();
    else if (is("--orders-per-hour")) p.order_rate = number() / 3600;
    else if (is("--failure-minutes")) p.failure_interval = 60 * number();
    else if (is("--tight")) p.can_always_stop = false;
    else if (is("--seed")) p.seed = unsigned(number());
    else if (is("--log")) log = argv[++i];
    else return std::fprintf(stderr, "unknown option %s\n", argv[i]), 1;
  }
  const auto began = std::chrono::steady_clock::now();
  Warehouse w(p);
  const double end = 3600 * hours, start = std::min(600.0, end / 4);
  w.runUntil(end);
  const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
  const Shares s = w.shares(start, end);
  double dug = 0;
  for (const auto& d : w.deliveries()) dug += d.dug;
  std::printf("%.0f bins per hour, %zu delivered, %.2f bins dug out per order\n", w.throughput(start, end), w.deliveries().size(), dug / double(w.deliveries().size()));
  std::printf("driving %.0f%%  hoisting %.0f%%  at ports %.0f%%  charging %.0f%%  waiting %.0f%%  broken %.1f%%\n", 100 * s.drive, 100 * s.hoist, 100 * s.port, 100 * s.charge, 100 * s.wait, 100 * s.broken);
  std::printf("lowest charge %.0f%%, %d plans without a route, %zu breakdowns, computed in %.1f s\n", 100 * w.lowestCharge(), w.failedPlans(), w.breakdowns().size(), took);
  if (log) {
    std::ofstream out(log);
    out.precision(9);
    out << p.width << ' ' << p.height << ' ' << p.robots << ' ' << end << '\n';
    for (const int home : w.homes()) out << home << ' ';
    out << '\n';
    for (const auto& list : {w.runs(), w.bookedRuns()})
      for (const auto& r : list) out << r.robot << ' ' << r.from << ' ' << r.to << ' ' << r.depart << ' ' << r.stopped_after << '\n';
  }
}
