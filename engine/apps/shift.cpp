// Runs one shift and prints what came of it. Example: shift --robots 60 --hours 2 --failure-minutes
// 30
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>

#include "fleet/warehouse.hpp"

using namespace fleet;

int main(int argc, char** argv) {
  Parameters parameters;
  double hours = 1;
  const char* log = nullptr;
  for (int i = 1; i < argc; ++i) {
    const auto is = [&](const char* name) { return std::strcmp(argv[i], name) == 0; };
    const auto number = [&] { return i + 1 < argc ? std::atof(argv[++i]) : 0.0; };
    if (is("--robots")) {
      parameters.robots = int(number());
    } else if (is("--ports")) {
      parameters.ports = int(number());
    } else if (is("--chargers")) {
      parameters.chargers = int(number());
    } else if (is("--size")) {
      parameters.width = parameters.height = int(number());
    } else if (is("--hours")) {
      hours = number();
    } else if (is("--orders-per-hour")) {
      parameters.order_rate = number() / 3600;
    } else if (is("--failure-minutes")) {
      parameters.failure_interval = 60 * number();
    } else if (is("--tight")) {
      parameters.can_always_stop = false;
    } else if (is("--seed")) {
      parameters.seed = unsigned(number());
    } else if (is("--log")) {
      log = argv[++i];
    } else {
      return std::fprintf(stderr, "unknown option %s\n", argv[i]), 1;
    }
  }
  const auto began = std::chrono::steady_clock::now();
  Warehouse warehouse(parameters);
  const double end = 3600 * hours;
  const double start = std::min(600.0, end / 4);
  warehouse.runUntil(end);
  const double took =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
  const Shares shares = warehouse.shares(start, end);
  double away = 0;
  for (const auto& delivery : warehouse.deliveries()) {
    away += delivery.away;
  }
  std::printf("%.0f bins per hour, %zu delivered, shelves %.1f s from a port\n",
              warehouse.throughput(start, end), warehouse.deliveries().size(),
              away / double(warehouse.deliveries().size()));
  std::printf(
      "driving %.0f%%  reaching %.0f%%  at ports %.0f%%  charging %.0f%%  waiting %.0f%%  broken "
      "%.1f%%\n",
      100 * shares.drive, 100 * shares.reach, 100 * shares.port, 100 * shares.charge,
      100 * shares.wait, 100 * shares.broken);
  std::printf(
      "lowest charge %.0f%%, %d plans without a route, %zu breakdowns, computed in %.1f s\n",
      100 * warehouse.lowestCharge(), warehouse.failedPlans(), warehouse.breakdowns().size(), took);
  if (log) {
    std::ofstream out(log);
    out.precision(9);
    out << parameters.width << ' ' << parameters.height << ' ' << parameters.robots << ' ' << end
        << '\n';
    for (const int home : warehouse.homes()) {
      out << home << ' ';
    }
    out << '\n';
    for (const auto& list : {warehouse.runs(), warehouse.bookedRuns()}) {
      for (const auto& r : list) {
        out << r.robot << ' ' << r.from << ' ' << r.to << ' ' << r.depart << ' ' << r.stopped_after
            << '\n';
      }
    }
  }
}
