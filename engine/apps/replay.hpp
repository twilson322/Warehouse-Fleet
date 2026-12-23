#pragma once
// Replays a shift and measures how close any two robots come. It shares no code with the engine:
// robots are moved with their own motion equations, and every pair that could touch is compared 50
// times a second.
#include <algorithm>
#include <cmath>
#include <vector>

namespace replay {

struct Run {
  int from, to;
  double depart;
  int stop;
};  // stop: cells driven, fewer than planned if it was cut short
struct Shift {
  int width, height;
  std::vector<int> home;
  std::vector<std::vector<Run>> runs;
};
struct Closest {
  double cells = 1e9, time = 0;
  int first = 0, second = 0;
  long touching = 0;
};

inline double driven(const Run& run, int cells, double t) {
  const double top = 3.0, a = 1.4, pitch = 0.5;
  const double length = cells * pitch, peak = std::min(top, std::sqrt(a * length));
  const double whole = length / peak + peak / a;
  const auto planned = [&](double s) {
    if (s < peak / a)
      return a * s * s / 2;
    if (s > whole - peak / a)
      return length - a * (whole - s) * (whole - s) / 2;
    return peak * peak / (2 * a) + peak * (s - peak / a);
  };
  if (run.stop == cells)
    return planned(std::clamp(t, 0.0, whole)) / pitch;
  const double target = run.stop * pitch;
  const double v = std::min(peak, std::sqrt(a * target)), braking = target - v * v / (2 * a);
  const double begins = braking <= v * v / (2 * a) + 1e-12 && v < peak
                            ? v / a
                            : peak / a + (braking - peak * peak / (2 * a)) / peak;
  if (t <= begins)
    return planned(std::max(t, 0.0)) / pitch;
  const double left = std::max(0.0, begins + v / a - t);
  return (target - a * left * left / 2) / pitch;
}

inline Closest closestApproach(const Shift& shift, double begin, double end) {
  const double dt = 0.02;
  const int width = shift.width, height = shift.height, robots = int(shift.home.size());
  std::vector<size_t> at(robots, 0);
  std::vector<double> x(robots), y(robots);
  Closest out;
  std::vector<std::vector<int>> buckets(size_t((width + 2) * (height + 2)));
  std::vector<int> used;
  for (double t = begin; t <= end; t += dt) {
    for (int cell : used)
      buckets[size_t(cell)].clear();
    used.clear();
    for (int n = 0; n < robots; ++n) {
      auto& mine = shift.runs[size_t(n)];
      while (at[n] + 1 < mine.size() && mine[at[n] + 1].depart <= t)
        ++at[n];
      if (mine.empty() || mine[at[n]].depart > t) {
        x[n] = shift.home[size_t(n)] % width;
        y[n] = shift.home[size_t(n)] / width;
      } else {
        const Run& run = mine[at[n]];
        const int dx = run.to % width - run.from % width, dy = run.to / width - run.from / width;
        const double s = driven(run, std::abs(dx) + std::abs(dy), t - run.depart);
        x[n] = run.from % width + (dx > 0 ? s : dx < 0 ? -s : 0);
        y[n] = run.from / width + (dy > 0 ? s : dy < 0 ? -s : 0);
      }
      const int cell = int(x[n] + 0.5) + 1 + (int(y[n] + 0.5) + 1) * (width + 2);
      for (int oy = -1; oy <= 1; ++oy)
        for (int ox = -1; ox <= 1; ++ox)
          for (const int other : buckets[size_t(cell + ox + oy * (width + 2))]) {
            const double apart = std::max(std::abs(x[n] - x[other]), std::abs(y[n] - y[other]));
            if (apart < out.cells)
              out.cells = apart;
            out.time = t;
            out.first = other;
            out.second = n;
            out.touching += apart < 1 - 1e-3;
          }
      buckets[size_t(cell)].push_back(n);
      used.push_back(cell);
    }
  }
  return out;
}

}  // namespace replay
