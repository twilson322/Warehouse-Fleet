// Runs the published studies and writes results/<name>.json. Usage: study [name]
#include <atomic>
#include <cstdio>
#include <fstream>
#include <functional>
#include <numeric>
#include <sstream>
#include <string>
#include <thread>

#include "fleet/one_shot.hpp"
#include "fleet/warehouse.hpp"
#include "replay.hpp"

using namespace fleet;

namespace {
constexpr double kHour = 3600;

void inParallel(int count, const std::function<void(int)>& job) {
  std::atomic<int> next{0};
  const auto work = [&] { for (int i; (i = next++) < count;) job(i); };
  std::vector<std::thread> threads;
  for (unsigned i = 1; i < std::max(1u, std::thread::hardware_concurrency()); ++i) threads.emplace_back(work);
  work();
  for (auto& thread : threads) thread.join();
}

std::string list(const std::vector<std::string>& rows) {
  std::string out = "[\n";
  for (size_t i = 0; i < rows.size(); ++i) out += "  " + rows[i] + (i + 1 < rows.size() ? ",\n" : "\n");
  return out + "]\n";
}

std::string list(const std::vector<double>& values) {
  std::ostringstream out;
  out << "[";
  for (size_t i = 0; i < values.size(); ++i) out << (i ? ", " : "") << values[i];
  out << "]";
  return out.str();
}

replay::Shift logOf(const Warehouse& w) {
  replay::Shift shift{w.parameters().width, w.parameters().height, w.homes(), std::vector<std::vector<replay::Run>>(w.homes().size())};
  for (const auto& runs : {w.runs(), w.bookedRuns()})
    for (const DrivenRun& r : runs) shift.runs[size_t(r.robot)].push_back({r.from, r.to, r.depart, r.stopped_after});
  return shift;
}

std::string describe(const Warehouse& w, double from, double to) {
  const Shares s = w.shares(from, to);
  double dug = 0;
  int orders = 0;
  for (const Delivery& d : w.deliveries())
    if (d.picked >= from && d.picked < to) dug += d.dug, ++orders;
  std::ostringstream out;
  out << "\"throughput\": " << w.throughput(from, to) << ", \"dug\": " << dug / std::max(orders, 1) << ", \"drive\": " << s.drive << ", \"hoist\": " << s.hoist
      << ", \"port\": " << s.port << ", \"charge\": " << s.charge << ", \"wait\": " << s.wait << ", \"broken\": " << s.broken << ", \"lowest_charge\": " << w.lowestCharge();
  return out.str();
}

// A smaller warehouse for the studies that need many shifts.
Parameters smallWarehouse() {
  Parameters p;
  p.width = p.height = 28;
  p.ports = 12;
  p.chargers = 8;
  p.robots = 30;
  return p;
}

// Throughput and time use as the fleet grows, every shift replayed by the independent checker.
std::string scaling() {
  const std::vector<int> sizes = {10, 20, 30, 40, 50, 60, 70, 80, 90, 100};
  constexpr int kSeeds = 2;
  std::vector<std::string> rows(sizes.size() * kSeeds);
  inParallel(int(rows.size()), [&](int i) {
    const int index = int(rows.size()) - 1 - i;  // the slowest shifts first
    Parameters p;
    p.robots = sizes[size_t(index / kSeeds)];
    p.seed = 1 + unsigned(index % kSeeds);
    const double from = 0.25 * kHour, to = 1.25 * kHour;
    Warehouse w(p);
    w.runUntil(to);
    const replay::Closest closest = replay::closestApproach(logOf(w), 0, to);
    std::ostringstream row;
    row << "{\"robots\": " << p.robots << ", \"seed\": " << p.seed << ", " << describe(w, from, to) << ", \"missions\": " << w.deliveries().size()
        << ", \"closest\": " << closest.cells << ", \"touching\": " << closest.touching << "}";
    rows[size_t(index)] = row.str();
  });
  return list(rows);
}

std::string ports() {
  const std::vector<int> counts = {6, 12, 18, 24, 30, 36};
  std::vector<std::string> rows(counts.size());
  inParallel(int(rows.size()), [&](int i) {
    Parameters p;
    p.ports = counts[size_t(i)];
    Warehouse w(p);
    w.runUntil(1.25 * kHour);
    std::ostringstream row;
    row << "{\"ports\": " << p.ports << ", " << describe(w, 0.25 * kHour, 1.25 * kHour) << "}";
    rows[size_t(i)] = row.str();
  });
  return list(rows);
}

// Bins dug out per order, hour by hour, when some bins are asked for far more often than others and when none are.
std::string digging() {
  const std::vector<double> popularities = {0, 0.8, 1.2};
  constexpr int kHours = 12;
  std::vector<std::string> rows(popularities.size());
  inParallel(int(rows.size()), [&](int i) {
    Parameters p = smallWarehouse();
    p.popularity = popularities[size_t(i)];
    Warehouse w(p);
    w.runUntil(kHours * kHour);
    std::vector<double> dug(kHours), orders(kHours), rate(kHours);
    for (const Delivery& d : w.deliveries()) {
      const size_t hour = size_t(d.picked / kHour);
      if (hour < dug.size()) dug[hour] += d.dug, ++orders[hour];
    }
    for (size_t h = 0; h < dug.size(); ++h) dug[h] /= orders[h], rate[h] = orders[h];
    std::ostringstream row;
    row << "{\"popularity\": " << p.popularity << ", \"dug\": " << list(dug) << ", \"throughput\": " << list(rate) << "}";
    rows[size_t(i)] = row.str();
  });
  return list(rows);
}

// How long an order waits as orders come in faster.
std::string waiting() {
  const std::vector<double> loads = {200, 400, 600, 700, 800, 900, 1000, 1100};
  std::vector<std::string> rows(loads.size());
  inParallel(int(rows.size()), [&](int i) {
    Parameters p = smallWarehouse();
    p.order_rate = loads[size_t(i)] / kHour;
    Warehouse w(p);
    const double from = 0.5 * kHour, to = 4 * kHour;
    w.runUntil(to);
    std::vector<double> waits;
    for (const Delivery& d : w.deliveries())
      if (d.ordered >= from && d.picked < to) waits.push_back(d.picked - d.ordered);
    std::sort(waits.begin(), waits.end());
    std::ostringstream row;
    row << "{\"orders\": " << loads[size_t(i)] << ", \"median\": " << waits[waits.size() / 2] << ", \"slow\": " << waits[size_t(0.95 * double(waits.size()))] << ", " << describe(w, from, to) << "}";
    rows[size_t(i)] = row.str();
  });
  return list(rows);
}

// Stops a running fleet at random moments, with cells booked tightly and with room to stop, and looks for collisions.
std::string stops() {
  constexpr int kStops = 300;
  std::vector<std::string> rows(2);
  inParallel(2, [&](int i) {
    Parameters p;
    p.can_always_stop = i == 1;
    Warehouse w(p);
    std::mt19937 random(9);
    std::uniform_real_distribution<double> pause(2, 10);
    double t = 300;
    int hit = 0;
    double closest = 1e9, longest = 0;
    for (int k = 0; k < kStops; ++k) {
      t += pause(random);
      w.runUntil(t);
      Warehouse stopped = w;
      stopped.breakRobot(t, 0);
      const double rest = stopped.breakdowns().back().stopped;
      const replay::Closest found = replay::closestApproach(logOf(stopped), t, rest + 0.1);
      hit += found.touching > 0;
      closest = std::min(closest, found.cells);
      longest = std::max(longest, rest - t);
    }
    std::ostringstream row;
    row << "{\"room_to_stop\": " << (i ? "true" : "false") << ", \"stops\": " << kStops << ", \"with_collision\": " << hit << ", \"closest\": " << closest << ", "
        << describe(w, 300, t) << "}";
    rows[size_t(i)] = row.str();
  });
  return list(rows);
}

// What room to stop costs in throughput, over several shifts.
std::string margins() {
  constexpr int kSeeds = 6;
  std::vector<std::string> rows(2 * kSeeds);
  inParallel(int(rows.size()), [&](int i) {
    Parameters p;
    p.seed = 11 + unsigned(i / 2);
    p.can_always_stop = i % 2;
    Warehouse w(p);
    w.runUntil(1.25 * kHour);
    std::ostringstream row;
    row << "{\"room_to_stop\": " << (i % 2 ? "true" : "false") << ", \"seed\": " << p.seed << ", " << describe(w, 0.25 * kHour, 1.25 * kHour) << "}";
    rows[size_t(i)] = row.str();
  });
  return list(rows);
}

// Shifts in which robots keep breaking down, replayed for collisions.
std::string breakdowns() {
  const std::vector<double> minutes = {0, 60, 30, 15, 7.5};
  constexpr int kSeeds = 3;
  std::vector<std::string> rows(minutes.size() * kSeeds);
  inParallel(int(rows.size()), [&](int i) {
    Parameters p = smallWarehouse();
    p.failure_interval = 60 * minutes[size_t(i / kSeeds)];
    p.seed = 21 + unsigned(i % kSeeds);
    Warehouse w(p);
    const double from = 0.25 * kHour, to = 6 * kHour;
    w.runUntil(to);
    const replay::Closest closest = replay::closestApproach(logOf(w), 0, to);
    double standing = 0, stopping = 0;
    for (const Breakdown& b : w.breakdowns()) standing += b.resumed - b.time, stopping = std::max(stopping, b.stopped - b.time);
    std::ostringstream row;
    row << "{\"minutes\": " << minutes[size_t(i / kSeeds)] << ", \"seed\": " << p.seed << ", \"breakdowns\": " << w.breakdowns().size() << ", \"standing\": " << standing
        << ", \"touching\": " << closest.touching << ", \"closest\": " << closest.cells << ", " << describe(w, from, to) << "}";
    rows[size_t(i)] = row.str();
  });
  return list(rows);
}

struct Rules { double lookahead, below, until, pull; };

Parameters withRules(Parameters p, const Rules& r) {
  p.lookahead = int(r.lookahead);
  p.charge_below = r.below;
  p.charge_until = r.until;
  p.return_pull = r.pull;
  return p;
}

// Tunes the fleet's rules on two shifts, then compares the best with the hand-set ones on shifts neither has seen.
std::string tuning() {
  constexpr int kCandidates = 48, kTrainingSeeds = 2, kFreshSeeds = 8;
  constexpr double kFrom = 0.5 * kHour, kTo = 6 * kHour;
  const auto score = [&](const Rules& rules, unsigned seed) {
    Parameters p = withRules(smallWarehouse(), rules);
    p.seed = seed;
    Warehouse w(p);
    w.runUntil(kTo);
    return w.throughput(kFrom, kTo);
  };
  const Parameters hand;
  std::vector<Rules> candidates = {{double(hand.lookahead), hand.charge_below, hand.charge_until, hand.return_pull}};
  std::mt19937 random(3);
  const auto between = [&](double low, double high) { return std::uniform_real_distribution<double>(low, high)(random); };
  while (int(candidates.size()) < kCandidates) candidates.push_back({std::floor(between(1, 41)), between(0.1, 0.5), between(0.55, 1), between(0, 1)});
  std::vector<double> scores(candidates.size() * kTrainingSeeds);
  inParallel(int(scores.size()), [&](int i) { scores[size_t(i)] = score(candidates[size_t(i / kTrainingSeeds)], 101 + unsigned(i % kTrainingSeeds)); });
  std::vector<double> mean(candidates.size());
  for (size_t c = 0; c < candidates.size(); ++c)
    mean[c] = std::accumulate(scores.begin() + long(c * kTrainingSeeds), scores.begin() + long((c + 1) * kTrainingSeeds), 0.0) / kTrainingSeeds;
  const size_t best = size_t(std::max_element(mean.begin(), mean.end()) - mean.begin());
  std::vector<double> fresh(2 * kFreshSeeds);
  inParallel(int(fresh.size()), [&](int i) { fresh[size_t(i)] = score(candidates[i % 2 ? best : 0], 201 + unsigned(i / 2)); });
  std::ostringstream out;
  out << "{\"best\": " << best << ", \"fresh\": " << list(fresh) << ", \"candidates\": [\n";
  for (size_t c = 0; c < candidates.size(); ++c)
    out << "  {\"lookahead\": " << candidates[c].lookahead << ", \"below\": " << candidates[c].below << ", \"until\": " << candidates[c].until << ", \"pull\": " << candidates[c].pull
        << ", \"throughput\": " << mean[c] << "}" << (c + 1 < candidates.size() ? ",\n" : "\n");
  out << "]}\n";
  return out.str();
}

// One drive for everyone: planning in turn against conflict-based search and against the bound no plan can beat.
std::string conflicts() {
  const std::vector<int> sizes = {4, 8, 12, 16, 20, 24, 28};
  constexpr int kProblems = 25, kLimit = 3000;
  std::vector<std::string> rows(sizes.size() * kProblems);
  inParallel(int(rows.size()), [&](int i) {
    Parameters p;
    p.width = p.height = 20;
    const int count = sizes[size_t(i / kProblems)];
    std::vector<int> cells(400);
    std::iota(cells.begin(), cells.end(), 0);
    std::mt19937 random(700 + unsigned(i));
    std::shuffle(cells.begin(), cells.end(), random);
    const OneShot problem{{cells.begin(), cells.begin() + count}, {cells.begin() + count, cells.begin() + 2 * count}};
    const OneShotResult turn = planInTurn(p, problem), search = planByConflict(p, problem, kLimit);
    std::ostringstream row;
    row << "{\"robots\": " << count << ", \"bound\": " << lowerBound(p, problem) << ", \"in_turn\": " << (turn.solved ? turn.total : -1) << ", \"by_conflict\": "
        << (search.solved ? search.total : -1) << ", \"searched\": " << search.searched << "}";
    rows[size_t(i)] = row.str();
  });
  return list(rows);
}
}  // namespace

int main(int argc, char** argv) {
  const std::pair<const char*, std::string (*)()> studies[] = {{"conflicts", conflicts}, {"stops", stops}, {"margins", margins}, {"ports", ports}, {"digging", digging},
                                                               {"waiting", waiting}, {"breakdowns", breakdowns}, {"tuning", tuning}, {"scaling", scaling}};
  bool ran = false;
  for (const auto& [name, study] : studies) {
    if (argc > 1 && std::string(argv[1]) != name) continue;
    std::printf("%s\n", name);
    std::fflush(stdout);
    std::ofstream(std::string("results/") + name + ".json") << study();
    ran = true;
  }
  if (!ran) return std::fprintf(stderr, "studies: conflicts stops margins ports digging waiting breakdowns tuning scaling\n"), 1;
}
