#include "fleet/motion.hpp"

#include <algorithm>
#include <cmath>

namespace fleet {

Motion::Motion(const Parameters& parameters)
    : pitch_(parameters.pitch), speed_(parameters.speed), acceleration_(parameters.acceleration) {
  moves_.resize(std::max(parameters.width, parameters.height));
  for (int cells = 1; cells < int(moves_.size()); ++cells) {
    Move& move = moves_[cells];
    move.cells = cells;
    const double distance = cells * pitch_;
    const double ramp = std::min(speed_ / acceleration_, std::sqrt(distance / acceleration_));
    move.duration = 2 * ramp + (distance - acceleration_ * ramp * ramp) / speed_;
    move.enter.assign(cells + 1, 0);
    move.leave.assign(cells + 1, move.duration);
    move.cleared.assign(cells + 1, move.duration);
    move.last.assign(cells + 1, move.duration);
    move.last[0] = 0;
    for (int k = 1; k <= cells; ++k) {
      move.enter[k] = timeAt(move, (k - 1) * pitch_);
    }
    for (int k = 0; k < cells; ++k) {
      move.leave[k] = timeAt(move, (k + 1) * pitch_);
    }
    for (int k = 1; k < cells; ++k) {
      // Braking for the cell's center has to start where the speed's stopping distance reaches it.
      const double center = k * pitch_;
      const double stopping = speed_ * speed_ / (2 * acceleration_);
      const double accelerated = acceleration_ * ramp * ramp / 2;
      move.last[k] = center <= 2 * accelerated ? std::sqrt(center / acceleration_)
                                               : timeAt(move, center - stopping);
    }
    for (int k = 0; k < cells; ++k) {
      move.cleared[k] = std::max(move.leave[k], rest(cells, k + 1));
    }
  }
}

double Motion::travelled(const Move& move, double time) const {
  const double distance = move.cells * pitch_;
  const double t = std::clamp(time, 0.0, move.duration);
  const double left = move.duration - t;
  const double ramp = std::min(speed_ / acceleration_, std::sqrt(distance / acceleration_));
  if (t <= ramp) {
    return acceleration_ * t * t / 2;
  }
  if (left <= ramp) {
    return distance - acceleration_ * left * left / 2;
  }
  return acceleration_ * ramp * ramp / 2 + speed_ * (t - ramp);
}

double Motion::speedAt(const Move& move, double time) const {
  return std::min({acceleration_ * time, speed_, acceleration_ * (move.duration - time)});
}

double Motion::timeAt(const Move& move, double distance) const {
  const double whole = move.cells * pitch_;
  const double ramp = std::min(speed_ / acceleration_, std::sqrt(whole / acceleration_));
  const double accelerated = acceleration_ * ramp * ramp / 2;
  if (distance <= accelerated) {
    return std::sqrt(2 * distance / acceleration_);
  }
  if (distance <= whole - accelerated) {
    return ramp + (distance - accelerated) / speed_;
  }
  return move.duration - std::sqrt(std::max(0.0, 2 * (whole - distance) / acceleration_));
}

double Motion::rest(int cells, int stop) const {
  const Move& move = moves_[cells];
  return stop == cells ? move.duration
                       : move.last[stop] + speedAt(move, move.last[stop]) / acceleration_;
}

double Motion::position(int cells, int stop, double time) const {
  const Move& move = moves_[cells];
  if (stop == cells || time <= move.last[stop]) {
    return travelled(move, time);
  }
  const double left = std::max(0.0, rest(cells, stop) - time);
  return stop * pitch_ - acceleration_ * left * left / 2;
}

}  // namespace fleet
