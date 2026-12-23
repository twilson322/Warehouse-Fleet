#pragma once
#include <cstdint>

namespace fleet {

// Every tunable value of the fleet, in SI units. The robot's motion matches +fleet/defaultParameters.m.
struct Parameters {
  // Grid. Ports share the two edges along x, and chargers the two along y.
  int width = 40, height = 40;
  double pitch = 0.5;            // m between cells
  int ports = 24;
  int chargers = 16;
  int stack_height = 10;         // bins
  double bin_height = 0.33;      // m
  double fill = 0.8;             // share of bin places in use

  // One robot
  int robots = 60;
  double speed = 3.0;            // m/s
  double acceleration = 1.4;     // m/s^2, below the wheels' slip limit
  double wheel_swap = 1.0;       // s to change between the rails along x and along y
  double grip_time = 1.8;        // s to grab or release a bin, at any depth
  double hoist_speed = 1.6;      // m/s
  double port_hoist = 3.5;       // s to lower a bin into a port, and again to lift it out
  double service = 12;           // s a person picks from a bin

  // Battery
  double battery = 1.2 * 3.6e6;  // J
  double charger_power = 1500;   // W into the battery
  double standby_power = 60;     // W
  double hoist_mass = 38;        // kg of bin, goods and gripper
  double hoist_efficiency = 0.6;

  // Orders
  double popularity = 0.8;       // exponent of the bins' popularity ranking, 0 asks for every bin equally often
  double order_rate = 0;         // orders per second, 0 for a line of orders that never runs out

  // Planning
  bool can_always_stop = true;   // book cells so that a robot can still stop behind one that fails to leave
  double reaction = 0.2;         // s from a fault to the brakes
  double slack = 5;              // s of free time a stop must have beyond its stay

  // Rules the tuning study changes
  int lookahead = 8;             // orders a free robot compares before it picks the closest
  double charge_below = 0.3;     // battery share at which a robot goes to charge
  double charge_until = 0.9;     // battery share at which it comes back
  double return_pull = 0.5;      // 0 returns a bin to where it came from, 1 to the closest place to the port

  // Breakdowns
  double failure_interval = 0;   // s between breakdowns across the fleet, 0 for none
  double repair_time = 1200;     // s a broken robot stands where it stopped
  double restart_delay = 5;      // s from the last robot standing still to the first one moving again

  std::uint32_t seed = 1;
};

}  // namespace fleet
