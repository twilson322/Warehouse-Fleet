#pragma once
#include <cstdint>

namespace fleet {

// Every tunable value of the fleet, in SI units. The robot's motion matches
// +fleet/defaultParameters.m.
struct Parameters {
  // Floor, divided into square cells. Ports share the two edges along x, and chargers the two
  // along y. Shelves stand in pairs with an aisle on either side.
  int width = 40, height = 40;
  double pitch = 0.8;  // m between cells
  int ports = 36;
  int chargers = 16;
  int margin = 3;             // cells of open floor along every wall
  int shelf_length = 8;       // cells between two cross aisles
  int aisle = 2;              // cells, one lane for each of the shelves beside it
  int levels = 8;             // bins above each other on one cell of shelf
  double level_height = 0.4;  // m
  double fill = 0.8;          // share of bin places in use

  // One robot
  int robots = 40;
  double speed = 2.5;          // m/s
  double acceleration = 1.2;   // m/s^2, below the wheels' slip limit
  double wheel_turn = 1.0;     // s to turn all four wheels from along x to along y
  double reach_time = 4.0;     // s to slide the fork out, take or leave a bin, and slide it in
  double lift_speed = 1.2;     // m/s of the fork on the mast
  double port_handover = 3.5;  // s to set a bin down at a port, and again to pick it up
  double service = 12;        // s a person picks from a bin

  // Battery
  double battery = 1.2 * 3.6e6;  // J
  double charger_power = 1500;   // W into the battery
  double standby_power = 60;     // W
  double lift_mass = 45;         // kg of bin, goods and fork
  double lift_efficiency = 0.6;

  // Orders
  double popularity =
      0.8;  // exponent of the bins' popularity ranking, 0 asks for every bin equally often
  double order_rate = 0;  // orders per second, 0 for a line of orders that never runs out

  // Planning
  bool can_always_stop =
      true;  // book cells so that a robot can still stop behind one that fails to leave
  double reaction = 0.2;  // s from a fault to the brakes
  double slack = 5;       // s of free time a stop must have beyond its stay

  // Rules the tuning study changes
  int lookahead = 8;          // orders a free robot compares before it picks the closest
  double charge_below = 0.3;  // battery share at which a robot goes to charge
  double charge_until = 0.9;  // battery share at which it comes back
  double return_pull =
      0.5;  // 0 returns a bin to where it came from, 1 to the free place closest to a port

  // Breakdowns
  double failure_interval = 0;  // s between breakdowns across the fleet, 0 for none
  double repair_time = 1200;    // s a broken robot stands where it stopped
  double restart_delay = 5;  // s from the last robot standing still to the first one moving again

  std::uint32_t seed = 1;
};

}  // namespace fleet
