# Warehouse Robots

Up to 60 robots that fetch and return bins between shelves without touching, even when one breaks down. A MATLAB model of one robot sets how it may drive, and a C++ engine plans the fleet.

The project is built in three parts:

1. **One robot**: a mast on four steered wheels, with wheel slip, weight transfer, motors and battery, and a reduced model checked against it (MATLAB).
2. **The fleet**: shelves and aisles, charging, random orders, and prioritized safe-interval path planning for up to 60 robots, compared with conflict-based search (C++).
3. **When things go wrong**: bookings that let the whole fleet stop at any moment, recovery from breakdowns, and tuning of the fleet's rules on shifts it is not scored on (C++).

Project page, with the engine running live: https://whoistristanwilson.com/warehouse-fleet/

## Results

- 0 robots touching in 45,549 missions, checked by a replay that shares no code with the engine.
- 2,228 bins per hour at most, with 45 robots and 36 ports on a floor of 40 by 40 cells.
- Stopping the fleet at 300 random moments causes 11 collisions when cells are booked for planned times only, and none with room to stop, which costs 2.0% of throughput.
- A breakdown every 15 minutes costs 2.2% of throughput.
- The reduced robot stays within 2.1% of the detailed one.

## Running It

The fleet needs CMake and a C++17 compiler.

```
cmake -S engine -B build
cmake --build build
./build/engine_tests
./build/shift --robots 40 --hours 2 --failure-minutes 30 --log shift.txt
./build/check_log shift.txt
./build/study              # every study, about an hour on two cores, or name one
```

The robot model needs MATLAB.

```matlab
cd tests
runAllTests
cd ..
addpath scripts
runRobotStudy              % results/robot.mat
writeMoveEnergy            % engine/data/move_energy.hpp
```

Then `python3 tools/export_web_data.py <site page folder> <site projects.json>` writes the page's data and this README from `results/`.

## Layout

- `+fleet`: the robot model and its parameters
- `engine/include`, `engine/src`: motion, path planner, warehouse, and the one-shot comparison with conflict-based search
- `engine/apps`: `shift` runs one shift, `check_log` and `replay.hpp` check it for collisions, `study` runs the studies, `live_web` is the page's interface
- `engine/data/move_energy.hpp`: battery energy per move, written by `scripts/writeMoveEnergy.m`
- `tests`: 17 automated tests in MATLAB and C++
- `tools`: the WebAssembly build, the search for the game's price to beat, and the page's data export
