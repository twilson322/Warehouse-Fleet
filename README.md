# Cube-Storage Warehouse Fleet Digital Twin

Up to 100 robots that dig out, fetch and return bins on a rail grid without touching, even when one breaks down. A MATLAB model of one robot sets how it may drive, and a C++ engine plans the fleet.

The project is built in three parts:

1. **One robot**: wheel slip, weight transfer, motors and battery, and a reduced model checked against it (MATLAB).
2. **The fleet**: buried bins, charging, random orders, and prioritized safe-interval path planning for up to 100 robots, compared with conflict-based search (C++).
3. **When things go wrong**: bookings that let the whole fleet stop at any moment, recovery from breakdowns, and tuning of the fleet's rules on shifts it is not scored on (C++).

Project page, with the engine running live: https://whoistristanwilson.com/warehouse-fleet/

## Results

- 0 robots touching in 47,398 missions, checked by a replay that shares no code with the engine.
- 2,838 bins per hour at most, with 100 robots and 24 ports on a 40 by 40 grid.
- Stopping the fleet at 300 random moments causes 34 collisions when cells are booked for planned times only, and none with room to stop, which costs 0.8% of throughput.
- A breakdown every 15 minutes costs 4.4% of throughput.
- The reduced robot stays within 2.9% of the detailed one.

## Running It

The fleet needs CMake and a C++17 compiler.

```
cmake -S engine -B build
cmake --build build
./build/engine_tests
./build/shift --robots 60 --hours 2 --failure-minutes 30 --log shift.txt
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
- `tests`: 15 automated tests in MATLAB and C++
- `tools`: the WebAssembly build, the search for the game's price to beat, and the page's data export
