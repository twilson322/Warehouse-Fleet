#!/bin/sh
# Compiles the fleet engine to WebAssembly for the project page.
# Usage: tools/build_web.sh <output folder>
set -e
cd "$(dirname "$0")/.."
emcc -O3 -std=c++17 -ffp-contract=off -Iengine/include -Iengine/apps engine/apps/live_web.cpp engine/src/motion.cpp engine/src/planner.cpp engine/src/warehouse.cpp \
  -s MODULARIZE=1 -s EXPORT_NAME=FleetEngine -s ALLOW_MEMORY_GROWTH=1 -s FILESYSTEM=0 -s DYNAMIC_EXECUTION=0 -s ENVIRONMENT=web,worker,node \
  -s EXPORTED_FUNCTIONS=_live_create,_live_run,_live_look,_live_sights,_live_forks,_live_shelf,_live_stored,_live_throughput,_live_waiting,_live_break,_live_copy,_live_ports,_live_chargers,_live_cells,_live_closest \
  -s EXPORTED_RUNTIME_METHODS=HEAPF32,HEAP32 -o "$1/fleet-engine.js"
ls -la "$1"/fleet-engine.*
