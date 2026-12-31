#!/bin/sh
# Runs the box's real obd.cpp on a PC against a simulated STN1110 adapter + J1850 PCM (virtual clock).
# Needs g++. Add any argument to see every console line from the box.
cd "$(dirname "$0")"
g++ -std=gnu++17 -O0 -I. -Istubs -I../../src -include Arduino.h -o sim sim.cpp ../../src/obd.cpp && ./sim "$@" || exit 1
# The gear shown, shift lists and tire size: the real calc.cpp + gear.cpp on a made-up drive (a few seconds).
g++ -std=gnu++17 -O1 -I. -Icalcstubs -I../../src -include Arduino.h -o gsim gear_sim.cpp ../../src/calc.cpp ../../src/gear.cpp && ./gsim || exit 1
# The SD logger with a card that stops answering mid-drive, one that keeps cutting out, and no card (real clock, about 50 s).
g++ -std=gnu++17 -O1 -I. -Isdstubs -Istubs -I../../src -DCARD_RETRY_MS=5000 -include Arduino.h -o lsim logger_sim.cpp ../../src/logger.cpp -lpthread || exit 1
./lsim nocard & n=$!; ./lsim; a=$?; wait $n && exit $a
