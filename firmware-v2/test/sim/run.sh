#!/bin/sh
# Runs the box's real obd.cpp on a PC against a simulated STN1110 adapter + J1850 PCM (virtual clock).
# Needs g++. Add any argument to see every console line from the box.
cd "$(dirname "$0")"
g++ -std=gnu++17 -O0 -I. -Istubs -I../../src -include Arduino.h -o sim sim.cpp ../../src/obd.cpp && ./sim "$@"
