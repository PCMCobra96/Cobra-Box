#!/bin/sh
# Checks the boost sensor math (src/boost.h) on a PC. Needs g++.
cd "$(dirname "$0")"
g++ -std=gnu++17 -Wall -I../../src -o boost boost.cpp && ./boost
