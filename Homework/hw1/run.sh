#!/bin/bash
set -e

g++ -std=c++17 -Wall -Wextra -g -O0 -fsanitize=address -fno-omit-frame-pointer arena_sim.cpp -o arena_sim
ASAN_OPTIONS=detect_leaks=1 ./arena_sim
