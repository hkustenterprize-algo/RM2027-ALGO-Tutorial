#!/bin/bash
set -e
cd "$(dirname "$0")"

g++ -std=c++17 -Wall -Wextra -g -O0 -fsanitize=address -fno-omit-frame-pointer arena_sim.cpp -o arena_sim
if [[ "$OSTYPE" == darwin* ]]; then
    ./arena_sim
else
    ASAN_OPTIONS=detect_leaks=1 ./arena_sim
fi
