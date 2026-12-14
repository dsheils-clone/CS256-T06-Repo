#!/bin/sh
# PC checks (Linux/macOS with g++): both sketches compile against stand-in ESP32 headers for board package 2.x and 3.x,
# then the motion and gesture simulations run. Not needed to use the robot.
cd "$(dirname "$0")"
set -e
for v in 4 5; do for s in robot controller; do
  g++ -std=gnu++17 -fsyntax-only -Wall -Wextra -Wformat=2 -Wno-unused-parameter -DESP_IDF_VERSION_MAJOR=$v -I stubs -I ../$s -x c++ ../$s/$s.ino
  echo "compiles: $s (ESP-IDF $v)"
done; done
g++ -std=gnu++17 -O2 -Wall -Wextra -o /tmp/rs_motion_test motion_test.cpp && /tmp/rs_motion_test
g++ -std=gnu++17 -O2 -Wall -Wextra -o /tmp/rs_gesture_test gesture_test.cpp && /tmp/rs_gesture_test
