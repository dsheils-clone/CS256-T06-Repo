#pragma once
struct Servo {
  void setPeriodHertz(int) {}
  int attach(int, int, int) { return 1; }
  void writeMicroseconds(int) {}
  void detach() {}
};
