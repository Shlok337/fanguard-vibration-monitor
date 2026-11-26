// Unit tests for vibration_logic.h:  g++ -std=c++17 -I../firmware/fanguard test_vibration_logic.cpp
// We fake a fan: gravity (1 g) + a 25 Hz shake of a chosen size + a little random noise.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include "vibration_logic.h"

static int passed = 0, failed = 0;
#define CHECK(cond) do { if (cond) passed++; else { failed++; printf("FAIL line %d: %s\n", __LINE__, #cond); } } while (0)

const double PI = 3.14159265358979;
static double t = 0;

// One second (200 samples) of a fan vibrating with peak amplitude `amp_g`. Returns its RMS.
double one_second(double amp_g) {
  VibrationWindow w;
  for (int i = 0; i < 200; i++) {
    double shake = amp_g * sin(2 * PI * 25 * t);              // fan spins 25 times per second
    double noise = ((rand() % 1000) / 1000.0 - 0.5) * 0.002;  // +-1 mg sensor noise
    w.add(magnitude(0.02, 0.01, 1.0 + shake + noise));        // sensor slightly tilted
    t += 1.0 / 200;
  }
  return w.rms();
}

void test_rms_of_a_sine() {
  VibrationWindow w;
  for (int i = 0; i < 200; i++) w.add(1.0 + 0.1 * sin(2 * PI * 25 * i / 200.0));
  CHECK(fabs(w.rms() - 0.1 / sqrt(2.0)) < 0.001);   // RMS of a sine = peak / sqrt(2)
}

void test_gravity_alone_is_zero_vibration() {
  VibrationWindow w;
  for (int i = 0; i < 200; i++) w.add(magnitude(0, 0, 1.0));
  CHECK(w.rms() < 1e-9);
}

void test_learns_then_normal() {
  HealthMonitor m;
  for (int i = 0; i < 9; i++) CHECK(m.update(one_second(0.02)) == Health::LEARNING);
  CHECK(m.update(one_second(0.02)) == Health::NORMAL);           // 10th window: learned
  CHECK(fabs(m.baseline_g - 0.02 / sqrt(2.0)) < 0.002);
  for (int i = 0; i < 5; i++) CHECK(m.update(one_second(0.025)) == Health::NORMAL);   // small change: fine
}

void test_unbalanced_blade_gives_warning_then_fault() {
  HealthMonitor m;
  for (int i = 0; i < 10; i++) m.update(one_second(0.02));
  // Coin taped to a blade: vibration doubles
  CHECK(m.update(one_second(0.04)) == Health::NORMAL);   // 1st window: not yet confirmed
  CHECK(m.update(one_second(0.04)) == Health::NORMAL);   // 2nd
  CHECK(m.update(one_second(0.04)) == Health::WARNING);  // 3rd in a row -> WARNING
  // Much worse: 4x
  m.update(one_second(0.08));
  m.update(one_second(0.08));
  CHECK(m.update(one_second(0.08)) == Health::FAULT);
}

void test_single_knock_is_ignored() {
  HealthMonitor m;
  for (int i = 0; i < 10; i++) m.update(one_second(0.02));
  CHECK(m.update(one_second(0.20)) == Health::NORMAL);   // someone bumps the table once
  CHECK(m.update(one_second(0.02)) == Health::NORMAL);
  CHECK(m.update(one_second(0.02)) == Health::NORMAL);
  CHECK(m.state == Health::NORMAL);
}

void test_recovers_after_fix_and_relearn() {
  HealthMonitor m;
  for (int i = 0; i < 10; i++) m.update(one_second(0.02));
  for (int i = 0; i < 3; i++) m.update(one_second(0.10));
  CHECK(m.state == Health::FAULT);
  for (int i = 0; i < 3; i++) m.update(one_second(0.02));   // coin removed
  CHECK(m.state == Health::NORMAL);
  m.relearn();
  CHECK(m.state == Health::LEARNING);
}

void test_quiet_baseline_has_a_floor() {
  HealthMonitor m;
  for (int i = 0; i < 10; i++) m.update(0.0);   // learned with the fan switched OFF
  CHECK(m.baseline_g == m.min_baseline_g);      // no divide-by-zero, no crazy ratios
}

int main() {
  srand(1);
  test_rms_of_a_sine();
  test_gravity_alone_is_zero_vibration();
  test_learns_then_normal();
  test_unbalanced_blade_gives_warning_then_fault();
  test_single_knock_is_ignored();
  test_recovers_after_fix_and_relearn();
  test_quiet_baseline_has_a_floor();
  printf("%d checks passed, %d failed\n", passed, failed);
  return failed ? 1 : 0;
}
