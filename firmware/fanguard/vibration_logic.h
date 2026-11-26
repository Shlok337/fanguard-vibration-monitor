// vibration_logic.h - the "brain" of FanGuard.
//
// No Arduino code here, so the same logic runs on the ESP32 and in PC unit tests.
#pragma once
#include <math.h>

// ---------------------------------------------------------------------------
// 1. RMS vibration of one window (e.g. 1 second of samples)
// ---------------------------------------------------------------------------
// The accelerometer always feels gravity (about 1 g) plus the shaking.
// We only want the shaking, so we measure how much the signal moves AROUND its
// average. Mathematically that is the standard deviation, which for a vibration
// is the same as its RMS value.
struct VibrationWindow {
  double sum = 0, sum_sq = 0;
  int count = 0;

  void add(double g) {
    sum += g;
    sum_sq += g * g;
    count++;
  }

  double rms() const {
    if (count == 0) return 0;
    double mean = sum / count;
    double variance = sum_sq / count - mean * mean;
    return variance > 0 ? sqrt(variance) : 0;
  }

  void clear() { sum = sum_sq = 0; count = 0; }
};

// Length of the acceleration vector: works whichever way the sensor is mounted.
inline double magnitude(double ax, double ay, double az) {
  return sqrt(ax * ax + ay * ay + az * az);
}

// ---------------------------------------------------------------------------
// 2. Health monitor: learn "normal", then compare
// ---------------------------------------------------------------------------
enum class Health { LEARNING, NORMAL, WARNING, FAULT };

struct HealthMonitor {
  // Settings
  int    learn_windows  = 10;     // learn for 10 windows (10 s) while the fan runs normally
  double warn_ratio     = 1.8;    // 1.8x normal vibration -> WARNING
  double fault_ratio    = 3.0;    // 3x normal vibration   -> FAULT
  int    confirm        = 3;      // a new level must be seen 3 windows in a row
  double min_baseline_g = 0.002;  // floor, so a very quiet baseline can't make tiny noise look huge

  // State
  Health state = Health::LEARNING;
  double baseline_g = 0;    // "normal" vibration (RMS, in g)
  double last_ratio = 0;
  int    learned = 0;
  double learn_sum = 0;
  Health candidate = Health::NORMAL;
  int    candidate_count = 0;

  Health update(double rms_g) {
    if (state == Health::LEARNING) {
      learn_sum += rms_g;
      if (++learned >= learn_windows) {
        baseline_g = learn_sum / learned;          // average of the learning windows
        if (baseline_g < min_baseline_g) baseline_g = min_baseline_g;
        state = Health::NORMAL;
      }
      return state;
    }

    last_ratio = rms_g / baseline_g;
    Health level = last_ratio >= fault_ratio ? Health::FAULT
                 : last_ratio >= warn_ratio  ? Health::WARNING
                 : Health::NORMAL;

    // Debounce: one bumpy second (someone knocks the table) must not raise an alarm.
    if (level == state) {
      candidate_count = 0;
    } else {
      if (level == candidate) candidate_count++;
      else { candidate = level; candidate_count = 1; }
      if (candidate_count >= confirm) {
        state = level;
        candidate_count = 0;
      }
    }
    return state;
  }

  void relearn() {
    state = Health::LEARNING;
    learned = 0;
    learn_sum = 0;
    candidate_count = 0;
  }
};

inline const char* healthName(Health h) {
  switch (h) {
    case Health::LEARNING: return "LEARNING";
    case Health::NORMAL: return "NORMAL";
    case Health::WARNING: return "WARNING";
    case Health::FAULT: return "FAULT";
  }
  return "?";
}
