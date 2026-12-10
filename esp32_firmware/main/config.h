#pragma once
#include <stdint.h>

// Values marked PLACEHOLDER must be checked on real hardware.
namespace cfg {
constexpr int PAN_SERVO_PIN = 4;             // ESP32-S3; check your board's pinout
constexpr int TILT_SERVO_PIN = 5;            // ESP32-S3; check your board's pinout
constexpr int SERVO_HZ = 300;
constexpr int PULSE_MIN_US = 500;
constexpr int PULSE_MAX_US = 2500;
constexpr float SERVO_RANGE_DEG = 180.0f;

constexpr float PAN_MIN_DEG = 0.0f;
constexpr float PAN_MAX_DEG = 180.0f;
// Stand mode needs a pan servo with this travel (not the 180 degree Smraza).
constexpr float STAND_PAN_MIN_DEG = -90.0f;   // +/-180 about straight ahead (90)
constexpr float STAND_PAN_MAX_DEG = 270.0f;
constexpr float STAND_STOPS_DEG[] = {-54.0f, 18.0f, 90.0f, 162.0f, 234.0f};
constexpr int STAND_STOP_COUNT = 5;
constexpr float TILT_MIN_DEG = -15.0f;       // relative to horizontal
constexpr float TILT_MAX_DEG = 60.0f;
constexpr float TILT_LEVEL_SERVO_DEG = 90.0f; // PLACEHOLDER: servo angle when level
constexpr float TILT_DIRECTION = 1.0f;        // PLACEHOLDER: -1 if servo is mirrored

constexpr float HOME_PAN_DEG = 90.0f;
constexpr float HOME_TILT_DEG = 0.0f;
constexpr float MAX_SPEED_DEG_S = 120.0f;     // PLACEHOLDER: software slew limit
constexpr uint32_t SETTLE_MS = 250;           // PLACEHOLDER
constexpr uint32_t DWELL_MS = 1000;           // time held at each search stop
constexpr uint32_t LINK_TIMEOUT_MS = 500;
constexpr float SEARCH_STOPS_DEG[] = {30.0f, 90.0f, 150.0f};
constexpr int SEARCH_STOP_COUNT = 3;
}
