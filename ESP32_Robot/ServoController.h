/*
 * ServoController.h
 *
 * Purposeful, non-blocking dual-arm servo controller on GPIO 26 (Servo 1 / Left)
 * and GPIO 27 (Servo 2 / Right) with deterministic keyframe sequences,
 * configurable resistance monitoring (for external current or position feedback),
 * Frustrated/Angry Mode, safety timeout, emergency stop, and gradual recovery.
 *
 * Hardware Investigation Note:
 *   Standard 3-wire positional hobby servos (SG90/MG90S) connected only via PWM
 *   on GPIO 26 & 27 do NOT provide load, current, or shaft-position feedback.
 *   Set FEEDBACK_SENSOR_MODE to ADC_CURRENT_SENSE or ADC_POT_POSITION_ERROR
 *   when external sensing hardware is connected to ADC1 pins (GPIO 34 & 35).
 *   In NONE_SIMULATED_ONLY mode, resistance events can be triggered safely via API/Serial
 *   without false triggers on floating ADC pins.
 *
 * Adapted from den4ik9591/DeskBuddy (https://github.com/den4ik9591/DeskBuddy).
 */

#pragma once

#include <Arduino.h>
#include <ESP32Servo.h>

// Exact Dual Servo GPIO Configuration (unchanged)
constexpr int SERVO_LEFT_PIN  = 26;
constexpr int SERVO_RIGHT_PIN = 27;

// Optional External Feedback Pins (ESP32 ADC1 input-only, unused by display/servos)
constexpr int SERVO1_FEEDBACK_PIN = 34;
constexpr int SERVO2_FEEDBACK_PIN = 35;

// Mechanical bounds and safe operating limits (strictly within 0..180 deg)
constexpr float SERVO_HARD_MIN_DEG = 0.0f;
constexpr float SERVO_HARD_MAX_DEG = 180.0f;
constexpr float SERVO_SAFE_MIN_DEG = 15.0f;
constexpr float SERVO_SAFE_MAX_DEG = 165.0f;
constexpr float SERVO_NEUTRAL_DEG  = 90.0f;

// Mounting polarity (+1 = higher angle raises arm, -1 = lower angle raises arm)
constexpr int8_t SERVO1_RAISE_DIR = 1;
constexpr int8_t SERVO2_RAISE_DIR = -1;

// Configurable safe upper/lower angles & timing for Angry Mode (within 0..180 deg)
constexpr float    ANGRY_UPPER_DELTA_DEG  = 55.0f;  // 90 +/- 55 -> 145 / 35 deg
constexpr float    ANGRY_LOWER_DELTA_DEG  = -45.0f; // 90 -/+ 45 -> 45 / 135 deg
constexpr uint32_t ANGRY_MODE_DURATION_MS = 3000;   // 3-second timed angry arm animation

constexpr int SERVO_MIN_US = 500;
constexpr int SERVO_MAX_US = 2500; // 1500 us = exact 90.0 deg neutral

// Sentinel angle value in keyframes meaning "keep this servo at its current angle".
constexpr float SERVO_HOLD_ANGLE = -1.0f;

// ---------------------------------------------------------------------------
// External Feedback & Resistance Detection Configuration
// ---------------------------------------------------------------------------
enum class FeedbackSensorMode : uint8_t {
  NONE_SIMULATED_ONLY = 0, // Safe default for standard 3-wire servos without extra sensors
  ADC_CURRENT_SENSE,       // External current sense (e.g., shunt+INA180 / ACS712) on GPIO 34/35
  ADC_POT_POSITION_ERROR   // 4th-wire internal servo potentiometer feedback on GPIO 34/35
};

constexpr FeedbackSensorMode FEEDBACK_SENSOR_MODE = FeedbackSensorMode::NONE_SIMULATED_ONLY;

// Configurable sensor conversion & thresholds
constexpr float    CURRENT_SENSE_MV_PER_AMP   = 185.0f; // e.g., ACS712-05B (or adjust for shunt+amp)
constexpr float    CURRENT_ZERO_MV            = 1650.0f;// Mid-rail offset (adjust to your sensor)
constexpr float    CURRENT_THRESHOLD_MA       = 450.0f; // Persistent current indicating stall/load
constexpr float    CURRENT_RELEASE_MA         = 220.0f; // Lower hysteresis threshold for clear state
constexpr float    POT_ERROR_THRESHOLD_DEG    = 15.0f;  // |commanded - actual| deg threshold
constexpr float    POT_ERROR_RELEASE_DEG      = 7.0f;   // Recovery hysteresis in degrees
constexpr uint16_t STARTUP_BLANKING_MS        = 120;    // Ignore initial motor acceleration spike
constexpr uint16_t RESISTANCE_CONFIRM_MS      = 280;    // Persistent resistance confirmation window
constexpr uint16_t RESISTANCE_CLEAR_MS        = 450;    // Continuous clear time before recovery
constexpr uint32_t ANGRY_MAX_DURATION_MS      = 4500;   // Safety timeout -> EMERGENCY_STOP if stuck
constexpr uint32_t ANGRY_COOLDOWN_MS          = 3000;   // Cooldown preventing rapid re-triggering

enum class EasingType : uint8_t {
  LINEAR = 0,
  EASE_IN,
  EASE_OUT,
  EASE_IN_OUT
};

enum class ArmPattern : uint8_t {
  IDLE = 0,
  GREETING,
  HAPPY,
  SAD,
  SURPRISED,
  THINKING,
  TALKING,
  SLEEP,
  ANGRY_FLAP,
  DIRECT_MOVE
};

enum class SafetyState : uint8_t {
  NORMAL = 0,
  ANGRY_TIMED,       // Priority 3-second angry expression + rapid up/down arm movement
  FRUSTRATED_ACTIVE, // Resistance confirmed; obstructed arm(s) stopped, free arm expresses anger
  RECOVERING,        // Obstruction or angry burst finished; smoothly returning to 90 deg neutral
  EMERGENCY_STOP     // Safety timeout or manual E-stop; both servos released (0 PWM torque)
};

enum class ObstructionSource : uint8_t {
  NONE = 0,
  SERVO_1,
  SERVO_2,
  BOTH
};

struct ServoKeyframe {
  float servo1Deg;    // Target angle for Servo 1 (GPIO 26), or SERVO_HOLD_ANGLE (< 0)
  float servo2Deg;    // Target angle for Servo 2 (GPIO 27), or SERVO_HOLD_ANGLE (< 0)
  uint16_t moveMs;    // Transition duration in ms (scaled by speed multiplier)
  uint16_t pauseMs;   // Hold/pause duration after arriving at target
  EasingType easing;  // Interpolation curve
};

class ServoController {
public:
  ServoController();

  void begin();
  void update();

  // Predefined purposeful arm behaviors (blocked during FRUSTRATED_ACTIVE / EMERGENCY_STOP)
  void playPattern(ArmPattern pattern);
  void playIdle();
  void playGreeting();
  void playHappy();
  void playSad();
  void playSurprised();
  void playThinking();
  void playTalking();
  void playSleep();

  // Direct smooth single/dual moves (safe-clamped and conflict-free)
  void moveBothTo(float servo1Deg, float servo2Deg,
                  uint16_t durationMs = 0, EasingType easing = EasingType::EASE_IN_OUT);
  void moveServo1Only(float targetDeg,
                      uint16_t durationMs = 0, EasingType easing = EasingType::EASE_IN_OUT);
  void moveServo2Only(float targetDeg,
                      uint16_t durationMs = 0, EasingType easing = EasingType::EASE_IN_OUT);
  void returnToNeutral(uint16_t durationMs = 0, EasingType easing = EasingType::EASE_IN_OUT);

  // Frustrated / Angry Mode, Resistance Simulation, Recovery & Safety
  void playAngryMode(uint32_t durationMs = ANGRY_MODE_DURATION_MS);
  void setSimulatedObstruction(bool servo1Blocked, bool servo2Blocked);
  void triggerManualFrustrated(ObstructionSource source);
  void emergencyStop();
  void clearEmergencyStop();

  // Configurable speed, timing & thresholds
  void setSpeedMultiplier(float multiplier);
  float getSpeedMultiplier() const { return speedMultiplier_; }
  void setDefaultTransitionMs(uint16_t durationMs);
  uint16_t getDefaultTransitionMs() const { return defaultTransitionMs_; }
  void setConfirmDurationMs(uint16_t confirmMs);
  uint16_t getConfirmDurationMs() const { return confirmDurationMs_; }

  float getServo1Angle() const { return axes_[0].currentDeg; }
  float getServo2Angle() const { return axes_[1].currentDeg; }
  float getLeftAngle() const { return axes_[0].currentDeg; }
  float getRightAngle() const { return axes_[1].currentDeg; }

  bool isMoving() const { return axes_[0].moving || axes_[1].moving; }
  bool isSequenceActive() const { return activeSteps_ != nullptr; }
  bool isAngryActive() const {
    return safetyState_ == SafetyState::ANGRY_TIMED || safetyState_ == SafetyState::FRUSTRATED_ACTIVE;
  }
  bool isArmObstructed(size_t idx) const { return (idx < 2) ? axes_[idx].obstructed : false; }
  bool isInCooldown() const;
  SafetyState getSafetyState() const { return safetyState_; }
  ObstructionSource getObstructionSource() const;
  const char* getSafetyStateName() const;
  const char* getObstructionSourceName() const;
  ArmPattern getCurrentPattern() const { return currentPattern_; }
  const char* getCurrentPatternName() const;
  float getFilteredMetric(size_t idx) const { return (idx < 2) ? axes_[idx].filteredMetric : 0.0f; }

private:
  struct ServoAxis {
    Servo servo;
    int pin;
    int feedbackPin;
    float currentDeg;
    float startDeg;
    float targetDeg;
    uint32_t startMs;
    uint32_t durationMs;
    EasingType easing;
    bool moving;

    // Resistance & safety tracking
    bool simulatedBlocked;
    bool rawHighLoad;
    bool obstructed;
    bool safetyStopped;
    uint32_t loadHighSinceMs;
    uint32_t loadClearSinceMs;
    float filteredMetric; // Current (mA) or position error (deg) depending on sensor mode
  };

  ServoAxis axes_[2];
  uint32_t lastUpdateMs_;

  const ServoKeyframe* activeSteps_;
  size_t activeStepCount_;
  size_t activeStepIndex_;
  bool loopSequence_;
  bool waitingPause_;
  uint32_t pauseUntilMs_;

  ArmPattern currentPattern_;
  SafetyState safetyState_;
  uint32_t angryEnteredMs_;
  uint32_t angryDurationMs_;
  uint32_t recoveryStartedMs_;
  uint32_t cooldownUntilMs_;

  float speedMultiplier_;
  uint16_t defaultTransitionMs_;
  uint16_t confirmDurationMs_;

  void startAxisMove(size_t idx, float targetDeg, uint16_t durationMs, EasingType easing, uint32_t now);
  void writeAxisAngle(size_t idx, float deg);
  void releaseAxis(size_t idx);
  void startSequence(ArmPattern pattern, const ServoKeyframe* steps, size_t count, bool loop);
  void updateSequence(uint32_t now);
  void startStep(size_t idx, uint32_t now);

  void monitorResistance(uint32_t now);
  float readSensorMetric(size_t idx) const;
  void enterFrustratedMode(uint32_t now);
  void beginGradualRecovery(uint32_t now);

  uint16_t scaleDuration(uint16_t baseMs) const;
  static float applyEasing(float t, EasingType easing);
  static float clampSafeAngle(float deg);
};
