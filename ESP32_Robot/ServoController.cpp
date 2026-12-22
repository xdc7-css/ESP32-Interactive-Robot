/*
 * ServoController.cpp
 *
 * Implements deterministic keyframe-based robot arm animations on GPIO 26 & 27,
 * persistent resistance detection, Frustrated/Angry Mode with protected obstruction stop,
 * gradual recovery, safety timeout, and emergency stop.
 */

#include "ServoController.h"
#include <math.h>

namespace {
constexpr uint32_t SERVO_FRAME_MS     = 20;    // 50 Hz servo control update
constexpr uint16_t MIN_SAFE_MOVE_MS   = 140;   // Floor prevents mechanical jerks at high speed
constexpr uint16_t RECOVERY_MOVE_MS   = 850;   // Smooth recovery return to neutral
constexpr float    MIN_SPEED_MULT     = 0.35f;
constexpr float    MAX_SPEED_MULT     = 2.50f;
constexpr uint16_t DEFAULT_TRANSITION = 650;

// Helper computing symmetric arm target angle from neutral 90 deg given a raise offset (+ up, - down)
constexpr float arm1Pose(float raiseDelta) {
  return SERVO_NEUTRAL_DEG + (static_cast<float>(SERVO1_RAISE_DIR) * raiseDelta);
}
constexpr float arm2Pose(float raiseDelta) {
  return SERVO_NEUTRAL_DEG + (static_cast<float>(SERVO2_RAISE_DIR) * raiseDelta);
}

// ---------------------------------------------------------------------------
// Predefined Deterministic Motion Sequences (No random angles anywhere)
// Fields: { servo1Deg, servo2Deg, moveMs, pauseMs, easing }
// ---------------------------------------------------------------------------

// 1. Idle: Rests at 90 deg with calm, deliberate breathing micro-shifts
constexpr ServoKeyframe SEQ_IDLE[] = {
  { SERVO_NEUTRAL_DEG, SERVO_NEUTRAL_DEG,  700, 2200, EasingType::EASE_IN_OUT },
  { arm1Pose( 7.0f),   arm2Pose( 7.0f),   1000,  350, EasingType::EASE_IN_OUT },
  { SERVO_NEUTRAL_DEG, SERVO_NEUTRAL_DEG, 1050, 2600, EasingType::EASE_IN_OUT },
  { arm1Pose(-5.0f),   arm2Pose( 5.0f),    950,  300, EasingType::EASE_IN_OUT },
  { SERVO_NEUTRAL_DEG, SERVO_NEUTRAL_DEG,  950, 2400, EasingType::EASE_IN_OUT }
};

// 2. Greeting: Coordinated open posture + repeated wave on Servo 1 while Servo 2 stays supportive
constexpr ServoKeyframe SEQ_GREETING[] = {
  { arm1Pose(45.0f),   arm2Pose(20.0f),    600,  120, EasingType::EASE_IN_OUT },
  { arm1Pose(18.0f),   SERVO_HOLD_ANGLE,   340,   40, EasingType::EASE_IN_OUT },
  { arm1Pose(52.0f),   SERVO_HOLD_ANGLE,   340,   40, EasingType::EASE_IN_OUT },
  { arm1Pose(18.0f),   SERVO_HOLD_ANGLE,   340,   40, EasingType::EASE_IN_OUT },
  { arm1Pose(48.0f),   SERVO_HOLD_ANGLE,   340,  160, EasingType::EASE_IN_OUT },
  { SERVO_NEUTRAL_DEG, SERVO_NEUTRAL_DEG,  650,  200, EasingType::EASE_IN_OUT }
};

// 3. Happy: Gradual synchronized arm raise with joyful gentle bounce
constexpr ServoKeyframe SEQ_HAPPY[] = {
  { arm1Pose(48.0f),   arm2Pose(48.0f),    850,  220, EasingType::EASE_IN_OUT },
  { arm1Pose(34.0f),   arm2Pose(34.0f),    360,   80, EasingType::EASE_IN_OUT },
  { arm1Pose(52.0f),   arm2Pose(52.0f),    380,  450, EasingType::EASE_OUT    },
  { arm1Pose(40.0f),   arm2Pose(40.0f),    520,  600, EasingType::EASE_IN_OUT }
};

// 4. Sad: Slow, heavy lowering of both arms into a downcast posture
constexpr ServoKeyframe SEQ_SAD[] = {
  { arm1Pose(-36.0f),  arm2Pose(-36.0f),  1350,  900, EasingType::EASE_IN_OUT },
  { arm1Pose(-42.0f),  arm2Pose(-42.0f),   950, 1200, EasingType::EASE_IN     },
  { arm1Pose(-36.0f),  arm2Pose(-36.0f),  1000, 1400, EasingType::EASE_IN_OUT }
};

// 5. Surprised: Brisk controlled raise (Ease-Out) then gradual return to neutral
constexpr ServoKeyframe SEQ_SURPRISED[] = {
  { arm1Pose(56.0f),   arm2Pose(56.0f),    320,  480, EasingType::EASE_OUT    },
  { arm1Pose(46.0f),   arm2Pose(46.0f),    420,  250, EasingType::EASE_IN_OUT },
  { SERVO_NEUTRAL_DEG, SERVO_NEUTRAL_DEG,  950,  300, EasingType::EASE_IN_OUT }
};

// 6. Thinking: Moves Servo 1 to a thoughtful raised angle while Servo 2 stays completely still at 90 deg
constexpr ServoKeyframe SEQ_THINKING[] = {
  { arm1Pose(38.0f),   SERVO_NEUTRAL_DEG,  720,  650, EasingType::EASE_IN_OUT },
  { arm1Pose(45.0f),   SERVO_HOLD_ANGLE,   550,  550, EasingType::EASE_IN_OUT },
  { arm1Pose(34.0f),   SERVO_HOLD_ANGLE,   550,  700, EasingType::EASE_IN_OUT }
};

// 7. Talking: Subtle, balanced conversational gestures without exaggeration
constexpr ServoKeyframe SEQ_TALKING[] = {
  { arm1Pose(16.0f),   arm2Pose( 8.0f),    300,   90, EasingType::EASE_IN_OUT },
  { arm1Pose( 6.0f),   arm2Pose(18.0f),    320,  110, EasingType::EASE_IN_OUT },
  { arm1Pose(14.0f),   arm2Pose(12.0f),    280,  140, EasingType::LINEAR      },
  { arm1Pose( 4.0f),   arm2Pose( 6.0f),    340,  120, EasingType::EASE_IN_OUT },
  { arm1Pose(18.0f),   arm2Pose( 6.0f),    300,  100, EasingType::EASE_IN_OUT },
  { SERVO_NEUTRAL_DEG, arm2Pose(14.0f),    320,  160, EasingType::EASE_IN_OUT }
};

// 8. Sleep: Smoothly settles both arms to 90 deg neutral and locks stationary
constexpr ServoKeyframe SEQ_SLEEP[] = {
  { SERVO_NEUTRAL_DEG, SERVO_NEUTRAL_DEG, 1050,  200, EasingType::EASE_IN_OUT }
};

// 9. Angry Flap: Energetic, fast alternating up/down arm strokes within configurable safe angles
//    (ANGRY_UPPER_DELTA_DEG / ANGRY_LOWER_DELTA_DEG). Obstructed arms stay safely stopped/released.
constexpr ServoKeyframe SEQ_ANGRY_FLAP[] = {
  { arm1Pose(ANGRY_UPPER_DELTA_DEG),        arm2Pose(ANGRY_UPPER_DELTA_DEG * 0.58f), 185, 25, EasingType::EASE_OUT    },
  { arm1Pose(ANGRY_LOWER_DELTA_DEG),        arm2Pose(ANGRY_UPPER_DELTA_DEG),         190, 25, EasingType::EASE_IN_OUT },
  { arm1Pose(ANGRY_UPPER_DELTA_DEG),        arm2Pose(ANGRY_LOWER_DELTA_DEG),         190, 25, EasingType::EASE_IN_OUT },
  { arm1Pose(ANGRY_LOWER_DELTA_DEG * 0.9f), arm2Pose(ANGRY_LOWER_DELTA_DEG * 0.45f), 185, 25, EasingType::EASE_IN_OUT }
};
} // namespace

ServoController::ServoController()
  : axes_{
      { Servo(), SERVO_LEFT_PIN,  SERVO1_FEEDBACK_PIN, SERVO_NEUTRAL_DEG, SERVO_NEUTRAL_DEG, SERVO_NEUTRAL_DEG, 0, 0, EasingType::EASE_IN_OUT, false, false, false, false, false, 0, 0, 0.0f },
      { Servo(), SERVO_RIGHT_PIN, SERVO2_FEEDBACK_PIN, SERVO_NEUTRAL_DEG, SERVO_NEUTRAL_DEG, SERVO_NEUTRAL_DEG, 0, 0, EasingType::EASE_IN_OUT, false, false, false, false, false, 0, 0, 0.0f }
    },
    lastUpdateMs_(0),
    activeSteps_(nullptr),
    activeStepCount_(0),
    activeStepIndex_(0),
    loopSequence_(false),
    waitingPause_(false),
    pauseUntilMs_(0),
    currentPattern_(ArmPattern::IDLE),
    safetyState_(SafetyState::NORMAL),
    angryEnteredMs_(0),
    angryDurationMs_(ANGRY_MODE_DURATION_MS),
    recoveryStartedMs_(0),
    cooldownUntilMs_(0),
    speedMultiplier_(1.0f),
    defaultTransitionMs_(DEFAULT_TRANSITION),
    confirmDurationMs_(RESISTANCE_CONFIRM_MS) {}

void ServoController::begin() {
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  for (size_t i = 0; i < 2; ++i) {
    axes_[i].servo.setPeriodHertz(50);
    axes_[i].servo.attach(axes_[i].pin, SERVO_MIN_US, SERVO_MAX_US);
    axes_[i].currentDeg       = SERVO_NEUTRAL_DEG;
    axes_[i].startDeg         = SERVO_NEUTRAL_DEG;
    axes_[i].targetDeg        = SERVO_NEUTRAL_DEG;
    axes_[i].easing           = EasingType::EASE_IN_OUT;
    axes_[i].moving           = false;
    axes_[i].simulatedBlocked = false;
    axes_[i].rawHighLoad      = false;
    axes_[i].obstructed       = false;
    axes_[i].safetyStopped    = false;
    axes_[i].filteredMetric   = 0.0f;
    writeAxisAngle(i, SERVO_NEUTRAL_DEG);
  }

  if (FEEDBACK_SENSOR_MODE != FeedbackSensorMode::NONE_SIMULATED_ONLY) {
    analogReadResolution(12);
    pinMode(SERVO1_FEEDBACK_PIN, INPUT);
    pinMode(SERVO2_FEEDBACK_PIN, INPUT);
  }

  lastUpdateMs_ = millis();
}

void ServoController::update() {
  uint32_t now = millis();
  if (now - lastUpdateMs_ < SERVO_FRAME_MS) {
    return;
  }
  lastUpdateMs_ = now;

  monitorResistance(now);

  if (safetyState_ == SafetyState::EMERGENCY_STOP) {
    // Keep both servos completely unpowered/released during emergency stop.
    return;
  }

  if (safetyState_ == SafetyState::ANGRY_TIMED) {
    if (now - angryEnteredMs_ >= angryDurationMs_) {
      // Exact 3-second angry animation complete: stop flap & smoothly return both arms to 90 deg.
      beginGradualRecovery(now);
    }
  } else if (safetyState_ == SafetyState::FRUSTRATED_ACTIVE) {
    if (!axes_[0].obstructed && !axes_[1].obstructed) {
      beginGradualRecovery(now);
    } else if (now - angryEnteredMs_ >= ANGRY_MAX_DURATION_MS) {
      // Obstruction persisted past safety timeout: stop & release both servos cleanly.
      emergencyStop();
      return;
    }
  } else if (safetyState_ == SafetyState::RECOVERING) {
    if (!axes_[0].moving && !axes_[1].moving) {
      safetyState_ = SafetyState::NORMAL;
      cooldownUntilMs_ = now + ANGRY_COOLDOWN_MS;
    }
  }

  updateSequence(now);

  for (size_t i = 0; i < 2; ++i) {
    ServoAxis& axis = axes_[i];
    if (axis.safetyStopped || !axis.moving) {
      continue;
    }

    uint32_t elapsed = now - axis.startMs;
    if (elapsed >= axis.durationMs || axis.durationMs == 0) {
      axis.currentDeg = axis.targetDeg;
      axis.moving = false;
    } else {
      float t = static_cast<float>(elapsed) / static_cast<float>(axis.durationMs);
      float eased = applyEasing(t, axis.easing);
      axis.currentDeg = axis.startDeg + (axis.targetDeg - axis.startDeg) * eased;
    }

    writeAxisAngle(i, axis.currentDeg);
  }
}

void ServoController::playPattern(ArmPattern pattern) {
  if (safetyState_ == SafetyState::ANGRY_TIMED ||
      safetyState_ == SafetyState::FRUSTRATED_ACTIVE ||
      safetyState_ == SafetyState::RECOVERING ||
      safetyState_ == SafetyState::EMERGENCY_STOP) {
    // Prevent idle or lower-priority animations from overriding active Angry / Recovery / Safety states.
    return;
  }

  switch (pattern) {
    case ArmPattern::IDLE:       playIdle();      break;
    case ArmPattern::GREETING:   playGreeting();  break;
    case ArmPattern::HAPPY:      playHappy();     break;
    case ArmPattern::SAD:        playSad();       break;
    case ArmPattern::SURPRISED:  playSurprised(); break;
    case ArmPattern::THINKING:   playThinking();  break;
    case ArmPattern::TALKING:    playTalking();   break;
    case ArmPattern::SLEEP:      playSleep();     break;
    case ArmPattern::ANGRY_FLAP:
      startSequence(ArmPattern::ANGRY_FLAP, SEQ_ANGRY_FLAP, sizeof(SEQ_ANGRY_FLAP) / sizeof(ServoKeyframe), true);
      break;
    default:                     returnToNeutral(); break;
  }
}

void ServoController::playIdle() {
  startSequence(ArmPattern::IDLE, SEQ_IDLE, sizeof(SEQ_IDLE) / sizeof(ServoKeyframe), true);
}

void ServoController::playGreeting() {
  startSequence(ArmPattern::GREETING, SEQ_GREETING, sizeof(SEQ_GREETING) / sizeof(ServoKeyframe), false);
}

void ServoController::playHappy() {
  startSequence(ArmPattern::HAPPY, SEQ_HAPPY, sizeof(SEQ_HAPPY) / sizeof(ServoKeyframe), false);
}

void ServoController::playSad() {
  startSequence(ArmPattern::SAD, SEQ_SAD, sizeof(SEQ_SAD) / sizeof(ServoKeyframe), false);
}

void ServoController::playSurprised() {
  startSequence(ArmPattern::SURPRISED, SEQ_SURPRISED, sizeof(SEQ_SURPRISED) / sizeof(ServoKeyframe), false);
}

void ServoController::playThinking() {
  startSequence(ArmPattern::THINKING, SEQ_THINKING, sizeof(SEQ_THINKING) / sizeof(ServoKeyframe), true);
}

void ServoController::playTalking() {
  startSequence(ArmPattern::TALKING, SEQ_TALKING, sizeof(SEQ_TALKING) / sizeof(ServoKeyframe), true);
}

void ServoController::playSleep() {
  startSequence(ArmPattern::SLEEP, SEQ_SLEEP, sizeof(SEQ_SLEEP) / sizeof(ServoKeyframe), false);
}

void ServoController::moveBothTo(float servo1Deg, float servo2Deg, uint16_t durationMs, EasingType easing) {
  if (safetyState_ == SafetyState::ANGRY_TIMED ||
      safetyState_ == SafetyState::FRUSTRATED_ACTIVE ||
      safetyState_ == SafetyState::EMERGENCY_STOP) {
    return;
  }

  activeSteps_ = nullptr;
  loopSequence_ = false;
  waitingPause_ = false;
  currentPattern_ = ArmPattern::DIRECT_MOVE;

  uint16_t dur = (durationMs == 0) ? defaultTransitionMs_ : durationMs;
  uint32_t now = millis();
  if (!axes_[0].safetyStopped) {
    startAxisMove(0, servo1Deg, scaleDuration(dur), easing, now);
  }
  if (!axes_[1].safetyStopped) {
    startAxisMove(1, servo2Deg, scaleDuration(dur), easing, now);
  }
}

void ServoController::moveServo1Only(float targetDeg, uint16_t durationMs, EasingType easing) {
  if (safetyState_ == SafetyState::ANGRY_TIMED ||
      safetyState_ == SafetyState::FRUSTRATED_ACTIVE ||
      safetyState_ == SafetyState::EMERGENCY_STOP || axes_[0].safetyStopped) {
    return;
  }

  activeSteps_ = nullptr;
  loopSequence_ = false;
  waitingPause_ = false;
  currentPattern_ = ArmPattern::DIRECT_MOVE;

  uint16_t dur = (durationMs == 0) ? defaultTransitionMs_ : durationMs;
  uint32_t now = millis();
  startAxisMove(0, targetDeg, scaleDuration(dur), easing, now);
  axes_[1].targetDeg = axes_[1].currentDeg;
  axes_[1].moving = false;
}

void ServoController::moveServo2Only(float targetDeg, uint16_t durationMs, EasingType easing) {
  if (safetyState_ == SafetyState::ANGRY_TIMED ||
      safetyState_ == SafetyState::FRUSTRATED_ACTIVE ||
      safetyState_ == SafetyState::EMERGENCY_STOP || axes_[1].safetyStopped) {
    return;
  }

  activeSteps_ = nullptr;
  loopSequence_ = false;
  waitingPause_ = false;
  currentPattern_ = ArmPattern::DIRECT_MOVE;

  uint16_t dur = (durationMs == 0) ? defaultTransitionMs_ : durationMs;
  uint32_t now = millis();
  axes_[0].targetDeg = axes_[0].currentDeg;
  axes_[0].moving = false;
  startAxisMove(1, targetDeg, scaleDuration(dur), easing, now);
}

void ServoController::returnToNeutral(uint16_t durationMs, EasingType easing) {
  if (safetyState_ == SafetyState::EMERGENCY_STOP) {
    clearEmergencyStop();
    return;
  }
  moveBothTo(SERVO_NEUTRAL_DEG, SERVO_NEUTRAL_DEG, durationMs, easing);
}

void ServoController::playAngryMode(uint32_t durationMs) {
  if (safetyState_ == SafetyState::EMERGENCY_STOP ||
      safetyState_ == SafetyState::FRUSTRATED_ACTIVE) {
    return;
  }

  uint32_t now = millis();
  safetyState_ = SafetyState::ANGRY_TIMED;
  angryEnteredMs_ = now;
  angryDurationMs_ = (durationMs == 0) ? ANGRY_MODE_DURATION_MS : durationMs;

  for (size_t i = 0; i < 2; ++i) {
    axes_[i].safetyStopped = false;
  }

  startSequence(ArmPattern::ANGRY_FLAP, SEQ_ANGRY_FLAP,
                sizeof(SEQ_ANGRY_FLAP) / sizeof(ServoKeyframe), true);
  Serial.printf("[ANGRY] Priority ANGRY MODE active for %lu ms!\n",
                static_cast<unsigned long>(angryDurationMs_));
}

void ServoController::setSimulatedObstruction(bool servo1Blocked, bool servo2Blocked) {
  axes_[0].simulatedBlocked = servo1Blocked;
  axes_[1].simulatedBlocked = servo2Blocked;
}

void ServoController::triggerManualFrustrated(ObstructionSource source) {
  bool s1 = (source == ObstructionSource::SERVO_1 || source == ObstructionSource::BOTH);
  bool s2 = (source == ObstructionSource::SERVO_2 || source == ObstructionSource::BOTH);
  setSimulatedObstruction(s1, s2);
}

void ServoController::emergencyStop() {
  activeSteps_ = nullptr;
  loopSequence_ = false;
  waitingPause_ = false;
  safetyState_ = SafetyState::EMERGENCY_STOP;

  for (size_t i = 0; i < 2; ++i) {
    releaseAxis(i);
  }

  Serial.println(F("[SAFETY] EMERGENCY STOP engaged — both servos stopped and PWM released!"));
}

void ServoController::clearEmergencyStop() {
  uint32_t now = millis();
  for (size_t i = 0; i < 2; ++i) {
    axes_[i].simulatedBlocked = false;
    axes_[i].rawHighLoad      = false;
    axes_[i].obstructed       = false;
    axes_[i].safetyStopped    = false;
    axes_[i].loadHighSinceMs  = 0;
    axes_[i].loadClearSinceMs = now;
  }
  beginGradualRecovery(now);
}

void ServoController::setSpeedMultiplier(float multiplier) {
  if (multiplier < MIN_SPEED_MULT) {
    speedMultiplier_ = MIN_SPEED_MULT;
  } else if (multiplier > MAX_SPEED_MULT) {
    speedMultiplier_ = MAX_SPEED_MULT;
  } else {
    speedMultiplier_ = multiplier;
  }
}

void ServoController::setDefaultTransitionMs(uint16_t durationMs) {
  defaultTransitionMs_ = (durationMs < MIN_SAFE_MOVE_MS) ? MIN_SAFE_MOVE_MS : durationMs;
}

void ServoController::setConfirmDurationMs(uint16_t confirmMs) {
  confirmDurationMs_ = (confirmMs < 60) ? 60 : confirmMs;
}

bool ServoController::isInCooldown() const {
  return static_cast<int32_t>(millis() - cooldownUntilMs_) < 0;
}

ObstructionSource ServoController::getObstructionSource() const {
  bool b1 = axes_[0].obstructed;
  bool b2 = axes_[1].obstructed;
  if (b1 && b2) return ObstructionSource::BOTH;
  if (b1)       return ObstructionSource::SERVO_1;
  if (b2)       return ObstructionSource::SERVO_2;
  return ObstructionSource::NONE;
}

const char* ServoController::getSafetyStateName() const {
  switch (safetyState_) {
    case SafetyState::NORMAL:            return "NORMAL";
    case SafetyState::ANGRY_TIMED:       return "ANGRY_TIMED";
    case SafetyState::FRUSTRATED_ACTIVE: return "FRUSTRATED_ACTIVE";
    case SafetyState::RECOVERING:        return "RECOVERING";
    case SafetyState::EMERGENCY_STOP:    return "EMERGENCY_STOP";
    default:                             return "UNKNOWN";
  }
}

const char* ServoController::getObstructionSourceName() const {
  switch (getObstructionSource()) {
    case ObstructionSource::SERVO_1: return "SERVO_1 (GPIO 26)";
    case ObstructionSource::SERVO_2: return "SERVO_2 (GPIO 27)";
    case ObstructionSource::BOTH:    return "BOTH ARMS";
    case ObstructionSource::NONE:
    default:                         return "NONE";
  }
}

const char* ServoController::getCurrentPatternName() const {
  switch (currentPattern_) {
    case ArmPattern::IDLE:        return "IDLE";
    case ArmPattern::GREETING:    return "GREETING";
    case ArmPattern::HAPPY:       return "HAPPY";
    case ArmPattern::SAD:         return "SAD";
    case ArmPattern::SURPRISED:   return "SURPRISED";
    case ArmPattern::THINKING:    return "THINKING";
    case ArmPattern::TALKING:     return "TALKING";
    case ArmPattern::SLEEP:       return "SLEEP";
    case ArmPattern::ANGRY_FLAP:  return "ANGRY_FLAP";
    case ArmPattern::DIRECT_MOVE: return "DIRECT_MOVE";
    default:                      return "UNKNOWN";
  }
}

void ServoController::startAxisMove(size_t idx, float targetDeg, uint16_t durationMs, EasingType easing, uint32_t now) {
  ServoAxis& axis = axes_[idx];
  if (axis.safetyStopped) {
    return;
  }

  float clamped = clampSafeAngle(targetDeg);
  if (fabsf(clamped - axis.currentDeg) < 0.25f) {
    axis.currentDeg = clamped;
    axis.targetDeg  = clamped;
    axis.moving     = false;
    writeAxisAngle(idx, clamped);
    return;
  }

  axis.startDeg   = axis.currentDeg;
  axis.targetDeg  = clamped;
  axis.startMs    = now;
  axis.durationMs = (durationMs < MIN_SAFE_MOVE_MS) ? MIN_SAFE_MOVE_MS : durationMs;
  axis.easing     = easing;
  axis.moving     = true;
}

void ServoController::writeAxisAngle(size_t idx, float deg) {
  if (axes_[idx].safetyStopped) {
    return;
  }
  float clamped = clampSafeAngle(deg);
  int us = static_cast<int>(lroundf(SERVO_MIN_US + (clamped / 180.0f) * (SERVO_MAX_US - SERVO_MIN_US)));
  axes_[idx].servo.writeMicroseconds(us);
}

void ServoController::releaseAxis(size_t idx) {
  axes_[idx].moving = false;
  axes_[idx].targetDeg = axes_[idx].currentDeg;
  axes_[idx].safetyStopped = true;
  // Set PWM duty to 0 so the servo exerts zero torque against an obstacle.
  axes_[idx].servo.release();
}

void ServoController::startSequence(ArmPattern pattern, const ServoKeyframe* steps, size_t count, bool loop) {
  if (!steps || count == 0) {
    return;
  }
  activeSteps_ = steps;
  activeStepCount_ = count;
  activeStepIndex_ = 0;
  loopSequence_ = loop;
  waitingPause_ = false;
  currentPattern_ = pattern;
  startStep(0, millis());
}

void ServoController::updateSequence(uint32_t now) {
  if (!activeSteps_) {
    return;
  }

  bool axis0Done = axes_[0].safetyStopped || !axes_[0].moving;
  bool axis1Done = axes_[1].safetyStopped || !axes_[1].moving;

  if (axis0Done && axis1Done) {
    if (!waitingPause_) {
      waitingPause_ = true;
      pauseUntilMs_ = now + activeSteps_[activeStepIndex_].pauseMs;
      return;
    }

    if (static_cast<int32_t>(now - pauseUntilMs_) >= 0) {
      waitingPause_ = false;
      activeStepIndex_++;
      if (activeStepIndex_ >= activeStepCount_) {
        if (loopSequence_) {
          activeStepIndex_ = 0;
          startStep(activeStepIndex_, now);
        } else {
          activeSteps_ = nullptr;
        }
      } else {
        startStep(activeStepIndex_, now);
      }
    }
  }
}

void ServoController::startStep(size_t idx, uint32_t now) {
  const ServoKeyframe& step = activeSteps_[idx];
  uint16_t scaledMoveMs = scaleDuration(step.moveMs);

  if (!axes_[0].safetyStopped && step.servo1Deg >= 0.0f) {
    startAxisMove(0, step.servo1Deg, scaledMoveMs, step.easing, now);
  } else {
    axes_[0].targetDeg = axes_[0].currentDeg;
    axes_[0].moving = false;
  }

  if (!axes_[1].safetyStopped && step.servo2Deg >= 0.0f) {
    startAxisMove(1, step.servo2Deg, scaledMoveMs, step.easing, now);
  } else {
    axes_[1].targetDeg = axes_[1].currentDeg;
    axes_[1].moving = false;
  }
}

void ServoController::monitorResistance(uint32_t now) {
  bool newlyConfirmed = false;

  for (size_t i = 0; i < 2; ++i) {
    ServoAxis& axis = axes_[i];

    // 1. Sample real external sensor (if enabled) or explicit simulation trigger
    bool highLoad = axis.simulatedBlocked;
    if (FEEDBACK_SENSOR_MODE != FeedbackSensorMode::NONE_SIMULATED_ONLY) {
      float rawMetric = readSensorMetric(i);
      axis.filteredMetric = (axis.filteredMetric * 0.75f) + (rawMetric * 0.25f);

      const bool blanked = axis.moving && ((now - axis.startMs) < STARTUP_BLANKING_MS);
      const float highThresh = (FEEDBACK_SENSOR_MODE == FeedbackSensorMode::ADC_CURRENT_SENSE)
                                 ? CURRENT_THRESHOLD_MA
                                 : POT_ERROR_THRESHOLD_DEG;
      const float lowThresh  = (FEEDBACK_SENSOR_MODE == FeedbackSensorMode::ADC_CURRENT_SENSE)
                                 ? CURRENT_RELEASE_MA
                                 : POT_ERROR_RELEASE_DEG;

      if (!axis.obstructed) {
        highLoad = highLoad || (!blanked && (axis.filteredMetric >= highThresh));
      } else {
        highLoad = highLoad || (axis.filteredMetric >= lowThresh);
      }
    } else {
      axis.filteredMetric = highLoad ? 1.0f : 0.0f;
    }

    // 2. Persistent confirmation & hysteresis recovery timers
    if (highLoad) {
      axis.loadClearSinceMs = 0;
      if (!axis.rawHighLoad) {
        axis.rawHighLoad = true;
        axis.loadHighSinceMs = now;
      }
      if (!axis.obstructed && (!isInCooldown() || safetyState_ == SafetyState::RECOVERING) &&
          (now - axis.loadHighSinceMs >= confirmDurationMs_)) {
        axis.obstructed = true;
        releaseAxis(i); // Immediately stop & release affected servo so it never fights obstacle
        if (safetyState_ == SafetyState::RECOVERING) {
          // Resistance re-appeared during recovery: escalate straight to safe Emergency Stop.
          emergencyStop();
          return;
        }
        newlyConfirmed = true;
      }
    } else {
      axis.rawHighLoad = false;
      axis.loadHighSinceMs = 0;
      if (axis.obstructed) {
        // In current-sense mode with PWM released (0 mA), keep obstruction latched for a short
        // safe pause before attempting recovery instead of treating 0 mA as instant release.
        const bool currentSenseLatched =
            (FEEDBACK_SENSOR_MODE == FeedbackSensorMode::ADC_CURRENT_SENSE) &&
            axis.safetyStopped &&
            ((now - angryEnteredMs_) < 2400);

        if (!currentSenseLatched) {
          if (axis.loadClearSinceMs == 0) {
            axis.loadClearSinceMs = now;
          } else if (now - axis.loadClearSinceMs >= RESISTANCE_CLEAR_MS) {
            axis.obstructed = false;
          }
        }
      }
    }
  }

  if (newlyConfirmed) {
    enterFrustratedMode(now);
  }
}

float ServoController::readSensorMetric(size_t idx) const {
  const uint32_t mv = analogReadMilliVolts(axes_[idx].feedbackPin);
  if (FEEDBACK_SENSOR_MODE == FeedbackSensorMode::ADC_CURRENT_SENSE) {
    float amps = fabsf(static_cast<float>(mv) - CURRENT_ZERO_MV) / CURRENT_SENSE_MV_PER_AMP;
    return amps * 1000.0f;
  }

  // ADC_POT_POSITION_ERROR: map 0..3300 mV (or calibrated range) to 0..180 deg
  float measuredDeg = (static_cast<float>(mv) / 3300.0f) * 180.0f;
  return fabsf(axes_[idx].currentDeg - measuredDeg);
}

void ServoController::enterFrustratedMode(uint32_t now) {
  if (safetyState_ == SafetyState::EMERGENCY_STOP) {
    return;
  }

  const bool alreadyAngry = (safetyState_ == SafetyState::FRUSTRATED_ACTIVE);
  safetyState_ = SafetyState::FRUSTRATED_ACTIVE;
  angryEnteredMs_ = now;

  // Stop any obstructed servo cleanly; allow any unobstructed arm to flap expressively.
  for (size_t i = 0; i < 2; ++i) {
    if (axes_[i].obstructed) {
      releaseAxis(i);
    } else {
      axes_[i].safetyStopped = false;
    }
  }

  if (!alreadyAngry) {
    startSequence(ArmPattern::ANGRY_FLAP, SEQ_ANGRY_FLAP,
                  sizeof(SEQ_ANGRY_FLAP) / sizeof(ServoKeyframe), true);
  }

  Serial.printf("[FRUSTRATED] Resistance confirmed on %s — switching to ANGRY mode!\n",
                getObstructionSourceName());
}

void ServoController::beginGradualRecovery(uint32_t now) {
  activeSteps_ = nullptr;
  loopSequence_ = false;
  waitingPause_ = false;
  const bool fromTimedAngry = (safetyState_ == SafetyState::ANGRY_TIMED);
  safetyState_ = SafetyState::RECOVERING;
  recoveryStartedMs_ = now;
  currentPattern_ = ArmPattern::DIRECT_MOVE;

  for (size_t i = 0; i < 2; ++i) {
    axes_[i].safetyStopped = false;
    writeAxisAngle(i, axes_[i].currentDeg);
    startAxisMove(i, SERVO_NEUTRAL_DEG, scaleDuration(fromTimedAngry ? 600 : RECOVERY_MOVE_MS),
                  EasingType::EASE_IN_OUT, now);
  }

  Serial.println(fromTimedAngry
                     ? F("[ANGRY] 3-second angry burst finished — returning arms smoothly to 90 deg neutral.")
                     : F("[RECOVERY] Obstruction cleared — gradually returning arms to 90 deg neutral."));
}

uint16_t ServoController::scaleDuration(uint16_t baseMs) const {
  if (baseMs == 0) {
    return MIN_SAFE_MOVE_MS;
  }
  uint32_t scaled = static_cast<uint32_t>(lroundf(static_cast<float>(baseMs) / speedMultiplier_));
  if (scaled < MIN_SAFE_MOVE_MS) {
    return MIN_SAFE_MOVE_MS;
  }
  if (scaled > 10000UL) {
    return 10000;
  }
  return static_cast<uint16_t>(scaled);
}

float ServoController::applyEasing(float t, EasingType easing) {
  if (t <= 0.0f) return 0.0f;
  if (t >= 1.0f) return 1.0f;

  switch (easing) {
    case EasingType::LINEAR:
      return t;
    case EasingType::EASE_IN:
      return t * t;
    case EasingType::EASE_OUT: {
      float inv = 1.0f - t;
      return 1.0f - inv * inv;
    }
    case EasingType::EASE_IN_OUT:
    default:
      return 0.5f - 0.5f * cosf(t * PI);
  }
}

float ServoController::clampSafeAngle(float deg) {
  float minAllowed = (SERVO_SAFE_MIN_DEG < SERVO_HARD_MIN_DEG) ? SERVO_HARD_MIN_DEG : SERVO_SAFE_MIN_DEG;
  float maxAllowed = (SERVO_SAFE_MAX_DEG > SERVO_HARD_MAX_DEG) ? SERVO_HARD_MAX_DEG : SERVO_SAFE_MAX_DEG;
  if (deg < minAllowed) return minAllowed;
  if (deg > maxAllowed) return maxAllowed;
  return deg;
}
