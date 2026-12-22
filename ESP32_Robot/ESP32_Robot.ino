/*
 * ESP32_Robot.ino
 *
 * Interactive ESP32 Robot with animated 240x240 ST7789 IPS eyes, purposeful
 * mood-synchronized dual-arm animations on GPIO 26 and GPIO 27, and a safety-first
 * Frustrated / Angry Mode for physical resistance handling.
 *
 * Hardware:
 *   - Standard ESP32 DevKit
 *   - GMT130-V1.0 1.3" 240x240 ST7789 IPS TFT (CS-less):
 *       MOSI=23, SCLK=18, DC=15, RST=17, CS=-1, BL=-1
 *   - Dual Servos (external 5V + common GND):
 *       Servo 1 (Left Arm)  = GPIO 26 (initialized at 90 deg)
 *       Servo 2 (Right Arm) = GPIO 27 (initialized at 90 deg)
 *
 * Attribution:
 *   Adapted from den4ik9591/DeskBuddy (https://github.com/den4ik9591/DeskBuddy),
 *   with eye aesthetic inspiration from manujabadrajith/RobotEyesOnTFT
 *   (https://github.com/manujabadrajith/RobotEyesOnTFT).
 */

#include <Arduino.h>
#include "Display_Config.h"
#include "RobotEyes.h"
#include "ServoController.h"

namespace {
RobotEyes eyes;
ServoController servos;

enum class RobotBehavior : uint8_t {
  IDLE = 0,
  GREETING,
  HAPPY,
  SAD,
  SURPRISED,
  THINKING,
  TALKING,
  SLEEP,
  ANGRY
};

struct BehaviorMapping {
  const char* label;
  EyeMood eyeMood;
  ArmPattern armPattern;
  bool autoGaze;
  uint32_t demoDurationMs;
};

constexpr BehaviorMapping BEHAVIOR_TABLE[] = {
  // Indexed strictly by RobotBehavior enum order (IDLE..SLEEP)
  { "IDLE",      EyeMood::NEUTRAL,   ArmPattern::IDLE,      true,  5000 },
  { "GREETING",  EyeMood::HAPPY,     ArmPattern::GREETING,  false, 3800 },
  { "HAPPY",     EyeMood::HAPPY,     ArmPattern::HAPPY,     true,  4000 },
  { "SAD",       EyeMood::SAD,       ArmPattern::SAD,       true,  4800 },
  { "SURPRISED", EyeMood::SURPRISED, ArmPattern::SURPRISED, true,  3400 },
  { "THINKING",  EyeMood::THINKING,  ArmPattern::THINKING,  true,  4400 },
  { "TALKING",   EyeMood::TALKING,   ArmPattern::TALKING,   true,  3800 },
  { "SLEEP",     EyeMood::SLEEPY,    ArmPattern::SLEEP,     true,  4500 }
};

constexpr RobotBehavior DEMO_ORDER[] = {
  RobotBehavior::IDLE,
  RobotBehavior::GREETING,
  RobotBehavior::HAPPY,
  RobotBehavior::ANGRY,
  RobotBehavior::THINKING,
  RobotBehavior::TALKING,
  RobotBehavior::SURPRISED,
  RobotBehavior::SAD,
  RobotBehavior::SLEEP
};

constexpr size_t DEMO_STAGE_COUNT = sizeof(DEMO_ORDER) / sizeof(RobotBehavior);

RobotBehavior currentBehavior = RobotBehavior::GREETING;
RobotBehavior preAngryBehavior = RobotBehavior::IDLE;
RobotBehavior queuedBehavior = RobotBehavior::IDLE;
bool hasQueuedBehavior = false;
bool autoDemoEnabled = true;
bool preAngryAutoDemo = true;
SafetyState prevSafetyState = SafetyState::NORMAL;

size_t demoStage = 0;
uint32_t nextDemoStepMs = 0;

void applyRobotBehavior(RobotBehavior behavior) {
  if (servos.getSafetyState() != SafetyState::NORMAL) {
    if (behavior != RobotBehavior::ANGRY) {
      queuedBehavior = behavior;
      hasQueuedBehavior = true;
      Serial.println(F("[Robot] ANGRY/Safety active — queued next mood until animation finishes."));
    }
    return;
  }

  if (behavior == RobotBehavior::ANGRY) {
    preAngryBehavior = currentBehavior;
    preAngryAutoDemo = autoDemoEnabled;
    hasQueuedBehavior = false;
    currentBehavior = RobotBehavior::ANGRY;

    eyes.setAutoGazeEnabled(true);
    eyes.setMood(EyeMood::ANGRY);
    eyes.triggerBlink();
    servos.playAngryMode(ANGRY_MODE_DURATION_MS);
    Serial.println(F("[Robot] Behavior -> ANGRY MODE (Bright Red Eyes + 3s Fast Arm Burst)"));
    return;
  }

  currentBehavior = behavior;

  const size_t idx = static_cast<size_t>(behavior);
  if (idx >= (sizeof(BEHAVIOR_TABLE) / sizeof(BehaviorMapping))) {
    return;
  }

  const BehaviorMapping& cfg = BEHAVIOR_TABLE[idx];
  eyes.setAutoGazeEnabled(cfg.autoGaze);
  eyes.setMood(cfg.eyeMood);
  servos.playPattern(cfg.armPattern);

  if (behavior == RobotBehavior::GREETING) {
    eyes.lookAt(0.0f, 0.0f);
    eyes.triggerBlink();
  }

  Serial.printf("[Robot] Behavior -> %s | Eyes=%s | Arms=%s | Speed=%.2fx\n",
                cfg.label, eyes.getMoodName(), servos.getCurrentPatternName(),
                servos.getSpeedMultiplier());
}

void syncFrustratedModeWithEyes() {
  SafetyState state = servos.getSafetyState();
  if (state == prevSafetyState) {
    return;
  }

  if (state == SafetyState::ANGRY_TIMED) {
    // Ensure bright red angry eyes stay active and prioritized over idle/auto-gaze overrides.
    eyes.setMood(EyeMood::ANGRY);
    eyes.setAutoGazeEnabled(true);
  } else if (state == SafetyState::FRUSTRATED_ACTIVE) {
    if (prevSafetyState == SafetyState::NORMAL) {
      preAngryBehavior = currentBehavior;
      preAngryAutoDemo = autoDemoEnabled;
      hasQueuedBehavior = false;
    }

    eyes.setMood(EyeMood::ANGRY);
    eyes.triggerBlink();

    // Glance expressively toward the obstructed arm
    ObstructionSource src = servos.getObstructionSource();
    if (src == ObstructionSource::SERVO_1) {
      eyes.setAutoGazeEnabled(false);
      eyes.lookAt(-0.75f, 0.10f);
    } else if (src == ObstructionSource::SERVO_2) {
      eyes.setAutoGazeEnabled(false);
      eyes.lookAt(0.75f, 0.10f);
    } else {
      eyes.setAutoGazeEnabled(false);
      eyes.lookAt(0.0f, 0.15f);
    }
  } else if (state == SafetyState::RECOVERING) {
    // Keep angry red eyes active until arms return to neutral 90 deg.
    eyes.setMood(EyeMood::ANGRY);
    eyes.setAutoGazeEnabled(false);
    eyes.lookAt(0.0f, 0.0f);
  } else if (state == SafetyState::EMERGENCY_STOP) {
    eyes.setMood(EyeMood::ANGRY);
    eyes.setAutoGazeEnabled(false);
    eyes.lookAt(0.0f, 0.20f);
  } else if (state == SafetyState::NORMAL &&
             (prevSafetyState == SafetyState::RECOVERING ||
              prevSafetyState == SafetyState::ANGRY_TIMED ||
              prevSafetyState == SafetyState::FRUSTRATED_ACTIVE ||
              prevSafetyState == SafetyState::EMERGENCY_STOP)) {
    if (hasQueuedBehavior) {
      RobotBehavior next = queuedBehavior;
      hasQueuedBehavior = false;
      autoDemoEnabled = false;
      applyRobotBehavior(next);
      Serial.println(F("[Robot] ANGRY MODE complete — switching to queued mood command."));
    } else {
      autoDemoEnabled = preAngryAutoDemo;
      nextDemoStepMs = millis() + 2500;
      applyRobotBehavior(preAngryBehavior);
      Serial.println(F("[Robot] ANGRY MODE complete — previous eyes & arm animation restored."));
    }
  }

  prevSafetyState = state;
}

void printMenu() {
  Serial.println(F("\n=== ESP32 Robot Control ==="));
  Serial.println(F("Behaviors : [i] Idle | [g] Greeting | [h] Happy | [x] Sad | [u] Surprised"));
  Serial.println(F("            [t] Thinking | [v] Talking | [s] Sleep | [a] Angry"));
  Serial.println(F("Arms      : [c] Return Neutral (90) | [+] Speed Up | [-] Speed Down"));
  Serial.println(F("Safety/Sim: [m] Block Servo1 | [n] Block Servo2 | [b] Block Both | [o] Clear Block | [!] E-Stop"));
  Serial.println(F("Eyes      : [k] Blink | [1] Left | [2] Right | [3] Up | [4] Down | [0] Auto-Gaze"));
  Serial.println(F("System    : [d] Toggle Auto Demo | [?] Help & Telemetry"));
  Serial.printf("Servos    : Servo1(GPIO%d)=%.1f deg | Servo2(GPIO%d)=%.1f deg\n",
                SERVO_LEFT_PIN, servos.getServo1Angle(),
                SERVO_RIGHT_PIN, servos.getServo2Angle());
  Serial.printf("Safety    : State=%s | Obstruction=%s | Cooldown=%s\n",
                servos.getSafetyStateName(), servos.getObstructionSourceName(),
                servos.isInCooldown() ? "YES" : "NO");
  Serial.printf("Memory    : Free Heap=%lu bytes | Max Alloc Block=%lu bytes\n",
                static_cast<unsigned long>(ESP.getFreeHeap()),
                static_cast<unsigned long>(ESP.getMaxAllocHeap()));
}

void handleSerialCommands() {
  while (Serial.available() > 0) {
    char cmd = static_cast<char>(tolower(Serial.read()));
    if (cmd == '\r' || cmd == '\n' || cmd == ' ') {
      continue;
    }

    switch (cmd) {
      case 'i': autoDemoEnabled = false; applyRobotBehavior(RobotBehavior::IDLE);      break;
      case 'g': autoDemoEnabled = false; applyRobotBehavior(RobotBehavior::GREETING);  break;
      case 'h': autoDemoEnabled = false; applyRobotBehavior(RobotBehavior::HAPPY);     break;
      case 'x': autoDemoEnabled = false; applyRobotBehavior(RobotBehavior::SAD);       break;
      case 'u': autoDemoEnabled = false; applyRobotBehavior(RobotBehavior::SURPRISED); break;
      case 't': autoDemoEnabled = false; applyRobotBehavior(RobotBehavior::THINKING);  break;
      case 'v': autoDemoEnabled = false; applyRobotBehavior(RobotBehavior::TALKING);   break;
      case 's': autoDemoEnabled = false; applyRobotBehavior(RobotBehavior::SLEEP);     break;
      case 'a':
        autoDemoEnabled = false;
        if (servos.getSafetyState() == SafetyState::NORMAL) {
          applyRobotBehavior(RobotBehavior::ANGRY);
        } else {
          Serial.println(F("[Robot] ANGRY MODE already active."));
        }
        break;

      case 'm':
        Serial.println(F("[Sim] Simulating persistent resistance on Servo 1 (GPIO 26)..."));
        servos.setSimulatedObstruction(true, false);
        break;
      case 'n':
        Serial.println(F("[Sim] Simulating persistent resistance on Servo 2 (GPIO 27)..."));
        servos.setSimulatedObstruction(false, true);
        break;
      case 'b':
        Serial.println(F("[Sim] Simulating persistent resistance on BOTH arms..."));
        servos.setSimulatedObstruction(true, true);
        break;
      case 'o':
        Serial.println(F("[Sim] Clearing obstruction — monitoring release & gradual recovery..."));
        if (servos.getSafetyState() == SafetyState::EMERGENCY_STOP) {
          servos.clearEmergencyStop();
        } else {
          servos.setSimulatedObstruction(false, false);
        }
        break;
      case '!':
        servos.emergencyStop();
        break;

      case 'c':
        if (servos.isAngryActive()) {
          Serial.println(F("[Robot] ANGRY MODE active — wait for 3s burst to finish or send '!' for E-Stop."));
          break;
        }
        autoDemoEnabled = false;
        servos.returnToNeutral();
        Serial.println(F("[Arms] Returning both servos smoothly to 90 deg neutral"));
        break;
      case '+':
        servos.setSpeedMultiplier(servos.getSpeedMultiplier() + 0.25f);
        Serial.printf("[Arms] Speed -> %.2fx\n", servos.getSpeedMultiplier());
        break;
      case '-':
        servos.setSpeedMultiplier(servos.getSpeedMultiplier() - 0.25f);
        Serial.printf("[Arms] Speed -> %.2fx\n", servos.getSpeedMultiplier());
        break;

      case 'k': eyes.triggerBlink(); break;
      case '1':
      case '2':
      case '3':
      case '4':
      case '0':
        if (servos.isAngryActive()) {
          Serial.println(F("[Eyes] ANGRY MODE priority active — keeping angry expression."));
          break;
        }
        if (cmd == '1') { eyes.setAutoGazeEnabled(false); eyes.lookAt(-0.95f,  0.00f); }
        if (cmd == '2') { eyes.setAutoGazeEnabled(false); eyes.lookAt( 0.95f,  0.00f); }
        if (cmd == '3') { eyes.setAutoGazeEnabled(false); eyes.lookAt( 0.00f, -0.95f); }
        if (cmd == '4') { eyes.setAutoGazeEnabled(false); eyes.lookAt( 0.00f,  0.95f); }
        if (cmd == '0') { eyes.setAutoGazeEnabled(true);  eyes.lookAt( 0.00f,  0.00f); }
        break;

      case 'd':
        autoDemoEnabled = !autoDemoEnabled;
        nextDemoStepMs = millis() + 200;
        Serial.printf("[Demo] Auto Demo -> %s\n", autoDemoEnabled ? "ON" : "OFF");
        break;
      case '?':
        printMenu();
        break;
      default:
        break;
    }
  }
}

void syncEyesWithGreetingWave() {
  if (servos.getSafetyState() != SafetyState::NORMAL ||
      currentBehavior != RobotBehavior::GREETING ||
      !servos.isSequenceActive()) {
    return;
  }

  // Follow the waving arm slightly with the robot's gaze during greeting
  float waveOffset = servos.getServo1Angle() - SERVO_NEUTRAL_DEG;
  eyes.lookAt(constrain(waveOffset / 55.0f, -0.6f, 0.6f), 0.0f);
}
} // namespace

void setup() {
  Serial.begin(115200);
  delay(100);
  randomSeed(esp_random());

  // Preserve stable initialization: servos initialize cleanly to 90 deg neutral first
  servos.begin();

  if (!eyes.begin()) {
    Serial.println(F("[Setup] Display initialization warning: check free heap / SPI wiring."));
  }

  applyRobotBehavior(RobotBehavior::GREETING);
  demoStage = 0; // Next auto-demo step begins cleanly at IDLE after greeting finishes
  nextDemoStepMs = millis() + BEHAVIOR_TABLE[static_cast<size_t>(RobotBehavior::GREETING)].demoDurationMs;

  printMenu();
}

void loop() {
  uint32_t now = millis();

  handleSerialCommands();
  servos.update();
  syncFrustratedModeWithEyes();

  if (servos.getSafetyState() == SafetyState::NORMAL &&
      autoDemoEnabled && static_cast<int32_t>(now - nextDemoStepMs) >= 0) {
    RobotBehavior nextState = DEMO_ORDER[demoStage];
    applyRobotBehavior(nextState);
    nextDemoStepMs = now + BEHAVIOR_TABLE[static_cast<size_t>(nextState)].demoDurationMs;
    demoStage = (demoStage + 1) % DEMO_STAGE_COUNT;
  }

  syncEyesWithGreetingWave();
  eyes.update();
}
