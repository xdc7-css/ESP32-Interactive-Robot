/*
 * RobotEyes.h
 *
 * Smooth, flicker-free animated robot eyes for 240x240 ST7789 IPS TFT on standard ESP32.
 * Uses a single reusable off-screen eye buffer (~29.25 KB) instead of a full-screen 115 KB canvas
 * so it runs reliably in standard ESP32 DRAM without PSRAM.
 *
 * Adapted from den4ik9591/DeskBuddy (https://github.com/den4ik9591/DeskBuddy)
 * and inspired by manujabadrajith/RobotEyesOnTFT (https://github.com/manujabadrajith/RobotEyesOnTFT).
 */

#pragma once

#include <Arduino.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include "Display_Config.h"

enum class EyeMood : uint8_t {
  NEUTRAL = 0,
  HAPPY,
  SLEEPY,
  SURPRISED,
  ANGRY,
  SAD,
  THINKING,
  TALKING,
  COUNT
};

class RobotEyes {
public:
  RobotEyes();
  ~RobotEyes();

  bool begin();
  void update();

  void setMood(EyeMood mood);
  EyeMood getMood() const { return mood_; }
  const char* getMoodName() const;

  // Normalized gaze targets in [-1.0, +1.0]: X (-1 left .. +1 right), Y (-1 up .. +1 down).
  void lookAt(float normX, float normY);
  void setAutoGazeEnabled(bool enabled) { autoGazeEnabled_ = enabled; }
  bool isAutoGazeEnabled() const { return autoGazeEnabled_; }

  void triggerBlink();
  void forceRedraw();

private:
  struct EyeRenderParams {
    int16_t eyeOffsetX;
    int16_t eyeOffsetY;
    int16_t pupilOffsetX;
    int16_t pupilOffsetY;
    int16_t width;
    int16_t height;
    int16_t pupilRadius;
    int16_t topMaskPx;
    int16_t botMaskPx;
    int16_t browDropPx;
    int16_t happyCutPx;
    uint16_t scleraColor;
    bool closedLine;

    bool operator==(const EyeRenderParams& other) const;
    bool operator!=(const EyeRenderParams& other) const { return !(*this == other); }
  };

  Adafruit_ST7789 tft_;
  GFXcanvas16* eyeCanvas_;

  EyeMood mood_;
  bool autoGazeEnabled_;
  bool initialized_;

  // Continuous interpolated animation state
  float curWidth_;
  float curHeight_;
  float curPupilRadius_;
  float curTopLid_;
  float curBotLid_;
  float curAngry_;
  float curHappy_;
  float curColorR_;
  float curColorG_;
  float curColorB_;

  float curGazeX_;
  float curGazeY_;
  float targetGazeX_;
  float targetGazeY_;
  float curPupilX_;
  float curPupilY_;

  // Blink state machine
  bool blinking_;
  bool pendingDoubleBlink_;
  uint32_t blinkStartMs_;
  uint32_t blinkDurationMs_;
  uint32_t nextBlinkMs_;
  float blinkAmount_;

  // Idle gaze scheduler
  uint32_t nextAutoGazeMs_;

  // Frame pacing & dirty-state tracking
  uint32_t lastUpdateMs_;
  uint32_t lastFramePushMs_;
  EyeRenderParams prevLeftParams_;
  EyeRenderParams prevRightParams_;
  bool hasPrevLeft_;
  bool hasPrevRight_;

  void updateBlink(uint32_t now);
  void updateAutoGaze(uint32_t now);
  void stepAnimation(float dtSec);
  EyeRenderParams buildEyeParams() const;
  void renderEyeToScreen(int16_t boxX, int16_t boxY, const EyeRenderParams& p, bool isLeftEye);
  static uint16_t rgbTo565(float r, float g, float b);
};
