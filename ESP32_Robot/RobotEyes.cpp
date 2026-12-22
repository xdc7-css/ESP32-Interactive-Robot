/*
 * RobotEyes.cpp
 *
 * Implements smooth, non-blocking, flicker-free animated robot eyes for a 240x240 ST7789 display.
 */

#include "RobotEyes.h"
#include <math.h>

namespace {
// Eye canvas regions centered symmetrically on 240x240:
// Left margin (12) + Left box (104) + Center gap (8) + Right box (104) + Right margin (12) = 240.
// Top margin (48) + Box height (144) + Bottom margin (48) = 240.
constexpr int16_t EYE_BOX_W       = 104;
constexpr int16_t EYE_BOX_H       = 144;
constexpr int16_t LEFT_EYE_BOX_X  = 12;
constexpr int16_t RIGHT_EYE_BOX_X = 124;
constexpr int16_t EYE_BOX_Y       = 48;

constexpr uint16_t COLOR_BG        = 0x0000; // Pure black background
constexpr uint16_t COLOR_PUPIL     = 0x0043; // Deep obsidian-navy pupil
constexpr uint16_t COLOR_SPECULAR  = 0xFFFF; // Crisp white catchlight

constexpr uint32_t FRAME_INTERVAL_MS = 22;   // ~45 FPS animation cap

struct MoodProfile {
  const char* name;
  float width;
  float height;
  float pupilRadius;
  float topLid;
  float botLid;
  float angry;
  float happy;
  float r;
  float g;
  float b;
  uint16_t blinkDurationMs;
};

constexpr MoodProfile MOOD_PROFILES[static_cast<size_t>(EyeMood::COUNT)] = {
  // name,       w,     h,   pupilR, topLid, botLid, angry, happy,   r,     g,     b,  blinkMs
  { "NEUTRAL",   78.0f,  94.0f, 16.0f, 0.00f, 0.00f,  0.0f, 0.0f,   0.0f, 222.0f, 255.0f, 210 },
  { "HAPPY",     82.0f,  90.0f, 17.0f, 0.00f, 0.00f,  0.0f, 1.0f,  15.0f, 255.0f, 232.0f, 190 },
  { "SLEEPY",    76.0f,  84.0f, 14.0f, 0.56f, 0.05f,  0.0f, 0.0f,  45.0f, 170.0f, 255.0f, 360 },
  { "SURPRISED", 88.0f, 110.0f, 13.0f, 0.00f, 0.00f,  0.0f, 0.0f, 110.0f, 250.0f, 255.0f, 165 },
  { "ANGRY",     82.0f,  82.0f, 12.0f, 0.18f, 0.18f,  1.25f,0.0f, 255.0f,   0.0f,   0.0f, 175 },
  { "SAD",       76.0f,  88.0f, 15.0f, 0.08f, 0.04f, -0.85f,0.0f,  55.0f, 155.0f, 255.0f, 280 },
  { "THINKING",  78.0f,  88.0f, 15.0f, 0.18f, 0.10f,  0.0f, 0.0f,  40.0f, 235.0f, 240.0f, 220 },
  { "TALKING",   80.0f,  96.0f, 16.0f, 0.00f, 0.00f,  0.0f, 0.25f, 10.0f, 240.0f, 255.0f, 195 }
};

float smoothToward(float current, float target, float ratePerSec, float dtSec) {
  float alpha = 1.0f - expf(-ratePerSec * dtSec);
  return current + (target - current) * alpha;
}

float clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}
} // namespace

bool RobotEyes::EyeRenderParams::operator==(const EyeRenderParams& other) const {
  return eyeOffsetX == other.eyeOffsetX &&
         eyeOffsetY == other.eyeOffsetY &&
         pupilOffsetX == other.pupilOffsetX &&
         pupilOffsetY == other.pupilOffsetY &&
         width == other.width &&
         height == other.height &&
         pupilRadius == other.pupilRadius &&
         topMaskPx == other.topMaskPx &&
         botMaskPx == other.botMaskPx &&
         browDropPx == other.browDropPx &&
         happyCutPx == other.happyCutPx &&
         scleraColor == other.scleraColor &&
         closedLine == other.closedLine;
}

RobotEyes::RobotEyes()
  : tft_(&SPI, TFT_CS_PIN, TFT_DC_PIN, TFT_RST_PIN),
    eyeCanvas_(nullptr),
    mood_(EyeMood::NEUTRAL),
    autoGazeEnabled_(true),
    initialized_(false),
    curWidth_(MOOD_PROFILES[0].width),
    curHeight_(MOOD_PROFILES[0].height),
    curPupilRadius_(MOOD_PROFILES[0].pupilRadius),
    curTopLid_(MOOD_PROFILES[0].topLid),
    curBotLid_(MOOD_PROFILES[0].botLid),
    curAngry_(MOOD_PROFILES[0].angry),
    curHappy_(MOOD_PROFILES[0].happy),
    curColorR_(MOOD_PROFILES[0].r),
    curColorG_(MOOD_PROFILES[0].g),
    curColorB_(MOOD_PROFILES[0].b),
    curGazeX_(0.0f),
    curGazeY_(0.0f),
    targetGazeX_(0.0f),
    targetGazeY_(0.0f),
    curPupilX_(0.0f),
    curPupilY_(0.0f),
    blinking_(false),
    pendingDoubleBlink_(false),
    blinkStartMs_(0),
    blinkDurationMs_(210),
    nextBlinkMs_(0),
    blinkAmount_(0.0f),
    nextAutoGazeMs_(0),
    lastUpdateMs_(0),
    lastFramePushMs_(0),
    prevLeftParams_{},
    prevRightParams_{},
    hasPrevLeft_(false),
    hasPrevRight_(false) {}

RobotEyes::~RobotEyes() {
  delete eyeCanvas_;
  eyeCanvas_ = nullptr;
}

bool RobotEyes::begin() {
  if (TFT_BL_PIN >= 0) {
    pinMode(TFT_BL_PIN, OUTPUT);
    digitalWrite(TFT_BL_PIN, HIGH);
  }

  SPI.begin(TFT_SCLK_PIN, -1, TFT_MOSI_PIN, -1);
  tft_.init(SCREEN_W, SCREEN_H, TFT_SPI_MODE);
  tft_.setSPISpeed(TFT_SPI_FREQ_HZ);
  tft_.setRotation(TFT_ROTATION);
  tft_.fillScreen(COLOR_BG);

  if (!eyeCanvas_) {
    // Allocate a single eye buffer dynamically so failure is detectable instead of silent OOM.
    eyeCanvas_ = new GFXcanvas16(EYE_BOX_W, EYE_BOX_H);
  }
  if (!eyeCanvas_ || !eyeCanvas_->getBuffer()) {
    Serial.println(F("[RobotEyes] ERROR: Failed to allocate off-screen eye buffer!"));
    initialized_ = false;
    return false;
  }

  uint32_t now = millis();
  lastUpdateMs_ = now;
  lastFramePushMs_ = 0;
  nextBlinkMs_ = now + 1800;
  nextAutoGazeMs_ = now + 1200;
  hasPrevLeft_ = false;
  hasPrevRight_ = false;
  initialized_ = true;

  forceRedraw();
  return true;
}

void RobotEyes::setMood(EyeMood mood) {
  if (static_cast<uint8_t>(mood) >= static_cast<uint8_t>(EyeMood::COUNT)) {
    return;
  }
  if (mood_ != mood) {
    mood_ = mood;
    if (mood_ == EyeMood::SURPRISED) {
      // Wide alert look snaps gaze slightly upward-center briefly.
      targetGazeX_ = 0.0f;
      targetGazeY_ = -0.25f;
    } else if (mood_ == EyeMood::SLEEPY) {
      targetGazeY_ = 0.35f;
    } else if (mood_ == EyeMood::SAD) {
      targetGazeX_ = 0.0f;
      targetGazeY_ = 0.45f;
    } else if (mood_ == EyeMood::THINKING) {
      targetGazeX_ = 0.65f;
      targetGazeY_ = -0.55f;
    } else if (mood_ == EyeMood::TALKING) {
      targetGazeX_ = 0.0f;
      targetGazeY_ = -0.05f;
    } else if (mood_ == EyeMood::ANGRY) {
      targetGazeX_ = 0.0f;
      targetGazeY_ = 0.12f;
    }
  }
}

const char* RobotEyes::getMoodName() const {
  return MOOD_PROFILES[static_cast<size_t>(mood_)].name;
}

void RobotEyes::lookAt(float normX, float normY) {
  targetGazeX_ = clampf(normX, -1.0f, 1.0f);
  targetGazeY_ = clampf(normY, -1.0f, 1.0f);
}

void RobotEyes::triggerBlink() {
  if (!blinking_) {
    blinking_ = true;
    blinkStartMs_ = millis();
    blinkDurationMs_ = MOOD_PROFILES[static_cast<size_t>(mood_)].blinkDurationMs;
  }
}

void RobotEyes::forceRedraw() {
  hasPrevLeft_ = false;
  hasPrevRight_ = false;
}

void RobotEyes::update() {
  if (!initialized_) {
    return;
  }

  uint32_t now = millis();
  uint32_t elapsedMs = now - lastUpdateMs_;
  if (elapsedMs == 0) {
    return;
  }
  lastUpdateMs_ = now;
  float dtSec = clampf(elapsedMs * 0.001f, 0.001f, 0.05f);

  updateBlink(now);
  updateAutoGaze(now);
  stepAnimation(dtSec);

  if (now - lastFramePushMs_ < FRAME_INTERVAL_MS && hasPrevLeft_ && hasPrevRight_) {
    return;
  }

  EyeRenderParams params = buildEyeParams();
  bool pushed = false;

  if (!hasPrevLeft_ || params != prevLeftParams_) {
    renderEyeToScreen(LEFT_EYE_BOX_X, EYE_BOX_Y, params, true);
    prevLeftParams_ = params;
    hasPrevLeft_ = true;
    pushed = true;
  }

  if (!hasPrevRight_ || params != prevRightParams_) {
    renderEyeToScreen(RIGHT_EYE_BOX_X, EYE_BOX_Y, params, false);
    prevRightParams_ = params;
    hasPrevRight_ = true;
    pushed = true;
  }

  if (pushed) {
    lastFramePushMs_ = now;
  }
}

void RobotEyes::updateBlink(uint32_t now) {
  if (!blinking_ && static_cast<int32_t>(now - nextBlinkMs_) >= 0) {
    triggerBlink();
  }

  if (!blinking_) {
    blinkAmount_ = 0.0f;
    return;
  }

  float p = static_cast<float>(now - blinkStartMs_) / static_cast<float>(blinkDurationMs_);
  if (p >= 1.0f) {
    blinking_ = false;
    blinkAmount_ = 0.0f;
    if (pendingDoubleBlink_) {
      pendingDoubleBlink_ = false;
      nextBlinkMs_ = now + 110;
    } else {
      pendingDoubleBlink_ = (random(100) < 18);
      uint32_t minWait = (mood_ == EyeMood::SLEEPY) ? 1600 : 2400;
      uint32_t maxWait = (mood_ == EyeMood::SLEEPY) ? 3400 : 5400;
      nextBlinkMs_ = now + random(minWait, maxWait);
    }
    return;
  }

  // Asymmetric ease: closes swiftly (~42% of blink), opens slightly more gently (~58%).
  if (p < 0.42f) {
    float t = p / 0.42f;
    blinkAmount_ = 0.5f - 0.5f * cosf(t * PI);
  } else {
    float t = (p - 0.42f) / 0.58f;
    blinkAmount_ = 0.5f + 0.5f * cosf(t * PI);
  }
}

void RobotEyes::updateAutoGaze(uint32_t now) {
  if (!autoGazeEnabled_ || static_cast<int32_t>(now - nextAutoGazeMs_) < 0) {
    return;
  }

  if (mood_ == EyeMood::SLEEPY) {
    targetGazeX_ = static_cast<float>(random(-35, 36)) / 100.0f;
    targetGazeY_ = static_cast<float>(random(15, 65)) / 100.0f;
    nextAutoGazeMs_ = now + random(2000, 4200);
    return;
  }

  if (mood_ == EyeMood::SURPRISED) {
    targetGazeX_ = static_cast<float>(random(-45, 46)) / 100.0f;
    targetGazeY_ = static_cast<float>(random(-40, 15)) / 100.0f;
    nextAutoGazeMs_ = now + random(700, 1600);
    return;
  }

  if (mood_ == EyeMood::THINKING) {
    targetGazeX_ = (targetGazeX_ >= 0.0f) ? 0.65f : -0.65f;
    targetGazeY_ = -0.55f;
    nextAutoGazeMs_ = now + random(1800, 3200);
    return;
  }

  if (mood_ == EyeMood::SAD) {
    targetGazeX_ = static_cast<float>(random(-25, 26)) / 100.0f;
    targetGazeY_ = static_cast<float>(random(30, 65)) / 100.0f;
    nextAutoGazeMs_ = now + random(2000, 3800);
    return;
  }

  if (mood_ == EyeMood::ANGRY) {
    // Keep angry glare locked forward with subtle intense horizontal shifts (never wander into idle)
    targetGazeX_ = (targetGazeX_ > 0.0f) ? -0.22f : 0.22f;
    targetGazeY_ = 0.12f;
    nextAutoGazeMs_ = now + 900;
    return;
  }

  // Natural saccade pattern: frequently return near center, interspersed with left/right/up/down glances.
  int roll = random(100);
  if (roll < 35) {
    targetGazeX_ = static_cast<float>(random(-18, 19)) / 100.0f;
    targetGazeY_ = static_cast<float>(random(-15, 16)) / 100.0f;
  } else if (roll < 70) {
    // Horizontal scan (left / right)
    targetGazeX_ = (random(2) ? 1.0f : -1.0f) * (static_cast<float>(random(45, 96)) / 100.0f);
    targetGazeY_ = static_cast<float>(random(-30, 31)) / 100.0f;
  } else {
    // Vertical / diagonal glance (up / down)
    targetGazeX_ = static_cast<float>(random(-70, 71)) / 100.0f;
    targetGazeY_ = (random(2) ? 1.0f : -1.0f) * (static_cast<float>(random(45, 92)) / 100.0f);
  }

  nextAutoGazeMs_ = now + random(1100, 3000);
}

void RobotEyes::stepAnimation(float dtSec) {
  const MoodProfile& target = MOOD_PROFILES[static_cast<size_t>(mood_)];

  constexpr float kMorphRate = 8.0f;
  curWidth_       = smoothToward(curWidth_,       target.width,       kMorphRate, dtSec);
  curHeight_      = smoothToward(curHeight_,      target.height,      kMorphRate, dtSec);
  curPupilRadius_ = smoothToward(curPupilRadius_, target.pupilRadius, kMorphRate, dtSec);
  curTopLid_      = smoothToward(curTopLid_,      target.topLid,      kMorphRate, dtSec);
  curBotLid_      = smoothToward(curBotLid_,      target.botLid,      kMorphRate, dtSec);
  curAngry_       = smoothToward(curAngry_,       target.angry,       kMorphRate, dtSec);
  curHappy_       = smoothToward(curHappy_,       target.happy,       kMorphRate, dtSec);
  curColorR_      = smoothToward(curColorR_,      target.r,           kMorphRate, dtSec);
  curColorG_      = smoothToward(curColorG_,      target.g,           kMorphRate, dtSec);
  curColorB_      = smoothToward(curColorB_,      target.b,           kMorphRate, dtSec);

  // Pupil leads the eye sclera slightly faster for lifelike visual tracking.
  const float gazeSpeed  = (mood_ == EyeMood::SLEEPY) ? 5.0f : 11.0f;
  const float pupilSpeed = (mood_ == EyeMood::SLEEPY) ? 7.5f : 16.0f;
  curGazeX_  = smoothToward(curGazeX_,  targetGazeX_, gazeSpeed,  dtSec);
  curGazeY_  = smoothToward(curGazeY_,  targetGazeY_, gazeSpeed,  dtSec);
  curPupilX_ = smoothToward(curPupilX_, targetGazeX_, pupilSpeed, dtSec);
  curPupilY_ = smoothToward(curPupilY_, targetGazeY_, pupilSpeed, dtSec);
}

RobotEyes::EyeRenderParams RobotEyes::buildEyeParams() const {
  EyeRenderParams p{};
  p.width  = static_cast<int16_t>(lroundf(curWidth_));
  p.height = static_cast<int16_t>(lroundf(curHeight_));
  p.pupilRadius = static_cast<int16_t>(lroundf(curPupilRadius_));

  // Keep shifted sclera cleanly inside the 104x144 canvas.
  const float maxScleraShiftX = clampf((EYE_BOX_W - curWidth_) * 0.42f, 3.0f, 8.0f);
  const float maxScleraShiftY = clampf((EYE_BOX_H - curHeight_) * 0.38f, 4.0f, 11.0f);
  p.eyeOffsetX = static_cast<int16_t>(lroundf(curGazeX_ * maxScleraShiftX));
  p.eyeOffsetY = static_cast<int16_t>(lroundf(curGazeY_ * maxScleraShiftY));

  const float maxPupilShiftX = clampf(curWidth_ * 0.21f, 8.0f, 18.0f);
  const float maxPupilShiftY = clampf(curHeight_ * 0.19f, 8.0f, 18.0f);
  p.pupilOffsetX = static_cast<int16_t>(lroundf(curPupilX_ * maxPupilShiftX));
  p.pupilOffsetY = static_cast<int16_t>(lroundf(curPupilY_ * maxPupilShiftY));

  // Combine mood lids with blink occlusion (top drops ~70%, bottom rises ~30% during blink).
  float topTotal = clampf(curTopLid_ + blinkAmount_ * (0.72f - curTopLid_ * 0.5f), 0.0f, 1.0f);
  float botTotal = clampf(curBotLid_ + blinkAmount_ * (0.30f - curBotLid_ * 0.3f), 0.0f, 1.0f);
  if (topTotal + botTotal > 0.94f) {
    p.closedLine = true;
  } else {
    p.closedLine = false;
  }

  p.topMaskPx  = static_cast<int16_t>(lroundf(topTotal * curHeight_));
  p.botMaskPx  = static_cast<int16_t>(lroundf(botTotal * curHeight_));
  p.browDropPx = static_cast<int16_t>(lroundf(curAngry_ * curHeight_ * 0.28f));
  p.happyCutPx = static_cast<int16_t>(lroundf(curHappy_ * curHeight_ * 0.34f));
  p.scleraColor = rgbTo565(curColorR_, curColorG_, curColorB_);
  return p;
}

void RobotEyes::renderEyeToScreen(int16_t boxX, int16_t boxY, const EyeRenderParams& p, bool isLeftEye) {
  eyeCanvas_->fillScreen(COLOR_BG);

  const int16_t eyeCenterX = (EYE_BOX_W / 2) + p.eyeOffsetX;
  const int16_t eyeCenterY = (EYE_BOX_H / 2) + p.eyeOffsetY;
  const int16_t eyeLeft    = eyeCenterX - (p.width / 2);
  const int16_t eyeTop     = eyeCenterY - (p.height / 2);
  const int16_t eyeRight   = eyeLeft + p.width;
  const int16_t eyeBottom  = eyeTop + p.height;

  if (p.closedLine) {
    // Sleek closed-eyelid bar aligned at the meeting point of upper and lower lids.
    int16_t lidY = eyeTop + static_cast<int16_t>(p.height * 0.62f);
    eyeCanvas_->fillRoundRect(eyeLeft + 2, lidY - 3, p.width - 4, 6, 3, p.scleraColor);
  } else {
    const int16_t cornerR = min<int16_t>(24, min(p.width, p.height) / 3);
    eyeCanvas_->fillRoundRect(eyeLeft, eyeTop, p.width, p.height, cornerR, p.scleraColor);

    // Draw pupil + catchlight before eyelid/brow masks so eyelids naturally clip the pupil.
    const int16_t pupilX = eyeCenterX + p.pupilOffsetX;
    const int16_t pupilY = eyeCenterY + p.pupilOffsetY;
    eyeCanvas_->fillCircle(pupilX, pupilY, p.pupilRadius, COLOR_PUPIL);

    if (p.pupilRadius >= 10) {
      int16_t hiR = max<int16_t>(3, p.pupilRadius / 3);
      eyeCanvas_->fillCircle(pupilX + (p.pupilRadius / 3), pupilY - (p.pupilRadius / 3), hiR, COLOR_SPECULAR);
      eyeCanvas_->fillCircle(pupilX - (p.pupilRadius / 3), pupilY + (p.pupilRadius / 3), 2, COLOR_SPECULAR);
    }

    // Upper and lower eyelid masks
    if (p.topMaskPx > 0) {
      int16_t maskBottom = min<int16_t>(EYE_BOX_H, eyeTop + p.topMaskPx);
      if (maskBottom > 0) {
        eyeCanvas_->fillRect(0, 0, EYE_BOX_W, maskBottom, COLOR_BG);
      }
    }
    if (p.botMaskPx > 0) {
      int16_t maskTop = max<int16_t>(0, eyeBottom - p.botMaskPx);
      if (maskTop < EYE_BOX_H) {
        eyeCanvas_->fillRect(0, maskTop, EYE_BOX_W, EYE_BOX_H - maskTop, COLOR_BG);
      }
    }

    // Joyful upward cheek arch for HAPPY mood
    if (p.happyCutPx > 2) {
      int16_t cheekR = static_cast<int16_t>(p.width * 0.78f);
      int16_t cheekY = eyeBottom + cheekR - p.happyCutPx;
      eyeCanvas_->fillCircle(eyeCenterX, cheekY, cheekR, COLOR_BG);
    }

    // Inward slanted brow cut for ANGRY (> 0: \ /) or outward drooping cut for SAD (< 0: / \)
    if (p.browDropPx > 2) {
      int16_t cutBaseY = max<int16_t>(0, eyeTop + p.topMaskPx);
      int16_t innerX   = isLeftEye ? (eyeRight + 2) : (eyeLeft - 2);
      int16_t outerX   = isLeftEye ? (eyeLeft - 2)  : (eyeRight + 2);
      eyeCanvas_->fillTriangle(outerX, cutBaseY, innerX, cutBaseY, innerX, cutBaseY + p.browDropPx, COLOR_BG);
    } else if (p.browDropPx < -2) {
      int16_t cutBaseY = max<int16_t>(0, eyeTop + p.topMaskPx);
      int16_t innerX   = isLeftEye ? (eyeRight + 2) : (eyeLeft - 2);
      int16_t outerX   = isLeftEye ? (eyeLeft - 2)  : (eyeRight + 2);
      eyeCanvas_->fillTriangle(innerX, cutBaseY, outerX, cutBaseY, outerX, cutBaseY - p.browDropPx, COLOR_BG);
    }
  }

  tft_.drawRGBBitmap(boxX, boxY, eyeCanvas_->getBuffer(), EYE_BOX_W, EYE_BOX_H);
}

uint16_t RobotEyes::rgbTo565(float r, float g, float b) {
  uint8_t r8 = static_cast<uint8_t>(clampf(r, 0.0f, 255.0f));
  uint8_t g8 = static_cast<uint8_t>(clampf(g, 0.0f, 255.0f));
  uint8_t b8 = static_cast<uint8_t>(clampf(b, 0.0f, 255.0f));
  return ((r8 & 0xF8) << 8) | ((g8 & 0xFC) << 3) | (b8 >> 3);
}
