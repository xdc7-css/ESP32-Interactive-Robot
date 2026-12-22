/*
 * Display_Config.h
 *
 * Exact pin and panel configuration for the GMT130-V1.0 1.3" 240x240 IPS TFT (ST7789, CS-less).
 *
 * Adapted from den4ik9591/DeskBuddy (https://github.com/den4ik9591/DeskBuddy),
 * with design inspiration from manujabadrajith/RobotEyesOnTFT
 * (https://github.com/manujabadrajith/RobotEyesOnTFT).
 * Neither upstream repository included an explicit LICENSE file at time of cloning.
 */

#pragma once

#include <Arduino.h>
#include <SPI.h>

// Exact Display GPIO Configuration (do not change)
constexpr int TFT_MOSI_PIN = 23;
constexpr int TFT_SCLK_PIN = 18;
constexpr int TFT_CS_PIN   = -1;
constexpr int TFT_DC_PIN   = 15;
constexpr int TFT_RST_PIN  = 17;
constexpr int TFT_BL_PIN   = -1;

constexpr uint16_t SCREEN_W = 240;
constexpr uint16_t SCREEN_H = 240;

// CS-less ST7789 modules (GMT130-V1.0) require SPI_MODE3 so clock phase stays synced without CS.
constexpr uint8_t  TFT_SPI_MODE    = SPI_MODE3;
constexpr uint32_t TFT_SPI_FREQ_HZ = 40000000UL; // Lower to 20000000UL if breadboard wires are noisy.
constexpr uint8_t  TFT_ROTATION    = 0;          // 0..3 depending on physical display orientation.
