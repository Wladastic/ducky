#pragma once
#include <stdint.h>

static const int PIN_SDA = 5, PIN_SCL = 6;
static const int PIN_BATTERY = 8;
static const float BATTERY_DIVIDER = (94.0f + 20.0f) / 20.0f * (7.90f / 7.70f);
static const float BATTERY_DIODE_V = 0.30f;
static const int PIN_HEAD_TX = 17, PIN_HEAD_RX = 18;

static const uint8_t PCA_ADDR = 0x40, MPU_ADDR = 0x68;

struct TofCfg { const char *name; int xshut; };
static const TofCfg TOFS[] = {{"face", -1}};
static const int NTOFS = sizeof(TOFS) / sizeof(TOFS[0]);

struct Joint {
  const char *name;
  uint8_t channel;
  float min_deg, max_deg, home_deg;
};

static const Joint JOINTS[] = {
    {"neck_pitch", 0, -90, 60, 20},       {"head_pitch", 1, -90, 90, 20},       {"head_yaw", 2, -90, 90, 0},
    {"head_roll", 3, -25, 25, 0},         {"beak", 4, -45, 45, 0},              {"left_hip_yaw", 5, -12.6, 25.8, 0},
    {"left_hip_roll", 6, -22, 22, -5},    {"left_hip_pitch", 7, -90, 90, -22},  {"left_knee", 8, -90, 90, -0.3},
    {"left_ankle", 9, -75, 75, 22},       {"right_hip_yaw", 10, -25.8, 12.6, 0}, {"right_hip_roll", 11, -22, 22, 5},
    {"right_hip_pitch", 12, -90, 90, 22}, {"right_knee", 13, -90, 90, 0.3},     {"right_ankle", 14, -75, 75, -22},
};
static const int NJOINTS = sizeof(JOINTS) / sizeof(JOINTS[0]);

static const float US_CENTRE = 1500.0f, US_PER_DEG = 1000.0f / 90.0f;
