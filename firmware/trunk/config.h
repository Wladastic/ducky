// Pins and joint table of the trunk board (ESP32-S3 DevKit N16R8). Pins since 19.11. evening: all on the DevKit's
// 3V3/5V header row, in the order of the perfboard plan (hardware/wiring/route_board.py), so every trace runs straight. Joint order, channels, travel and HOME
// angles match Duck Menu's CALIB_JOINTS (duck-menu/src/shared/contracts.ts).
#pragma once
#include <stdint.h>

// I2C: PCA9685 (0x40), MPU-6050 (0x68), later VL53L0X (0x29, XSHUT re-addressing)
static const int PIN_SDA = 5, PIN_SCL = 6;
// MAX98357A amp and INMP441 mic: on the head board since 25.11. (cam/audio.h); GPIO 7, 9, 10, 11, 15, 16 here are free
// battery: 2S pack over 94k (2 x 47k) / 20k (2 x 10k) to an ADC1 pin (soldered 29.11.; 8.4 V -> 1.47 V)
static const int PIN_BATTERY = 8;  // ADC1_CH7
static const float BATTERY_DIVIDER = (94.0f + 20.0f) / 20.0f;
// UART link to the head board (ESP32-S3-CAM): cross TX <-> RX, common GND
static const int PIN_HEAD_TX = 17, PIN_HEAD_RX = 18;

static const uint8_t PCA_ADDR = 0x40, MPU_ADDR = 0x68;

// VL53L0X distance sensors (Pololu VL53L0X library). One sensor: XSHUT -1 (tied high), default address 0x29.
// More of them: give each an XSHUT pin; at boot they are woken one by one and get 0x30, 0x31, ...
struct TofCfg { const char *name; int xshut; };
static const TofCfg TOFS[] = {{"face", -1}};  // later e.g. {"face", 10}, {"chest", 11}, {"back", 12}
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

// angle -> pulse: 1500 us at 0 deg, 11.1 us per degree (MF90, as in the servo test), plus per-joint trim
static const float US_CENTRE = 1500.0f, US_PER_DEG = 1000.0f / 90.0f;
