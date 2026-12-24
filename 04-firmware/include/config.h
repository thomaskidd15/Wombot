// Wombot face board v1: which chip pin does what. Matches the circuit board, so don't change these.
#pragma once
#include <Arduino.h>
#define PIN_VSENSE 4          // battery through 100k/33k
#define PIN_SPK_DIN 5
#define PIN_SPK_BCLK 6
#define PIN_SPK_LRC 7
#define PIN_SERVO_EN 15       // high = 6 V to the servos
#define PIN_SERVO_DIR 16      // low = talk, high = listen
#define PIN_SERVO_TX 17
#define PIN_SERVO_RX 18
#define PIN_EYE_L 8           // eyes light when the pin is LOW
#define PIN_EYE_R 41
#define PIN_EYE_BLUE 42
#define PIN_MIC_CLK 43
#define PIN_MIC_DATA 44
#define PIN_IMU_SDA 2
#define PIN_IMU_SCL 1
#define PIN_BUTTON 0
#define CAM_XCLK 21
#define CAM_SDA 40
#define CAM_SCL 39
#define CAM_VSYNC 38
#define CAM_HREF 48
#define CAM_PCLK 12
#define CAM_D2 10
#define CAM_D3 46
#define CAM_D4 3
#define CAM_D5 9
#define CAM_D6 11
#define CAM_D7 13
#define CAM_D8 14
#define CAM_D9 47

#define NJ 12                 // joints: left yaw, roll, pitch, knee, ankle, shoulder, then right, the same
static const uint8_t SERVO_ID[NJ] = {1, 2, 3, 4, 5, 11, 6, 7, 8, 9, 10, 12};
static const char* const JOINT_NAME[NJ] = {"Left turn", "Left tilt", "Left hip", "Left knee", "Left ankle", "Left arm",
                                           "Right turn", "Right tilt", "Right hip", "Right knee", "Right ankle", "Right arm"};
// The angle at which each servo sits in the middle of its travel when it is built (degrees)
static const float SERVO_MID[NJ] = {0, 0, 0, 0, 0, 30, 0, 0, 0, 0, 0, 30};

// Battery, 2 cells. Below LOW he sits down and lets go; below EMPTY nothing runs until it is charged.
#define BATT_WARN 7.0f
#define BATT_LOW 6.6f
#define BATT_EMPTY 6.3f
#define SERVO_HOT 50          // Celsius: he sits down to cool off. The printed parts soften not far above this, so don't raise it
#define SERVO_VERY_HOT 55     // motors let go
