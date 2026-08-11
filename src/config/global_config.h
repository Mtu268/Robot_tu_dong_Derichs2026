#pragma once
#include <Arduino.h>

// UART Serial2 connection to Arduino Mega
#define MEGA_RX_PIN        16
#define MEGA_TX_PIN        17
#define MEGA_BAUDRATE      115200

// I2C Bus 0 (LCD 20x4 & TCA9548A Multiplexer)
#define I2C0_SDA_PIN       21
#define I2C0_SCL_PIN       22

// I2C Bus 1 (MPU9250 IMU & PCF8574 Expanders)
#define I2C1_SDA_PIN       32
#define I2C1_SCL_PIN       33

// Rotary Encoder Pins
#define ROTARY_ENC_A_PIN   18
#define ROTARY_ENC_B_PIN   19
#define ROTARY_ENC_BTN_PIN 23

// I2C Addresses
#define TCA_I2C_ADDR       0x70
#define LCD_I2C_ADDR       0x27
#define PCF1_I2C_ADDR      0x20 
#define PCF2_I2C_ADDR      0x21 
#define MPU9250_I2C_ADDR   0x68

// TCA9548A Channel Assignments for VL53L0X Laser ToF
#define TCA_CH_VL53_F      6
#define TCA_CH_VL53_B      5
#define TCA_CH_VL53_L      4
#define TCA_CH_VL53_R      3