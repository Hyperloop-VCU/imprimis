// Main configuration file for the ESP32 firmware.
// Contains definitions and constants for board A and board B.

#ifndef CONFIG_H
#define CONFIG_H
#include "driver/pcnt.h"
#include "hal/pcnt_hal.h"


// MAC addresses and security for ESP NOW
const uint8_t A_MAC[] = {0x14, 0x2b, 0x2f, 0xdb, 0xcb, 0x9c};
const uint8_t B_MAC[] = {0x80, 0xf3, 0xda, 0x62, 0xfa, 0xa8};
// 1C:C3:AB:F5:A8:70
const char PMK[] = "testtesttesttest";
const char LMK[] = "testtesttesttest";

// data packets
struct AtoBPacket
{
  bool ignorePacket;           // If this is true, board B will pretend like it didn't receive the message. Used for probing connection status.

  float setLeftAngvel;         // Angular velocity setpoint for the left PID controller, or open-loop effort if openLoop=true
  float setRightAngvel;        // Angular velocity setpoint for the right PID controller, or open-loop effort if openLoop=true

  bool reset;                  // If board A sets this to true, B will reset the motor controllers and encoder counts
  int gainChange;              // 1 to set the left controller's gains to newKp, newKi, newKd. 2 to set the right controller's gains, 0 to not change any of them
  float newKp;                 // Proportional gain of PID controller
  float newKi;                 // Integral gain of PID controller
  float newKd;                 // Derivative gain of PID controller

  bool openLoop;               // If true, board B will treat the setLeftAngvel and setRightAngvel as open-loop efforts instead of closed-loop setpoints (1.0 for max forward effort, 0.0 for no effort, -1.0 for max reverse effort)
};

struct BtoAPacket
{
  float currLeftAngvel;
  float currRightAngvel;

  int16_t leftCount;
  int16_t rightCount;
};


// BOARD A //
#define GREEN_LIGHT 25
#define YELLOW_LIGHT 26
#define RX_RC_IBUS 27 // RX on this board
#define TX_RC_IBUS 15 // TX on this board (unused)
#define RX_F9R 16 // RX on this board (unused)
#define TX_F9R 17 // TX on this board

#define YELLOW_SWITCH_PERIOD_MS 1000

#define SERIAL_BAUD_RATE_A 921600
#define F9R_BAUD_RATE_A 38400

#define ANGVEL_SETPOINT 's'
#define RESET_ENCODERS 'r'
#define SET_PID 'e'

#define SERIAL_BUFFER_SIZE 30
#define MANUAL_CONTROL_PERIOD_MS 30 // for some reason, latency gets WORSE as you lower this. I have no idea why, maybe it's sending faster than board B can process it...?
#define WHEEL_TICK_SEND_PERIOD_MS 100 // f9r expects 10 Hz, don't change this


// BOARD B //
#define LA 25
#define LB 34
#define RA 35
#define RB 18
#define LV 13 // goes to "lv" on level shifter, 3.3V reference

#define SERIAL_BAUD_RATE_B 9600   // B to the motors
#define DEBUG_BAUD_RATE_B 115200  // B to the (usually not connected) PC

#define PID_UPDATE_PERIOD_MS 5 // PID loop rate - changing this requires changing the PID gains
#define TIMEOUT_MS 300 // If B doesn't receive data for this long, stop the robot

#define LEFT_COUNTS_PER_REV 18575 // Encoder counts per wheel revolution for each wheel
#define RIGHT_COUNTS_PER_REV 18575

#define LEFT_ENCODER_PCNT PCNT_UNIT_0
#define RIGHT_ENCODER_PCNT PCNT_UNIT_1
#define PCNT_FILTER_VALUE 0

#endif