// CHOMPER - Teensy 4.0 motor controller for the Droid Racing Challenge (DRC) 2024.
//
// Copyright 2024 Kushagra Javeri
// SPDX-License-Identifier: Apache-2.0
//
// Receives left/right wheel speeds from the OpenMV camera over UART (Serial1)
// and drives two N20 DC motors through a dual motor driver with servo-style
// PWM (PWMServo, 1000-2000 us). An RC receiver channel is used as a wireless
// enable/kill switch. See README.md for the UART protocol and wiring notes.

#include <Arduino.h>
#include <PWMServo.h>

// ============================================================================
// CONFIGURATION
// ============================================================================

// --- Pins -------------------------------------------------------------------
const int KILL_SWITCH_PIN = 5;   // RC receiver channel (PWM signal in)
const int LEFT_MOTOR_PIN = 6;    // motor driver input for the left wheel
const int RIGHT_MOTOR_PIN = 7;   // motor driver input for the right wheel

// --- Motor wiring -----------------------------------------------------------
// Adapt these to your wiring instead of changing the control code. With the
// robot on a stand, command both wheels forwards and:
//   1. If the left command turns the right wheel, set SWAP_MOTORS = true.
//   2. Then, if a wheel spins backwards, set its *_REVERSED flag to true.
const bool SWAP_MOTORS = false;
const bool LEFT_MOTOR_REVERSED = false;
const bool RIGHT_MOTOR_REVERSED = false;

// --- Motor output -----------------------------------------------------------
const int PWM_MIN_US = 1000;     // pulse width for PWMServo angle 0
const int PWM_MAX_US = 2000;     // pulse width for PWMServo angle 180
const int SERVO_NEUTRAL = 92;    // PWMServo angle that stops the motor
const int SERVO_SPAN = 88;       // angle offset from neutral at full speed (+/-100)
const float MAX_COMMAND = 100;   // speed commands are in -100..100

const float COMMAND_DEADBAND = 5;  // |command| <= this is treated as 0
const float MIN_COMMAND = 20;      // smaller non-zero commands are raised to this
                                   // so the motors overcome static friction
const int SLEW_LIMIT = 75;         // max change in servo angle per update

// --- Kill switch --------------------------------------------------------------
// The robot drives while the RC pulse is this many milliseconds wide (switch
// "on" = 2 ms, "off" = 1 ms). Any other width, including no signal, stops the
// motors.
const uint32_t KILL_SWITCH_RUN_WIDTH_MS = 2;

// --- UART link to the OpenMV ------------------------------------------------
const unsigned long UART_BAUD = 9600;
const char HANDSHAKE_ACK = 'a';  // reply to the camera's boot byte
const char START_CHAR = '1';     // sent each time the kill switch enables driving
const int SPEED_OFFSET = 100;    // each speed arrives as one byte: speed + 100

const bool DEBUG_SERIAL = false; // print received commands on USB serial

// ============================================================================

PWMServo left_motor;
PWMServo right_motor;

float left_val = 0;
float right_val = 0;
bool listening = false;          // true while the kill switch allows driving

volatile uint32_t pwm_start = 0;
volatile uint32_t pwm_width = 0;

void setLeft(float command);
void setRight(float command);
void stop();
void writeMotor(PWMServo &motor, float command);
int commandToAngle(float command);
void pwm_isr();

void setup() {
  Serial1.begin(UART_BAUD);      // OpenMV
  Serial.begin(9600);            // USB debug
  attachInterrupt(KILL_SWITCH_PIN, pwm_isr, CHANGE);
  left_motor.attach(LEFT_MOTOR_PIN, PWM_MIN_US, PWM_MAX_US);
  right_motor.attach(RIGHT_MOTOR_PIN, PWM_MIN_US, PWM_MAX_US);
  delay(500);
  Serial.println("READY");

  // Handshake: wait for the camera's boot byte, then acknowledge it.
  while (!Serial1.available());
  Serial1.read();
  Serial1.print(HANDSHAKE_ACK);
  Serial.println("Established connection!");
}

void loop() {
  // Kill switch off: stop, and drop buffered commands the first time round.
  if (pwm_width != KILL_SWITCH_RUN_WIDTH_MS) {
    stop();
    left_val = 0;
    right_val = 0;
    if (listening) {
      listening = false;
      while (Serial1.available()) {
        Serial1.read();
      }
    }
    return;
  }

  // Kill switch just turned on: tell the camera to start (it resets its PID).
  if (!listening) {
    Serial1.print(START_CHAR);
    listening = true;
  }

  // Commands arrive as two bytes: left, then right.
  if (Serial1.available()) {
    left_val = Serial1.read();
    while (!Serial1.available());
    right_val = Serial1.read();
    left_val -= SPEED_OFFSET;
    right_val -= SPEED_OFFSET;
    if (DEBUG_SERIAL) {
      Serial.print(left_val);
      Serial.print(" ");
      Serial.println(right_val);
    }
  }

  setLeft(left_val);
  setRight(right_val);
}

// ------------------------------ MOTORS ---------------------------------------

void stop() {
  setLeft(0);
  setRight(0);
}

void setLeft(float command) {
  writeMotor(SWAP_MOTORS ? right_motor : left_motor,
             LEFT_MOTOR_REVERSED ? -command : command);
}

void setRight(float command) {
  writeMotor(SWAP_MOTORS ? left_motor : right_motor,
             RIGHT_MOTOR_REVERSED ? -command : command);
}

// Slew-limit the new output against the previous one, then average the two.
// loop() calls this on every pass, so the output reaches a new command within
// a few passes.
void writeMotor(PWMServo &motor, float command) {
  int signal = commandToAngle(command);
  int prev = motor.read();
  if (signal - prev > SLEW_LIMIT) {
    signal = prev + SLEW_LIMIT;
  } else if (prev - signal > SLEW_LIMIT) {
    signal = prev - SLEW_LIMIT;
  }
  signal = (prev + signal) / 2;
  motor.write(signal);
}

// Map a -100..100 speed command to a PWMServo angle, applying the deadband
// and the minimum non-zero command.
int commandToAngle(float command) {
  if (abs(command) <= COMMAND_DEADBAND) {
    command = 0;
  } else if (abs(command) < MIN_COMMAND) {
    command = (command < 0) ? -MIN_COMMAND : MIN_COMMAND;
  }
  return (int)(SERVO_NEUTRAL + (command / MAX_COMMAND) * SERVO_SPAN);
}

// ---------------------------- KILL SWITCH ------------------------------------

// Measures the RC receiver pulse width, in milliseconds, on every edge.
void pwm_isr() {
  if (digitalRead(KILL_SWITCH_PIN) == HIGH) {
    pwm_start = millis();
  } else {
    pwm_width = millis() - pwm_start;
  }
}
