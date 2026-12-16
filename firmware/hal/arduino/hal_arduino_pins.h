/*
 * Arduino Uno + L293D motor shield (DK Electronics / Adafruit Motor Shield v1
 * clone: two L293D bridges and one 74HC595).
 *
 * The shield owns these digital pins. Do not use them for the sonar or servo:
 *   D11 M1 PWM, D3 M2 PWM, D6 M3 PWM, D5 M4 PWM,
 *   D12 latch, D4 clock, D8 data, D7 output-enable of the 74HC595,
 *   D10 SER1, D9 SER2.
 * Servo.h uses Timer1, so PWM on D9 and D10 is unavailable. M1 and M2 use
 * Timer2 (D11, D3), so the servo does not steal their PWM.
 */
#ifndef HAL_ARDUINO_PINS_H
#define HAL_ARDUINO_PINS_H

/* 74HC595: direction bits for all four channels. */
#define PIN_MOTOR_LATCH 12
#define PIN_MOTOR_CLK 4
#define PIN_MOTOR_DATA 8
#define PIN_MOTOR_ENABLE 7 /* active low (74HC595 OE) */

/* M1 = left motor, M2 = right motor. PWM is the L293D enable input. */
#define PIN_M1_PWM 11
#define PIN_M2_PWM 3
#define M1_BIT_A 2
#define M1_BIT_B 3
#define M2_BIT_A 1
#define M2_BIT_B 4

/* Flip a wheel in software if its two screws cannot be swapped. */
#define MOTOR_LEFT_INVERT false
#define MOTOR_RIGHT_INVERT false

/* SER1 header. Signal is the pin closest to the top of the shield. */
#define PIN_SERVO 10

/*
 * Analog pads on the right edge of the shield (solder goldpins first).
 * A0 is the lowest pad, A1 is the next one up. Confirm with a continuity
 * check against the A0/A1 pins of the Uno underneath.
 */
#define PIN_SONAR_TRIG 14 /* A0 */
#define PIN_SONAR_ECHO 15 /* A1 */

#endif
