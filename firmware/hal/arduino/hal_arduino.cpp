/*
 * HAL for the real robot: Arduino Uno + L293D motor shield + SG90 + HC-SR04.
 * Pins are in hal_arduino_pins.h.
 */
#include <Arduino.h>
#include <Servo.h>
#include <stdarg.h>
#include <stdio.h>

#include "hal.h"
#include "hal_arduino_pins.h"

/* Echo pulse for ~650 cm; longer means no echo (sensor reports ~38 ms). */
#define SONAR_TIMEOUT_US 38000UL

static Servo servo;
static uint8_t latch_state;

static void latch_write(void)
{
    /* Same bit order as the Adafruit Motor Shield v1: bit 7 shifts out first. */
    digitalWrite(PIN_MOTOR_LATCH, LOW);
    shiftOut(PIN_MOTOR_DATA, PIN_MOTOR_CLK, MSBFIRST, latch_state);
    digitalWrite(PIN_MOTOR_LATCH, HIGH);
}

static void motor_bits(uint8_t bit_a, uint8_t bit_b, int16_t v)
{
    latch_state &= (uint8_t)~((1u << bit_a) | (1u << bit_b));
    if (v > 0)
        latch_state |= (uint8_t)(1u << bit_a);
    else if (v < 0)
        latch_state |= (uint8_t)(1u << bit_b);
}

void hal_init(void)
{
    Serial.begin(115200);

    pinMode(PIN_MOTOR_LATCH, OUTPUT);
    pinMode(PIN_MOTOR_CLK, OUTPUT);
    pinMode(PIN_MOTOR_DATA, OUTPUT);
    pinMode(PIN_MOTOR_ENABLE, OUTPUT);
    pinMode(PIN_M1_PWM, OUTPUT);
    pinMode(PIN_M2_PWM, OUTPUT);
    digitalWrite(PIN_MOTOR_ENABLE, LOW);
    latch_state = 0;
    latch_write();
    analogWrite(PIN_M1_PWM, 0);
    analogWrite(PIN_M2_PWM, 0);

    pinMode(PIN_SONAR_TRIG, OUTPUT);
    pinMode(PIN_SONAR_ECHO, INPUT);
    digitalWrite(PIN_SONAR_TRIG, LOW);

    servo.attach(PIN_SERVO);
    servo.write(90);
}

uint32_t hal_millis(void) { return millis(); }
uint32_t hal_micros(void) { return micros(); }
void hal_delay_ms(uint32_t ms) { delay(ms); }

void hal_delay_us(uint32_t us)
{
    /* delayMicroseconds() is only accurate up to 16383 us */
    while (us > 16000UL) {
        delayMicroseconds(16000);
        us -= 16000UL;
    }
    delayMicroseconds((unsigned int)us);
}

void hal_motors(int16_t left, int16_t right)
{
    uint8_t pwm_l;
    uint8_t pwm_r;
    int16_t l = left;
    int16_t r = right;

    if (MOTOR_LEFT_INVERT)
        l = (int16_t)-l;
    if (MOTOR_RIGHT_INVERT)
        r = (int16_t)-r;
    if (l > 255)
        l = 255;
    if (l < -255)
        l = -255;
    if (r > 255)
        r = 255;
    if (r < -255)
        r = -255;

    motor_bits(M1_BIT_A, M1_BIT_B, l);
    motor_bits(M2_BIT_A, M2_BIT_B, r);
    latch_write();

    pwm_l = (uint8_t)(l < 0 ? -l : l);
    pwm_r = (uint8_t)(r < 0 ? -r : r);
    analogWrite(PIN_M1_PWM, pwm_l);
    analogWrite(PIN_M2_PWM, pwm_r);
}

void hal_servo_write(uint8_t angle_deg)
{
    servo.write(angle_deg > 180 ? 180 : angle_deg);
}

uint32_t hal_sonar_echo_us(void)
{
    digitalWrite(PIN_SONAR_TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(PIN_SONAR_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_SONAR_TRIG, LOW);
    return pulseIn(PIN_SONAR_ECHO, HIGH, SONAR_TIMEOUT_US);
}

void hal_log_P(const char *fmt_P, ...)
{
    char buf[64];
    va_list ap;

    va_start(ap, fmt_P);
    vsnprintf_P(buf, sizeof buf, fmt_P, ap);
    va_end(ap);
    Serial.println(buf);
}
