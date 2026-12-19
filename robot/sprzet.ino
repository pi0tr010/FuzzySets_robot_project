/*
 * Sprzet: shield L293D, serwo SG90, sonar HC-SR04, log na Serial.
 * Piny i stale sa w robot.ino.
 */

static Servo servo;
static uint8_t latch_state;

/* Format zostaje we flashu (PSTR), zeby nie zajmowac 2 KB RAM. */
static void log_line(const char *fmt_P, ...)
{
    char buf[64];
    va_list ap;

    va_start(ap, fmt_P);
    vsnprintf_P(buf, sizeof buf, fmt_P, ap);
    va_end(ap);
    Serial.println(buf);
}

static void latch_write(void)
{
    /* Ta sama kolejnosc bitow co w Adafruit Motor Shield v1: najpierw bit 7. */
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

/* left/right: -255..255, + = do przodu. */
static void motors(int16_t left, int16_t right)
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

static void servo_write(uint8_t angle_deg)
{
    servo.write(angle_deg > 180 ? 180 : angle_deg);
}

/* Zwraca dlugosc echa w us. 0 = brak echa (timeout). */
static uint32_t sonar_echo_us(void)
{
    digitalWrite(PIN_SONAR_TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(PIN_SONAR_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_SONAR_TRIG, LOW);
    return pulseIn(PIN_SONAR_ECHO, HIGH, SONAR_TIMEOUT_US);
}

static void hardware_init(void)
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
