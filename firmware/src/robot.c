/*
 * Right-hand wall follower for a maze with 40 cm corridors.
 *
 * Driving: the head looks ahead and to the right (30 deg) in turn. The
 * fuzzy controller (fuzzy.c) gets the right wall distance and how fast it
 * changes and splits the PWM between the wheels.
 *
 * Right-hand rule:
 *   right wall ends -> creep along the opening until the axle is in its
 *                      middle, turn right
 *   wall ahead      -> creep up to it, then right if open, else left if
 *                      open, else turn back (dead end)
 * After every turn both sides are checked at 90 deg; a side closer than
 * 10 cm makes the robot step about 5 cm away from it.
 *
 * Geometry: the drive axle is 20 cm behind the nose, so the front corners
 * swing 22 cm round it. A 90 deg pivot needs 44 cm and only fits when the
 * axle stands inside the side corridor it turns into: that is why the
 * robot pivots with the sonar TURN_AT_CM off the wall ahead, and why the
 * dead end turn is split in three moves.
 */
#include "hal.h"
#include "robot.h"
#include "robot_config.h"
#include "fuzzy.h"

#define DRIVE_PWM 90   /* slower stalls these motors */
#define TURN_PWM 100  /* floor test: 180 deg came out right with the kick */
#define REVERSE_PWM 80
#define STEER_PWM 40   /* wheel split at full fuzzy steering: 50 / 130 */
/* Pivots and reversing start with a short full power push: the tyres drag on
 * the floor and at TURN_PWM alone the robot barely moves. */
#define KICK_PWM 255
#define KICK_MS 80
/* Floor test: a timed 90 deg pivot turned about 42 deg, the wheels slip. */
#define TURN_SLIP 2.15f

#define HEAD_RIGHT 30  /* servo angle that follows the right wall */
#define HEAD_AHEAD 90
#define SIDE_RIGHT 0
#define SIDE_LEFT 180

#define FOLLOW_CM 21   /* right reading with the body in the middle of the corridor */
#define OPEN_CM 40     /* side reading (90 deg) over this: no wall on that side */
/* The same for the right wall look: 21 in the middle, still under 40 when the
 * robot is 15 deg off, an opening reads 60 and more. */
#define RIGHT_OPEN_CM 50
#define SLOW_CM 25     /* wall ahead closer than this: creep up for a turn */
#define TURN_AT_CM 7   /* sonar to the wall ahead when pivoting: axle 26 cm off it */
#define SIDE_MIN_CM 18 /* side reading under this: the body is closer than 10 cm */
/* Into a right opening: sonar past the corner (looking at 90 deg) until the
 * axle is in the middle of the opening, in steps of STEP_CM. */
#define INTO_OPENING_CM 36
#define STEP_CM 3
#define MAX_STEPS 20   /* the corner never showed up: a false reading, go on */
#define NO_ECHO_CM 200

static uint8_t servo_pos = SERVO_CENTER_DEG;
static uint32_t last_ping_ms;
static uint8_t look_right;  /* next reading: 0 = ahead, 1 = right wall */
static uint8_t right_open;  /* the last right reading found no wall */
static float ahead_cm = NO_ECHO_CM;
static float prev_right_cm; /* 0 = none since the last maneuver */
static uint32_t prev_right_ms;
static float steer;         /* -1..1, + = left */

static void servo_to(uint8_t deg)
{
    uint8_t diff = deg > servo_pos ? (uint8_t)(deg - servo_pos) : (uint8_t)(servo_pos - deg);

    hal_servo_write(deg);
    hal_delay_ms((uint32_t)diff * 1000u / SERVO_DEG_PER_S + SERVO_SETTLE_MS);
    servo_pos = deg;
}

static float ping_cm(void)
{
    uint32_t since = hal_millis() - last_ping_ms;
    uint32_t us;

    if (since < SONAR_MIN_CYCLE_MS)
        hal_delay_ms(SONAR_MIN_CYCLE_MS - since);
    last_ping_ms = hal_millis();
    us = hal_sonar_echo_us();
    if (us == 0 || us / HAL_SONAR_US_PER_CM > NO_ECHO_CM)
        return NO_ECHO_CM;
    return (float)us / HAL_SONAR_US_PER_CM;
}

static float look(uint8_t deg)
{
    servo_to(deg);
    return ping_cm();
}

/* Two shots, the nearer wins: one false far echo must not hide a wall. */
static float look_twice(uint8_t deg)
{
    float a = look(deg);
    float b = ping_cm();

    return a < b ? a : b;
}

static float cm_per_s(int16_t pwm)
{
    return ROBOT_MOTOR_RPM_FULL_PWM / 60.0f * 3.14159f * ROBOT_WHEEL_DIAMETER_MM / 10.0f
           * pwm / 255.0f;
}

static void stop(void)
{
    hal_motors(0, 0);
    hal_delay_ms(100);
    steer = 0.0f;
    prev_right_cm = 0.0f;
    right_open = 0;
    look_right = 0;
}

/* Straight ahead for cm, head forward. Returns 1 when it stopped early at
 * TURN_AT_CM from a wall. */
static uint8_t drive_cm(uint16_t cm)
{
    uint32_t start, ms = (uint32_t)(cm / cm_per_s(DRIVE_PWM) * 1000.0f);
    uint8_t wall = 0;

    servo_to(HEAD_AHEAD);
    start = hal_millis();
    hal_motors(DRIVE_PWM, DRIVE_PWM);
    while (!wall && hal_millis() - start < ms)
        wall = ping_cm() < TURN_AT_CM;
    stop();
    return wall;
}

/* Wheels at left / right PWM (same size) for ms, the first KICK_MS at full
 * power. The rest is shortened by what the push already covered, so the
 * distance or angle stays the same as without it. */
static void run_ms(int16_t left, int16_t right, uint32_t ms)
{
    uint32_t pwm = (uint32_t)(left < 0 ? -left : left);
    uint32_t kick = ms < KICK_MS ? ms : KICK_MS;
    uint32_t done = kick * KICK_PWM / pwm;

    hal_motors(left < 0 ? -KICK_PWM : KICK_PWM, right < 0 ? -KICK_PWM : KICK_PWM);
    hal_delay_ms(kick);
    if (ms > done) {
        hal_motors(left, right);
        hal_delay_ms(ms - done);
    }
    stop();
}

/* Straight back, timed: nothing watches the rear, so keep it short. */
static void back_cm(uint16_t cm)
{
    run_ms(-REVERSE_PWM, -REVERSE_PWM, (uint32_t)(cm / cm_per_s(REVERSE_PWM) * 1000.0f));
}

/* Pivot in place, deg > 0 = left. Timed: there are no encoders. */
static void pivot(int16_t deg)
{
    float deg_per_s = 2.0f * cm_per_s(TURN_PWM) / (ROBOT_TRACK_MM / 10.0f) * 57.2958f;
    int16_t mag = deg < 0 ? (int16_t)-deg : deg;
    uint32_t ms = (uint32_t)(mag / deg_per_s * TURN_SLIP * 1000.0f);

    if (deg > 0)
        run_ms(-TURN_PWM, TURN_PWM, ms);
    else
        run_ms(TURN_PWM, -TURN_PWM, ms);
}

/* A side wall closer than 10 cm: step about 5 cm away from it, heading kept
 * (a crooked robot next to an opening has no wall to steer back on). */
static void check_sides(void)
{
    float right = look_twice(SIDE_RIGHT);
    float left = look_twice(SIDE_LEFT);
    float far = right > left ? right : left;
    int8_t away;

    if (right >= SIDE_MIN_CM && left >= SIDE_MIN_CM)
        return;
    hal_log("too close: right %d left %d", (int)right, (int)left);
    if (far < SIDE_MIN_CM + 5)
        return; /* no room on the other side either: stay in the middle */
    away = right < left ? 1 : -1;
    back_cm(5);
    pivot((int16_t)(20 * away));
    drive_cm(15);
    pivot((int16_t)(-20 * away));
}

static void turn(int16_t deg)
{
    hal_log("turn %d", deg);
    pivot(deg);
    check_sides();
}

/* Dead end: half a turn does not fit at once. Turn a little toward the
   roomier side (dir 1 = left, -1 = right), back up to move the axle away
   from that wall, then turn the rest. */
static void turn_back(int8_t dir)
{
    hal_log("dead end, turn back %d", dir);
    pivot((int16_t)(35 * dir));
    back_cm(8);
    turn((int16_t)(145 * dir));
}

static void wall_ahead(void)
{
    float right, left;

    stop();
    drive_cm(SLOW_CM);
    if (look_twice(HEAD_AHEAD) < TURN_AT_CM - 3)
        back_cm(3);
    right = look_twice(SIDE_RIGHT);
    if (right > OPEN_CM) {
        turn(-90);
        return;
    }
    left = look_twice(SIDE_LEFT);
    if (left > OPEN_CM)
        turn(90);
    else
        turn_back(left >= right ? 1 : -1);
}

/* Creep along the opening in short steps, looking straight right. The sonar
 * rides 18 cm ahead of the axle, so when the wall comes back on the right the
 * axle is in the middle of the opening. With no wall coming back, stop
 * INTO_OPENING_CM after the sonar passed the corner. */
static void right_opening(void)
{
    uint8_t step, passed = 0, cm = 0;

    hal_log("right wall ended");
    for (step = 0; step < MAX_STEPS && cm < INTO_OPENING_CM; step++) {
        if (look(SIDE_RIGHT) > OPEN_CM)
            passed = 1;
        else if (passed)
            break;
        if (drive_cm(STEP_CM))
            break;
        if (passed)
            cm += STEP_CM;
    }
    if (passed)
        turn(-90);
}

/* Fuzzy steering on the right wall reading. */
static void follow(float right)
{
    uint32_t now = hal_millis();
    float derr = 0.0f;
    FuzzyOut out;

    if (prev_right_cm > 0.0f) {
        float moved = cm_per_s(DRIVE_PWM) * (float)(now - prev_right_ms) / 1000.0f;

        if (moved > 1.0f)
            derr = (right - prev_right_cm) * 10.0f / moved; /* cm per 10 cm driven */
    }
    prev_right_cm = right;
    prev_right_ms = now;
    fuzzy_control(right - FOLLOW_CM, derr, ahead_cm, &out);
    steer = out.steer;
}

void robot_setup(void)
{
    hal_motors(0, 0);
    servo_to(HEAD_AHEAD);
    hal_delay_ms(500);
#if defined(CTRL_crisp)
    hal_log("right wall follower, controller: crisp rules");
#elif defined(CTRL_t1)
    hal_log("right wall follower, controller: type-1 Sugeno");
#else
    hal_log("right wall follower, controller: interval type-2 Sugeno");
#endif
}

void robot_loop(void)
{
    int16_t split;

    if (!look_right) {
        ahead_cm = look(HEAD_AHEAD);
        if (ahead_cm < SLOW_CM) {
            wall_ahead();
            return;
        }
    } else {
        float right = look(HEAD_RIGHT);

        if (right > RIGHT_OPEN_CM) {
            /* Two open readings in a row: one miss is often just cardboard. */
            if (right_open) {
                right_opening();
                return;
            }
            right_open = 1;
            steer = 0.0f;
            prev_right_cm = 0.0f;
        } else {
            right_open = 0;
            follow(right);
        }
    }
    look_right = (uint8_t)!look_right;
    split = (int16_t)(steer * STEER_PWM);
    hal_motors((int16_t)(DRIVE_PWM - split), (int16_t)(DRIVE_PWM + split));
}
