/*
 * Right-hand wall follower that looks around before it turns.
 *
 * Driving: the head watches the right wall, the front and both front
 * corners. The fuzzy controller (fuzzy.c) gets the right wall distance and
 * how fast it changes; its steering output sets the size of a short pivot
 * (both wheels). A tiny PWM difference does not steer this robot.
 *
 * Turning: the robot stops and sweeps the head from right to left. Every
 * echo becomes a point around the rear axle, and a pivot is only made when
 * no point lies in the area the housing sweeps through. If the pivot in
 * place does not fit, it is tried again after a short back up. The wall
 * ahead also shows how crooked the robot stands, so the pivot is 90 deg
 * plus that error and the robot ends square in the new corridor.
 *
 * On each reading:
 *   right wall ended   -> drive to the middle of the opening, turn right if it fits
 *   wall ahead         -> sweep; right if a corridor opens there, else left,
 *                         else right, backing up first if that makes it fit
 *   front corner close -> pivot away from it
 *   right wall         -> fuzzy steering, pivot when the command is big enough
 *   readings frozen while driving -> back off, sweep, square up or turn
 */
#include <math.h>

#include "hal.h"
#include "robot.h"
#include "robot_config.h"
#include "fuzzy.h"

#define DRIVE_PWM 90 /* forward PWM at speed = 1, about 0.17 m/s */
#define TURN_PWM 90  /* in-place pivot: one wheel forward, the other back, same strength */
/* Floor test: a timed 90 deg at PWM 90 turned about 42 deg, so the wheels
   run 90/42 longer. Raise toward 2.3 if a pivot still falls short of 90. */
#define TURN_SLIP 2.15f
/* 0.6 x DRIVE_PWM barely moved the robot forward, so a slower reverse just
   stands still. Short steps keep it gentle on the cardboard instead. */
#define REVERSE_PWM 80

#define DEG2RAD 0.0174533f

/* Housing around the rear axle: x forward, y left, cm. */
#define NOSE_CM (ROBOT_AXLE_FROM_FRONT_MM / 10.0f)
#define TAIL_CM ((ROBOT_BODY_LENGTH_MM - ROBOT_AXLE_FROM_FRONT_MM) / 10.0f)
#define HALF_W_CM (ROBOT_BODY_WIDTH_MM / 20.0f)
#define SERVO_X_CM ((ROBOT_AXLE_FROM_FRONT_MM - ROBOT_SERVO_FROM_FRONT_MM) / 10.0f)
#define SONAR_ARM_CM (ROBOT_SONAR_ARM_MM / 10.0f)
#define SWING_MARGIN_CM 1.5f
/* The HC-SR04 answers with the nearest point anywhere inside its cone. */
#define BEAM_HALF_DEG 7.5f
#define PLAN_RANGE_CM 60 /* farther echoes cannot touch a pivoting body */
#define SIDE_CARRY_CM 35 /* a side wall this close is assumed to run on past the tail */

#define NUDGE_MAX_DEG 22
#define NUDGE_MIN_DEG 8    /* shorter pivots lose most of it to the motor start */
#define DERR_BASE_CM 8.0f  /* derr = change of the R reading per this much travel */
#define DERR_MIN_MS 300
#define SIDE_ROOM_CM 18    /* diagonal echo under this: no nudge toward that side */
#define CORNER_GUARD_CM 15 /* 50/130 deg echo this close is in the path of a front corner */
#define FRONT_STOP_CM 14   /* sonar to wall ahead: axle about 28 cm off it, room to pivot */
#define NOSE_ROOM_CM 7     /* closest creep before a pivot: the corners swing 17.5 cm round the axle */
#define FRONT_WATCH_CM 30  /* closer than this, keep the head forward */
#define FRONT_FREE_CM 30
#define RIGHT_OPEN_CM 40   /* a far reading in a sweep: a corridor opens on the right */
#define OPEN_ABOVE_CM 16   /* R this much over the follow distance while driving: the wall ended */
/* When R first misses, the wall end is 17 to 25 cm ahead of the axle. Drive
   that plus half a corridor, so the axle pivots in the middle of the opening. */
#define WALL_END_AHEAD_CM 21
#define CORRIDOR_CM 40     /* until both side walls have been measured in a sweep */
#define RIGHT_POST_CM 30   /* after the right turn, get the body into the new corridor */
#define OPENING_RETRY_MS 2000
#define MAX_RIGHT_TURNS 3  /* two in a row go round a wall end, four is a circle */
#define NO_ECHO_CM 200

#define STUCK_CHECK_MS 1200
#define STUCK_NEAR_CM 16
#define TOUCH_R_CM 10 /* R reading with about 2 cm of air at the front right corner */
#define ESCAPE_WIGGLE_DEG 25
#define ESCAPE_BACK_CM 6

/* Slower than the SG90 datasheet, so a loaded servo still arrives before the ping. */
#define SCAN_DEG_PER_S 400
#define SCAN_SETTLE_MS 30

enum { R = 0, RD, F, LD, L, NDIR };
/* While driving, 25 deg reads the right wall a little ahead of the body,
   50 and 130 deg watch the front corners. */
static const uint8_t DIR_DEG[NDIR] = {25, 50, 90, 130, 155};
static const uint8_t SCAN[] = {R, RD, R, F, LD, F};
#define SCAN_LEN (sizeof SCAN / sizeof SCAN[0])

/* Look-around before a turn: square to both sides (0 and 180 are on the
   SG90 stops, it squeals but works), 10 deg steps ahead where the angle matters. */
static const uint8_t SWEEP_DEG[] = {0, 15, 30, 45, 60, 70, 80, 90, 100, 110, 120, 135, 150, 165, 180};
#define SWEEP_N (sizeof SWEEP_DEG / sizeof SWEEP_DEG[0])
#define PLAN_STEPS 6
#define ROT_STEPS 13 /* 10 deg pivot steps, up to 120 deg */
#define PART_MIN_DEG 20 /* smallest part of a turn in parts */
#define EXIT_CM 15      /* straight road a turn into an open side must leave */
#define PARTS_MAX 6

static float dist[NDIR];
static float sweep_cm[SWEEP_N];
static uint8_t scan_i;
static uint8_t servo_pos = SERVO_CENTER_DEG;
static uint32_t last_ping_ms;
static FuzzyOut ctrl = {0.0f, 1.0f};
static float stuck_snap[NDIR];
static uint32_t stuck_ms;
static uint8_t still_checks;
static uint8_t right_turns;
static uint32_t right_closed_ms; /* last time the right wall was seen */
static uint32_t opening_ms;      /* last refused right turn */
static float applied_speed;      /* speed last sent to the motors, 0..1 */
static uint8_t rolling;          /* 0 after a stop: confirm the front once, then keep driving */
static float prev_r;             /* R reading derr is measured from, 0 = none yet */
static uint32_t prev_r_ms;
static float derr;
static uint32_t odo_ms;
static uint8_t approaching;   /* driving to the middle of a right opening */
static float approach_cm;     /* still to drive before that right turn */
static float right_end_cm = 99.0f; /* where the right wall ended, axle frame */
static float settle_cm;   /* > 0: just turned right, no new opening until this is driven */
/* Nominal heading off the corridor, + = left: the sum of pivots since the
   robot was last known square. Used when no wall shows the real angle. */
static int16_t yaw_off;
static float corridor_cm = CORRIDOR_CM; /* wall to wall, from the last sweep that saw both */
static float exit_cm; /* > 0: a turn must also leave this much straight road after it */

static int same_cm(float a, float b)
{
    if (a >= NO_ECHO_CM || b >= NO_ECHO_CM)
        return a >= NO_ECHO_CM && b >= NO_ECHO_CM;
    return a - b < 2.0f && b - a < 2.0f;
}

static void servo_move(uint8_t deg)
{
    uint8_t diff = deg > servo_pos ? (uint8_t)(deg - servo_pos) : (uint8_t)(servo_pos - deg);

    if (diff == 0)
        return;
    hal_servo_write(deg);
    hal_delay_ms((uint32_t)diff * 1000u / SCAN_DEG_PER_S + SCAN_SETTLE_MS);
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

static float look(uint8_t dir)
{
    servo_move(DIR_DEG[dir]);
    dist[dir] = ping_cm();
    return dist[dir];
}

/* Two shots. The nearer one wins, so one false "far" echo cannot clear a turn. */
static float look_near(uint8_t dir)
{
    float a = look(dir);
    float b = look(dir);
    float near = a < b ? a : b;

    dist[dir] = near;
    return near;
}

/* Starts from the side the head is nearer to, so it never swings back empty. */
static void sweep(void)
{
    uint8_t k, i;
    uint8_t from_left = servo_pos > SERVO_CENTER_DEG;

    for (k = 0; k < SWEEP_N; k++) {
        i = from_left ? (uint8_t)(SWEEP_N - 1 - k) : k;
        servo_move(SWEEP_DEG[i]);
        sweep_cm[i] = ping_cm();
    }
    hal_log("sweep R %d %d %d | F %d %d %d | L %d %d %d", (int)sweep_cm[0], (int)sweep_cm[1],
            (int)sweep_cm[2], (int)sweep_cm[6], (int)sweep_cm[7], (int)sweep_cm[8],
            (int)sweep_cm[SWEEP_N - 3], (int)sweep_cm[SWEEP_N - 2], (int)sweep_cm[SWEEP_N - 1]);
    /* An opening on one side reads at least a corridor plus half of one. */
    if (sweep_cm[0] < 40.0f && sweep_cm[SWEEP_N - 1] < 40.0f) {
        float w = sweep_cm[0] + sweep_cm[SWEEP_N - 1] + 2.0f * SONAR_ARM_CM;

        if (w > 28.0f && w < 60.0f)
            corridor_cm = w;
    }
}

/* R reading (25 deg head) with the robot in the middle of the corridor.
   The cone answers from about 17 deg, hence the cos. */
static float follow_cm(void)
{
    float f = (corridor_cm / 2.0f) / 0.95f - SONAR_ARM_CM;

    if (f < 15.0f)
        f = 15.0f;
    if (f > 26.0f)
        f = 26.0f;
    return f;
}

static void forget_motion(void)
{
    rolling = 0;
    prev_r = 0.0f;
    right_closed_ms = hal_millis();
    odo_ms = right_closed_ms;
}

/* deg > 0 = turn left (CCW). No encoders: timed from the calibrated wheel speed. */
static void turn_in_place(int16_t deg)
{
    const float wheel_mm_s = ROBOT_MOTOR_RPM_FULL_PWM / 60.0f * 3.14159f
                             * ROBOT_WHEEL_DIAMETER_MM * TURN_PWM / 255.0f;
    const float deg_per_s = 2.0f * wheel_mm_s / ROBOT_TRACK_MM * 57.2958f;
    uint16_t mag = (uint16_t)(deg < 0 ? -deg : deg);

    if (deg == 0)
        return;
    if (deg > 0)
        hal_motors(-TURN_PWM, TURN_PWM);
    else
        hal_motors(TURN_PWM, -TURN_PWM);
    hal_delay_ms((uint32_t)(mag / deg_per_s * 1000.0f * TURN_SLIP));
    hal_motors(0, 0);
    hal_delay_ms(50);
    forget_motion();
}

/* Two shots straight ahead. Only a real close echo blocks the start.
   No echo is not a wall: cardboard often returns nothing, and treating
   that as "stop" left the robot turning in place. */
static int front_confirmed_clear(float stop_cm)
{
    float a = look(F);
    float b = look(F);
    float near = a < b ? a : b;

    dist[F] = near;
    return near >= stop_cm;
}

static float drive_cm_per_s(float speed)
{
    return ROBOT_MOTOR_RPM_FULL_PWM / 60.0f * 3.14159f * ROBOT_WHEEL_DIAMETER_MM / 10.0f
           * DRIVE_PWM * speed / 255.0f;
}

/* Creep straight for about cm before a pivot. It may go closer than
   FRONT_STOP_CM: the pivot only needs the nose NOSE_ROOM_CM off the wall. */
static void drive_cm(uint16_t cm)
{
    uint32_t start;
    uint32_t ms = (uint32_t)(cm / drive_cm_per_s(1.0f) * 1000.0f);

    hal_motors(0, 0);
    if (!front_confirmed_clear(NOSE_ROOM_CM))
        return;
    start = hal_millis();
    hal_motors(DRIVE_PWM, DRIVE_PWM);
    while (hal_millis() - start < ms)
        if (ping_cm() < NOSE_ROOM_CM)
            break;
    hal_motors(0, 0);
    forget_motion();
}

/* Straight back, slow. Nothing watches the rear, so keep it short. */
static void reverse_cm(uint16_t cm)
{
    const float cm_s = ROBOT_MOTOR_RPM_FULL_PWM / 60.0f * 3.14159f
                       * ROBOT_WHEEL_DIAMETER_MM / 10.0f * REVERSE_PWM / 255.0f;

    if (cm == 0)
        return;
    hal_motors(-REVERSE_PWM, -REVERSE_PWM);
    hal_delay_ms((uint32_t)(cm / cm_s * 1000.0f));
    hal_motors(0, 0);
    hal_delay_ms(60);
    forget_motion();
}

static float sweep_min(uint8_t from, uint8_t to)
{
    float m = NO_ECHO_CM;
    uint8_t i;

    for (i = 0; i < SWEEP_N; i++)
        if (SWEEP_DEG[i] >= from && SWEEP_DEG[i] <= to && sweep_cm[i] < m)
            m = sweep_cm[i];
    return m;
}

/* Sweep echo i, off_deg inside its cone, as a point around the axle. */
static void echo_point(uint8_t i, float off_deg, float *x, float *y)
{
    float a = ((float)SWEEP_DEG[i] - 90.0f + off_deg) * DEG2RAD;
    float r = sweep_cm[i] + SONAR_ARM_CM;

    *x = SERVO_X_CM + r * cosf(a);
    *y = r * sinf(a);
}

/* Is (x, y) in the way when the axle moves s cm straight (negative = back)
   and then pivots through the angles in rc/rs? */
static int point_blocks(float x, float y, int8_t s, const float *rc, const float *rs, uint8_t n)
{
    const float w = HALF_W_CM + SWING_MARGIN_CM;
    float lo = -TAIL_CM - SWING_MARGIN_CM + (s < 0 ? s : 0);
    float hi = NOSE_CM + SWING_MARGIN_CM + (s > 0 ? s : 0);
    uint8_t k;

    if (y > -w && y < w && x > lo && x < hi)
        return 1;
    x -= s;
    for (k = 0; k < n; k++) {
        float bx = x * rc[k] + y * rs[k];
        float by = -x * rs[k] + y * rc[k];
        float front = NOSE_CM + SWING_MARGIN_CM + (k == n - 1 ? exit_cm : 0.0f);

        if (by > -w && by < w && bx > -TAIL_CM - SWING_MARGIN_CM && bx < front)
            return 1;
    }
    return 0;
}

/* How many sweep points the housing would hit: s cm straight, then a pivot
   of deg (+ = left). Beside the body, behind the sonar, nothing is seen:
   a close side wall is carried back along the body, and an open side gets
   the wall the corridor had there, up to where a side corridor as wide as
   this one would start before the wall ahead. */
static uint8_t swing_hits(int8_t s, int16_t deg)
{
    float rc[ROT_STEPS], rs[ROT_STEPS];
    uint8_t n = 0, i, k, hits = 0;
    int16_t t = 0;
    int16_t mag = deg < 0 ? -deg : deg;
    float x, y;

    while (t < mag && n < ROT_STEPS) {
        t = t + 10 < mag ? t + 10 : mag;
        rc[n] = cosf(t * DEG2RAD);
        rs[n] = (deg < 0 ? -1.0f : 1.0f) * sinf(t * DEG2RAD);
        n++;
    }
    for (i = 0; i < SWEEP_N; i++) {
        if (sweep_cm[i] >= PLAN_RANGE_CM)
            continue;
        for (k = 0; k < 3; k++) {
            echo_point(i, ((float)k - 1.0f) * BEAM_HALF_DEG, &x, &y);
            hits = (uint8_t)(hits + point_blocks(x, y, s, rc, rs, n));
        }
    }
    for (i = 0; i < SWEEP_N; i = (uint8_t)(i + SWEEP_N - 1)) {
        float other = sweep_cm[SWEEP_N - 1 - i];
        float lat, end = SERVO_X_CM - 5.0f;
        float ahead = sweep_min(80, 100);

        if (sweep_cm[i] < SIDE_CARRY_CM) {
            lat = sweep_cm[i] + SONAR_ARM_CM;
        } else if (other < SIDE_CARRY_CM) {
            lat = corridor_cm - other - SONAR_ARM_CM;
            if (ahead < PLAN_RANGE_CM)
                end = ahead + SERVO_X_CM + SONAR_ARM_CM - corridor_cm + 2.0f;
            if (i == 0 && end > right_end_cm)
                end = right_end_cm;
        } else {
            continue;
        }
        y = i == 0 ? -lat : lat;
        for (x = -TAIL_CM - 2.0f; x <= end && x < SERVO_X_CM; x += 6.0f)
            hits = (uint8_t)(hits + point_blocks(x, y, s, rc, rs, n));
    }
    return hits;
}

/* Servo angle of the nearest wall in [from, to], from the middle of the
   echoes that are about as near as the nearest one. The cone flattens the
   bottom, so this is good to about 5 deg. 0 when nothing is in range. */
static int16_t wall_normal(uint8_t from, uint8_t to, float range)
{
    float m = range, sum = 0.0f, wsum = 0.0f, tol, w;
    uint8_t i;

    for (i = 0; i < SWEEP_N; i++)
        if (SWEEP_DEG[i] >= from && SWEEP_DEG[i] <= to && sweep_cm[i] < m)
            m = sweep_cm[i];
    if (m >= range)
        return 0;
    tol = 0.8f + 0.02f * m;
    for (i = 0; i < SWEEP_N; i++) {
        if (SWEEP_DEG[i] < from || SWEEP_DEG[i] > to)
            continue;
        w = tol - (sweep_cm[i] - m);
        if (w > 0.0f) {
            sum += w * SWEEP_DEG[i];
            wsum += w;
        }
    }
    return (int16_t)(sum / wsum + 0.5f);
}

/* How far to turn left to face the wall ahead squarely. 0 and *seen = 0
   if there is none: a wall at up to 20 deg also echoes straight ahead at
   about the same range, a post or corner beside the path does not. */
static int16_t front_skew(uint8_t *seen)
{
    int16_t n = wall_normal(60, 120, 80.0f);
    float m = sweep_min(60, 120);

    *seen = 0;
    if (n < 70 || n > 110 || sweep_min(90, 90) > m * 1.12f + 3.0f)
        return 0;
    *seen = 1;
    return (int16_t)(n - 90);
}

/* Turn error to correct: the wall ahead if there is one, else undo the
   pivots made since the robot was last square. */
static int16_t heading_skew(void)
{
    uint8_t seen;
    int16_t skew = front_skew(&seen);

    if (seen)
        return skew;
    skew = (int16_t)-yaw_off;
    if (skew > 25)
        skew = 25;
    if (skew < -25)
        skew = -25;
    return skew;
}


static void move_cm(int8_t s)
{
    if (s < 0)
        reverse_cm((uint16_t)-s);
    else if (s > 0)
        drive_cm((uint16_t)s);
}

/* First back up step after which the pivot fits, then do it. */
static int try_turn(int16_t deg, const int8_t *steps, uint8_t n)
{
    uint8_t i;

    for (i = 0; i < n; i++)
        if (swing_hits(steps[i], deg) == 0) {
            hal_log("turn %d after %d cm", deg, steps[i]);
            move_cm(steps[i]);
            turn_in_place(deg);
            yaw_off = 0;
            return 1;
        }
    return 0;
}

/* Biggest pivot toward want, in 10 deg steps, that fits where the robot stands. */
static int16_t biggest_part(int16_t want)
{
    int16_t mag = want < 0 ? -want : want;
    int16_t a, d;

    for (a = mag; a >= PART_MIN_DEG; a = (int16_t)(a - 10)) {
        d = want < 0 ? (int16_t)-a : a;
        if (swing_hits(0, d) == 0)
            return d;
    }
    return 0;
}

/* Too tight for one pivot (dead end, 33 cm corridor): turn in parts, like a
   three point turn. Each part is the biggest pivot that fits; when none
   does, a short straight move frees the nose or the tail. What is left
   after PARTS_MAX tries is pivoted anyway, so the robot never stands still. */
static void turn_in_parts(int16_t want)
{
    int16_t done = 0, rest = want, part;
    uint8_t n;

    for (n = 0; n < PARTS_MAX; n++) {
        rest = (int16_t)(want - done);
        if (rest < PART_MIN_DEG && rest > -PART_MIN_DEG)
            break;
        part = biggest_part(rest);
        if (part != 0) {
            hal_log("turn part %d of %d", part, want);
            turn_in_place(part);
            done = (int16_t)(done + part);
        } else if (swing_hits(-4, 0) == 0) {
            reverse_cm(4);
        } else if (swing_hits(4, 0) == 0) {
            drive_cm(4);
        } else {
            break;
        }
        sweep();
    }
    rest = (int16_t)(want - done);
    if (rest >= NUDGE_MIN_DEG || rest <= -NUDGE_MIN_DEG) {
        hal_log("no room left, pivot the last %d anyway", rest);
        turn_in_place(rest);
    }
    yaw_off = 0;
}

/* Wall ahead, from a fresh sweep. Right-hand rule: right if a corridor
   opens there, else left, else right. Both right samples look nearly
   square at a side wall, so missing echoes there mean open space, unlike a
   single miss while driving. The wall ahead becomes a side wall after the
   turn, so first try the shift that puts the axle in the middle of the new
   corridor, then plain back ups. If no single pivot fits, turn in parts. */
static void plan_turn(void)
{
    int16_t skew = heading_skew();
    int16_t right = (int16_t)(-90 + skew), left = (int16_t)(90 + skew);
    float rroom = sweep_min(0, 30), lroom = sweep_min(150, 180);
    float ahead = sweep_min(80, 100);
    int8_t steps[PLAN_STEPS] = {0, 0, 0, -4, -8, -12};

    if (ahead < PLAN_RANGE_CM) {
        float c = ahead + SERVO_X_CM + SONAR_ARM_CM - corridor_cm / 2.0f;

        if (c > 10.0f)
            c = 10.0f;
        if (c < -12.0f)
            c = -12.0f;
        steps[0] = (int8_t)c;
        steps[1] = (int8_t)(steps[0] - 4);
    }
    hal_log("turn plan skew %d, right %d, left %d, center %d", skew, (int)rroom, (int)lroom,
            steps[0]);
    exit_cm = EXIT_CM;
    if (rroom >= RIGHT_OPEN_CM && try_turn(right, steps, PLAN_STEPS)) {
        exit_cm = 0.0f;
        return;
    }
    if (lroom >= RIGHT_OPEN_CM && try_turn(left, steps, PLAN_STEPS)) {
        exit_cm = 0.0f;
        return;
    }
    exit_cm = 0.0f;
    if (try_turn(left, steps, PLAN_STEPS) || try_turn(right, steps, PLAN_STEPS))
        return;
    if (rroom >= RIGHT_OPEN_CM || rroom > lroom)
        turn_in_parts(right);
    else
        turn_in_parts(left);
}

static void escape(void);

static void keep_sweep(uint8_t *out)
{
    uint8_t i;

    for (i = 0; i < SWEEP_N; i++)
        out[i] = sweep_cm[i] >= 254.0f ? 255 : (uint8_t)sweep_cm[i];
}

/* Most of the sweep reads as before: the pivot did not happen, something
   beside or behind the body, where the sonar cannot see, holds it. */
static int sweep_unchanged(const uint8_t *before)
{
    uint8_t i, same = 0;

    for (i = 0; i < SWEEP_N; i++)
        if (same_cm(sweep_cm[i], before[i] >= 255 ? NO_ECHO_CM : (float)before[i]))
            same++;
    return same >= SWEEP_N - 3;
}

/* Wall ahead: look around and turn, and once more if the new heading is blocked too (U-turn). */
static void wall_ahead(void)
{
    uint8_t before[SWEEP_N];

    hal_motors(0, 0);
    hal_log("wall ahead F=%d", (int)dist[F]);
    approaching = 0;
    settle_cm = 0.0f;
    sweep();
    keep_sweep(before);
    plan_turn();
    if (look(F) < FRONT_STOP_CM) {
        sweep();
        if (sweep_unchanged(before)) {
            hal_log("the turn did not happen");
            escape();
            return;
        }
        hal_log("still blocked -> turn again");
        plan_turn();
    }
    right_turns = 0;
    scan_i = 0;
}

/* Distance driven since the last call, from time and wheel speed. */
static void odo_tick(void)
{
    uint32_t now = hal_millis();
    float cm = rolling ? drive_cm_per_s(applied_speed) * (float)(now - odo_ms) / 1000.0f : 0.0f;

    odo_ms = now;
    approach_cm = approach_cm > cm ? approach_cm - cm : 0.0f;
    settle_cm = settle_cm > cm ? settle_cm - cm : 0.0f;
}

/* The right wall ended. Keep driving (with the full scan, not blind) until
   the axle is in the middle of the opening. */
static void opening_seen(void)
{
    /* The wall ended somewhere between the last closed reading and now,
       while we kept driving: count half of that stretch as already done. */
    float done = drive_cm_per_s(applied_speed) * (float)(hal_millis() - right_closed_ms) / 2000.0f;

    if (done > 12.0f)
        done = 12.0f;
    hal_log("right wall ended R=%d F=%d done=%d", (int)dist[R], (int)dist[F], (int)done);
    approach_cm = WALL_END_AHEAD_CM + corridor_cm / 2.0f - done;
    approaching = 1;
}

static void turn_right_into_opening(void)
{
    static const int8_t SHIFT_CM[] = {0, 4, -4, 8, -8};
    int16_t deg;
    uint8_t i;

    hal_motors(0, 0);
    approaching = 0;
    sweep();
    if (sweep_min(0, 15) < RIGHT_OPEN_CM) {
        hal_log("no opening on the right after all");
        opening_ms = hal_millis();
        scan_i = 0;
        return;
    }
    deg = (int16_t)(-90 + heading_skew());
    /* The approach puts the end of the wall half a corridor behind the
       axle; allow for a few cm of odometry error. */
    right_end_cm = 6.0f - corridor_cm / 2.0f;
    exit_cm = EXIT_CM;
    i = (uint8_t)try_turn(deg, SHIFT_CM, sizeof SHIFT_CM);
    exit_cm = 0.0f;
    right_end_cm = 99.0f;
    if (!i) {
        hal_log("right turn does not fit, drive on");
        opening_ms = hal_millis();
        scan_i = 0;
        return;
    }
    settle_cm = RIGHT_POST_CM;
    right_turns++;
    scan_i = 0;
}

/* Short pivot away from or toward the right wall. Returns 1 if it turned. */
static int nudge(int16_t deg)
{
    if (deg > -NUDGE_MIN_DEG && deg < NUDGE_MIN_DEG)
        return 0;
    /* deg > 0 swings the nose left, so the left front corner needs room. */
    if (dist[deg > 0 ? LD : RD] < SIDE_ROOM_CM)
        return 0;
    hal_motors(0, 0);
    hal_log("R=%d derr=%d -> nudge %d", (int)dist[R], (int)derr, deg);
    turn_in_place(deg);
    yaw_off = (int16_t)(yaw_off + deg);
    if (yaw_off > 45)
        yaw_off = 45;
    if (yaw_off < -45)
        yaw_off = -45;
    /* A small pivot: the front was clear a moment ago, keep going. */
    rolling = 1;
    scan_i = 0;
    return 1;
}

/* Fuzzy steering on the right wall. Returns 1 if the robot did something. */
static int follow_right(float d)
{
    uint32_t now = hal_millis();
    int have_derr = 0;

    if (approaching)
        return 0;
    /* The nose is on the wall: a pivot would drag the tail into it, back off first. */
    if (d < TOUCH_R_CM) {
        escape();
        return 1;
    }
    /* A missed echo is not a gap. Only a real, finite reading can be one. */
    if (d >= NO_ECHO_CM) {
        prev_r = 0.0f;
        return 0;
    }
    /* Nose turned away from the wall: the 25 deg beam hits it at a slant
       and reads long. That is "too far", not an opening. */
    if (d >= follow_cm() + OPEN_ABOVE_CM && yaw_off > NUDGE_MIN_DEG) {
        d = follow_cm() + 12.0f;
    } else if (d >= follow_cm() + OPEN_ABOVE_CM) {
        prev_r = 0.0f;
        if (settle_cm > 0.0f || right_turns >= MAX_RIGHT_TURNS
            || now - opening_ms < OPENING_RETRY_MS)
            return 0;
        d = look_near(R);
        if (d >= follow_cm() + OPEN_ABOVE_CM && d < NO_ECHO_CM)
            opening_seen();
        return 0;
    }
    right_turns = 0;
    right_closed_ms = now;
    if (prev_r > 0.0f && now - prev_r_ms >= DERR_MIN_MS) {
        float moved = drive_cm_per_s(applied_speed) * (float)(now - prev_r_ms) / 1000.0f;

        derr = (d - prev_r) * DERR_BASE_CM / moved;
        prev_r = d;
        prev_r_ms = now;
        have_derr = 1;
        /* Steady distance: the robot runs parallel to the wall. */
        if (derr < 0.6f && derr > -0.6f)
            yaw_off = 0;
    } else if (prev_r <= 0.0f) {
        prev_r = d;
        prev_r_ms = now;
        derr = 0.0f;
    }
    /* Right after a pivot only a really close wall is worth another one;
       otherwise wait one more reading to see where the nose is going. */
    if (!have_derr && d > follow_cm() - 6.0f)
        return 0;
    fuzzy_control(d - follow_cm(), derr, dist[F], &ctrl);
    return nudge((int16_t)(ctrl.steer * NUDGE_MAX_DEG));
}

/* An echo at 50 or 130 deg this close is in the path of a front corner. */
static int corner_guard(int16_t away)
{
    if (nudge(away))
        return 1;
    wall_ahead();
    return 1;
}

/* Square up to the nearest side wall after an escape, or turn if the way ahead is shut. */
static void square_up(void)
{
    static const int8_t NO_SHIFT[] = {0, -4};
    int16_t n = wall_normal(0, 180, 60.0f);
    int16_t deg = 0;

    if (sweep_min(70, 110) < FRONT_FREE_CM) {
        plan_turn();
        return;
    }
    if (n != 0 && n < 60)
        deg = n;
    else if (n > 120)
        deg = (int16_t)(n - 180);
    hal_log("square up %d", deg);
    if (deg < NUDGE_MIN_DEG && deg > -NUDGE_MIN_DEG)
        return;
    if (!try_turn(deg, NO_SHIFT, sizeof NO_SHIFT))
        plan_turn();
}

/* Readings frozen while the motors drive, with something close: the body is pinned. */
static int pinned(void)
{
    uint32_t now = hal_millis();
    uint8_t i, same = 1;
    float near = dist[F] < 2.0f * STUCK_NEAR_CM ? dist[F] / 2.0f : STUCK_NEAR_CM;

    if (!rolling) {
        stuck_ms = now;
        still_checks = 0;
        for (i = 0; i < NDIR; i++)
            stuck_snap[i] = dist[i];
        return 0;
    }
    if (now - stuck_ms < STUCK_CHECK_MS)
        return 0;
    stuck_ms = now;
    for (i = 0; i < NDIR; i++) {
        if (!same_cm(dist[i], stuck_snap[i]))
            same = 0;
        stuck_snap[i] = dist[i];
        if (i != F && i != L && dist[i] < near)
            near = dist[i];
    }
    still_checks = same ? (uint8_t)(still_checks + 1) : 0;
    return (still_checks >= 2 && near < STUCK_NEAR_CM) || still_checks >= 5;
}

/* Back off; if that does not move the robot (the tail is caught, and
   nothing watches it), go forward instead, and if that fails as well,
   wiggle, left one time and right the next. */
static void escape(void)
{
    static int16_t wiggle = ESCAPE_WIGGLE_DEG;
    uint8_t before[SWEEP_N];

    hal_log("pinned F=%d R=%d RD=%d LD=%d -> back off, look around", (int)dist[F], (int)dist[R],
            (int)dist[RD], (int)dist[LD]);
    hal_motors(0, 0);
    sweep();
    keep_sweep(before);
    reverse_cm(ESCAPE_BACK_CM);
    sweep();
    if (sweep_unchanged(before)) {
        hal_log("cannot back off, try forward");
        drive_cm(ESCAPE_BACK_CM);
        sweep();
    }
    if (sweep_unchanged(before)) {
        hal_log("cannot move straight, wiggle %d", wiggle);
        turn_in_place(wiggle);
        wiggle = (int16_t)-wiggle;
        sweep();
    }
    square_up();
    scan_i = 0;
}

/* Both wheels the same, full drive. Slower PWM stalls these motors. */
static void apply_motors(void)
{
    applied_speed = 1.0f;
    hal_motors(DRIVE_PWM, DRIVE_PWM);
}

void robot_setup(void)
{
    uint8_t i;

    hal_motors(0, 0);
    hal_servo_write(SERVO_CENTER_DEG);
    hal_delay_ms(500);
    hal_log("body %d x %d cm", ROBOT_BODY_WIDTH_MM / 10, ROBOT_BODY_LENGTH_MM / 10);
#if defined(CTRL_crisp)
    hal_log("right wall follower, controller: crisp rules");
#elif defined(CTRL_t1)
    hal_log("right wall follower, controller: type-1 Sugeno");
#else
    hal_log("right wall follower, controller: interval type-2 Sugeno");
#endif
    for (i = 0; i < NDIR; i++)
        look(i);
}

void robot_loop(void)
{
    uint8_t at = scan_i;
    uint8_t dir = SCAN[at];
    float d;

    odo_tick();
    if (pinned()) {
        approaching = 0;
        escape();
        return;
    }
    if (approaching && approach_cm <= 0.0f) {
        turn_right_into_opening();
        return;
    }
    scan_i = (uint8_t)((at + 1) % SCAN_LEN);
    d = look(dir);

    switch (dir) {
    case F:
        /* Only a real echo. A miss must not become a turn, or the robot
           never drives down the corridor. */
        if (d < FRONT_STOP_CM) {
            wall_ahead();
            return;
        }
        if (d < FRONT_WATCH_CM)
            scan_i = at;
        break;
    case RD:
        if (d < CORNER_GUARD_CM && corner_guard(NUDGE_MAX_DEG))
            return;
        break;
    case LD:
        if (d < CORNER_GUARD_CM && corner_guard(-NUDGE_MAX_DEG))
            return;
        break;
    case R:
        if (follow_right(d))
            return;
        break;
    }

    /* Confirm twice only when leaving a stop. While rolling, the motors stay on
       and the forward scan step is what watches the wall. */
    if (!rolling) {
        hal_motors(0, 0);
        if (!front_confirmed_clear(FRONT_STOP_CM)) {
            wall_ahead();
            return;
        }
        rolling = 1;
        odo_ms = hal_millis();
    }
    apply_motors();
}
