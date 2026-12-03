/*
 * Reguła prawej ręki: robot trzyma prawą ścianę i w labiryncie bez pętli
 * dojeżdża do wyjścia (u nas – do zielonego pola).
 *
 * Jeden HC-SR04 na serwie na przemian patrzy w prawo (0°) i do przodu (90°).
 * W każdej pętli, po kolei:
 *   skończyła się ściana z prawej  -> podjedź, skręć w prawo o 90°, wjedź w nowy korytarz
 *   z przodu blisko               -> ewentualnie cofnij, potem skręć w lewo o 90°
 *   długo utknął / ociera się      -> cofnij i lekko skręć w lewo (awaryjnie)
 *   inaczej                         -> sterownik rozmyty (fuzzy.c) trzyma odległość FOLLOW_CM
 */
#include "hal.h"
#include "robot.h"
#include "robot_config.h"
#include "fuzzy.h"

#define DRIVE_PWM 90       /* PWM do przodu przy speed = 1, ok. 0,23 m/s */
#define STEER_PWM 25       /* różnica PWM kół przy |steer| = 1, ok. 55°/s */
#define TURN_PWM 80

#define FOLLOW_CM 17       /* docelowa odległość czujnik – prawa ściana */
#define FRONT_STOP_CM 20   /* z przodu bliżej – skręcamy w lewo */
#define RIGHT_OPEN_CM 35   /* duży odczyt z prawej – ściana się skończyła */
#define RIGHT_PRE_CM 24    /* sonar jest ~10 cm przed osią: dojedź osią do środka przejścia */
#define RIGHT_POST_CM 30   /* po skręcie w prawo – wjedź w nowy korytarz */
#define FRONT_BACKUP_CM 10 /* bardzo blisko z przodu – najpierw cofnij przed obrotem */
#define BACKUP_CM 8
#define RIGHT_SCRAPE_CM 9  /* tak blisko z prawej – robot ociera się o ścianę */
#define STUCK_LOOPS 6      /* tyle pętli bez zmiany F – uznajemy, że stoi w ścianie */
#define NO_ECHO_CM 200

static uint8_t servo_pos = SERVO_CENTER_DEG;
static uint32_t last_ping_ms;
static float last_err;
static uint8_t have_last_err;
static float last_front;
static uint8_t still_loops;

static void servo_move(uint8_t deg)
{
    uint8_t diff = deg > servo_pos ? (uint8_t)(deg - servo_pos) : (uint8_t)(servo_pos - deg);

    hal_servo_write(deg);
    if (diff > 0)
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
    servo_move(deg);
    return ping_cm();
}

/* deg > 0 = obrót w lewo (przeciwnie do wskazówek). Bez enkoderów – na czas. */
static void turn_in_place(int16_t deg)
{
    const float wheel_mm_s = ROBOT_MOTOR_RPM_FULL_PWM / 60.0f * 3.14159f
                             * ROBOT_WHEEL_DIAMETER_MM * TURN_PWM / 255.0f;
    const float deg_per_s = 2.0f * wheel_mm_s / ROBOT_TRACK_MM * 57.2958f;
    uint16_t mag = (uint16_t)(deg < 0 ? -deg : deg);

    if (deg > 0)
        hal_motors(-TURN_PWM, TURN_PWM);
    else
        hal_motors(TURN_PWM, -TURN_PWM);
    hal_delay_ms((uint32_t)(mag / deg_per_s * 1000.0f));
    hal_motors(0, 0);
    hal_delay_ms(50);
    have_last_err = 0;
}

/* Prosto na ok. cm; jak z przodu za blisko – przerywamy wcześniej. */
static void drive_cm(uint16_t cm)
{
    const float cm_s = ROBOT_MOTOR_RPM_FULL_PWM / 60.0f * 3.14159f
                       * ROBOT_WHEEL_DIAMETER_MM / 10.0f * DRIVE_PWM / 255.0f;
    uint32_t start = hal_millis();
    uint32_t ms = (uint32_t)(cm / cm_s * 1000.0f);

    servo_move(SERVO_CENTER_DEG);
    hal_motors(DRIVE_PWM, DRIVE_PWM);
    while (hal_millis() - start < ms)
        if (ping_cm() < FRONT_STOP_CM / 2)
            break;
    hal_motors(0, 0);
    have_last_err = 0;
}

static void reverse_cm(uint16_t cm)
{
    const float cm_s = ROBOT_MOTOR_RPM_FULL_PWM / 60.0f * 3.14159f
                       * ROBOT_WHEEL_DIAMETER_MM / 10.0f * DRIVE_PWM / 255.0f;

    hal_motors(-DRIVE_PWM, -DRIVE_PWM);
    hal_delay_ms((uint32_t)(cm / cm_s * 1000.0f));
    hal_motors(0, 0);
    hal_delay_ms(50);
    have_last_err = 0;
    still_loops = 0;
}

static void follow_wall(float right_cm, float front_cm)
{
    FuzzyOut out;
    float err = right_cm - FOLLOW_CM;
    float derr = have_last_err ? err - last_err : 0.0f;
    int16_t base, diff;

    last_err = err;
    have_last_err = 1;

    fuzzy_control(err, derr, front_cm, &out);

    base = (int16_t)(DRIVE_PWM * out.speed);
    diff = (int16_t)(STEER_PWM * out.steer);
    hal_motors(base - diff, base + diff);
    hal_log("R=%d F=%d err=%d derr=%d -> steer=%d speed=%d [%%]", (int)right_cm, (int)front_cm,
            (int)err, (int)derr, (int)(out.steer * 100), (int)(out.speed * 100));
}

void robot_setup(void)
{
    hal_motors(0, 0);
    hal_servo_write(SERVO_CENTER_DEG);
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
    float right = look(0);
    float front = look(SERVO_CENTER_DEG);

    if (right > RIGHT_OPEN_CM) {
        hal_motors(0, 0);
        if (look(0) <= RIGHT_OPEN_CM)
            return; /* jednorazowy zły echa – nie skręcamy na ślepo */
        hal_log("right wall ended -> turn right");
        drive_cm(RIGHT_PRE_CM);
        turn_in_place(-90);
        drive_cm(RIGHT_POST_CM);
        return;
    }

    if (front < FRONT_STOP_CM) {
        hal_motors(0, 0);
        hal_log("wall in front F=%d -> turn left", (int)front);
        if (front < FRONT_BACKUP_CM)
            reverse_cm(BACKUP_CM);
        turn_in_place(90);
        still_loops = 0;
        return;
    }

    /* Jedziemy do przodu – F powinno się zmieniać, R nie może być za małe.
       Inaczej robot stoi w ścianie (enkoderów nie ma, więc tak to wykrywamy). */
    if ((front < NO_ECHO_CM && front - last_front < 1.0f && last_front - front < 1.0f)
        || right < RIGHT_SCRAPE_CM)
        still_loops++;
    else
        still_loops = 0;
    last_front = front;
    if (still_loops >= STUCK_LOOPS) {
        hal_log("stuck (F=%d does not change) -> reverse, turn left", (int)front);
        reverse_cm(BACKUP_CM);
        turn_in_place(30);
        return;
    }

    follow_wall(right, front);
}