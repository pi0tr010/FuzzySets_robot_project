/*
 * Robot w labiryncie: Arduino Uno + shield L293D + SG90 + HC-SR04.
 *
 * Szkic jest rozbity na zakladki .ino. Arduino IDE skleja je w jeden program:
 * najpierw robot.ino, potem pozostale pliki alfabetycznie.
 *
 *   robot.ino   stale, typy, setup(), loop()
 *   fuzzy.ino   sterownik IT2 Sugeno
 *   jazda.ino   regula prawej reki, pomiary, obroty
 *   sprzet.ino  silniki, serwo, sonar, Serial
 *
 * Plik .ino jest kompilowany jako C++, ale kod jest w stylu C:
 * zwykle funkcje, bez klas poza Servo.
 *
 * Jazda: glowica patrzy na przemian w przod (90°) i na prawa sciane (30°).
 * Sterownik IT2 Sugeno dostaje odleglosc od prawej sciany i ustala skret.
 *
 * Regula prawej reki:
 *   prawa sciana sie konczy -> dojazd w otwor, az os kol bedzie w srodku, skret w prawo
 *   sciana z przodu         -> dojazd, potem w prawo jesli wolne, inaczej w lewo,
 *                             inaczej zawrot (slepy zaulek)
 * Po kazdym obrocie sprawdzane sa boki. Sciana blizej niz ok. 10 cm od korpusu
 * powoduje odsuniecie o ok. 5 cm.
 */

#include <Servo.h>
#include <avr/pgmspace.h>
#include <stdarg.h>
#include <stdio.h>

/* Typy musza byc w tym pliku: Arduino IDE wstawia prototypy na poczatek szkicu. */
typedef struct {
    float steer;
    float speed;
} FuzzyOut;

typedef struct {
    float lo, up;
} Interval;

/* Warianty do pozniejszego porownania (odkomentuj jedna linie).
 * Musza byc tutaj, bo setup() w tym pliku sprawdza CTRL_*. */
/* #define CTRL_t1 */
/* #define CTRL_crisp */

/* -------------------------------------------------------------------------- */
/* Piny: shield L293D zajmuje D3-D12. Sonar na A0/A1, serwo na D10 (SER1).     */
/* -------------------------------------------------------------------------- */

#define PIN_MOTOR_LATCH 12
#define PIN_MOTOR_CLK 4
#define PIN_MOTOR_DATA 8
#define PIN_MOTOR_ENABLE 7 /* aktywny stanem niskim (OE ukladu 74HC595) */

#define PIN_M1_PWM 11 /* lewy silnik */
#define PIN_M2_PWM 3  /* prawy silnik */
#define M1_BIT_A 2
#define M1_BIT_B 3
#define M2_BIT_A 1
#define M2_BIT_B 4

/* Ustaw na 1, gdy kolo kreci sie w zla strone i nie da sie zamienic przewodow. */
#define MOTOR_LEFT_INVERT 0
#define MOTOR_RIGHT_INVERT 0

#define PIN_SERVO 10
#define PIN_SONAR_TRIG 14 /* A0 */
#define PIN_SONAR_ECHO 15 /* A1 */

/* -------------------------------------------------------------------------- */
/* Wymiary robota i stale czasowe                                             */
/* -------------------------------------------------------------------------- */

#define ROBOT_WHEEL_DIAMETER_MM 65
#define ROBOT_TRACK_MM 154 /* rozstaw srodkow kol */
#define ROBOT_MOTOR_RPM_FULL_PWM 140

#define SERVO_DEG_PER_S 600
#define SERVO_SETTLE_MS 20
#define SERVO_CENTER_DEG 90

#define SONAR_MIN_CYCLE_MS 60
#define SONAR_TIMEOUT_US 38000UL
#define SONAR_US_PER_CM 58u

/* -------------------------------------------------------------------------- */
/* Stale jazdy (te same wartosci co w poprzednim firmware)                     */
/* -------------------------------------------------------------------------- */

#define DRIVE_PWM 90    /* wolniej te silniki staja */
#define TURN_PWM 100    /* proba na podlodze: 180° wyszlo dobrze z kopnieciem */
#define REVERSE_PWM 80
#define STEER_PWM 40    /* roznica PWM przy pelnym skrecie: 50 / 130 */
#define KICK_PWM 255
#define KICK_MS 80
#define TURN_SLIP 2.15f /* proba: obrot 90° na czas dawal ok. 42°, kola slizgaja sie */

#define HEAD_RIGHT 30
#define HEAD_AHEAD 90
#define SIDE_RIGHT 0
#define SIDE_LEFT 180

#define FOLLOW_CM 21     /* odczyt prawej sciany, gdy korpus jest na srodku korytarza */
#define OPEN_CM 40       /* odczyt boku powyzej tej wartosci: brak sciany */
#define RIGHT_OPEN_CM 50 /* to samo dla patrzenia na prawa sciane przy jezdzie */
#define SLOW_CM 25       /* sciana z przodu blizej niz to: dojazd do obrotu */
#define TURN_AT_CM 7     /* sonar do sciany z przodu przy obrocie */
#define SIDE_MIN_CM 18   /* odczyt boku ponizej tego: korpus blizej niz 10 cm */
#define INTO_OPENING_CM 36
#define STEP_CM 3
#define MAX_STEPS 20
#define NO_ECHO_CM 200

/* Makro musi byc przed jazda.ino: ten plik jest sklejany jako pierwszy. */
#define LOG(fmt, ...) log_line(PSTR(fmt), ##__VA_ARGS__)

/* Stan petli: loop() jest w tym pliku, a definicje funkcji jazdy sa w jazda.ino.
 * Arduino nie robi prototypow dla zmiennych, wiec musza byc zadeklarowane tutaj. */
static uint8_t look_right;   /* nastepny pomiar: 0 = przod, 1 = prawa sciana */
static uint8_t right_open;   /* ostatni odczyt prawej strony nie znalazl sciany */
static float ahead_cm = NO_ECHO_CM;
static float prev_right_cm;  /* 0 = brak od ostatniego manewru */
static float steer;          /* -1..1, + = w lewo */

void setup()
{
    hardware_init();
    motors(0, 0);
    servo_to(HEAD_AHEAD);
    delay(500);
#if defined(CTRL_crisp)
    LOG("jazda przy prawej scianie, sterownik: ostre reguly");
#elif defined(CTRL_t1)
    LOG("jazda przy prawej scianie, sterownik: type-1 Sugeno");
#else
    LOG("jazda przy prawej scianie, sterownik: interval type-2 Sugeno");
#endif
}

void loop()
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
            /* Dwa otwarte odczyty z rzedu: jeden pudlo czesto daje sam karton. */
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
    motors((int16_t)(DRIVE_PWM - split), (int16_t)(DRIVE_PWM + split));
}
