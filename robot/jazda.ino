/*
 * Logika jazdy: regula prawej reki, pomiary sonarem, obroty.
 * Stale sa w robot.ino, sprzet w sprzet.ino, sterownik w fuzzy.ino.
 */

static uint8_t servo_pos = SERVO_CENTER_DEG;
static uint32_t last_ping_ms;
static uint32_t prev_right_ms;

static void servo_to(uint8_t deg)
{
    uint8_t diff = deg > servo_pos ? (uint8_t)(deg - servo_pos) : (uint8_t)(servo_pos - deg);

    servo_write(deg);
    delay((uint32_t)diff * 1000u / SERVO_DEG_PER_S + SERVO_SETTLE_MS);
    servo_pos = deg;
}

static float ping_cm(void)
{
    uint32_t since = millis() - last_ping_ms;
    uint32_t us;

    if (since < SONAR_MIN_CYCLE_MS)
        delay(SONAR_MIN_CYCLE_MS - since);
    last_ping_ms = millis();
    us = sonar_echo_us();
    if (us == 0 || us / SONAR_US_PER_CM > NO_ECHO_CM)
        return NO_ECHO_CM;
    return (float)us / SONAR_US_PER_CM;
}

static float look(uint8_t deg)
{
    servo_to(deg);
    return ping_cm();
}

/* Dwa strzaly, wygrywa blizszy: jedno falszywe dalekie echo nie moze schowac sciany. */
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
    motors(0, 0);
    delay(100);
    steer = 0.0f;
    prev_right_cm = 0.0f;
    right_open = 0;
    look_right = 0;
}

/* Prosto przez zadana liczbe cm, glowica do przodu.
 * Zwraca 1, gdy zatrzymal sie wczesniej przy TURN_AT_CM od sciany. */
static uint8_t drive_cm(uint16_t cm)
{
    uint32_t start, ms = (uint32_t)(cm / cm_per_s(DRIVE_PWM) * 1000.0f);
    uint8_t wall = 0;

    servo_to(HEAD_AHEAD);
    start = millis();
    motors(DRIVE_PWM, DRIVE_PWM);
    while (!wall && millis() - start < ms)
        wall = ping_cm() < TURN_AT_CM;
    stop();
    return wall;
}

/* Kola na zadanym PWM przez ms, pierwsze KICK_MS na pelnej mocy.
 * Reszta jest skrocona o droge pokonana w kopnieciu. */
static void run_ms(int16_t left, int16_t right, uint32_t ms)
{
    uint32_t pwm = (uint32_t)(left < 0 ? -left : left);
    uint32_t kick = ms < KICK_MS ? ms : KICK_MS;
    uint32_t done = kick * KICK_PWM / pwm;

    motors(left < 0 ? -KICK_PWM : KICK_PWM, right < 0 ? -KICK_PWM : KICK_PWM);
    delay(kick);
    if (ms > done) {
        motors(left, right);
        delay(ms - done);
    }
    stop();
}

static void back_cm(uint16_t cm)
{
    run_ms(-REVERSE_PWM, -REVERSE_PWM, (uint32_t)(cm / cm_per_s(REVERSE_PWM) * 1000.0f));
}

/* Obrot w miejscu, deg > 0 = w lewo. Na czas, bo nie ma enkoderow. */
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

/* Sciana z boku blizej niz 10 cm: odsun sie o ok. 5 cm, zachowujac kierunek. */
static void check_sides(void)
{
    float right = look_twice(SIDE_RIGHT);
    float left = look_twice(SIDE_LEFT);
    float far = right > left ? right : left;
    int8_t away;

    if (right >= SIDE_MIN_CM && left >= SIDE_MIN_CM)
        return;
    LOG("za blisko: prawo %d lewo %d", (int)right, (int)left);
    if (far < SIDE_MIN_CM + 5)
        return; /* z drugiej strony tez brak miejsca: zostan na srodku */
    away = right < left ? 1 : -1;
    back_cm(5);
    pivot((int16_t)(20 * away));
    drive_cm(15);
    pivot((int16_t)(-20 * away));
}

static void turn(int16_t deg)
{
    LOG("obrot %d", deg);
    pivot(deg);
    check_sides();
}

/* Slepy zaulek: pol obrotu nie miesci sie naraz. Najpierw kawalek w strone
 * z wiekszym miejscem (dir 1 = lewo, -1 = prawo), cofniecie, potem reszta. */
static void turn_back(int8_t dir)
{
    LOG("slepy zaulek, zawrot %d", dir);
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

/* Dojazd w prawy otwor krotkimi krokami, patrzenie prosto w prawo.
 * Sonar jest ok. 18 cm przed osia, wiec gdy sciana wroci po prawej,
 * os jest na srodku otworu. */
static void right_opening(void)
{
    uint8_t step, passed = 0, cm = 0;

    LOG("koniec prawej sciany");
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

/* Skret rozmyty na podstawie odczytu prawej sciany. */
static void follow(float right)
{
    uint32_t now = millis();
    float derr = 0.0f;
    FuzzyOut out;

    if (prev_right_cm > 0.0f) {
        float moved = cm_per_s(DRIVE_PWM) * (float)(now - prev_right_ms) / 1000.0f;

        if (moved > 1.0f)
            derr = (right - prev_right_cm) * 10.0f / moved; /* cm na 10 cm jazdy */
    }
    prev_right_cm = right;
    prev_right_ms = now;
    fuzzy_control(right - FOLLOW_CM, derr, ahead_cm, &out);
    steer = out.steer;
}
