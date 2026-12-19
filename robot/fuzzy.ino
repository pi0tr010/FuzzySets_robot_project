/*
 * Sterownik IT2 Sugeno
 *
 * 1. Rozmywanie: kazdy zbior ma gorna i dolna funkcje przynaleznosci.
 *    Pas miedzy nimi to FOU (niepewnosc pomiaru sonaru).
 * 2. Sila reguly tez jest przedzialem [min dolnych, min gornych].
 * 3. Redukcja typu: yl i yr, skrajne srednie wazonie wyjsc regul.
 * 4. Wyostrzanie: wyjscie = (yl + yr) / 2.
 *
 * Warianty CTRL_t1 i CTRL_crisp wlacza sie w robot.ino.
 */

/*
 * Reguly skretu STEER[blad][zmiana bledu], + = w lewo (od sciany):
 *                zbliza sie   rownolegle   oddala sie
 *   za blisko        +1.0        +0.7         0.0
 *   ok               +0.7         0.0        -0.7
 *   za daleko         0.0        -0.7        -1.0
 */
static const float STEER[3][3] = {
    {1.0f, 0.7f, 0.0f},
    {0.7f, 0.0f, -0.7f},
    {0.0f, -0.7f, -1.0f},
};

/* Predkosc: z przodu blisko -> wolno, srednio -> pol gazu, daleko -> pelna. */
static const float SPEED[3] = {0.25f, 0.6f, 1.0f};

#if defined(CTRL_crisp)

static int crisp_class(float x, float low, float high)
{
    return x < low ? 0 : x > high ? 2 : 1;
}

static void fuzzy_control(float err_cm, float derr_cm, float front_cm, FuzzyOut *out)
{
    out->steer = STEER[crisp_class(err_cm, -4.0f, 4.0f)][crisp_class(derr_cm, -1.5f, 1.5f)];
    out->speed = SPEED[crisp_class(front_cm, 32.0f, 62.0f)];
}

#else

#define INF 1000.0f
#define MAX_RULES 9

#if defined(CTRL_t1)
#define FOU_ERR 0.0f
#define FOU_DERR 0.0f
#define FOU_FRONT 0.0f
#else
#define FOU_ERR 3.0f
#define FOU_DERR 1.5f
#define FOU_FRONT 6.0f
#endif

/* Trapez a <= b <= c <= d; trojkat gdy b == c; ramie przez -INF / INF. */
static float trap(float x, float a, float b, float c, float d)
{
    if (x <= a || x >= d)
        return 0.0f;
    if (x < b)
        return (x - a) / (b - a);
    if (x <= c)
        return 1.0f;
    return (d - x) / (d - c);
}

/* Gorna MF = trapez; dolna = ten sam trapez zwezony o fou z obu stron. */
static Interval it2_mf(float x, float a, float b, float c, float d, float fou)
{
    Interval m;

    m.up = trap(x, a, b, c, d);
    m.lo = trap(x, a + fou, b, c, d - fou);
    return m;
}

static float minf(float a, float b)
{
    return a < b ? a : b;
}

/*
 * Karnik-Mendel w wersji uproszczonej: sortujemy reguly po wyjsciu y,
 * potem sprawdzamy kazdy punkt przelaczenia k.
 */
static float type_reduce(const float *lo, const float *up, const float *y, int n)
{
    float fl[MAX_RULES], fu[MAX_RULES], ys[MAX_RULES];
    float yl = INF, yr = -INF;
    int i, j, k;

    for (i = 0; i < n; i++) {
        for (j = i; j > 0 && ys[j - 1] > y[i]; j--) {
            ys[j] = ys[j - 1];
            fl[j] = fl[j - 1];
            fu[j] = fu[j - 1];
        }
        ys[j] = y[i];
        fl[j] = lo[i];
        fu[j] = up[i];
    }

    for (k = 0; k <= n; k++) {
        float num_l = 0, den_l = 0, num_r = 0, den_r = 0;

        for (i = 0; i < n; i++) {
            float wl = i < k ? fu[i] : fl[i];
            float wr = i < k ? fl[i] : fu[i];

            num_l += wl * ys[i];
            den_l += wl;
            num_r += wr * ys[i];
            den_r += wr;
        }
        if (den_l > 0 && num_l / den_l < yl)
            yl = num_l / den_l;
        if (den_r > 0 && num_r / den_r > yr)
            yr = num_r / den_r;
    }
    if (yl > yr) /* zadna regula sie nie zapalila */
        return 0.0f;
    return (yl + yr) / 2.0f;
}

static void fuzzy_control(float err_cm, float derr_cm, float front_cm, FuzzyOut *out)
{
    Interval e[3] = {
        it2_mf(err_cm, -INF, -INF, -8.0f, 0.0f, FOU_ERR),
        it2_mf(err_cm, -8.0f, 0.0f, 0.0f, 8.0f, FOU_ERR),
        it2_mf(err_cm, 0.0f, 8.0f, INF, INF, FOU_ERR),
    };
    Interval de[3] = {
        it2_mf(derr_cm, -INF, -INF, -3.0f, 0.0f, FOU_DERR),
        it2_mf(derr_cm, -3.0f, 0.0f, 0.0f, 3.0f, FOU_DERR),
        it2_mf(derr_cm, 0.0f, 3.0f, INF, INF, FOU_DERR),
    };
    Interval f[3] = {
        it2_mf(front_cm, -INF, -INF, 20.0f, 45.0f, FOU_FRONT),
        it2_mf(front_cm, 20.0f, 45.0f, 45.0f, 80.0f, FOU_FRONT),
        it2_mf(front_cm, 45.0f, 80.0f, INF, INF, FOU_FRONT),
    };
    float lo[MAX_RULES], up[MAX_RULES], y[MAX_RULES];
    int i, j, n = 0;

    for (i = 0; i < 3; i++)
        for (j = 0; j < 3; j++) {
            lo[n] = minf(e[i].lo, de[j].lo);
            up[n] = minf(e[i].up, de[j].up);
            y[n] = STEER[i][j];
            n++;
        }
    out->steer = type_reduce(lo, up, y, n);

    for (i = 0; i < 3; i++) {
        lo[i] = f[i].lo;
        up[i] = f[i].up;
    }
    out->speed = type_reduce(lo, up, SPEED, 3);
}

#endif
