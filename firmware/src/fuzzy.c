/*
 * Sterownik interval type-2 Sugeno, krok po kroku:
 *
 * 1. Rozmywanie: każdy zbiór ma GÓRNĄ i DOLNĄ funkcję przynależności; pas
 *    między nimi to FOU (niepewność pomiaru sonaru). Wejście dostaje przedział
 *    [dolna, górna], a nie jedną liczbę.
 * 2. Reguły: siła reguły też jest przedziałem [min dolnych, min górnych].
 * 3. Redukcja typu (Karnik-Mendel): yl i yr – skrajne średnie ważone wyjść,
 *    gdy wagi mogą leżeć gdziekolwiek w swoich przedziałach.
 * 4. Wyostrzanie: wyjście = (yl + yr) / 2.
 *
 * Gdy FOU = 0, górna i dolna funkcja się zgadzają – zostaje zwykły type-1 Sugeno.
 */
#include "fuzzy.h"

/*
 * Reguły skrętu STEER[błąd][zmiana błędu], + = w lewo (od ściany):
 *                zbliża się   równolegle   oddala się
 *   za blisko        +1.0        +0.7         0.0
 *   ok               +0.7         0.0        -0.7
 *   za daleko         0.0        -0.7        -1.0
 */
static const float STEER[3][3] = {
    {1.0f, 0.7f, 0.0f},
    {0.7f, 0.0f, -0.7f},
    {0.0f, -0.7f, -1.0f},
};

/* Prędkość: z przodu blisko -> wolno, średnio -> pół gazu, daleko -> pełna. */
static const float SPEED[3] = {0.25f, 0.6f, 1.0f};

#if defined(CTRL_crisp)

/* Do której z trzech klas trafia x – ostre progi. */
static int crisp_class(float x, float low, float high)
{
    return x < low ? 0 : x > high ? 2 : 1;
}

/* Ostry odpowiednik: te same tabele reguł, członkostwo 0 lub 1. */
void fuzzy_control(float err_cm, float derr_cm, float front_cm, FuzzyOut *out)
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
#define FOU_ERR 3.0f   /* cm */
#define FOU_DERR 1.5f  /* cm na pętlę */
#define FOU_FRONT 6.0f /* cm */
#endif

typedef struct {
    float lo, up;
} Interval;

/* Trapez a <= b <= c <= d; trójkąt gdy b == c; ramię przez -INF / INF. */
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

/* Górna MF = trapez; dolna = ten sam trapez, ale „węższy” o fou z obu stron. */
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
 * Karnik-Mendel uproszczony: sortujemy reguły po wyjściu y, potem próbujemy
 * każdego punktu przełączenia k. yl bierze górne wagi „z lewej”, yr z prawej –
 * tak dostajemy minimalną i maksymalną możliwą średnią.
 */
static float type_reduce(const float *lo, const float *up, const float *y, int n)
{
    float fl[MAX_RULES], fu[MAX_RULES], ys[MAX_RULES];
    float yl = INF, yr = -INF;
    int i, j, k;

    for (i = 0; i < n; i++) {
        /* sortowanie wstawkowe po y */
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
    if (yl > yr) /* żadna reguła się nie załapała */
        return 0.0f;
    return (yl + yr) / 2.0f;
}

void fuzzy_control(float err_cm, float derr_cm, float front_cm, FuzzyOut *out)
{
    /* Błąd odległości: za blisko / ok / za daleko [cm]. */
    Interval e[3] = {
        it2_mf(err_cm, -INF, -INF, -8.0f, 0.0f, FOU_ERR),
        it2_mf(err_cm, -8.0f, 0.0f, 0.0f, 8.0f, FOU_ERR),
        it2_mf(err_cm, 0.0f, 8.0f, INF, INF, FOU_ERR),
    };
    /* Zmiana błędu od poprzedniej pętli: zbliża się / równolegle / oddala [cm]. */
    Interval de[3] = {
        it2_mf(derr_cm, -INF, -INF, -3.0f, 0.0f, FOU_DERR),
        it2_mf(derr_cm, -3.0f, 0.0f, 0.0f, 3.0f, FOU_DERR),
        it2_mf(derr_cm, 0.0f, 3.0f, INF, INF, FOU_DERR),
    };
    /* Odległość z przodu: blisko / średnio / daleko [cm]. */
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