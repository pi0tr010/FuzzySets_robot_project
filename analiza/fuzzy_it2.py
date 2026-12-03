"""Przedziałowy (interval type-2) sterownik Sugeno - to samo co firmware/src/fuzzy.c.

Wersja w Pythonie służy do wykresów i do zrozumienia algorytmu; robot w
symulatorze używa wersji w C (analiza/wykresy.py sprawdza, że obie dają te same
wyniki). Kroki:

1. Rozmywanie: każdy zbiór ma GÓRNĄ i DOLNĄ funkcję przynależności, pas
   pomiędzy nimi to ślad niepewności (FOU). Ostre wejście dostaje przedział
   przynależności [dolna, górna].
2. Reguły: siła odpalenia reguły to przedział [min dolnych, min górnych].
3. Redukcja typu (Karnik-Mendel): najmniejsza (yl) i największa (yr) średnia
   ważona wyjść reguł, gdy wagi mogą być dowolne w swoich przedziałach.
4. Wyostrzanie: y = (yl + yr) / 2.

Przy FOU = 0 dolna i górna funkcja są równe i jest to zwykły (type-1) Sugeno.
"""
INF = 1000.0

# (a, b, c, d) trapezów; trójkąt gdy b == c, ramię gdy a == b == -INF lub c == d == INF
ERR_SETS = {           # błąd odległości od ściany [cm], + = za daleko
    "za blisko": (-INF, -INF, -8.0, 0.0),
    "ok": (-8.0, 0.0, 0.0, 8.0),
    "za daleko": (0.0, 8.0, INF, INF),
}
DERR_SETS = {          # zmiana błędu od poprzedniej pętli [cm], + = oddala się
    "zbliża się": (-INF, -INF, -3.0, 0.0),
    "równolegle": (-3.0, 0.0, 0.0, 3.0),
    "oddala się": (0.0, 3.0, INF, INF),
}
FRONT_SETS = {         # odległość z przodu [cm]
    "blisko": (-INF, -INF, 20.0, 45.0),
    "średnio": (20.0, 45.0, 45.0, 80.0),
    "daleko": (45.0, 80.0, INF, INF),
}
FOU = {"err": 3.0, "derr": 1.5, "front": 6.0}

# STEER[błąd][zmiana błędu], + = skręt w lewo (od ściany)
STEER = [[1.0, 0.7, 0.0],
         [0.7, 0.0, -0.7],
         [0.0, -0.7, -1.0]]
SPEED = [0.25, 0.6, 1.0]


def trap(x, a, b, c, d):
    if x <= a or x >= d:
        return 0.0
    if x < b:
        return (x - a) / (b - a)
    if x <= c:
        return 1.0
    return (d - x) / (d - c)


def it2_mf(x, abcd, fou):
    """Przedział przynależności (dolna, górna). Dolna funkcja = ten sam trapez
    z podstawą zwężoną o fou z obu stron."""
    a, b, c, d = abcd
    return trap(x, a + fou, b, c, d - fou), trap(x, a, b, c, d)


def type_reduce(lo, up, y):
    """Karnik-Mendel najprościej: reguły posortowane po y, sprawdzamy każdy
    punkt przełączenia k. yl: górne wagi dla reguł poniżej k (ciągną w dół),
    yr: górne wagi od k w górę (ciągną w górę)."""
    rules = sorted(zip(y, lo, up))
    yl, yr = INF, -INF
    for k in range(len(rules) + 1):
        wl = [u if i < k else l for i, (_, l, u) in enumerate(rules)]
        wr = [l if i < k else u for i, (_, l, u) in enumerate(rules)]
        if sum(wl) > 0:
            yl = min(yl, sum(w * r[0] for w, r in zip(wl, rules)) / sum(wl))
        if sum(wr) > 0:
            yr = max(yr, sum(w * r[0] for w, r in zip(wr, rules)) / sum(wr))
    if yl > yr:  # żadna reguła nie odpaliła
        return 0.0
    return (yl + yr) / 2


def control(err, derr, front, type2=True):
    """Zwraca (skręt -1..1, prędkość 0..1)."""
    k = 1.0 if type2 else 0.0
    e = [it2_mf(err, s, k * FOU["err"]) for s in ERR_SETS.values()]
    de = [it2_mf(derr, s, k * FOU["derr"]) for s in DERR_SETS.values()]
    f = [it2_mf(front, s, k * FOU["front"]) for s in FRONT_SETS.values()]

    lo, up, y = [], [], []
    for i in range(3):
        for j in range(3):
            lo.append(min(e[i][0], de[j][0]))
            up.append(min(e[i][1], de[j][1]))
            y.append(STEER[i][j])
    steer = type_reduce(lo, up, y)
    speed = type_reduce([m[0] for m in f], [m[1] for m in f], SPEED)
    return steer, speed


def crisp_class(x, low, high):
    return 0 if x < low else 2 if x > high else 1


def control_crisp(err, derr, front):
    """Sterownik nierozmyty: te same tabele reguł, zbiory ostre (0/1),
    granice w punktach przecięcia funkcji przynależności."""
    return (STEER[crisp_class(err, -4.0, 4.0)][crisp_class(derr, -1.5, 1.5)],
            SPEED[crisp_class(front, 32.0, 62.0)])
