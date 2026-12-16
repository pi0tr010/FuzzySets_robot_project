# Robot w labiryncie sterowany przedziałowym rozmytym regulatorem Sugeno (IT2)

Projekt zaliczeniowy z systemów rozmytych, zakres: **sterowanie rozmyte z uogólnieniem zbiorów
rozmytych (przedziałowe zbiory typu 2, wnioskowanie Sugeno)**.

## 1. Problem

Robot (Arduino Uno, dwa silniki DC, jeden czujnik ultradźwiękowy HC-SR04 na serwie) ma sam
przejechać labirynt od startu do celu. Używamy klasycznej **reguły prawej ręki**: robot cały czas
trzyma się prawej ściany. W labiryncie bez pętli (takim jak `maps/demo.json`) zawsze doprowadza
to do wyjścia.

Najtrudniejsza część to sama jazda wzdłuż ściany. Robot ma się trzymać w stałej odległości od
prawej ściany, nie uderzyć w nią, nie odjechać od niej i nie kołysać się. Do tego dochodzą
utrudnienia:

- pomiar sonaru jest zaszumiony, a wiązka ma 15° szerokości,
- przy dużym kącie padania echo w ogóle nie wraca,
- silniki działają bez enkoderów, a obroty są liczone tylko z czasu.

Nie jest to więc problem zero-jedynkowy. Pojęcia „trochę za blisko”, „prawie równolegle” czy
„ściana z przodu jest jeszcze daleko” są z natury nieostre, dlatego dobrze nadaje się do nich
logika rozmyta.

## 2. Dlaczego zbiory rozmyte typu 2

W zwykłym (type-1) zbiorze rozmytym każda wartość ma **jedną** liczbę przynależności. Kłopot w tym,
że sama funkcja przynależności jest też niepewna: nie wiadomo dokładnie, od ilu centymetrów
„ok” przechodzi w „za blisko”, a pomiar może się mylić o 1-2 cm.

**Przedziałowy zbiór rozmyty typu 2 (IT2)** ma dwie funkcje przynależności: górną $\overline{\mu}$
i dolną $\underline{\mu}$. Pas między nimi to **ślad niepewności (FOU, footprint of uncertainty)**.
Wejście dostaje więc przedział przynależności $[\underline{\mu}(x), \overline{\mu}(x)]$, a nie
jedną liczbę. Sterownik „wie”, że granica zbioru jest niepewna, i reaguje łagodniej w pobliżu
granic zbiorów, czyli tam, gdzie szum najczęściej zmienia decyzję.

Sterownik type-1 i ostry sterownik if/else, do których porównujemy IT2, mają **te same reguły**.
Różnią się tylko rodzajem zbiorów (sekcja 6).

## 3. Zmienne wejściowe i wyjściowe

Sonar na serwie mierzy w każdej pętli dwa kierunki: w prawo (serwo 0°) i do przodu (serwo 90°).
Jedna pętla trwa ok. 0,35 s. Z pomiarów liczymy:

| zmienna | znaczenie | jednostka |
|---|---|---|
| $e$ (wejście) | błąd odległości: $R - 17$ cm (+ = za daleko od ściany) | cm |
| $\Delta e$ (wejście) | zmiana błędu od poprzedniej pętli (+ = oddalamy się, − = zbliżamy) | cm / pętlę |
| $F$ (wejście) | wolna odległość z przodu | cm |
| skręt (wyjście) | −1 … 1, + = w lewo (od ściany) | – |
| prędkość (wyjście) | 0 … 1, część maksymalnej prędkości | – |

Wejścia $e$ i $\Delta e$ działają jak człony P i D regulatora PD. Samo $e$ nie wystarcza: robot,
który jest „ok”, ale jedzie skośnie na ścianę, musi skręcić już teraz. Wejście $F$ zwalnia robota
przed ścianą z przodu, żeby zatrzymał się na czas przed obrotem.

Wyjścia przelicza się na PWM silników:
`lewy = 90·prędkość − 25·skręt`, `prawy = 90·prędkość + 25·skręt`.

## 4. Funkcje przynależności

Każda zmienna ma 3 zbiory: trójkąt w środku i trapezy („ramiona”) na brzegach. Dolna funkcja to
ta sama figura z podstawą zwężoną z obu stron o FOU. Rdzeń (miejsce, gdzie $\mu = 1$) jest
wspólny, więc dla wartości typowych sterownik jest pewny, a niepewność dotyczy tylko przejść
między zbiorami.

![funkcje przynależności](../results/funkcje_przynaleznosci.png)

| zmienna | zbiory (górne funkcje) | FOU | uzasadnienie |
|---|---|---|---|
| $e$ | za blisko: ≤ −8 → 0; ok: −8 / 0 / 8; za daleko: 0 → ≥ 8 | 3 cm | Korytarz ma 40 cm, robot 15,6 cm szerokości, cel 17 cm od czujnika. Przy $e = -8$ do ściany zostaje ok. 2 cm luzu, więc to już na pewno „za blisko”. FOU 3 cm odpowiada niepewności pomiaru (szum, szerokość wiązki, skośne odbicie). |
| $\Delta e$ | zbliża się: ≤ −3 → 0; równolegle: −3 / 0 / 3; oddala się: 0 → ≥ 3 | 1,5 cm | Robot przejeżdża ok. 6 cm na pętlę. Zmiana o 3 cm to ok. 25° do ściany, czyli zdecydowanie skośna jazda. Różnica dwóch pomiarów ma szum √2 razy większy niż jeden pomiar, dlatego FOU jest względnie szerokie. |
| $F$ | blisko: ≤ 20 → 45; średnio: 20 / 45 / 80; daleko: 45 → ≥ 80 | 6 cm | Przy 20 cm robot staje i skręca w lewo, więc musi już jechać wolno. Od 80 cm można jechać pełną prędkością. |

## 5. Reguły

Skręt (9 reguł, pełna tablica $e \times \Delta e$):

| $e$ \ $\Delta e$ | zbliża się | równolegle | oddala się |
|---|---|---|---|
| **za blisko** | +1,0 (mocno w lewo) | +0,7 | 0,0 (już się oddala) |
| **ok** | +0,7 | 0,0 (jedź prosto) | −0,7 |
| **za daleko** | 0,0 (już się zbliża) | −0,7 | −1,0 (mocno w prawo) |

Przykład: „JEŻELI robot jest za blisko I zbliża się do ściany, TO skręć mocno w lewo (+1,0)”.
Tablica jest antysymetryczna, bo zachowanie przy prawej ścianie jest lustrzane. Reguły na
przekątnej „za blisko / oddala się” i „za daleko / zbliża się” dają 0. Robot już sam wraca na
właściwą odległość, a dodatkowy skręt dałby przeregulowanie (kołysanie). To właśnie rola członu D.

Prędkość (3 reguły): $F$ blisko → 0,25, $F$ średnio → 0,6, $F$ daleko → 1,0.

Reguły mają postać **Sugeno rzędu zerowego**: następnik to stała, a nie zbiór rozmyty. Dzięki temu
wnioskowanie jest bardzo tanie obliczeniowo, co ma znaczenie na Arduino.

## 6. Wnioskowanie IT2 Sugeno krok po kroku

Kod: `firmware/src/fuzzy.c` (wersja robota) i ta sama logika w `analiza/fuzzy_it2.py` (do
wykresów; skrypt `analiza/wykresy.py` sprawdza, że obie dają identyczne wyniki).

1. **Rozmywanie.** Dla każdego wejścia i zbioru liczymy przedział $[\underline{\mu}, \overline{\mu}]$.
2. **Siła odpalenia reguły** (iloczyn logiczny = minimum) to też przedział:
   $\underline{f}_i = \min(\underline{\mu}_{e}, \underline{\mu}_{\Delta e})$,
   $\overline{f}_i = \min(\overline{\mu}_{e}, \overline{\mu}_{\Delta e})$.
3. **Redukcja typu (Karnik-Mendel).** W zwykłym Sugeno wynik to średnia ważona
   $y = \sum f_i y_i / \sum f_i$. Tu każda waga może być dowolna w swoim przedziale, więc wynik
   też jest przedziałem $[y_l, y_r]$:
   - $y_l$ to najmniejsza możliwa średnia: reguły o małych $y_i$ biorą wagę górną, a reguły
     o dużych $y_i$ wagę dolną,
   - $y_r$ to największa: odwrotnie.

   Po posortowaniu reguł rosnąco po $y_i$ wystarczy sprawdzić każdy punkt przełączenia $k$:

   $$y_l = \min_k \frac{\sum_{i<k} \overline{f}_i y_i + \sum_{i\ge k} \underline{f}_i y_i}{\sum_{i<k} \overline{f}_i + \sum_{i\ge k} \underline{f}_i}, \qquad
     y_r = \max_k \frac{\sum_{i<k} \underline{f}_i y_i + \sum_{i\ge k} \overline{f}_i y_i}{\sum_{i<k} \underline{f}_i + \sum_{i\ge k} \overline{f}_i}$$

   Daje to dokładnie ten sam wynik co iteracyjny algorytm Karnika-Mendla. Przy 9 regułach to
   tylko 10 prób, więc prostsza wersja w zupełności wystarcza.
4. **Wyostrzanie:** $y = (y_l + y_r) / 2$.

Gdy FOU = 0, dolna funkcja równa się górnej, $y_l = y_r$, i sterownik staje się zwykłym
**type-1 Sugeno**. Tak budowany jest wariant porównawczy `t1`: ten sam kod, FOU = 0.

**Wariant ostry (`crisp`)** ma te same tablice reguł, ale zbiory są zero-jedynkowe, z granicami
w punktach przecięcia funkcji przynależności: $e$: ±4 cm, $\Delta e$: ±1,5 cm, $F$: 32 / 62 cm.
W każdej chwili działa więc dokładnie jedna reguła i wyjście zmienia się skokowo.

![powierzchnia sterowania](../results/powierzchnia_sterowania.png)

Powierzchnie sterowania IT2 i type-1 mają ten sam ogólny kształt, bo reguły są te same. Różnice
(prawy wykres) pojawiają się przy granicach zbiorów. W okolicy $\Delta e \approx \pm 1{,}5$ dolne
funkcje spadają do zera, przedział $[y_l, y_r]$ się poszerza, a wyjście IT2 jest tam
„ostrożniejsze”, czyli bliższe zera. Powierzchnia jest ciągła, ale ma w tym miejscu wyraźne
załamanie.

## 7. Logika robota (`firmware/src/robot.c`)

W każdej pętli robot mierzy $R$ (prawo) i $F$ (przód), a potem:

1. **prawa ściana się skończyła** ($R$ > 35 cm, potwierdzone drugim pomiarem): podjedź 24 cm
   (sonar jest ok. 10 cm przed osią kół, więc oś trafia na środek 40-centymetrowego przejścia),
   obróć się o 90° w prawo, wjedź 30 cm w nowy korytarz;
2. **ściana z przodu** ($F$ < 20 cm): obróć się o 90° w lewo w miejscu; jeśli ściana jest
   bliżej niż 10 cm, najpierw cofnij się o 8 cm, żeby tył robota nie zahaczył przy obrocie;
3. **robot utknął**: przez 6 pętli z rzędu pomiar $F$ się nie zmienia (±1 cm), mimo że robot
   powinien jechać do przodu, albo $R$ < 9 cm, czyli robot ociera się o prawą ścianę. Robot
   nie ma enkoderów, więc to jedyny sposób, żeby zauważyć, że stoi oparty o ścianę. Reakcja:
   cofnij się o 8 cm i obróć o 30° w lewo (od ściany);
4. **w przeciwnym razie**: sterownik rozmyty ustala skręt i prędkość.

Kolejność 1 → 2 → 4 to reguła prawej ręki: najpierw w prawo, potem prosto, na końcu w lewo.
Ślepy zaułek to dwa obroty w lewo z rzędu. Punkt 3 to mechanizm awaryjny: czas przejazdu się
nie liczy, ważne jest, żeby robot nie zablokował się na ścianie.

## 8. Badania

Liczby w tej sekcji i w `results/wyniki.md` policzono przy spadku sterownika 0,3 V. Po zmianie
na shield L293D (spadek ok. 1,8 V) robot jedzie wolniej, więc tabelę trzeba wygenerować
ponownie tym samym skryptem.

Skrypt `analiza/porownanie.py` uruchamia symulator bez okna (szybciej niż w czasie
rzeczywistym). Każdy z trzech sterowników przejeżdża labirynt `maps/demo.json` na 10 seedach
(różne realizacje szumu) i przy trzech poziomach szumu sonaru:

- 0,2 cm: nominalny HC-SR04 z symulatora,
- 1 cm: realistyczne warunki (nierówne ściany, drgania),
- 2 cm: test przeciążeniowy.

Limit czasu to 600 s symulacji. Mierzymy:

- czy robot dojechał do celu, i w jakim czasie,
- liczbę kolizji ze ścianami,
- średni |błąd| odległości od ściany, czyli jak dokładnie robot trzyma 17 cm,
- średnią zmianę skrętu między pętlami, czyli jak bardzo „nerwowe” jest sterowanie.

| sterownik | szum [cm] | dotarł do celu | czas do celu [s] | kolizje (suma) | śr. \|błąd\| [cm] | śr. zmiana skrętu |
|---|---|---|---|---|---|---|
| **IT2** | 0,2 | **10/10** | 130,6 | **0** | **1,18** | 0,166 |
| type-1 | 0,2 | 10/10 | 130,2 | 1 | 1,17 | 0,228 |
| ostry | 0,2 | 10/10 | 132,7 | 0 | 1,94 | 0,137 |
| **IT2** | 1,0 | **10/10** | 161,5 | **0** | **2,08** | 0,555 |
| type-1 | 1,0 | 10/10 | 131,3 | 4 | 2,17 | 0,574 |
| ostry | 1,0 | 8/10 | 141,1 | 16 | 2,96 | 0,590 |
| **IT2** | 2,0 | **7/10** | 232,9 | **31** | **4,27** | 0,714 |
| type-1 | 2,0 | 5/10 | 166,9 | 36 | 5,18 | 0,687 |
| ostry | 2,0 | 5/10 | 199,5 | 82 | 6,41 | 0,679 |

![trajektorie](../results/trajektorie.png)

Dodatkowo `analiza/wykresy.py` sprawdza sam sterownik, bez robota. Robot jedzie idealnie
($e = 1$, $\Delta e = 0$), pomiar ma szum o odchyleniu $\sigma$, a mierzymy rozrzut wyjścia
(skrętu):

![odporność na szum](../results/odpornosc_na_szum.png)

### Komentarz do wyników

- **IT2 jest najlepszy na każdym poziomie szumu.** Najczęściej dojeżdża do celu, ma najmniej
  kolizji i najdokładniej trzyma odległość od ściany. Przy szumie do 1 cm przejeżdża labirynt
  w 10/10 próbach bez żadnej kolizji.
- **Type-1 a IT2.** Reguły są te same, a różnica wynika wyłącznie z FOU. Type-1 przy szumie 1 cm
  też dojeżdża do celu, ale ociera się o ściany (4 kolizje), a IT2 nie ma żadnej. IT2
  w pobliżu granic zbiorów, gdzie szum najczęściej „przerzuca” pomiar z jednego zbioru do
  drugiego, daje łagodniejsze wyjście. Widać to też w teście samego sterownika: mniejszy rozrzut
  skrętu niż type-1 dla każdego $\sigma$.
- **Sterownik ostry a rozmyte.** Bez szumu ostry sterownik też dojeżdża, bo reguły są dobre.
  Trzyma jednak odległość gorzej (1,94 vs 1,18 cm), bo ma tylko trzy możliwe wartości skrętu
  i „martwą strefę” ±4 cm. Przy szumie 1 cm szum co chwilę przerzuca go między regułami.
  Robot jedzie zygzakiem, ma 16 kolizji i dwa razy nie dojechał. Przy 2 cm ma 82 kolizje.
  Sterowanie rozmyte daje płynne przejście między regułami, więc mały błąd pomiaru daje mały
  błąd wyjścia, a nie przeskok o całą regułę.
  - Niska „średnia zmiana skrętu” sterownika ostrego przy małym szumie nie oznacza spokojnej
    jazdy. Przez większość czasu wyjście wynosi dokładnie 0, a gdy się zmienia, to skokiem
    o 0,7.
- **Czas przejazdu** przy małym szumie jest prawie taki sam dla wszystkich (ok. 130 s).
  Wyznacza go droga według reguły prawej ręki i stała prędkość, a nie sterownik. Przy większym
  szumie czas rośnie, bo robot częściej się cofa (mechanizm awaryjny z rozdz. 7).
- **Mechanizm cofania** podniósł skuteczność IT2 przy szumie 2 cm z 4/10 do 7/10. Bez niego
  robot potrafił stać do końca próby oparty o prawą ścianę i bezskutecznie skręcać w lewo.
- **Ograniczenie.** Przy szumie 2 cm żaden wariant nie jest niezawodny. Kurs robota waha się wtedy
  o ±20°, a obroty o 90° są robione „na czas”, bez enkoderów, więc ten błąd przenosi się na nowy
  korytarz i robot zahacza o róg. Poprawa wymagałaby lepszego czujnika kursu (enkodery,
  żyroskop) albo filtracji pomiarów. To już wykracza poza ten prosty projekt.

## 9. Wnioski

- Przedziałowe zbiory typu 2 dodają do zwykłego sterownika Sugeno tylko jeden parametr na
  zmienną (szerokość FOU) i jeden krok obliczeń (redukcja typu). W zamian robot jest wyraźnie
  bardziej odporny na zaszumione pomiary.
- Logika rozmyta pozwoliła zapisać sterowanie jako 12 czytelnych reguł („za blisko i zbliża
  się → mocno w lewo”) zamiast strojenia wzmocnień regulatora PD. Ta sama tablica reguł
  z ostrymi zbiorami działa wyraźnie gorzej.
- Cały sterownik mieści się na Arduino Uno: ok. 4 KB kodu, brak zmiennych globalnych.

## 10. Uruchomienie

Wymagany Docker. Na Windows polecenia wpisuje się w PowerShellu w katalogu projektu (okno
symulatora wymaga WSL, patrz `README.md`).

```bash
./run.sh                                                  # symulator z oknem (Linux / WSL)
docker compose run --rm -T sim python3 -m analiza.porownanie   # badania z sekcji 8 (kilka minut)
docker compose run --rm -T sim python3 -m analiza.wykresy      # wykresy z sekcji 4, 6, 8
docker compose run --rm -T sim python3 -m analiza.porownanie --quick it2   # jeden szybki przejazd
```

Sterownik wybiera się przy kompilacji firmware:

```bash
make -C firmware sim CONTROLLER=it2     # przedziałowy type-2 (domyślny)
make -C firmware sim CONTROLLER=t1      # zwykły type-1
make -C firmware sim CONTROLLER=crisp   # ostre reguły
```

### Pliki

| plik | zawartość |
|---|---|
| `firmware/src/fuzzy.c` | sterownik IT2 Sugeno (oraz warianty `t1` i `crisp`) |
| `firmware/src/robot.c` | reguła prawej ręki, pomiary, obroty |
| `analiza/fuzzy_it2.py` | ten sam sterownik w Pythonie (czytelna wersja do nauki i wykresów) |
| `analiza/wykresy.py` | zgodność Python ↔ C, wykresy zbiorów, powierzchni sterowania i szumu |
| `analiza/porownanie.py` | badania w symulatorze: IT2 vs type-1 vs ostry |
| `results/` | wyniki i wykresy (generowane przez powyższe skrypty) |
| `docs/hc-sr04.png` | podłączenie HC-SR04 do shieldu L293D |
