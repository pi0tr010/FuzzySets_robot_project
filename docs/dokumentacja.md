# ANFIS vs sieć neuronowa MLP - robot przechodzący labirynt

Dokumentacja projektu zaliczeniowego z przedmiotu *Systemy rozmyte*.

Projekt porównuje system neuro-rozmyty **ANFIS** (Adaptive Neuro-Fuzzy Inference System, Jang 1993)
z klasyczną siecią neuronową **MLP** (perceptron wielowarstwowy) na trzech zbiorach danych:

1. **robot** - sterownik podążania za ścianą robota w labiryncie (dane zebrane w symulatorze),
2. **Mackey-Glass** - predykcja chaotycznego szeregu czasowego (klasyczny benchmark z pracy Janga),
3. **sinc 2D** - aproksymacja funkcji nieliniowej dwóch zmiennych (benchmark z pracy Janga).

Wytrenowany ANFIS jest domyślnym sterownikiem robota (kod C, ten sam na symulator i Arduino Uno).
Robot przechodzi labirynt `maps/demo.json` od startu do celu w 20 z 20 przebiegów testowych.

Spis treści:

1. [Wymagania i ich realizacja](#1-wymagania-i-ich-realizacja)
2. [Problem: robot w labiryncie](#2-problem-robot-w-labiryncie)
3. [Algorytm ANFIS](#3-algorytm-anfis)
4. [Algorytm MLP](#4-algorytm-mlp)
5. [Różnice między algorytmami](#5-różnice-między-algorytmami)
6. [Zbiory danych](#6-zbiory-danych)
7. [Metodyka eksperymentu](#7-metodyka-eksperymentu)
8. [Wyniki i komentarz - każdy zbiór osobno](#8-wyniki-i-komentarz---każdy-zbiór-osobno)
9. [Test w pętli zamkniętej - przejazd labiryntu](#9-test-w-pętli-zamkniętej---przejazd-labiryntu)
10. [Implementacja na mikrokontrolerze](#10-implementacja-na-mikrokontrolerze)
11. [Wnioski](#11-wnioski)
12. [Uruchomienie i struktura plików](#12-uruchomienie-i-struktura-plików)

---

## 1. Wymagania i ich realizacja

| wymaganie (ocena 5.0) | realizacja |
|---|---|
| porównanie ANFIS z dowolną siecią neuronową | ANFIS (własna implementacja, `ml/anfis.py`) vs MLP (`ml/mlp.py`), przy niemal równej liczbie parametrów |
| dokładny opis obu algorytmów | rozdziały 3, 4, 5 |
| różnice w wynikach dla każdego zbioru danych + sensowny komentarz do uczenia | rozdział 8 (trzy zbiory, tabele, krzywe uczenia, wykresy predykcji, funkcje przynależności przed i po uczeniu) i rozdział 9 (sterowanie robotem) |
| część praktyczna jako skrypty Python | katalog `ml/`, cały eksperyment uruchamia `./ml.sh` |
| dołączone zbiory uczące | katalog `data/` (`robot_wallfollow.csv`, `mackey_glass.csv`, `sinc2d.csv`) |
| dokumentacja projektu | ten plik, wyniki liczbowe w `results/` |

---

## 2. Problem: robot w labiryncie

### 2.1 Robot i symulator

Robot ma napęd różnicowy (dwa silniki DC, koła 65 mm, rozstaw 13 cm) i jeden sonar HC-SR04 na serwie
SG90, który obraca się co 30° od 0° (prawo) do 180° (lewo). Program robota jest napisany w C
(`firmware/`) i woła sprzęt wyłącznie przez `hal.h`. Symulator w Pythonie (`sim/`) uruchamia ten sam
program jako proces potomny i modeluje silniki, serwo, sonar (stożek 15°, szum, brak echa przy dużym
kącie padania) oraz kolizje (ruch jest blokowany, robot może się zaklinować). Parametr `seed`
symulacji zmienia szum czujników i silników, więc każdy seed to inny przejazd.

### 2.2 Strategia przejazdu

Robot jedzie metodą **prawej ręki**. Maszyna stanów (`firmware/src/robot.c`) ma trzy tryby:

- `FOLLOW` - jazda wzdłuż prawej ściany i skanowanie sonarem,
- `TURN_LEFT` - ściana z przodu, obrót o 90° w lewo,
- `TURN_RIGHT` - prawa ściana się skończyła: dojazd do środka przejścia i obrót o 90° w prawo.

Dodatkowo robot wykrywa utknięcie (zamrożony odczyt przodu, skręty w kółko w miejscu, brak reakcji
na sterowanie), wtedy cofa się o ok. 5 cm i skanuje otoczenie w poszukiwaniu wolnego kierunku.

### 2.3 Sterownik podążania za ścianą - miejsce na ANFIS / MLP

W trybie `FOLLOW` co pętlę wywoływany jest sterownik:

| | zmienna | zakres | opis |
|---|---|---|---|
| wejście 1 | `right_cm` | 0-35 cm | odległość od prawej ściany (sonar 0° i 30°, filtrowana) |
| wejście 2 | `front_cm` | 0-100 cm | odległość z przodu |
| wejście 3 | `angle_deg` | ±25° | kąt robota względem prawej ściany, z pomiarów 0° i 30° |
| wyjście 1 | `steer` | -1 ... 1 | skręt (+ w lewo) |
| wyjście 2 | `speed` | 0 ... 1 | prędkość |

Wyjścia zamieniane są na PWM silników: `base = 50·(0.3 + 0.7·speed)`, `diff = 50·0.35·steer`,
lewy = `base - diff`, prawy = `base + diff`.

Sterownik wybiera się przy kompilacji: `make -C firmware sim CONTROLLER=anfis|mlp|tsk`.
Domyślny jest `anfis`.

- **TSK** (`firmware/src/fuzzy.c`) - ręcznie zaprojektowany sterownik rozmyty Takagi-Sugeno 0. rzędu
  (9 reguł "błąd odległości × kąt" i reguła zwalniania przed ścianą). Pełni rolę **eksperta
  (nauczyciela)**, z którego zachowania uczone są ANFIS i MLP.
- **ANFIS** (`firmware/src/anfis.c`) - parametry z uczenia (`firmware/include/anfis_params.h`).
- **MLP** (`firmware/src/mlp.c`) - parametry z uczenia (`firmware/include/mlp_params.h`).

Zadaniem obu modeli jest odtworzyć zachowanie eksperta z danych (*imitation learning*). Model, który
zrobi to dokładniej, będzie lepiej jeździł w labiryncie.

---

## 3. Algorytm ANFIS

Implementacja: `ml/anfis.py` (uczenie, NumPy), `firmware/src/anfis.c` (wnioskowanie, C).

### 3.1 Struktura

ANFIS to sieć o pięciu warstwach, która jest dokładnie równoważna systemowi rozmytemu
Takagi-Sugeno-Kanga **1. rzędu**. Dla wejścia \(x = (x_1, \dots, x_n)\):

**Warstwa 1 - rozmywanie.** Każde wejście \(x_i\) ma \(m_i\) gaussowskich funkcji przynależności:

\[ \mu_{ij}(x_i) = \exp\left(-\frac{(x_i - c_{ij})^2}{2\sigma_{ij}^2}\right) \]

Parametry \(c_{ij}\) (środek) i \(\sigma_{ij}\) (szerokość) to **parametry przesłanek** (nieliniowe).

**Warstwa 2 - siła odpalenia reguł.** Podział siatkowy (*grid partition*): każda kombinacja
funkcji przynależności wejść tworzy regułę, więc reguł jest \(R = \prod_i m_i\). T-norma to iloczyn:

\[ w_r = \prod_{i=1}^{n} \mu_{i,k(r,i)}(x_i) \]

gdzie \(k(r,i)\) to numer funkcji przynależności wejścia \(i\) użytej w regule \(r\).

**Warstwa 3 - normalizacja.**

\[ \bar w_r = \frac{w_r}{\sum_{q=1}^{R} w_q} \]

**Warstwa 4 - następniki reguł (Sugeno 1. rzędu).** Każda reguła ma funkcję liniową wejść:

\[ f_r = p_{r,1} x_1 + \dots + p_{r,n} x_n + p_{r,0} \]

Współczynniki \(p_{r,\cdot}\) to **parametry następników** (liniowe).

**Warstwa 5 - wyjście.** Średnia ważona:

\[ y = \sum_{r=1}^{R} \bar w_r f_r \]

Reguła \(r\) czytana jest jak zwykła reguła rozmyta, np. dla robota: *JEŻELI right_cm jest MF2 I
front_cm jest MF3 I angle_deg jest MF1 TO steer = p₁·right + p₂·front + p₃·angle + p₀*.

Przy wielu wyjściach (robot: `steer` i `speed`) warstwy 1-3 są wspólne, a każde wyjście ma własne
następniki.

Liczba parametrów: \(2\sum_i m_i\) (przesłanki) \(+\; R\,(n+1)\,n_{out}\) (następniki).
Robot: \(2\cdot 9 + 27\cdot 4\cdot 2 = 234\).

### 3.2 Hybrydowa reguła uczenia (Jang 1993)

Kluczowa obserwacja: przy ustalonych przesłankach wyjście \(y\) jest **liniowe** względem
następników. Można więc zapisać \(y = A\,P\), gdzie wiersz macierzy \(A\) dla próbki to
\([\bar w_1 x_1, \dots, \bar w_1 x_n, \bar w_1, \;\dots,\; \bar w_R x_1, \dots, \bar w_R]\),
a \(P\) zawiera wszystkie \(p_{r,\cdot}\). Jedna epoka składa się z dwóch przebiegów:

1. **Przebieg w przód - metoda najmniejszych kwadratów (LSE).** Przy ustalonych \(c, \sigma\)
   liczymy \(A\) dla całego zbioru uczącego i rozwiązujemy dokładnie
   \[ P = (A^T A + \lambda N I)^{-1} A^T Y \]
   (\(\lambda = 10^{-6}\) to mała regularyzacja grzbietowa dla stabilności numerycznej, gdy
   niektóre reguły prawie nie odpalają). Następniki są optymalne w jednym kroku, bez iteracji.

2. **Przebieg wstecz - gradient dla przesłanek.** Przy ustalonych \(P\) liczymy gradient błędu
   średniokwadratowego \(L = \frac{1}{N\,n_{out}}\sum (y - t)^2\) względem \(c\) i \(\sigma\),
   propagując go wstecz przez warstwy 5 → 1:
   \[ \frac{\partial y}{\partial \ln w_r} = \bar w_r (f_r - y), \qquad
      \frac{\partial \ln w_r}{\partial c_{ij}} = \frac{x_i - c_{ij}}{\sigma_{ij}^2}, \qquad
      \frac{\partial \ln w_r}{\partial \sigma_{ij}} = \frac{(x_i - c_{ij})^2}{\sigma_{ij}^3} \]
   (dwa ostatnie tylko dla reguł, które używają funkcji \(\mu_{ij}\)). Krok wykonuje optymalizator
   **Adam** (\(\beta_1 = 0.9, \beta_2 = 0.999\)), a \(\sigma\) jest ograniczana od dołu (0.05), żeby
   funkcja przynależności nie zdegenerowała się do impulsu.

Dzięki LSE przestrzeń przeszukiwana gradientem jest mała (tylko \(2\sum m_i\) parametrów), a
następniki są zawsze globalnie optymalne dla bieżących przesłanek. Dlatego ANFIS uczy się w
dziesiątkach-setkach epok, a nie tysiącach.

### 3.3 Szczegóły implementacji

- **Standaryzacja**: wejścia i wyjścia są przeskalowane do średniej 0 i odchylenia 1 (parametry
  skalowania zapisywane są razem z modelem i używane w C).
- **Inicjalizacja przesłanek**: środki równomiernie między 1. a 99. percentylem wejścia, szerokość
  \(\sigma\) równa połowie odstępu (sąsiednie funkcje przecinają się na poziomie \(\mu \approx 0.61\)).
- **Stabilność numeryczna**: siły odpalenia liczone w dziedzinie logarytmów z odjęciem maksimum
  (przy wielu wejściach iloczyn gaussów potrafi wyjść poniżej zakresu `float`).
- **Wczesne zatrzymanie**: po każdej epoce liczony jest błąd na zbiorze walidacyjnym. Zapamiętywane
  są parametry z najlepszej epoki.
- ANFIS jest **deterministyczny** (inicjalizacja z danych, LSE i pełny gradient po całym zbiorze),
  więc jeden przebieg uczenia wystarcza.

---

## 4. Algorytm MLP

Implementacja: `ml/mlp.py` (scikit-learn `MLPRegressor`), `firmware/src/mlp.c` (wnioskowanie, C).

### 4.1 Struktura

Perceptron z jedną warstwą ukrytą (\(H\) neuronów, aktywacja tangens hiperboliczny) i liniowym
wyjściem:

\[ h = \tanh(W_1 x + b_1), \qquad y = W_2 h + b_2 \]

Liczba parametrów: \(H(n + 1) + n_{out}(H + 1)\). Robot: \(39\cdot 4 + 2\cdot 40 = 236\).

Z twierdzenia o uniwersalnej aproksymacji (Cybenko 1989, Hornik 1991) taka sieć przy dostatecznie
dużym \(H\) przybliża dowolną funkcję ciągłą na zbiorze zwartym. Tę samą własność ma ANFIS
(Jang 1993, przez równoważność z systemem rozmytym TSK), więc porównanie dotyczy **efektywności** obu
struktur przy tym samym budżecie parametrów, a nie samej zdolności aproksymacji.

### 4.2 Uczenie

Wszystkie wagi są uczone tą samą metodą: **propagacja wsteczna błędu** i optymalizator Adam.

- funkcja straty: błąd średniokwadratowy + regularyzacja L2 wag (\(\alpha = 10^{-5}\)),
- gradient liczony na mini-paczkach (64 / 32 / 16 próbek dla robota / Mackey-Glass / sinc), dane
  tasowane co epokę,
- współczynnik uczenia 0.002 (robot) i 0.003 (pozostałe),
- inicjalizacja wag losowa (Glorot), więc wynik zależy od ziarna. Uczenie powtarzane jest dla
  **5 ziaren**; do eksportu wybierany jest model z najmniejszym błędem **walidacyjnym**. W tabelach
  podana jest też średnia i odchylenie błędu testowego ze wszystkich 5 ziaren,
- uczenie epoka po epoce (`partial_fit`), z takim samym wczesnym zatrzymaniem jak w ANFIS
  (zapamiętanie wag z najlepszej epoki walidacyjnej),
- standaryzacja wejść i wyjść identyczna jak w ANFIS.

---

## 5. Różnice między algorytmami

| cecha | ANFIS | MLP |
|---|---|---|
| reprezentacja wiedzy | reguły rozmyte JEŻELI-TO, każda opisuje lokalny fragment przestrzeni wejść | rozproszona w wagach, pojedyncza waga nie ma znaczenia |
| interpretowalność | funkcje przynależności i następniki można odczytać i porównać z wiedzą eksperta (rozdz. 8.1) | brak (czarna skrzynka) |
| lokalność | funkcje Gaussa: reguła działa tylko w swoim obszarze, poza danymi wyjście dąży do następnika najbliższej reguły | `tanh` działa globalnie, zmiana jednej wagi zmienia wyjście wszędzie |
| uczenie | hybrydowe: LSE (dokładnie, jeden krok) + gradient tylko dla przesłanek | gradient dla wszystkich wag |
| liczba epok | 300 / 500 / 1000 | 800 / 3000 / 5000 |
| zależność od inicjalizacji | brak (deterministyczny) | wynik zależy od ziarna (tabele: odchylenie z 5 ziaren) |
| skalowanie z liczbą wejść | wykładnicze: \(R = m^n\) reguł (przekleństwo wymiarowości podziału siatkowego) | liniowe: \(H(n+1)\) |
| koszt wnioskowania | \(\sum m_i\) wywołań `exp` + \(R\) iloczynów i funkcji liniowych | \(H\) wywołań `tanh` + 2 mnożenia macierzy |
| inicjalizacja z wiedzy eksperta | możliwa (reguły można wpisać ręcznie) | niemożliwa |

---

## 6. Zbiory danych

Wszystkie zbiory są w katalogu `data/`. Każdy jest dzielony na trzy rozłączne części:

- **uczący (train)** - do uczenia parametrów,
- **walidacyjny (val)** - tylko do wyboru najlepszej epoki (i najlepszego ziarna MLP),
- **testowy (test)** - nigdy nie jest używany w uczeniu, z niego pochodzą raportowane wyniki.

### 6.1 Robot - podążanie za ścianą (`data/robot_wallfollow.csv`)

Kolumny: `run, seed, driver, explore, right_cm, front_cm, angle_deg, steer, speed`.

Dane zbierane są w symulatorze (`ml/collect_robot_data.py`). Program robota skompilowany z
`-DLOG_TRAINING_DATA` w każdej pętli sterowania wypisuje wejścia sterownika (dokładnie te, które
widzi robot: zaszumione i przefiltrowane pomiary sonaru) oraz odpowiedź eksperta TSK.

**Etap 1 - jeździ ekspert** (16 przejazdów po 300 s, 16 812 próbek):

- 6 przejazdów bez zakłóceń,
- 6 przejazdów z losowym zakłóceniem skrętu o amplitudzie 0.4 i 4 z amplitudą 0.8 (`EXPLORE_STEER`).
  Zakłócenie trzyma się przez 3-10 pętli, więc robot zjeżdża z idealnego toru i dane pokazują, jak
  ekspert wraca na tor. Zapisywana etykieta to zawsze **niezakłócona** odpowiedź eksperta.

**Etap 2 - DAgger** (Ross, Gordon, Bagnell 2011; 8 przejazdów po 300 s, 9 456 próbek):
po etapie 1 uczone są ANFIS i MLP, a następnie to one prowadzą robota (4 przejazdy ANFIS, 4 MLP),
a ekspert etykietuje stany, które odwiedzają. Model uczony tylko na trajektoriach eksperta popełnia
małe błędy, które przenoszą go w stany nieobecne w danych (*distribution shift*), a tam błędy
rosną. DAgger dokłada do zbioru właśnie te stany. Oba modele są potem uczone od nowa na tym samym
połączonym zbiorze.

**Podział** według przejazdów, a nie losowo (próbki z jednego przejazdu są silnie skorelowane):
przejazd nr \(k\) trafia do zbioru testowego, gdy \(k \bmod 4 = 3\), do walidacyjnego, gdy
\(k \bmod 4 = 1\), w pozostałych przypadkach do uczącego. Wynik: 13 128 / 6 836 / 6 304 próbek.

### 6.2 Mackey-Glass (`data/mackey_glass.csv`)

Szereg chaotyczny z równania różniczkowego z opóźnieniem:

\[ \dot x(t) = \frac{0.2\,x(t-\tau)}{1 + x(t-\tau)^{10}} - 0.1\,x(t), \qquad \tau = 17,\; x(t \le 0) = 1.2 \]

całkowanego metodą Rungego-Kutty 4. rzędu z krokiem 0.1. Tak jak u Janga zadaniem jest predykcja
\(x(t+6)\) z \([x(t-18), x(t-12), x(t-6), x(t)]\) dla \(t = 118 \dots 1117\). Pierwsze 500 par to
zbiór uczący (z czego losowe 20% to walidacja), ostatnie 500 to zbiór testowy (przyszłość szeregu,
której model nie widział).

### 6.3 sinc 2D (`data/sinc2d.csv`)

\[ z = \frac{\sin x}{x}\cdot\frac{\sin y}{y}, \qquad (x, y) \in [-10, 10]^2 \]

Zbiór uczący to siatka 11×11 (121 punktów, co 2 jednostki), walidacyjny to 60 losowych punktów, a
testowy to gęsta siatka 41×41 (1681 punktów, co 0.5). Test sprawdza więc głównie **uogólnianie
między węzłami** siatki uczącej. Funkcja ma wąskie maksimum w zerze i pierścienie zafalowań, przez co
121 punktów to mało danych.

---

## 7. Metodyka eksperymentu

- **Uczciwe porównanie**: na każdym zbiorze oba modele mają prawie tę samą liczbę parametrów:

  | zbiór | ANFIS | MLP |
  |---|---|---|
  | robot | 3×3×3 MF → 27 reguł, 234 parametry | 3-39-2, 236 parametrów |
  | Mackey-Glass | 2×2×2×2 MF → 16 reguł, 96 parametrów | 4-16-1, 97 parametrów |
  | sinc 2D | 4×4 MF → 16 reguł, 64 parametry | 2-16-1, 65 parametrów |

- te same dane, ta sama standaryzacja, to samo kryterium wyboru epoki (walidacja),
- MLP dostaje więcej epok (pojedyncza epoka jest tańsza i MLP potrzebuje ich więcej, patrz krzywe
  uczenia), a także 5 losowych startów, z których wybierany jest najlepszy na walidacji,
- miary na zbiorze testowym: RMSE, MAE i współczynnik determinacji \(R^2\), w jednostkach
  oryginalnych (po odwróceniu standaryzacji),
- dodatkowo: czas uczenia (CPU, Docker) i czas wnioskowania na próbkę (Python, wektorowo),
- dla robota dodatkowo **test w pętli zamkniętej**: każdy sterownik przejeżdża labirynt dla 20 ziaren
  symulacji, z limitem 900 s.

Wszystkie liczby poniżej pochodzą z `results/metrics.md`, `results/metrics.json` i
`results/closed_loop.md`. Pipeline jest deterministyczny i daje te same wyniki przy każdym
uruchomieniu.

---

## 8. Wyniki i komentarz - każdy zbiór osobno

### 8.1 Robot - podążanie za ścianą

| wyjście | model | RMSE train | RMSE test | MAE test | R² test |
|---|---|---|---|---|---|
| steer | **ANFIS** | 0.0236 | **0.0240** | 0.0174 | 0.9960 |
| steer | MLP | 0.0290 | 0.0302 (5 ziaren: 0.0313 ± 0.0015) | 0.0215 | 0.9937 |
| speed | **ANFIS** | 0.0163 | **0.0185** | 0.0114 | 0.9941 |
| speed | MLP | 0.0202 | 0.0212 (5 ziaren: 0.0235 ± 0.0019) | 0.0143 | 0.9923 |

| model | parametry | epoki (najlepsza) | czas uczenia | wnioskowanie (Python) |
|---|---|---|---|---|
| ANFIS | 234 | 300 (300) | 46 s | 1.1 µs/próbkę |
| MLP | 236 | 800 (800) | 71 s (na 1 ziarno) | 0.5 µs/próbkę |

![krzywe uczenia - robot](../results/figures/robot_learning.png)

![predykcje - robot](../results/figures/robot_predictions.png)

![funkcje przynależności ANFIS - robot](../results/figures/robot_mfs.png)

**Komentarz.**

- ANFIS odtwarza eksperta dokładniej: RMSE skrętu jest o 21% niższe niż dla najlepszego z 5 MLP i
  o 23% niższe niż średnia MLP. Dla prędkości różnica wynosi 13% (21% względem średniej). Powód jest
  strukturalny: ekspert *jest* systemem rozmytym TSK. Jego wyjście to średnia ważona stałych
  następników przy trapezowych/trójkątnych funkcjach przynależności, czyli funkcja kawałkami gładka
  z płaskimi plateau (dobrze widać je na wykresie przebiegu `steer`). ANFIS z gaussowskimi funkcjami
  i liniowymi następnikami ma tę samą budowę "lokalne obszary + interpolacja". MLP musi te plateau
  i progi złożyć z globalnych funkcji `tanh`, więc na przejściach między plateau robi niewielkie
  oscylacje (pomarańczowa linia na wykresie).
- **Funkcje przynależności po uczeniu mają sens fizyczny.** Dla `right_cm` środkowa funkcja (pomarańczowa)
  przesunęła się dokładnie na **15 cm**, czyli zadaną odległość od ściany (`FOLLOW_CM = 15`), i
  bardzo się zwęziła. ANFIS sam odkrył, że najważniejsza granica decyzji to "za blisko / w sam raz /
  za daleko" wokół 15 cm. Środki `angle_deg` przesunęły się na ok. −11°, 0° i +12°, czyli na granice
  zbiorów "do ściany / równolegle / od ściany" eksperta (trapezy z plateau od ±12°). Dla `front_cm`
  pierwsza funkcja zawęziła się poniżej ~30 cm, czyli w obszar reguły zwalniania `f_near` (22-36 cm).
  To przykład interpretowalności ANFIS, której MLP nie daje.
- **Przebieg uczenia**: już w 1. epoce błąd ANFIS jest niski (0.06), bo następniki od razu są
  optymalne (LSE). Do ~50 epoki gradient szybko poprawia przesłanki, potem następuje długie plateau,
  a ok. 260 epoki błąd gwałtownie spada drugi raz. To moment, w którym środkowa funkcja
  przynależności `right_cm` "wskoczyła" na 15 cm i się zwęziła: gradient znalazł lepszy podział
  przestrzeni wejść, a LSE natychmiast przeliczyło do niego następniki. Takie skokowe zmiany są
  typowe dla ANFIS, bo przesunięcie jednej funkcji przynależności zmienia obszar działania wielu
  reguł naraz. Walidacja spada razem z błędem uczącym, więc model się nie przeucza (234 parametry
  przy 13 tys. próbek). Błąd walidacyjny jest wyższy od uczącego, bo do walidacji trafiły w
  całości inne przejazdy (z innymi zakłóceniami). MLP zbiega gładko, ale wolniej. Najlepsza epoka
  obu modeli jest ostatnią, więc oba skorzystałyby z dłuższego uczenia. MLP dostał jednak 2.7 razy
  więcej epok i 5 startów, a i tak nie dogonił ANFIS.
- **Wpływ DAgger.** Po etapie 1 (dane tylko od eksperta, wyniki wypisuje skrypt w kroku
  `train_compare robot`) było odwrotnie: test RMSE skrętu ANFIS 0.0383, MLP 0.0320. Zbiór testowy
  etapu 1 zawierał przejazd z silnym zakłóceniem (eksploracja 0.8), w którym robot często trafia w
  stany skrajne (bardzo blisko ściany, duże kąty). ANFIS z siatką 3×3×3 ma tam mało danych na
  regułę, a MLP lepiej ekstrapoluje. Po dołożeniu przejazdów DAgger (stany odwiedzane przez same
  modele) RMSE ANFIS spadło do 0.0240 (−37%), a MLP do 0.0302 (−6%). Zbiory testowe obu etapów nie
  są identyczne (w etapie 2 doszły dwa przejazdy DAgger), więc liczby te porównują raczej oba modele
  ze sobą niż etap z etapem. Mimo to ANFIS zyskuje wyraźnie więcej, bo jego reguły są lokalne: nowe
  dane trafiają do konkretnych reguł, a LSE dokładnie dopasowuje ich następniki. Wniosek praktyczny:
  dla ANFIS **pokrycie przestrzeni wejść danymi** jest ważniejsze niż dla MLP.
- Czas wnioskowania w Pythonie jest dla MLP ~2 razy krótszy (mnożenie macierzy jest bardzo
  zoptymalizowane), ale oba są rzędu mikrosekund. Na mikrokontrolerze decyduje liczba wywołań
  `exp`/`tanh`: ANFIS ma 9 `exp`, MLP 39 `tanh` (rozdz. 10).

### 8.2 Mackey-Glass

| model | RMSE train | RMSE test | MAE test | R² test | parametry | epoki (najlepsza) | czas uczenia |
|---|---|---|---|---|---|---|---|
| **ANFIS** | 0.0024 | **0.0024** | 0.0018 | 0.9999 | 96 | 500 (169) | 0.3 s |
| MLP | 0.0029 | 0.0028 (5 ziaren: 0.0030 ± 0.00025) | 0.0020 | 0.9998 | 97 | 3000 (2989) | 6.0 s |

![krzywe uczenia - Mackey-Glass](../results/figures/mackey_learning.png)

![predykcje - Mackey-Glass](../results/figures/mackey_predictions.png)

![funkcje przynależności ANFIS - Mackey-Glass](../results/figures/mackey_mfs.png)

**Komentarz.**

- Oba modele przewidują szereg bardzo dobrze (\(R^2 > 0.999\)), krzywe predykcji pokrywają się z
  szeregiem. ANFIS ma błąd testowy o ~15% niższy (0.0024 wobec 0.0028; względem średniej z 5 ziaren
  o ~22%). Wynik ANFIS jest tego samego rzędu co w pracy Janga (RMSE ≈ 0.0016 przy 16 regułach i
  dłuższym uczeniu).
- **Różnica w szybkości uczenia jest ogromna**: ANFIS osiąga minimum walidacyjne w 169 epoce i w
  0.3 s, MLP potrzebuje ~3000 epok i 6 s na jedno ziarno, czyli 20 razy dłużej. Dzieje się tak, bo
  zależność \(x(t+6)\) od opóźnionych próbek jest gładka i niemal lokalnie liniowa. 16 reguł z
  liniowymi następnikami, wyliczonymi jednym rozwiązaniem LSE, opisuje ją prawie od razu, a gradient
  poprawia tylko 16 parametrów przesłanek.
- **Przeuczenie ANFIS jest widoczne na krzywej**: po epoce 169 błąd uczący nadal spada, a walidacyjny
  rośnie. Wczesne zatrzymanie na zbiorze walidacyjnym jest tu potrzebne. Dalsze dostrajanie
  przesłanek dopasowuje się do szczegółów 400 próbek uczących. MLP nie wykazuje przeuczenia w 3000
  epok, ma natomiast skoki błędu (ok. 1250 i 2600 epoki), typowe dla Adama przy małych paczkach.
- Błąd testowy obu modeli jest równy uczącemu albo niższy od niego. Szereg Mackey-Glass jest
  stacjonarny (atraktor), więc druga połowa szeregu ma ten sam rozkład co pierwsza.

### 8.3 sinc 2D

| model | RMSE train | RMSE test | MAE test | R² test | parametry | epoki (najlepsza) | czas uczenia |
|---|---|---|---|---|---|---|---|
| ANFIS | 0.0297 | 0.0447 | 0.0253 | 0.9064 | 64 | 1000 (999) | 0.3 s |
| **MLP** | 0.0377 | **0.0348** (5 ziaren: 0.0427 ± 0.0064) | 0.0272 | 0.9432 | 65 | 5000 (5000) | 7.4 s |

![krzywe uczenia - sinc 2D](../results/figures/sinc_learning.png)

![predykcje - sinc 2D](../results/figures/sinc_predictions.png)

![funkcje przynależności ANFIS - sinc 2D](../results/figures/sinc_mfs.png)

**Komentarz.**

- Tu lepszy jest **MLP**: RMSE testowe 0.035 wobec 0.045 dla ANFIS. Średnio z 5 ziaren MLP ma
  jednak 0.043 ± 0.006, czyli tyle co ANFIS. Przewaga dotyczy więc najlepszej inicjalizacji
  wybranej na walidacji, a pojedynczy MLP może wypaść gorzej od ANFIS.
- ANFIS ma **mniejszy błąd uczący** (0.030 wobec 0.038), ale **większy testowy**, czyli wyraźnie
  gorzej uogólnia między węzłami siatki. Na mapie błędu widać, że błąd ANFIS skupia się w środku,
  przy wąskim maksimum funkcji. Siatka 4×4 gaussów ma tam za mało rozdzielczości: dla każdego wejścia
  są tylko 4 funkcje na przedział [−10, 10], a ostre maksimum o szerokości ~±3 opisują w praktyce 2
  reguły. Ich liniowe następniki dopasowane metodą LSE do zaledwie kilku punktów siatki przechodzą
  dokładnie przez te punkty, a między nimi "przestrzeliwują".
- MLP ma błąd rozłożony równomiernie: kombinacje `tanh` tworzą gładką, globalną powierzchnię, która
  przy 121 punktach lepiej interpoluje pierścienie zafalowań. Widoczne są natomiast artefakty w
  kształcie ukośnych "grzbietów" (wynik projekcji \(w^T x\) w neuronach), których ANFIS nie ma.
- Zgodnie z tabelą z rozdz. 5 to zbiór, na którym siatkowy ANFIS jest najsłabszy: mało danych i
  funkcja o zmiennej skali szczegółów. Więcej funkcji przynależności (np. 6×6 = 36 reguł) obniżyłoby
  błąd, ale przy równym budżecie parametrów (64) MLP rozdziela swoje "zasoby" elastyczniej.
- **Szybkość uczenia** znów przemawia za ANFIS: 1000 epok w 0.3 s wobec 5000 epok w 7.4 s
  (na ziarno). Najlepsza epoka obu modeli jest na samym końcu, więc oba zyskałyby na dłuższym
  uczeniu.

### 8.4 Podsumowanie zbiorów

| zbiór | lepszy na teście | różnica RMSE | szybsze uczenie |
|---|---|---|---|
| robot (steer) | ANFIS | −21% | ANFIS (mniej epok, deterministyczny) |
| robot (speed) | ANFIS | −13% | |
| Mackey-Glass | ANFIS | −15% | ANFIS (20×) |
| sinc 2D | MLP | +28% dla ANFIS (względem średniej MLP: +5%) | ANFIS (25×) |

ANFIS wygrywa tam, gdzie zależność jest lokalnie gładka i dobrze pokryta danymi (sterownik
rozmyty, szereg czasowy). MLP wygrywa przy małej liczbie danych i funkcji, której rozdzielczość
nie pasuje do sztywnej siatki reguł. Na wszystkich trzech zbiorach ANFIS uczy się o rząd wielkości
szybciej i nie zależy od losowej inicjalizacji.

---

## 9. Test w pętli zamkniętej - przejazd labiryntu

Najważniejszy test praktyczny: dokładność offline nie gwarantuje dobrej jazdy, bo błędy sterownika
się kumulują. Każdy sterownik przejeżdża labirynt `maps/demo.json` (31×31 komórek po 10 cm) dla
ziaren 1-20 (`ml/closed_loop.py`):

| sterownik | dotarł do celu | czas do celu [s] średnio (min-max) | kolizje (suma z 20 przejazdów) |
|---|---|---|---|
| TSK (ekspert) | 20/20 | 330.0 (248.6-718.3) | 3 |
| **ANFIS** | **20/20** | 302.8 (250.5-717.6) | 5 |
| MLP | 18/20 | 287.5 (250.4-718.9) | 45 |

Pełna tabela dla każdego ziarna: `results/closed_loop.md`.

![trajektorie](../results/figures/closed_loop_paths.png)

**Komentarz.**

- **ANFIS przejeżdża labirynt w 20/20 przebiegów**, tak jak ekspert. Typowy czas to ~250 s. Kilka
  przebiegów każdego sterownika trwa ~715 s: robot w jednym z rozwidleń trafia na dłuższą trasę
  (wzdłuż lewej i górnej krawędzi labiryntu, widoczna na rysunku), która metodą prawej ręki też
  prowadzi do celu. Ekspert wybrał ją 3 razy, ANFIS 2 razy, MLP raz.
- **MLP nie dojechał w 2 przebiegach** (ziarna 7 i 19) i ma 9 razy więcej kolizji. W obu
  przypadkach robot wjeżdża w przejście ustawiony lekko ukośnie, ociera się korpusem o ścianę lub
  jej narożnik i klinuje się. Procedury wychodzenia z utknięcia nie zawsze go uwalniają
  (ziarno 19: 32 kolizje w jednym miejscu). To zgodne z wynikami offline:
  większy błąd i oscylacje MLP przy przejściach między plateau eksperta (rozdz. 8.1) dają mniej
  precyzyjne ustawienie robota przed skrętem.
- Średni czas ANFIS jest krótszy niż eksperta, bo ANFIS rzadziej wybiera długą trasę. To efekt
  losowości (szum), a nie "lepszej" jazdy: przy krótkiej trasie czasy wszystkich trzech sterowników
  są praktycznie równe (~250 s).

**Zmiany w logice robota.** Przy testach na 20 ziarnach (wcześniej 10) wyszły trzy sytuacje, w
których robot (także ekspert TSK) klinował się korpusem o narożnik ściany, choć sonar pokazywał
wolną drogę. Do `robot.c` dodano:

- wykrywanie skrętów w kółko (4 skręty z rzędu bez jazdy pomiędzy) → cofnięcie i skan ucieczkowy,
- wykrywanie braku reakcji na sterowanie (silny skręt, a odległość od prawej ściany stoi przez ~2.5 s
  przy wolnym przodzie) → cofnięcie i obrót o 20° w żądaną stronę,
- cofnięcie ok. 5 cm przed istniejącym skanem ucieczkowym (bez niego obrót w miejscu bywa
  zablokowany przez ten sam narożnik).

Pozostała logika (reguła prawej ręki, skręty, wyrównywanie do ściany) jest bez zmian. Robot
przechodzi labirynt tak jak wcześniej.

---

## 10. Implementacja na mikrokontrolerze

- `ml/export_c.py` zapisuje parametry jako tablice `static const float` w
  `firmware/include/anfis_params.h` i `mlp_params.h`. Na AVR tablice trafiają do pamięci Flash
  (`PROGMEM`, makra w `model_rom.h`), w symulatorze są zwykłymi stałymi.
- `firmware/src/anfis.c` i `mlp.c` liczą dokładnie te same wzory co Python, łącznie ze standaryzacją.
- `ml/verify_c.py` kompiluje oba pliki C do biblioteki współdzielonej i porównuje ich wyjście z
  Pythonem na całym zbiorze testowym robota: maksymalna różnica wynosi \(4\cdot 10^{-7}\) (ANFIS) i
  \(9\cdot 10^{-7}\) (MLP), czyli na poziomie precyzji `float`.
- Kompilacja na ATmega328P (`make -C firmware avr-check`, Arduino Uno: 32 KB Flash, 2 KB RAM):

  | plik | kod + stałe (Flash) | RAM statyczny |
  |---|---|---|
  | `anfis.c` | 2334 B | 0 B |
  | `mlp.c` | 1886 B | 0 B |
  | `fuzzy.c` (TSK) | 2862 B | 0 B |
  | `robot.c` | 3655 B | 44 B |

  Parametry modeli nie zajmują RAM. Na stosie ANFIS potrzebuje ok. 60 B (9 przynależności + 2
  akumulatory), MLP ok. 170 B (39 neuronów ukrytych).
- Koszt obliczeń na jedno wywołanie: ANFIS ma 9 × `exp` i 27 reguł × (3 mnożenia + 2 × 3 mnożenia
  z dodawaniem), razem ~250 operacji zmiennoprzecinkowych. MLP ma 39 × `tanh` i 39 × 3 + 2 × 39
  mnożeń z dodawaniem, razem ~200 operacji. AVR nie ma sprzętowego `float`: jedna operacja to
  ~100-150 cykli, a `exp`/`tanh` kilka tysięcy cykli. Szacunkowo ANFIS potrzebuje więc ok. 3 ms, a
  MLP ok. 10 ms na pętlę sterowania przy 16 MHz. Różnicę robi liczba funkcji wykładniczych (9 wobec
  39). Oba czasy są małe wobec ~60 ms na jeden pomiar sonaru. Nie zmierzono ich na sprzęcie.

---

## 11. Wnioski

1. ANFIS dokładniej niż MLP o tej samej liczbie parametrów odwzorował rozmytego eksperta
   (RMSE skrętu −21%) i jako jedyny z modeli przejechał labirynt w 20/20 przebiegów. Struktura ANFIS
   (lokalne reguły + liniowe następniki) pasuje do problemu, który z natury jest regułowy.
2. Na szeregu Mackey-Glass ANFIS był dokładniejszy (−15%) i uczył się 20 razy szybciej. To
   potwierdza obserwację Janga, że hybrydowe uczenie LSE + gradient jest bardzo efektywne dla
   gładkich zależności.
3. Na sinc 2D, przy 121 punktach uczących, lepiej uogólniał MLP. ANFIS przeuczył się do węzłów
   siatki, bo siatka 4×4 reguł ma zbyt małą rozdzielczość przy ostrym maksimum funkcji. Słabością
   ANFIS jest sztywny podział siatkowy, który przy większej liczbie wejść rośnie wykładniczo.
4. ANFIS jest deterministyczny i interpretowalny: wyuczone funkcje przynależności sterownika robota
   same ustawiły się na zadanej odległości od ściany (15 cm) i na progach kątowych eksperta.
5. W uczeniu przez naśladowanie istotne jest pokrycie stanów, do których doprowadza sam model.
   Jedna iteracja DAgger poprawiła ANFIS o 37%, a jego skuteczność w labiryncie do 100%.

---

## 12. Uruchomienie i struktura plików

Cały eksperyment (Docker, bez okna graficznego, ok. 15 min):

```bash
./ml.sh                      # Linux / WSL
```

albo w PowerShellu na Windows:

```powershell
docker compose build
docker compose run --rm -T sim bash scripts/ml.sh
```

Poszczególne kroki (w kontenerze, `docker compose run --rm -T sim <polecenie>`):

```bash
python3 -m ml.collect_robot_data            # etap 1: dane od eksperta TSK
python3 -m ml.train_compare robot           # pierwsze modele
python3 -m ml.collect_robot_data --dagger   # etap 2: DAgger
python3 -m ml.train_compare                 # wszystkie zbiory, wykresy, eksport do C
python3 -m ml.verify_c                      # C == Python
python3 -m ml.closed_loop                   # labirynt, 20 ziaren x 3 sterowniki
```

Symulator z oknem (domyślnie sterownik ANFIS): `./run.sh`. Inny sterownik:
`make -C firmware sim CONTROLLER=mlp` albo `CONTROLLER=tsk`, a potem `B` w oknie symulatora.

```
ml/
  anfis.py              ANFIS: struktura, hybrydowe uczenie, wnioskowanie
  mlp.py                MLP: uczenie epoka po epoce, wczesne zatrzymanie
  datasets.py           zbiory robot / Mackey-Glass / sinc 2D, podziały
  collect_robot_data.py zbieranie danych robota (ekspert + DAgger)
  train_compare.py      uczenie, miary, wykresy, raport, eksport modeli robota
  export_c.py           zapis parametrów do nagłówków C
  verify_c.py           zgodność C z Pythonem
  closed_loop.py        test przejazdu labiryntu
  simrun.py             symulacja bez okna
data/                   zbiory danych (CSV)
results/                metrics.md / .json, closed_loop.md / .json, figures/*.png
firmware/src/anfis.c    wnioskowanie ANFIS w C
firmware/src/mlp.c      wnioskowanie MLP w C
firmware/src/fuzzy.c    ekspert TSK
firmware/src/robot.c    maszyna stanów robota
```

### Literatura

- J.-S. R. Jang, *ANFIS: Adaptive-Network-Based Fuzzy Inference System*, IEEE Trans. SMC 23(3), 1993.
- T. Takagi, M. Sugeno, *Fuzzy identification of systems and its applications to modeling and
  control*, IEEE Trans. SMC 15(1), 1985.
- M. C. Mackey, L. Glass, *Oscillation and chaos in physiological control systems*, Science 197, 1977.
- S. Ross, G. Gordon, D. Bagnell, *A Reduction of Imitation Learning and Structured Prediction to
  No-Regret Online Learning* (DAgger), AISTATS 2011.
- D. P. Kingma, J. Ba, *Adam: A Method for Stochastic Optimization*, ICLR 2015.
- K. Hornik, *Approximation capabilities of multilayer feedforward networks*, Neural Networks 4, 1991.
