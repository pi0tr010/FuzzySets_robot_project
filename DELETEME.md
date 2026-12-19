# DELETEME: co jeszcze trzeba zrobić

Ten plik jest listą roboczą. Można go skasować, gdy projekt będzie gotowy do oddania.

Stan na teraz: szkic jest w `robot/` jako cztery zakładki `.ino` (`robot`, `fuzzy`, `jazda`, `sprzet`).
HAL, `.c` i `.cpp` są wywalone.
Symulator, Docker, Python i stare wyniki z symulacji też. Dokumentacja w Wordzie jest
skrócona (WIP). Po wgraniu trzeba potwierdzić przejazd na prawdziwym robocie.

## 1. Konsultacja z prowadzącym (najpierw to)

Zapytać wprost, zanim dopiszemy cokolwiek dużego:

- Czy wystarczy sam robot na Arduino, czy nadal wymaga **skryptów Pythona** z wytycznych
  („skrypty napisane w języku Python, gdzie znajduje się rozwiązanie problemu”).
- Czy na 4,5 wystarczy **IT2 Sugeno** jako uogólnienie, czy chce jeszcze przedziałowego Mamdaniego.
- Czy wymaga **porównania z wersją nierozmytą** (ostre if/else) i z type-1.
- Czy porównanie ma być na **prawdziwym robocie** (tak planujemy), i jakie pomiary uzna:
  czas przejazdu, liczba otarć / kolizji, czy robot dojechał, nagranie, tabela z kilku przejazdów.
- Czy dokumentacja ma mieć konkretną formę (strona tytułowa, spis treści, wzory, bibliografia).
- Czy trzeba pokazać, że problem **nie jest binarny** i że liczba wejść / zbiorów nie jest zaniżona
  (to są typowe powody oceny 3,0 w wytycznych).

Bez tej rozmowy nie warto pisać długiej dokumentacji ani dorabiać porównań.

## 2. Dokumentacja (`docs/dokumentacja.docx`)

Wersja obecna jest celowo krótka. Po konsultacji dopisać, nadal po polsku:

- Strona tytułowa: przedmiot, prowadzący, autor, data.
- Dokładniejszy opis problemu i dlaczego logika rozmyta, a nie same progi if/else.
- Uzasadnienie **każdego** progu funkcji przynależności i FOU (e, Δe, F), w oparciu o wymiary
  robota i korytarza, a nie tylko „bo tak jest w kodzie”.
- Uzasadnienie tablicy reguł, w tym zera na przekątnej (człon D, bez kołysania).
- Pełniejszy opis IT2: FOU, dolna/górna MF, siła reguły jako przedział, redukcja typu,
  wyostrzanie. Wzory można zostawić, ale muszą zgadzać się z `robot/robot.ino`.
- Opis logiki jazdy zgodny z kodem (głowica 30° / 90°, cel 21 cm, progi 25 / 50 / 40 cm,
  zawrót w ślepym zaułku, korekta boków). Stary opis z `dokumentacja.md` był nieaktualny.
- Schemat albo zdjęcie podłączenia HC-SR04, serwa i shieldu. Wcześniej w README był
  `docs/hc-sr04.png`, tego pliku w projekcie nie ma.
- Instrukcja uruchomienia już jest w skrócie; dopisać zasilanie silników i typowe usterki
  (zły kierunek koła: `MOTOR_LEFT_INVERT` / `MOTOR_RIGHT_INVERT`).
- Wnioski: co dało IT2 względem type-1 i względem ostrych reguł. Na razie bez liczb,
  bo pomiary mają być z prawdziwego robota.
- Spójność wykresów z kodem:
  - `docs/funkcje_przynaleznosci.png` ma na osi Δe podpis „cm / pętlę”. W szkicu zmiana
    błędu jest liczona jako **cm na 10 cm jazdy**. Albo poprawić podpis na wykresie,
    albo w dokumentacji jasno napisać, jaka jest jednostka w kodzie.
  - `docs/powierzchnia_sterowania.png` pokazuje skręt(e, Δe). Zostaje jako ilustracja sterownika.

Nie przywracać tabel i wykresów z symulatora, chyba że prowadzący sam o nie poprosi.

## 3. Rzeczy w kodzie do świadomej decyzji (algorytm jazdy bez zmian merytorycznych)

Szkic jest złożony z poprzedniego firmware. Progi, PWM, FOU i reguły zostały te same.
HAL zniknął: `millis()`, `delay()`, silniki, serwo i sonar są wołane bezpośrednio.
Na obronę trzeba umieć to wyjaśnić, a po konsultacji ewentualnie poprawić świadomie:

- `fuzzy_control` liczy **skręt i prędkość**, ale pętla bierze tylko `out.steer`.
  Prędkość jazdy wzdłuż ściany to stałe PWM 90. Wytyczne karzą zaniżoną liczbę wyjść.
  Albo podłączyć `out.speed` do PWM, albo w dokumentacji uczciwie opisać, że drugie wyjście
  jest w sterowniku, a robot zwalnia osobnym progiem 25 cm. Decyzja po konsultacji.
- W szkicu są zakomentowane `CTRL_t1` i `CTRL_crisp`. Do porównania na sprzęcie odkomentować
  jedną linię, wgrać i przejechać, **bez zmiany logiki IT2**.
- Arduino IDE kompiluje `.ino` jako C++. Na obronie: plik `.ino` jest wymagany, `Servo.h`
  jest biblioteką C++, reszta kodu jest w stylu C.
- Po tej przeróbce **wgrać szkic i przejechać labirynt**. Kompilacja pod Uno przeszła,
  ale jazdy na płytce jeszcze nie sprawdzaliśmy.

## 4. Pomiary na prawdziwym robocie (po konsultacji)

Zrobić na tym samym torze, tym samym zasilaniu i tej samej nawierzchni:

- Kilka przejazdów IT2: czy dojechał, czas, otarcia, uwagi (ślizganie, fałszywe echo z kartonu).
- Jeśli wymagane: te same przejazdy dla type-1 i dla ostrych reguł.
- Krótki komentarz do każdego przejazdu, nie sama tabela.
- Zdjęcia albo nagranie do obrony.
- Spisać ograniczenia: brak enkoderów, obrót na czas, poślizg `TURN_SLIP = 2.15`,
  jeden sonar na serwie, brak pomiaru z tyłu przy cofaniu.

## 5. Obrona: pytania, na które trzeba umieć odpowiedzieć

- Czym IT2 różni się od type-1 i po co FOU przy zaszumionym HC-SR04.
- Jak liczona jest siła reguły i co robi redukcja typu (yl, yr, średnia).
- Dlaczego Sugeno rzędu zerowego, a nie Mamdani (taniej na Uno).
- Skąd 3 wejścia i 3 zbiory na zmienną.
- Dlaczego głowica patrzy na prawą ścianę pod 30°, a cel to 21 cm.
- Co się dzieje, gdy echo nie wraca (przyjęte 200 cm).
- Czemu obroty są na czas i skąd 2,15.
- Co jest rozmyte, a co jest zwykłą regułą prawej ręki (obroty 90°, ślepy zaułek).

## 6. Porządki przed oddaniem

- Wgrać `robot/robot.ino` na Uno i potwierdzić, że robot jedzie tak samo jak wcześniej.
- Sprawdzić, czy w `docs/dokumentacja.docx` otwierają się oba rysunki.
- Uzupełnić dokumentację po konsultacji i dopiero wtedy uznać ją za wersję do oddania.
- Skasować ten plik (`DELETEME.md`), gdy lista będzie pusta.
- Nie dodawać z powrotem Dockera, symulatora ani katalogu `firmware/build`.
