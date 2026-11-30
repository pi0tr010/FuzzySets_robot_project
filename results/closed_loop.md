# Test w pętli zamkniętej (symulator)

Seedy 1-20 (szum czujników / silników), limit 900 s czasu symulacji. Wygenerowane przez `python3 -m ml.closed_loop`.

| sterownik | dotarł do celu | czas do celu [s] śr. (min-max) | kolizje (suma) |
|---|---|---|---|
| TSK | 20/20 | 330.0 (248.6-718.3) | 3 |
| ANFIS | 20/20 | 302.8 (250.5-717.6) | 5 |
| MLP | 18/20 | 287.5 (250.4-718.9) | 45 |

Szczegóły:

| seed | TSK | ANFIS | MLP |
|---|---|---|---|
| 1 | 252.8 s | 282.1 s | 251.4 s |
| 2 | 251.0 s | 254.5 s | 382.1 s |
| 3 | 384.3 s | 253.0 s | 252.4 s |
| 4 | 714.0 s | 254.2 s | 251.7 s |
| 5 | 252.5 s | 279.4 s | 259.7 s |
| 6 | 252.7 s | 253.1 s | 252.8 s |
| 7 | 252.7 s | 250.5 s | brak |
| 8 | 248.6 s | 717.6 s | 252.7 s |
| 9 | 255.5 s | 253.0 s | 252.7 s |
| 10 | 252.2 s | 262.6 s | 278.7 s |
| 11 | 709.7 s | 251.8 s | 251.5 s |
| 12 | 251.3 s | 252.6 s | 250.4 s |
| 13 | 254.4 s | 254.4 s | 254.2 s |
| 14 | 249.9 s | 254.5 s | 254.9 s |
| 15 | 250.6 s | 717.1 s | 252.7 s |
| 16 | 254.3 s | 253.9 s | 250.8 s |
| 17 | 293.2 s | 255.4 s | 718.9 s |
| 18 | 718.3 s | 250.8 s | 255.3 s |
| 19 | 250.9 s | 252.8 s | brak |
| 20 | 251.8 s | 253.1 s | 251.7 s |

![trajektorie](figures/closed_loop_paths.png)
