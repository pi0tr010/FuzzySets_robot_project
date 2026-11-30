# Porównanie ANFIS i MLP - wyniki

Wygenerowane przez `python3 -m ml.train_compare`. RMSE/MAE w jednostkach wyjścia, MLP: średnia ± odchylenie z 5 inicjalizacji (seed), ANFIS jest deterministyczny.


## Robot - podążanie za ścianą (symulator)

Próbki train/val/test: 13128/6836/6304. ANFIS: [3, 3, 3] MF Gaussa, 27 reguł Sugeno 1. rzędu, 234 parametrów, MLP: 3-39-2 (tanh), 236 parametrów.

| wyjście | model | RMSE train | RMSE test | MAE test | R² test |
|---|---|---|---|---|---|
| steer | ANFIS | 0.0236 | **0.0240** | 0.0174 | 0.9960 |
| steer | MLP | 0.0290 | **0.0302** (0.0313 ± 0.0015) | 0.0215 | 0.9937 |
| speed | ANFIS | 0.0163 | **0.0185** | 0.0114 | 0.9941 |
| speed | MLP | 0.0202 | **0.0212** (0.0235 ± 0.0019) | 0.0143 | 0.9923 |

| model | parametry | epoki (najlepsza) | czas uczenia [s] | inferencja [µs/próbkę] |
|---|---|---|---|---|
| ANFIS | 234 | 300 (300) | 46.2 | 1.14 |
| MLP | 236 | 800 (800) | 70.9 | 0.51 |

![krzywe uczenia](figures/robot_learning.png)

![predykcje](figures/robot_predictions.png)

![funkcje przynależności ANFIS](figures/robot_mfs.png)


## Mackey-Glass - predykcja szeregu czasowego (t+6)

Próbki train/val/test: 400/100/500. ANFIS: [2, 2, 2, 2] MF Gaussa, 16 reguł Sugeno 1. rzędu, 96 parametrów, MLP: 4-16-1 (tanh), 97 parametrów.

| wyjście | model | RMSE train | RMSE test | MAE test | R² test |
|---|---|---|---|---|---|
| x(t+6) | ANFIS | 0.0024 | **0.0024** | 0.0018 | 0.9999 |
| x(t+6) | MLP | 0.0029 | **0.0028** (0.0030 ± 2.52e-04) | 0.0020 | 0.9998 |

| model | parametry | epoki (najlepsza) | czas uczenia [s] | inferencja [µs/próbkę] |
|---|---|---|---|---|
| ANFIS | 96 | 500 (169) | 0.3 | 0.57 |
| MLP | 97 | 3000 (2989) | 6.0 | 0.40 |

![krzywe uczenia](figures/mackey_learning.png)

![predykcje](figures/mackey_predictions.png)

![funkcje przynależności ANFIS](figures/mackey_mfs.png)


## sinc 2D - aproksymacja funkcji nieliniowej

Próbki train/val/test: 121/60/1681. ANFIS: [4, 4] MF Gaussa, 16 reguł Sugeno 1. rzędu, 64 parametrów, MLP: 2-16-1 (tanh), 65 parametrów.

| wyjście | model | RMSE train | RMSE test | MAE test | R² test |
|---|---|---|---|---|---|
| z | ANFIS | 0.0297 | **0.0447** | 0.0253 | 0.9064 |
| z | MLP | 0.0377 | **0.0348** (0.0427 ± 0.0064) | 0.0272 | 0.9432 |

| model | parametry | epoki (najlepsza) | czas uczenia [s] | inferencja [µs/próbkę] |
|---|---|---|---|---|
| ANFIS | 64 | 1000 (999) | 0.3 | 0.32 |
| MLP | 65 | 5000 (5000) | 7.4 | 0.14 |

![krzywe uczenia](figures/sinc_learning.png)

![predykcje](figures/sinc_predictions.png)

![funkcje przynależności ANFIS](figures/sinc_mfs.png)
