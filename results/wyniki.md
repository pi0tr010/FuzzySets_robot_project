# Porównanie sterowników (symulator)

Mapa `maps/demo.json`, seedy 1-10, limit 600 s. Wygenerowane przez `python3 -m analiza.porownanie`.

| sterownik | szum [cm] | dotarł do celu | czas do celu [s] | kolizje (suma) | śr. \|błąd\| odległości [cm] | śr. zmiana skrętu |
|---|---|---|---|---|---|---|
| it2 | 0.2 | 10/10 | 130.6 | 0 | 1.18 | 0.166 |
| t1 | 0.2 | 10/10 | 130.2 | 1 | 1.17 | 0.228 |
| crisp | 0.2 | 10/10 | 132.7 | 0 | 1.94 | 0.137 |
| it2 | 1.0 | 10/10 | 161.5 | 0 | 2.08 | 0.555 |
| t1 | 1.0 | 10/10 | 131.3 | 4 | 2.17 | 0.574 |
| crisp | 1.0 | 8/10 | 141.1 | 16 | 2.96 | 0.590 |
| it2 | 2.0 | 7/10 | 232.9 | 31 | 4.27 | 0.714 |
| t1 | 2.0 | 5/10 | 166.9 | 36 | 5.18 | 0.687 |
| crisp | 2.0 | 5/10 | 199.5 | 82 | 6.41 | 0.679 |

![trajektorie](trajektorie.png)
