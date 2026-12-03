/*
 * Przedziałowy (interval type-2) sterownik Sugeno do jazdy wzdłuż prawej ściany.
 *
 * Wejścia:
 *   err_cm    = odległość z prawej - cel (+ = za daleko od ściany)
 *   derr_cm   = zmiana err od poprzedniej pętli (+ = oddala się)
 *   front_cm  = wolna przestrzeń z przodu
 * Wyjścia:
 *   steer: -1..1, + = skręt w lewo (od ściany)
 *   speed:  0..1
 *
 * Kompilacja: -DCTRL_t1 – ten sam układ, ale type-1 (FOU = 0);
 *             -DCTRL_crisp – te same reguły, ostre zbiory (do porównania).
 */
#ifndef FUZZY_H
#define FUZZY_H

typedef struct {
    float steer;
    float speed;
} FuzzyOut;

void fuzzy_control(float err_cm, float derr_cm, float front_cm, FuzzyOut *out);

#endif