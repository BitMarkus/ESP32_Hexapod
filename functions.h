#ifndef FUNCTIONS_H
#define FUNCTIONS_H

////////////////////////////
// Funktionsdeklarationen //
////////////////////////////

//Umrechnung von Rad in Grad und umgekehrt
float rad_in_grad(float rad);
float grad_in_rad(float grad);
//PS4-Controller Initialisierung beim drücken der PS-Taste
void onConnect();
//map() Funktion für float Values
//Normale map() Funktion gibt nur long Values zurück
float mapf(float val, float in_min, float in_max, float out_min, float out_max);
//acos() mit Begrenzung des Arguments auf [-1, 1]
//Rundungsfehler (z.B. 1.0000001) wuerden sonst NaN ergeben
float safeAcos(float x);
//Wert auf einen Bereich begrenzen
float clampf(float val, float min_val, float max_val);
//Rampe: Wert bewegt sich höchstens um max_step auf den Zielwert zu
//Wird für weiche Übergänge verwendet (keine Sprünge)
float rampTo(float val, float target, float max_step);

#endif
