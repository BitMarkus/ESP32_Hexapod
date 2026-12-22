#include "functions.h"
#include "const.h"
#include <PS4Controller.h>

///////////////////////////
// Funktionsdefinitionen //
///////////////////////////

//Umrechnung von Rad in Grad und umgekehrt
//Funktion zur Umrechnung von Radians in Grad
float rad_in_grad(float rad)
{
    return rad * (180.0f / Pi);
}
//Funktion zur Umrechnung von Grad in Radians
float grad_in_rad(float grad)
{
    return grad * (Pi / 180.0f);
}
//PS4-Controller Initialisierung beim drücken der PS-Taste
//It needs to follow a pre-defined signature: return void and receive no arguments
//Just prints the value of the isConnected method, to confirm that the controller is indeed connected to the ESP32
void onConnect()
{
  Serial.println("PS4-Controller connected!");
  //Returns 1 if connected
  //Serial.println(PS4.isConnected());
  //Serial.println();
}
//map() Funktion für float Values
//Normale map() Funktion gibt nur long Values zurück
float mapf(float val, float in_min, float in_max, float out_min, float out_max)
{
  return (val - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}
//acos() mit Begrenzung des Arguments auf [-1, 1]
//Rundungsfehler (z.B. 1.0000001) wuerden sonst NaN ergeben
//NaN wird bewusst durchgereicht, damit der Aufrufer den Fehler erkennt
float safeAcos(float x)
{
  if(x > 1.0f) {x = 1.0f;}
  else if(x < -1.0f) {x = -1.0f;}
  return std::acos(x);
}
//Wert auf einen Bereich begrenzen
float clampf(float val, float min_val, float max_val)
{
  if(val < min_val) {return min_val;}
  if(val > max_val) {return max_val;}
  return val;
}
//Rampe: Wert bewegt sich höchstens um max_step auf den Zielwert zu
float rampTo(float val, float target, float max_step)
{
  if(target > val + max_step) {return val + max_step;}
  if(target < val - max_step) {return val - max_step;}
  return target;
}
