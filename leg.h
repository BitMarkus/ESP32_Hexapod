#ifndef LEG_H
#define LEG_H

#include "const.h"
#include "functions.h"
#include "vector.h"

////////////////////////
// Klassendeklaration //
////////////////////////

//Klasse für die Berechnung der Gelenkwinkel eines Beins (inverse Kinematik)
class Leg
{
  //MEMBERVARIABEN

  private:

  //Nummer des Beins
  //0: vorne links, 1: vorne rechts, 2: mitte links, 3: mitte rechts, 4: hinten links, 5: hinten rechts
  int Nr_Leg;

  //Ausgabe der Kasse
  //Beinwinkel werden im Bogenmass in einem Array gespeichert
  //Gamma: Hüftwinkel für Horizontalrotation des Beins
  //Alpha: Winkel zwischen Coxa und Femur
  //Beta: Winkel zwischen Femur und Tibia
  //0:Gamma, 1:Alpha, 2:Beta
  float Leg_Ang[A_GELENKE];

  //Status des Beins (für Bein-LEDs)
  //false: TCP nicht erreichbar oder Berechnung fehlerhaft (NaN/INF)
  //true: fehlerfrei
  bool Leg_Status;

  //KONSTRUKTOREN

  public:

  //Konstruktor ohne Parameter: mit 0 initialisieren
  Leg();
  //Beinnummer mit dem Konstruktor initialisieren
  Leg(const int Nr_Leg);

  //KLASSENMETHODEN

  //Methode berechnet die Winkel Gamma, Alpha und Beta für die Gelenke des Beins
  //TCP_b: angestrebter TCP für das Bein IM KÖRPERSYSTEM
  //P0_G: Gelenk Gamma des Beins im Körpersystem
  void calcLegAng(const Vec3f &TCP_b, const Vec3f &P0_G);
  //Getter für die Beinwinkel
  float getLegAng(int nrjoint) const;
  //Getter für den Bein-Status
  bool getLegStat() const;

  //Ausgabe der Beinwinkel als String
  String printLegAng() const;
};

#endif
