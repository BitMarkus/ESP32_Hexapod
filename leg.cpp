#include "leg.h"

///////////////////////
// Klassendefinition //
///////////////////////

//KONSTRUKTOREN

//Konstruktor ohne Parameter: mit 0 initialisieren
Leg::Leg() : Nr_Leg(0), Leg_Ang{0, 0, 0}, Leg_Status(false) {}
//Beinnummer mit dem Konstruktor initialisieren
Leg::Leg(const int nr) : Nr_Leg(nr), Leg_Ang{0, 0, 0}, Leg_Status(false) {}

//KLASSENMETHODEN

//Methode berechnet die Winkel Gamma, Alpha und Beta für die Gelenke der Beine
//Die Berechnung erfolgt im Körpersystem: Dort steht die Hüftachse (Gelenk Gamma) immer senkrecht
//Dadurch wird jedes Bein zu einer einfachen Aufgabe in einer senkrechten Ebene,
//und die Winkel sind auch bei geneigtem Körper exakt
//Ohne Neigung liefert die Methode genau die gleichen Winkel wie die bisherige Berechnung
//TCP_b: angestrebter TCP für das Bein im Körpersystem
//P0_G: Gelenk Gamma des Beins im Körpersystem
void Leg::calcLegAng(const Vec3f &TCP_b, const Vec3f &P0_G)
{
  //Neue Winkel werden zuerst in einem lokalen Array berechnet
  //Erst wenn alle drei Winkel gültig sind, werden sie übernommen
  //Bei einem Fehler behält das Bein seine letzte gültige Stellung (keine Mischung aus alt und neu)
  //0:Gamma, 1:Alpha, 2:Beta
  float New_Ang[A_GELENKE] = {0, 0, 0};
  bool valid = false;

  //Beinlängen als float
  const float fCOX = L_COX;
  const float fFEM = L_FEM;
  const float fTIB = L_TIB;

  //Vektor vom Gelenk Gamma zum TCP
  Vec3f V_G_TCP = TCP_b - P0_G;
  //Abstand in der xy-Ebene des Körpers
  float L_G_TCP_xy = std::sqrt(V_G_TCP.x * V_G_TCP.x + V_G_TCP.y * V_G_TCP.y);

  //L_G_TCP muss mindestens L_FEM lang sein, sonst ist der TCP zu nah am Gelenk G (wie bisher)
  //Steht der TCP direkt unter dem Gelenk Gamma, ist Gamma nicht definiert
  if(V_G_TCP.betrag() < fFEM || L_G_TCP_xy < 1.0f)
  {
    //Berechnung nicht moeglich: TCP zu nah am Gelenk Gamma!
    valid = false;
  }
  else
  {
    //////////////////////////
    // Berechnung von Gamma //
    //////////////////////////

    //Gamma ist der Winkel zwischen der Nullrichtung des Beins und der Richtung zum TCP (von oben gesehen)
    //Nullrichtung: Linke Beine zeigen nach links (+y), rechte Beine nach rechts (-y)
    //Positives Gamma: Bein zeigt nach vorne (+x)
    //atan2 liefert den Winkel im vollen Bereich -180° bis 180° mit dem richtigen Vorzeichen
    if(Nr_Leg == 0 || Nr_Leg == 2 || Nr_Leg == 4)
    {
      New_Ang[0] = std::atan2(V_G_TCP.x, V_G_TCP.y);
    }
    else
    {
      New_Ang[0] = std::atan2(V_G_TCP.x, -V_G_TCP.y);
    }

    ////////////////////////////////////
    // Femur und Tibia in der Beinebene //
    ////////////////////////////////////

    //Die Beinebene steht senkrecht und enthält Gelenk Gamma, Coxa und TCP
    //r: waagrechter Abstand vom Ende der Coxa (Punkt P_A) zum TCP
    //h: senkrechter Abstand (negativ, wenn der TCP unter dem Körper liegt)
    float r = L_G_TCP_xy - fCOX;
    float h = V_G_TCP.z;
    //Abstand L_TCP_A von P_A zum TCP
    float L_TCP_A2 = r * r + h * h;
    float L_TCP_A = std::sqrt(L_TCP_A2);

    //L_TCP_A darf nicht größer als L_TIB + L_FEM werden, ansonsten ist das Ziel nicht erreichbar!
    //L_TCP_A darf nicht kleiner als L_TIB - L_FEM werden, sonst kann das Bein nicht so weit einklappen!
    if(L_TCP_A > fTIB + fFEM || L_TCP_A < std::fabs(fTIB - fFEM))
    {
      //Berechnung nicht moeglich: TCP nicht erreichbar!
      valid = false;
    }
    else
    {
      /////////////////////////
      // Berechnung von Beta //
      /////////////////////////

      //Kosinussatz für Dreieck mit drei bekannten Seitenlängen
      //Beta: Innenwinkel zwischen Femur und Tibia
      New_Ang[2] = safeAcos((fFEM * fFEM + fTIB * fTIB - L_TCP_A2) / (2.0f * fFEM * fTIB));

      //////////////////////////
      // Berechnung von Alpha //
      //////////////////////////

      //Alpha: Winkel des Femurs gegenüber der Coxa (waagrecht), positiv = nach oben
      //= Winkel der Linie P_A -> TCP + Innenwinkel im Dreieck bei P_A (Kosinussatz)
      //Das Knie liegt immer oberhalb der Linie P_A -> TCP (Bein "schlägt nicht nach unten durch")
      New_Ang[1] = std::atan2(h, r) + safeAcos((fFEM * fFEM + L_TCP_A2 - fTIB * fTIB) / (2.0f * fFEM * L_TCP_A));

      //Berechnung erfolgreich
      valid = true;
    }
  }

  //Wenn die Servowinkel keine Zahl sind oder unendliche Zahlen (Kalkulation falsch),
  //ist die Berechnung ungültig
  if(valid)
  {
    for(int i = 0; i < A_GELENKE; i++)
    {
      if(std::isnan(New_Ang[i]) || std::isinf(New_Ang[i]))
      {
        valid = false;
      }
    }
  }

  //Nur gültige Winkel übernehmen
  //Sonst bleiben die letzten gültigen Winkel erhalten
  if(valid)
  {
    for(int i = 0; i < A_GELENKE; i++)
    {
      Leg_Ang[i] = New_Ang[i];
    }
  }
  //Bein-Status setzen (für Bein-LEDs)
  Leg_Status = valid;
}

//Getter für die Beinwinkel
float Leg::getLegAng(int nrjoint) const
{
  return this->Leg_Ang[nrjoint];
}
//Getter für den Bein-Status
bool Leg::getLegStat() const
{
  return this->Leg_Status;
}

//Ausgabe der Beinwinkel als String
String Leg::printLegAng() const
{
  String strg_ausgabe = String("Beinwinkel [Grad] ");
  strg_ausgabe += Nr_Leg;
  strg_ausgabe += ": ";
  strg_ausgabe += rad_in_grad(Leg_Ang[0]);
  strg_ausgabe += ", ";
  strg_ausgabe += rad_in_grad(Leg_Ang[1]);
  strg_ausgabe += ", ";
  strg_ausgabe += rad_in_grad(Leg_Ang[2]);
  strg_ausgabe += "\n";

  return strg_ausgabe;
}
