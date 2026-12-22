#include "basis.h"

///////////////////////
// Klassendefinition //
///////////////////////

//KONSTRUKTOREN

//Punkte P0_G im Konstruktor berechnen
//Die Gelenke Gamma liegen auf einem Kreis mit dem Radius R_BASIS um das Roboterzentrum
Basis::Basis()
{
  for(int i = 0; i < A_BEINE; i++)
  {
    float a = LEG_Angle[i] * (Pi / 180.0f);
    P0_G[i] = Vec3f(R_BASIS * std::cos(a), R_BASIS * std::sin(a), 0.0f);
  }
  //Ohne Rotation: Einheitsmatrizen (Standardkonstruktor der Matrix)
  V_off = NTR_V_off;
}

//KLASSENMETHODEN

//Methode zum Rotieren der Basis um die Eulerwinkel
//0: Phi, 1: Theta, 2: Psi im Bogenmass
//Zudem wird die rotierte Basis um das x,y,z-Offset verschoben
void Basis::basisTrans(const float *Euler_Ang, const Vec3f &V_off)
{
  //Rotationsmatrizen
  //Rotation um positive Winkel in rechtshändigem Koordinatensystem
  float cp = std::cos(Euler_Ang[0]), sp = std::sin(Euler_Ang[0]);
  float ct = std::cos(Euler_Ang[1]), st = std::sin(Euler_Ang[1]);
  float cs = std::cos(Euler_Ang[2]), ss = std::sin(Euler_Ang[2]);
  //Mx (Phi): Rotation um die x-Achse
  Matr4x4f Mx(1,  0,   0,   0,
              0,  cp,  -sp, 0,
              0,  sp,  cp,  0,
              0,  0,   0,   1);
  //My (Theta): Rotation um die y-Achse
  Matr4x4f My(ct,  0,  st,  0,
              0,   1,  0,   0,
              -st, 0,  ct,  0,
              0,   0,  0,   1);
  //Mz (Psi): Rotation um die z-Achse
  Matr4x4f Mz(cs,  -ss,  0,  0,
              ss,  cs,   0,  0,
              0,   0,    1,  0,
              0,   0,    0,  1);
  //Matrix-Multiplikation für Rotation um die drei körperfesten Raumachsen
  //Nur die erste Achse ist raumfest, die anderen Achsen entstehen bei der Rotation des Körpers
  //(wie bisher: Mx * My * Mz)
  M_rot = Mx * My * Mz;
  //Rotation Welt -> Körper: transponierte Matrix
  M_rot_T = M_rot.transpon_neu();
  //Verschiebung speichern
  this->V_off = V_off;
}

//Punkt vom Weltsystem ins Körpersystem umrechnen
//Zuerst die Verschiebung abziehen, dann zurückdrehen
Vec3f Basis::toBody(const Vec3f &P) const
{
  Vec3f P_body;
  M_rot_T.matr_x_vek(P - V_off, P_body);
  return P_body;
}

//Getter für die Gelenke Gamma im Körpersystem
Vec3f Basis::getP0_G(int nrleg) const
{
  return this->P0_G[nrleg];
}

//Getter für die Gelenke Gamma im Weltsystem (nach Rotation und Verschiebung)
Vec3f Basis::getP_G(int nrleg) const
{
  Vec3f P_G;
  M_rot.matr_x_vek(P0_G[nrleg], P_G);
  return P_G + V_off;
}

//Methode zur Ausgabe der Pukte P0_G
String Basis::printP0_G() const
{
  String strg_ausgabe = String("\nRoboterbasis (Zentrum in 0,0,0): P0_G:\n");
  for(int i = 0; i < A_BEINE; i++)
  {
    strg_ausgabe += "Bein ";
    strg_ausgabe += i;
    strg_ausgabe += ": ";
    strg_ausgabe += P0_G[i].printVec3();
    strg_ausgabe += "\n";
  }
  return strg_ausgabe;
}
//Methode zur Ausgabe der Pukte P_G
String Basis::printP_G() const
{
  String strg_ausgabe = String("\nRoboterbasis (nach Translation): P_G:\n");
  for(int i = 0; i < A_BEINE; i++)
  {
    strg_ausgabe += "Bein ";
    strg_ausgabe += i;
    strg_ausgabe += ": ";
    strg_ausgabe += getP_G(i).printVec3();
    strg_ausgabe += "\n";
  }
  return strg_ausgabe;
}
