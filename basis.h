#ifndef BASIS_H
#define BASIS_H

#include "const.h"
#include "vector.h"
#include "matrix.h"

////////////////////////
// Klassendeklaration //
////////////////////////

//Klasse für die Roboterbasis (Körper)
//Beschreibt die Lage des Körpers (Eulerwinkel + Verschiebung) relativ zum Boden
//und rechnet Punkte vom Weltsystem (Boden) ins Körpersystem um
//
//Weltsystem: Ursprung am Boden unter dem Roboterzentrum der Neutralstellung, x = vorne, y = links, z = oben
//Körpersystem: Ursprung im Roboterzentrum, Achsen fest mit dem Körper verbunden
//Im Körpersystem stehen die Hüftachsen (Gelenke Gamma) immer senkrecht,
//dadurch wird die Beinberechnung einfach und ist auch bei geneigtem Körper exakt
class Basis
{
  //MEMBERVARIABEN

  private:

  //Punkte P0_G: Gelenke Gamma im Körpersystem (z = 0)
  Vec3f P0_G[A_BEINE];
  //Rotationsmatrix Körper -> Welt (aus den Eulerwinkeln)
  Matr4x4f M_rot;
  //Transponierte Rotationsmatrix = Rotation Welt -> Körper
  //Bei Rotationsmatrizen ist die Transponierte gleich der Inversen
  Matr4x4f M_rot_T;
  //Verschiebung des Körperzentrums im Weltsystem [mm]
  Vec3f V_off;

  //KONSTRUKTOREN

  public:

  //Konstruktor: Punkte P0_G berechnen
  Basis();

  //KLASSENMETHODEN

  //Methode zum Rotieren der Basis um die Eulerwinkel und Verschieben um das Offset
  //0: Phi, 1: Theta, 2: Psi im Bogenmass
  void basisTrans(const float *Euler_Ang, const Vec3f &V_off);
  //Punkt vom Weltsystem ins Körpersystem umrechnen
  Vec3f toBody(const Vec3f &P) const;
  //Getter für die Gelenke Gamma im Körpersystem
  Vec3f getP0_G(int nrleg) const;
  //Getter für die Gelenke Gamma im Weltsystem (nach Rotation und Verschiebung)
  Vec3f getP_G(int nrleg) const;

  //Methoden zur Ausgabe der Pukte P0_G und P_G
  String printP0_G() const;
  String printP_G() const;
};

#endif
