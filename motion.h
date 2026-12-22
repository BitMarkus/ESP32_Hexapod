#ifndef MOTION_H
#define MOTION_H

#include "const.h"
#include "functions.h"
#include "vector.h"

////////////////////////
// Klassendeklaration //
////////////////////////

//Klasse für die Bewegungsprogramme des Roboters (ersetzt die Klasse Motor)
//
//Grundidee:
//1) Die Fußpositionen werden gespeichert und jeden Takt weiterbewegt
//   (bisher wurden sie jeden Schritt aus der Schrittnummer neu berechnet, dadurch gab es Sprünge)
//2) Laufen, Drehen und Kurven sind EINE Bewegung: Schrittvektor (x, y) + Drehung pro Schritt
//   Alle Füße am Boden machen in jedem Takt exakt dieselbe starre Bewegung
//   (Drehung um einen gemeinsamen Drehpunkt) -> kein Bein kann gegenüber den anderen rutschen
//3) Füße in der Luft fliegen auf einer Kurve zum nächsten Zielpunkt:
//   erst senkrecht anheben, dann nach vorne schwingen, zum Schluss senkrecht aufsetzen
//4) Alle Sollwerte des Controllers laufen über Rampen -> weiches Losgehen, Anhalten und Umsteuern
//5) Beim Anhalten setzt jedes Bein noch einmal in die Neutralstellung um, erst dann steht der Roboter
//6) Gait-Wechsel sind jederzeit möglich: Die Füße bleiben, wo sie sind, nur der Rhythmus ändert sich
//   Eine Geschwindigkeitsbegrenzung sorgt dafür, dass dabei kein Bein zu weit nach hinten wandert
//
//Koordinatensystem: x = vorne, y = links, z = oben, Ursprung am Boden unter dem Roboterzentrum
class Motion
{
  //MEMBERVARIABEN

  private:

  //Ausgabe der Klasse
  //TCPs (Fußpunkte) aller Beine im Weltsystem
  Vec3f TCP[A_BEINE];
  //TCPs der Neutralstellung
  Vec3f TCP_ntr[A_BEINE];

  //Zustand der Beine
  //Bein in der Luft (Schwingphase = Return Stroke)
  bool In_Swing[A_BEINE];
  //Fortschritt der Schwingphase: 0 = Abheben, 1 = Aufsetzen
  float Swing_s[A_BEINE];
  //Fußpunkt beim Abheben
  Vec3f P_Lift[A_BEINE];
  //Bein soll abheben, wartet aber noch (z.B. weil ein Nachbarbein in der Luft ist)
  bool Pending[A_BEINE];
  //Bein steht in der Neutralstellung und muss beim Anhalten nicht mehr umsetzen
  bool Settled[A_BEINE];
  //Halbe Schrittlänge beim letzten Aufsetzen [mm] (für die Geschwindigkeitsbegrenzung)
  float Half_Land[A_BEINE];

  //Gait
  //0: wave -> Standard, 1: quadpod, 2: ripple, 3: tripod
  int Gait;
  int Gait_req;
  //Maximale Anzahl gleichzeitig angehobener Beine pro Gait
  int Max_Air[A_GAIT];
  //Phase innerhalb der Runde: 0 bis 1
  float Phase;
  //Roboter steht (alle Beine in der Neutralstellung, keine Bewegung)
  bool Standing;

  //Sollwerte vom Controller
  //Schrittvektor [mm]: Strecke, die der Körper während einer Standphase zurücklegt (nur x und y)
  Vec3f Stride_cmd;
  //Drehung des Körpers während einer Standphase [rad], positiv = gegen den Uhrzeigersinn (nach links)
  float Turn_cmd;
  //Schrittgeschwindigkeit 0 (langsam) bis 1 (schnell)
  float Speed_cmd;
  //Schritthöhe [mm]
  float Hight_cmd;

  //Über Rampen geglättete Werte (werden tatsächlich verwendet)
  Vec3f Stride;
  float Turn;
  float Speed;
  float Hight;
  //Geschwindigkeit der Standphase [Standphasen pro Sekunde]
  float Rate;
  //Faktor der Geschwindigkeitsbegrenzung 0 bis 1
  float K;

  //KONSTRUKTOREN

  public:

  //Konstruktor: Roboter steht in der Neutralstellung
  Motion();

  //KLASSENMETHODEN

  private:

  //Dauer der Schwingphase [s] für die aktuelle Geschwindigkeit
  float swingTime() const;
  //Geschwindigkeit der Phase [Runden pro Sekunde]
  float phaseRate() const;
  //Geschwindigkeit der Standphase, die zum Gait passt [Standphasen pro Sekunde]
  float stanceRateTarget() const;
  //Beginn der Schwingphase eines Beins innerhalb der Runde (0 bis 1)
  float slotStart(int nr_leg) const;
  //Prüft, ob die Phase den Beginn der Schwingphase des Beins überschritten hat
  bool slotCrossed(int nr_leg, float phase_old, float phase_new) const;
  //Schrittvektor des Körpers am Punkt p [mm pro Standphase] (Verschiebung + Drehung)
  Vec3f strideAt(const Vec3f &p) const;
  //Starre Bewegung der Füße am Boden für einen Anteil frac einer Standphase
  //Ergebnis: p_neu = Rotation(c, s) * p + w
  void flowParams(float frac, float &c, float &s, Vec3f &w) const;
  //Bewegung auf einen Punkt anwenden
  Vec3f applyFlow(const Vec3f &p, float c, float s, const Vec3f &w) const;
  //Zielpunkt zum Aufsetzen eines Beins
  Vec3f landingTarget(int nr_leg) const;
  //Fußpunkt während der Schwingphase
  Vec3f swingPos(int nr_leg) const;
  //Darf das Bein jetzt abheben? (kein Nachbarbein in der Luft, nicht zu viele Beine in der Luft)
  bool canLift(int nr_leg) const;
  //Zeit, bis ein wartendes Bein abheben kann [s]
  float blockTime(int nr_leg) const;
  //Maximaler Geschwindigkeitsfaktor, damit das Bein nicht zu weit nach hinten wandert
  float legLimit(int nr_leg, float phase, bool pending) const;
  //Beste Phase für einen neuen Gait bzw. für das Losgehen wählen
  void chooseBestPhase();

  public:

  //Sollwerte setzen (jeden Takt vom Controller)
  //stride: Schrittvektor [mm] (x = vorne, y = links), turn: Drehung pro Schritt [rad] (positiv = links)
  //speed: Schrittgeschwindigkeit 0 bis 1, hight: Schritthöhe [mm]
  void setCommand(const Vec3f &stride, float turn, float speed, float hight);
  //Gait wählen: 0: wave, 1: quadpod, 2: ripple, 3: tripod
  void setGait(int gait);
  //Einen Takt berechnen (dt in s)
  void update(float dt);

  //Getter
  //TCPs aller Beine (Array mit A_BEINE Einträgen)
  const Vec3f* getTCP() const;
  //Aktueller Gait
  int getGait() const;
  //Roboter steht?
  bool isStanding() const;
  //Bein in der Luft?
  bool isInSwing(int nr_leg) const;

  //Methode zur Ausgabe des Zustands
  String printState() const;
};

#endif
