#include "motion.h"

///////////////////////
// Klassendefinition //
///////////////////////

//Nachbarbeine im Ring um den Körper
//Reihenfolge außen herum: 0 (vorne links) - 2 - 4 - 5 - 3 - 1 (vorne rechts) - 0
//Zwei Nachbarbeine dürfen nie gleichzeitig in der Luft sein (Standsicherheit)
static const int RING_NB[A_BEINE][2] = { {2, 1}, {0, 3}, {0, 4}, {1, 5}, {2, 5}, {4, 3} };

//Schwellen für "keine Bewegung"
static const float EPS_STRIDE = 1.0f;     //[mm]
static const float EPS_TURN = 0.0087f;    //[rad] = 0,5 Grad
//Ein Bein gilt als "in der Neutralstellung", wenn es weniger als EPS_SETTLE davon entfernt ist
static const float EPS_SETTLE = 1.0f;     //[mm]

//KONSTRUKTOREN

//Konstruktor: Roboter steht in der Neutralstellung
Motion::Motion()
{
  for(int b = 0; b < A_BEINE; b++)
  {
    TCP_ntr[b] = getNtrTCP(b);
    TCP[b] = TCP_ntr[b];
    P_Lift[b] = TCP_ntr[b];
    In_Swing[b] = false;
    Swing_s[b] = 0.0f;
    Pending[b] = false;
    Settled[b] = true;
    Half_Land[b] = 0.0f;
  }
  //Maximale Anzahl gleichzeitig angehobener Beine pro Gait aus der Tabelle MOT_Ret_Stroke bestimmen
  //wave: 1, quadpod: 2, ripple: 2, tripod: 3
  for(int g = 0; g < A_GAIT; g++)
  {
    int cnt[A_BEINE + 1] = {0};
    Max_Air[g] = 1;
    for(int b = 0; b < A_BEINE; b++)
    {
      cnt[MOT_Ret_Stroke[g][b]]++;
      if(cnt[MOT_Ret_Stroke[g][b]] > Max_Air[g]) {Max_Air[g] = cnt[MOT_Ret_Stroke[g][b]];}
    }
  }
  Gait = 0;
  Gait_req = 0;
  Phase = 0.0f;
  Standing = true;
  Stride_cmd = Vec3f();
  Turn_cmd = 0.0f;
  Speed_cmd = 0.0f;
  Hight_cmd = MOT_dZ;
  Stride = Vec3f();
  Turn = 0.0f;
  Speed = 0.0f;
  Hight = MOT_dZ;
  K = 0.0f;
  Rate = stanceRateTarget();
}

//KLASSENMETHODEN

//Dauer der Schwingphase [s] für die aktuelle Geschwindigkeit
//Wie bisher: unabhängig vom Gait
float Motion::swingTime() const
{
  return MOT_T_Swing_max - Speed * (MOT_T_Swing_max - MOT_T_Swing_min);
}

//Geschwindigkeit der Phase [Runden pro Sekunde]
//Eine Runde besteht aus MOT_Gait_Cycles Abschnitten, jeder so lang wie eine Schwingphase
float Motion::phaseRate() const
{
  return 1.0f / (MOT_Gait_Cycles[Gait] * swingTime());
}

//Geschwindigkeit der Standphase, die zum Gait passt [Standphasen pro Sekunde]
//Die Standphase dauert (MOT_Gait_Cycles - 1) Abschnitte
float Motion::stanceRateTarget() const
{
  return 1.0f / ((MOT_Gait_Cycles[Gait] - 1) * swingTime());
}

//Beginn der Schwingphase eines Beins innerhalb der Runde (0 bis 1)
float Motion::slotStart(int nr_leg) const
{
  return (float)(MOT_Ret_Stroke[Gait][nr_leg] - 1) / (float)MOT_Gait_Cycles[Gait];
}

//Prüft, ob die Phase im letzten Takt den Beginn der Schwingphase des Beins überschritten hat
bool Motion::slotCrossed(int nr_leg, float phase_old, float phase_new) const
{
  float st = slotStart(nr_leg);
  //Normalfall
  if(phase_new >= phase_old)
  {
    return (phase_old < st && st <= phase_new);
  }
  //Überlauf der Phase von 1 auf 0
  return (st > phase_old || st <= phase_new);
}

//Schrittvektor des Körpers am Punkt p [mm pro Standphase]
//Verschiebung + Anteil der Drehung (Drehung um die z-Achse: Turn x p)
Vec3f Motion::strideAt(const Vec3f &p) const
{
  return Vec3f(Stride.x - Turn * p.y, Stride.y + Turn * p.x, 0.0f);
}

//Starre Bewegung der Füße am Boden für einen Anteil frac einer Standphase
//Der Körper bewegt sich um frac * Stride und dreht sich um frac * Turn,
//die Füße am Boden bewegen sich genau entgegengesetzt
//Exakte Lösung für gleichbleibende Bewegung: Drehung um einen gemeinsamen Drehpunkt
//Ergebnis: p_neu = R(a) * p + w mit a = -Turn * frac
//Die Formel ist so umgestellt, dass sie auch für sehr kleine Drehungen (Geradeauslaufen) genau bleibt
void Motion::flowParams(float frac, float &c, float &s, Vec3f &w) const
{
  float a = -Turn * frac;
  c = std::cos(a);
  s = std::sin(a);
  //A = sin(a)/a, B = (1 - cos(a))/a
  float A, B;
  if(std::fabs(a) < 1.0e-4f)
  {
    A = 1.0f - a * a / 6.0f;
    B = 0.5f * a;
  }
  else
  {
    A = s / a;
    B = (1.0f - c) / a;
  }
  w = Vec3f(-frac * (A * Stride.x - B * Stride.y), -frac * (B * Stride.x + A * Stride.y), 0.0f);
}

//Bewegung auf einen Punkt anwenden (nur x und y, z bleibt)
Vec3f Motion::applyFlow(const Vec3f &p, float c, float s, const Vec3f &w) const
{
  return Vec3f(c * p.x - s * p.y + w.x, s * p.x + c * p.y + w.y, p.z);
}

//Zielpunkt zum Aufsetzen eines Beins
//Der Fuß wird so weit vorne aufgesetzt, dass er nach einer halben Standphase genau
//in der Neutralstellung steht und am Ende der Standphase gleich weit dahinter
//= Neutralstellung, um eine halbe Standphase "zurückgespult"
Vec3f Motion::landingTarget(int nr_leg) const
{
  float c, s;
  Vec3f w;
  flowParams(-0.5f, c, s, w);
  Vec3f t = applyFlow(TCP_ntr[nr_leg], c, s, w);
  t.z = 0.0f;
  return t;
}

//Fußpunkt während der Schwingphase
//Senkrecht: Sinuskurve mit der Schritthöhe (wie bisher)
//Waagrecht: vom Abhebepunkt zum Zielpunkt, Mischung aus gleichmäßiger Bewegung und
//sanftem Anfahren/Abbremsen (Smoothstep), Anteil über MOT_Swing_Ease
//Der Zielpunkt wird jeden Takt neu berechnet: Ändert sich die Richtung, fliegt das Bein mit
Vec3f Motion::swingPos(int nr_leg) const
{
  Vec3f tgt = landingTarget(nr_leg);
  float s = Swing_s[nr_leg];
  float smooth = s * s * (3.0f - 2.0f * s);
  float h = s + (smooth - s) * MOT_Swing_Ease;
  Vec3f p = P_Lift[nr_leg] + (tgt - P_Lift[nr_leg]) * h;
  p.z = Hight * std::sin(Pi * s);
  return p;
}

//Darf das Bein jetzt abheben?
//Nein, wenn schon so viele Beine in der Luft sind, wie der Gait erlaubt,
//oder wenn ein Nachbarbein in der Luft ist
bool Motion::canLift(int nr_leg) const
{
  int n_air = 0;
  for(int j = 0; j < A_BEINE; j++)
  {
    if(In_Swing[j]) {n_air++;}
  }
  if(n_air >= Max_Air[Gait]) {return false;}
  if(In_Swing[RING_NB[nr_leg][0]] || In_Swing[RING_NB[nr_leg][1]]) {return false;}
  return true;
}

//Zeit, bis ein wartendes Bein abheben kann [s]
float Motion::blockTime(int nr_leg) const
{
  float t_sw = swingTime();
  float t_nb = 0.0f;
  float t_min = 1.0e6f;
  int n_air = 0;
  for(int j = 0; j < A_BEINE; j++)
  {
    if(In_Swing[j])
    {
      n_air++;
      float tj = (1.0f - Swing_s[j]) * t_sw;
      if(tj < t_min) {t_min = tj;}
      if((j == RING_NB[nr_leg][0] || j == RING_NB[nr_leg][1]) && tj > t_nb) {t_nb = tj;}
    }
  }
  float t = t_nb;
  if(n_air >= Max_Air[Gait] && t_min > t) {t = t_min;}
  return t;
}

//Maximaler Geschwindigkeitsfaktor für ein Bein am Boden
//Das Bein darf bis zum Abheben höchstens bis "halbe Schrittlänge + MOT_Reach_Margin"
//hinter die Neutralstellung wandern
//Rückgabe: 1 = volle Geschwindigkeit möglich, 0 = Körper muss stehen bleiben, > 1 = keine Einschränkung
float Motion::legLimit(int nr_leg, float phase, bool pending) const
{
  if(In_Swing[nr_leg] || Settled[nr_leg]) {return 1.0e6f;}
  //Bewegungsrichtung des Körpers am Fuß (der Fuß bewegt sich entgegengesetzt)
  Vec3f v = strideAt(TCP[nr_leg]);
  float vlen = v.betrag();
  if(vlen < 0.5f || Rate <= 0.0f) {return 1.0e6f;}
  //Position des Fußes entlang seiner Bewegungsrichtung, positiv = hinter der Neutralstellung
  float pos = -((TCP[nr_leg].x - TCP_ntr[nr_leg].x) * v.x + (TCP[nr_leg].y - TCP_ntr[nr_leg].y) * v.y) / vlen;
  //Erlaubter Weg: halbe Schrittlänge (jetzt oder beim Aufsetzen, die größere) + Reserve
  float half_now = 0.5f * strideAt(TCP_ntr[nr_leg]).betrag();
  float lim = ((half_now > Half_Land[nr_leg]) ? half_now : Half_Land[nr_leg]) + MOT_Reach_Margin;
  float rem = lim - pos;
  if(rem <= 0.0f) {return 0.0f;}
  //Zeit bis zum Abheben [s]
  float t;
  if(pending)
  {
    t = blockTime(nr_leg);
  }
  else
  {
    float dphi = slotStart(nr_leg) - phase;
    if(dphi <= 0.0f) {dphi += 1.0f;}
    t = dphi / phaseRate();
  }
  if(t < MOT_dt) {t = MOT_dt;}
  //Weg bis zum Abheben bei voller Geschwindigkeit: vlen * Rate * t
  return rem / (vlen * Rate * t);
}

//Beste Phase für einen neuen Gait bzw. für das Losgehen wählen
//Es werden mehrere Startpunkte innerhalb der Runde ausprobiert
//Gewählt wird der, bei dem der Roboter am wenigsten abbremsen muss
void Motion::chooseBestPhase()
{
  int n = 4 * MOT_Gait_Cycles[Gait];
  float best = -1.0f;
  float best_phase = 0.0f;
  for(int j = 0; j < n; j++)
  {
    //Knapp vor einem Abschnittsbeginn, damit die Beine dieses Abschnitts im nächsten Takt abheben
    float ph = (float)j / (float)n - 1.0e-4f;
    if(ph < 0.0f) {ph += 1.0f;}
    float score = 1.0f;
    for(int b = 0; b < A_BEINE; b++)
    {
      float kb = legLimit(b, ph, false);
      if(kb < score) {score = kb;}
    }
    if(score > best + 1.0e-4f)
    {
      best = score;
      best_phase = ph;
    }
  }
  Phase = best_phase;
}

//Sollwerte setzen (jeden Takt vom Controller)
void Motion::setCommand(const Vec3f &stride, float turn, float speed, float hight)
{
  Stride_cmd = Vec3f(stride.x, stride.y, 0.0f);
  Turn_cmd = turn;
  Speed_cmd = clampf(speed, 0.0f, 1.0f);
  Hight_cmd = (hight > 0.0f) ? hight : 0.0f;
}

//Gait wählen: 0: wave, 1: quadpod, 2: ripple, 3: tripod
//Der Wechsel erfolgt im nächsten Takt
void Motion::setGait(int gait)
{
  if(gait >= 0 && gait < A_GAIT) {Gait_req = gait;}
}

//Einen Takt berechnen (dt in s)
void Motion::update(float dt)
{
  //Gibt der Controller eine Bewegung vor?
  bool cmd_zero = (Stride_cmd.betrag() < EPS_STRIDE) && (std::fabs(Turn_cmd) < EPS_TURN);

  ////////////////////
  // Gait-Wechsel   //
  ////////////////////

  //Die Füße bleiben, wo sie sind; Beine in der Luft fliegen zu Ende
  //Nur der Rhythmus (wann welches Bein abhebt) ändert sich
  if(Gait_req != Gait)
  {
    Gait = Gait_req;
    for(int b = 0; b < A_BEINE; b++) {Pending[b] = false;}
    if(Standing) {Phase = 0.0f;}
    else {chooseBestPhase();}
  }

  ////////////
  // Rampen //
  ////////////

  //Schrittvektor: Änderung des Vektors begrenzen (auch Richtungswechsel werden dadurch weich)
  Vec3f d = Stride_cmd - Stride;
  float dl = d.betrag();
  float step = MOT_Rate_Stride * dt;
  if(dl > step) {Stride = Stride + d * (step / dl);}
  else {Stride = Stride_cmd;}
  Turn = rampTo(Turn, Turn_cmd, MOT_Rate_Turn * dt);
  Speed = rampTo(Speed, Speed_cmd, MOT_Rate_Speed * dt);
  Hight = rampTo(Hight, Hight_cmd, MOT_Rate_Hight * dt);
  Rate = rampTo(Rate, stanceRateTarget(), MOT_Rate_Stance * dt);

  //Losgehen aus dem Stand
  if(!cmd_zero)
  {
    for(int b = 0; b < A_BEINE; b++) {Settled[b] = false;}
    if(Standing)
    {
      Standing = false;
      chooseBestPhase();
    }
  }
  //Im Stand bewegt sich nichts
  if(Standing) {return;}

  //Bewegt sich der Körper (nach den Rampen)?
  bool moving = (Stride.betrag() >= EPS_STRIDE) || (std::fabs(Turn) >= EPS_TURN);

  ///////////////////////////////
  // Geschwindigkeitsbegrenzung //
  ///////////////////////////////

  float k_lim = 1.0f;
  if(moving)
  {
    for(int b = 0; b < A_BEINE; b++)
    {
      float kb = legLimit(b, Phase, Pending[b]);
      if(kb < k_lim) {k_lim = kb;}
    }
  }
  //Faktor K folgt der Begrenzung weich (Bremsen etwas schneller als Beschleunigen)
  if(k_lim < K)
  {
    K -= dt / MOT_K_Down_Time;
    if(K < k_lim) {K = k_lim;}
  }
  else
  {
    K += dt / MOT_K_Up_Time;
    if(K > k_lim) {K = k_lim;}
  }
  if(K < 0.0f) {K = 0.0f;}

  //////////////////////////
  // 1) Beine in der Luft //
  //////////////////////////

  bool landed[A_BEINE];
  //Normaler Fortschritt der Schwingphase pro Takt
  float ds_nom = dt / swingTime();
  //Fortschritt der Phase in diesem Takt
  float dphase = phaseRate() * dt;
  float slot_width = 1.0f / (float)MOT_Gait_Cycles[Gait];
  for(int b = 0; b < A_BEINE; b++)
  {
    landed[b] = false;
    if(In_Swing[b])
    {
      //Schwingphase am Rhythmus ausrichten:
      //Das Bein soll genau am Ende seines Abschnitts aufsetzen, damit das nächste Bein nicht warten muss
      //Ohne diese Korrektur würden sich kleine Verspätungen (Bruchteile eines Takts) von Schritt zu Schritt aufsummieren
      //Hebt das Bein verspätet ab, schwingt es etwas schneller (höchstens 50 %)
      float ds = ds_nom;
      float in_slot = Phase - slotStart(b);
      if(in_slot < 0.0f) {in_slot += 1.0f;}
      if(in_slot < slot_width)
      {
        float rem_phase = slot_width - in_slot;
        if(rem_phase <= dphase) {ds = 1.0f - Swing_s[b];}
        else {ds = (1.0f - Swing_s[b]) * dphase / rem_phase;}
        ds = clampf(ds, 0.5f * ds_nom, 1.5f * ds_nom);
      }
      Swing_s[b] += ds;
      //Aufsetzen
      if(Swing_s[b] >= 1.0f)
      {
        TCP[b] = landingTarget(b);
        In_Swing[b] = false;
        Swing_s[b] = 0.0f;
        Half_Land[b] = 0.5f * strideAt(TCP_ntr[b]).betrag();
        landed[b] = true;
      }
      else
      {
        TCP[b] = swingPos(b);
      }
    }
  }

  ////////////////////////////////////////////////////
  // 2) Beine am Boden: gemeinsame, starre Bewegung //
  ////////////////////////////////////////////////////

  float c, s;
  Vec3f w;
  flowParams(Rate * K * dt, c, s, w);
  for(int b = 0; b < A_BEINE; b++)
  {
    if(!In_Swing[b] && !landed[b])
    {
      TCP[b] = applyFlow(TCP[b], c, s, w);
      TCP[b].z = 0.0f;
    }
  }

  /////////////////////////////////////
  // 3) Phase weiterzählen, Abheben  //
  /////////////////////////////////////

  float phase_old = Phase;
  Phase += phaseRate() * dt;
  while(Phase >= 1.0f) {Phase -= 1.0f;}
  for(int b = 0; b < A_BEINE; b++)
  {
    if(In_Swing[b] || landed[b]) {continue;}
    //Beim Anhalten: Steht das Bein schon in der Neutralstellung?
    if(cmd_zero && !moving)
    {
      Vec3f e = TCP[b] - TCP_ntr[b];
      if(e.betrag() < EPS_SETTLE) {Settled[b] = true;}
    }
    //Ist das Bein laut Gait an der Reihe?
    if(slotCrossed(b, phase_old, Phase)) {Pending[b] = true;}
    if(Pending[b])
    {
      //Bein steht schon in der Neutralstellung: Beim Anhalten nicht mehr umsetzen
      if(Settled[b])
      {
        Pending[b] = false;
      }
      //Abheben, wenn es die Standsicherheit erlaubt, sonst warten
      else if(canLift(b))
      {
        P_Lift[b] = TCP[b];
        In_Swing[b] = true;
        Swing_s[b] = 0.0f;
        Pending[b] = false;
      }
    }
  }

  //////////////////
  // 4) Stillstand //
  //////////////////

  //Alle Beine in der Neutralstellung und keine Bewegung: Roboter steht
  if(cmd_zero && !moving)
  {
    bool all = true;
    for(int b = 0; b < A_BEINE; b++)
    {
      if(!Settled[b] || In_Swing[b]) {all = false;}
    }
    if(all)
    {
      Standing = true;
      K = 0.0f;
    }
  }
}

//Getter
//TCPs aller Beine (Array mit A_BEINE Einträgen)
const Vec3f* Motion::getTCP() const
{
  return this->TCP;
}
//Aktueller Gait
int Motion::getGait() const
{
  return this->Gait;
}
//Roboter steht?
bool Motion::isStanding() const
{
  return this->Standing;
}
//Bein in der Luft?
bool Motion::isInSwing(int nr_leg) const
{
  return this->In_Swing[nr_leg];
}

//Methode zur Ausgabe des Zustands
String Motion::printState() const
{
  String strg_ausgabe = String("Gait: ");
  strg_ausgabe += Gait;
  strg_ausgabe += ", Phase: ";
  strg_ausgabe += Phase;
  strg_ausgabe += ", K: ";
  strg_ausgabe += K;
  strg_ausgabe += Standing ? ", steht\n" : ", laeuft\n";
  for(int b = 0; b < A_BEINE; b++)
  {
    strg_ausgabe += "Bein ";
    strg_ausgabe += b;
    strg_ausgabe += In_Swing[b] ? " Luft  " : " Boden ";
    strg_ausgabe += TCP[b].printVec3();
    strg_ausgabe += "\n";
  }
  return strg_ausgabe;
}
