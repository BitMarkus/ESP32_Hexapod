#include "const.h"

//////////////
// SONSTIGE //
//////////////

//Pi
const float Pi = 3.14159265f;

///////////////
// GEOMETRIE //
///////////////

//Längenangaben der Beinglieder für alle Beine
const int L_COX = 28;     //Länge Coxae [mm]
const int L_FEM = 55;     //Länge Femur [mm]
const int L_TIB = 80;     //Länge Tibiae [mm]
//Radius der Gelenke Gama (Sechseck) vom Ursprung des Koordinatensystems im Roboterzentrum [mm]
const int R_BASIS = 65;   //[mm]
//Winkel der Beine um das Roboterzentrum [Grad], gemessen von der x-Achse (vorne) gegen den Uhrzeigersinn
//Bein 0: vorne links, 1: vorne rechts, 2: mitte links, 3: mitte rechts, 4: hinten links, 5: hinten rechts
const float LEG_Angle[A_BEINE] = {30.0f, 330.0f, 90.0f, 270.0f, 150.0f, 210.0f};

////////////
// SERVOS //
////////////

//Array mit den Servovariablen erzeugen
//0: Servo-Pin an Polulu Maestro Serveo Treiber (18 Kanäle)
//1: dP_90
//2: P_90
//3: Servorichtung
//4: P_Min
//5: P_Max
//Kalibrierung am 27.04.2021 bei 6V
const int SERVO_Array[A_BEINE][A_GELENKE][6] =
{
  //Bein 0: vorne links
  {
    //Gelenk Gamma 1
    {14, 888, 1206, -1, 1000, 2253},
    //Gelenk Alpha 2
    {13, 866, 820, -1, 800, 2044},
    //Gelenk Beta 3
    {12, 896, 1291, 1, 650, 2300},
  },
  //Bein 1: vorne rechts
  {
    {17, 825, 1825, 1, 874, 2029},
    {16, 907, 2096, 1, 860, 2150},
    {15, 856, 1476, -1, 620, 2146},
  },
  //Bein 2: mitte links
  {
    {11, 884, 666, -1, 900, 2282},
    {10, 880, 829, -1, 651, 2120},
    {9, 935, 1282, 1, 650, 2250},
  },
  //Bein 3: mitte rechts
  {
    {8, 844, 2345, 1, 850, 2170},
    {7, 803, 2037, 1, 900, 2150},
    {6, 819, 1635, -1, 750, 2300},
  },
  //Bein 4: hinten links
  {
    {5, 866, 128, -1, 870, 2200},
    {4, 928, 820, -1, 760, 2150},
    {3, 850, 1221, 1, 600, 2180},
  },
  //Bein 5: hinten rechts
  {
    {2, 870, 2961, 1, 920, 2220},
    {1, 908, 2007, 1, 730, 2100},
    {0, 863, 1563, -1, 600, 2190}
  }
};

//////////////////////
// NEUTRAL-POSITION //
//////////////////////

//Parameter für die Neutralstellung des Roboters
//Vektor für Basis-Offset [mm]
//0:x, 1:y, 2:z
const Vec3f NTR_V_off = {0.0f, 0.0f, 60.0f};
//Array mit den Eulerwinkeln im Bogenmass
//0: Phi (x), 1: Theta (y), 2: Psi (z)
const float NTR_Euler_Ang[3] = {0.0f, 0.0f, 0.0f};
//Standweite = Abstand Gelenk Gamma zum TCP [mm]
const float NTR_dS = 70.0f; //70.0

//TCP der Neutralstellung für ein Bein berechnen (am Boden, z = 0)
//Der Fuß steht auf der Verlängerung von Roboterzentrum -> Gelenk Gamma
//im Abstand Basisradius + Standweite vom Zentrum
Vec3f getNtrTCP(int nr_leg)
{
  float r = R_BASIS + NTR_dS;
  float a = LEG_Angle[nr_leg] * (Pi / 180.0f);
  return Vec3f(r * std::cos(a), r * std::sin(a), 0.0f);
}

//////////////////////////////
// Bewegungseinschränkungen //
//////////////////////////////

//Kontrolle der Eulerwinkel und des Offsets
//Min/Max-Werte für die Bewegung der Roboterbasis (+/- um die Neutralstellung)
//X-Offset [mm]
const float J_dX_Offs = 30.0f; //30.0
//Y-Offset [mm]
const float J_dY_Offs = 30.0f; //30.0
//Z-Offset [mm]
//Soll in positive Richtung (nach oben) größer sein als in negative Richtung (Anstoßen der Basis am Boden)
const float J_dZ_Offs_neg = 20.0f; //20.0
const float J_dZ_Offs_pos = 40.0f; //40.0
//Rotation um die X-Achse (Phi) [Grad]
const float J_dPhi = 10.0f; //10.0
//Rotation um die Y-Achse (Theta) [Grad]
const float J_dTheta = 10.0f; //10.0
//Rotation um die Z-Achse (Psi) [Grad]
const float J_dPsi = 20.0f; //20.0

///////////
// MOTOR //
///////////

//Anzahl Cycles für die Gaits
//0: wave, 1: quadpod, 2: ripple, 3: tripod
const int MOT_Gait_Cycles[A_GAIT] = {6, 4, 3, 2};
//Return Stroke Cycle für jedes Gait für jedes Bein
//Gibt an, in welchem Abschnitt (Cycle) der Runde das Bein angehoben wird
//0: wave, 1: quadpod, 2: ripple, 3: tripod
const int MOT_Ret_Stroke[A_GAIT][A_BEINE]
{
  //wave gait: Bein 0-5
  {5, 6, 3, 4, 1, 2},
  //quadpod gait
  {1, 3, 4, 2, 1, 3},
  //ripple gait
  {1, 2, 3, 3, 2, 1},
  //tripod gait
  {1, 2, 2, 1, 1, 2}
};
//Konstante für die (mittlere) Schrittlänge [mm]
const float MOT_dX = 60.0f; //60.0
//Bereich der Schrittlänge [mm]: MOT_dX +/- MOT_dX_Range (30 bis 90 mm)
const float MOT_dX_Range = 30.0f;
//Konstante für die Schritthöhe, bzw. die Auslenkung nach oben [mm]
//gemessen vom Boden, für jedes Bein gleich
//Höchstens ca. 35 mm: Darüber erreicht das Bein in der Luft bei großer Schrittweite (90 mm)
//nicht mehr jede Position (die mittleren Beine kommen zu nah an die Hüfte, bzw. Servos laufen an den Anschlag)
const float MOT_dZ = 30.0f; //30.0

//Takt der Bewegungssteuerung: alle 20 ms (50 Hz) wird eine neue Position berechnet und gesendet
//Die Geschwindigkeit wird nicht mehr über die Wartezeit, sondern über die Schrittdauer gesteuert
const int MOT_dt_ms = 20;
const float MOT_dt = MOT_dt_ms / 1000.0f;
//Dauer der Schwingphase (Bein in der Luft) [s]
//Entspricht dem bisherigen Verhalten: 20 Einzelschritte mit 20 ms (schnell) bis 50 ms (langsam)
const float MOT_T_Swing_min = 0.4f;
const float MOT_T_Swing_max = 1.0f;
//Form der Flugkurve in waagrechter Richtung
//0 = gleichmäßige Bewegung (wie bisher), 1 = ganz sanftes Anfahren und Abbremsen (Smoothstep)
//0.25: Der Fuß setzt weicher auf als bisher, entfernt sich aber beim Abheben noch früh genug von der Hüfte
//Größere Werte: Beim Seitwärtslaufen mit 90 mm Schrittweite kämen die mittleren Beine in der Luft
//zu nah an die Hüfte (ab ca. 0.35 Servo am Anschlag, ab ca. 1.0 Position nicht erreichbar)
const float MOT_Swing_Ease = 0.25f;
//Rampen: maximale Änderung pro Sekunde
//Alle Sollwerte des Controllers werden damit "weich" gemacht, es gibt keine Sprünge mehr
const float MOT_Rate_Stride = 150.0f;                //[mm/s]: 0 -> 60 mm Schrittweite in 0,4 s
const float MOT_Rate_Turn = 40.0f * (3.14159265f / 180.0f);   //[rad/s]: 0 -> 20 Grad in 0,5 s
const float MOT_Rate_Speed = 2.0f;                   //[1/s]: langsam -> schnell in 0,5 s
const float MOT_Rate_Hight = 100.0f;                 //[mm/s]: 30 -> 60 mm in 0,3 s
const float MOT_Rate_Stance = 3.0f;                  //[1/s²]: z.B. beim Wechsel tripod -> wave
//Geschwindigkeitsbegrenzung
//Ein Bein am Boden darf höchstens so weit hinter die Neutralstellung wandern:
//halbe Schrittlänge + MOT_Reach_Margin
//Droht ein Bein weiter zu laufen (z.B. beim Losgehen oder beim Gait-Wechsel), wird der Körper langsamer
const float MOT_Reach_Margin = 8.0f;   //[mm]
const float MOT_K_Up_Time = 0.5f;      //[s]
const float MOT_K_Down_Time = 0.15f;   //[s]

//Rampen für die Körperhaltung (Neigen, Verschieben, Heben)
const float POSE_Rate_Lin = 100.0f;                  //[mm/s]
const float POSE_Rate_Ang = 60.0f * (3.14159265f / 180.0f);   //[rad/s]

/////////////////////////////////
// LAGESENSOR / GLEICHGEWICHT  //
/////////////////////////////////

//Pins des Lagesensors GY-521 (MPU6050), wie am Roboter verkabelt
//SCL lag früher auf Pin 21. Der schaltet beim Heltec V2 aber auch die Stromversorgung Vext
//(und damit möglicherweise das OLED-Display), deshalb jetzt Pin 23.
const int IMU_SDA = 22;
const int IMU_SCL = 23;
//Einbaulage: Der Sensor ist über Kopf montiert (Chip zeigt nach unten), umgedreht um seine Y-Achse
//-> y bleibt, x und z drehen das Vorzeichen um (am Roboter mit ESP32_Gyro_Test geprüft)
const int IMU_Mount[3][3] =
{
  {-1, 0,  0},
  { 0, 1,  0},
  { 0, 0, -1}
};
//Montage-Schiefstand [Grad], gemessen auf ebenem Boden mit ESP32_Gyro_Test (Befehl n)
//Roll + = linke Seite höher, Nick + = Vorderseite höher
const float IMU_Roll_Off = 0.97f;
const float IMU_Nick_Off = -3.57f;
//Komplementärfilter: Anteil des Gyros bei 50 Hz
//0.98: Der Gyro bestimmt die schnelle Bewegung, der Beschleunigungssensor korrigiert die Drift in ca. 1 s
//(Der Beschleunigungssensor allein wird durch jede Beinbewegung gestört)
const float IMU_Alpha = 0.98f;

//Regler für den Gleichgewichtssinn: messen, langsam korrigieren, festhalten
//Am Boden brummen die belasteten Servos. Jede neue Sollposition lässt sie erneut nachregeln,
//das verstärkt das Brummen (Messrauschen im Test ca. 3-fach) und der Regler jagt dem Rauschen hinterher.
//Deshalb wird nur korrigiert, wenn die Schräglage deutlich ist, und danach wird die Haltung festgehalten.
//Gemessen wird nur mit dem Beschleunigungssensor, stark geglättet (Gyro-Nullpunkt wandert unter Vibration)
const float LEV_Tau = 1.0f;           //Glättung der Messung [s]
//Pro Sekunde wird die Körperneigung um Ki mal die gemessene Schräglage nachgeführt
const float LEV_Ki_Stand = 0.5f;      //[1/s]
const float LEV_Ki_Walk = 0.3f;       //[1/s]
//Höchste Nachführgeschwindigkeit
const float LEV_Rate_Max = 2.0f * (3.14159265f / 180.0f);     //[rad/s]
//Ab dieser Schräglage wird korrigiert ...
const float LEV_Start = 1.5f * (3.14159265f / 180.0f);        //[rad]
//... bis sie kleiner als diese ist, dann wird die Haltung festgehalten
const float LEV_Stop = 0.4f * (3.14159265f / 180.0f);         //[rad]
//Größter Ausgleichswinkel
const float LEV_Max = 12.0f * (3.14159265f / 180.0f);        //[rad]
//Größte Körperneigung insgesamt (Stick + Ausgleich)
const float LEV_Max_Total = 15.0f * (3.14159265f / 180.0f);  //[rad]
//Nach dem Ausschalten kehrt der Körper mit dieser Geschwindigkeit in die normale Haltung zurück
const float LEV_Rate_Off = 10.0f * (3.14159265f / 180.0f);   //[rad/s]
