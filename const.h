#ifndef CONST_H
#define CONST_H

#include "vector.h"

//Anzahl der Beine, der Gelenke pro Bein und der Gaits
//für die Initialisierung von Arrays
//Werden NUR hier definiert und von allen anderen Dateien über const.h eingebunden
#define A_BEINE 6
#define A_GELENKE 3
#define A_GAIT 4

//////////////
// SONSTIGE //
//////////////

//Pi
extern const float Pi;

///////////////
// GEOMETRIE //
///////////////

//Koordinatensystem: x = vorne, y = links, z = oben
//Ursprung: am Boden unter dem Roboterzentrum (Neutralstellung)

//Längenangaben der Beinglieder
extern const int L_COX;     //Länge Coxae [mm]
extern const int L_FEM;     //Länge Femur [mm]
extern const int L_TIB;     //Länge Tibiae [mm]
//Radius der Gelenke Gama (Sechseck) vom Ursprung des Koordinatensystems in Roboterzentrum [mm]
extern const int R_BASIS;
//Winkel der Beine um das Roboterzentrum [Grad], gemessen von der x-Achse (vorne) gegen den Uhrzeigersinn
//Bein 0: vorne links, 1: vorne rechts, 2: mitte links, 3: mitte rechts, 4: hinten links, 5: hinten rechts
extern const float LEG_Angle[A_BEINE];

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
extern const int SERVO_Array[A_BEINE][A_GELENKE][6];

//////////////////////
// NEUTRAL-POSITION //
//////////////////////

//Parameter für die Neutral-Position des Roboters
//Vektor für Basis-Offset [mm]
//0:x, 1:y, 2:z
extern const Vec3f NTR_V_off;
//Array mit den Eulerwinkeln im Bogenmass
//0: Phi (x), 1: Theta (y), 2: Psi (z)
extern const float NTR_Euler_Ang[3];
//Standweite = Abstand Gelenk Gamma zum TCP [mm]
extern const float NTR_dS;
//TCP der Neutralstellung für ein Bein berechnen (am Boden, z = 0)
//Wird von Position und Motion gemeinsam verwendet
Vec3f getNtrTCP(int nr_leg);

//////////////////////////////
// Bewegungseinschränkungen //
//////////////////////////////

//Kontrolle der Eulerwinkel und des Offsets
//Min/Max-Werte für die Bewegung der Roboterbasis (+/- um die Neutralstellung)
//X-Offset [mm]
extern const float J_dX_Offs;
//Y-Offset [mm]
extern const float J_dY_Offs;
//Z-Offset (z_offs_ntr) [mm]
extern const float J_dZ_Offs_neg;
extern const float J_dZ_Offs_pos;
//Rotation um die X-Achse (Phi) [Grad]
extern const float J_dPhi;
//Rotation um die Y-Achse (Theta) [Grad]
extern const float J_dTheta;
//Rotation um die Z-Achse (Psi) [Grad]
//Wird auch als maximale Drehung pro Schritt beim Laufen verwendet
extern const float J_dPsi;

///////////
// MOTOR //
///////////

//Anzahl Cycles für die Gaits
//0: wave, 1: quadpod, 2: ripple, 3: tripod
extern const int MOT_Gait_Cycles[A_GAIT];
//Return Stroke Cycle für jedes Gait für jedes Bein
//0: wave, 1: quadpod, 2: ripple, 3: tripod
extern const int MOT_Ret_Stroke[A_GAIT][A_BEINE];
//Konstante für die (mittlere) Schrittlänge [mm]
extern const float MOT_dX;
//Konstante für den Bereich der Schrittlänge [mm] (MOT_dX +/- MOT_dX_Range)
extern const float MOT_dX_Range;
//Konstante für die Schritthöhe [mm]
extern const float MOT_dZ;

//Takt der Bewegungssteuerung
extern const int MOT_dt_ms;         //[ms]
extern const float MOT_dt;          //[s]
//Dauer der Schwingphase (Bein in der Luft) [s]
//min = schnellstes Laufen, max = langsamstes Laufen
extern const float MOT_T_Swing_min;
extern const float MOT_T_Swing_max;
//Form der Flugkurve waagrecht: 0 = gleichmäßig (wie bisher), 1 = ganz sanftes Anfahren und Abbremsen
extern const float MOT_Swing_Ease;
//Rampen: maximale Änderung pro Sekunde (sorgt für weiche Übergänge)
extern const float MOT_Rate_Stride;   //Schrittvektor [mm/s]
extern const float MOT_Rate_Turn;     //Drehung pro Schritt [rad/s]
extern const float MOT_Rate_Speed;    //Schrittgeschwindigkeit 0-1 [1/s]
extern const float MOT_Rate_Hight;    //Schritthöhe [mm/s]
extern const float MOT_Rate_Stance;   //Geschwindigkeit der Standphase [1/s²]
//Geschwindigkeitsbegrenzung (damit kein Bein zu weit nach hinten wandert)
extern const float MOT_Reach_Margin;  //Erlaubter Weg über die halbe Schrittlänge hinaus [mm]
extern const float MOT_K_Up_Time;     //Zeit für das Hochfahren von 0 auf volle Geschwindigkeit [s]
extern const float MOT_K_Down_Time;   //Zeit für das Abbremsen von voller Geschwindigkeit auf 0 [s]

//Rampen für die Körperhaltung (Neigen, Verschieben, Heben)
extern const float POSE_Rate_Lin;     //[mm/s]
extern const float POSE_Rate_Ang;     //[rad/s]

/////////////////////////////////
// LAGESENSOR / GLEICHGEWICHT  //
/////////////////////////////////

//Pins des Lagesensors GY-521 (MPU6050)
extern const int IMU_SDA;
extern const int IMU_SCL;
//Einbaulage: Roboter-Achse[i] = Summe über j von IMU_Mount[i][j] * Sensor-Achse[j]
extern const int IMU_Mount[3][3];
//Montage-Schiefstand [Grad]: wird von den gemessenen Winkeln abgezogen
extern const float IMU_Roll_Off;
extern const float IMU_Nick_Off;
//Komplementärfilter: Anteil des Gyros
extern const float IMU_Alpha;

//Regler für den Gleichgewichtssinn
extern const float LEV_Tau;           //Glättung der Messung [s]
extern const float LEV_Ki_Stand;      //Nachregel-Geschwindigkeit im Stand [1/s]
extern const float LEV_Ki_Walk;       //Nachregel-Geschwindigkeit beim Laufen [1/s]
extern const float LEV_Rate_Max;      //Höchste Nachführgeschwindigkeit [rad/s]
extern const float LEV_Start;         //Ab dieser Schräglage wird korrigiert [rad]
extern const float LEV_Stop;          //Unter dieser Schräglage wird festgehalten [rad]
extern const float LEV_Max;           //Größter Ausgleichswinkel [rad]
extern const float LEV_Max_Total;     //Größte Körperneigung insgesamt (Stick + Ausgleich) [rad]
extern const float LEV_Rate_Off;      //Rückkehr nach dem Ausschalten [rad/s]

#endif
