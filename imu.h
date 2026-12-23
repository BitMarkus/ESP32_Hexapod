#ifndef IMU_H
#define IMU_H

#include <Arduino.h>
#include <Wire.h>
#include "const.h"

////////////////////////
// Klassendeklaration //
////////////////////////

//Klasse für den Lagesensor GY-521 (MPU6050)
//
//Misst die Neigung des Körpers gegenüber der Waagerechten (Roll und Nick)
//Komplementärfilter: Der Gyro bestimmt die schnelle Bewegung, der Beschleunigungssensor korrigiert langsam die Drift
//Der Sensor wird direkt über seine Register angesprochen, es wird keine Bibliothek benötigt
//
//Vorzeichen (Roboter-Koordinaten: x = vorne, y = links, z = oben):
//Roll + = linke Seite höher, Nick + = Vorderseite höher
class Imu
{
  private:

  //I2C-Adresse (0 = kein Sensor gefunden)
  uint8_t Addr;
  //Gyro-Nullpunkte in Sensor-Achsen [Grad/s]
  float Gyro_Bias[3];
  //Gefilterte Lage [Grad], ohne Abzug des Montage-Schiefstands
  float Roll, Nick;
  //Sind die Werte gültig?
  bool Valid;
  //Fehlerzähler (aufeinanderfolgende Lesefehler oder verworfene Messungen)
  int Err_Count;
  //Zähler seit dem Start: Lesefehler (I2C) und verworfene, unplausible Messungen
  unsigned long Err_Total;
  unsigned long Rej_Total;
  //Letzte Messung (Roboter-Achsen): Betrag der Beschleunigung [g], Drehraten [Grad/s]
  float Acc_Abs;
  float Gyro_R[3];
  //Letzte Lage allein aus dem Beschleunigungssensor [Grad] (für die Diagnose)
  float Acc_Roll, Acc_Nick;
  //Kalibrierung im laufenden Betrieb: verbleibende Takte, Anzahl und Summen der Messungen
  int Cal_Left, Cal_N;
  float Cal_Gyr[3], Cal_Acc[3];

  bool writeReg(uint8_t reg, uint8_t value);
  //Register einstellen (Aufwecken, Filter, Messbereiche)
  bool configure();
  bool readRegs(uint8_t reg, uint8_t *buf, uint8_t len);
  //Liest Beschleunigung [g] und Drehrate [Grad/s] in Sensor-Achsen
  bool readSensor(float acc[3], float gyr[3]);
  //Sensor-Achsen -> Roboter-Achsen
  void toRobot(const float s[3], float r[3]) const;
  //Roll und Nick allein aus dem Beschleunigungssensor [Grad]
  void accAngles(const float a[3], float &r, float &n) const;

  public:

  Imu();

  //Sensor suchen und einrichten, Gyro kalibrieren (dauert ca. 1,5 s, Roboter muss still stehen)
  //Rückgabe: true, wenn der Sensor gefunden wurde
  bool begin();
  //Gyro im laufenden Betrieb neu kalibrieren (Roboter muss dabei still stehen)
  //Die Messungen der nächsten "ticks" Takte werden gemittelt
  void startCalibration(int ticks);
  //Läuft gerade eine Kalibrierung?
  bool isCalibrating() const;
  //Neue Messung einlesen und filtern (jeden Takt aufrufen)
  //Rückgabe: true, wenn die Messung geklappt hat
  bool update(float dt);

  //Ist der Sensor vorhanden und liefert er gültige Werte?
  bool isValid() const;
  //Diagnose: Zähler und letzte Rohwerte
  unsigned long getErrTotal() const;
  unsigned long getRejTotal() const;
  float getAccAbs() const;
  float getGyro(int axis) const;
  //Lage allein aus dem Beschleunigungssensor [Grad], Montage-Schiefstand abgezogen
  float getAccRoll() const;
  float getAccNick() const;
  //Neigung gegenüber der Waagerechten [rad], Montage-Schiefstand bereits abgezogen
  float getRoll() const;
  float getNick() const;
};

#endif
