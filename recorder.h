#ifndef RECORDER_H
#define RECORDER_H

#include <Arduino.h>

////////////////////////
// Klassendeklaration //
////////////////////////

//Flugschreiber: zeichnet die letzten 20 Sekunden des Lagesensors und des Gleichgewichtssinns auf
//
//Die Werte liegen in einem Ringspeicher im RAM (25 Messungen pro Sekunde).
//Mit save() wird der Inhalt in den Flash-Speicher (SPIFFS) geschrieben und übersteht so einen Neustart.
//Damit lässt sich ein Test ohne Kabel machen und die Aufzeichnung später mit Kabel auslesen (dump()).

//Ein Messpunkt (Winkel in 1/100 Grad, Drehraten in 1/10 Grad/s, Beschleunigung in 1/1000 g)
struct RecSample
{
  uint32_t t_ms;
  int16_t roll, nick;
  int16_t acc_roll, acc_nick;
  int16_t lev_phi, lev_theta;
  uint16_t acc_mg;
  int16_t gyro_x, gyro_y;
  uint8_t flags;
  uint8_t reserve;
};

//Bedeutung der Flags
#define REC_LEV_ON    0x01   //Gleichgewichtssinn an
#define REC_STANDING  0x02   //Roboter steht
#define REC_INVALID   0x04   //Sensorwerte ungültig
#define REC_FAILED    0x08   //Messung in diesem Takt fehlgeschlagen oder verworfen
#define REC_CALIB     0x10   //Gyro wird gerade kalibriert
#define REC_ADJUST    0x20   //Gleichgewichtssinn korrigiert gerade (sonst hält er die Haltung)

class Recorder
{
  private:

  //20 s bei 25 Messungen pro Sekunde
  static const int N = 500;
  RecSample Buf[N];
  //Nächster Schreibplatz und Anzahl der gültigen Einträge
  int Head;
  int Count;
  //Nur jeden zweiten Takt aufzeichnen (50 Hz -> 25 Hz)
  int Div;
  //Ist der Flash-Speicher bereit?
  bool Fs_Ok;

  public:

  Recorder();

  //Flash-Speicher einbinden (beim allerersten Start wird er einmalig formatiert, das dauert einige Sekunden)
  bool begin();
  //Jeden Takt aufrufen: Winkel in Grad, Beschleunigung in g, Drehraten in Grad/s
  //roll/nick: gefilterte Lage, acc_roll/acc_nick: Lage allein aus dem Beschleunigungssensor
  void record(float roll, float nick, float acc_roll, float acc_nick, float lev_phi, float lev_theta,
              float acc, float gyro_x, float gyro_y, uint8_t flags);
  //Aufzeichnung in den Flash schreiben (Zähler der Sensorfehler werden mit gespeichert)
  bool save(unsigned long err_total, unsigned long rej_total);
  //Gespeicherte Aufzeichnung im seriellen Monitor ausgeben
  void dump(Print &out = Serial);
  //Gespeicherte Aufzeichnung löschen
  void remove(Print &out = Serial);
};

#endif
