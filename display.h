#ifndef DISPLAY_H
#define DISPLAY_H

#include <Arduino.h>
#include <U8g2lib.h>

//Statusanzeige auf dem eingebauten OLED des Heltec WiFi LoRa 32 V2 (SSD1306, 128 x 64 Pixel)
//
//Das Display hängt am zweiten I2C-Bus (Wire1: SDA 4, SCL 15, Reset 16),
//der Lagesensor am ersten (Wire). Die beiden stören sich nicht.
//
//U8g2 wird nur zum Zeichnen im Speicher verwendet (Schriften, Umlaute, Linien).
//Das Senden an das Display erledigt diese Klasse selbst über Wire1: Die Übertragung von U8g2
//kam mit dem alten ESP32-Core 1.0.4 nicht am Display an (getestet mit ESP32_Display_Test).
//
//Zeitbedarf: Ein ganzes Bild zu senden dauert über I2C ca. 25 ms, länger als ein Takt (20 ms).
//Deshalb wird das Bild im Speicher gezeichnet und pro Takt nur einer der 8 Streifen
//(128 x 8 Pixel, ca. 3 ms) gesendet. Ein unverändertes Bild wird gar nicht gesendet.

//Angezeigte Werte (jeden Takt vom Hauptprogramm gesetzt)
struct DispStatus
{
  bool wlan_mode = false;    //WLAN- oder Controller-Modus
  bool ps4 = false;          //Controller verbunden
  bool online = false;       //WLAN mit dem Heimnetz verbunden
  int rssi = 0;              //WLAN-Signalstärke [dBm]
  char ip[16] = "";          //IP-Adresse
  int gait = 0;              //0: wave, 1: quadpod, 2: ripple, 3: tripod
  int stick = 3;             //Modus linker Stick: 0 Viereck, 1 Dreieck, 2 Kreis, 3 Kreuz
  float height = 0.0f;       //Körperhöhe relativ zur Neutralstellung [mm]
  int lev = 0;               //Gleichgewichtssinn: 0 aus, 1 kalibriert, 2 an
  float roll = 0.0f;         //Neigung [Grad]
  float nick = 0.0f;
  bool imu_ok = true;        //Lagesensor gültig
  bool walking = false;      //Roboter läuft
};

class Display
{
  private:

  //Zeichenfläche (nur im Speicher, ohne eigene Übertragung)
  U8G2 U8g2;
  bool Ok = false;
  //Zuletzt gesendetes Bild (zum Erkennen von Änderungen)
  uint8_t Sent[1024];
  //Nächster zu sendender Streifen (0 bis 7), -1 = nichts zu senden
  int Page = -1;
  //Takte bis zum nächsten Neuzeichnen
  int Redraw = 0;
  //Zeitpunkt der letzten vollständigen Auffrischung [ms] (repariert ein gestörtes Bild)
  unsigned long Last_full = 0;
  //Fehlgeschlagene Übertragungen (Diagnose) und Zeitpunkt der letzten Meldung
  unsigned long Errors = 0;
  unsigned long Errors_reported = 0;
  unsigned long Last_report = 0;
  //Diagnose: Anzahl gezeichneter Bilder und gesendeter Streifen
  unsigned long Draws = 0;
  unsigned long Pages_sent = 0;
  //Kurze Meldung in der untersten Zeile
  char Msg[19] = "";
  unsigned long Msg_until = 0;
  //Dunkelschalten nach einer Zeit ohne Bedienung (gegen Einbrennen)
  unsigned long Last_activity = 0;
  bool Sleeping = false;
  //Zuletzt angezeigter Zustand ohne Messwerte (Änderung = Bedienung)
  uint32_t Last_key = 0;

  void draw(const DispStatus &st);
  //Befehle an den SSD1306 senden, Rückgabe: vom Display bestätigt?
  bool command(const uint8_t *cmd, size_t n);
  //Einen Streifen (128 x 8 Pixel) aus dem Speicher an das Display senden
  bool sendPage(int page);
  //Display ein- oder ausschalten
  void power(bool on);
  uint32_t stateKey(const DispStatus &st) const;

  public:

  Display();
  bool begin();
  //Jeden Takt aufrufen: zeichnet bei Bedarf neu und sendet einen Streifen
  void update(const DispStatus &st);
  //Kurze Meldung für ms Millisekunden in der untersten Zeile anzeigen
  void message(const char *text, unsigned long ms = 2000);
  //Bedienung: Display wieder einschalten, Zeit bis zum Dunkelschalten neu starten
  void activity();
  //Diagnose: Zustand der Anzeige ausgeben
  void printStatus(Print &out);
};

#endif
