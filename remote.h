#ifndef REMOTE_H
#define REMOTE_H

#include <Arduino.h>
#include <WiFi.h>

//Fernsteuerung über WLAN
//
//Im WLAN-Modus verbindet sich der Roboter mit dem Heimnetz (Zugangsdaten in wlan.h)
//und öffnet einen seriellen Monitor im Netzwerk (TCP, Port 23). Verbinden vom PC:
//  pio device monitor --port socket://<IP-Adresse>:23
//Außerdem kann neue Firmware über WLAN hochgeladen werden (OTA, Umgebung "ota" in platformio.ini).
//
//Das Objekt ist zugleich die Ausgabe für Meldungen: remote.println(...) schreibt in den
//seriellen Monitor (USB) und, falls verbunden, in den Netzwerk-Monitor.
class Remote : public Print
{
  private:

  //WLAN eingeschaltet?
  bool Active = false;
  //Mit dem Heimnetz verbunden?
  bool Online = false;
  //Zeitpunkt des Einschaltens [ms] (für die Meldung, falls keine Verbindung zustande kommt)
  unsigned long T_start = 0;
  bool Warned = false;
  //IP-Adresse als Text (beim Verbinden gesetzt)
  char Ip[16] = "";
  //Netzwerk-Monitor
  WiFiServer Server;
  WiFiClient Client;

  public:

  Remote();
  //Sind Zugangsdaten in wlan.h eingetragen?
  bool hasCredentials();
  //WLAN ein- und ausschalten
  bool start();
  void stop();
  bool isActive() {return Active;}
  bool isOnline() {return Online;}
  //IP-Adresse und Signalstärke [dBm] (nur gültig, wenn verbunden)
  const char *getIp() {return Ip;}
  int getRssi() {return Online ? WiFi.RSSI() : 0;}
  //Jeden Takt aufrufen: Verbindung überwachen, Monitor-Verbindungen annehmen, OTA-Updates
  void update();
  //Nächstes Zeichen aus dem seriellen Monitor (USB) oder dem Netzwerk-Monitor, -1 = keins
  int read();
  //Ausgabe (Print)
  size_t write(uint8_t c) override;
  size_t write(const uint8_t *buf, size_t size) override;
};

#endif
