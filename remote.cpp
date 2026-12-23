#include "remote.h"
#include <ArduinoOTA.h>
#include <esp_wifi.h>
#include <esp_bt.h>
#include <esp_bt_main.h>

//Wurde Bluetooth für ein OTA-Update abgeschaltet? (dann nach einem Fehler neu starten)
static bool Ota_bt_off = false;

//Bluetooth abschalten: Der Controller sendet sonst ca. 600 Pakete pro Sekunde und lässt dem WLAN
//zu wenig Funkzeit für die Firmware, das Update bricht ab. Nach dem Update startet der ESP32 ohnehin neu,
//danach läuft Bluetooth wieder (der Controller muss sich neu verbinden).
static void stopBluetoothForOta()
{
  if(Ota_bt_off) {return;}
  esp_bluedroid_disable();
  esp_bt_controller_disable();
  Ota_bt_off = true;
}

//Zugangsdaten: wlan.h wird nicht nach GitHub gepusht (.gitignore)
//Fehlt die Datei (z.B. nach dem Klonen), wird ohne WLAN gebaut: wlan.example.h nach wlan.h kopieren
#if __has_include("wlan.h")
  #include "wlan.h"
#else
  #warning "wlan.h fehlt: wlan.example.h nach wlan.h kopieren und Zugangsdaten eintragen"
  #define WIFI_SSID     ""
  #define WIFI_PASSWORD ""
  #define OTA_PASSWORD  ""
#endif

//Name des Roboters im Netzwerk (auch für OTA: hexapod.local)
static const char *REM_Hostname = "hexapod";
//Port des Netzwerk-Monitors
static const uint16_t REM_Port = 23;
//Nach dieser Zeit ohne Verbindung einen Hinweis ausgeben [ms]
static const unsigned long REM_Warn_ms = 20000;

Remote::Remote() : Server(REM_Port) {}

//Grund für ein fehlgeschlagenes Verbinden ausgeben (läuft im WLAN-Task, deshalb nur Serial)
static void onWifiDisconnect(WiFiEvent_t event, WiFiEventInfo_t info)
{
  uint8_t r = info.disconnected.reason;
  const char *text;
  switch(r)
  {
    case 2:   text = "Anmeldung abgelaufen"; break;
    case 15:  text = "Schlüsselaustausch fehlgeschlagen (Passwort?)"; break;
    case 200: text = "Router antwortet nicht mehr"; break;
    case 201: text = "Netzwerk nicht gefunden"; break;
    case 202: text = "Anmeldung abgelehnt"; break;
    case 203: text = "Zuordnung abgelehnt"; break;
    case 204: text = "Schlüsselaustausch fehlgeschlagen (Passwort?)"; break;
    default:  text = "anderer Grund"; break;
  }
  Serial.printf("WLAN: getrennt, Grund %u: %s\n", r, text);
}

bool Remote::hasCredentials()
{
  return WIFI_SSID[0] != '\0';
}

bool Remote::start()
{
  if(Active) {return true;}
  if(!hasCredentials())
  {
    println("WLAN: keine Zugangsdaten in wlan.h eingetragen");
    return false;
  }
  //Fehlergründe beim Verbinden ausgeben (nur einmal anmelden)
  static bool event_set = false;
  if(!event_set)
  {
    WiFi.onEvent(onWifiDisconnect, SYSTEM_EVENT_STA_DISCONNECTED);
    event_set = true;
  }
  //Hinweis: Energiesparen des WLAN bleibt an, das ist zusammen mit Bluetooth Pflicht
  WiFi.mode(WIFI_STA);
  //WLAN-Adresse (MAC) auf die Werksadresse des Chips setzen.
  //Die PS4-Bibliothek setzt die Grundadresse des ganzen Chips auf 03:03:03:03:03:01, damit der
  //Controller den ESP32 erkennt. Das WLAN würde diese Adresse übernehmen. Sie ist aber eine
  //Gruppenadresse (erstes Byte ungerade), mit der der Router keine Anmeldung annimmt.
  uint8_t mac[6];
  esp_efuse_mac_get_default(mac);
  esp_err_t mac_err = esp_wifi_set_mac(ESP_IF_WIFI_STA, mac);
  if(mac_err != ESP_OK) {printf("WLAN: MAC-Adresse nicht setzbar (Fehler %d)\n", mac_err);}
  WiFi.setHostname(REM_Hostname);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Active = true;
  Online = false;
  Warned = false;
  T_start = millis();
  println("WLAN: verbinde mit \"" WIFI_SSID "\" ...");
  return true;
}

void Remote::stop()
{
  if(!Active) {return;}
  if(Client.connected())
  {
    Client.println("WLAN: wird ausgeschaltet (Controller-Modus)");
    Client.stop();
  }
  if(Online)
  {
    Server.end();
    ArduinoOTA.end();
  }
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  Active = false;
  Online = false;
  println("WLAN: aus");
}

void Remote::update()
{
  if(!Active) {return;}
  bool online = (WiFi.status() == WL_CONNECTED);

  //Verbindung hergestellt: Monitor und OTA starten
  if(online && !Online)
  {
    Online = true;
    snprintf(Ip, sizeof(Ip), "%s", WiFi.localIP().toString().c_str());
    Server.begin();
    Server.setNoDelay(true);
    ArduinoOTA.setHostname(REM_Hostname);
    if(OTA_PASSWORD[0] != '\0') {ArduinoOTA.setPassword(OTA_PASSWORD);}
    ArduinoOTA.onStart([]()
    {
      Serial.println("OTA: Update startet, Bluetooth aus, Roboter bleibt stehen ...");
      stopBluetoothForOta();
    });
    ArduinoOTA.onEnd([]() {Serial.println("OTA: Update fertig, Neustart");});
    ArduinoOTA.onError([](ota_error_t e)
    {
      Serial.printf("OTA: Fehler %u\n", e);
      //Ohne Bluetooth ist der Controller weg: neu starten, damit alles wieder läuft
      if(Ota_bt_off)
      {
        Serial.println("OTA: Neustart mit der bisherigen Firmware");
        delay(500);
        ESP.restart();
      }
    });
    ArduinoOTA.begin();
    printf("WLAN: verbunden, IP %s (%s.local)\n", WiFi.localIP().toString().c_str(), REM_Hostname);
    printf("Monitor: pio device monitor --port socket://%s:%u\n", WiFi.localIP().toString().c_str(), REM_Port);
    printf("Freier Arbeitsspeicher: %u Bytes\n", ESP.getFreeHeap());
  }
  //Verbindung verloren: das WLAN verbindet sich selbst neu
  else if(!online && Online)
  {
    Online = false;
    Client.stop();
    Server.end();
    ArduinoOTA.end();
    T_start = millis();
    Warned = false;
    println("WLAN: Verbindung verloren, verbinde neu ...");
  }

  if(!Online)
  {
    if(!Warned && millis() - T_start > REM_Warn_ms)
    {
      Warned = true;
      println("WLAN: noch keine Verbindung (Zugangsdaten in wlan.h prüfen), versuche weiter ...");
    }
    return;
  }

  //Firmware-Update über WLAN
  //Achtung: Während des Uploads läuft das Programm nicht weiter, die Servos halten ihre letzte Stellung
  ArduinoOTA.handle();

  //Neue Verbindung zum Netzwerk-Monitor: ersetzt eine bestehende
  if(Server.hasClient())
  {
    if(Client.connected()) {Client.println("Monitor: neue Verbindung, diese wird getrennt"); Client.stop();}
    Client = Server.available();
    Client.setNoDelay(true);
    Client.println("Hexapod T-1000: verbunden. Taste ? = Hilfe");
    Serial.println("Monitor: Netzwerk-Monitor verbunden");
  }
}

int Remote::read()
{
  if(Serial.available()) {return Serial.read();}
  if(Online && Client.connected() && Client.available()) {return Client.read();}
  return -1;
}

size_t Remote::write(uint8_t c)
{
  return write(&c, 1);
}

size_t Remote::write(const uint8_t *buf, size_t size)
{
  Serial.write(buf, size);
  if(Online && Client.connected()) {Client.write(buf, size);}
  return size;
}
