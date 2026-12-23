#include "display.h"
#include <Wire.h>

//Pins des eingebauten OLED (Heltec WiFi LoRa 32 V2)
static const int DISP_SDA = 4;
static const int DISP_SCL = 15;
static const int DISP_RST = 16;
//Schalter der Stromversorgung Vext (LOW = an), versorgt je nach Board-Version auch das Display
static const int DISP_VEXT = 21;
//Takt des I2C-Busses [Hz]
static const uint32_t DISP_Clock = 400000;
//Helligkeit 0 bis 255 (niedrig = weniger Einbrennen)
static const uint8_t DISP_Contrast = 60;
//Dunkelschalten nach so langer Zeit ohne Bedienung [ms]
static const unsigned long DISP_Sleep_ms = 5UL * 60UL * 1000UL;
//Neu zeichnen alle n Takte (5 x 20 ms = 10-mal pro Sekunde)
static const int DISP_Redraw_Ticks = 5;
//Ganzes Bild in diesem Abstand neu senden, auch wenn sich nichts geändert hat [ms]
static const unsigned long DISP_Full_ms = 5000;
//Bildlage: U8G2_R0 = normal, U8G2_R2 = um 180 Grad gedreht (falls die Anzeige auf dem Kopf steht)
#define DISP_ROTATION U8G2_R0

//I2C-Adresse des Displays
static const uint8_t DISP_Addr = 0x3C;

Display::Display() {}

bool Display::command(const uint8_t *cmd, size_t n)
{
  Wire1.beginTransmission(DISP_Addr);
  Wire1.write(0x00);   //folgende Bytes sind Befehle
  for(size_t i = 0; i < n; i++) {Wire1.write(cmd[i]);}
  return Wire1.endTransmission() == 0;
}

bool Display::sendPage(int page)
{
  //Schreibbereich: Spalten 0 bis 127, nur dieser Streifen
  const uint8_t area[] = {0x21, 0, 127, 0x22, (uint8_t)page, (uint8_t)page};
  bool ok = command(area, sizeof(area));
  //128 Bytes Bilddaten in Paketen zu 32 Bytes (Puffer von Wire)
  const uint8_t *data = U8g2.getBufferPtr() + page * 128;
  for(int i = 0; i < 128; i += 32)
  {
    Wire1.beginTransmission(DISP_Addr);
    Wire1.write(0x40);   //folgende Bytes sind Bilddaten
    Wire1.write(data + i, 32);
    ok &= (Wire1.endTransmission() == 0);
  }
  return ok;
}

void Display::power(bool on)
{
  const uint8_t c = on ? 0xAF : 0xAE;
  command(&c, 1);
}

bool Display::begin()
{
  //Vext einschalten und dem Display kurz Zeit zum Hochfahren geben
  pinMode(DISP_VEXT, OUTPUT);
  digitalWrite(DISP_VEXT, LOW);
  delay(50);
  //Reset
  pinMode(DISP_RST, OUTPUT);
  digitalWrite(DISP_RST, LOW);
  delay(20);
  digitalWrite(DISP_RST, HIGH);
  delay(50);
  Wire1.begin(DISP_SDA, DISP_SCL, DISP_Clock);

  //Zeichenfläche einrichten: Bildspeicher im Format des SSD1306, Übertragung leer
  u8g2_Setup_ssd1306_i2c_128x64_noname_f(U8g2.getU8g2(), DISP_ROTATION, u8x8_byte_empty, u8x8_dummy_cb);

  //Display initialisieren (wie im erfolgreichen Test, Spannungspumpe ein)
  const uint8_t init[] = {0xAE,             //aus
                          0xD5, 0x80,       //Taktteiler
                          0xA8, 0x3F,       //64 Zeilen
                          0xD3, 0x00,       //kein Versatz
                          0x40,             //Startzeile 0
                          0x8D, 0x14,       //Spannungspumpe ein
                          0x20, 0x00,       //Adressierung horizontal
                          0xA1, 0xC8,       //Ausrichtung (passend zu U8g2)
                          0xDA, 0x12,       //Zeilenanschlüsse
                          0x81, DISP_Contrast,
                          0xD9, 0xF1,       //Vorladezeit
                          0xDB, 0x40,
                          0xA4,             //Bildspeicher anzeigen
                          0xA6};            //nicht invertiert
  Ok = command(init, sizeof(init));
  if(!Ok) {return false;}

  //Startbild ganz senden (einmalig, ca. 25 ms)
  U8g2.clearBuffer();
  U8g2.setFont(u8g2_font_6x10_tf);
  U8g2.drawUTF8(0, 30, "Hexapod T-1000 startet");
  for(int p = 0; p < 8; p++) {sendPage(p);}
  power(true);
  memcpy(Sent, U8g2.getBufferPtr(), sizeof(Sent));
  Last_activity = millis();
  return true;
}

void Display::message(const char *text, unsigned long ms)
{
  strncpy(Msg, text, sizeof(Msg) - 1);
  Msg[sizeof(Msg) - 1] = '\0';
  Msg_until = millis() + ms;
  activity();
}

void Display::printStatus(Print &out)
{
  //Display antwortet noch? (leerer Befehl: 0xE3 = keine Operation)
  const uint8_t nop = 0xE3;
  bool ack = Ok && command(&nop, 1);
  out.printf("Display: %s, antwortet %s, %s | gezeichnet %lu, Streifen gesendet %lu, Fehler %lu, nächster Streifen %d\n",
             Ok ? "gestartet" : "NICHT gestartet", ack ? "ja" : "NEIN", Sleeping ? "dunkel geschaltet" : "an",
             Draws, Pages_sent, Errors, Page);
}

void Display::activity()
{
  Last_activity = millis();
  if(Sleeping && Ok)
  {
    Sleeping = false;
    power(true);
  }
}

//Zustand ohne laufende Messwerte: ändert er sich, gilt das als Bedienung
uint32_t Display::stateKey(const DispStatus &st) const
{
  uint32_t k = 0;
  k |= st.wlan_mode ? 1u : 0u;
  k |= st.ps4 ? 2u : 0u;
  k |= st.online ? 4u : 0u;
  k |= (uint32_t)(st.gait & 3) << 3;
  k |= (uint32_t)(st.stick & 3) << 5;
  k |= (uint32_t)(st.lev & 3) << 7;
  k |= st.imu_ok ? (1u << 9) : 0u;
  k |= (uint32_t)(((int)st.height + 128) & 0xFF) << 12;
  return k;
}

void Display::update(const DispStatus &st)
{
  if(!Ok) {return;}
  unsigned long now = millis();

  //Bedienung erkennen: geänderter Zustand oder Roboter läuft
  uint32_t key = stateKey(st);
  if(key != Last_key || st.walking)
  {
    Last_key = key;
    activity();
  }
  //Nach längerer Zeit ohne Bedienung dunkel schalten
  //Zeit hier neu lesen: activity() oben kann Last_activity auf eine Millisekunde NACH "now" gesetzt haben,
  //"now - Last_activity" wäre dann negativ, also (vorzeichenlos) riesig, und das Display schliefe sofort ein
  if(!Sleeping && millis() - Last_activity > DISP_Sleep_ms)
  {
    Sleeping = true;
    power(false);
  }
  if(Sleeping) {return;}

  uint8_t *buf = U8g2.getBufferPtr();
  //Senden: pro Takt ein geänderter Streifen (128 Bytes, ca. 3 ms)
  if(Page >= 0)
  {
    //Nur bei Bestätigung als gesendet merken, sonst im nächsten Takt wiederholen
    if(!sendPage(Page))
    {
      Errors++;
      return;
    }
    memcpy(Sent + Page * 128, buf + Page * 128, 128);
    Pages_sent++;
    int next = -1;
    for(int p = Page + 1; p < 8; p++)
    {
      if(memcmp(Sent + p * 128, buf + p * 128, 128) != 0) {next = p; break;}
    }
    Page = next;
    return;
  }

  //Diagnose: Übertragungsfehler höchstens alle 5 s melden
  if(Errors != Errors_reported && now - Last_report > 5000)
  {
    Serial.printf("Display: %lu Übertragungsfehler bisher\n", Errors);
    Errors_reported = Errors;
    Last_report = now;
  }

  //Neu zeichnen (nur im Speicher, schnell) und geänderte Streifen zum Senden vormerken
  if(--Redraw > 0) {return;}
  Redraw = DISP_Redraw_Ticks;
  draw(st);
  Draws++;
  //Regelmäßig alles neu senden: "Gesendet" vergessen, dann gelten alle Streifen als geändert
  if(now - Last_full > DISP_Full_ms)
  {
    Last_full = now;
    for(int i = 0; i < 1024; i++) {Sent[i] = ~buf[i];}
  }
  for(int p = 0; p < 8; p++)
  {
    if(memcmp(Sent + p * 128, buf + p * 128, 128) != 0) {Page = p; break;}
  }
}

//Bild zeichnen: Kopfzeile (klein, hell hinterlegt) und 4 Zeilen in größerer Schrift (max. 18 Zeichen)
//Servo-Warnungen zeigen die Bein-LEDs (gelb = Servo am Anschlag, rot = Position nicht erreichbar)
void Display::draw(const DispStatus &st)
{
  static const char *gait_name[4] = {"wave", "quadpod", "ripple", "tripod"};
  static const char *stick_name[4] = {"Viereck - Neigen", "Dreieck - Schieben", "Kreis - Drehen", "Kreuz - Gehen"};
  char line[32];

  U8g2.clearBuffer();

  //Kopfzeile: Modus, im WLAN-Modus die Signalstärke, rechts: Controller verbunden?
  U8g2.setFont(u8g2_font_6x10_tf);
  U8g2.setDrawColor(1);
  U8g2.drawBox(0, 0, 128, 11);
  U8g2.setDrawColor(0);
  if(st.wlan_mode && st.online) {snprintf(line, sizeof(line), "WLAN %ddB", st.rssi);}
  else {snprintf(line, sizeof(line), "%s", st.wlan_mode ? "WLAN" : "CONTROLLER");}
  U8g2.drawUTF8(2, 9, line);
  U8g2.drawUTF8(st.ps4 ? 108 : 78, 9, st.ps4 ? "PS4" : "kein PS4");
  U8g2.setDrawColor(1);

  U8g2.setFont(u8g2_font_7x13_tf);

  //Zeile 1: Verbindung
  if(st.wlan_mode) {snprintf(line, sizeof(line), "%s", st.online ? st.ip : "verbinde ...");}
  else {snprintf(line, sizeof(line), st.ps4 ? "bereit" : "PS-Taste drücken");}
  U8g2.drawUTF8(0, 25, line);

  //Zeile 2: Gangart
  snprintf(line, sizeof(line), "Gait: %s", gait_name[st.gait & 3]);
  U8g2.drawUTF8(0, 38, line);

  //Zeile 3: kurze Meldung, sonst Controller: Modus des linken Sticks, WLAN: Körperhöhe
  if(Msg[0] != '\0' && (long)(millis() - Msg_until) < 0) {snprintf(line, sizeof(line), "%s", Msg);}
  else
  {
    Msg[0] = '\0';
    if(st.wlan_mode) {snprintf(line, sizeof(line), "Höhe: %+.0f mm", st.height);}
    else {snprintf(line, sizeof(line), "%s", stick_name[st.stick & 3]);}
  }
  U8g2.drawUTF8(0, 51, line);

  //Zeile 4: Gleichgewichtssinn
  if(!st.imu_ok) {snprintf(line, sizeof(line), "Gyro: gestört");}
  else if(st.lev == 0) {snprintf(line, sizeof(line), "Gyro: aus");}
  else if(st.lev == 1) {snprintf(line, sizeof(line), "Gyro: kalibriert");}
  else {snprintf(line, sizeof(line), "Gyro R%+.1f N%+.1f", st.roll, st.nick);}
  U8g2.drawUTF8(0, 64, line);
}
