#include "recorder.h"
#include <FS.h>
#include <SPIFFS.h>

//Dateiname im Flash
static const char *REC_FILE = "/flugschreiber.bin";
//Kennung am Dateianfang (prüft, ob die Datei vom Flugschreiber stammt)
static const uint32_t REC_MAGIC = 0x48455832;   //"HEX2"

//Wert runden und auf den Bereich von int16 begrenzen
static int16_t toI16(float v)
{
  if(v > 32767.0f) {return 32767;}
  if(v < -32768.0f) {return -32768;}
  return (int16_t)lroundf(v);
}

//KONSTRUKTOR

Recorder::Recorder() : Head(0), Count(0), Div(0), Fs_Ok(false) {}

//ÖFFENTLICHE METHODEN

bool Recorder::begin()
{
  //true: Wenn noch kein Dateisystem vorhanden ist, wird einmalig formatiert
  Fs_Ok = SPIFFS.begin(true);
  if(!Fs_Ok) {Serial.println("Flugschreiber: Flash-Speicher nicht verfügbar");}
  else if(SPIFFS.exists(REC_FILE))
  {
    Serial.println("Flugschreiber: gespeicherte Aufzeichnung vorhanden (d = ausgeben, x = löschen)");
  }
  return Fs_Ok;
}

void Recorder::record(float roll, float nick, float acc_roll, float acc_nick, float lev_phi, float lev_theta,
                      float acc, float gyro_x, float gyro_y, uint8_t flags)
{
  //Nur jeden zweiten Takt (25 Hz)
  Div = (Div + 1) % 2;
  if(Div != 0) {return;}

  RecSample &s = Buf[Head];
  s.t_ms = millis();
  s.roll = toI16(roll * 100.0f);
  s.nick = toI16(nick * 100.0f);
  s.acc_roll = toI16(acc_roll * 100.0f);
  s.acc_nick = toI16(acc_nick * 100.0f);
  s.lev_phi = toI16(lev_phi * 100.0f);
  s.lev_theta = toI16(lev_theta * 100.0f);
  float a = acc * 1000.0f;
  s.acc_mg = (uint16_t)(a < 0.0f ? 0.0f : (a > 65535.0f ? 65535.0f : a));
  s.gyro_x = toI16(gyro_x * 10.0f);
  s.gyro_y = toI16(gyro_y * 10.0f);
  s.flags = flags;
  s.reserve = 0;

  Head = (Head + 1) % N;
  if(Count < N) {Count++;}
}

bool Recorder::save(unsigned long err_total, unsigned long rej_total)
{
  if(!Fs_Ok || Count == 0) {return false;}
  File f = SPIFFS.open(REC_FILE, FILE_WRITE);
  if(!f) {return false;}
  uint32_t header[4] = {REC_MAGIC, (uint32_t)Count, (uint32_t)err_total, (uint32_t)rej_total};
  f.write((const uint8_t*)header, sizeof(header));
  //Älteste Messung zuerst
  int start = (Head - Count + N) % N;
  for(int i = 0; i < Count; i++)
  {
    f.write((const uint8_t*)&Buf[(start + i) % N], sizeof(RecSample));
  }
  f.close();
  return true;
}

void Recorder::dump()
{
  if(!Fs_Ok || !SPIFFS.exists(REC_FILE))
  {
    Serial.println("Flugschreiber: keine Aufzeichnung gespeichert");
    return;
  }
  File f = SPIFFS.open(REC_FILE, FILE_READ);
  uint32_t header[4];
  if(!f || f.read((uint8_t*)header, sizeof(header)) != sizeof(header) || header[0] != REC_MAGIC)
  {
    Serial.println("Flugschreiber: Datei beschädigt oder von einer älteren Version");
    if(f) {f.close();}
    return;
  }
  int n = (int)header[1];
  Serial.printf("\n--- Flugschreiber: %d Messungen (25 pro Sekunde), Sensor: %lu Lesefehler, %lu verworfen ---\n",
                n, (unsigned long)header[2], (unsigned long)header[3]);
  Serial.println("Zeit [s] | Roll  Nick [Grad] | nur Beschl.: Roll Nick | Ausgleich Phi Theta [Grad] | |a| [g] | Gyro x y [Grad/s] | Flags");
  Serial.println("Flags: A = Gleichgewichtssinn an, S = steht, K = kalibriert, R = regelt nach, U = Sensor ungültig, F = Messung fehlgeschlagen/verworfen");
  RecSample s;
  uint32_t t_last = 0;
  //Zeit relativ zur letzten Messung ausgeben: dafür zuerst die letzte Zeit bestimmen
  size_t data_pos = f.position();
  if(n > 0)
  {
    f.seek(data_pos + (size_t)(n - 1) * sizeof(RecSample));
    f.read((uint8_t*)&s, sizeof(s));
    t_last = s.t_ms;
    f.seek(data_pos);
  }
  for(int i = 0; i < n; i++)
  {
    if(f.read((uint8_t*)&s, sizeof(s)) != sizeof(s)) {break;}
    float t = -((float)(t_last - s.t_ms)) / 1000.0f;
    char flags[7];
    int k = 0;
    if(s.flags & REC_LEV_ON) {flags[k++] = 'A';}
    if(s.flags & REC_STANDING) {flags[k++] = 'S';}
    if(s.flags & REC_CALIB) {flags[k++] = 'K';}
    if(s.flags & REC_ADJUST) {flags[k++] = 'R';}
    if(s.flags & REC_INVALID) {flags[k++] = 'U';}
    if(s.flags & REC_FAILED) {flags[k++] = 'F';}
    flags[k] = '\0';
    Serial.printf("%6.2f | %6.2f %6.2f | %6.2f %6.2f | %6.2f %6.2f | %4.2f | %6.1f %6.1f | %s\n",
                  t, s.roll / 100.0f, s.nick / 100.0f, s.acc_roll / 100.0f, s.acc_nick / 100.0f,
                  s.lev_phi / 100.0f, s.lev_theta / 100.0f,
                  s.acc_mg / 1000.0f, s.gyro_x / 10.0f, s.gyro_y / 10.0f, flags);
  }
  f.close();
  Serial.println("--- Ende Flugschreiber ---\n");
}

void Recorder::remove()
{
  if(Fs_Ok && SPIFFS.exists(REC_FILE))
  {
    SPIFFS.remove(REC_FILE);
    Serial.println("Flugschreiber: Aufzeichnung gelöscht");
  }
}
