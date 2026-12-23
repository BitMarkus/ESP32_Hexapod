#include "const.h"
#include "functions.h"
#include "position.h"
#include "motion.h"
#include <PS4Controller.h>
#include <FastLED.h>
#include "rgbled.h"

//Pins für UART Kommunikation mit dem Maestro Servo Treiber
//U2UXD wird bei allen ESP32 Modellen verwendet (nicht U0UXD oder U1UXD)
//Da nur Daten vom ESP32 zum Maestro Servo Controller gesendet werden, ist nur der TX-Pin wichtig (transmit)
//Dieser befindet sich bei allen verwendeten ESP Modellen an Pin 17 (Master Hawk ESP32, AZ Delivery, Esp32 LoRa Wifi Kit V2)
//VORSICHT! Der ESP32 arbeitet mit 3,3V Logik, der Maestro Servo Controller mit 5V Logik
//Das Senden von Signalen vom ESP32 zum Maestro funktioniert, aber eigentlich ist die Schwelle zum HIGH bei 4,0V
//Hier sollte besser ein Logic Level Converter (3,3 nach 5V) eingesetzt werden
//Beim Senden von Daten vom Maestro zum ESP32 kann der ESP32 beschädigt werden!!!!
//Wenn das nötig sein sollte, dann MUSS ein Logic Level Converter (5V nach 3,3V) eingesetzt werden
//Wichtige Info:
/*
 * There are three serial ports on the ESP known as U0UXD, U1UXD and U2UXD.
 * U0UXD is used to communicate with the ESP32 for programming and during reset/boot.
 * U1UXD is unused and can be used for your projects. Some boards use this port for SPI Flash access though
 * U2UXD is unused and can be used for your projects.
 *
*/
#define RXD2 12  //Orange: Dummy-Port
#define TXD2 17  //Gelb: TX2 des ESP32 -> geht zu RX-Port des Maestro

//Pin für die Status-LEDs
#define LED_PIN 13

//MAC-Adresse, die auf dem PS4-Controller gespeichert ist
//Als char-Array, da PS4.begin() einen veränderbaren String (char*) erwartet
char PS4_MAC[] = "03:03:03:03:03:03";

//Zeitmessung: Auf 1 setzen, um einmal pro Sekunde die längste Rechenzeit eines Takts auszugeben
#define DEBUG_TIMING 0

/////////////
// OBJEKTE //
/////////////

//Position-Objekt erstellen
Position pos(Serial2);
//Bewegungs-Objekt erzeugen (ersetzt das bisherige Motor-Objekt)
Motion mot;
//Array von CRGB-Objekten für die RGB-LEDs (der Beine) erstellen
//Zuordnunng der Objekt-Indices zu den Bein-Indices:
//led[0] = Bein 1
//led[1] = Bein 0
//led[2] = Bein 2
//led[3] = Bein 4
//led[4] = Bein 5
//led[5] = Bein 3
CRGB led[A_BEINE];
//Zuordnung LED-Index -> Bein-Nummer
const int LED_Leg[A_BEINE] = {1, 0, 2, 4, 5, 3};
//RGBLED-Objekt erstellen
RgbLed rgb;

///////////
// TAKT  //
///////////

//Zeitpunkt des letzten Takts [ms]
unsigned long TICK_time = 0;
//War der Controller im letzten Takt verbunden? (für die LED-Anzeige)
bool PS4_was_connected = false;

////////////////////
// PS4-Controller //
////////////////////

//Angabe der Joystick Deadzone in %
//Deadzone bei beiden Joysticks für x- und y-Achse gleich
const float Jr_dz_proz = 10.0f;
const float Jl_dz_proz = 10.0f;
//Umrechnen in 8-bit/2 (0-128) Schritte (halbe Joystickachse), gerundet
const int Jr_dz = (int)((128.0f * Jr_dz_proz) / 100.0f + 0.5f);
const int Jl_dz = (int)((128.0f * Jl_dz_proz) / 100.0f + 0.5f);
//Variable für die Bewegungsmodi des linken Joysticks
//0: X=Rotation um die x-Achse (Phi), Y= Rotation um die y-Achse (Theta)
//1: X=Verschiebung um die x-Achse (X-Offset), Y=Verschiebung um die y-Achse (Y-Offset)
//2: X=Rotation um die z-Achse (Psi), Y= keine Zuordnung
//3: X=Drehen (beim Laufen: Kurve, im Stand: auf der Stelle), Y=Schrittweite -> Standard
int Jl_menue = 3;
//Variable für das Gait
//0: wave -> Standard, 1: quadpod, 2: ripple, 3: tripod
int J_gait = 0;

//Sollwerte für die Körperhaltung (werden über Rampen angefahren)
float Pose_Ang_tgt[3] = {NTR_Euler_Ang[0], NTR_Euler_Ang[1], NTR_Euler_Ang[2]};
float Pose_Off_tgt[3] = {NTR_V_off.x, NTR_V_off.y, NTR_V_off.z};
//Aktuelle Körperhaltung
float Pose_Ang[3] = {NTR_Euler_Ang[0], NTR_Euler_Ang[1], NTR_Euler_Ang[2]};
float Pose_Off[3] = {NTR_V_off.x, NTR_V_off.y, NTR_V_off.z};

//Joystick-Achse mit Deadzone auf -1 bis 1 umrechnen
//Innerhalb der Deadzone: 0, damit Rauschen des Sticks den Roboter nicht bewegt
float stickAxis(int value, int dz)
{
  if(value > dz) {return clampf((value - dz) / (127.0f - dz), 0.0f, 1.0f);}
  if(value < -dz) {return clampf((value + dz) / (128.0f - dz), -1.0f, 0.0f);}
  return 0.0f;
}

//Controller auslesen und Sollwerte für Bewegung und Körperhaltung setzen
void readController()
{
  //Variable für die Bewegungsmodi des linken Joysticks
  //Viereck: X=Rotation um die x-Achse (Phi), Y= Rotation um die y-Achse (Theta)
  //Dreieck: X=Verschiebung um die x-Achse (X-Offset), Y=Verschiebung um die y-Achse (Y-Offset)
  //Kreis: X=Rotation um die z-Achse (Psi), Y=keine Zuordnung
  //Kreuz: X=Drehen, Y=Veränderung der Schrittweite -> Standard
  if(PS4.Square())   {Jl_menue = 0;}
  if(PS4.Triangle()) {Jl_menue = 1;}
  if(PS4.Circle())   {Jl_menue = 2;}
  if(PS4.Cross())    {Jl_menue = 3;}

  /// Linker Joystick ///

  float lx = stickAxis(PS4.LStickX(), Jl_dz);
  float ly = stickAxis(PS4.LStickY(), Jl_dz);
  //Drehung pro Schritt [rad], positiv = nach links (gegen den Uhrzeigersinn)
  float turn = 0.0f;
  //Schrittweite [mm]
  float step_width = MOT_dX;

  switch(Jl_menue)
  {
    case 0:
      //Joystick links: x-Achse -> Rotation um die x-Achse (Phi)
      Pose_Ang_tgt[0] = NTR_Euler_Ang[0] + lx * grad_in_rad(J_dPhi);
      //Joystick links: y-Achse -> Rotation um die y-Achse (Theta)
      Pose_Ang_tgt[1] = NTR_Euler_Ang[1] + ly * grad_in_rad(J_dTheta);
    break;

    case 1:
      //Joystick links: x-Achse -> Verschiebung um die y-Achse (Y-Offset)
      Pose_Off_tgt[1] = NTR_V_off.y - lx * J_dY_Offs;
      //Joystick links: y-Achse -> Verschiebung um die x-Achse (X-Offset)
      Pose_Off_tgt[0] = NTR_V_off.x + ly * J_dX_Offs;
    break;

    case 2:
      //Joystick links: x-Achse -> Rotation um die z-Achse (Psi)
      Pose_Ang_tgt[2] = NTR_Euler_Ang[2] - lx * grad_in_rad(J_dPsi);
      //Joystick links: y-Achse -> keine Zuordnung
    break;

    case 3:
      //Joystick links: x-Achse -> Drehen
      //Beim Laufen: Kurve, ohne rechten Joystick: Drehen auf der Stelle
      //Je weiter der Stick ausgelenkt ist, desto stärker die Drehung (bis J_dPsi pro Schritt)
      //Rechts = im Uhrzeigersinn
      turn = -lx * grad_in_rad(J_dPsi);
      //Joystick links: y-Achse -> Veränderung der Schrittweite (30 bis 90 mm)
      step_width = MOT_dX + ly * MOT_dX_Range;
    break;
  }

  //Rechte analoge Schultertaste (0-255): "Turbo"
  //Vergrößert die Schrittweite stufenlos von der eingestellten Schrittweite (MOT_dX bzw. linker Stick)
  //bis zur maximalen Schrittweite (MOT_dX + MOT_dX_Range = 90 mm)
  float step_width_max = MOT_dX + MOT_dX_Range;
  if(step_width < step_width_max)
  {
    step_width += (PS4.R2Value() / 255.0f) * (step_width_max - step_width);
  }

  /// Rechter Joystick ///

  //Vektor beschreibt die x- und y-Position des analogen Joysticks (-128 bis 127)
  //Richtung = Laufrichtung, Auslenkung = Schrittgeschwindigkeit
  float rx = PS4.RStickX();
  float ry = PS4.RStickY();
  float L_V_JR = std::sqrt(rx * rx + ry * ry);
  Vec3f stride;
  float speed = 0.0f;
  if(L_V_JR > Jr_dz)
  {
    //Laufrichtung: Stick nach vorne = +x (vorne), Stick nach rechts = -y (rechts)
    stride = Vec3f(ry / L_V_JR, -rx / L_V_JR, 0.0f) * step_width;
    //Schrittgeschwindigkeit 0 (langsam) bis 1 (schnell)
    speed = clampf((L_V_JR - Jr_dz) / (127.0f - Jr_dz), 0.0f, 1.0f);
  }

  /// Analoge Schultertasten ///

  //Linke analoge Schultertaste (0-255): hebt den Körper an
  Pose_Off_tgt[2] = NTR_V_off.z + (PS4.L2Value() / 255.0f) * J_dZ_Offs_pos;
  //Schritthöhe beim Laufen: fest MOT_dZ
  //(Die rechte Schultertaste vergrößert die Schrittweite, siehe oben)
  float step_hight = MOT_dZ;

  /// Pfeiltasten ///

  //Gait wählen
  //Left = 0: wave -> Standard
  //Down = 1: quadpod
  //Up = 2: ripple
  //Right = 3: tripod
  if(PS4.Left())  {J_gait = 0;}
  if(PS4.Down())  {J_gait = 1;}
  if(PS4.Up())    {J_gait = 2;}
  if(PS4.Right()) {J_gait = 3;}

  //Sollwerte an die Bewegungssteuerung übergeben
  mot.setCommand(stride, turn, speed, step_hight);
  mot.setGait(J_gait);
}

//Ohne Controller: Roboter läuft weich in die Neutralstellung und bleibt stehen
void neutralCommands()
{
  mot.setCommand(Vec3f(), 0.0f, 0.0f, MOT_dZ);
  for(int i = 0; i < 3; i++)
  {
    Pose_Ang_tgt[i] = NTR_Euler_Ang[i];
    Pose_Off_tgt[i] = NTR_V_off[i];
  }
}

//Alle Bein-LEDs auf eine Farbe setzen
void setAllLeds(const CRGB &color)
{
  for(int i = 0; i < A_BEINE; i++) {led[i] = color;}
  FastLED.show();
}

///////////
// SETUP //
///////////

void setup()
{
  //RGB-LEDs (der Beine) initialisieren: blau = nicht verbunden
  FastLED.addLeds<WS2812, LED_PIN, GRB>(led, A_BEINE);
  setAllLeds(CRGB(0, 0, 100));

  //Serielle Kommunikation mit dem Maestro Servo Controller
  //ACHTUNG! Baudrate muss auch in der Maestro Software eingestellt werden
  Serial2.begin(115200, SERIAL_8N1, RXD2, TXD2);

  //Seriellen Monitor für Kommunikation mit dem PC initialisieren
  Serial.begin(115200);
  Serial.println("\n--- Start Serial Monitor ---\n");

  //Roboter auf Neutral-Position setzen
  pos.setNtrPos();
  pos.goToPos();
  /*
  //Ausgabe der Neutral-Position und der Servokonstanten
  Serial.println(pos.printPos());
  Serial.println(pos.printServoConst());
  */

  //Kommunikation mit dem PS4 Controller starten
  //Übergabe der MAC-Adresse, welche auf dem Controller gespeichert ist
  PS4.begin(PS4_MAC);
  Serial.println("Press PS-Button to initialize PS4-Controller...");
  //This method receives as input our callback function
  PS4.attachOnConnect(onConnect);

  TICK_time = millis();
}

//////////
// LOOP //
//////////

void loop()
{
  //Fester Takt: alle MOT_dt_ms eine neue Position berechnen und senden
  unsigned long now = millis();
  if(now - TICK_time < (unsigned long)MOT_dt_ms) {return;}
  TICK_time += MOT_dt_ms;
  //Wenn die Berechnung einmal deutlich länger gedauert hat: Takt neu ausrichten statt aufzuholen
  if(now - TICK_time > 5UL * MOT_dt_ms) {TICK_time = now;}

  #if DEBUG_TIMING
  unsigned long t_start = micros();
  #endif

  ////////////////////
  // PS4-Controller //
  ////////////////////

  bool connected = PS4.isConnected();
  if(connected) {readController();}
  //Wenn kein PS4-Controller verbunden ist, geht der Roboter weich in die Neutralposition
  else {neutralCommands();}

  ///////////////////////////////////
  // Bewegung von Basis und Beinen //
  ///////////////////////////////////

  //Beine: neue Fußpunkte berechnen
  mot.update(MOT_dt);
  pos.setPosTcp(mot.getTCP());
  //Körperhaltung: weich auf die Sollwerte zufahren
  for(int i = 0; i < 3; i++)
  {
    Pose_Ang[i] = rampTo(Pose_Ang[i], Pose_Ang_tgt[i], POSE_Rate_Ang * MOT_dt);
    Pose_Off[i] = rampTo(Pose_Off[i], Pose_Off_tgt[i], POSE_Rate_Lin * MOT_dt);
    pos.setPosEuAng(i, Pose_Ang[i]);
    pos.setPosVoff(i, Pose_Off[i]);
  }
  //Position setzen
  pos.goToPos();

  ///////////////////////////
  // Status-LEDs der Beine //
  ///////////////////////////

  if(connected)
  {
    //RGB-Werte für die Bein-LEDs ermitteln
    //Debug-Modus: grün = OK, gelb = Servo am Anschlag, rot = Position nicht erreichbar
    for(int i = 0; i < A_BEINE; i++) {rgb.setRgbDebug(i, pos.getStatus(i), pos.getStatus(i, 0), pos.getStatus(i, 1), pos.getStatus(i, 2), 5);}
    //Bewegungs-Modus
    //rgb.setRgbMove(50);
    //RGB-Werte für die Bein-LEDs setzen
    for(int i = 0; i < A_BEINE; i++)
    {
      int b = LED_Leg[i];
      led[i] = CRGB(rgb.getR(b), rgb.getG(b), rgb.getB(b));
    }
    FastLED.show();
  }
  //Verbindung verloren: LEDs wieder blau
  else if(PS4_was_connected)
  {
    setAllLeds(CRGB(0, 0, 100));
  }
  PS4_was_connected = connected;

  #if DEBUG_TIMING
  static unsigned long t_max = 0;
  static unsigned long t_print = 0;
  unsigned long t_used = micros() - t_start;
  if(t_used > t_max) {t_max = t_used;}
  if(now - t_print > 1000)
  {
    Serial.print("Rechenzeit pro Takt (max) [us]: ");
    Serial.println(t_max);
    t_max = 0;
    t_print = now;
  }
  #endif
}
