#include "imu.h"
#include "functions.h"

//Register des MPU6050
#define MPU_SMPLRT_DIV    0x19
#define MPU_CONFIG        0x1A
#define MPU_GYRO_CONFIG   0x1B
#define MPU_ACCEL_CONFIG  0x1C
#define MPU_ACCEL_XOUT_H  0x3B
#define MPU_PWR_MGMT_1    0x6B
#define MPU_WHO_AM_I      0x75

//Messbereiche: Beschleunigung +/-4 g, Gyro +/-500 Grad/s
//+/-4 g statt +/-2 g: Unter Last vibrieren die Servos; Spitzen über 2 g würden abgeschnitten
//und den Mittelwert verfälschen
static const float ACC_LSB_PER_G = 8192.0f;
static const float GYR_LSB_PER_DPS = 65.5f;
//I2C-Takt: 100 kHz (robust); das Auslesen dauert damit ca. 1,6 ms pro Takt
static const uint32_t I2C_FREQ = 100000;
//Nach so vielen Lesefehlern hintereinander gelten die Werte als ungültig
static const int ERR_MAX = 10;
//Nach so vielen Lesefehlern hintereinander wird der Sensor neu eingestellt (1 s)
//(z.B. nach einem Spannungseinbruch: Der MPU6050 startet dann neu und schläft)
static const int ERR_REINIT = 50;
//Plausibilitätsprüfung: Messungen außerhalb dieser Grenzen werden verworfen
//Im Stand und beim Laufen bleibt der Betrag der Beschleunigung nahe 1 g, die Drehraten bleiben klein.
//Gestörte I2C-Übertragungen (z.B. durch Störungen der Servoströme) liefern dagegen oft unsinnige Werte.
static const float ACC_MIN = 0.6f;     //[g]
static const float ACC_MAX = 1.4f;     //[g]
static const float GYR_MAX = 250.0f;   //[Grad/s]

//KONSTRUKTOR

Imu::Imu() : Addr(0), Roll(0.0f), Nick(0.0f), Valid(false), Err_Count(0), Err_Total(0), Rej_Total(0),
             Acc_Abs(0.0f), Acc_Roll(0.0f), Acc_Nick(0.0f), Cal_Left(0), Cal_N(0)
{
  for(int i = 0; i < 3; i++) {Gyro_Bias[i] = 0.0f; Gyro_R[i] = 0.0f; Cal_Gyr[i] = 0.0f; Cal_Acc[i] = 0.0f;}
}

//PRIVATE METHODEN

bool Imu::writeReg(uint8_t reg, uint8_t value)
{
  Wire.beginTransmission(Addr);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool Imu::configure()
{
  //Aufwecken, Takt vom Gyro X
  bool ok = writeReg(MPU_PWR_MGMT_1, 0x01);
  delay(10);
  //Tiefpass 10 Hz: dämpft die Vibrationen der belasteten Servos (Brummen) schon im Sensor
  //Für die Neigung reicht das völlig, die Verzögerung (ca. 14 ms) ist klein gegenüber den Servos
  //Abtastrate 100 Hz
  ok &= writeReg(MPU_CONFIG, 0x05);
  ok &= writeReg(MPU_SMPLRT_DIV, 9);
  //Gyro +/-500 Grad/s, Beschleunigung +/-4 g
  ok &= writeReg(MPU_GYRO_CONFIG, 0x08);
  ok &= writeReg(MPU_ACCEL_CONFIG, 0x08);
  return ok;
}

bool Imu::readRegs(uint8_t reg, uint8_t *buf, uint8_t len)
{
  Wire.beginTransmission(Addr);
  Wire.write(reg);
  if(Wire.endTransmission(false) != 0) {return false;}
  if(Wire.requestFrom(Addr, len) != len) {return false;}
  for(uint8_t i = 0; i < len; i++) {buf[i] = Wire.read();}
  return true;
}

bool Imu::readSensor(float acc[3], float gyr[3])
{
  uint8_t b[14];
  if(!readRegs(MPU_ACCEL_XOUT_H, b, 14)) {return false;}
  for(int i = 0; i < 3; i++)
  {
    int16_t a = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
    int16_t g = (int16_t)((b[8 + 2 * i] << 8) | b[8 + 2 * i + 1]);
    acc[i] = a / ACC_LSB_PER_G;
    gyr[i] = g / GYR_LSB_PER_DPS;
  }
  return true;
}

void Imu::toRobot(const float s[3], float r[3]) const
{
  for(int i = 0; i < 3; i++)
  {
    r[i] = IMU_Mount[i][0] * s[0] + IMU_Mount[i][1] * s[1] + IMU_Mount[i][2] * s[2];
  }
}

void Imu::accAngles(const float a[3], float &r, float &n) const
{
  r = rad_in_grad(std::atan2(a[1], a[2]));
  n = rad_in_grad(std::atan2(a[0], std::sqrt(a[1] * a[1] + a[2] * a[2])));
}

//ÖFFENTLICHE METHODEN

bool Imu::begin()
{
  Wire.begin(IMU_SDA, IMU_SCL, I2C_FREQ);

  //Sensor an den beiden möglichen Adressen suchen
  const uint8_t addrs[2] = {0x68, 0x69};
  Addr = 0;
  for(int i = 0; i < 2 && Addr == 0; i++)
  {
    Wire.beginTransmission(addrs[i]);
    if(Wire.endTransmission() == 0) {Addr = addrs[i];}
  }
  if(Addr == 0)
  {
    Serial.println("Lagesensor: nicht gefunden -> Gleichgewichtssinn nicht verfügbar");
    Valid = false;
    return false;
  }

  configure();
  delay(100);

  //Gyro kalibrieren: 1 s Mittelwert (Roboter steht still in der Neutralstellung)
  float sum[3] = {0.0f, 0.0f, 0.0f};
  float acc[3], gyr[3];
  int n = 0;
  for(int i = 0; i < 100; i++)
  {
    if(readSensor(acc, gyr))
    {
      for(int k = 0; k < 3; k++) {sum[k] += gyr[k];}
      n++;
    }
    delay(10);
  }
  if(n < 50)
  {
    Serial.println("Lagesensor: zu viele Lesefehler -> Gleichgewichtssinn nicht verfügbar");
    Addr = 0;
    Valid = false;
    return false;
  }
  for(int k = 0; k < 3; k++) {Gyro_Bias[k] = sum[k] / n;}

  //Startlage aus dem Beschleunigungssensor übernehmen
  float a[3];
  toRobot(acc, a);
  accAngles(a, Roll, Nick);

  Serial.printf("Lagesensor: gefunden an 0x%02X, Gyro-Nullpunkte %.2f / %.2f / %.2f Grad/s\n",
                Addr, Gyro_Bias[0], Gyro_Bias[1], Gyro_Bias[2]);
  Valid = true;
  Err_Count = 0;
  return true;
}

bool Imu::update(float dt)
{
  if(Addr == 0) {return false;}

  float acc[3], gyr[3];
  bool ok = readSensor(acc, gyr);
  if(!ok) {Err_Total++;}

  float a[3], g[3];
  float gyr_raw[3] = {gyr[0], gyr[1], gyr[2]};
  if(ok)
  {
    for(int k = 0; k < 3; k++) {gyr[k] -= Gyro_Bias[k];}
    toRobot(acc, a);
    toRobot(gyr, g);
    Acc_Abs = std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    for(int k = 0; k < 3; k++) {Gyro_R[k] = g[k];}
    //Plausibilitätsprüfung
    if(Acc_Abs < ACC_MIN || Acc_Abs > ACC_MAX ||
       std::fabs(g[0]) > GYR_MAX || std::fabs(g[1]) > GYR_MAX || std::fabs(g[2]) > GYR_MAX)
    {
      Rej_Total++;
      ok = false;
    }
  }

  if(!ok)
  {
    //Einzelne Fehler überbrücken, bei vielen hintereinander gelten die Werte als ungültig
    Err_Count++;
    if(Err_Count >= ERR_MAX) {Valid = false;}
    //Sensor hängt (z.B. nach Spannungseinbruch neu gestartet): neu einstellen
    if(Err_Count % ERR_REINIT == 0) {configure();}
    return false;
  }
  Err_Count = 0;

  float acc_roll, acc_nick;
  accAngles(a, acc_roll, acc_nick);
  Acc_Roll = acc_roll;
  Acc_Nick = acc_nick;

  //Kalibrierung im laufenden Betrieb: Messungen sammeln, am Ende Nullpunkte und Lage übernehmen
  if(Cal_Left > 0)
  {
    for(int k = 0; k < 3; k++) {Cal_Gyr[k] += gyr_raw[k]; Cal_Acc[k] += a[k];}
    Cal_N++;
    Cal_Left--;
    if(Cal_Left == 0 && Cal_N > 0)
    {
      for(int k = 0; k < 3; k++) {Gyro_Bias[k] = Cal_Gyr[k] / Cal_N; Cal_Acc[k] /= Cal_N;}
      accAngles(Cal_Acc, Roll, Nick);
      Serial.printf("Lagesensor: neu kalibriert, Gyro-Nullpunkte %.2f / %.2f / %.2f Grad/s\n",
                    Gyro_Bias[0], Gyro_Bias[1], Gyro_Bias[2]);
      return true;
    }
  }

  //War der Sensor ungültig (viele Lesefehler), neu aus dem Beschleunigungssensor starten
  if(!Valid)
  {
    Roll = acc_roll;
    Nick = acc_nick;
    Valid = true;
    return true;
  }

  //Komplementärfilter
  //Roll: Drehung um x (g[0]); Nick (Vorderseite hoch) = negative Drehung um y (-g[1])
  Roll = IMU_Alpha * (Roll + g[0] * dt) + (1.0f - IMU_Alpha) * acc_roll;
  Nick = IMU_Alpha * (Nick - g[1] * dt) + (1.0f - IMU_Alpha) * acc_nick;
  return true;
}

bool Imu::isValid() const
{
  return Addr != 0 && Valid;
}

void Imu::startCalibration(int ticks)
{
  Cal_Left = ticks;
  Cal_N = 0;
  for(int k = 0; k < 3; k++) {Cal_Gyr[k] = 0.0f; Cal_Acc[k] = 0.0f;}
}

bool Imu::isCalibrating() const {return Cal_Left > 0;}

float Imu::getAccRoll() const {return Acc_Roll - IMU_Roll_Off;}
float Imu::getAccNick() const {return Acc_Nick - IMU_Nick_Off;}

unsigned long Imu::getErrTotal() const {return Err_Total;}
unsigned long Imu::getRejTotal() const {return Rej_Total;}
float Imu::getAccAbs() const {return Acc_Abs;}
float Imu::getGyro(int axis) const {return Gyro_R[axis];}

float Imu::getRoll() const
{
  return grad_in_rad(Roll - IMU_Roll_Off);
}

float Imu::getNick() const
{
  return grad_in_rad(Nick - IMU_Nick_Off);
}
