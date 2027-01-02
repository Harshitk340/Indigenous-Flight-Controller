/*
  ARIES V3 - D-front static attitude bench test
  BMI088 (software SPI) + DPS310 (I2C0) + HMC5883L (I2C0)

  Existing verified wiring:
    BMI088: GPIO25=SCK, GPIO26=SDI/MOSI, GPIO27=SDO/MISO,
            GPIO28=accelerometer CSB1, GPIO29=gyro CSB2.
    DPS310: VIN=3V3, GND=GND, SCK=SCL0, SDI=SDA0.


    Compass: white SDA -> SDA0, orange SCL -> SCL0.
    HMC5883L compass in GPS puck shares I2C0 with DPS310.

  Important:
    - Bench telemetry only. No motor outputs, arming or flight control.
    - D (USB side) is forward. Verify the level compass reference against D.
    Static accelerometer tilt only. No GPS parsing, gyro fusion or motor outputs.
    - GPS UART signal voltage must be confirmed 3.3V-safe.
    - GPS 5V power input does not imply 5V-tolerant signal pins.
    - Keep propellers removed and propulsion disconnected.
  
  Dependencies:
    Adafruit DPS310
    Adafruit BusIO
    Adafruit Unified Sensor
*/

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_DPS310.h>
#include <math.h>
#include <string.h>

TwoWire Wire(0);
Adafruit_DPS310 dps;

// ---------------- Configuration ----------------
static const uint32_t USB_BAUD = 115200;


static const uint8_t IMU_SCK = 25;
static const uint8_t IMU_MOSI = 26;
static const uint8_t IMU_MISO = 27;
static const uint8_t IMU_ACC_CS = 28;
static const uint8_t IMU_GYR_CS = 29;

static const uint8_t MAG_ADDR = 0x1E;






// ---------------- Sensor state ----------------
bool imuOK = false;
bool baroOK = false;
bool compassOK = false;


uint32_t lastIMU = 0;
uint32_t lastBaro = 0;




float pressureHpa = NAN;
float temperatureC = NAN;
float relativeAltitudeM = NAN;
float referencePressure = 0.0f;
float filteredPressure = 0.0f;
bool altitudeCalibrated = false;
uint8_t baroCalCount = 0;
float baroCalSum = 0.0f;
float baroCalMin = 1200.0f;
float baroCalMax = 300.0f;

int16_t magX = 0, magY = 0, magZ = 0;


// ---------------- BMI088 software SPI ----------------
uint8_t imuTransfer(uint8_t out) {
  uint8_t in = 0;
  for (int bit = 7; bit >= 0; --bit) {
    digitalWrite(IMU_MOSI, (out >> bit) & 1);
    delayMicroseconds(5);
    digitalWrite(IMU_SCK, HIGH);
    delayMicroseconds(5);
    in = (uint8_t)((in << 1) | (digitalRead(IMU_MISO) ? 1 : 0));
    digitalWrite(IMU_SCK, LOW);
  }
  return in;
}

void imuRead(uint8_t cs, uint8_t reg, uint8_t *data, uint8_t len) {
  digitalWrite(cs, LOW);
  delayMicroseconds(5);
  imuTransfer(reg | 0x80);
  if (cs == IMU_ACC_CS) imuTransfer(0x00); // BMI088 accel dummy byte
  for (uint8_t i = 0; i < len; ++i) data[i] = imuTransfer(0x00);
  digitalWrite(cs, HIGH);
  delayMicroseconds(5);
}

uint8_t imuReg(uint8_t cs, uint8_t reg) {
  uint8_t value = 0;
  imuRead(cs, reg, &value, 1);
  return value;
}

void imuWrite(uint8_t cs, uint8_t reg, uint8_t value) {
  digitalWrite(cs, LOW);
  delayMicroseconds(5);
  imuTransfer(reg & 0x7F);
  imuTransfer(value);
  digitalWrite(cs, HIGH);
  delay(5);
}

int16_t readLE16(const uint8_t *b) {
  return (int16_t)((uint16_t)b[0] | ((uint16_t)b[1] << 8));
}

bool beginIMU() {
  pinMode(IMU_ACC_CS, OUTPUT);
  pinMode(IMU_GYR_CS, OUTPUT);
  pinMode(IMU_SCK, OUTPUT);
  pinMode(IMU_MOSI, OUTPUT);
  pinMode(IMU_MISO, INPUT);

  digitalWrite(IMU_ACC_CS, HIGH);
  digitalWrite(IMU_GYR_CS, HIGH);
  digitalWrite(IMU_SCK, LOW);
  digitalWrite(IMU_MOSI, LOW);
  delay(50);

  (void)imuReg(IMU_ACC_CS, 0x00); // switch accelerometer to SPI mode
  delay(10);

  uint8_t accId = imuReg(IMU_ACC_CS, 0x00);
  uint8_t gyrId = imuReg(IMU_GYR_CS, 0x00);
  Serial.print("BMI088 IDs: ACC=0x");
  Serial.print(accId, HEX);
  Serial.print(" GYR=0x");
  Serial.println(gyrId, HEX);

  if (accId != 0x1E || gyrId != 0x0F) return false;

  imuWrite(IMU_ACC_CS, 0x7C, 0x00);
  imuWrite(IMU_ACC_CS, 0x7D, 0x04);
  delay(50);
  imuWrite(IMU_ACC_CS, 0x40, 0xA8);
  imuWrite(IMU_ACC_CS, 0x41, 0x01); // +/-6g
  imuWrite(IMU_GYR_CS, 0x11, 0x00);
  imuWrite(IMU_GYR_CS, 0x0F, 0x01); // +/-1000 deg/s
  imuWrite(IMU_GYR_CS, 0x10, 0x07); // 100 Hz
  delay(100);

  return true;
}

// ---------------- DPS310 ----------------
bool beginBarometer() {
  if (!dps.begin_I2C(0x77, &Wire)) return false;
  dps.configurePressure(DPS310_8HZ, DPS310_8SAMPLES);
  dps.configureTemperature(DPS310_8HZ, DPS310_8SAMPLES);
  return true;
}

void updateBarometer() {
  if (!dps.pressureAvailable() || !dps.temperatureAvailable()) return;

  sensors_event_t tempEvent, pressureEvent;
  if (!dps.getEvents(&tempEvent, &pressureEvent)) return;

  float p = pressureEvent.pressure;
  float t = tempEvent.temperature;
  if (!(p >= 300.0f && p <= 1200.0f) || !isfinite(t)) return;

  pressureHpa = p;
  temperatureC = t;

  if (!altitudeCalibrated) {
    baroCalSum += p;
    if (p < baroCalMin) baroCalMin = p;
    if (p > baroCalMax) baroCalMax = p;
    if (++baroCalCount >= 32) {
      if ((baroCalMax - baroCalMin) <= 0.30f) {
        referencePressure = baroCalSum / 32.0f;
        filteredPressure = referencePressure;
        altitudeCalibrated = true;
        relativeAltitudeM = 0.0f;
        Serial.println("DPS310 relative altitude reference established.");
      } else {
        Serial.println("DPS310 baseline unstable; restarting calibration.");
        baroCalCount = 0;
        baroCalSum = 0.0f;
        baroCalMin = 1200.0f;
        baroCalMax = 300.0f;
      }
    }
    return;
  }

  filteredPressure += 0.20f * (p - filteredPressure);
  relativeAltitudeM = 44330.0f *
    (1.0f - powf(filteredPressure / referencePressure, 0.1903f));
}

// ---------------- HMC5883L ----------------
bool magWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MAG_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool beginCompass() {
  Wire.beginTransmission(MAG_ADDR);
  Wire.write(0x0A);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MAG_ADDR, (uint8_t)3) != 3) return false;

  uint8_t idA = Wire.read();
  uint8_t idB = Wire.read();
  uint8_t idC = Wire.read();
  if (idA != 0x48 || idB != 0x34 || idC != 0x33) return false;

  // Same operating configuration as the existing compass test.
  return magWrite(0x00, 0x70) &&
         magWrite(0x01, 0x20) &&
         magWrite(0x02, 0x00);
}

bool readCompass() {
  Wire.beginTransmission(MAG_ADDR);
  Wire.write(0x03);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MAG_ADDR, (uint8_t)6) != 6) return false;

  uint8_t b[6];
  for (uint8_t i = 0; i < 6; ++i) b[i] = (uint8_t)Wire.read();

  // HMC5883L register order: X, Z, Y.
  magX = (int16_t)(((uint16_t)b[0] << 8) | b[1]);
  magZ = (int16_t)(((uint16_t)b[2] << 8) | b[3]);
  magY = (int16_t)(((uint16_t)b[4] << 8) | b[5]);

  if (magX == -4096 || magY == -4096 || magZ == -4096) return false;

  return true;
}

// Calibrated in the original sensor frame. D = USB side, A = right.
const float MAG_OFFSET_X=46.000f, MAG_OFFSET_Y=-32.000f, MAG_OFFSET_Z=91.500f;
const float MAG_SCALE_X=1.349953f, MAG_SCALE_Y=1.008156f, MAG_SCALE_Z=0.789065f;
float up[3], forward[3], rightAxis[3];
int stage=0;
float dot3(const float *a,const float *b) {
  return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
}
bool normalize3(float *v) {
  float n=sqrtf(dot3(v,v));
  if (!isfinite(n) || n<0.001f) return false;
  for(int i=0;i<3;i++) v[i]/=n;
  return true;
}
void capture(char cmd,const float *a) {
  if(cmd=='l') {
    for(int i=0;i<3;i++) up[i]=a[i];
    stage=1;
    Serial.println("Lift D (USB edge) 30-45 deg, hold still and send f.");
  } else if(cmd=='f' && stage==1) {
    float z=dot3(a,up);
    if(z<0.60f || z>0.94f) {Serial.println("Retry D-up tilt.");return;}
    for(int i=0;i<3;i++) forward[i]=a[i]-z*up[i];
    if(!normalize3(forward)) return;
    // Forward cross up points right in a right-handed accelerometer frame.
    for(int i=0;i<3;i++) rightAxis[i]=forward[(i+1)%3]*up[(i+2)%3]-forward[(i+2)%3]*up[(i+1)%3];
    stage=2;
    Serial.println("Return level, lower A (right edge) 30-45 deg and send r.");
  } else if(cmd=='r' && stage==2) {
    if(dot3(a,rightAxis)>-0.34f || fabsf(dot3(a,forward))>0.18f || dot3(a,up)<0.6f) {
      Serial.println("Right tilt check failed. Retry or restart with l.");return;
    }
    stage=3;
    Serial.println("Axis check passed. Return level and compare D with a compass.");
  }
}
void setup(){
  Serial.begin(115200);delay(1200);
  Wire.begin();Wire.setClock(100000);
  baroOK=beginBarometer();compassOK=beginCompass();imuOK=beginIMU();
  if(!imuOK || !compassOK || !baroOK){
    Serial.println("Check BMI088, HMC5883L and DPS310. Restart after checking wiring.");
    while(true) delay(1000);
  }
  Serial.println("Bench only. Keep still and level for 10 s, then send lowercase l.");
}
void loop(){
  uint32_t now=millis();
  if(now-lastBaro>=200){lastBaro=now;updateBarometer();}
  if(now-lastIMU<200) return;
  lastIMU=now;
  uint8_t b[6]; imuRead(IMU_ACC_CS,0x12,b,6);
  float a[3];
  for(int i=0;i<3;i++) a[i]=readLE16(b+2*i)/5460.0f;
  float n=sqrtf(dot3(a,a));
  if(n<0.90f || n>1.10f || !normalize3(a)){
    while(Serial.available()) Serial.read();
    Serial.println("Check acceleration and hold still.");return;
  }
  while(Serial.available()) capture(Serial.read(),a);
  Serial.print("Stage ");Serial.print(stage);
  bool level=false;
  if(stage==3){
    float f=dot3(a,forward),r=dot3(a,rightAxis),u=dot3(a,up);
    Serial.print(" | Roll deg: ");Serial.print(atan2f(-r,u)*180.0f/PI,1);
    Serial.print(" | Pitch deg: ");Serial.print(atan2f(f,sqrtf(r*r+u*u))*180.0f/PI,1);
    level=u>0.99863f; // within about 3 degrees
  }
  if(readCompass()){
    float x=(magX-MAG_OFFSET_X)*MAG_SCALE_X;
    float y=(magY-MAG_OFFSET_Y)*MAG_SCALE_Y;
    float z=(magZ-MAG_OFFSET_Z)*MAG_SCALE_Z;
    Serial.print(" | Mag XYZ: ");Serial.print(x,1);Serial.print(", ");Serial.print(y,1);Serial.print(", ");Serial.print(z,1);
    Serial.print(" | Field counts: ");Serial.print(sqrtf(x*x+y*y+z*z),1);
    if(level && (x!=0 || y!=0)){
      float h=fmodf(630.0f-atan2f(y,x)*180.0f/PI,360.0f);
      Serial.print(" | Provisional level heading: ");Serial.print(h>=359.95f?0.0f:h,1);
    }
  } else Serial.print(" | Compass read error");
  if(altitudeCalibrated){Serial.print(" | Last relative altitude m: ");Serial.print(relativeAltitudeM,2);}
  Serial.println();
}
