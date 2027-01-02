/* ARIES V3 sensor fusion V1. Bench only, propulsion disconnected.
   BMI088 GPIO 25..29 and Adafruit DPS310 I2C0 0x77.
   Stay level and still for bias and altitude baseline. Follow l/f/r prompts.
   Return level and send z to start or reset relative yaw. b recalibrates.
   Use gentle tilts below 60 degrees. Yaw drifts. No navigation or actuators.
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

// ---------------- Sensor state ----------------

bool baroOK = false;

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

uint32_t baroStamp=0;
bool havePressure=false;
void updateBarometer() {
  if (!dps.pressureAvailable() || !dps.temperatureAvailable()) return;

  sensors_event_t tempEvent, pressureEvent;
  if (!dps.getEvents(&tempEvent, &pressureEvent)) return;

  float p = pressureEvent.pressure;
  float t = tempEvent.temperature;
  if (!(p >= 300.0f && p <= 1200.0f) || !isfinite(t)) return;

  baroStamp=millis(); havePressure=true;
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
    Serial.println("Axis check passed. Return level and send z.");
  }
}

float bias[3]={}, phi=0, theta=0, psi=0;
uint16_t samples=0;
uint32_t lastPrint=0;
const float radPerDeg=0.01745329252f;
void restartBias(){
  samples=0; stage=0;
  for(int i=0;i<3;i++) bias[i]=0;
  Serial.println("Bias: keep level and still.");
}
bool advanceFusion(const float *a,const float *w,float dt,bool trust){
  // Body frame forward, right, down. Angles in radians.
  float p=dot3(w,forward)*radPerDeg, q=dot3(w,rightAxis)*radPerDeg;
  float r=-dot3(w,up)*radPerDeg;
  float crossRate=q*sinf(phi)+r*cosf(phi);
  float yawRate=crossRate/cosf(theta);
  float pitchRate=q*cosf(phi)-r*sinf(phi);
  phi+=(p+yawRate*sinf(theta))*dt;
  theta+=pitchRate*dt;
  psi+=yawRate*dt;
  psi=atan2f(sinf(psi),cosf(psi));
  if(trust){
    float x=dot3(a,forward),y=dot3(a,rightAxis),z=dot3(a,up);
    if(z<=0) return false;
    float k=dt/(0.5f+dt);
    phi+=k*(atan2f(-y,z)-phi);
    theta+=k*(atan2f(x,sqrtf(y*y+z*z))-theta);
  }
  return fabsf(theta)<70*radPerDeg && fabsf(phi)<70*radPerDeg && isfinite(psi);
}
void setup(){
  Serial.begin(USB_BAUD); delay(1200);
  Wire.begin(); Wire.setClock(100000);
  baroOK=beginBarometer();
  if(!beginIMU()){
    Serial.println("BMI088 ID error. Check wiring and reset.");
    while(true) delay(1000);
  }
  restartBias();
  lastIMU=micros();
}
void loop(){
  uint32_t now=millis();
  if(baroOK && now-lastBaro>=200){lastBaro=now;updateBarometer();}
  uint32_t tick=micros(),elapsed=tick-lastIMU;
  if(elapsed<10000) return;
  lastIMU=tick;
  if(elapsed>50000 && stage==4){
    stage=3;Serial.println("Timing gap. Return level and send z.");
  }
  uint8_t ab[6],gb[6];
  imuRead(IMU_ACC_CS,0x12,ab,6);imuRead(IMU_GYR_CS,0x02,gb,6);
  float a[3],w[3];
  for(int i=0;i<3;i++){
    a[i]=readLE16(ab+2*i)/5460.0f;
    w[i]=readLE16(gb+2*i)/32.768f;
  }
  float n=sqrtf(dot3(a,a));
  if(n<0.1f || n>3 || imuReg(IMU_ACC_CS,0)!=0x1E || imuReg(IMU_GYR_CS,0)!=0x0F){
    Serial.println("IMU fault. Check sensor and reset.");
    while(true) delay(1000);
  }
  normalize3(a);
  char cmd=0;
  while(Serial.available()){
    int v=Serial.read();
    if(v=='b'||v=='l'||v=='f'||v=='r'||v=='z') cmd=(char)v;
  }
  if(cmd=='b'){restartBias();return;}
  bool trust=fabsf(n-1)<0.10f;
  if(samples<400){
    if(!trust || dot3(w,w)>9 || elapsed>50000){
      if(samples) restartBias();
    }else{
      for(int i=0;i<3;i++) bias[i]+=w[i];
      if(++samples==400){
        for(int i=0;i<3;i++) bias[i]/=400;
        Serial.println("Bias ready. Keep level until barometer settles, then send l.");
      }
    }
  }else{
    for(int i=0;i<3;i++) w[i]-=bias[i];
    if(cmd){
      if(!trust || dot3(w,w)>4) Serial.println("Hold still and resend.");
      else if(cmd=='z' && stage>=3){
        if(dot3(a,up)>0.99863f){
          phi=theta=psi=0;stage=4;
          Serial.println("Fusion started. Relative yaw zeroed.");
          return;
        }else Serial.println("Return level and resend z.");
      }else capture(cmd,a);
    }
    if(stage==4 && !advanceFusion(a,w,elapsed*1e-6f,trust)){
      stage=3;Serial.println("Tilt limit. Return level and send z.");
    }
  }
  if(now-lastPrint<200) return;
  lastPrint=now;
  Serial.print("Stage ");Serial.print(stage);
  if(samples<400){Serial.print(" | Bias samples: ");Serial.print(samples);}
  if(stage==4){
    Serial.print(" | Roll: ");Serial.print(phi/radPerDeg,1);
    Serial.print(" | Pitch: ");Serial.print(theta/radPerDeg,1);
    Serial.print(" | Relative yaw: ");Serial.print(psi/radPerDeg,1);
    if(!trust) Serial.print(" | Gyro only");
  }
  Serial.print(" | DPS310: ");
  if(!baroOK) Serial.println("missing");
  else if(!havePressure || millis()-baroStamp>1000) Serial.println("waiting/stale");
  else if(!altitudeCalibrated) Serial.println("calibrating");
  else {Serial.print(relativeAltitudeM,2);Serial.println(" m relative");}
}
