/* ARIES V3 sensor fusion V2. Bench only, propulsion disconnected.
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
#include <stdlib.h>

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


const uint8_t MAG_ADDR=0x1E;
int16_t magX,magY,magZ;
bool magPresent=false;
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

// Candidate frame from level heading = 270 - atan2(Y,X).
// Forward=-Y, right=X, down=Z. Verify physically before using any heading.
// The calibration mean half-span is 2843/6 counts. 20% is a bench warning heuristic.
float benchHeading(float x,float y,float z,float rollRad,float pitchRad){
  float lateral=x*cosf(rollRad)-z*sinf(rollRad);
  float longitudinal=-y*cosf(pitchRad)+(x*sinf(rollRad)+z*cosf(rollRad))*sinf(pitchRad);
  if(lateral*lateral+longitudinal*longitudinal<1) return NAN;
  float h=atan2f(-lateral,longitudinal)/radPerDeg;
  return h<0?h+360:h;
}
void reportMag(){
  Serial.print(" | Mag: ");
  if(!magPresent || !readCompass()){Serial.print("unavailable");return;}
  float x=(magX-46.0f)*1.349953f,y=(magY+32.0f)*1.008156f,z=(magZ-91.5f)*0.789065f;
  float field=sqrtf(x*x+y*y+z*z);
  Serial.print(field,1);
  if(fabsf(field-2843.0f/6)>0.2f*(2843.0f/6)){
    Serial.print(" FIELD WARN");return;
  }
  if(stage!=4) return;
  float h=benchHeading(x,y,z,phi,theta);
  if(!isfinite(h)){Serial.print(" weak horizontal");return;}
  Serial.print(" | Test heading: ");Serial.print(h>=359.95f?0.0f:h,1);
}

// UART2 GGA and RMC health only. No coordinates printed.
// Require matching UTC, fresh checksummed reports and agreement.
char lineGPS[128];
uint8_t usedGPS=0;
bool receiving=false,seenG=false,seenR=false,okG=false,okR=false;
uint32_t stampG=0,stampR=0,badGPS=0;
char utcG[16]={},utcR[16]={};
int sats=0;
int hexDigitGPS(char c){
  if(c>='0'&&c<='9')return c-'0';
  if(c>='A'&&c<='F')return c-'A'+10;
  if(c>='a'&&c<='f')return c-'a'+10;
  return -1;
}
bool digitsGPS(const char *s){
  return *s && strspn(s,"0123456789")==strlen(s);
}
void parseGPS(char *s,uint32_t now){
  char *end=strchr(s,'*');
  if(!end || strlen(end)!=3){badGPS++;return;}
  int hi=hexDigitGPS(end[1]),lo=hexDigitGPS(end[2]);
  uint8_t sum=0;
  for(char *p=s+1;p<end;p++)sum^=*p;
  if(hi<0||lo<0||sum!=hi*16+lo){badGPS++;return;}
  *end=0;
  char *v[20]={s};int count=1;
  for(char *p=s;*p && count<20;p++)if(*p==','){*p=0;v[count++]=p+1;}
  bool g=!strcmp(s,"$GPGGA")||!strcmp(s,"$GNGGA");
  bool r=!strcmp(s,"$GPRMC")||!strcmp(s,"$GNRMC");
  if(!g&&!r)return;
  if(g)seenG=false;else seenR=false;
  if(count<8||strlen(v[1])>=16||strspn(v[1],"0123456789")!=6||
     (v[1][6] && (v[1][6]!='.'||!digitsGPS(v[1]+7)))){badGPS++;return;}
  if(g){
    if(strlen(v[6])!=1||!digitsGPS(v[6])||strlen(v[7])>2||!digitsGPS(v[7])){badGPS++;return;}
    sats=atoi(v[7]);okG=strchr("1245",v[6][0]) && sats>0 && *v[2] && *v[4];
    strcpy(utcG,v[1]);stampG=now;seenG=true;
  }else{
    okR=!strcmp(v[2],"A") && *v[3] && *v[5];
    strcpy(utcR,v[1]);stampR=now;seenR=true;
  }
}
void serviceGPS(){
  for(int i=0;i<96 && Serial2.available();i++){
    char c=(char)Serial2.read();
    if(c=='$'){usedGPS=0;receiving=true;}
    if(!receiving||c=='\r')continue;
    if(c=='\n'){lineGPS[usedGPS]=0;receiving=false;parseGPS(lineGPS,millis());}
    else if(usedGPS<sizeof(lineGPS)-1)lineGPS[usedGPS++]=c;
    else {receiving=false;badGPS++;}
  }
}
const char *gpsState(uint32_t now){
  if(!seenG||!seenR)return "WAIT GGA/RMC";
  if(now-stampG>2500 || now-stampR>2500)return "STALE";
  if(!okG||!okR)return "NO FIX";
  if(strcmp(utcG,utcR))return "WAIT UTC";
  return "FIX REPORTED";
}

void setup(){
  Serial.begin(USB_BAUD); delay(1200);
  Wire.begin(); Wire.setClock(100000);
  baroOK=beginBarometer(); magPresent=beginCompass(); Serial2.begin(9600);
  if(!beginIMU()){
    Serial.println("BMI088 ID error. Check wiring and reset.");
    while(true) delay(1000);
  }
  restartBias();
  lastIMU=micros();
}
void loop(){
  serviceGPS();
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
  reportMag();
  Serial.print(" | GPS: ");Serial.print(gpsState(millis()));
  if(seenG && millis()-stampG<=2500){Serial.print(" sats=");Serial.print(sats);}
  Serial.print(" bad=");Serial.print(badGPS);
  Serial.print(" | DPS310: ");
  if(!baroOK) Serial.println("missing");
  else if(!havePressure || millis()-baroStamp>1000) Serial.println("waiting/stale");
  else if(!altitudeCalibrated) Serial.println("calibrating");
  else {Serial.print(pressureHpa,2);Serial.print(" hPa ");Serial.print(temperatureC,2);Serial.print(" C ");Serial.print(relativeAltitudeM,2);Serial.println(" m relative");}
}
