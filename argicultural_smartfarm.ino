#include <LiquidCrystal_I2C.h>

#include <BH1750.h>

#include <DHT.h>
#include <DHT_U.h>

#include <Adafruit_Sensor.h>

#include <Wire.h>
#include "DHT.h"
#include <LiquidCrystal_I2C.h>
#include <BH1750.h>

LiquidCrystal_I2C lcd(0x27, 20, 4);  // เปลี่ยนเป็น 0x3F หากจอไม่ขึ้น

#define PIN_DHT   4
#define DHTTYPE   DHT11
DHT dht(PIN_DHT, DHTTYPE);

BH1750 lightMeter;

#define PIN_SOIL_PWR  3
#define PIN_SOIL_A1   A0
#define PIN_SOIL_A2   A1

// Relays (Active-LOW: LOW=ON, HIGH=OFF)
#define R_LIGHT  10
#define R_PUMP   11
#define R_MISTER 6

// Soil calibration
int   SOIL_RAW_WET  = 350;
int   SOIL_RAW_DRY  = 900;
float targetMoist   = 60.0;  // SoilAvg < 60% → รดน้ำ

// Cadence
const unsigned long ENV_READ_EVERY_MS  = 5000;
const unsigned long LUX_READ_EVERY_MS  = 5000;
const unsigned long SOIL_READ_EVERY_MS = 5000;
const unsigned long SOIL_PWR_SETTLE_MS = 600;

// Pump
unsigned long pumpRunMs      = 10000;
unsigned long irrigLockoutMs = 30000UL;
uint8_t irrigStartHour = 0, irrigEndHour = 23;

// Mister (Temp-only)
const unsigned long MIST_LOCKOUT_MS = 30000UL;
const unsigned long MIST_HOT_MS     = 10000UL;
float tempHotC = 27.0;

bool   mistRunning = false;
unsigned long tMistStart = 0, tMistLast = 0;

// States & vars
float tAir=NAN, rhAir=NAN, luxVal=NAN;
float moist1=0, moist2=0, moistAvg=0;

unsigned long tEnvLast=0, tLuxLast=0, tSoilLast=0, tLcdLast=0;

bool irrigating=false; unsigned long tIrrStart=0, tIrrLast=0;

enum SoilReadState { SOIL_IDLE, SOIL_PWR_ON_WAIT, SOIL_SAMPLE_DONE };
SoilReadState soilState=SOIL_IDLE; unsigned long tSoilPwrOn=0;

// Helpers
inline void relayOn(uint8_t pin){ digitalWrite(pin, LOW); }   // Active-LOW
inline void relayOff(uint8_t pin){ digitalWrite(pin, HIGH); }

float rawToMoistPct(int raw){
  float pct = ((float)SOIL_RAW_DRY - raw) / ((float)SOIL_RAW_DRY - SOIL_RAW_WET) * 100.0;
  if(pct<0) pct=0; if(pct>100) pct=100; return pct;
}
char relayOnChar(uint8_t pin){ return (digitalRead(pin)==LOW)?'1':'0'; }

int  getHourNow(){ return (millis()/3600000UL)%24; }
bool withinHours(uint8_t s,uint8_t e){ int h=getHourNow(); return (s<=e)?(h>=s&&h<e):(h>=s||h<e); }

bool wantLight(){ return (!isnan(luxVal) && luxVal < 1000.0); }

void controlMister(unsigned long now) {
  if(mistRunning) {
    if(!isnan(tAir) && tAir >= tempHotC && (now - tMistStart >= MIST_HOT_MS)){
      relayOff(R_MISTER);
      mistRunning = false;
      tMistLast = now;
    }
    return;
  }
  if(now - tMistLast >= MIST_LOCKOUT_MS){
    if(!isnan(tAir) && tAir >= tempHotC){
      relayOn(R_MISTER);
      mistRunning = true;
      tMistStart = now;
    }
  }
}

void setup(){
  // Serial.begin(9600);

  pinMode(PIN_SOIL_PWR, OUTPUT); digitalWrite(PIN_SOIL_PWR, LOW);
  pinMode(R_LIGHT, OUTPUT);  relayOff(R_LIGHT);
  pinMode(R_PUMP,  OUTPUT);  relayOff(R_PUMP);
  pinMode(R_MISTER,OUTPUT);  relayOff(R_MISTER);

  Wire.begin();
  dht.begin();
  lightMeter.begin(BH1750::CONTINUOUS_HIGH_RES_MODE);

  lcd.init(); lcd.backlight();
  lcd.clear();
  lcd.setCursor(0,0); lcd.print("Lettuce Ctrl UNO");
  lcd.setCursor(0,1); lcd.print("P<60%:10s  M:Temp>=27C");
}

void loop(){
  unsigned long now=millis();

  // DHT11
  if(now - tEnvLast >= ENV_READ_EVERY_MS){
    tEnvLast = now;
    tAir = dht.readTemperature();
    rhAir = dht.readHumidity();
  }

  // BH1750
  if(now - tLuxLast >= LUX_READ_EVERY_MS){
    tLuxLast = now;
    luxVal = lightMeter.readLightLevel();
  }

  // Light control
  if(!isnan(luxVal)){
    if(wantLight()) relayOn(R_LIGHT);
    else            relayOff(R_LIGHT);
  }

  // Soil read state machine
  if(now - tSoilLast >= SOIL_READ_EVERY_MS && soilState==SOIL_IDLE){
    soilState = SOIL_PWR_ON_WAIT;
    tSoilPwrOn = now;
    digitalWrite(PIN_SOIL_PWR, HIGH);
  }
  if(soilState==SOIL_PWR_ON_WAIT && now - tSoilPwrOn >= SOIL_PWR_SETTLE_MS){
    int raw1 = analogRead(PIN_SOIL_A1);
    int raw2 = analogRead(PIN_SOIL_A2);
    digitalWrite(PIN_SOIL_PWR, LOW);
    moist1 = rawToMoistPct(raw1);
    moist2 = rawToMoistPct(raw2);
    moistAvg = (moist1 + moist2)/2.0;
    soilState = SOIL_SAMPLE_DONE;
  }
  if(soilState==SOIL_SAMPLE_DONE){ tSoilLast=now; soilState=SOIL_IDLE; }

  // Pump
  bool timeOK = withinHours(irrigStartHour,irrigEndHour);
  bool lockOK = (now - tIrrLast >= irrigLockoutMs);
  if(!irrigating){
    if(timeOK && lockOK && (moistAvg>0) && (moistAvg<targetMoist)){
      irrigating = true; tIrrStart = now; relayOn(R_PUMP);
    }
  }else{
    if(now - tIrrStart >= pumpRunMs){
      irrigating=false; relayOff(R_PUMP); tIrrLast=now;
    }
  }

  // Mister
  controlMister(now);

  // LCD (no Avg/LM/Msg)
  if(now - tLcdLast >= 500){
    tLcdLast = now;

    lcd.setCursor(0,0);
    lcd.print("Tmp:");
    if(!isnan(tAir)) lcd.print(tAir,1); else lcd.print("--.-");
    lcd.print("C H:");
    if(!isnan(rhAir)) lcd.print((int)rhAir); else lcd.print("--");
    lcd.print("%   ");

    lcd.setCursor(0,1);
    lcd.print("Lux:");
    if(!isnan(luxVal)) lcd.print((int)luxVal); else lcd.print("--");
    lcd.print(" Lx ");
    lcd.print("P"); lcd.print(relayOnChar(R_PUMP));
    lcd.print(" M"); lcd.print(relayOnChar(R_MISTER));
    lcd.print(" S"); lcd.print(relayOnChar(R_LIGHT));

    lcd.setCursor(0,2);
    lcd.print("So1:"); lcd.print((int)moist1); lcd.print("% ");
    lcd.print("So2:"); lcd.print((int)moist2); lcd.print("% ");

    lcd.setCursor(0,3);
    lcd.print("                    "); // ว่าง
  }
}