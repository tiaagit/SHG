/*
  Sense-Health Glove
  Step 13: Full System Integration 

  ORDER OF OPERATION:
    Setup: sensor init -> flex calibration -> MPU6050 baseline
           -> initial temperature -> Wi-Fi + Telegram 
    Loop:  1 gestures + audio 
           2 fall detection 
           3 temperature 
           4 vital signs
           5 status print
           6 LED / vibration feedback 
           7 Telegram dispatch 


  Wiring:
  Potentiometer Thumb  -> GPIO34
  Potentiometer Index  -> GPIO35
  Potentiometer Middle -> GPIO32
  MPU6050 SDA/SCL      -> GPIO21 / GPIO22
  DS18B20 data         -> GPIO4 (4.7k pull-up to 3.3V)
  LED (vibration sub)  -> GPIO2 (220 ohm to GND)

  Serial test commands during monitoring:
  H = inject abnormal vitals (HR 135, SpO2 91)
  N = return vitals to normal simulation
*/

#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <time.h>
#include <math.h>

// ============================================
// PINS
// ============================================
#define FLEX_THUMB   34
#define FLEX_INDEX   35
#define FLEX_MIDDLE  32
#define DS18B20_PIN   4
#define LED_PIN       2

// ============================================
// OBJECTS
// ============================================
Adafruit_MPU6050 mpu;
OneWire oneWire(DS18B20_PIN);
DallasTemperature tempSensor(&oneWire);

WiFiClientSecure secureClient;
HTTPClient https;

// ============================================
// STRUCTS
// ============================================
struct GestureInfo {
  const char* phrase;
  int track;
  bool isEmergency;
};

// ============================================
// FLEX SENSOR / GESTURE VARIABLES
// ============================================
int thumbStraight = 0, thumbBent = 0;
int indexStraight = 0, indexBent = 0;
int middleStraight = 0, middleBent = 0;

bool thumbIsBent = false, indexIsBent = false, middleIsBent = false;

String previousGesture  = "";
String candidateGesture = "";
int stableCount = 0;
const int REQUIRED_STABLE_READINGS = 3;

// ============================================
// VITAL SIGNS (MAX30102 simulated) + TEMPERATURE
// ============================================
float simulatedHR   = 75.0;
float simulatedSpO2 = 98.0;
bool  vitalOverride = false;   // set by serial command H

float lastTempC  = 0.0;
bool  tempValid  = false;

const float HR_LOW    =  50.0;
const float HR_HIGH   = 120.0;
const float SPO2_LOW  =  94.0;
const float TEMP_HIGH =  38.5;

// ============================================
// FALL DETECTION THRESHOLDS (PROVISIONAL)
// ============================================
const float IMPACT_THRESHOLD_G    = 2.5;    // g
const float GYRO_IMPACT_DPS       = 177.6;  // deg/s (3.1 rad/s)
const float MOVEMENT_THRESHOLD_G  = 0.5;    // g deviation from 1 g
const float GYRO_MOVEMENT_DPS     = 50.0;   // deg/s
const float ORIENTATION_DEG       = 33.8;   // degrees (0.59 rad)
const float GYRO_STILL_DPS        = 20.0;   // deg/s
const float ACCEL_STILL_TOL_G     = 0.2;    // g from 1 g

const unsigned long POSSIBLE_FALL_TIMEOUT = 2000;
const unsigned long ORIENTATION_TIMEOUT   = 5000;
const unsigned long INACTIVITY_TIME       = 3000;
const unsigned long RESET_DELAY           = 5000;

enum FallState {
  NORMAL, POSSIBLE_FALL, WAIT_ORIENTATION, WAIT_INACTIVITY, FALL_DETECTED
};
FallState fallState = NORMAL;

float baselinePitch = 0, baselineRoll = 0;
float currentPitch  = 0, currentRoll  = 0;
float accelMag = 1.0, gyroMag = 0.0;

unsigned long possibleFallTime = 0;
unsigned long impactTime       = 0;
unsigned long inactivityStart  = 0;
unsigned long fallDetectedTime = 0;
bool inactivityStarted = false;

// ============================================
// TELEGRAM
// ============================================
const char* PATIENT_NAME = "Test User";
String botToken, chatID, telegramURL;
bool telegramReady = false;

const unsigned long VITAL_ALERT_COOLDOWN = 10000;  // ms
unsigned long lastVitalAlertSent = 0;

// ============================================
// EVENT FLAGS (reset every loop pass)
// ============================================
bool evGesture   = false;
bool evEmergency = false;
bool evFall      = false;
bool evVital     = false;
bool evTemp      = false;
String alertReason = "";

void addReason(String r) {
  if (alertReason.length() > 0) alertReason += " + ";
  alertReason += r;
}

// ============================================
// TIMING
// ============================================
unsigned long lastVitalReadTime   = 0;
unsigned long lastTempReadTime    = 0;
unsigned long lastStatusPrintTime = 0;

const unsigned long VITAL_INTERVAL  = 3000;
const unsigned long TEMP_INTERVAL   = 5000;
const unsigned long STATUS_INTERVAL = 2000;

// ============================================
// SERIAL HELPERS
// ============================================
String readInput(const char* prompt) {
  Serial.println(prompt);
  while (Serial.available() == 0) { delay(20); }
  String value = Serial.readStringUntil('\n');
  value.trim();
  return value;
}

void waitForInput() {
  Serial.println(">>> Set knob, then type any key + Enter");
  while (Serial.available() == 0) { delay(10); }
  delay(100);
  while (Serial.available() > 0) { Serial.read(); }
}

// ============================================
// FLEX SENSOR HELPERS
// ============================================
void calibrateSensor(const char* name, int pin, int &straightVal, int &bentVal) {
  Serial.println("--------------------------------");
  Serial.print("Calibrating: "); Serial.println(name);

  Serial.println("Turn knob to MINIMUM (straight):");
  waitForInput();
  delay(300);
  straightVal = analogRead(pin);
  Serial.print("Straight: "); Serial.println(straightVal);

  Serial.println("Turn knob to MAXIMUM (bent):");
  waitForInput();
  delay(300);
  bentVal = analogRead(pin);
  Serial.print("Bent: "); Serial.println(bentVal);
  Serial.println();
}

bool isBent(int raw, int straightVal, int bentVal) {
  int threshold = (straightVal + bentVal) / 2;
  return (bentVal > straightVal) ? (raw > threshold) : (raw < threshold);
}

String getGestureCode() {
  String g = "";
  g += thumbIsBent  ? "1" : "0";
  g += indexIsBent  ? "1" : "0";
  g += middleIsBent ? "1" : "0";
  return g;
}

GestureInfo getGestureInfo(String gesture) {
  if (gesture == "111") return { "EMERGENCY - ALERT REQUIRED", 1, true  };
  if (gesture == "010") return { "HELP ME",                    2, false };
  if (gesture == "100") return { "I AM IN PAIN",               3, false };
  if (gesture == "001") return { "I NEED THE BATHROOM",        4, false };
  if (gesture == "110") return { "I NEED REPOSITIONING",       5, false };
  if (gesture == "101") return { "I NEED WATER",               6, false };
  if (gesture == "011") return { "I NEED REST",                7, false };
  if (gesture == "000") return { "STANDBY / IDLE",             8, false };
  return { "UNKNOWN GESTURE", 0, false };
}

void simulateAudio(int track, const char* phrase) {
  Serial.print("[AUDIO] DFPlayer command: play track ");
  Serial.print(track);
  Serial.print(" -> \"");
  Serial.print(phrase);
  Serial.println("\"");
}

// ============================================
// STATUS HELPERS
// ============================================
String hrStatus(float hr)    { return (hr < HR_LOW || hr > HR_HIGH) ? "CRITICAL" : "NORMAL"; }
String spo2Status(float s)   { return (s < SPO2_LOW) ? "CRITICAL" : "NORMAL"; }
String tempStatus(float t)   { return (t > TEMP_HIGH) ? "CRITICAL" : "NORMAL"; }

// ============================================
// LED / VIBRATION SIMULATION (Step 11)
// ============================================
void vibrateGestureConfirm() {
  digitalWrite(LED_PIN, HIGH); delay(200);
  digitalWrite(LED_PIN, LOW);
}
void vibrateEmergency() {
  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_PIN, HIGH); delay(150);
    digitalWrite(LED_PIN, LOW);  delay(150);
  }
}
void vibrateFall() {
  for (int i = 0; i < 2; i++) {
    digitalWrite(LED_PIN, HIGH); delay(400);
    digitalWrite(LED_PIN, LOW);  delay(200);
  }
}
void vibrateVitalAlert() {
  for (int i = 0; i < 2; i++) {
    digitalWrite(LED_PIN, HIGH); delay(200);
    digitalWrite(LED_PIN, LOW);  delay(200);
  }
}

// ============================================
// FALL DETECTION HELPERS
// ============================================
float calcPitch(float x, float y, float z) {
  return atan2(-x, sqrt(y * y + z * z)) * RAD_TO_DEG;
}
float calcRoll(float y, float z) {
  return atan2(y, z) * RAD_TO_DEG;
}
float angleDiff(float a, float b) {
  float d = a - b;
  while (d >  180) d -= 360;
  while (d < -180) d += 360;
  return fabs(d);
}

void calibrateOrientation() {
  Serial.println("Calibrating MPU6050 orientation (keep still)...");
  float pt = 0, rt = 0;
  for (int i = 0; i < 50; i++) {
    sensors_event_t a, g, t;
    mpu.getEvent(&a, &g, &t);
    float ax = a.acceleration.x / 9.81;
    float ay = a.acceleration.y / 9.81;
    float az = a.acceleration.z / 9.81;
    pt += calcPitch(ax, ay, az);
    rt += calcRoll(ay, az);
    delay(20);
  }
  baselinePitch = pt / 50;
  baselineRoll  = rt / 50;
  Serial.println("MPU6050 orientation calibrated.");
}

void resetFallDetection() {
  fallState         = NORMAL;
  inactivityStarted = false;
  baselinePitch     = currentPitch;
  baselineRoll      = currentRoll;
  Serial.println("[FALL] Monitoring reset. Resuming.");
}

// ============================================
// TELEGRAM FUNCTIONS (Step 12)
// ============================================
String urlEncode(String value) {
  String encoded = "";
  const char hex[] = "0123456789ABCDEF";
  for (unsigned int i = 0; i < value.length(); i++) {
    uint8_t c = (uint8_t)value[i];
    if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
        (c >= '0' && c <= '9') ||
        c == '-' || c == '_' || c == '.' || c == '~') {
      encoded += (char)c;
    } else if (c == ' ') {
      encoded += '+';
    } else {
      encoded += '%';
      encoded += hex[c >> 4];
      encoded += hex[c & 0x0F];
    }
  }
  return encoded;
}

String getTimestamp() {
  struct tm timeInfo;
  if (!getLocalTime(&timeInfo, 2000)) return "Time unavailable";
  char buffer[30];
  strftime(buffer, sizeof(buffer), "%d-%m-%Y %H:%M:%S UTC+3", &timeInfo);
  return String(buffer);
}

bool sendTelegram(String message) {
  String payload = "chat_id=" + urlEncode(chatID) +
                   "&text="    + urlEncode(message);

  Serial.println("\nSending Telegram message...");
  unsigned long startTime = millis();
  int httpCode = https.POST(payload);
  unsigned long elapsed = millis() - startTime;
  String response = https.getString();

  Serial.println("--- TELEGRAM RESULT ---");
  Serial.print("HTTP code: ");        Serial.println(httpCode);
  Serial.print("Request duration: "); Serial.print(elapsed);
  Serial.println(" ms");

  bool success = (httpCode == 200 && response.indexOf("\"ok\":true") >= 0);

  if (success) {
    Serial.println("TELEGRAM MESSAGE ACCEPTED!");
    Serial.println(elapsed <= 2000 ? "HTTP TARGET MET!" : "HTTP TARGET NOT MET.");
  } else {
    Serial.println("TELEGRAM MESSAGE FAILED.");
    Serial.println(response);
  }
  return success;
}

void sendEmergencyAlert(String reason) {
  String message = "";
  message += "SENSE-HEALTH GLOVE\n";
  message += "EMERGENCY ALERT\n\n";
  message += "Patient: "; message += PATIENT_NAME;
  message += "\nTime: ";  message += getTimestamp();

  message += "\n\nHEART RATE: "; message += String(simulatedHR, 1);
  message += " BPM - ";         message += hrStatus(simulatedHR);

  message += "\nSpO2: "; message += String(simulatedSpO2, 1);
  message += "% - ";     message += spo2Status(simulatedSpO2);

  message += "\nTemperature: ";
  if (tempValid) {
    message += String(lastTempC, 1);
    message += " C - ";
    message += tempStatus(lastTempC);
  } else {
    message += "unavailable";
  }

  message += "\n\nTRIGGER: "; message += reason;
  message += "\n\nPlease check on the patient immediately.";

  sendTelegram(message);
}

// ============================================
// TEMPERATURE READ HELPER
// ============================================
void readTemperature() {
  tempSensor.requestTemperatures();
  float t = tempSensor.getTempCByIndex(0);
  if (t == DEVICE_DISCONNECTED_C) {
    tempValid = false;
  } else {
    lastTempC = t;
    tempValid = true;
  }
}

// ============================================
// SETUP
// ============================================
void setup() {
  Serial.begin(115200);
  Serial.setTimeout(120000);
  analogReadResolution(12);
  delay(2000);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  Serial.println("====================================");
  Serial.println("       SENSE-Health Glove");
  Serial.println("   Step 13: Full Integration");
  Serial.println("====================================");
  Serial.println();

  // ---- Sensor initialisation ----
  Wire.begin(21, 22);
  if (!mpu.begin()) {
    Serial.println("ERROR: MPU6050 not found. Check wiring.");
    while (1) { delay(10); }
  }
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  Serial.println("MPU6050 ready.");

  tempSensor.begin();
  Serial.println("DS18B20 ready.");
  Serial.println();

  // ---- Flex sensor calibration (Steps 2-5) ----
  Serial.println("=== FLEX SENSOR CALIBRATION ===");
  calibrateSensor("THUMB",  FLEX_THUMB,  thumbStraight,  thumbBent);
  calibrateSensor("INDEX",  FLEX_INDEX,  indexStraight,  indexBent);
  calibrateSensor("MIDDLE", FLEX_MIDDLE, middleStraight, middleBent);
  Serial.println("Flex sensors calibrated.");
  Serial.println();

  // ---- MPU6050 baseline (Steps 7-8) ----
  calibrateOrientation();

  // ---- Initial temperature (Step 9) ----
  readTemperature();
  Serial.print("Initial skin temperature: ");
  if (tempValid) { Serial.print(lastTempC, 1); Serial.println(" C"); }
  else           { Serial.println("unavailable"); }
  Serial.println();

  // ---- Wi-Fi + Telegram (Step 12, LAST) ----
  Serial.println("=== WI-FI AND TELEGRAM SETUP ===");
  Serial.println("Connecting to Wokwi Wi-Fi...");
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(1000);
  WiFi.begin("Wokwi-GUEST", "", 6);

  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 60) {
    delay(500);
    Serial.print(".");
    attempts++;
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nWi-Fi connected!");
    Serial.println(WiFi.localIP());

    botToken = readInput("Enter TEST bot token:");
    chatID   = readInput("Enter your Telegram chat ID:");

    if (botToken.length() > 0 && chatID.length() > 0) {
      secureClient.setInsecure();   // demonstration only
      telegramURL = "https://api.telegram.org/bot" + botToken + "/sendMessage";

      if (https.begin(secureClient, telegramURL)) {
        https.setReuse(true);
        https.setTimeout(15000);
        https.addHeader("Content-Type", "application/x-www-form-urlencoded");

        configTime(10800, 0, "pool.ntp.org", "time.google.com");

        Serial.println("Warming up Telegram connection...");
        telegramReady = sendTelegram(
          "SENSE-Health Glove\n"
          "Full system integration started.\n"
          "All subsystems active."
        );
        Serial.println(telegramReady ? "Telegram READY." : "Telegram warm-up FAILED.");
      } else {
        Serial.println("HTTPS setup failed. Telegram disabled.");
      }
    } else {
      Serial.println("Missing credentials. Telegram disabled.");
    }
  } else {
    Serial.println("\nWi-Fi failed. Telegram disabled.");
  }

  Serial.println();
  Serial.println("====================================");
  Serial.println("ALL SYSTEMS READY - MONITORING");
  Serial.println("Test commands: H = abnormal vitals, N = normal vitals");
  Serial.println("====================================");
  Serial.println();
}

// ============================================
// MAIN LOOP
// ============================================
void loop() {

  unsigned long now = millis();

  // Reset event flags for this pass
  evGesture = evEmergency = evFall = evVital = evTemp = false;
  alertReason = "";

  // ---- Serial test commands ----
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == 'H' || c == 'h') {
      vitalOverride = true;
      simulatedHR   = 135.0;
      simulatedSpO2 = 91.0;
      lastVitalReadTime = 0;   // evaluate on next pass
      Serial.println("[TEST] Abnormal vitals injected (HR 135, SpO2 91).");
    } else if (c == 'N' || c == 'n') {
      vitalOverride = false;
      Serial.println("[TEST] Vitals returned to normal simulation.");
    }
  }

  // ==========================================
  // 1. GESTURE RECOGNITION + AUDIO (Steps 2-6)
  // ==========================================
  int thumbRaw  = analogRead(FLEX_THUMB);
  int indexRaw  = analogRead(FLEX_INDEX);
  int middleRaw = analogRead(FLEX_MIDDLE);

  thumbIsBent  = isBent(thumbRaw,  thumbStraight,  thumbBent);
  indexIsBent  = isBent(indexRaw,  indexStraight,  indexBent);
  middleIsBent = isBent(middleRaw, middleStraight, middleBent);

  String currentGesture = getGestureCode();

  if (currentGesture == candidateGesture) {
    stableCount++;
  } else {
    candidateGesture = currentGesture;
    stableCount = 1;
  }

  if (stableCount >= REQUIRED_STABLE_READINGS &&
      currentGesture != previousGesture) {

    GestureInfo info = getGestureInfo(currentGesture);

    Serial.println("------------------------------------");
    Serial.print("[GESTURE] Code:   "); Serial.println(currentGesture);
    Serial.print("[GESTURE] Phrase: "); Serial.println(info.phrase);
    simulateAudio(info.track, info.phrase);
    Serial.println("------------------------------------");

    evGesture = true;
    if (info.isEmergency) {
      evEmergency = true;
      addReason("Emergency gesture detected (111)");
    }
    previousGesture = currentGesture;
  }

  // ==========================================
  // 2. FALL DETECTION (Steps 7-8)
  // ==========================================
  sensors_event_t accelEvt, gyroEvt, tempEvt;
  mpu.getEvent(&accelEvt, &gyroEvt, &tempEvt);

  float ax = accelEvt.acceleration.x / 9.81;   // m/s^2 -> g
  float ay = accelEvt.acceleration.y / 9.81;
  float az = accelEvt.acceleration.z / 9.81;
  float gx = gyroEvt.gyro.x * (180.0 / PI);    // rad/s -> deg/s
  float gy = gyroEvt.gyro.y * (180.0 / PI);
  float gz = gyroEvt.gyro.z * (180.0 / PI);

  accelMag = sqrt(ax * ax + ay * ay + az * az);
  gyroMag  = sqrt(gx * gx + gy * gy + gz * gz);

  currentPitch = calcPitch(ax, ay, az);
  currentRoll  = calcRoll(ay, az);

  float pitchChange = angleDiff(currentPitch, baselinePitch);
  float rollChange  = angleDiff(currentRoll,  baselineRoll);

  bool orientationChanged = (pitchChange >= ORIENTATION_DEG ||
                             rollChange  >= ORIENTATION_DEG);

  bool isInactive = (fabs(accelMag - 1.0) <= ACCEL_STILL_TOL_G &&
                     gyroMag <= GYRO_STILL_DPS);

  bool suddenMovement = (fabs(accelMag - 1.0) >= MOVEMENT_THRESHOLD_G ||
                         gyroMag >= GYRO_MOVEMENT_DPS);

  bool strongImpact = (accelMag >= IMPACT_THRESHOLD_G ||
                       gyroMag  >= GYRO_IMPACT_DPS);

  switch (fallState) {

    case NORMAL:
      if (strongImpact) {
        Serial.println("[FALL] Impact detected. Checking orientation...");
        fallState = WAIT_ORIENTATION;
        impactTime = now;
      } else if (suddenMovement) {
        Serial.println("[FALL] Sudden movement. Waiting for impact...");
        fallState = POSSIBLE_FALL;
        possibleFallTime = now;
      }
      break;

    case POSSIBLE_FALL:
      if (strongImpact) {
        Serial.println("[FALL] Impact confirmed. Checking orientation...");
        fallState = WAIT_ORIENTATION;
        impactTime = now;
      } else if (now - possibleFallTime >= POSSIBLE_FALL_TIMEOUT) {
        Serial.println("[FALL] No impact. Returning to normal.");
        fallState = NORMAL;
      }
      break;

    case WAIT_ORIENTATION:
      if (orientationChanged) {
        Serial.println("[FALL] Orientation change confirmed. Checking inactivity...");
        fallState = WAIT_INACTIVITY;
        inactivityStarted = false;
      } else if (now - impactTime >= ORIENTATION_TIMEOUT) {
        Serial.println("[FALL] No orientation change. No fall confirmed.");
        fallState = NORMAL;
      }
      break;

    case WAIT_INACTIVITY:
      if (isInactive) {
        if (!inactivityStarted) {
          inactivityStart = now;
          inactivityStarted = true;
          Serial.println("[FALL] Inactivity started...");
        } else if (now - inactivityStart >= INACTIVITY_TIME) {
          Serial.println("[FALL] *** FALL CONFIRMED ***");
          Serial.println("[FALL] Impact + orientation change + inactivity.");
          evFall = true;
          addReason("Fall detected (impact + orientation change + inactivity)");
          fallState = FALL_DETECTED;
          fallDetectedTime = now;
        }
      } else {
        inactivityStarted = false;
      }
      break;

    case FALL_DETECTED:
      if (now - fallDetectedTime >= RESET_DELAY) {
        resetFallDetection();
      }
      break;
  }

  // ==========================================
  // 3. TEMPERATURE - DS18B20 (Step 9)
  // ==========================================
  if (now - lastTempReadTime >= TEMP_INTERVAL) {
    readTemperature();

    Serial.println();
    Serial.println("[TEMP] DS18B20 reading:");
    if (tempValid) {
      Serial.print("       Skin temperature: ");
      Serial.print(lastTempC, 1);
      Serial.println(" C");
      Serial.print("       Status: ");
      Serial.println(tempStatus(lastTempC));

      if (lastTempC > TEMP_HIGH) {
        Serial.println("[TEMP] HIGH TEMPERATURE ALERT!");
        evTemp = true;
        addReason("High skin temperature");
      }
    } else {
      Serial.println("       Sensor not responding.");
    }
    lastTempReadTime = now;
  }

  // ==========================================
  // 4. VITAL SIGNS - MAX30102 simulated (Step 10)
  // ==========================================
  if (now - lastVitalReadTime >= VITAL_INTERVAL) {

    if (!vitalOverride) {
      simulatedHR   = 75.0 + random(-5, 6);
      simulatedSpO2 = 98.0 + random(-2, 2);
    }

    Serial.println();
    Serial.println("[VITALS] MAX30102 simulated reading:");
    Serial.print("         Heart rate: ");
    Serial.print(simulatedHR, 1);
    Serial.print(" BPM - ");
    Serial.println(hrStatus(simulatedHR));
    Serial.print("         SpO2:       ");
    Serial.print(simulatedSpO2, 1);
    Serial.print("% - ");
    Serial.println(spo2Status(simulatedSpO2));

    if (simulatedHR < HR_LOW || simulatedHR > HR_HIGH) {
      evVital = true;
      addReason("Abnormal heart rate");
    }
    if (simulatedSpO2 < SPO2_LOW) {
      evVital = true;
      addReason("Low SpO2");
    }
    if (evVital) {
      Serial.println("[VITALS] VITAL SIGN ALERT!");
    }
    lastVitalReadTime = now;
  }

  // ==========================================
  // 5. PERIODIC STATUS PRINT
  // ==========================================
  if (now - lastStatusPrintTime >= STATUS_INTERVAL) {
    Serial.println();
    Serial.println("--- SYSTEM STATUS ---");
    Serial.print("Gesture:    "); Serial.println(currentGesture);
    Serial.print("Accel:      "); Serial.print(accelMag, 2); Serial.println(" g");
    Serial.print("Gyro:       "); Serial.print(gyroMag, 1);  Serial.println(" deg/s");
    Serial.print("HR:         "); Serial.print(simulatedHR, 1);   Serial.println(" BPM");
    Serial.print("SpO2:       "); Serial.print(simulatedSpO2, 1); Serial.println("%");
    Serial.print("Temp:       ");
    if (tempValid) { Serial.print(lastTempC, 1); Serial.println(" C"); }
    else           { Serial.println("unavailable"); }
    Serial.print("Telegram:   "); Serial.println(telegramReady ? "ACTIVE" : "DISABLED");
    Serial.print("Fall state: ");
    switch (fallState) {
      case NORMAL:           Serial.println("NORMAL");           break;
      case POSSIBLE_FALL:    Serial.println("POSSIBLE FALL");    break;
      case WAIT_ORIENTATION: Serial.println("WAIT ORIENTATION"); break;
      case WAIT_INACTIVITY:  Serial.println("WAIT INACTIVITY");  break;
      case FALL_DETECTED:    Serial.println("FALL DETECTED");    break;
    }
    Serial.println("---------------------");
    lastStatusPrintTime = now;
  }

  // ==========================================
  // 6. LED / VIBRATION FEEDBACK (Step 11)
  // ==========================================
  if (evEmergency) {
    Serial.println("[VIBRATION] Emergency pattern: 3 quick flashes.");
    vibrateEmergency();
  } else if (evFall) {
    Serial.println("[VIBRATION] Fall pattern: 2 long flashes.");
    vibrateFall();
  } else if (evVital || evTemp) {
    Serial.println("[VIBRATION] Vital alert pattern: 2 short flashes.");
    vibrateVitalAlert();
  } else if (evGesture) {
    vibrateGestureConfirm();
  }

  // ==========================================
  // 7. TELEGRAM ALERT DISPATCH (Step 12)
  // ==========================================
  bool alertPending = (evEmergency || evFall || evVital || evTemp);

  if (alertPending) {
    bool cooldownPassed = (now - lastVitalAlertSent >= VITAL_ALERT_COOLDOWN);
    bool sendNow = evEmergency || evFall ||
                   ((evVital || evTemp) && cooldownPassed);

    if (sendNow) {
      if (telegramReady) {
        sendEmergencyAlert(alertReason);
        if (!evEmergency && !evFall) lastVitalAlertSent = now;
      } else {
        Serial.println("[TELEGRAM] Not available. Alert shown here only:");
        Serial.print("           ");
        Serial.println(alertReason);
      }
    }
  }

  delay(100);
}
