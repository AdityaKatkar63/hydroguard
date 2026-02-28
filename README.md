# hydroguard
dam automation system
// ====== ESP32 Dam Gate Controller (Single VPin Gate2, Minimal Firebase, NO temperature) ======
#define BLYNK_TEMPLATE_ID   "TMPL3SepM8g7G"
#define BLYNK_TEMPLATE_NAME "DamGateControler"
#define BLYNK_AUTH_TOKEN    "L-FfFnhtXbK-3UgSYOfjr4cTr5u6eW6M"

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <LiquidCrystal_I2C.h>
#include <NewPing.h>
#include <WiFi.h>

#define BLYNK_PRINT Serial
#define BLYNK_HEARTBEAT 30
#include <BlynkSimpleEsp32.h>

// ---- New Firebase client (no FirebaseJson include needed) ----
#include <Firebase_ESP_Client.h>

// ---------- USER CONFIG ----------
#define TANK_DEPTH_MM        324     // your measured EMPTY tank distance (sensor -> bottom), in mm
#define LEVEL_HIGH_THRESH    200     // % threshold for "HIGH (ALERT)"; adjust if needed
#define LEVEL_OK_THRESH      190     // % threshold for "OK" vs "LOW"

// Servos (SG90 @50Hz on PCA9685)
#define SERVO_MIN_US         500
#define SERVO_MAX_US         2500
#define SERVO_TEST_SWEEP     0
#define CONTROL_SERVO_BY_LEVEL 1     // Gate1 on CH0 follows water level

// Gate2 (remote, via Blynk switch)
#define SERVO_LEVEL_CH         0
#define SERVO_REMOTE_CH        1
#define SERVO_REMOTE_OPEN_DEG  180
#define SERVO_REMOTE_CLOSE_DEG 0

// GPIOs
const int PIN_LED_RED   = 19;
const int PIN_LED_GREEN = 23;
const int PIN_BUZZER    = 27;

// Ultrasonic #1 (water level) — SR04M-2 / JSN-SR04T style
#define TRIG_PIN1         18
#define ECHO_PIN1         25
#define MAX_DISTANCE1_CM  ((TANK_DEPTH_MM / 10) + 50)
#define WATER_PING_MEDIAN 7

// Ultrasonic #2 (wall displacement) — HC-SR04
#define TRIG_PIN2         4
#define ECHO_PIN2         16
#define MAX_DISTANCE2_CM  200
#define WALL_PING_MEDIAN  7

// Displacement tuning
#define BASELINE_SECONDS          5
#define MOVAVG_WINDOW             8
#define DELTA_ALERT_MM            3
#define DELTA_CLEAR_MM            2
#define SUSTAIN_COUNT_FOR_ALERT   8
#define SUSTAIN_COUNT_FOR_CLEAR   8

// Wi-Fi
const char* WIFI_SSID = "abc";
const char* WIFI_PASS = "12345678";

// ======= SINGLE BLYNK VIRTUAL PIN =======
#define VPIN_GATE2   V0     // Switch: 1=open, 0=close
// =======================================

// ---- Firebase (new client objects) ----
FirebaseData fbdo;
FirebaseAuth auth;
FirebaseConfig config;

// Use database_url (with https://) for Firebase_ESP_Client
const char* FB_URL    = "https://damgatecontroler-default-rtdb.firebaseio.com";
const char* FB_APIKEY = "AIzaSyADuG4qfC-NJdHcCaoXOYsCcA2LJTSE0k4";
const char* FB_EMAIL  = "ydesai937@gmail.com";
const char* FB_PASS   = "Abc@2004....";
const String FB_BASE  = "/damSystem";

// Devices
Adafruit_PWMServoDriver pwm(0x40);
LiquidCrystal_I2C lcd(0x27, 20, 4);
NewPing sonar    (TRIG_PIN1, ECHO_PIN1, MAX_DISTANCE1_CM);
NewPing wallSonar(TRIG_PIN2, ECHO_PIN2, MAX_DISTANCE2_CM);

// ===================== NEW: DISCHARGE (m³/s) MODEL =====================
// Standard hydraulic formula (sluice/orifice-like):
// Q = Cd * b * a * sqrt(2*g*h)
// where a = opening height, derived from gate angle 0..100 deg

#define CD               0.62f     // discharge coefficient (typical)
#define GATE_WIDTH_M     1.00f     // assumed gate width in meters (EDIT if needed)
#define GATE_MAX_OPEN_M  0.50f     // assumed max opening height at 100° (EDIT)
#define HEAD_M           1.00f     // assumed effective head in meters (EDIT)
#define G_CONST          9.81f

float dischargeTable[101]; // 0..100 degree

void buildDischargeTable() {
  for (int deg = 0; deg <= 100; deg++) {
    float a = (deg / 100.0f) * GATE_MAX_OPEN_M; // opening height in meters
    float Q = CD * GATE_WIDTH_M * a * sqrtf(2.0f * G_CONST * HEAD_M); // m³/s
    dischargeTable[deg] = Q;
  }
}
float getDischargeForDeg(int deg0_100) {
  if (deg0_100 < 0) deg0_100 = 0;
  if (deg0_100 > 100) deg0_100 = 100;
  return dischargeTable[deg0_100];
}
// ======================================================================

// State
bool lcd_ok = false;
BlynkTimer timers;
volatile bool gate2Open = false;

int  wallBaselineMM = -1;
bool wallAlert = false;
int  overCount = 0, underCount = 0;
int  movBuf[MOVAVG_WINDOW];
int  movIdx = 0, movCount = 0;

struct SystemState {
  int water_mm     = -1;
  int level_pct    = -1;
  int gate1_deg    = -1;
  bool gate2_open  = false;
  int wall_mm      = -1;
  int wall_delta   = -1;
  String status    = "No Reading";
  bool crackRisk   = false;

  // -------- NEW --------
  int gate_deg_0_100 = 0;        // Gate1 degree clamped 0..100 for discharge
  float discharge_m3s = 0.0f;    // Discharge value (m³/s)
} g;

// --- Ping scheduler to prevent crosstalk ---
volatile bool pingBusy = false;
uint8_t pingPhase = 0;              // 0 = WATER next, 1 = WALL next
unsigned long nextPingAt = 0;

// ===== Helpers =====
uint16_t usToTicks(uint16_t microseconds) {
  float period_us = 1000000.0 / 50.0;   // 20,000 us @50Hz
  float tick_us   = period_us / 4096.0; // ~4.88 us/tick
  return (uint16_t)(microseconds / tick_us);
}
void setServoAngle(uint8_t ch, float deg) {
  if (deg < 0) deg = 0;
  if (deg > 180) deg = 180;
  uint16_t pulse = map((long)deg, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
  uint16_t ticks = usToTicks(pulse);
  pwm.setPWM(ch, 0, ticks);
}
bool probeI2C(uint8_t addr) { Wire.beginTransmission(addr); return (Wire.endTransmission() == 0); }

void initLCD() {
  Wire.begin(21, 22);
  lcd = LiquidCrystal_I2C(0x27, 20, 4);
  if (probeI2C(0x27)) { lcd.init(); lcd.backlight(); lcd_ok = true; return; }
  LiquidCrystal_I2C lcd_fallback(0x3F, 20, 4);
  lcd = lcd_fallback;
  if (probeI2C(0x3F)) { lcd.init(); lcd.backlight(); lcd_ok = true; return; }
  lcd_ok = false;
}
void lcdPrintCentered(uint8_t row, const String &text) {
  if (!lcd_ok) return;
  String s = text; if (s.length() > 20) s = s.substring(0, 20);
  int start = max(0, (20 - (int)s.length()) / 2);
  lcd.setCursor(0, row); for (int i = 0; i < 20; i++) lcd.print(' ');
  lcd.setCursor(start, row); lcd.print(s);
}
void printPadded(LiquidCrystal_I2C &d, int v, int width) { char buf[12]; snprintf(buf, sizeof(buf), "%*d", width, v); d.print(buf); }

// ---- SR04M-2 / JSN-SR04T distance (for WATER) — NO temperature ----
int readDistanceMM_SR04M2(NewPing &snr, uint8_t medianCount) {
  unsigned int uS = snr.ping_median(medianCount);
  if (uS == 0) return -1;
  float mm = (uS * 10.0f) / 57.5f;
  if (mm <= 0 || mm > 10000) return -1;
  return (int)(mm + 0.5f);
}

// ---- HC-SR04 distance (for WALL) — NO temperature ----
int readDistanceMM_HCSR04(NewPing &snr, uint8_t medianCount) {
  unsigned int uS = snr.ping_median(medianCount);
  if (uS == 0) return -1;
  float mm = (uS * 10.0f) / 58.0f;
  if (mm <= 0 || mm > 10000) return -1;
  return (int)(mm + 0.5f);
}

int movingAverageAdd(int mm) {
  movBuf[movIdx] = mm; movIdx = (movIdx + 1) % MOVAVG_WINDOW;
  if (movCount < MOVAVG_WINDOW) movCount++;
  long sum = 0; for (int i=0;i<movCount;i++) sum += movBuf[i];
  return (int)(sum / (movCount == 0 ? 1 : movCount));
}
int readWallMM_Filtered() {
  int mm = readDistanceMM_HCSR04(wallSonar, WALL_PING_MEDIAN);
  if (mm < 0) return -1;
  return movingAverageAdd(mm);
}
void wallBaselineCalibrate() {
  unsigned long t0 = millis(); const int CAP = 64; int vals[CAP]; int n = 0;
  while (millis() - t0 < (BASELINE_SECONDS * 1000UL)) {
    int mm = readWallMM_Filtered(); if (mm > 0 && n < CAP) vals[n++] = mm;
    delay(40);
  }
  if (n == 0){ wallBaselineMM = -1; return; }
  for (int i=0;i<n-1;i++) for (int j=i+1;j<n;j++) if (vals[j]<vals[i]) { int t=vals[i]; vals[i]=vals[j]; vals[j]=t; }
  wallBaselineMM = vals[n/2];
}

// ---- Gate2 helpers ----
void setGate2State(bool open) {
  gate2Open = open;
  g.gate2_open = open;
  setServoAngle(SERVO_REMOTE_CH, open ? SERVO_REMOTE_OPEN_DEG : SERVO_REMOTE_CLOSE_DEG);
}

// ===== Blynk handlers (single pin) =====
BLYNK_WRITE(VPIN_GATE2) {
  int v = param.asInt();          // 0 or 1 from Switch
  setGate2State(v == 1);
}
BLYNK_CONNECTED() {
  Blynk.syncVirtual(VPIN_GATE2);  // align with app state on connect
}

// ---- Buzzer (non-blocking) ----
void toneBuzzer(uint8_t beeps, uint16_t on_ms) {
  static unsigned long last = 0; static uint8_t count = 0; static bool active = false;
  if (!active) { active = true; count = beeps * 2; last = millis(); digitalWrite(PIN_BUZZER, HIGH); return; }
  if (count == 0) { digitalWrite(PIN_BUZZER, LOW); active = false; return; }
  if (millis() - last >= on_ms) { last = millis(); int v = digitalRead(PIN_BUZZER); digitalWrite(PIN_BUZZER, !v); count--; }
}
void noToneBuzzer(){ digitalWrite(PIN_BUZZER, LOW); }

// ---- Firebase: minimal + NEW discharge keys ----
void pushToFirebaseMinimal(const SystemState& s) {
  if (!Firebase.ready()) return;

  Firebase.RTDB.setInt(&fbdo,    (FB_BASE + "/gates/gate1_deg").c_str(),   s.gate1_deg);
  Firebase.RTDB.setString(&fbdo, (FB_BASE + "/gates/gate2_state").c_str(), s.gate2_open ? "OPEN" : "CLOSED");
  Firebase.RTDB.setInt(&fbdo,    (FB_BASE + "/water/level_pct").c_str(),   s.level_pct);
  Firebase.RTDB.setString(&fbdo, (FB_BASE + "/status/crack_risk").c_str(), s.crackRisk ? "YES" : "NO");

  // -------- NEW --------
  Firebase.RTDB.setInt(&fbdo,    (FB_BASE + "/water/gate_deg_0_100").c_str(), s.gate_deg_0_100);
  Firebase.RTDB.setFloat(&fbdo,  (FB_BASE + "/water/discharge_m3s").c_str(), s.discharge_m3s);
}

// -------------------- SETUP --------------------
void setup() {
  Serial.begin(115200);
  delay(100);

  initLCD();
  if (lcd_ok) {
    lcd.clear();
    lcdPrintCentered(0, "Dam System Start");
    lcdPrintCentered(1, "ESP32 + PCA9685");
    lcdPrintCentered(2, "SR04M-2 + HC-SR04");
  }

  pinMode(PIN_LED_RED, OUTPUT);
  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_LED_RED, LOW);
  digitalWrite(PIN_LED_GREEN, LOW);
  digitalWrite(PIN_BUZZER, LOW);

  pinMode(TRIG_PIN1, OUTPUT);
  pinMode(ECHO_PIN1, INPUT);
  pinMode(TRIG_PIN2, OUTPUT);
  pinMode(ECHO_PIN2, INPUT);

  Wire.begin(21, 22);
  pwm.begin();
  pwm.setPWMFreq(50);

  // -------- NEW --------
  buildDischargeTable();
  // ---------------------

  if (lcd_ok) lcdPrintCentered(3, "Calibrating...");
  wallBaselineCalibrate();

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  Blynk.config(BLYNK_AUTH_TOKEN);
  Blynk.connect(10000);

  config.api_key      = FB_APIKEY;
  config.database_url = FB_URL;
  auth.user.email     = FB_EMAIL;
  auth.user.password  = FB_PASS;
  Firebase.begin(&config, &auth);
  Firebase.reconnectWiFi(true);

  setGate2State(false);
  Firebase.RTDB.setString(&fbdo, (FB_BASE + "/meta/boot").c_str(), "OK");

  timers.setInterval(3000, []() {
    if (WiFi.status() != WL_CONNECTED) {
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASS);
      return;
    }
    if (!Blynk.connected()) {
      Blynk.connect(1000);
    }
  });

  // Alternating WATER/WALL ping loop
  timers.setInterval(200, []() {
    if (millis() < nextPingAt || pingBusy) return;
    pingBusy = true;

    if (pingPhase == 0) {
      // ===== WATER =====
      int dist_mm = readDistanceMM_SR04M2(sonar, WATER_PING_MEDIAN);
      g.water_mm = dist_mm;

      int level_pct = -1;
      if (dist_mm > 0) {
        long level_mm = (long)TANK_DEPTH_MM - (long)dist_mm;
        if (level_mm < 0) level_mm = 0;
        if (level_mm > TANK_DEPTH_MM) level_mm = TANK_DEPTH_MM;
        level_pct = (int)((level_mm * 100L) / TANK_DEPTH_MM);
      }
      g.level_pct = level_pct;

      // LEDs + buzzer
      if (level_pct >= 0) {
        if (level_pct >= LEVEL_HIGH_THRESH) {
          digitalWrite(PIN_LED_RED, HIGH);
          digitalWrite(PIN_LED_GREEN, LOW);
          toneBuzzer(2, 120);
        } else if (level_pct >= LEVEL_OK_THRESH) {
          digitalWrite(PIN_LED_RED, LOW);
          digitalWrite(PIN_LED_GREEN, HIGH);
          noToneBuzzer();
        } else {
          digitalWrite(PIN_LED_RED, LOW);
          digitalWrite(PIN_LED_GREEN, LOW);
          noToneBuzzer();
        }
      } else {
        static unsigned long t0 = millis();
        if ((millis() - t0) % 800 < 400) digitalWrite(PIN_LED_RED, HIGH);
        else                              digitalWrite(PIN_LED_RED, LOW);
        digitalWrite(PIN_LED_GREEN, LOW);
        noToneBuzzer();
      }

      // Gate1 auto by level
      if (CONTROL_SERVO_BY_LEVEL && level_pct >= 0) {
        g.gate1_deg = (int)((float)level_pct * 1.8f);   // 0..180
        setServoAngle(SERVO_LEVEL_CH, g.gate1_deg);
      }

      // -------- NEW: Discharge based on Gate1 0..100 degree --------
      int deg0_100 = g.gate1_deg;
      if (deg0_100 < 0) deg0_100 = 0;
      if (deg0_100 > 100) deg0_100 = 100;
      g.gate_deg_0_100 = deg0_100;
      g.discharge_m3s = getDischargeForDeg(deg0_100);
      // ------------------------------------------------------------

      // Status text
      if (level_pct < 0)                        g.status = "No Reading";
      else if (level_pct >= LEVEL_HIGH_THRESH)  g.status = "HIGH (ALERT)";
      else if (level_pct >= LEVEL_OK_THRESH)    g.status = "OK";
      else                                      g.status = "LOW";

      nextPingAt = millis() + 50;
      pingPhase = 1;

    } else {
      // ===== WALL =====
      int wallMM = readWallMM_Filtered();
      g.wall_mm = wallMM;

      if (wallMM > 0 && wallBaselineMM > 0) {
        int deltaMM = abs(wallMM - wallBaselineMM);
        g.wall_delta = deltaMM;

        if (!wallAlert) {
          if (deltaMM >= DELTA_ALERT_MM) {
            overCount++; underCount = 0;
            if (overCount >= SUSTAIN_COUNT_FOR_ALERT) {
              wallAlert = true; overCount = 0;
              toneBuzzer(4, 150);
            }
          } else { overCount = 0; underCount++; }
        } else {
          if (deltaMM <= DELTA_CLEAR_MM) {
            underCount++; overCount = 0;
            if (underCount >= SUSTAIN_COUNT_FOR_CLEAR) {
              wallAlert = false; underCount = 0;
            }
          } else { underCount = 0; overCount++; }
        }
        g.crackRisk = wallAlert;
      }

      nextPingAt = millis() + 50;
      pingPhase = 0;
    }

    pingBusy = false;
  });

  // Firebase uploader (3s)
  timers.setInterval(3000, []() {
    if (WiFi.status() != WL_CONNECTED) return;
    if (!Blynk.connected()) return;
    pushToFirebaseMinimal(g);
  });

  // LCD refresh (300 ms)
  timers.setInterval(300, []() {
    if (!lcd_ok) return;

    lcd.setCursor(0, 0); lcd.print("Water Dist: ");
    if (g.water_mm > 0) { printPadded(lcd, g.water_mm, 4); lcd.print(" mm       "); }
    else                 { lcd.print("---- mm       "); }

    lcd.setCursor(0, 1); lcd.print("Level: ");
    if (g.level_pct >= 0) { printPadded(lcd, g.level_pct, 3); lcd.print("%           "); }
    else                  { lcd.print("--%           "); }

    lcd.setCursor(0, 2);
    if (g.crackRisk) { lcd.print("Status: CRACK RISK "); }
    else {
      lcd.print("Status: ");
      if      (g.status == "No Reading")  lcd.print("No Reading     ");
      else if (g.status == "HIGH (ALERT)")lcd.print("HIGH (ALERT)   ");
      else if (g.status == "OK")          lcd.print("OK             ");
      else                                lcd.print("LOW            ");
    }

    // -------- NEW: Discharge on line 4 --------
    lcd.setCursor(0, 3);
    lcd.print("Q:");
    lcd.print(g.discharge_m3s, 3);   // 3 decimals
    lcd.print("m3/s ");
    lcd.print("G:");
    printPadded(lcd, g.gate_deg_0_100, 3);
  });

  if (lcd_ok) {
    lcd.clear();
    lcdPrintCentered(0, "Dam System Ready");
    if (wallBaselineMM > 0) { lcd.setCursor(0,1); lcd.print("Wall Base: "); printPadded(lcd, wallBaselineMM, 4); lcd.print("mm"); }
    else { lcd.setCursor(0,1); lcd.print("Wall Base: ----"); }
    lcd.setCursor(0,2); lcd.print("Water: SR04M-2/JSN");
    lcd.setCursor(0,3); lcd.print("Gate2: CLOSED");
  }
}

// -------------------- LOOP --------------------
void loop() {
  Blynk.run();
  timers.run();
}
