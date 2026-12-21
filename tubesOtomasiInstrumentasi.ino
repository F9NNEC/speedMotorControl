#include <TFT_eSPI.h>
#include <SPI.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include <cmath>

TFT_eSPI tft = TFT_eSPI();
Preferences prefs;

const char* AP_SSID = "PID-Motor";
const char* AP_PASS = "pid12345";
const uint16_t UDP_PORT = 5000;

const bool KIRIM_RPM_OPTIK = true;

WiFiUDP udp;
IPAddress laptopIP;
uint16_t laptopPort = 0;
bool laptopKnown = false;

char rxBuf[64];
uint8_t rxLen = 0;

#define RPWM 25
#define LPWM 26
const int PWM_FREQ = 20000;
const int PWM_RES  = 8;

#define ENC1_A 32
#define ENC1_B 33
const float TICKS_PER_REV_1 = 220.0;
const float ENC1_SIGN = 1.0;

#define ENC2_OPT 27
const int   JUMLAH_CELAH_2  = 40;
const unsigned long MIN_PULSA_US   = 3000;
const unsigned long TIMEOUT_OPT_US = 500000UL;
const unsigned long FILTER_DIV = 2;

// Buffer timestamp
const int BUF_OPT = JUMLAH_CELAH_2 + 1;
volatile unsigned long tsBuf[BUF_OPT];
volatile int tsIdx = 0;
volatile int tsCount = 0;
volatile unsigned long waktuTerakhir2 = 0;
volatile unsigned long lastPeriod2 = 0;
volatile unsigned long pulsaTotal2 = 0;   // untuk debug

const float DEADZONE_PWM = 30.0;
const float DEADBAND_ERR = 2.0;

#define FORCE_CALIBRATION false
#define DEBUG_SERIAL false   // true = cetak ticks1 & pulsa2 ke Serial tiap 0.5 detik

volatile long ticks1 = 0;
long lastTicks1 = 0;
float rpmEnc1 = 0.0;
float rpmEnc2 = 0.0;

float setpointRPM = 100.0;
float Kp = 1.20;
float Ki = 1.50;
float Kd = 0.02;

float integral = 0.0;
float lastRpmPID = 0.0;
float dFilt = 0.0;
float pwmOut = 0.0;
bool isRunning = false;

bool needSave = false;
unsigned long lastEditTime = 0;

bool savedShown = false;
unsigned long savedTime = 0;

int activeParam = 0;
float stepVal = 1.0;

const int GX = 32, GY = 35, GW = 265, GH = 190;
const float MAX_RPM = 250.0;
int graphX = 0;
int lastSetY  = GY + (GH / 2);
int lastRpm1Y = GY + (GH / 2);
int lastRpm2Y = GY + (GH / 2);

unsigned long prevLoopTime = 0;
const unsigned long SAMPLE_MS = 50;
unsigned long lastReadout = 0;
const unsigned long READOUT_MS = 200;

void drawLayout();
void drawParamBoxes();
void drawStepBoxes();
void drawRunButton();
void updateReadout();
void updatePlot();
void checkTouchInput();

void IRAM_ATTR onEncoder1Pulse() {
  if (digitalRead(ENC1_B) == HIGH) ticks1++;
  else ticks1--;
}

void IRAM_ATTR onEncoder2Pulse() {
  unsigned long now = micros();
  unsigned long selisih = now - waktuTerakhir2;

  if (selisih > TIMEOUT_OPT_US) {
    tsCount = 0;
    lastPeriod2 = 0;
  } else {
    if (selisih < MIN_PULSA_US) return;                                  // noise cepat
    if (lastPeriod2 > 0 && selisih < (lastPeriod2 / FILTER_DIV)) return; // pulsa palsu
    lastPeriod2 = selisih;
  }

  tsBuf[tsIdx] = now;
  tsIdx = (tsIdx + 1) % BUF_OPT;
  if (tsCount < BUF_OPT) tsCount++;
  waktuTerakhir2 = now;
  pulsaTotal2++;
}

// RPM optik
float bacaRPMOptik() {
  noInterrupts();
  int cnt = tsCount;
  int idx = tsIdx;
  unsigned long newest = tsBuf[(idx - 1 + BUF_OPT) % BUF_OPT];
  unsigned long oldest = tsBuf[(idx - cnt + BUF_OPT) % BUF_OPT];
  interrupts();

  unsigned long now = micros();
  unsigned long umur = now - newest;
  if (cnt < 2 || umur > TIMEOUT_OPT_US) return 0.0;

  int periods = cnt - 1;
  unsigned long span = newest - oldest;
  if (span == 0) return 0.0;

  unsigned long avg = span / periods;
  if (umur > avg) span = now - oldest;

  float rpm = 60000000.0f * periods / ((float)span * JUMLAH_CELAH_2);

  return (rpmEnc1 < -3.0) ? -rpm : rpm;
}

void writeMotor(int pwm) {
  pwm = constrain(pwm, -255, 255);
  ledcWrite(RPWM, (pwm > 0) ? pwm : 0);
  ledcWrite(LPWM, (pwm < 0) ? -pwm : 0);
}

void loadSettings() {
  prefs.begin("pid-motor", true);
  setpointRPM = prefs.getFloat("sp", 100.0);
  Kp = prefs.getFloat("kp", 1.20);
  Ki = prefs.getFloat("ki", 1.50);
  Kd = prefs.getFloat("kd", 0.02);
  prefs.end();
}

void saveSettings() {
  prefs.begin("pid-motor", false);
  prefs.putFloat("sp", setpointRPM);
  prefs.putFloat("kp", Kp);
  prefs.putFloat("ki", Ki);
  prefs.putFloat("kd", Kd);
  prefs.end();

  tft.setTextSize(1);
  tft.setTextColor(TFT_GREEN, TFT_BLACK);
  tft.setCursor(435, 12);
  tft.print("SAVED");
  savedShown = true;
  savedTime = millis();
}

// KOMUNIKASI UDP
void sendLine(const char* fmt, ...) {
  if (!laptopKnown) return;

  char buf[128];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);

  udp.beginPacket(laptopIP, laptopPort);
  udp.write((const uint8_t*)buf, strlen(buf));
  udp.endPacket();
}

void sendParams() {
  sendLine("P,%.1f,%.3f,%.3f,%.4f\n", setpointRPM, Kp, Ki, Kd);
}

void sendStatus() {
  sendLine("S,%d\n", isRunning ? 1 : 0);
}

void sendTelemetry() {
  unsigned long t = millis();
  sendLine("D,%lu,%.1f,%.1f,%d\n", t, setpointRPM, rpmEnc1, (int)pwmOut);
  if (KIRIM_RPM_OPTIK) {
    sendLine("O,%lu,%.1f\n", t, rpmEnc2);   // O,ms,RPM_optik
  }
}

bool parseFloatStrict(const char* s, float &out) {
  char* end = nullptr;
  out = strtof(s, &end);
  return (end != s) && (*end == '\0') && std::isfinite(out);
}

void resetPID() {
  integral = 0.0f;
  dFilt = 0.0f;
  lastRpmPID = rpmEnc1;
}

void handleCommand(char* line) {
  float value = 0.0f;
  bool hasValue = false;

  char* comma = strchr(line, ',');
  if (comma) {
    *comma = '\0';
    hasValue = parseFloatStrict(comma + 1, value);
    if (!hasValue) {
      sendLine("# ERR nilai bukan angka\n");
      return;
    }
  }

  bool changed = false;

  if      (!strcmp(line, "SP") && hasValue) { setpointRPM = constrain(value, -MAX_RPM, MAX_RPM); changed = true; }
  else if (!strcmp(line, "KP") && hasValue) { Kp = max(0.0f, value); changed = true; }
  else if (!strcmp(line, "KI") && hasValue) { Ki = max(0.0f, value); changed = true; }
  else if (!strcmp(line, "KD") && hasValue) { Kd = max(0.0f, value); changed = true; }
  else if (!strcmp(line, "RUN") && !hasValue) {
    resetPID();
    isRunning = true;
    drawRunButton();
    sendStatus();
  }
  else if (!strcmp(line, "STOP") && !hasValue) {
    isRunning = false;
    resetPID();
    pwmOut = 0.0f;
    writeMotor(0);
    drawRunButton();
    sendStatus();
  }
  else if (!strcmp(line, "GET") && !hasValue) {
    sendParams();
    sendStatus();
  }
  else if (!strcmp(line, "SAVE") && !hasValue) {
    saveSettings();
    needSave = false;
    sendParams();
    sendStatus();
  }
  else {
    sendLine("# ERR perintah tidak dikenal\n");
    return;
  }

  if (changed) {
    drawParamBoxes();
    needSave = true;
    lastEditTime = millis();
    tft.fillRect(430, 8, 45, 15, TFT_BLACK);
    savedShown = false;
    sendParams();
  }
}

void handleUDP() {
  int packetSize = udp.parsePacket();
  if (packetSize <= 0) return;

  IPAddress senderIP = udp.remoteIP();
  uint16_t senderPort = udp.remotePort();

  bool newLaptop = !laptopKnown || senderIP != laptopIP || senderPort != laptopPort;
  laptopIP = senderIP;
  laptopPort = senderPort;
  laptopKnown = true;

  if (newLaptop) {
    Serial.print("# Laptop terdeteksi: ");
    Serial.print(laptopIP);
    Serial.print(":");
    Serial.println(laptopPort);
    sendParams();
    sendStatus();
  }

  while (udp.available()) {
    char c = (char)udp.read();

    if (c == '\r') continue;

    if (c == '\n') {
      rxBuf[rxLen] = '\0';
      if (rxLen > 0) handleCommand(rxBuf);
      rxLen = 0;
    } else if (rxLen < sizeof(rxBuf) - 1) {
      rxBuf[rxLen++] = c;
    } else {
      rxLen = 0;  // buang perintah yang terlalu panjang
    }
  }
}

// KALIBRASI TOUCH (DISIMPAN)
bool loadTouchCalibration(uint16_t *calData) {
  prefs.begin("pid-motor", true);
  size_t n = prefs.getBytes("cal", calData, 5 * sizeof(uint16_t));
  prefs.end();
  return (n == 5 * sizeof(uint16_t));
}

void saveTouchCalibration(uint16_t *calData) {
  prefs.begin("pid-motor", false);
  prefs.putBytes("cal", calData, 5 * sizeof(uint16_t));
  prefs.end();
}

void setupTouch() {
  uint16_t calData[5];

  if (!FORCE_CALIBRATION && loadTouchCalibration(calData)) {
    tft.setTouch(calData);
    return;
  }

  tft.fillScreen(TFT_BLACK);
  tft.setCursor(20, 110);
  tft.setTextSize(2);
  tft.setTextColor(TFT_YELLOW, TFT_BLACK);
  tft.println("Sentuh panah di 4 sudut...");
  tft.calibrateTouch(calData, TFT_MAGENTA, TFT_BLACK, 15);
  tft.setTouch(calData);
  saveTouchCalibration(calData);
}

void setup() {
  Serial.begin(115200);

  WiFi.mode(WIFI_AP);
  bool apStarted = WiFi.softAP(AP_SSID, AP_PASS);
  if (apStarted) {
    udp.begin(UDP_PORT);
    Serial.print("# AP aktif: ");
    Serial.print(AP_SSID);
    Serial.print("  IP: ");
    Serial.print(WiFi.softAPIP());
    Serial.print("  UDP port: ");
    Serial.println(UDP_PORT);
  } else {
    Serial.println("# ERROR: hotspot Wi-Fi gagal dibuat");
  }

  loadSettings();

  ledcAttach(RPWM, PWM_FREQ, PWM_RES);
  ledcAttach(LPWM, PWM_FREQ, PWM_RES);
  writeMotor(0);

  pinMode(ENC1_A, INPUT_PULLUP);
  pinMode(ENC1_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC1_A), onEncoder1Pulse, RISING);

  pinMode(ENC2_OPT, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC2_OPT), onEncoder2Pulse, RISING);

  tft.init();
  tft.setRotation(1);
  setupTouch();

  drawLayout();
  drawParamBoxes();
  drawStepBoxes();
  drawRunButton();

  prevLoopTime = millis();
  lastReadout = millis();
}

void loop() {
  handleUDP();
  checkTouchInput();

  unsigned long now = millis();

  if (needSave && (now - lastEditTime > 1000)) {
    saveSettings();
    needSave = false;
  }

  if (savedShown && (now - savedTime > 1500)) {
    tft.fillRect(430, 8, 45, 15, TFT_BLACK);
    savedShown = false;
  }

#if DEBUG_SERIAL
  static unsigned long lastDbg = 0;
  if (now - lastDbg > 500) {
    lastDbg = now;
    Serial.print("ticks1=");  Serial.print(ticks1);
    Serial.print("  pulsa2="); Serial.println(pulsaTotal2);
  }
#endif

  if (now - prevLoopTime >= SAMPLE_MS) {
    float dt = (now - prevLoopTime) / 1000.0;
    prevLoopTime = now;

    noInterrupts();
    long curTicks1 = ticks1;
    interrupts();

    long diff1 = curTicks1 - lastTicks1;
    lastTicks1 = curTicks1;
    float rawRPM1 = ENC1_SIGN * (((float)diff1 / TICKS_PER_REV_1) / dt * 60.0);
    rpmEnc1 = 0.5 * rpmEnc1 + 0.5 * rawRPM1;

    float rawRPM2 = bacaRPMOptik();
    rpmEnc2 = 0.6 * rpmEnc2 + 0.4 * rawRPM2;

    if (isRunning) {
      float error = setpointRPM - rpmEnc1;

      float dRaw = -(rpmEnc1 - lastRpmPID) / dt;
      lastRpmPID = rpmEnc1;
      dFilt = 0.7 * dFilt + 0.3 * dRaw;

      float iLimit = (Ki > 0.0001) ? (255.0 / Ki) : 0.0;
      float iNew = constrain(integral + error * dt, -iLimit, iLimit);

      float out = (Kp * error) + (Ki * iNew) + (Kd * dFilt);

      if (out < 255.0 && out > -255.0) integral = iNew;

      if (DEADZONE_PWM > 0 && fabs(error) > DEADBAND_ERR) {
        out += (out >= 0) ? DEADZONE_PWM : -DEADZONE_PWM;
      }

      pwmOut = constrain(out, -255.0, 255.0);

      static unsigned long runawayStart = 0;
      bool salahArah = (pwmOut >= 255 && rpmEnc1 < -20) || (pwmOut <= -255 && rpmEnc1 > 20);
      if (salahArah) {
        if (runawayStart == 0) runawayStart = now;
        if (now - runawayStart > 2000) {
          isRunning = false;
          drawRunButton();
          sendStatus();
          runawayStart = 0;
        }
      } else {
        runawayStart = 0;
      }
      writeMotor((int)pwmOut);
    } else {
      integral = 0;
      dFilt = 0;
      lastRpmPID = rpmEnc1;
      pwmOut = 0;
      writeMotor(0);
    }

    updatePlot();
    sendTelemetry();

    if (now - lastReadout >= READOUT_MS) {
      lastReadout = now;
      updateReadout();
    }
  }
}

void updatePlot() {
  int x = GX + 1 + graphX;
  int clearWidth = min(8, (GX + GW - 1) - x);
  if (clearWidth > 0) tft.fillRect(x, GY + 1, clearWidth, GH - 2, TFT_BLACK);

  int midY = GY + (GH / 2);
  tft.drawPixel(x, midY, TFT_DARKGREY);

  int setY  = midY - (int)((constrain(setpointRPM, -MAX_RPM, MAX_RPM) / MAX_RPM) * ((GH / 2) - 4));
  int rpm1Y = midY - (int)((constrain(rpmEnc1, -MAX_RPM, MAX_RPM) / MAX_RPM) * ((GH / 2) - 4));
  int rpm2Y = midY - (int)((constrain(rpmEnc2, -MAX_RPM, MAX_RPM) / MAX_RPM) * ((GH / 2) - 4));

  if (graphX > 0) {
    tft.drawLine(x - 2, lastSetY,  x, setY,  TFT_YELLOW);
    tft.drawLine(x - 2, lastRpm1Y, x, rpm1Y, TFT_GREEN);
    tft.drawLine(x - 2, lastRpm2Y, x, rpm2Y, TFT_MAGENTA);
  }

  lastSetY = setY;
  lastRpm1Y = rpm1Y;
  lastRpm2Y = rpm2Y;
  graphX = (graphX + 2 >= GW - 3) ? 0 : graphX + 2;
}

void drawLayout() {
  tft.fillScreen(TFT_BLACK);
  tft.setTextSize(2);
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.setCursor(10, 8);
  tft.print("DUAL ENCODER PID");

  tft.setTextSize(1);
  tft.setTextColor(TFT_YELLOW, TFT_BLACK);
  tft.setCursor(215, 4);  tft.print("-- SETPOINT");
  tft.setTextColor(TFT_GREEN, TFT_BLACK);
  tft.setCursor(215, 14); tft.print("-- ENC1 (BLKG)");
  tft.setTextColor(TFT_MAGENTA, TFT_BLACK);
  tft.setCursor(215, 24); tft.print("-- ENC2 (OPTK)");

  tft.drawRect(GX, GY, GW, GH, TFT_WHITE);
  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  tft.setCursor(2, GY); tft.print("+250");
  tft.setCursor(14, GY + (GH / 2) - 4); tft.print("0");
  tft.setCursor(2, GY + GH - 8); tft.print("-250");

  tft.drawRect(10, 235, 180, 75, TFT_DARKGREY);
  tft.setTextColor(TFT_GREEN, TFT_BLACK);
  tft.setCursor(14, 244); tft.print("ENC1 (BLKG):");
  tft.setTextColor(TFT_MAGENTA, TFT_BLACK);
  tft.setCursor(14, 268); tft.print("ENC2 (OPTK):");
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.setCursor(14, 291); tft.print("PWM OUTPUT :");

  tft.setTextSize(2);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setCursor(310, 8);
  tft.print("PARAMETER");

  tft.fillRoundRect(310, 255, 78, 55, 6, TFT_MAROON);
  tft.drawRoundRect(310, 255, 78, 55, 6, TFT_WHITE);
  tft.setTextSize(3);
  tft.setTextColor(TFT_WHITE);
  tft.setCursor(340, 270); tft.print("-");

  tft.fillRoundRect(395, 255, 78, 55, 6, TFT_DARKGREEN);
  tft.drawRoundRect(395, 255, 78, 55, 6, TFT_WHITE);
  tft.setCursor(425, 270); tft.print("+");
}

void drawParamBoxes() {
  const char* names[4] = {"SP", "Kp", "Ki", "Kd"};
  float vals[4] = {setpointRPM, Kp, Ki, Kd};

  for (int i = 0; i < 4; i++) {
    int y = 35 + (i * 42);
    uint16_t bg = (activeParam == i) ? TFT_BLUE : TFT_BLACK;
    uint16_t bd = (activeParam == i) ? TFT_CYAN : TFT_DARKGREY;

    tft.fillRoundRect(310, y, 163, 36, 5, bg);
    tft.drawRoundRect(310, y, 163, 36, 5, bd);

    tft.setTextSize(2);
    tft.setTextColor(TFT_WHITE, bg);
    tft.setCursor(318, y + 10);
    tft.print(names[i]); tft.print(":");

    tft.setTextColor(TFT_YELLOW, bg);
    tft.setCursor(365, y + 10);
    if (i == 0) tft.print(vals[i], 0);
    else tft.print(vals[i], 2);
  }
}

void drawStepBoxes() {
  float steps[3] = {0.05, 0.5, 10.0};
  const char* txt[3] = {"0.05", "0.5", "10"};

  for (int i = 0; i < 3; i++) {
    int x = 310 + (i * 56);
    bool sel = (fabs(stepVal - steps[i]) < 0.001);
    uint16_t bg = sel ? TFT_ORANGE : TFT_DARKGREY;
    uint16_t fg = sel ? TFT_BLACK : TFT_WHITE;

    tft.fillRoundRect(x, 210, 51, 35, 4, bg);
    tft.setTextSize(1);
    tft.setTextColor(fg, bg);
    tft.setCursor(x + 12, 223);
    tft.print(txt[i]);
  }
}

void drawRunButton() {
  uint16_t bg = isRunning ? TFT_RED : TFT_DARKGREEN;
  tft.fillRoundRect(198, 235, 99, 75, 8, bg);
  tft.drawRoundRect(198, 235, 99, 75, 8, TFT_WHITE);
  tft.setTextSize(2);
  tft.setTextColor(TFT_WHITE, bg);
  tft.setCursor(isRunning ? 224 : 218, 265);
  tft.print(isRunning ? "STOP" : "START");
}

void updateReadout() {
  tft.setTextSize(2);

  tft.fillRect(110, 239, 76, 20, TFT_BLACK);
  tft.setTextColor(TFT_GREEN, TFT_BLACK);
  tft.setCursor(112, 240);
  tft.print(rpmEnc1, 1);

  tft.fillRect(110, 263, 76, 20, TFT_BLACK);
  tft.setTextColor(TFT_MAGENTA, TFT_BLACK);
  tft.setCursor(112, 264);
  tft.print(rpmEnc2, 1);

  tft.setTextSize(1);
  tft.fillRect(110, 289, 76, 15, TFT_BLACK);
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.setCursor(112, 291);
  tft.print((int)pwmOut); tft.print(" / 255");
}

void checkTouchInput() {
  uint16_t tx = 0, ty = 0;
  static unsigned long lastTouch = 0;

  if (tft.getTouch(&tx, &ty)) {
    if (millis() - lastTouch < 180) return;
    lastTouch = millis();

    // Tombol START / STOP
    if (tx >= 198 && tx <= 297 && ty >= 235 && ty <= 310) {
      isRunning = !isRunning;
      resetPID();
      if (!isRunning) {
        pwmOut = 0.0f;
        writeMotor(0);
      }
      drawRunButton();
      sendStatus();
      return;
    }

    if (tx >= 310 && tx <= 475) {
      // Pilih parameter
      for (int i = 0; i < 4; i++) {
        int yTop = 35 + (i * 42);
        if (ty >= yTop && ty <= yTop + 36) {
          activeParam = i;
          drawParamBoxes();
          return;
        }
      }

      // Pilih step
      if (ty >= 210 && ty <= 245) {
        if (tx < 365) stepVal = 0.05;
        else if (tx < 420) stepVal = 0.5;
        else stepVal = 10.0;
        drawStepBoxes();
        return;
      }

      // Tombol - dan +
      if (ty >= 255 && ty <= 310) {
        float d = (tx < 392) ? -stepVal : stepVal;
        if (activeParam == 0) setpointRPM = constrain(setpointRPM + d, -MAX_RPM, MAX_RPM);
        else if (activeParam == 1) Kp = max(0.0f, Kp + d);
        else if (activeParam == 2) Ki = max(0.0f, Ki + d);
        else if (activeParam == 3) Kd = max(0.0f, Kd + d);
        drawParamBoxes();
        needSave = true;
        lastEditTime = millis();
        tft.fillRect(430, 8, 45, 15, TFT_BLACK);
        savedShown = false;
        sendParams();
        return;
      }
    }
  }
}