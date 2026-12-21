#include <TFT_eSPI.h>
#include <SPI.h>
#include <Preferences.h>

TFT_eSPI tft = TFT_eSPI();
Preferences prefs;

#define RPWM 25
#define LPWM 26
const int PWM_FREQ = 20000;
const int PWM_RES  = 8;

#define ENC1_A 32
#define ENC1_B 33
const float TICKS_PER_REV_1 = 374.0;
const float ENC1_SIGN = 1.0;   // -1.0

#define ENC2_OPT 27
const int JUMLAH_CELAH_2 = 20;
const unsigned long MIN_PULSA_US = 3000;   // filter noise (maks ~1000 RPM)

const float DEADZONE_PWM = 30.0;
const float DEADBAND_ERR = 2.0;

// true
#define FORCE_CALIBRATION false

//VARIABEL ENCODER
volatile long ticks1 = 0;
long lastTicks1 = 0;
float rpmEnc1 = 0.0;

volatile unsigned long waktuTerakhir2 = 0;
volatile unsigned long periode2 = 0;
float rpmEnc2 = 0.0;

//PID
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
  unsigned long sekarang = micros();
  unsigned long selisih = sekarang - waktuTerakhir2;
  if (selisih < MIN_PULSA_US) return;
  periode2 = selisih;
  waktuTerakhir2 = sekarang;
}

float bacaRPMOptik() {
  noInterrupts();
  unsigned long p = periode2;
  unsigned long umur = micros() - waktuTerakhir2;
  interrupts();

  if (p == 0 || umur > 500000UL) return 0.0;
  unsigned long pakai = (umur > p) ? umur : p;
  float rpm = 60000000.0f / ((float)pakai * JUMLAH_CELAH_2);

  return (rpmEnc1 >= 0) ? rpm : -rpm;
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

// ===================== KALIBRASI TOUCH (DISIMPAN) =====================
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
    rpmEnc2 = 0.75 * rpmEnc2 + 0.25 * rawRPM2;

    if (isRunning) {
      float error = setpointRPM - rpmEnc1;

      // Derivative on measurement (tidak kena kick saat SP diubah) + filter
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

// ===================== TOUCH =====================
void checkTouchInput() {
  uint16_t tx = 0, ty = 0;
  static unsigned long lastTouch = 0;

  if (tft.getTouch(&tx, &ty)) {
    if (millis() - lastTouch < 180) return;
    lastTouch = millis();

    // Tombol START / STOP
    if (tx >= 198 && tx <= 297 && ty >= 235 && ty <= 310) {
      isRunning = !isRunning;
      drawRunButton();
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
        return;
      }
    }
  }
}