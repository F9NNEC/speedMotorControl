#include <TFT_eSPI.h>
#include <SPI.h>
#include <Preferences.h>

TFT_eSPI tft = TFT_eSPI();
Preferences prefs;

#define RPWM 25
#define LPWM 26
#define ENC_A 32
#define ENC_B 33

const float TICKS_PER_REV = 374.0;

volatile long encoderTicks = 0;
long lastTicks = 0;
float measuredRPM = 0.0;

float setpointRPM = 100.0;
float Kp = 1.20;
float Ki = 1.50;
float Kd = 0.02;

float integral = 0.0;
float lastError = 0.0;
float pwmOut = 0.0;
bool isRunning = false;

bool needSave = false;
unsigned long lastEditTime = 0;

int activeParam = 0;
float stepVal = 1.0;

const int GX = 32, GY = 35, GW = 265, GH = 190;
const float MAX_RPM = 250.0;
int graphX = 0;
int lastSetY = GY + (GH / 2);
int lastRpmY = GY + (GH / 2);

unsigned long prevLoopTime = 0;
const unsigned long SAMPLE_MS = 50;

void IRAM_ATTR onEncoderPulse() {
  if (digitalRead(ENC_B) == HIGH) encoderTicks++;
  else encoderTicks--;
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
}

void runTouchCalibration() {
  uint16_t calData[5];
  tft.fillScreen(TFT_BLACK);
  tft.setCursor(20, 110);
  tft.setTextSize(2);
  tft.setTextColor(TFT_YELLOW, TFT_BLACK);
  tft.println("Sentuh panah di 4 sudut...");
  tft.calibrateTouch(calData, TFT_MAGENTA, TFT_BLACK, 15);
  tft.setTouch(calData);
}

void setup() {
  Serial.begin(115200);

  loadSettings();

  ledcAttach(RPWM, 1000, 8);
  ledcAttach(LPWM, 1000, 8);
  writeMotor(0);

  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_A), onEncoderPulse, RISING);

  tft.init();
  tft.setRotation(1);
  runTouchCalibration();

  drawLayout();
  drawParamBoxes();
  drawStepBoxes();
  drawRunButton();
}

void loop() {
  checkTouchInput();

  if (needSave && (millis() - lastEditTime > 1000)) {
    saveSettings();
    needSave = false;
  }

  unsigned long now = millis();
  if (now - prevLoopTime >= SAMPLE_MS) {
    float dt = (now - prevLoopTime) / 1000.0;
    prevLoopTime = now;

    noInterrupts();
    long ticks = encoderTicks;
    interrupts();

    long diff = ticks - lastTicks;
    lastTicks = ticks;

    float rawRPM = ((float)diff / TICKS_PER_REV) / dt * 60.0;
    measuredRPM = 0.65 * measuredRPM + 0.35 * rawRPM;

    if (isRunning) {
      float error = setpointRPM - measuredRPM;
      integral = constrain(integral + (error * dt), -200.0, 200.0);
      float derivative = (error - lastError) / dt;
      lastError = error;

      pwmOut = constrain((Kp * error) + (Ki * integral) + (Kd * derivative), -255.0, 255.0);
      writeMotor((int)pwmOut);
    } else {
      integral = 0;
      lastError = 0;
      pwmOut = 0;
      writeMotor(0);
    }

    updateReadout();
    updatePlot();
  }
}

void updatePlot() {
  int x = GX + 1 + graphX;
  int clearWidth = min(8, (GX + GW - 1) - x);
  if (clearWidth > 0) tft.fillRect(x, GY + 1, clearWidth, GH - 2, TFT_BLACK);

  int midY = GY + (GH / 2);
  tft.drawPixel(x, midY, TFT_DARKGREY);

  int setY = midY - (int)((constrain(setpointRPM, -MAX_RPM, MAX_RPM) / MAX_RPM) * ((GH / 2) - 4));
  int rpmY = midY - (int)((constrain(measuredRPM, -MAX_RPM, MAX_RPM) / MAX_RPM) * ((GH / 2) - 4));

  if (graphX > 0) {
    tft.drawLine(x - 2, lastSetY, x, setY, TFT_YELLOW);
    tft.drawLine(x - 2, lastRpmY, x, rpmY, TFT_GREEN);
  }

  lastSetY = setY;
  lastRpmY = rpmY;
  graphX = (graphX + 2 >= GW - 3) ? 0 : graphX + 2;
}

void drawLayout() {
  tft.fillScreen(TFT_BLACK);
  tft.setTextSize(2);
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.setCursor(10, 8);
  tft.print("PID SPEED CONTROL");

  tft.setTextSize(1);
  tft.setTextColor(TFT_YELLOW, TFT_BLACK);
  tft.setCursor(215, 8);
  tft.print("-- SETPOINT");
  tft.setTextColor(TFT_GREEN, TFT_BLACK);
  tft.setCursor(215, 20);
  tft.print("-- ACTUAL");

  tft.drawRect(GX, GY, GW, GH, TFT_WHITE);
  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  tft.setCursor(2, GY); tft.print("+250");
  tft.setCursor(14, GY + (GH / 2) - 4); tft.print("0");
  tft.setCursor(2, GY + GH - 8); tft.print("-250");

  tft.drawRect(10, 235, 180, 75, TFT_DARKGREY);
  tft.setCursor(18, 242); tft.print("ACTUAL RPM :");
  tft.setCursor(18, 278); tft.print("PWM OUTPUT :");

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
    bool sel = (abs(stepVal - steps[i]) < 0.001);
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
  tft.fillRect(18, 254, 165, 20, TFT_BLACK);
  tft.setTextSize(2);
  tft.setTextColor(TFT_GREEN, TFT_BLACK);
  tft.setCursor(18, 254);
  tft.print(measuredRPM, 1);

  tft.fillRect(18, 290, 165, 15, TFT_BLACK);
  tft.setTextSize(1);
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.setCursor(18, 290);
  tft.print((int)pwmOut); tft.print(" / 255");
}

void checkTouchInput() {
  uint16_t tx = 0, ty = 0;
  static unsigned long lastTouch = 0;

  if (tft.getTouch(&tx, &ty)) {
    if (millis() - lastTouch < 180) return;
    lastTouch = millis();

    if (tx >= 198 && tx <= 297 && ty >= 235 && ty <= 310) {
      isRunning = !isRunning;
      drawRunButton();
      return;
    }

    if (tx >= 310 && tx <= 475) {
      for (int i = 0; i < 4; i++) {
        int yTop = 35 + (i * 42);
        if (ty >= yTop && ty <= yTop + 36) {
          activeParam = i;
          drawParamBoxes();
          return;
        }
      }

      if (ty >= 210 && ty <= 245) {
        if (tx < 365) stepVal = 0.05;
        else if (tx < 420) stepVal = 0.5;
        else stepVal = 10.0;
        drawStepBoxes();
        return;
      }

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
        return;
      }
    }
  }
}
