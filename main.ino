// Gesture-controlled mouse (gyro cursor)
// Board: ESP32 Dev Module   IMU: LSM6DSOX (SDA=21, SCL=22)
// Flex: 36 = left click, 39 = right click, 34 = thumb on/off
// Libraries: Arduino_LSM6DSOX, ESP32 BLE Mouse (T-vK)

#include <Wire.h>
#include <Arduino_LSM6DSOX.h>
#include <BleMouse.h>

BleMouse bleMouse("Gesture Mouse");

// ---------- Pins ----------
const int PIN_SDA     = 21;
const int PIN_SCL     = 22;
const int PIN_POINTER = 36;   // ADC1 only: ADC2 can't be read while Bluetooth is on
const int PIN_MIDDLE  = 39;
const int PIN_THUMB   = 34;

// ---------- Flex ----------
const bool USE_FLEX         = false;  // false = gyro cursor only, no clicks
const bool USE_THUMB_TOGGLE = false;  // false = always on
const int  BENT_THRESHOLD   = 2000;   // 12-bit ADC (0..4095)
const bool BENT_IS_HIGHER   = false;  // flex on top, 10k to GND: voltage drops when bent
const bool PLOT_FLEX        = false;  // true = Serial Plotter shows flex values

// ---------- Gyro ----------
const float SENS_X   = 18.0;   // cursor px per (rad/s) per loop
const float SENS_Y   = 18.0;
const float DEADZONE = 0.03;   // rad/s
const float SMOOTH   = 0.5;    // 0 = none, 0.9 = very smooth
const bool  INVERT_X = false;
const bool  INVERT_Y = false;
const int   LOOP_MS  = 10;

// Gyro axis per cursor direction: 0 = X, 1 = Y, 2 = Z
const int AXIS_FOR_CURSOR_X = 0;
const int AXIS_FOR_CURSOR_Y = 1;

// ---------- Pointer acceleration ----------
// gain = (speed / ACCEL_REF)^(ACCEL_EXP - 1); ACCEL_EXP = 1 turns it off
const float ACCEL_EXP = 1.5;
const float ACCEL_REF = 1.0;   // rad/s where gain = 1
const float GAIN_MIN  = 0.2;
const float GAIN_MAX  = 3.0;

// ---------- State ----------
float bias[3] = {0, 0, 0};
float fx = 0, fy = 0;
float moveAccX = 0, moveAccY = 0;
bool  systemOn = false;
bool  lastThumb = false;
unsigned long lastToggle = 0;
unsigned long lastPrint = 0;

// Library returns deg/s; settings above are in rad/s
void readGyro(float gyro[3]) {
  IMU.readGyroscope(gyro[0], gyro[1], gyro[2]);
  for (int i = 0; i < 3; i++) gyro[i] *= DEG_TO_RAD;
}

float pointerGain(float vx, float vy) {
  float speed = sqrt(vx * vx + vy * vy);
  if (speed < 1e-4) return 0;
  float gain = pow(speed / ACCEL_REF, ACCEL_EXP - 1.0);
  return constrain(gain, GAIN_MIN, GAIN_MAX);
}

bool isBent(int pin) {
  if (!USE_FLEX) return false;
  int v = analogRead(pin);
  return BENT_IS_HIGHER ? (v > BENT_THRESHOLD) : (v < BENT_THRESHOLD);
}

float applyDeadzone(float v) {
  if (fabs(v) < DEADZONE) return 0;
  return (v > 0) ? v - DEADZONE : v + DEADZONE;
}

// Keep the sensor still for ~2 s at power-up
void calibrateGyro() {
  Serial.println("Calibrating gyro — keep hand still...");
  const int N = 300;
  float sum[3] = {0, 0, 0};
  float g[3];
  for (int i = 0; i < N; i++) {
    readGyro(g);
    if (i % 30 == 0) Serial.print(".");   // no dots = I2C hang
    sum[0] += g[0]; sum[1] += g[1]; sum[2] += g[2];
    delay(5);
  }
  for (int i = 0; i < 3; i++) bias[i] = sum[i] / N;
  Serial.println(" done");
  Serial.printf("Bias: %.4f %.4f %.4f\n", bias[0], bias[1], bias[2]);
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  delay(1500);                     // give Serial Monitor time to connect
  Serial.println("\n--- Gesture mouse booting ---");
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setTimeOut(50);             // don't hang forever on a bad I2C wire

  if (!IMU.begin()) {              // gyro 2000 dps, 104 Hz
    Serial.println("LSM6DSOX not found!");
    while (1) delay(10);
  }

  calibrateGyro();
  Serial.println("Starting Bluetooth...");
  bleMouse.begin();
  Serial.println("Bluetooth ready: pair 'Gesture Mouse' on your computer");

  if (!USE_FLEX || !USE_THUMB_TOGGLE) {
    systemOn = true;
    Serial.println("Flex disabled: gyro cursor only");
  }
}

void loop() {
  // Flex plot (Tools > Serial Plotter, 115200)
  static unsigned long lastPlot = 0;
  if (PLOT_FLEX && millis() - lastPlot > 50) {
    lastPlot = millis();
    Serial.printf("pointer:%d middle:%d thumb:%d threshold:%d\n",
                  analogRead(PIN_POINTER), analogRead(PIN_MIDDLE), analogRead(PIN_THUMB), BENT_THRESHOLD);
  }

  // Thumb toggles system on/off (rising edge + debounce)
  bool thumb = USE_THUMB_TOGGLE && isBent(PIN_THUMB);
  if (thumb && !lastThumb && millis() - lastToggle > 400) {
    systemOn = !systemOn;
    lastToggle = millis();
    Serial.println(systemOn ? "System ON" : "System OFF");
    fx = fy = 0;
  }
  lastThumb = thumb;

  if (!bleMouse.isConnected()) {
    static unsigned long lastWait = 0;
    if (millis() - lastWait > 1000) { lastWait = millis(); Serial.println("Waiting for Bluetooth connection..."); }
    delay(LOOP_MS); return;
  }
  if (!systemOn) { delay(LOOP_MS); return; }

  float g[3];
  readGyro(g);
  float gyro[3] = { g[0] - bias[0], g[1] - bias[1], g[2] - bias[2] };

  float vx = applyDeadzone(gyro[AXIS_FOR_CURSOR_X]);
  float vy = applyDeadzone(gyro[AXIS_FOR_CURSOR_Y]);
  if (INVERT_X) vx = -vx;
  if (INVERT_Y) vy = -vy;

  fx = SMOOTH * fx + (1 - SMOOTH) * vx;
  fy = SMOOTH * fy + (1 - SMOOTH) * vy;

  if (!PLOT_FLEX && millis() - lastPrint > 200) {
    lastPrint = millis();
    Serial.printf("gyro x=%.2f y=%.2f z=%.2f\n", gyro[0], gyro[1], gyro[2]);
  }

  float gain = pointerGain(fx, fy);

  // Keep fractions so slow motion still moves
  moveAccX += fx * gain * SENS_X;
  moveAccY += fy * gain * SENS_Y;
  int dx = constrain((int)moveAccX, -127, 127);
  int dy = constrain((int)moveAccY, -127, 127);
  if (dx || dy) { bleMouse.move(dx, dy); moveAccX -= dx; moveAccY -= dy; }

  // One click per bend (rising edge)
  bool pointer = isBent(PIN_POINTER);
  bool middle  = isBent(PIN_MIDDLE);
  static bool lastPointer = false, lastMiddle = false;
  static unsigned long lastClick = 0;
  if (millis() - lastClick > 250) {   // debounce: flex near threshold can chatter
    if (pointer && !lastPointer) { bleMouse.click(MOUSE_LEFT);  lastClick = millis(); Serial.println("Left click"); }
    if (middle  && !lastMiddle)  { bleMouse.click(MOUSE_RIGHT); lastClick = millis(); Serial.println("Right click"); }
  }
  lastPointer = pointer;
  lastMiddle  = middle;

  delay(LOOP_MS);
}