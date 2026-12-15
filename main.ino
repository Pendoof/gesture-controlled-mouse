// Gesture-controlled mouse — GYRO cursor version
// Board: Seeed XIAO ESP32C3   IMU: LSM6DSOX at I2C 0x6A (SDA=D4, SCL=D5)
// Flex: D0 = pointer (left click), D1 = middle (right click), one click per bend, D2 = thumb (on/off)
// Cursor: GYRO.  Clutch (freeze while repositioning): roll wrist sideways (ACCEL)
// Libraries: Arduino_LSM6DSOX, ESP32 BLE Mouse (T-vK)

#include <Wire.h>
#include <Arduino_LSM6DSOX.h>
#include <BleMouse.h>

BleMouse bleMouse("Gesture Mouse");

// ---------- Pins ----------
const int PIN_POINTER = D0;
const int PIN_MIDDLE  = D1;
const int PIN_THUMB   = D2;

// ---------- FLEX SENSORS TEMPORARILY DISABLED ----------
// false = gyro cursor only, always on, no clicks/scroll/toggle.
// Set back to true once the flex sensors are rewired.
const bool USE_FLEX = true;
const bool USE_THUMB_TOGGLE = true;  // D2 thumb sensor broken: system always ON

// ---------- Flex settings (tune with Serial Monitor) ----------
// Per-sensor bend thresholds, 12-bit ADC (0..4095)
const int  THRESH_POINTER = 400;    // index finger
const int  THRESH_MIDDLE  = 400;
const int  THRESH_THUMB   = 700;
const bool BENT_IS_HIGHER = false;  // flex on top, 10k to GND -> voltage DROPS when bent
const bool PLOT_FLEX      = true;   // true = Serial Plotter shows flex; false = roll/gyro text

// ---------- Gyro settings ----------
const float SENS_X       = 18.0;   // cursor px per (rad/s) per loop — raise = faster
const float SENS_Y       = 36.0;
const float DEADZONE     = 0.03;   // rad/s; ignores hand tremor / drift
const float SMOOTH       = 0.5;    // 0 = no smoothing, 0.9 = very smooth
const float SCROLL_SENS  = 1.5;
const bool  INVERT_X     = false;  // flip if cursor goes the wrong way
const bool  INVERT_Y     = false;
const int   LOOP_MS      = 10;     // ~100 Hz

// ---------- Pointer acceleration ----------
// Slow motion moves the cursor less, fast motion moves it more.
// gain = (speed / ACCEL_REF)^(ACCEL_EXP - 1)   ACCEL_EXP = 1 turns it off
const float ACCEL_EXP = 1.5;
const float ACCEL_REF = 1.0;       // rad/s where gain = 1
const float GAIN_MIN  = 0.2;
const float GAIN_MAX  = 3.0;

// ---------- Wrist-roll clutch (uses ACCELEROMETER) ----------
// Roll your palm sideways past CLUTCH_ON_DEG and the cursor freezes.
// Roll back under CLUTCH_OFF_DEG and it moves again (the gap stops flicker).
const bool  USE_CLUTCH     = false;  // off for now; set true to re-enable
const float CLUTCH_ON_DEG  = 50.0;
const float CLUTCH_OFF_DEG = 30.0;
const float ACC_SMOOTH     = 0.8;  // accelerometer low-pass filter
// Which accel axes measure roll (depends on how the board is mounted).
// roll = atan2(accel[ROLL_A], accel[ROLL_B]); 0 = X, 1 = Y, 2 = Z
const int ROLL_A = 1;
const int ROLL_B = 2;

// Which gyro axis drives which cursor direction (depends on how the
// IMU sits on your hand). 0 = gyro X, 1 = gyro Y, 2 = gyro Z
const int AXIS_FOR_CURSOR_X = 0;   // gyro Y (was 2 = yaw)
const int AXIS_FOR_CURSOR_Y = 1;   // pitch (tilt hand up/down)

// ---------- State ----------
float bias[3] = {0, 0, 0};
float fx = 0, fy = 0;              // filtered velocities
float scrollAcc = 0, moveAccX = 0, moveAccY = 0;
bool  systemOn = false;
bool  lastThumb = false;
unsigned long lastToggle = 0;
bool  leftHeld = false, rightHeld = false;
float accF[3] = {0, 0, 1.0};       // filtered gravity vector (g)
bool  clutched = false;
unsigned long lastPrint = 0;

// Library gives deg/s; settings above are in rad/s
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

bool isBent(int pin, int threshold) {
  if (!USE_FLEX) return false;     // flex ignored → never "bent"
  int v = analogRead(pin);
  return BENT_IS_HIGHER ? (v > threshold) : (v < threshold);
}

float applyDeadzone(float v) {
  if (fabs(v) < DEADZONE) return 0;
  return (v > 0) ? v - DEADZONE : v + DEADZONE;
}

// Keep the sensor STILL for ~2 s at power-up
void calibrateGyro() {
  Serial.println("Calibrating gyro — keep hand still...");
  const int N = 300;
  float sum[3] = {0, 0, 0};
  float g[3];
  for (int i = 0; i < N; i++) {
    readGyro(g);
    if (i % 30 == 0) Serial.print(".");   // progress dots: no dots = I2C hang
    sum[0] += g[0]; sum[1] += g[1]; sum[2] += g[2];
    delay(5);
  }
  for (int i = 0; i < 3; i++) bias[i] = sum[i] / N;
  Serial.println(" done");
  Serial.printf("Bias: %.4f %.4f %.4f\n", bias[0], bias[1], bias[2]);
}

void releaseButtons() {
  if (leftHeld)  { bleMouse.release(MOUSE_LEFT);  leftHeld = false; }
  if (rightHeld) { bleMouse.release(MOUSE_RIGHT); rightHeld = false; }
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  delay(1500);                     // give Serial Monitor time to connect
  Serial.println("\n--- Gesture mouse booting ---");
  Wire.begin();                    // XIAO ESP32C3 default: SDA=D4 (GPIO6), SCL=D5 (GPIO7)
  Wire.setTimeOut(50);             // don't hang forever on a bad I2C wire

  if (!IMU.begin()) {              // fixed by library: gyro 2000 dps, accel 4 g, 104 Hz
    Serial.println("LSM6DSOX not found at 0x6A! Check wiring / SDO pin.");
    while (1) delay(10);
  }

  calibrateGyro();
  Serial.println("Starting Bluetooth...");
  bleMouse.begin();
  Serial.println("Bluetooth ready: pair 'Gesture Mouse' on your computer");

  if (!USE_FLEX || !USE_THUMB_TOGGLE) {
    systemOn = true;               // no thumb toggle → start ON
    Serial.println("Flex disabled: gyro cursor only");
  }
}

void loop() {
  // ----- Flex plot (Tools > Serial Plotter, 115200) -----
  static unsigned long lastPlot = 0;
  if (PLOT_FLEX && millis() - lastPlot > 50) {
    lastPlot = millis();
    Serial.printf("pointer:%d middle:%d thumb:%d tPointer:%d tMiddle:%d tThumb:%d\n",
                  analogRead(PIN_POINTER), analogRead(PIN_MIDDLE), analogRead(PIN_THUMB),
                  THRESH_POINTER, THRESH_MIDDLE, THRESH_THUMB);
  }

  // ----- Thumb toggles system on/off (rising edge + debounce) -----
  bool thumb = USE_THUMB_TOGGLE && isBent(PIN_THUMB, THRESH_THUMB);
  if (thumb && !lastThumb && millis() - lastToggle > 400) {
    systemOn = !systemOn;
    lastToggle = millis();
    Serial.println(systemOn ? "System ON" : "System OFF");
    if (!systemOn) releaseButtons();
    fx = fy = 0;
  }
  lastThumb = thumb;

  if (!bleMouse.isConnected()) {
    static unsigned long lastWait = 0;
    if (millis() - lastWait > 1000) { lastWait = millis(); Serial.println("Waiting for Bluetooth connection..."); }
    delay(LOOP_MS); return;
  }
  if (!systemOn) { delay(LOOP_MS); return; }

  // ----- Read gyro -----
  float g[3];
  readGyro(g);
  float gyro[3] = { g[0] - bias[0], g[1] - bias[1], g[2] - bias[2] };

  float vx = applyDeadzone(gyro[AXIS_FOR_CURSOR_X]);
  float vy = applyDeadzone(gyro[AXIS_FOR_CURSOR_Y]);
  if (INVERT_X) vx = -vx;
  if (INVERT_Y) vy = -vy;

  // Low-pass smoothing
  fx = SMOOTH * fx + (1 - SMOOTH) * vx;
  fy = SMOOTH * fy + (1 - SMOOTH) * vy;

  // ----- Wrist-roll clutch: accelerometer tells us which way is DOWN -----
  float acc[3];
  IMU.readAcceleration(acc[0], acc[1], acc[2]);
  for (int i = 0; i < 3; i++) accF[i] = ACC_SMOOTH * accF[i] + (1 - ACC_SMOOTH) * acc[i];
  float rollDeg = atan2(accF[ROLL_A], accF[ROLL_B]) * 180.0 / PI;

  if (USE_CLUTCH) {
    if (!clutched && fabs(rollDeg) > CLUTCH_ON_DEG)  { clutched = true;  Serial.println("Clutch ON (frozen)"); }
    if (clutched  && fabs(rollDeg) < CLUTCH_OFF_DEG) { clutched = false; Serial.println("Clutch OFF"); }
  }

  if (!PLOT_FLEX && millis() - lastPrint > 200) {   // tuning info
    lastPrint = millis();
    Serial.printf("roll=%6.1f deg  gyro x=%.2f y=%.2f z=%.2f\n", rollDeg, gyro[0], gyro[1], gyro[2]);
  }

  if (clutched) {                      // hand is being repositioned
    fx = fy = 0; moveAccX = moveAccY = 0; scrollAcc = 0;
    delay(LOOP_MS);
    return;
  }

  // ----- Pointer acceleration -----
  float gain = pointerGain(fx, fy);
  float gx = fx * gain, gy = fy * gain;

  bool pointer = isBent(PIN_POINTER, THRESH_POINTER);
  bool middle  = isBent(PIN_MIDDLE, THRESH_MIDDLE);

  // ----- Cursor move (accumulate fractions so slow motion still moves) -----
  moveAccX += gx * SENS_X;
  moveAccY += gy * SENS_Y;
  int dx = constrain((int)moveAccX, -127, 127);
  int dy = constrain((int)moveAccY, -127, 127);
  if (dx || dy) { bleMouse.move(dx, dy); moveAccX -= dx; moveAccY -= dy; }

  // ----- Clicks: one click per bend (rising edge), no hold/drag, no scroll -----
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