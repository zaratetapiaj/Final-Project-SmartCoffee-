#include <Arduino.h>
#include <Preferences.h>
#include <HX711.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <math.h>

// ============================================================
// SMARTGRIND | ESP32-S3 Reverse TFT Feather | Reverse load cell
// Combined controller: scale, 4 buttons, screen, LEDs, buzzer,
// and A4988 stepper motor for the coffee auger.
//
// FIRST TEST: leave TEST_MODE = true and MOTOR POWER UNPLUGGED.
// In TEST_MODE, START activates the normal state machine but
// no STEP pulses or motor-enable signals are sent to the A4988.
// You can simulate dispensing by adding a known weight.
//
// For real dispensing ONLY AFTER the dry run and wiring checks,
// change TEST_MODE to false, reupload, and connect motor power.
// ============================================================

constexpr bool TEST_MODE = false;
// Reverse-mounted load cell uses its own signed calibration in NVS.
// Until recalibrated, the previous orientation's factor is negated.
constexpr char LOAD_CAL_KEY[] = "factor_rev";
constexpr bool USE_LEDS = true;
// Connect a buzzer directly only if its rated current is safe
// for an ESP32 3.3V GPIO. Otherwise leave this false.
constexpr bool USE_BUZZER = true;

// Existing, previously tested SmartGrind wiring
constexpr uint8_t HX_DT = 5;
constexpr uint8_t HX_SCK = 6;
constexpr uint8_t MOTOR_STEP = 9;
constexpr uint8_t MOTOR_DIR = 10;
constexpr uint8_t MOTOR_ENABLE = 11;  // A4988 ENABLE active LOW
constexpr uint8_t RED_LED = 12;
constexpr uint8_t GREEN_LED = A0;
constexpr uint8_t BUZZER_PIN = A1;
constexpr uint8_t STOP_TARE_PIN = A2;

// Adafruit Reverse TFT Feather onboard buttons
constexpr uint8_t START_PIN = 0;  // D0, pressed = LOW
constexpr uint8_t UP_PIN = 1;     // D1, pressed = HIGH
constexpr uint8_t DOWN_PIN = 2;   // D2, pressed = HIGH

constexpr float DEFAULT_TARGET_G = 50.0f;
constexpr float TARGET_STEP_G = 5.0f;
constexpr float TARGET_MIN_G = 5.0f;
constexpr float TARGET_MAX_G = 250.0f;
constexpr float START_ZERO_TOLERANCE_G = 3.0f;
constexpr float EARLY_STOP_G = 1.0f;  // tune after tests with real coffee
constexpr float DISPLAY_ZERO_DEADBAND_G = 0.25f;
constexpr uint32_t SCALE_POLL_MS = 110;
constexpr uint32_t SCREEN_UPDATE_MS = 300;
constexpr uint32_t SERIAL_WEIGHT_MS = 650;
constexpr uint32_t BUTTON_DEBOUNCE_MS = 50;
constexpr uint32_t HX_STALE_MS = 1500;
constexpr uint32_t MAX_DISPENSE_MS = 90000;
constexpr uint32_t NO_PROGRESS_MS = 25000;
constexpr uint32_t STEP_INTERVAL_US = 5000; // 200 full steps/second
constexpr uint8_t MOTOR_FORWARD_LEVEL = LOW;  // reversed auger direction

HX711 scale;
Preferences prefs;
Adafruit_ST7789 tft(TFT_CS, TFT_DC, TFT_RST);

enum class RunState : uint8_t { READY, DISPENSING, COMPLETE, STOPPED, FAULT };
RunState runState = RunState::READY;
String lastMessage = "Tare empty cup to begin";

float targetG = DEFAULT_TARGET_G;
float rawWeightG = 0.0f;
float smoothWeightG = 0.0f;
float calibrationFactor = 0.0f;
bool calibrated = false;
bool tared = false;
bool weightValid = false;
bool scaleSeen = false;

uint32_t lastScaleMs = 0;
uint32_t lastScaleAttemptMs = 0;
uint32_t lastScreenMs = 0;
uint32_t lastSerialMs = 0;
uint32_t dispenseStartedMs = 0;
uint32_t lastProgressMs = 0;
uint32_t lastStepUs = 0;
float progressWeightG = 0.0f;
uint8_t aboveTargetCount = 0;

bool stopPressConsumed = false;
uint8_t beepCountRemaining = 0;
bool buzzerHigh = false;
uint32_t buzzerNextMs = 0;

struct PushButton {
  uint8_t pin;
  bool activeLow;

  // Explicit constructor for Arduino/PlatformIO C++11 compatibility.
  PushButton(uint8_t buttonPin, bool pressedIsLow)
      : pin(buttonPin), activeLow(pressedIsLow) {}
  bool rawPressed = false;
  bool stablePressed = false;
  bool pressedEvent = false;
  bool releasedEvent = false;
  uint32_t rawChangedMs = 0;

  bool pressedNow() const {
    return digitalRead(pin) == (activeLow ? LOW : HIGH);
  }

  void begin() {
    pinMode(pin, activeLow ? INPUT_PULLUP : INPUT_PULLDOWN);
    rawPressed = pressedNow();
    stablePressed = rawPressed;
    rawChangedMs = millis();
  }

  void update(uint32_t now) {
    pressedEvent = false;
    releasedEvent = false;
    const bool newRaw = pressedNow();
    if (newRaw != rawPressed) {
      rawPressed = newRaw;
      rawChangedMs = now;
    }
    if (rawPressed != stablePressed &&
        (uint32_t)(now - rawChangedMs) >= BUTTON_DEBOUNCE_MS) {
      stablePressed = rawPressed;
      pressedEvent = stablePressed;
      releasedEvent = !stablePressed;
    }
  }
};

PushButton startBtn{START_PIN, true};
PushButton upBtn{UP_PIN, false};
PushButton downBtn{DOWN_PIN, false};
PushButton stopBtn{STOP_TARE_PIN, true};

const char* stateName() {
  switch (runState) {
    case RunState::READY: return "READY";
    case RunState::DISPENSING: return "RUNNING";
    case RunState::COMPLETE: return "COMPLETE";
    case RunState::STOPPED: return "STOPPED";
    case RunState::FAULT: return "ERROR";
  }
  return "UNKNOWN";
}

void motorOff() {
  digitalWrite(MOTOR_STEP, LOW);
  digitalWrite(MOTOR_ENABLE, HIGH);  // driver outputs off
}

void applyIndicators() {
  if (!USE_LEDS) return;
  digitalWrite(RED_LED, runState == RunState::DISPENSING ? HIGH : LOW);
  digitalWrite(GREEN_LED, runState == RunState::COMPLETE ? HIGH : LOW);
}

void transitionTo(RunState newState, const String& text) {
  runState = newState;
  lastMessage = text;
  applyIndicators();
  lastScreenMs = 0;
  Serial.print("STATE: ");
  Serial.print(stateName());
  Serial.print(" | ");
  Serial.println(text);
}

void playBeeps(uint8_t count) {
  if (!USE_BUZZER) return;
  beepCountRemaining = count;
  buzzerHigh = count > 0;
  digitalWrite(BUZZER_PIN, buzzerHigh ? HIGH : LOW);
  buzzerNextMs = millis() + 150;
}

void serviceBuzzer(uint32_t now) {
  if (!USE_BUZZER || beepCountRemaining == 0 ||
      (int32_t)(now - buzzerNextMs) < 0) return;
  if (buzzerHigh) {
    digitalWrite(BUZZER_PIN, LOW);
    buzzerHigh = false;
    --beepCountRemaining;
    buzzerNextMs = now + 130;
  } else {
    digitalWrite(BUZZER_PIN, HIGH);
    buzzerHigh = true;
    buzzerNextMs = now + 150;
  }
}

bool hxFresh() {
  return scaleSeen && (uint32_t)(millis() - lastScaleMs) < HX_STALE_MS;
}

void stopRun(const String& why, bool fault) {
  motorOff();
  transitionTo(fault ? RunState::FAULT : RunState::STOPPED, why);
  playBeeps(fault ? 3 : 1);
}

void finishRun() {
  motorOff();
  transitionTo(RunState::COMPLETE,
               TEST_MODE ? "TEST: weight reached target" : "Target reached!");
  Serial.print("Measured mass: ");
  Serial.print(rawWeightG, 2);
  Serial.println(" g");
  playBeeps(3);
}

void tareEmptyCup() {
  if (runState == RunState::DISPENSING) {
    Serial.println("TARE blocked while running. Press STOP first.");
    return;
  }
  if (!scale.wait_ready_timeout(1200)) {
    tared = false;
    transitionTo(RunState::FAULT, "HX711 not responding");
    return;
  }
  Serial.println("TARING: keep empty cup still...");
  scale.tare(10);
  tared = true;
  scaleSeen = true;
  lastScaleMs = millis();
  rawWeightG = 0;
  smoothWeightG = 0;
  weightValid = false; // wait for fresh reading before START
  aboveTargetCount = 0;
  transitionTo(RunState::READY, "Tare complete. D0 START");
  Serial.println("TARE COMPLETE: empty cup is 0 g");
  playBeeps(1);
}

void beginRun() {
  if (runState == RunState::DISPENSING) return;
  if (stopBtn.pressedNow()) {
    Serial.println("START BLOCKED: STOP/TARE button held");
    return;
  }
  if (!calibrated) {
    transitionTo(RunState::FAULT, "Scale needs calibration");
    Serial.println("TARE empty cup, add reference mass, then send CAL 27.29.");
    return;
  }
  if (!tared) {
    transitionTo(RunState::FAULT, "Tare empty cup first");
    return;
  }
  if (!hxFresh() || !weightValid) {
    transitionTo(RunState::FAULT, "No fresh scale reading");
    return;
  }
  if (!isfinite(rawWeightG) || !isfinite(smoothWeightG) ||
      fabsf(rawWeightG) > START_ZERO_TOLERANCE_G ||
      fabsf(smoothWeightG) > START_ZERO_TOLERANCE_G) {
    transitionTo(RunState::FAULT, "Cup not empty. TARE first");
    return;
  }
  dispenseStartedMs = millis();
  lastProgressMs = dispenseStartedMs;
  progressWeightG = rawWeightG;
  aboveTargetCount = 0;
  lastStepUs = micros();
  digitalWrite(MOTOR_DIR, MOTOR_FORWARD_LEVEL);
  digitalWrite(MOTOR_STEP, LOW);

  if (!TEST_MODE) {
    digitalWrite(MOTOR_ENABLE, LOW);  // enable driver only in live mode
  } else {
    motorOff();                     // driver always disabled in test mode
  }
  transitionTo(RunState::DISPENSING,
               TEST_MODE ? "TEST: add weight or press STOP" : "Dispensing coffee");
  Serial.println(TEST_MODE ?
    "DRY RUN: motor cannot turn. Add mass to simulate dispensing." :
    "MOTOR RUNNING. A2 stops it immediately.");
}

void pollScale(uint32_t now) {
  if ((uint32_t)(now - lastScaleAttemptMs) < SCALE_POLL_MS) return;
  lastScaleAttemptMs = now;
  if (!scale.is_ready()) return;

  // One HX711 sample per poll keeps filtering fairly responsive.
  const float newWeight = scale.get_units(1);
  if (!isfinite(newWeight)) return;
  scaleSeen = true;
  lastScaleMs = millis();

  if (!weightValid) {
    rawWeightG = newWeight;
    smoothWeightG = newWeight;
    weightValid = true;
  } else {
    rawWeightG = newWeight;
    const float alpha = runState == RunState::DISPENSING ? 0.48f : 0.26f;
    smoothWeightG += alpha * (rawWeightG - smoothWeightG);
  }
}

void serviceRun(uint32_t now) {
  if (runState != RunState::DISPENSING) return;

  // Immediate button-level STOP, even before debounce finishes.
  if (stopBtn.pressedNow()) {
    stopPressConsumed = true;
    stopRun("STOP/TARE pressed", false);
    return;
  }
  if (!hxFresh()) {
    stopRun("HX711 lost: motor stopped", true);
    return;
  }
  if ((uint32_t)(now - dispenseStartedMs) > MAX_DISPENSE_MS) {
    stopRun("Time limit: motor stopped", true);
    return;
  }
  if (rawWeightG < -5.0f) {
    stopRun("Negative mass: check cup", true);
    return;
  }

  // Avoid stopping on one spurious HX711 spike: require two
  // near-target raw readings, or a filtered reading at target.
  if (rawWeightG >= targetG - EARLY_STOP_G) {
    if (aboveTargetCount < 3) ++aboveTargetCount;
  } else {
    aboveTargetCount = 0;
  }
  if (smoothWeightG >= targetG - EARLY_STOP_G || aboveTargetCount >= 2) {
    finishRun();
    return;
  }
  if (rawWeightG >= progressWeightG + 0.8f) {
    progressWeightG = rawWeightG;
    lastProgressMs = now;
  }
  if (!TEST_MODE && (uint32_t)(now - lastProgressMs) > NO_PROGRESS_MS) {
    stopRun("No weight increase: motor stopped", true);
    return;
  }

  if (!TEST_MODE && (uint32_t)(micros() - lastStepUs) >= STEP_INTERVAL_US) {
    digitalWrite(MOTOR_STEP, HIGH);
    delayMicroseconds(8);
    digitalWrite(MOTOR_STEP, LOW);
    lastStepUs = micros();
  }
}

bool factorIsValid(float v) {
  return isfinite(v) && fabsf(v) >= 1.0f && fabsf(v) < 10000000.0f;
}

void saveFactor(float factor) {
  if (runState == RunState::DISPENSING) return;
  if (!factorIsValid(factor)) {
    Serial.println("Invalid calibration factor");
    return;
  }
  calibrationFactor = factor;
  scale.set_scale(calibrationFactor);
  prefs.putFloat(LOAD_CAL_KEY, calibrationFactor);
  calibrated = true;
  tared = false; // new factor requires fresh tare
  weightValid = false;
  transitionTo(RunState::READY, "Factor saved. TARE empty cup");
  Serial.print("Saved factor: ");
  Serial.println(calibrationFactor, 4);
}

void calibrateWithKnownWeight(float knownGrams) {
  if (runState == RunState::DISPENSING) return;
  if (!tared || !isfinite(knownGrams) || knownGrams <= 0) {
    Serial.println("CAL: TARE empty cup, add known mass, then CAL <grams>");
    return;
  }
  if (!scale.wait_ready_timeout(1200)) {
    Serial.println("CAL FAILED: HX711 unavailable");
    return;
  }
  const float newFactor = (float)scale.get_value(10) / knownGrams;
  saveFactor(newFactor);
}

void printStatus() {
  Serial.println("========= SMARTGRIND STATUS =========");
  Serial.print("Mode: "); Serial.println(TEST_MODE ? "DRY RUN (motor disabled)" : "LIVE MOTOR");
  Serial.print("State: "); Serial.println(stateName());
  Serial.print("Target: "); Serial.print(targetG, 1); Serial.println(" g");
  Serial.print("Raw grams: "); Serial.println(rawWeightG, 2);
  Serial.print("Smoothed grams: "); Serial.println(smoothWeightG, 2);
  Serial.print("Calibration factor: "); Serial.println(calibrationFactor, 4);
  Serial.print("Calibrated: "); Serial.println(calibrated ? "YES" : "NO");
  Serial.print("Tared this startup: "); Serial.println(tared ? "YES" : "NO");
  Serial.print("HX711 fresh: "); Serial.println(hxFresh() ? "YES" : "NO");
  Serial.print("External A2 button: "); Serial.println(stopBtn.pressedNow() ? "PRESSED" : "RELEASED");
}

void help() {
  Serial.println("=== SMARTGRIND CONTROLS ===");
  Serial.println("D0 START | D1 +5 g | D2 -5 g | A2 STOP / TARE");
  Serial.println("Serial commands: TARE, START, STOP, STATUS, BTN");
  Serial.println("Also: CAL 27.29, SETCAL -201.4149, LEDTEST, BUZZTEST, HELP");
  Serial.println(TEST_MODE ?
    "TEST_MODE TRUE: motor stays off even after START." :
    "LIVE MOTOR MODE: verify driver current limit before connecting power!");
}

void runCommand(String input) {
  input.trim();
  String command = input;
  command.toUpperCase();
  if (command == "TARE") {
    tareEmptyCup();
  } else if (command == "START") {
    beginRun();
  } else if (command == "STOP") {
    if (runState == RunState::DISPENSING) stopRun("Serial STOP", false);
    else Serial.println("Motor already stopped");
  } else if (command == "STATUS") {
    printStatus();
  } else if (command == "BTN") {
    Serial.print("D0 START: "); Serial.println(startBtn.pressedNow());
    Serial.print("D1 UP: "); Serial.println(upBtn.pressedNow());
    Serial.print("D2 DOWN: "); Serial.println(downBtn.pressedNow());
    Serial.print("A2 STOP/TARE: "); Serial.println(stopBtn.pressedNow());
  } else if (command.startsWith("SETCAL ")) {
    saveFactor(command.substring(7).toFloat());
  } else if (command.startsWith("CAL ")) {
    calibrateWithKnownWeight(command.substring(4).toFloat());
  } else if (command == "LEDTEST" && runState != RunState::DISPENSING) {
    if (USE_LEDS) {
      motorOff();
      Serial.println("Red LED, then green LED");
      digitalWrite(RED_LED, HIGH);
      digitalWrite(GREEN_LED, LOW);
      delay(550);
      digitalWrite(RED_LED, LOW);
      digitalWrite(GREEN_LED, HIGH);
      delay(550);
      applyIndicators();
    } else Serial.println("LEDs disabled in code");
  } else if (command == "BUZZTEST" && runState != RunState::DISPENSING) {
    if (USE_BUZZER) {
      Serial.println("BUZZTEST: three short beeps");
      playBeeps(3);
    }
    else Serial.println("Buzzer disabled for GPIO protection");
  } else if (command == "HELP" || command == "?") {
    help();
  } else if (command.length()) {
    Serial.println("Unknown command. Type HELP");
  }
}

void serviceSerial() {
  static String line;
  while (Serial.available()) {
    const char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (line.length()) runCommand(line);
      line = "";
    } else if (line.length() < 70) {
      line += c;
    }
  }
}

void updateScreen(uint32_t now) {
  if (lastScreenMs && (uint32_t)(now - lastScreenMs) < SCREEN_UPDATE_MS) return;
  lastScreenMs = now;

  tft.fillScreen(ST77XX_BLACK);
  tft.setTextWrap(false);
  tft.setTextSize(2);
  tft.setCursor(6, 3);
  tft.setTextColor(ST77XX_CYAN);
  tft.print("SMARTGRIND");
  tft.setTextSize(1);
  tft.setCursor(188, 9);
  tft.setTextColor(TEST_MODE ? ST77XX_YELLOW : ST77XX_GREEN);
  tft.print(TEST_MODE ? "TEST" : "LIVE");
  tft.drawFastHLine(6, 25, 228, ST77XX_BLUE);

  tft.setCursor(8, 31);
  tft.setTextColor(ST77XX_WHITE);
  tft.setTextSize(1);
  tft.print("STATUS: ");
  tft.setTextColor(runState == RunState::FAULT ? ST77XX_RED : ST77XX_GREEN);
  tft.print(stateName());

  tft.setTextSize(2);
  tft.setCursor(8, 47);
  tft.setTextColor(ST77XX_WHITE);
  tft.print("Target ");
  tft.print(targetG, 0);
  tft.print("g");

  tft.setCursor(8, 72);
  tft.setTextColor(ST77XX_WHITE);
  tft.print("Mass   ");
  if (calibrated && tared && hxFresh() && weightValid) {
    float shown = fabsf(smoothWeightG) < DISPLAY_ZERO_DEADBAND_G ? 0.0f : smoothWeightG;
    tft.setTextColor(ST77XX_YELLOW);
    tft.print(shown, 1);
    tft.print("g");
  } else {
    tft.setTextColor(ST77XX_RED);
    tft.print("--");
  }

  tft.setCursor(7, 101);
  tft.setTextSize(1);
  tft.setTextColor(runState == RunState::FAULT ? ST77XX_RED : ST77XX_GREEN);
  if (!calibrated) tft.print("NO CALIBRATION: see Serial");
  else if (!tared) tft.print("A2 TARE EMPTY CUP FIRST");
  else if (!hxFresh()) tft.print("HX711 missing or stale");
  else tft.print(lastMessage.substring(0, 36));

  tft.drawFastHLine(6, 114, 228, ST77XX_BLUE);
  tft.setCursor(6, 123);
  tft.setTextColor(ST77XX_WHITE);
  tft.print("D0 START | D1+ | D2- | A2 STOP/TARE");
}

void setup() {
  Serial.begin(115200);

  // Force stepper driver disabled from the very first instructions.
  digitalWrite(MOTOR_ENABLE, HIGH);
  pinMode(MOTOR_ENABLE, OUTPUT);
  pinMode(MOTOR_STEP, OUTPUT);
  pinMode(MOTOR_DIR, OUTPUT);
  motorOff();

  pinMode(RED_LED, OUTPUT);
  pinMode(GREEN_LED, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(RED_LED, LOW);
  digitalWrite(GREEN_LED, LOW);
  digitalWrite(BUZZER_PIN, LOW);

  startBtn.begin();
  upBtn.begin();
  downBtn.begin();
  stopBtn.begin();

  // Adafruit's onboard ST7789 initialization for this exact Feather.
  pinMode(TFT_BACKLITE, OUTPUT);
  digitalWrite(TFT_BACKLITE, HIGH);
  pinMode(TFT_I2C_POWER, OUTPUT);
  digitalWrite(TFT_I2C_POWER, HIGH);
  delay(10);
  tft.init(135, 240);
  tft.setRotation(3);
  tft.fillScreen(ST77XX_BLACK);

  prefs.begin("smartgrind", false);
  // Keep a separate stored calibration for this mounting orientation.
  // Never negate an already recalibrated reverse-load factor on reboot.
  calibrationFactor = prefs.getFloat(LOAD_CAL_KEY, 0.0f);
  if (!factorIsValid(calibrationFactor)) {
    const float previousFactor = prefs.getFloat("factor", 0.0f);
    if (factorIsValid(previousFactor)) {
      calibrationFactor = -previousFactor;
      Serial.println("Using reversed previous factor. Verify with known mass.");
    }
  }
  calibrated = factorIsValid(calibrationFactor);

  scale.begin(HX_DT, HX_SCK);
  scale.set_scale(calibrated ? calibrationFactor : 1.0f);
  scaleSeen = scale.wait_ready_timeout(1500);
  if (scaleSeen) lastScaleMs = millis();
  Serial.println();
  help();
  Serial.print("Active calibration factor: ");
  Serial.println(calibrationFactor, 4);
  if (!calibrated)
    Serial.println("No saved factor. TARE empty cup, add known mass, then CAL 27.29.");
  if (!scaleSeen) Serial.println("ERROR: HX711 not detected. Check D5, D6, power, wiring.");
  Serial.println("Press physical A2 to TARE the EMPTY cup after each startup.");
  transitionTo(RunState::READY, "A2 TARE empty cup first");
  updateScreen(millis());
}

void loop() {
  uint32_t now = millis();
  startBtn.update(now);
  upBtn.update(now);
  downBtn.update(now);
  stopBtn.update(now);

  // STOP takes priority and is never misinterpreted as a tare afterward.
  if (runState == RunState::DISPENSING && stopBtn.pressedNow()) {
    stopPressConsumed = true;
    stopRun("STOP button pressed", false);
  }
  if (stopBtn.pressedEvent && !stopPressConsumed &&
      runState != RunState::DISPENSING) {
    tareEmptyCup();
  }
  if (stopBtn.releasedEvent) stopPressConsumed = false;

  if (upBtn.pressedEvent && runState != RunState::DISPENSING) {
    targetG = fminf(TARGET_MAX_G, targetG + TARGET_STEP_G);
    Serial.print("TARGET: "); Serial.print(targetG, 0); Serial.println("g");
    lastScreenMs = 0;
  }
  if (downBtn.pressedEvent && runState != RunState::DISPENSING) {
    targetG = fmaxf(TARGET_MIN_G, targetG - TARGET_STEP_G);
    Serial.print("TARGET: "); Serial.print(targetG, 0); Serial.println("g");
    lastScreenMs = 0;
  }
  if (startBtn.pressedEvent) beginRun();

  serviceSerial();
  pollScale(millis());
  serviceRun(millis());
  serviceBuzzer(millis());
  updateScreen(millis());

  if ((uint32_t)(millis() - lastSerialMs) > SERIAL_WEIGHT_MS) {
    lastSerialMs = millis();
    if (calibrated && tared && weightValid && hxFresh()) {
      Serial.print("Weight: ");
      Serial.print(smoothWeightG, 2);
      Serial.print(" g | Target: ");
      Serial.print(targetG, 0);
      Serial.print(" g | ");
      Serial.println(stateName());
    }
  }
}