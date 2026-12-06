#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MPR121.h>
#include <Adafruit_SHT31.h>
#include <Adafruit_NeoPixel.h>

// Classic ESP32 DevKitC / ESP32-WROOM. Pump driver is active HIGH.
constexpr uint8_t SDA_PIN = 21, SCL_PIN = 22;
constexpr uint8_t SEAT_A_PIN = 25, SEAT_B_PIN = 32;
constexpr uint8_t SOIL_PIN = 34, ENABLE_PIN = 27;
constexpr uint8_t LED_PIN = 23, PUMP_PIN = 26;
constexpr uint8_t TOUCH_ADDR = 0x5A, CLIMATE_ADDR = 0x44, LIGHT_ADDR = 0x23;
constexpr uint16_t LED_COUNT = 16;  // Match your strip before enabling LEDs.
constexpr uint32_t PAIR_MS = 2000, PUMP_MS = 600, ARM_MS = 10000;
constexpr uint32_t PUMP_COOLDOWN_MS = 30000;
constexpr int MIN_PROBE_MV = 150, MAX_PROBE_MV = 2950;
constexpr int MIN_CAL_SPAN_MV = 150;
constexpr float DRY_LIMIT = 25;  // Relative calibration index for a bench test.
constexpr float CAL_MARGIN_MV = 120;

Adafruit_MPR121 touch;
Adafruit_SHT31 climate;
Adafruit_NeoPixel pixels(LED_COUNT, LED_PIN, NEO_GRB + NEO_KHZ800);

struct SwitchInput {
  uint8_t pin;
  bool raw = false, stable = false;
  uint32_t changed = 0;
  bool update(uint32_t now) {
    const bool next = digitalRead(pin) == LOW;
    if (next != raw) { raw = next; changed = now; }
    if (stable == raw || now - changed < 35) return false;
    stable = raw;
    return true;
  }
};

SwitchInput seats[] = {{SEAT_A_PIN}, {SEAT_B_PIN}};
SwitchInput enableButton{ENABLE_PIN};
bool touchOnline = false, climateOnline = false, lightOnline = false;
bool touchPrimed = false, ledsOn = false, ledLit = false;
bool armed = false, pumping = false, ranPump = false;
uint8_t priorTouches = 0;
int waitingPad = -1;
uint32_t pairStart = 0, pairCount = 0, ledAt = 0;
uint32_t armedAt = 0, pumpStarted = 0, pumpStopped = 0;
uint32_t lastInput = 0, lastReport = 0, lastSoil = 0;
int dryMv = 0, wetMv = 0, soilMv = 0;

bool responds(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

bool beginLight() {
  Wire.beginTransmission(LIGHT_ADDR);
  Wire.write(0x10);  // BH1750 continuous high-resolution mode, default MTreg.
  return Wire.endTransmission() == 0;
}

float readLux() {
  if (!lightOnline || Wire.requestFrom(LIGHT_ADDR, uint8_t(2)) != 2) return NAN;
  const uint16_t hi = Wire.read();
  return ((hi << 8) | uint16_t(Wire.read())) / 1.2f;
}

int readSoilMv() {
  uint32_t sum = 0;
  for (int i = 0; i < 8; i++) sum += analogReadMilliVolts(SOIL_PIN);
  return sum / 8;
}

bool probePlausible(int mv) {
  return mv >= MIN_PROBE_MV && mv <= MAX_PROBE_MV;
}

bool calibrated() {
  return probePlausible(dryMv) && probePlausible(wetMv)
      && abs(dryMv - wetMv) >= MIN_CAL_SPAN_MV;
}

float soilIndex() {
  if (!calibrated() || !probePlausible(soilMv)) return NAN;
  if (soilMv < min(dryMv, wetMv) - CAL_MARGIN_MV ||
      soilMv > max(dryMv, wetMv) + CAL_MARGIN_MV) return NAN;
  const float value = 100.0f * (soilMv - dryMv) / (wetMv - dryMv);
  return constrain(value, 0.0f, 100.0f);
}

bool soilAllowsWater() {
  const float index = soilIndex();
  return isfinite(index) && index <= DRY_LIMIT;
}

void pumpOff(uint32_t now, const char* reason) {
  digitalWrite(PUMP_PIN, LOW);
  armed = false;
  if (!pumping) return;
  pumping = false;
  pumpStopped = now;
  Serial.printf("PUMP OFF: %s\n", reason);
}

bool pumpCoolingDown(uint32_t now) {
  return ranPump && now - pumpStopped < PUMP_COOLDOWN_MS;
}

void requestPump(uint32_t now) {
  if (!armed || pumping || pumpCoolingDown(now)) return;
  armed = false;  // A single arm command permits at most one pulse.
  soilMv = readSoilMv();
  if (!soilAllowsWater()) {
    Serial.println("PUMP BLOCKED: soil is wet, invalid, or not calibrated.");
    return;
  }
  pumping = true;
  ranPump = true;
  pumpStarted = millis();
  digitalWrite(PUMP_PIN, HIGH);
  Serial.println("PUMP ON: hold the staff button for a maximum 600 ms pulse.");
}

void showLED(int zone, bool paired, uint32_t now) {
  if (!ledsOn) return;
  pixels.clear();
  const uint32_t colour = paired ? pixels.Color(0, 115, 65) : pixels.Color(140, 70, 0);
  for (uint16_t i = 0; i < LED_COUNT; i++) {
    if (paired || (i * 4 / LED_COUNT) == zone) pixels.setPixelColor(i, colour);
  }
  pixels.show();
  ledLit = true;
  ledAt = now;
}

void touchEvent(int pad, uint32_t now) {
  Serial.printf("TOUCH %c\n", 'A' + pad);
  if (waitingPad < 0 || now - pairStart >= PAIR_MS) {
    waitingPad = pad;
    pairStart = now;
    showLED(pad, false, now);
  } else if (waitingPad != pad) {
    Serial.printf("PAIR %c+%c | session total %lu\n", 'A'+waitingPad, 'A'+pad,
                  static_cast<unsigned long>(++pairCount));
    waitingPad = -1;
    showLED(pad, true, now);
  }
}

void pollInputs(uint32_t now) {
  if (now - lastInput < 25) return;
  lastInput = now;
  if (touchOnline) {
    if (!responds(TOUCH_ADDR)) {
      if (touchPrimed) Serial.println("Touch controller offline.");
      touchPrimed = false;
      waitingPad = -1;
    } else {
      const uint8_t held = touch.touched() & 0x0F;
      const uint8_t pressed = touchPrimed ? held & ~priorTouches : 0;
      priorTouches = held;
      touchPrimed = true;
      for (int pad = 0; pad < 4; pad++) if (pressed & (1 << pad)) touchEvent(pad, now);
    }
  }
  for (int i = 0; i < 2; i++) {
    if (seats[i].update(now)) {
      Serial.printf("SEAT %c: %s\n", 'A'+i, seats[i].stable ? "occupied" : "free");
    }
  }
}

void report() {
  const float lux = readLux();
  float temp = NAN, rh = NAN;
  if (climateOnline) climate.readBoth(&temp, &rh);
  Serial.printf("SOIL %d mV | index %.1f %% | LIGHT %.1f lx | AIR %.1f C %.1f %% RH | pairs %lu\n",
    soilMv, soilIndex(), lux, temp, rh, static_cast<unsigned long>(pairCount));
}

void help() {
  Serial.println("?: help | s: report | d: capture dry soil | w: capture wet soil");
  Serial.println("l: toggle optional LED test | a: arm one pump pulse | x: stop and disarm");
}

void serialCommand(char cmd, uint32_t now) {
  if (cmd == 'x') { pumpOff(now, "serial stop"); return; }
  if (pumping) return;  // Do not block on sensor I/O during a pulse.
  switch (cmd) {
    case '?': help(); break;
    case 's':
      soilMv = readSoilMv();
      report();
      break;
    case 'd':
    case 'w':
      armed = false;
      soilMv = readSoilMv();
      if (cmd == 'd') dryMv = probePlausible(soilMv) ? soilMv : 0;
      else wetMv = probePlausible(soilMv) ? soilMv : 0;
      Serial.printf("Calibration dry=%d mV, wet=%d mV: %s\n",
                    dryMv, wetMv, calibrated() ? "ready" : "not ready");
      break;
    case 'l':
      ledsOn = !ledsOn;
      if (ledsOn) showLED(0, true, now);
      else { pixels.clear(); pixels.show(); ledLit = false; }
      Serial.printf("LED bench test %s\n", ledsOn ? "enabled" : "disabled");
      break;
    case 'a':
      soilMv = readSoilMv();
      armed = !pumpCoolingDown(now) && !enableButton.stable
              && digitalRead(ENABLE_PIN) == HIGH && soilAllowsWater();
      armedAt = millis();
      Serial.println(armed ? "ARMED for 10 s. Press and hold the staff button."
                            : "ARM BLOCKED: release button, check soil calibration and cooldown.");
      break;
  }
}

void setup() {
  digitalWrite(PUMP_PIN, LOW);
  pinMode(PUMP_PIN, OUTPUT);
  pinMode(ENABLE_PIN, INPUT_PULLUP);
  pinMode(SEAT_A_PIN, INPUT_PULLUP);
  pinMode(SEAT_B_PIN, INPUT_PULLUP);
  Serial.begin(115200);
  Wire.begin(SDA_PIN, SCL_PIN, 100000);
  Wire.setTimeOut(25);
  analogSetPinAttenuation(SOIL_PIN, ADC_11db);
  touchOnline = touch.begin(TOUCH_ADDR, &Wire);
  climateOnline = climate.begin(CLIMATE_ADDR);
  lightOnline = beginLight();
  pixels.begin();
  pixels.setBrightness(24);
  pixels.clear();
  pixels.show();
  Serial.printf("I2C MPR121=%s SHT31=%s BH1750=%s\n", touchOnline?"OK":"missing",
                climateOnline?"OK":"missing", lightOnline?"OK":"missing");
  help();
}

void loop() {
  const uint32_t now = millis();
  if (armed && now - armedAt >= ARM_MS) {
    armed = false;
    Serial.println("Arm expired.");
  }
  if (pumping && (now - pumpStarted >= PUMP_MS || digitalRead(ENABLE_PIN) == HIGH)) {
    pumpOff(now, "pulse limit or button released");
  }
  if (now - lastSoil >= 100) {
    lastSoil = now;
    soilMv = readSoilMv();
    if (pumping && !soilAllowsWater()) pumpOff(now, "soil gate closed");
  }
  if (enableButton.update(now) && enableButton.stable) requestPump(now);
  if (Serial.available()) serialCommand(Serial.read(), millis());
  if (pumping) return;
  pollInputs(millis());
  if (ledLit && millis() - ledAt >= 1000) {
    pixels.clear();
    pixels.show();
    ledLit = false;
  }
  if (now - lastReport >= 2500) {
    lastReport = now;
    report();
  }
}

