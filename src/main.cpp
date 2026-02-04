#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <TurtleReceiver.h>

// Mac Address: {0xec, 0xe3, 0x34, 0x21, 0x80, 0xd0} // MyoTronic
// void setup() {
//   Serial.begin(115200);
//   WiFi.mode(WIFI_MODE_APSTA);
//   Serial.print("MAC address: "); Serial.println(WiFi.macAddress());
// }


// void loop() {}

Adafruit_PWMServoDriver pca9685(0x40);

// HURC Receiver (construct AFTER Serial.begin)
NetController* controller = nullptr;
static constexpr uint8_t HURC_CHANNEL = 1; // try 1 first; if no response try 6, then 11

static constexpr float SERVO_HZ = 50.0f;
static constexpr uint8_t SERVO0_CH = 0;
static constexpr uint8_t SERVO1_CH = 1;
static constexpr uint8_t SERVO2_CH = 2;

static constexpr int US_AT_0_DEG   = 500;
static constexpr int US_AT_135_DEG = 1500;
static constexpr int US_AT_270_DEG = 2500;

static void setAllUS(uint16_t us) {
  pca9685.writeMicroseconds(SERVO0_CH, us);
  pca9685.writeMicroseconds(SERVO1_CH, us);
  pca9685.writeMicroseconds(SERVO2_CH, us);
}

// ---------- Motion / speed control ----------
static constexpr uint32_t SERVO_UPDATE_MS = 20;
static uint32_t lastServoUpdateMs = 0;

static uint16_t currentUs = US_AT_0_DEG;

static constexpr uint16_t SPEED_MIN_STEP_US = 1;
static constexpr uint16_t SPEED_MAX_STEP_US = 120;
static constexpr uint16_t SPEED_STEP_DELTA  = 2;

static uint16_t speedStepUs = 10;

static constexpr uint32_t SPEED_ADJUST_REPEAT_MS = 120;
static uint32_t lastSpeedAdjustMs = 0;

static bool prevX = false;
static bool prevY = false;
static bool prevA = false;
static bool prevB = false;

// Optional: quick “am I receiving anything?” heartbeat
static uint32_t lastDebugMs = 0;

void setup() {
  Serial.begin(115200);
  delay(500);

  // PCA9685
  Wire.begin(21, 22);
  pca9685.begin();
  pca9685.setOscillatorFrequency(27000000);
  pca9685.setPWMFreq((int)SERVO_HZ);
  delay(10);

  // ---- HURC / ESP-NOW bring-up (robust) ----
  WiFi.mode(WIFI_STA);
  WiFi.disconnect(true);
  WiFi.setSleep(false);

  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(HURC_CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);

  controller = new NetController(true);  // set true for now to confirm packets
  controller->controllerSetup();

  // Start at 270°
  currentUs = (uint16_t)US_AT_270_DEG;
  setAllUS(currentUs);

  Serial.println("Ready: A=zero, RB=forward, LB=backward, RT faster, LT slower.");
  Serial.printf("Locked to HURC_CHANNEL=%u\n", HURC_CHANNEL);
}

void loop() {
  // --- Read buttons ---
  const bool x  = controller->getX();
  const bool a  = controller->getA();
  const bool b = controller->getB();
  const bool lb = controller->getLb();
  const bool rb = controller->getRb();
  const bool lt = controller->getLt();
  const bool rt = controller->getRt();

  // OPTIONAL DEBUG: print input snapshot 4x/sec
  const uint32_t now = millis();
  if (now - lastDebugMs >= 250) {
    lastDebugMs = now;
    Serial.printf("A:%d LB:%d RB:%d LT:%d RT:%d  joy2:(%.2f, %.2f)\n",
                  a, lb, rb, lt, rt, controller->getJoy2X(), controller->getJoy2Y());
  }

  // --- A button: press -> immediate zero to 0° ---
  const bool xPressed = (x && !prevX);
  const bool aPressed = (a && !prevA);
  const bool bPressed = (b && !prevB);
  prevX = x;
  prevA = a;
  prevB = b;

  if (xPressed) {
    currentUs = (uint16_t)US_AT_0_DEG;
    setAllUS(currentUs);
  }
  if (aPressed) {
    currentUs = (uint16_t)US_AT_135_DEG;
    setAllUS(currentUs);
  }
  if (bPressed) {
    currentUs = (uint16_t)US_AT_270_DEG;
    setAllUS(currentUs);
  }

  // --- Triggers: hold to adjust speed (rate-limited) ---
  if (now - lastSpeedAdjustMs >= SPEED_ADJUST_REPEAT_MS) {
    if (rt && !lt) {
      if (speedStepUs + SPEED_STEP_DELTA <= SPEED_MAX_STEP_US) speedStepUs += SPEED_STEP_DELTA;
      else speedStepUs = SPEED_MAX_STEP_US;
      lastSpeedAdjustMs = now;
    } else if (lt && !rt) {
      if (speedStepUs > SPEED_MIN_STEP_US + SPEED_STEP_DELTA) speedStepUs -= SPEED_STEP_DELTA;
      else speedStepUs = SPEED_MIN_STEP_US;
      lastSpeedAdjustMs = now;
    }
  }

  // --- Bumpers: hold to move toward endpoints, updated at fixed cadence ---
  if (now - lastServoUpdateMs >= SERVO_UPDATE_MS) {
    lastServoUpdateMs = now;

    const uint16_t minUs = (uint16_t)US_AT_0_DEG;
    const uint16_t maxUs = (uint16_t)US_AT_270_DEG;

    if (rb && !lb) {
      const uint32_t next = (uint32_t)currentUs + (uint32_t)speedStepUs;
      currentUs = (next >= maxUs) ? maxUs : (uint16_t)next;
      setAllUS(currentUs);
    } else if (lb && !rb) {
      currentUs = (currentUs <= minUs + speedStepUs) ? minUs : (uint16_t)(currentUs - speedStepUs);
      setAllUS(currentUs);
    }
  }
}
