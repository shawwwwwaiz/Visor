#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_mac.h>
#include <Wire.h>
#include <ESP32Servo.h>

const int WIFI_CHANNEL = 1;

const int PIN_ENA  = 14;
const int PIN_IN1  = 27;
const int PIN_IN2  = 26;
const int LED      = 2;
const int PAN_PIN  = 16;
const int TILT_PIN = 17;

const int KICK_SPEED = 255;
const int RUN_SPEED  = 150;
const unsigned long KICK_MS = 150;
const unsigned long FIRE_MS = 1500;

typedef struct __attribute__((packed)) {
  char tag[5];
  uint16_t seq;
} FirePacket;

typedef struct __attribute__((packed)) {
  char tag[5];
  float yaw;
  float pitch;
} HeadPacket;

volatile bool fireRequest = false;
uint16_t lastSeq = 0;
bool haveLastSeq = false;
unsigned long lastSeqTime = 0;

bool firing = false;
bool kicked = false;
unsigned long fireStart = 0;

volatile float headYaw = 0, headPitch = 0;
volatile unsigned long lastHeadTime = 0;
bool tracking = false;

struct IMU {
  int addr;
  float ax, ay, az, gx, gy, gz;
  float biasX, biasY, biasZ;
  float yaw, pitch;
};

IMU body = {0x68};

Servo panServo, tiltServo;
ESP32PWM motorPwm;
float pan = 90, tilt = 90;
float yawZero = 0, pitchZero = 0;
unsigned long lastTime = 0;
unsigned long lastPrint = 0;

void setMotorSpeed(int speed) {
  motorPwm.writeScaled(speed / 255.0);
}

void motorStart() {
  digitalWrite(PIN_IN1, HIGH);
  digitalWrite(PIN_IN2, LOW);
  setMotorSpeed(KICK_SPEED);
  digitalWrite(LED, HIGH);

  firing = true;
  kicked = false;
  fireStart = millis();
  Serial.println("FIRE");
}

void motorStop() {
  setMotorSpeed(0);
  digitalWrite(PIN_IN1, LOW);
  digitalWrite(PIN_IN2, LOW);
  digitalWrite(LED, LOW);

  firing = false;
  Serial.println("STOP");
}

int16_t read16() {
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  return (hi << 8) | lo;
}

void readIMU(IMU &m) {
  Wire.beginTransmission(m.addr);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(m.addr, 14);

  m.ax = read16() / 16384.0;
  m.ay = read16() / 16384.0;
  m.az = read16() / 16384.0;
  read16();
  m.gx = read16() / 65.5 - m.biasX;
  m.gy = read16() / 65.5 - m.biasY;
  m.gz = read16() / 65.5 - m.biasZ;
}

float accelPitch(IMU &m) {
  return atan2(m.ax, sqrt(m.ay * m.ay + m.az * m.az)) * 57.3;
}

void setupIMU(IMU &m) {
  Wire.beginTransmission(m.addr);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission();

  Wire.beginTransmission(m.addr);
  Wire.write(0x1A);
  Wire.write(0x03);
  Wire.endTransmission();

  Wire.beginTransmission(m.addr);
  Wire.write(0x1B);
  Wire.write(0x08);
  Wire.endTransmission();
  delay(100);

  float sx = 0, sy = 0, sz = 0;
  for (int i = 0; i < 500; i++) {
    readIMU(m);
    sx += m.gx; sy += m.gy; sz += m.gz;
    delay(3);
  }
  m.biasX = sx / 500;
  m.biasY = sy / 500;
  m.biasZ = sz / 500;

  readIMU(m);
  m.pitch = accelPitch(m);
}

void updateIMU(IMU &m, float dt) {
  readIMU(m);

  if (fabs(m.gz) > 0.3) m.yaw += m.gz * dt;
  m.pitch = 0.98 * (m.pitch - m.gy * dt) + 0.02 * accelPitch(m);
}

void trackHead() {
  if (millis() - lastHeadTime > 1000) {
    tracking = false;
    return;
  }

  if (!tracking) {
    yawZero = headYaw - body.yaw;
    pitchZero = headPitch - body.pitch;
    tracking = true;
    Serial.println("Head connected - centered");
  }

  float yaw = headYaw - body.yaw - yawZero;
  float pitch = headPitch - body.pitch - pitchZero;

  pan = 0.8 * pan + 0.2 * constrain(90 + yaw, 20.0, 160.0);
  tilt = 0.8 * tilt + 0.2 * constrain(90 + pitch, 60.0, 120.0);

  panServo.write(pan);
  tiltServo.write(tilt);
}

void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len == sizeof(HeadPacket)) {
    HeadPacket h;
    memcpy(&h, data, sizeof(h));
    if (memcmp(h.tag, "HEAD", 4) != 0) return;

    headYaw = h.yaw;
    headPitch = h.pitch;
    lastHeadTime = millis();
    return;
  }

  if (len != sizeof(FirePacket)) return;

  FirePacket p;
  memcpy(&p, data, sizeof(p));
  if (memcmp(p.tag, "FIRE", 4) != 0) return;

  unsigned long now = millis();
  if (haveLastSeq && p.seq == lastSeq && now - lastSeqTime < 1000) return;

  lastSeq = p.seq;
  haveLastSeq = true;
  lastSeqTime = now;
  fireRequest = true;
}

void setup() {
  pinMode(PIN_ENA, OUTPUT);
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(LED, OUTPUT);
  digitalWrite(PIN_ENA, LOW);
  digitalWrite(PIN_IN1, LOW);
  digitalWrite(PIN_IN2, LOW);

  Serial.begin(115200);
  delay(500);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);
  motorPwm.attachPin(PIN_ENA, 1000, 8);
  motorStop();

  panServo.setPeriodHertz(50);
  tiltServo.setPeriodHertz(50);
  panServo.attach(PAN_PIN, 500, 2400);
  tiltServo.attach(TILT_PIN, 500, 2400);
  panServo.write(90);
  tiltServo.write(90);

  Wire.begin(21, 22);
  setupIMU(body);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init FAILED");
    while (true) delay(1000);
  }
  esp_now_register_recv_cb(onRecv);

  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_WIFI_STA);
  Serial.println("\nGun ready. Paste this line into the ARM/HEAD code:");
  Serial.printf("uint8_t gunMac[] = {0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X};\n",
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  Serial.println("Type f to test-fire, z to re-center.");

  lastTime = micros();
}

void loop() {
  if (fireRequest) {
    fireRequest = false;
    if (!firing) motorStart();
    else fireStart = millis();
  }

  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'f' && !firing) motorStart();
    if (c == 'z') tracking = false;
  }

  if (firing) {
    unsigned long t = millis() - fireStart;

    if (!kicked && t >= KICK_MS) {
      setMotorSpeed(RUN_SPEED);
      kicked = true;
    }
    if (t >= FIRE_MS) motorStop();
  }

  unsigned long now = micros();
  if (now - lastTime >= 5000) {
    float dt = (now - lastTime) / 1000000.0;
    lastTime = now;

    updateIMU(body, dt);
    trackHead();
  }

  if (millis() - lastPrint >= 500) {
    lastPrint = millis();
    Serial.printf("head yaw:%.1f pitch:%.1f | body yaw:%.1f pitch:%.1f | last head msg %lu ms ago | tracking:%d\n",
                  headYaw, headPitch, body.yaw, body.pitch, millis() - lastHeadTime, tracking);
  }
}