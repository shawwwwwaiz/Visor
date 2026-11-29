#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Wire.h>
#include <ESP32Servo.h>

const int WIFI_CHANNEL = 1;

const int VISOR_PIN    = 13;
const int CLOSED_ANGLE = 0;
const int OPEN_ANGLE   = 90;

uint8_t gunMac[] = {0xC8, 0x85, 0x41, 0xE3, 0x63, 0xBC};

typedef struct __attribute__((packed)) {
  char tag[5];
  float yaw;
  float pitch;
} HeadPacket;

typedef struct __attribute__((packed)) {
  char tag[5];
  char cmd;
} VisorPacket;

struct IMU {
  int addr;
  float ax, ay, az, gx, gy, gz;
  float biasX, biasY, biasZ;
  float yaw, pitch;
};

IMU head = {0x68};
unsigned long lastTime = 0, lastSend = 0, lastPrint = 0;

Servo visorServo;
volatile char visorCmd = 0;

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

void moveVisor(char cmd) {
  if (cmd == 'o') {
    visorServo.write(OPEN_ANGLE);
    Serial.println("Visor OPEN");
  }
  if (cmd == 'c') {
    visorServo.write(CLOSED_ANGLE);
    Serial.println("Visor CLOSE");
  }
}

void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len != sizeof(VisorPacket)) return;

  VisorPacket p;
  memcpy(&p, data, sizeof(p));
  if (memcmp(p.tag, "VSOR", 4) != 0) return;

  visorCmd = p.cmd;
}

void setup() {
  Serial.begin(115200);
  delay(500);

  visorServo.setPeriodHertz(50);
  visorServo.attach(VISOR_PIN, 500, 2400);
  visorServo.write(CLOSED_ANGLE);

  Wire.begin(21, 22);
  setupIMU(head);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init FAILED");
  }
  esp_now_register_recv_cb(onRecv);

  esp_now_peer_info_t gun = {};
  memcpy(gun.peer_addr, gunMac, 6);
  gun.channel = 0;
  gun.encrypt = false;
  if (esp_now_add_peer(&gun) != ESP_OK) {
    Serial.println("Adding gun FAILED");
  }

  Serial.println("Head ready. Type o = open, c = close");
  lastTime = micros();
}

void loop() {
  if (visorCmd) {
    moveVisor(visorCmd);
    visorCmd = 0;
  }
  if (Serial.available()) moveVisor(Serial.read());

  unsigned long now = micros();
  if (now - lastTime < 5000) return;
  float dt = (now - lastTime) / 1000000.0;
  lastTime = now;

  updateIMU(head, dt);

  if (millis() - lastSend >= 20) {
    lastSend = millis();

    HeadPacket p;
    memcpy(p.tag, "HEAD", 5);
    p.yaw = head.yaw;
    p.pitch = head.pitch;
    esp_now_send(gunMac, (uint8_t *)&p, sizeof(p));
  }

  if (millis() - lastPrint >= 500) {
    lastPrint = millis();
    Serial.printf("yaw:%.1f pitch:%.1f\n", head.yaw, head.pitch);
  }
}