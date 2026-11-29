#include <ESP32Servo.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

#define SERVO_PIN     18
#define LASER_PIN     25
#define SERVO_BUTTON   4
#define LASER_BUTTON  32
#define FIRE_BUTTON   33

#define WIFI_CHANNEL   1

uint8_t gunMac[] = {0xC8, 0x85, 0x41, 0xE3, 0x63, 0xBC};

typedef struct __attribute__((packed)) {
  char tag[5];
  uint16_t seq;
} FirePacket;

uint16_t fireSeq = 0;

Servo flapServo;
bool flapUp  = false;
bool laserOn = false;

void waitForRelease(int pin) {
  delay(50);
  while (digitalRead(pin) == LOW) { }
  delay(50);
}

void moveFlap() {
  flapUp = !flapUp;
  if (flapUp) {
    flapServo.write(90);
    Serial.println("Flap up");
  } else {
    digitalWrite(LASER_PIN, LOW);
    laserOn = false;
    flapServo.write(0);
    Serial.println("Flap down");
  }
}

void switchLaser() {
  laserOn = !laserOn;
  digitalWrite(LASER_PIN, laserOn);
  Serial.println(laserOn ? "Laser on" : "Laser off");
}

void sendFire() {
  fireSeq++;

  FirePacket p;
  memcpy(p.tag, "FIRE", 5);
  p.seq = fireSeq;

  for (int i = 0; i < 3; i++) {
    esp_now_send(gunMac, (uint8_t *)&p, sizeof(p));
    delay(20);
  }
  Serial.printf("FIRE sent to gun (press %u)\n", fireSeq);
}

void setup() {
  Serial.begin(115200);

  pinMode(SERVO_BUTTON, INPUT_PULLUP);
  pinMode(LASER_BUTTON, INPUT_PULLUP);
  pinMode(FIRE_BUTTON,  INPUT_PULLUP);
  pinMode(LASER_PIN, OUTPUT);
  digitalWrite(LASER_PIN, LOW);

  ESP32PWM::allocateTimer(0);
  flapServo.setPeriodHertz(50);
  flapServo.attach(SERVO_PIN, 500, 2400);
  flapServo.write(0);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init FAILED");
  }

  esp_now_peer_info_t gun = {};
  memcpy(gun.peer_addr, gunMac, 6);
  gun.channel = 0;
  gun.encrypt = false;
  if (esp_now_add_peer(&gun) != ESP_OK) {
    Serial.println("Adding gun FAILED - did you paste gunMac?");
  }

  Serial.println("Arm ready");
}

void loop() {
  if (digitalRead(SERVO_BUTTON) == LOW) {
    moveFlap();
    waitForRelease(SERVO_BUTTON);
  }

  if (digitalRead(LASER_BUTTON) == LOW) {
    switchLaser();
    waitForRelease(LASER_BUTTON);
  }

  if (digitalRead(FIRE_BUTTON) == LOW) {
    sendFire();
    waitForRelease(FIRE_BUTTON);
  }

  if (Serial.available()) {
    char c = Serial.read();
    if (c == '1') moveFlap();
    if (c == '2') switchLaser();
    if (c == '3') sendFire();
  }
}