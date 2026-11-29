#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

const int WIFI_CHANNEL = 1;

uint8_t broadcastMac[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

typedef struct __attribute__((packed)) {
  char tag[5];
  char cmd;
} VisorPacket;

void sendVisor(char cmd) {
  VisorPacket p;
  memcpy(p.tag, "VSOR", 5);
  p.cmd = cmd;

  for (int i = 0; i < 3; i++) {
    esp_now_send(broadcastMac, (uint8_t *)&p, sizeof(p));
    delay(20);
  }
  Serial.println(cmd == 'o' ? "Sent OPEN" : "Sent CLOSE");
}

void setup() {
  Serial.begin(115200);
  delay(500);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init FAILED");
  }

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, broadcastMac, 6);
  peer.channel = 0;
  peer.encrypt = false;
  esp_now_add_peer(&peer);

  Serial.println("Bridge ready. Type o = open, c = close");
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'o' || c == 'c') sendVisor(c);
  }
}