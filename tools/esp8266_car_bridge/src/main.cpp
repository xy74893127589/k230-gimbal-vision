#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <ESP8266mDNS.h>
#include <SoftwareSerial.h>

#include "wifi_secrets.h"

namespace {

constexpr uint16_t kTcpPort = 3333;
constexpr uint32_t kUartBaud = 115200;
constexpr uint32_t kWifiRetryMs = 5000;
constexpr int kCarRxPin = 4;  // GPIO4/D2 <- G3507 PA21/UART2 TX
constexpr int kCarTxPin = 5;  // GPIO5/D1 -> G3507 PA22/UART2 RX

WiFiServer server(kTcpPort);
WiFiClient client;
SoftwareSerial carSerial(kCarRxPin, kCarTxPin);
uint32_t lastWifiAttemptMs;
bool mdnsStarted;

void connectWifi() {
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setSleepMode(WIFI_NONE_SLEEP);
  WiFi.setAutoReconnect(true);
  WiFi.begin(CAR_WIFI_SSID, CAR_WIFI_PASSWORD);
  lastWifiAttemptMs = millis();
}

void announceNetwork() {
  if (WiFi.status() != WL_CONNECTED || mdnsStarted) return;
  mdnsStarted = MDNS.begin("car-tune");
  if (mdnsStarted) MDNS.addService("nuedc-car", "tcp", kTcpPort);
  Serial.print(F("WiFi connected, IP: "));
  Serial.println(WiFi.localIP());
  Serial.println(F("TCP: car-tune.local:3333"));
}

void acceptClient() {
  if (client && client.connected()) return;
  if (client) client.stop();
  client = server.accept();
  if (client) {
    client.setNoDelay(true);
    Serial.println(F("Tuning client connected"));
  }
}

void bridgeTraffic() {
  uint8_t buffer[192];

  while (client && client.connected() && client.available()) {
    size_t count = client.read(buffer, sizeof(buffer));
    if (count > 0) carSerial.write(buffer, count);
    yield();
  }
  while (carSerial.available()) {
    size_t available = static_cast<size_t>(carSerial.available());
    size_t count = carSerial.readBytes(
        buffer, min(available, sizeof(buffer)));
    if (client && client.connected() && count > 0) client.write(buffer, count);
    yield();
  }
}

}  // namespace

void setup() {
  Serial.begin(115200);
  carSerial.begin(kUartBaud);
  connectWifi();
  server.begin();
  server.setNoDelay(true);
  Serial.println();
  Serial.println(F("2025E car tuning bridge ready"));
  Serial.print(F("WiFi: "));
  Serial.println(CAR_WIFI_SSID);
  Serial.println(F("GPIO5 TX -> G3507 PA22, GPIO4 RX <- G3507 PA21"));
}

void loop() {
  const uint32_t now = millis();
  if (WiFi.status() != WL_CONNECTED &&
      now - lastWifiAttemptMs >= kWifiRetryMs) {
    if (client) client.stop();
    mdnsStarted = false;
    WiFi.disconnect();
    WiFi.begin(CAR_WIFI_SSID, CAR_WIFI_PASSWORD);
    lastWifiAttemptMs = now;
  }
  announceNetwork();
  acceptClient();
  bridgeTraffic();
  if (mdnsStarted) MDNS.update();
  delay(1);
}
