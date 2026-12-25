#line 1 "/home/parksuho/.claude/jobs/9d937131/tmp/memsize/libs2/libs2.ino"
#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <WiFi.h>
#include "BluetoothSerial.h"
WiFiServer server(3333);
WiFiClient cli;
BluetoothSerial bt;
Preferences pr;
#line 10 "/home/parksuho/.claude/jobs/9d937131/tmp/memsize/libs2/libs2.ino"
void setup();
#line 19 "/home/parksuho/.claude/jobs/9d937131/tmp/memsize/libs2/libs2.ino"
void loop();
#line 10 "/home/parksuho/.claude/jobs/9d937131/tmp/memsize/libs2/libs2.ino"
void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_AP); WiFi.softAP("x", "12345678");
  server.begin();
  bt.begin("x");
  Wire.begin(21, 22);
  pr.begin("x", false);
  ledcAttach(25, 1000, 10);
}
void loop() {
  if (server.hasClient()) cli = server.accept();
  if (cli && cli.connected() && cli.available()) Serial.write(cli.read());
  if (bt.available()) Serial.write(bt.read());
  bt.println(WiFi.softAPIP().toString());
  Wire.beginTransmission(0x68); Wire.endTransmission();
  pr.putInt("a", millis());
}

