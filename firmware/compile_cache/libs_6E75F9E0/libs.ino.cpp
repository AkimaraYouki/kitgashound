#line 1 "/home/parksuho/.claude/jobs/9d937131/tmp/memsize/libs/libs.ino"
#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include "BluetoothSerial.h"
BluetoothSerial bt;
Preferences pr;
#line 7 "/home/parksuho/.claude/jobs/9d937131/tmp/memsize/libs/libs.ino"
void setup();
#line 14 "/home/parksuho/.claude/jobs/9d937131/tmp/memsize/libs/libs.ino"
void loop();
#line 7 "/home/parksuho/.claude/jobs/9d937131/tmp/memsize/libs/libs.ino"
void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);
  bt.begin("x");
  pr.begin("x", false);
  ledcAttach(25, 1000, 10);
}
void loop() {
  if (bt.available()) Serial.write(bt.read());
  Wire.beginTransmission(0x68); Wire.endTransmission();
  pr.putInt("a", millis());
}

