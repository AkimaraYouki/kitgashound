#include <Arduino.h>
#line 1 "/home/parksuho/.claude/jobs/9d937131/tmp/i2c_level/i2c_level.ino"
// 메가 I2C 선 상태: SDA 20, SCL 21 이 HIGH 여야 정상 (보드의 10k 풀업)
#line 2 "/home/parksuho/.claude/jobs/9d937131/tmp/i2c_level/i2c_level.ino"
void setup();
#line 7 "/home/parksuho/.claude/jobs/9d937131/tmp/i2c_level/i2c_level.ino"
void loop();
#line 2 "/home/parksuho/.claude/jobs/9d937131/tmp/i2c_level/i2c_level.ino"
void setup() {
  Serial.begin(115200);
  pinMode(20, INPUT_PULLUP);
  pinMode(21, INPUT_PULLUP);
}
void loop() {
  Serial.print(F("SDA20 "));
  Serial.print(digitalRead(20));
  Serial.print(F("  SCL21 "));
  Serial.print(digitalRead(21));
  Serial.print(F("  (내부 풀업 켬, 1 = HIGH)"));
  Serial.println();
  delay(300);
}

