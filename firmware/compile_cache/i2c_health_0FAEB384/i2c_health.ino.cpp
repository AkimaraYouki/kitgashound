#include <Arduino.h>
#line 1 "/home/parksuho/.claude/jobs/9d937131/tmp/i2c_health/i2c_health.ino"
// I2C 건강 검사 (쓰기 없음): 0x40 · 0x68 에 주소만 불러 응답 횟수 · 오류 코드, 선 상태
#include <Wire.h>
uint16_t cnt[2][6];
#line 4 "/home/parksuho/.claude/jobs/9d937131/tmp/i2c_health/i2c_health.ino"
void setup();
#line 33 "/home/parksuho/.claude/jobs/9d937131/tmp/i2c_health/i2c_health.ino"
void loop();
#line 4 "/home/parksuho/.claude/jobs/9d937131/tmp/i2c_health/i2c_health.ino"
void setup() {
  Serial.begin(115200);
  delay(100);
  pinMode(20, INPUT_PULLUP); pinMode(21, INPUT_PULLUP); delay(5);
  Serial.print(F("LINES_IDLE SDA ")); Serial.print(digitalRead(20)); Serial.print(F(" SCL ")); Serial.println(digitalRead(21));
  Wire.begin();
  Wire.setWireTimeout(25000, true);
  const uint8_t A[2] = {0x40, 0x68};
  unsigned long t0 = millis();
  for (int n = 0; n < 300; n++) {
    for (uint8_t k = 0; k < 2; k++) {
      Wire.beginTransmission(A[k]);
      uint8_t e = Wire.endTransmission();
      if (e > 5) e = 4;
      cnt[k][e]++;
    }
    delay(5);
  }
  for (uint8_t k = 0; k < 2; k++) {
    Serial.print(F("ADDR 0x")); Serial.print(A[k], HEX);
    for (uint8_t e = 0; e < 6; e++) { Serial.print(','); Serial.print(cnt[k][e]); }
    Serial.println();
  }
  Serial.print(F("MS ")); Serial.println(millis() - t0);
  Wire.end();
  pinMode(20, INPUT_PULLUP); pinMode(21, INPUT_PULLUP); delay(5);
  Serial.print(F("LINES_AFTER SDA ")); Serial.print(digitalRead(20)); Serial.print(F(" SCL ")); Serial.println(digitalRead(21));
  Serial.println(F("END"));
}
void loop() {}

