#include <Arduino.h>
#line 1 "/home/parksuho/.claude/jobs/9d937131/tmp/i2c_diag/i2c_diag.ino"
// I2C 진단 (우노): SDA A4 · SCL A5 의 전압 (내부 풀업 켠 채) + I2C 찾기 (시간 제한 25 ms)
#include <Wire.h>
#if defined(__AVR_ATmega2560__)
const uint8_t PSDA = 20, PSCL = 21;
#else
const uint8_t PSDA = A4, PSCL = A5;
#endif
#line 8 "/home/parksuho/.claude/jobs/9d937131/tmp/i2c_diag/i2c_diag.ino"
void setup();
#line 9 "/home/parksuho/.claude/jobs/9d937131/tmp/i2c_diag/i2c_diag.ino"
void loop();
#line 8 "/home/parksuho/.claude/jobs/9d937131/tmp/i2c_diag/i2c_diag.ino"
void setup() { Serial.begin(115200); }
void loop() {
  Wire.end();
  pinMode(PSDA, INPUT_PULLUP);
  pinMode(PSCL, INPUT_PULLUP);
  delay(5);
  Serial.print(F("SDA "));
  Serial.print(digitalRead(PSDA));
#if !defined(__AVR_ATmega2560__)
  Serial.print(F(" ("));
  Serial.print(analogRead(PSDA) * 5.0 / 1023, 2);
  Serial.print(F(" V)"));
#endif
  Serial.print(F("  SCL "));
  Serial.print(digitalRead(PSCL));
#if !defined(__AVR_ATmega2560__)
  Serial.print(F(" ("));
  Serial.print(analogRead(PSCL) * 5.0 / 1023, 2);
  Serial.print(F(" V)"));
#endif
#if !defined(__AVR_ATmega2560__)
  Serial.print(F("  A0(PCA VCC?) "));
  Serial.print(analogRead(A0) * 5.0 / 1023, 2);
  Serial.print(F(" V"));
#endif
  Wire.begin();
  Wire.setWireTimeout(25000, true);
  unsigned long t0 = millis();
  Serial.print(F("  | I2C:"));
  uint8_t n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { Serial.print(F(" 0x")); if (a < 16) Serial.print('0'); Serial.print(a, HEX); n++; }
  }
  if (!n) Serial.print(F(" 없음"));
  Serial.print(F("  ("));
  Serial.print(millis() - t0);
  Serial.println(F(" ms)"));
  delay(700);
}

