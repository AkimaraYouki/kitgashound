#include <Arduino.h>
#line 1 "/home/parksuho/.claude/jobs/9d937131/tmp/us_matrix/us_matrix.ino"
// 초음파 배선 대조: TRIG 30 32 34 36 38 을 하나씩 쏘고 ECHO A8–A12 (포트 K 0–4) 중 어디에 펄스가 오는지
const uint8_t TRIG[5] = {30, 32, 34, 36, 38};
const uint8_t ECHO[5] = {A8, A9, A10, A11, A12};
#line 4 "/home/parksuho/.claude/jobs/9d937131/tmp/us_matrix/us_matrix.ino"
void setup();
#line 39 "/home/parksuho/.claude/jobs/9d937131/tmp/us_matrix/us_matrix.ino"
void loop();
#line 4 "/home/parksuho/.claude/jobs/9d937131/tmp/us_matrix/us_matrix.ino"
void setup() {
  Serial.begin(115200);
  for (uint8_t k = 0; k < 5; k++) { pinMode(TRIG[k], OUTPUT); digitalWrite(TRIG[k], LOW); pinMode(ECHO[k], INPUT_PULLUP); }
  delay(300);
  Serial.print(F("IDLE"));
  for (uint8_t k = 0; k < 5; k++) { Serial.print(','); Serial.print(digitalRead(ECHO[k])); Serial.print(':'); Serial.print(analogRead(ECHO[k]) * 5.0 / 1023, 2); }
  Serial.println();
  for (uint8_t t = 0; t < 5; t++) {
    for (uint8_t rep = 0; rep < 3; rep++) {
      unsigned long rise[5] = {0, 0, 0, 0, 0}, fall[5] = {0, 0, 0, 0, 0};
      uint8_t prev = PINK & 0x1F;
      digitalWrite(TRIG[t], HIGH); delayMicroseconds(10); digitalWrite(TRIG[t], LOW);
      unsigned long t0 = micros();
      while (micros() - t0 < 30000UL) {
        uint8_t now = PINK & 0x1F;
        unsigned long dt = micros() - t0;
        for (uint8_t e = 0; e < 5; e++) {
          bool p = prev >> e & 1, n = now >> e & 1;
          if (!p && n && !rise[e]) rise[e] = dt ? dt : 1;
          if (p && !n && rise[e] && !fall[e]) fall[e] = dt;
        }
        prev = now;
      }
      Serial.print(F("T")); Serial.print(TRIG[t]);
      for (uint8_t e = 0; e < 5; e++) {
        Serial.print(',');
        if (!rise[e]) Serial.print('-');
        else { Serial.print(rise[e]); Serial.print('/'); Serial.print(fall[e] ? (long)(fall[e] - rise[e]) : -1L); }
      }
      Serial.println();
      delay(70);
    }
  }
  Serial.println(F("END"));
}
void loop() {}

