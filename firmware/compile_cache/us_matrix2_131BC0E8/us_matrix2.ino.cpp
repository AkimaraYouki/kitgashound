#include <Arduino.h>
#line 1 "/home/parksuho/.claude/jobs/9d937131/tmp/us_matrix2/us_matrix2.ino"
// 초음파 배선 대조 (12-06 핀): A) 적힌 TRIG 를 쏘고 적힌 ECHO 5 개 지켜봄  B) 적힌 ECHO 를 쏘고 적힌 TRIG 5 개 지켜봄 (뒤바뀜 확인)
const uint8_t TR[5] = {47, 51, 43, 35, 33};
const uint8_t EC[5] = {49, 53, 45, 37, 31};
volatile uint8_t *preg[5];
uint8_t pmask[5];
#line 6 "/home/parksuho/.claude/jobs/9d937131/tmp/us_matrix2/us_matrix2.ino"
void idle(const uint8_t *P, const char *tag);
#line 13 "/home/parksuho/.claude/jobs/9d937131/tmp/us_matrix2/us_matrix2.ino"
void phase(const uint8_t *F, const uint8_t *W, char tag);
#line 48 "/home/parksuho/.claude/jobs/9d937131/tmp/us_matrix2/us_matrix2.ino"
void setup();
#line 57 "/home/parksuho/.claude/jobs/9d937131/tmp/us_matrix2/us_matrix2.ino"
void loop();
#line 6 "/home/parksuho/.claude/jobs/9d937131/tmp/us_matrix2/us_matrix2.ino"
void idle(const uint8_t *P, const char *tag) {
  Serial.print(tag);
  for (uint8_t k = 0; k < 5; k++) { pinMode(P[k], INPUT_PULLUP); }
  delay(20);
  for (uint8_t k = 0; k < 5; k++) { Serial.print(','); Serial.print(digitalRead(P[k])); }
  Serial.println();
}
void phase(const uint8_t *F, const uint8_t *W, char tag) {
  for (uint8_t k = 0; k < 5; k++) {
    pinMode(W[k], INPUT_PULLUP);
    preg[k] = portInputRegister(digitalPinToPort(W[k])); pmask[k] = digitalPinToBitMask(W[k]);
  }
  for (uint8_t t = 0; t < 5; t++) {
    for (uint8_t k = 0; k < 5; k++) { pinMode(F[k], k == t ? OUTPUT : INPUT); if (k == t) digitalWrite(F[k], LOW); }
    delay(2);
    for (uint8_t rep = 0; rep < 2; rep++) {
      unsigned long rise[5] = {0}, fall[5] = {0};
      uint8_t prev[5];
      for (uint8_t e = 0; e < 5; e++) prev[e] = (*preg[e] & pmask[e]) != 0;
      digitalWrite(F[t], HIGH); delayMicroseconds(10); digitalWrite(F[t], LOW);
      unsigned long t0 = micros();
      while (micros() - t0 < 30000UL) {
        unsigned long dt = micros() - t0;
        for (uint8_t e = 0; e < 5; e++) {
          uint8_t n = (*preg[e] & pmask[e]) != 0;
          if (!prev[e] && n && !rise[e]) rise[e] = dt ? dt : 1;
          if (prev[e] && !n && rise[e] && !fall[e]) fall[e] = dt;
          prev[e] = n;
        }
      }
      Serial.print(tag); Serial.print(F[t]);
      for (uint8_t e = 0; e < 5; e++) {
        Serial.print(',');
        if (!rise[e]) Serial.print('-');
        else { Serial.print(rise[e]); Serial.print('/'); Serial.print(fall[e] ? (long)(fall[e] - rise[e]) : -1L); }
      }
      Serial.println();
      delay(70);
    }
    pinMode(F[t], INPUT);
  }
}
void setup() {
  Serial.begin(115200);
  delay(300);
  idle(EC, "IDLE_EC");
  idle(TR, "IDLE_TR");
  phase(TR, EC, 'A');
  phase(EC, TR, 'B');
  Serial.println(F("END"));
}
void loop() {}

