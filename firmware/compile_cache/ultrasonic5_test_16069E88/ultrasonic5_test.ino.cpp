#include <Arduino.h>
#line 1 "/home/parksuho/Desktop/ultrasonic5_test/ultrasonic5_test.ino"
// 초음파 5개 작동 확인 (메가). 시리얼 모니터 9600
const char* NAME[5] = {"F", "FL", "FR", "L", "R"};
const uint8_t TRIG[5] = {47, 51, 43, 35, 39};
const uint8_t ECHO[5] = {49, 53, 45, 37, 41};

#line 6 "/home/parksuho/Desktop/ultrasonic5_test/ultrasonic5_test.ino"
float ping(uint8_t i);
#line 14 "/home/parksuho/Desktop/ultrasonic5_test/ultrasonic5_test.ino"
void setup();
#line 20 "/home/parksuho/Desktop/ultrasonic5_test/ultrasonic5_test.ino"
void loop();
#line 6 "/home/parksuho/Desktop/ultrasonic5_test/ultrasonic5_test.ino"
float ping(uint8_t i) {
  digitalWrite(TRIG[i], LOW); delayMicroseconds(4);
  digitalWrite(TRIG[i], HIGH); delayMicroseconds(10);
  digitalWrite(TRIG[i], LOW);
  unsigned long us = pulseIn(ECHO[i], HIGH, 25000);
  return us ? us / 58.0 : -1;
}

void setup() {
  Serial.begin(9600);
  for (int i = 0; i < 5; i++) { pinMode(TRIG[i], OUTPUT); digitalWrite(TRIG[i], LOW); pinMode(ECHO[i], INPUT); }
  Serial.println(F("초음파 5개 시험 (cm, - = 응답 없음)"));
}

void loop() {
  for (int i = 0; i < 5; i++) {
    float d = ping(i);
    Serial.print(NAME[i]); Serial.print(": ");
    if (d < 0) Serial.print("-"); else Serial.print(d, 1);
    Serial.print("\t");
    delay(60);
  }
  Serial.println();
  delay(200);
}

