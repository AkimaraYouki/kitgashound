#include <Arduino.h>
#line 1 "/home/parksuho/.claude/jobs/9d937131/tmp/pca_dump/pca_dump.ino"
// PCA9685 레지스터 읽기만 (쓰기 없음): MODE1 MODE2 PRESCALE + 채널 16 개 ON/OFF
#include <Wire.h>
uint16_t fails = 0;
#line 4 "/home/parksuho/.claude/jobs/9d937131/tmp/pca_dump/pca_dump.ino"
uint8_t rd(uint8_t reg);
#line 13 "/home/parksuho/.claude/jobs/9d937131/tmp/pca_dump/pca_dump.ino"
void setup();
#line 30 "/home/parksuho/.claude/jobs/9d937131/tmp/pca_dump/pca_dump.ino"
void loop();
#line 4 "/home/parksuho/.claude/jobs/9d937131/tmp/pca_dump/pca_dump.ino"
uint8_t rd(uint8_t reg) {                       // 정지 신호 뒤 읽기 (Adafruit 방식), 3 번까지 다시
  for (uint8_t t = 0; t < 3; t++) {
    Wire.beginTransmission(0x40); Wire.write(reg);
    if (Wire.endTransmission() == 0 && Wire.requestFrom((uint8_t)0x40, (uint8_t)1) == 1) return Wire.read();
    fails++;
    delay(2);
  }
  return 0xEE;
}
void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setWireTimeout(25000, true);
  delay(200);
  Serial.print(F("MODE1 ")); Serial.print(rd(0x00), HEX);
  Serial.print(F(" MODE2 ")); Serial.print(rd(0x01), HEX);
  Serial.print(F(" PRESCALE ")); Serial.println(rd(0xFE));
  for (uint8_t c = 0; c < 16; c++) {
    uint8_t b = 0x06 + 4 * c;
    Serial.print(F("CH,")); Serial.print(c);
    for (uint8_t k = 0; k < 4; k++) { Serial.print(','); Serial.print(rd(b + k)); }
    Serial.println();
  }
  Serial.print(F("FAILS ")); Serial.println(fails);
  Serial.println(F("END"));
}
void loop() {}

