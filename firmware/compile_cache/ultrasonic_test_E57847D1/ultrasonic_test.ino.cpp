#include <Arduino.h>
#line 1 "/home/parksuho/Desktop/ultrasonic_test/ultrasonic_test.ino"
/*
  초음파 센서 (HC-SR04) 개별 거리 측정 — 아두이노 우노
  시리얼 모니터: 115200 bps (줄 끝 설정은 아무거나)

  배선: 센서마다 TRIG · ECHO 따로, VCC 는 5V, GND 는 공통
    1 front       TRIG D2   ECHO D3
    2 frontleft   TRIG D4   ECHO D5
    3 frontright  TRIG D6   ECHO D7
    4 left        TRIG D8   ECHO D9
    5 right       TRIG D10  ECHO D11
  센서 하나씩 시험할 때는 1 번 자리 (D2 · D3) 에 끼우고, 바꿔 끼우면서 1 번으로 재면 됩니다.

  명령 (시리얼 모니터에 입력)
    1~5   그 센서 하나만 계속 측정 (20 회마다 평균 · 최소 · 최대 · 응답 없음 횟수)
    a     다섯 개를 차례로 (한 번에 하나씩 쏴서 서로 간섭 없음)
    s     멈춤
    + -   측정 간격 늘리기 / 줄이기 (60–1000 ms)
    h     도움말
*/

const uint8_t N = 5;
const char *const NAME[N] = {"front", "frontleft", "frontright", "left", "right"};
const uint8_t TRIG[N] = {2, 4, 6, 8, 10};
const uint8_t ECHO[N] = {3, 5, 7, 9, 11};

const unsigned long ECHO_TIMEOUT_US = 25000UL;  // 에코가 이보다 길면 응답 없음 (약 4.3 m)
const float US_PER_CM = 58.3f;                  // 에코 왕복 시간 → cm (음속 343 m/s, 20 °C)
const uint8_t STAT_N = 20;                      // 이 횟수마다 요약 한 줄

int8_t sel = -2;            // 0~4 = 센서 하나, -1 = 다섯 개 차례로, -2 = 멈춤
unsigned int gapMs = 100;   // 측정 사이 간격 (60 ms 아래면 앞 초음파의 메아리가 섞일 수 있음)
unsigned long lastMs = 0;

// 센서 하나 모드 통계
uint8_t cnt = 0, miss = 0;
float sum = 0, mn = 0, mx = 0;

// 다섯 개 모드
uint8_t nextIdx = 0;
float roundCm[N];

#line 42 "/home/parksuho/Desktop/ultrasonic_test/ultrasonic_test.ino"
unsigned long ping(uint8_t i);
#line 51 "/home/parksuho/Desktop/ultrasonic_test/ultrasonic_test.ino"
void resetStats();
#line 58 "/home/parksuho/Desktop/ultrasonic_test/ultrasonic_test.ino"
void help();
#line 77 "/home/parksuho/Desktop/ultrasonic_test/ultrasonic_test.ino"
void measureOne(uint8_t i);
#line 118 "/home/parksuho/Desktop/ultrasonic_test/ultrasonic_test.ino"
void measureRound();
#line 132 "/home/parksuho/Desktop/ultrasonic_test/ultrasonic_test.ino"
void setup();
#line 144 "/home/parksuho/Desktop/ultrasonic_test/ultrasonic_test.ino"
void loop();
#line 42 "/home/parksuho/Desktop/ultrasonic_test/ultrasonic_test.ino"
unsigned long ping(uint8_t i) {
  digitalWrite(TRIG[i], LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG[i], HIGH);   // 10 us 펄스 → 센서가 40 kHz 8 번 쏨
  delayMicroseconds(10);
  digitalWrite(TRIG[i], LOW);
  return pulseIn(ECHO[i], HIGH, ECHO_TIMEOUT_US);   // 0 = 응답 없음
}

void resetStats() {
  cnt = miss = 0;
  sum = 0;
  mn = 1e9;
  mx = 0;
}

void help() {
  Serial.println();
  Serial.println(F("=== 초음파 센서 개별 측정 (HC-SR04, 우노) ==="));
  for (uint8_t i = 0; i < N; i++) {
    Serial.print(F("  "));
    Serial.print(i + 1);
    Serial.print(' ');
    Serial.print(NAME[i]);
    Serial.print(F("  TRIG D"));
    Serial.print(TRIG[i]);
    Serial.print(F("  ECHO D"));
    Serial.println(ECHO[i]);
  }
  Serial.println(F("명령: 1~5 센서 하나 계속 / a 다섯 개 차례로 / s 멈춤 / + - 간격 / h 도움말"));
  Serial.print(F("지금 간격 "));
  Serial.print(gapMs);
  Serial.println(F(" ms"));
}

void measureOne(uint8_t i) {
  unsigned long us = ping(i);
  Serial.print('[');
  Serial.print(i + 1);
  Serial.print(' ');
  Serial.print(NAME[i]);
  Serial.print(F("] "));
  if (us == 0) {
    miss++;
    Serial.println(F("응답 없음 (4.3 m 넘음, 너무 가까움, 또는 배선 확인)"));
  } else {
    float cm = us / US_PER_CM;
    sum += cm;
    if (cm < mn) mn = cm;
    if (cm > mx) mx = cm;
    Serial.print(cm, 1);
    Serial.print(F(" cm   (에코 "));
    Serial.print(us);
    Serial.println(F(" us)"));
  }
  if (++cnt >= STAT_N) {
    uint8_t ok = cnt - miss;
    Serial.print(F("  -- 최근 "));
    Serial.print(cnt);
    Serial.print(F(" 회: "));
    if (ok > 0) {
      Serial.print(F("평균 "));
      Serial.print(sum / ok, 1);
      Serial.print(F(" cm, 최소 "));
      Serial.print(mn, 1);
      Serial.print(F(", 최대 "));
      Serial.print(mx, 1);
      Serial.print(F(", "));
    }
    Serial.print(F("응답 없음 "));
    Serial.print(miss);
    Serial.println(F(" 회"));
    resetStats();
  }
}

void measureRound() {
  unsigned long us = ping(nextIdx);
  roundCm[nextIdx] = us ? us / US_PER_CM : -1;
  if (++nextIdx < N) return;
  nextIdx = 0;
  for (uint8_t i = 0; i < N; i++) {
    Serial.print(NAME[i]);
    Serial.print(' ');
    if (roundCm[i] < 0) Serial.print('-');
    else Serial.print(roundCm[i], 1);
    Serial.print(i < N - 1 ? F(" | ") : F("   (cm, - = 응답 없음)\n"));
  }
}

void setup() {
  Serial.begin(115200);
  for (uint8_t i = 0; i < N; i++) {
    pinMode(TRIG[i], OUTPUT);
    digitalWrite(TRIG[i], LOW);
    pinMode(ECHO[i], INPUT_PULLUP);   // 센서가 안 꽂혀 있으면 HIGH 로 떠서 '응답 없음' 으로 나옴 (꽂혀 있으면 센서가 직접 구동)
  }
  resetStats();
  help();
  Serial.println(F("1~5 또는 a 를 입력하면 측정을 시작합니다."));
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c >= '1' && c <= '5') {
      sel = c - '1';
      resetStats();
      Serial.print(F("→ "));
      Serial.print(sel + 1);
      Serial.print(' ');
      Serial.print(NAME[sel]);
      Serial.println(F(" 측정 시작"));
    } else if (c == 'a' || c == 'A') {
      sel = -1;
      nextIdx = 0;
      Serial.println(F("→ 다섯 개 차례로 측정"));
    } else if (c == 's' || c == 'S') {
      sel = -2;
      Serial.println(F("→ 멈춤"));
    } else if (c == '+' || c == '-') {
      if (c == '+' && gapMs <= 980) gapMs += 20;
      if (c == '-' && gapMs >= 80) gapMs -= 20;
      Serial.print(F("→ 간격 "));
      Serial.print(gapMs);
      Serial.println(F(" ms"));
    } else if (c == 'h' || c == 'H' || c == '?') {
      help();
    }
  }
  if (sel == -2 || millis() - lastMs < gapMs) return;
  lastMs = millis();
  if (sel >= 0) measureOne(sel);
  else measureRound();
}

