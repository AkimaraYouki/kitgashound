// servo_zero_assembly — MG996R 다리 서보 조립용 영점 맞추기 (아두이노 우노)
//
// 서보 출력은 핀 하나 (기본 D9). 서보를 하나씩 꽂아 가며 맞춘다: 관절 고르기 → 출력 꺼짐 → 그 서보 꽂기 → z → 혼 끼우기.
// 조립 자세 = URDF 영점: 모든 관절 0° (다리를 편 상태, 허벅지·정강이가 일자로 수직 아래).
// 관절 이름·제한 = robot/robot.urdf (src_exports/export16) 그대로. 제한 폭이 모두 180° 라서
//   서보 500 us ~ 2500 us = URDF 아래 제한 ~ 위 제한, 서보 가운데 1500 us = 제한의 가운데.
// 방향·미세 보정은 관절마다 따로 EEPROM 에 저장 (서보마다 다르니까). 시리얼 모니터 115200, 줄 끝 "새 줄(NL)", help 입력.
//
// 방향 (URDF 각 관절 축 기준, 왼쪽은 축이 반대라 같은 + 가 반대로 움직임)
//   오른쪽 고관절 + = 무릎이 앞으로,  오른쪽 무릎 + = 발이 앞으로 (무릎 접힘)
//   왼쪽   고관절 + = 무릎이 뒤로,    왼쪽   무릎 - = 발이 앞으로 (무릎 접힘)
//
// 배선: 서보 신호(주황) → D9, 서보 전원(빨강·갈색)은 따로 5–6 V 2 A 이상, 그 GND 를 우노 GND 와 연결.
//       우노 5V 로 MG996R 을 돌리면 움직일 때 전압이 떨어져 우노가 리셋될 수 있음.

#include <Servo.h>
#include <EEPROM.h>

#define USE_PCA9685 0          // 1 이면 D9 대신 PCA9685 (I2C 0x40, SDA A4 · SCL A5) 의 채널 하나로 출력
const uint8_t SERVO_PIN = 9;   // USE_PCA9685 0 일 때
const uint8_t PCA_CH = 0;      // USE_PCA9685 1 일 때

const float US_PER_DEG = 2000.0 / 180.0;     // MG996R: 500–2500 us 가 약 180°
const int US_MIN = 500, US_MAX = 2500;
const float MOVE_DEG_PER_S = 90.0;            // 혼 끼운 뒤 천천히 움직이는 속도

struct Joint {
  const char *urdf;  // URDF 관절 이름
  const char *ab;    // 약자 (앞 f / 뒤 t, 고관절 h / 무릎 k, 오른 r / 왼 l)
  const char *ko;
  int8_t side;       // 오른쪽 +1, 왼쪽 -1 (펌웨어 관절각 = side × URDF 각)
  bool knee;
  int16_t lo, hi;    // URDF 제한 [deg]
};

// 순서 = 펌웨어 관절 순서 (FL 고관절·무릎, FR, BL, BR)
const Joint J[8] = {
  {"front_hip_left",   "fhl", "앞왼 고관절",   -1, false, -90, 90},
  {"front_knee_left",  "fkl", "앞왼 무릎",     -1, true, -180, 0},
  {"front_hip_right",  "fhr", "앞오른 고관절", +1, false, -90, 90},
  {"front_knee_right", "fkr", "앞오른 무릎",   +1, true, -45, 135},
  {"tail_hip_left",    "thl", "뒤왼 고관절",   -1, false, -90, 90},   // URDF 에는 front_hip_left 로 이름이 겹쳐 있음
  {"tail_knee_left",   "tkl", "뒤왼 무릎",     -1, true, -180, 0},    // URDF 에는 front_knee_left 로 이름이 겹쳐 있음
  {"tail_hip_right",   "thr", "뒤오른 고관절", +1, false, -90, 90},
  {"tail_knee_right",  "tkr", "뒤오른 무릎",   +1, true, 0, 180},
};

int8_t sgn[8];          // 펄스 방향: URDF + 로 갈 때 펄스가 늘면 +1
int16_t trim[8];        // 미세 보정 [us]
int sel = -1;           // 지금 꽂힌 서보의 관절
float cur = NAN;        // 지금 명령한 URDF 관절각, NAN = 출력 꺼짐

// ---------------------------------------------------------------- 출력 (핀 하나)
#if USE_PCA9685
#include <Wire.h>
const uint8_t PCA_ADDR = 0x40;
void pcaWrite(uint8_t reg, uint8_t v) { Wire.beginTransmission(PCA_ADDR); Wire.write(reg); Wire.write(v); Wire.endTransmission(); }
void outBegin() {
  Wire.begin();
  pcaWrite(0x00, 0x10); pcaWrite(0xFE, 121);                     // 50 Hz: 25 MHz / (4096 · 50) − 1
  pcaWrite(0x00, 0x20); delay(1); pcaWrite(0x00, 0xA0); pcaWrite(0x01, 0x04);
}
void outUs(int us) {
  uint16_t t = (uint16_t)((long)us * 4096L / 20000L);
  Wire.beginTransmission(PCA_ADDR);
  Wire.write(0x06 + 4 * PCA_CH); Wire.write(0); Wire.write(0); Wire.write(t & 0xFF); Wire.write(t >> 8);
  Wire.endTransmission();
}
void outOff() {
  Wire.beginTransmission(PCA_ADDR);
  Wire.write(0x06 + 4 * PCA_CH); Wire.write(0); Wire.write(0); Wire.write(0); Wire.write(0x10);
  Wire.endTransmission();
}
#else
Servo sv;
void outBegin() {}
void outUs(int us) {
  if (!sv.attached()) {                              // 붙이기 전에 값을 넣어 둬야 첫 펄스가 기본 1500 us 로 튀지 않음
    sv.writeMicroseconds(us);                        // (붙이기 전엔 544–2400 으로 잘려서 붙인 뒤 한 번 더 씀)
    sv.attach(SERVO_PIN, US_MIN, US_MAX);
  }
  sv.writeMicroseconds(us);
}
void outOff() { if (sv.attached()) sv.detach(); }   // 펄스 끊김 = 서보 힘 빠짐
#endif

// ---------------------------------------------------------------- EEPROM (관절마다 방향·보정)
const uint8_t EE_MAGIC = 0x5C;
void saveEe() {
  EEPROM.update(0, EE_MAGIC);
  for (int i = 0; i < 8; i++) { EEPROM.update(1 + i, (uint8_t)sgn[i]); EEPROM.put(20 + 2 * i, trim[i]); }
}
void defaults() { for (int i = 0; i < 8; i++) { sgn[i] = -1; trim[i] = 0; } }
void loadEe() {
  defaults();
  if (EEPROM.read(0) != EE_MAGIC) return;
  for (int i = 0; i < 8; i++) {
    int8_t s = (int8_t)EEPROM.read(1 + i);
    int16_t t;
    EEPROM.get(20 + 2 * i, t);
    if (s == 1 || s == -1) sgn[i] = s;
    if (t >= -300 && t <= 300) trim[i] = t;
  }
}

// ---------------------------------------------------------------- 관절각 ↔ 펄스
float mid(int i) { return (J[i].lo + J[i].hi) * 0.5; }
int usOf(int i, float deg) {
  long us = lround(1500 + trim[i] + sgn[i] * (deg - mid(i)) * US_PER_DEG);
  if (us < US_MIN) us = US_MIN;
  if (us > US_MAX) us = US_MAX;
  return (int)us;
}
void writeDeg(float deg) { outUs(usOf(sel, deg)); cur = deg; }
void off() { outOff(); cur = NAN; }

bool clampDeg(int i, float &deg) {
  if (deg < J[i].lo) { deg = J[i].lo; return true; }
  if (deg > J[i].hi) { deg = J[i].hi; return true; }
  return false;
}

// 천천히 이동. 시리얼로 아무 글자나 오면 멈춤. 반환: 끝까지 갔으면 true
bool moveTo(float target) {
  if (isnan(cur)) { writeDeg(target); delay(400); return true; }
  float a = cur, step = MOVE_DEG_PER_S * 0.01;
  while (fabs(target - a) > step) {
    a += (target > a) ? step : -step;
    writeDeg(a);
    delay(10);
    if (Serial.available()) { while (Serial.available()) Serial.read(); Serial.println(F("  멈춤")); return false; }
  }
  writeDeg(target);
  return true;
}

// ---------------------------------------------------------------- 출력 글
void printDir(int i) {                   // + 로 갈 때 실제 움직임
  Serial.print(F("  (+ 면 "));
  if (J[i].knee) Serial.print(J[i].side > 0 ? F("발이 앞으로, 무릎 접힘") : F("발이 뒤로, 무릎 펴짐"));
  else Serial.print(J[i].side > 0 ? F("무릎이 앞으로") : F("무릎이 뒤로"));
  Serial.print(F(")"));
}

void printJoint(int i) {
  Serial.print(i == sel ? F("* ") : F("  "));
  Serial.print(J[i].ab); Serial.print(F(" ")); Serial.print(J[i].urdf); Serial.print(F(" (")); Serial.print(J[i].ko); Serial.print(F(")"));
  Serial.print(F("  제한 ")); Serial.print(J[i].lo); Serial.print(F("~")); Serial.print(J[i].hi);
  Serial.print(F("°  방향 ")); Serial.print(sgn[i] > 0 ? F("+") : F("-"));
  Serial.print(F("  보정 ")); Serial.print(trim[i]); Serial.print(F(" us"));
  Serial.print(F("  0° = ")); Serial.print(usOf(i, 0)); Serial.print(F(" us"));
  if (i == sel && !isnan(cur)) { Serial.print(F("  지금 ")); Serial.print(cur, 1); Serial.print(F("° (")); Serial.print(usOf(i, cur)); Serial.print(F(" us)")); }
  Serial.println();
}

void help() {
  Serial.println(F("\n=== MG996R 조립 영점 맞추기 (서보 하나씩, URDF 관절 이름·제한) ==="));
#if USE_PCA9685
  Serial.print(F("출력: PCA9685 채널 ")); Serial.println(PCA_CH);
#else
  Serial.print(F("출력: 핀 D")); Serial.println(SERVO_PIN);
#endif
  Serial.println(F("조립 자세 = 모든 관절 0° (다리를 편 상태, 수직 아래). 각도는 URDF 각 관절 기준."));
  Serial.println(F("관절 고르기: fhl fkl fhr fkr thl tkl thr tkr (f 앞 / t·b 뒤, h 고관절 / k 무릎, r 오른 / l 왼),"));
  Serial.println(F("             URDF 이름 (예: front_hip_right), 번호 0~7 도 됨. 고르면 출력이 꺼짐 → 그 서보를 꽂고 z"));
  Serial.println(F("명령 (입력 후 엔터)"));
  Serial.println(F("  help, ?      이 도움말"));
  Serial.println(F("  list         8 관절 표 (제한, 방향, 보정, 0° 펄스)"));
  Serial.println(F("  z            조립 자세 0° (다리 편 상태)"));
  Serial.println(F("  c            서보 가운데 (1500 us + 보정) = URDF 제한의 가운데"));
  Serial.println(F("  a 각도       URDF 관절각으로 (예: a -30). 제한 밖이면 끝에서 멈춤"));
  Serial.println(F("  + / -        1° 씩,  ++ / --  10° 씩 (제한 안에서만)"));
  Serial.println(F("  lo / hi      URDF 아래·위 제한 끝까지 (천천히, 아무 키나 누르면 멈춤)"));
  Serial.println(F("  sw           아래 제한 → 위 제한 → 0° 왕복 (아무 키나 누르면 멈춤)"));
  Serial.println(F("  t 숫자       미세 보정 us (예: t 25, -300~300). t+ / t- 는 5 us 씩"));
  Serial.println(F("  r            방향 뒤집기 (움직임이 안내와 반대면)"));
  Serial.println(F("  us 펄스      펄스 직접 (500~2500, 서보 자체 확인용)"));
  Serial.println(F("  off          출력 끄기 (서보 빼기 전에)"));
  Serial.println(F("  save         지금 관절의 방향·보정 저장 (EEPROM),  reset  전부 기본값으로"));
  Serial.println(F("  p            펌웨어에 넣을 값 출력 (SERVO_SIGN, SERVO_CENTER_US, ZERO_DEG)"));
  Serial.println(F("순서: 관절 고르기 (예: fhr) → 그 서보 꽂기 (혼은 빼 둠) → z → 다리가 편 상태로 수직이 되게 혼 끼우기 (톱니 한 칸 14.4°)"));
  Serial.println(F("      → t 로 미세 보정 → 제한 안쪽으로 조금 움직여 방향 확인 (틀리면 r) → sw 로 걸림 확인 → save → off → 서보 빼기"));
  Serial.println(F("주의: 무릎 0° 는 제한 끝 (fkl tkl tkr 는 500 또는 2500 us). 서보가 웅 소리를 내며 버티면 t 로 조금 안쪽으로."));
}

void printFirmware() {
  // 펌웨어 관절각 q = side × URDF 각. 펄스 = SERVO_CENTER_US + SERVO_SIGN × (q − ZERO_DEG) × us/deg
  Serial.println(F("// 펌웨어 '보정' 블록에 붙여 넣기 (mission.ino / mission_esp32.ino). 순서 FL 고관절·무릎, FR, BL, BR"));
  Serial.print(F("const int SERVO_SIGN[8] = {"));
  for (int i = 0; i < 8; i++) { Serial.print(sgn[i] * J[i].side > 0 ? F("+1") : F("-1")); if (i < 7) Serial.print(F(", ")); }
  Serial.println(F("};"));
  Serial.print(F("const int SERVO_CENTER_US[8] = {"));
  for (int i = 0; i < 8; i++) { Serial.print(1500 + trim[i]); if (i < 7) Serial.print(F(", ")); }
  Serial.println(F("};"));
  Serial.print(F("const float ZERO_DEG[8] = {"));
  for (int i = 0; i < 8; i++) { Serial.print(J[i].side * mid(i), 0); if (i < 7) Serial.print(F(", ")); }
  Serial.println(F("};   // 서보 가운데일 때 관절각 (펌웨어 규약)"));
}

// ---------------------------------------------------------------- 관절 고르기
int findJoint(const char *s) {
  if (s[0] >= '0' && s[0] <= '7' && s[1] == 0) return s[0] - '0';
  if (strlen(s) == 3) {                  // 뒤다리는 b 로 써도 됨 (bhr = thr)
    char ab[4];
    strcpy(ab, s);
    if (ab[0] == 'b') ab[0] = 't';
    for (int i = 0; i < 8; i++) if (!strcmp(ab, J[i].ab)) return i;
  }
  for (int i = 0; i < 8; i++) if (!strcmp(s, J[i].urdf)) return i;
  return -1;
}

void select(int n) {
  off();
  sel = n;
  Serial.print(F("고름 (출력 꺼짐) → ")); printJoint(n);
  Serial.print(F("  이 서보를 꽂고 z")); printDir(n); Serial.println();
}

bool needSel() {
  if (sel >= 0) return true;
  Serial.println(F("먼저 관절을 고르세요 (예: fhr). list 로 표 보기"));
  return false;
}

// ---------------------------------------------------------------- 명령
void handle(char *s) {
  while (*s == ' ') s++;
  for (char *p = s; *p; p++) if (*p >= 'A' && *p <= 'Z') *p += 32;
  if (!*s) return;

  if (!strcmp(s, "help") || !strcmp(s, "?") || !strcmp(s, "h")) { help(); return; }
  if (!strcmp(s, "list") || !strcmp(s, "l")) { for (int i = 0; i < 8; i++) printJoint(i); return; }
  int n = findJoint(s);
  if (n >= 0) { select(n); return; }
  if (!strcmp(s, "off")) { off(); Serial.println(F("출력 끔 (서보 빼도 됨)")); return; }
  if (!strcmp(s, "reset")) { defaults(); saveEe(); Serial.println(F("전부 기본값으로 되돌리고 저장함")); return; }
  if (!strcmp(s, "p")) { printFirmware(); return; }

  if (!needSel()) return;
  int i = sel;
  if (!strcmp(s, "save")) { saveEe(); Serial.print(J[i].ab); Serial.println(F(" 방향·보정 저장함")); return; }
  if (!strcmp(s, "z")) { moveTo(0); printJoint(i); return; }
  if (!strcmp(s, "c")) { moveTo(mid(i)); printJoint(i); return; }
  if (!strcmp(s, "lo")) { moveTo(J[i].lo); printJoint(i); return; }
  if (!strcmp(s, "hi")) { moveTo(J[i].hi); printJoint(i); return; }
  if (!strcmp(s, "sw")) {
    Serial.println(F("왕복: 아래 제한 → 위 제한 → 0°"));
    if (moveTo(J[i].lo) && moveTo(J[i].hi)) moveTo(0);
    printJoint(i); return;
  }
  if (!strcmp(s, "r")) {
    sgn[i] = -sgn[i];
    Serial.print(F("방향 뒤집음 → ")); Serial.println(sgn[i] > 0 ? F("+") : F("-"));
    if (!isnan(cur)) writeDeg(cur);
    Serial.println(F("  save 로 저장"));
    return;
  }
  if (!strcmp(s, "+") || !strcmp(s, "-") || !strcmp(s, "++") || !strcmp(s, "--")) {
    if (isnan(cur)) { Serial.println(F("먼저 z 로 0° 로 보내세요")); return; }
    float d = (s[1] ? 10.0 : 1.0) * (s[0] == '+' ? 1 : -1);
    float tgt = cur + d;
    if (clampDeg(i, tgt)) Serial.println(F("  URDF 제한 끝"));
    moveTo(tgt);
    Serial.print(F("  ")); Serial.print(cur, 1); Serial.print(F("° = ")); Serial.print(usOf(i, cur)); Serial.print(F(" us"));
    printDir(i); Serial.println(F(" 반대로 움직였으면 r"));
    return;
  }
  if (s[0] == 'a' && (s[1] == ' ' || (s[1] >= '0' && s[1] <= '9') || s[1] == '-')) {
    float tgt = atof(s + 1);
    if (clampDeg(i, tgt)) { Serial.print(F("  URDF 제한 밖이라 ")); Serial.print(tgt, 0); Serial.println(F("° 에서 멈춤")); }
    moveTo(tgt); printJoint(i); return;
  }
  if (s[0] == 't') {
    if (!strcmp(s, "t+")) trim[i] += 5;
    else if (!strcmp(s, "t-")) trim[i] -= 5;
    else trim[i] = (int16_t)atoi(s + 1);
    if (trim[i] > 300) trim[i] = 300;
    if (trim[i] < -300) trim[i] = -300;
    if (!isnan(cur)) writeDeg(cur);
    Serial.print(F("보정 ")); Serial.print(trim[i]); Serial.print(F(" us (약 ")); Serial.print(trim[i] / US_PER_DEG, 1);
    Serial.println(F("°). save 로 저장"));
    return;
  }
  if (s[0] == 'u' && s[1] == 's') {
    int us = atoi(s + 2);
    if (us < US_MIN || us > US_MAX) { Serial.println(F("500~2500 사이로")); return; }
    outUs(us); cur = NAN;
    Serial.print(F("펄스 ")); Serial.print(us); Serial.println(F(" us (관절각 모름 상태, + / - 전에 z)"));
    return;
  }
  Serial.print(F("모르는 명령: ")); Serial.print(s); Serial.println(F("  (help)"));
}

// ---------------------------------------------------------------- 시작·루프
char buf[24];
uint8_t n = 0;

void setup() {
  Serial.begin(115200);
  outBegin();
  off();                                               // 켜자마자 서보가 튀지 않게 출력 꺼 둔 채 시작
  loadEe();
  help();
  Serial.println();
  for (int i = 0; i < 8; i++) printJoint(i);
  Serial.println(F("\n관절을 고르세요 (예: fhr)."));
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (n) { buf[n] = 0; Serial.print(F("> ")); Serial.println(buf); handle(buf); n = 0; }
    } else if (n < sizeof(buf) - 1) {
      buf[n++] = c;
    }
  }
}
