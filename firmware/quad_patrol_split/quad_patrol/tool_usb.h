#line 1 "/home/parksuho/Desktop/교수님제출_코드/아두이노/quad_patrol/tool_usb.h"
// tool_usb.h: USB 조립 도구 (PC 의 servo_gui.py 가 보내는 글 명령)
//   관절 고르기 -> z (0°) -> 혼 끼우기 -> + / - / t (영점 보정) -> save. 시리얼 115200, 줄 끝 NL, help.
#pragma once
// ---------------------------------------------------------------- 조립 도구 수평 유지 (시험용)
// 높이 목표 = 지금 높이 (자세로 옮겨 가지 않음)
qc::Legs lvLegs;
unsigned long lvMs = 0, lvRepMs = 0;
bool lvCmd(char *s) {
  if (!(s[0] == 'l' && s[1] == 'v' && (s[2] == ' ' || s[2] == 0))) return false;
  char *p = s + 2;
  while (*p == ' ') p++;
  if (!strncmp(p, "off", 3)) {
    lvOn = false;
    Serial.println(F("수평 유지 끔 (지금 자세 그대로)"));
    reportQ();
    return true;
  }
  if (msnOn || ramp != R_NONE) {
    Serial.println(F("!! 미션이 다리를 쥐고 있음 (lv 안 켬)"));
    return true;
  }
  float y[4], L[4], m = 1;
  for (int i = 0; i < 4; i++) {
    if (isnan(allq[2 * i]) || isnan(allq[2 * i + 1])) {
      Serial.println(F("!! 8 관절이 모두 켜져 있어야 함 (일어나기 먼저)"));
      return true;
    }
    float qh = WK_SIDE[i] * allq[2 * i] / 57.29578f, qk = WK_SIDE[i] * allq[2 * i + 1] / 57.29578f;
    float d = 2 * qc::L_LINK * cosf(qk / 2), ph = qh + qk / 2;
    y[i] = d * sinf(ph);
    L[i] = d * cosf(ph);
    m = min(m, L[i]);
    if (qk < 0.05f || L[i] < qc::H_MIN - 0.03f || L[i] > qc::reachLen(y[i]) - 0.003f) {
      Serial.print(F("!! 수평 유지는 무릎 뒤로 접힌 서 있는 자세만 ("));
      Serial.print(FPSTR(J[2 * i].ab));
      Serial.print(F(" 다리 높이 "));
      Serial.print(L[i] * 1000, 0);
      Serial.println(F(" mm, 62–185 mm 범위)"));
      return true;
    }
  }
  lvLegs.init(m);
  lvLegs.setLegs(y, L);
  lvLegs.k = qc::K_LEVEL;
  lvOn = true;
  lvMs = millis();
  Serial.print(F("수평 유지 켬 (지금 높이 "));
  Serial.print(m * 1000, 0);
  Serial.println(F(" mm 기준, 앱 바퀴 주행과 같은 식). lv off 로 끔"));
  return true;
}
void lvPoll() {
  if (!lvOn) return;
  if (msnOn || ramp != R_NONE) {
    lvOn = false;
    Serial.println(F("수평 유지 끔 (미션이 다리를 쥠)"));
    return;
  }
  unsigned long now = millis();
  if (now - lvMs < 20) return;
  float dt = (now - lvMs) / 1000.0f;
  if (dt > 0.05f) dt = 0.05f;
  lvMs = now;
  lvLegs.sense(robot.imu.up);
  lvLegs.update(dt);
  float q[8];
  lvLegs.q(q);
  qToTool(q);
  if (now - lvRepMs >= 200) {
    lvRepMs = now;
    reportQ();
  }
}

// 켤 때: PCA 가 8 관절 모두 서보 펄스를 내고 있으면 (메가만 다시 켜짐) 그 자세를 allq 로 읽고 그대로 둠

// ---------------------------------------------------------------- 출력 글
void printDir(int i) {  // + 로 갈 때 실제 움직임
  Serial.print(F("  (+ 면 "));
  if (J[i].knee)
    Serial.print(J[i].side > 0 ? F("발이 앞으로, 무릎 접힘") : F("발이 뒤로, 무릎 펴짐"));
  else
    Serial.print(J[i].side > 0 ? F("무릎이 앞으로") : F("무릎이 뒤로"));
  Serial.print(F(")"));
}

void printJoint(int i) {
  Serial.print(i == sel ? F("* ") : F("  "));
  Serial.print(FPSTR(J[i].ab));
  Serial.print(F(" "));
  Serial.print(FPSTR(J[i].urdf));
  Serial.print(F(" ("));
  Serial.print(FPSTR(J[i].ko));
  Serial.print(F(")"));
  Serial.print(F("  제한 "));
  Serial.print(J[i].lo);
  Serial.print(F("~"));
  Serial.print(J[i].hi);
  Serial.print(F("°  방향 "));
  Serial.print(sgn[i] > 0 ? F("+") : F("-"));
  Serial.print(F("  ch "));
  Serial.print(chn[i]);
  Serial.print(F("  보정 "));
  Serial.print(trim[i]);
  Serial.print(F(" us"));
  Serial.print(F("  0° = "));
  Serial.print(usOf(i, 0));
  Serial.print(F(" us"));
  if (i == sel && !isnan(cur)) {
    Serial.print(F("  지금 "));
    Serial.print(cur, 1);
    Serial.print(F("° ("));
    Serial.print(usOf(i, cur));
    Serial.print(F(" us)"));
  }
  Serial.println();
}

void help() {
  Serial.println(F("\n=== MG996R 조립 영점 맞추기 (서보 하나씩, URDF 관절 이름·제한) ==="));
  Serial.println(
      F("출력: PCA9685, 관절마다 자기 채널 (0 fhl 1 fkl 2 fhr 3 fkr 4 thl 5 tkl 6 thr 7 tkr). 고른 서보 "
        "하나만 힘"));
  Serial.println(F("조립 자세 = 모든 관절 0° (다리를 편 상태, 수직 아래). 각도는 URDF 각 관절 기준."));
  Serial.println(
      F("관절 고르기: fhl fkl fhr fkr thl tkl thr tkr (f 앞 / t·b 뒤, h 고관절 / k 무릎, r 오른 / l 왼),"));
  Serial.println(
      F("             URDF 이름 (예: front_hip_right), 번호 0~7 도 됨. 고르면 이전 관절은 힘이 빠지고, z 로 "
        "0°"));
  Serial.println(F("명령 (입력 후 엔터)"));
  Serial.println(F("  help, ?      이 도움말"));
  Serial.println(F("  list         8 관절 표 (제한, 방향, 보정, 0° 펄스)"));
  Serial.println(F("  z            조립 자세 0° (다리 편 상태)"));
  Serial.println(F("  c            서보 가운데 (1500 us + 보정) = URDF 제한의 가운데"));
  Serial.println(F("  a 각도       URDF 관절각으로 (예: a -30). 제한 밖이면 끝에서 멈춤"));
  Serial.println(F("  + / -        1° 씩,  ++ / --  10° 씩 (제한 안에서만)"));
  Serial.println(F("  lo / hi      URDF 아래·위 제한 끝까지 (천천히, 다른 명령을 넣으면 멈춤)"));
  Serial.println(F("  sw           아래 제한 → 위 제한 → 0° 왕복 (다른 명령을 넣으면 멈춤)"));
  Serial.println(F("  g 각도       바로 그 각도로 (천천히 가지 않음, GUI 슬라이더용)"));
  Serial.println(F("  t 숫자       미세 보정 us (예: t 25, -300~300). t+ / t- 는 5 us 씩"));
  Serial.println(F("  r            방향 뒤집기 (움직임이 안내와 반대면)"));
  Serial.println(F("  us 펄스      펄스 직접 (500~2500, 서보 자체 확인용)"));
  Serial.println(F("  off          출력 끄기 (서보 빼기 전에)"));
  Serial.println(F("  all          8 개 모두 0° (전부 끼운 뒤 확인, 로봇을 들고),  alloff  전부 힘 빼기"));
  Serial.println(
      F("  q a0 … a7    전체 자세: URDF 각 8 개 (fhl fkl fhr fkr thl tkl thr tkr), 같이 천천히. GUI 전체 "
        "자세 탭이 씀"));
  Serial.println(F("  sens 1 / 0   센서 읽기 켬/끔 (@E 줄 0.1 초마다). GUI 센서·바퀴 탭이 씀"));
  Serial.println(
      F("  wh 왼 오른 ms  바퀴 PWM -255~255 를 ms 동안 (최대 1000, 새 명령 없으면 멈춤),  bt 글  블루투스로 "
        "보내기"));
  Serial.println(F("  ch 번호      고른 관절의 PCA9685 채널 바꾸기 (0~15, save 로 저장)"));
  Serial.println(F("  scan         I2C 장치 찾기 (배선 고친 뒤 다시 확인, 찾으면 PCA9685 다시 설정)"));
  Serial.println(F("  cal          PCA9685 펄스 보정: 15 번 채널 신호 핀 → " BOARD
                   " D8 점퍼 꽂고 실행 (PCA 보드마다 한 번)"));
  Serial.println(F("  save         지금 관절의 방향·보정 저장 (EEPROM),  reset  전부 기본값으로"));
  Serial.println(F("  p            펌웨어에 넣을 값 출력 (SERVO_SIGN, SERVO_CENTER_US, ZERO_DEG)"));
  Serial.println(
      F("순서: 관절 고르기 (예: fhr) → 그 서보 꽂기 (혼은 빼 둠) → z → 다리가 편 상태로 수직이 되게 혼 "
        "끼우기 (톱니 한 칸 14.4°)"));
  Serial.println(
      F("      → t 로 미세 보정 → 제한 안쪽으로 조금 움직여 방향 확인 (틀리면 r) → sw 로 걸림 확인 → save → "
        "off → 서보 빼기"));
  Serial.println(
      F("주의: 무릎 0° 는 제한 끝 (fkl tkl tkr 는 500 또는 2500 us). 서보가 웅 소리를 내며 버티면 t 로 조금 "
        "안쪽으로."));
}

void printFirmware() {
  // 펌웨어 관절각 q = side × URDF 각
  Serial.println(
      F("// 펌웨어 '보정' 블록에 붙여 넣기 (mission.ino / mission_esp32.ino). 순서 FL 고관절·무릎, FR, BL, "
        "BR"));
  Serial.print(F("const int SERVO_SIGN[8] = {"));
  for (int i = 0; i < 8; i++) {
    Serial.print(sgn[i] * J[i].side > 0 ? F("+1") : F("-1"));
    if (i < 7) Serial.print(F(", "));
  }
  Serial.println(F("};"));
  Serial.print(F("const int SERVO_CENTER_US[8] = {"));
  for (int i = 0; i < 8; i++) {
    Serial.print(1500 + trim[i]);
    if (i < 7) Serial.print(F(", "));
  }
  Serial.println(F("};"));
  Serial.print(F("const float PCA_PERIOD_US = "));
  Serial.print(pcaPeriod, 0);
  Serial.println(pcaCal ? F(".0f;   // PCA9685 실제 주기 (cal 로 잼)") : F(".0f;   // 아직 안 잼 (cal)"));
  Serial.print(F("const float ZERO_DEG[8] = {"));
  for (int i = 0; i < 8; i++) {
    Serial.print(J[i].side * mid(i), 0);
    if (i < 7) Serial.print(F(", "));
  }
  Serial.println(F("};   // 서보 가운데일 때 관절각 (펌웨어 규약)"));
}

// GUI 용 한 줄 상태: @S,관절(없으면 -),각도(꺼짐이면 nan),펄스(꺼짐이면 -1),방향,보정
void st() {
  Serial.print(F("@S,"));
  if (sel < 0) {
    Serial.println(F("-,nan,-1,0,0"));
    return;
  }
  Serial.print(FPSTR(J[sel].ab));
  Serial.print(',');
  if (isnan(cur))
    Serial.print(F("nan"));
  else
    Serial.print(cur, 1);
  Serial.print(',');
  Serial.print(isnan(cur) ? -1 : usOf(sel, cur));
  Serial.print(',');
  Serial.print(sgn[sel]);
  Serial.print(',');
  Serial.println(trim[sel]);
}
void dump() {
  Serial.println(F("@M,PCA"));  // GUI: 출력 방식
  for (int i = 0; i < 8; i++) {
    Serial.print(F("@J,"));
    Serial.print(i);
    Serial.print(',');
    Serial.print(FPSTR(J[i].ab));
    Serial.print(',');
    Serial.print(sgn[i]);
    Serial.print(',');
    Serial.println(trim[i]);
  }
}

// ---------------------------------------------------------------- 관절 고르기
int findJoint(const char *s) {
  if (s[0] >= '0' && s[0] <= '7' && s[1] == 0) return s[0] - '0';
  if (strlen(s) == 3) {  // 뒤다리는 b 로 써도 됨 (bhr = thr)
    char ab[4];
    strcpy(ab, s);
    if (ab[0] == 'b') ab[0] = 't';
    for (int i = 0; i < 8; i++)
      if (!strcmp_P(ab, J[i].ab)) return i;
  }
  for (int i = 0; i < 8; i++)
    if (!strcmp_P(s, J[i].urdf)) return i;
  return -1;
}

void select(int n) {
  off();
  sel = n;
  Serial.print(F("고름 → "));
  printJoint(n);
  Serial.print(F("  z 로 0°"));
  printDir(n);
  Serial.println();
}

bool needSel() {
  if (sel >= 0) return true;
  Serial.println(F("먼저 관절을 고르세요 (예: fhr). list 로 표 보기"));
  return false;
}

// ---------------------------------------------------------------- 명령
void handle(char *s) {
  while (*s == ' ') s++;
  if (s[0] == 'b' && s[1] == 't' && s[2] == ' ') {  // bt 글 -> 블루투스 (대소문자 그대로)
    Serial3.println(s + 3);
    Serial.print(F("블루투스로 보냄: "));
    Serial.println(s + 3);
    return;
  }
  // msn 줄 -> 앱이 보낸 줄과 똑같이 미션으로
  if (!strncmp(s, "msn ", 4)) {
    msnUsb = true;
    msnBtLine(s + 4);
    msnUsb = false;
    return;
  }
  for (char *p = s; *p; p++)
    if (*p >= 'A' && *p <= 'Z') *p += 32;
  if (!*s) return;
  if (!strcmp_P(s, PSTR("rise"))) {
    msnRise();
    return;
  }
  if (!strcmp_P(s, PSTR("sit"))) {
    msnSit();
    return;
  }
  {  // 서보, 바퀴를 움직이는 USB 명령이면 미션은 놓음
    bool ro = !strncmp(s, "sens", 4) || !strcmp_P(s, PSTR("help")) || !strcmp_P(s, PSTR("?")) ||
              !strcmp_P(s, PSTR("h")) || !strcmp_P(s, PSTR("list")) || !strcmp_P(s, PSTR("l")) ||
              !strcmp_P(s, PSTR("p")) || !strcmp_P(s, PSTR("dump")) || !strcmp_P(s, PSTR("scan")) ||
              (s[0] == 'b' && s[1] == 't' && s[2] == ' ');
    if (!ro) msnRelease();
  }
  if (sensCmd(s)) return;
  if (lvCmd(s)) return;
  if (lvOn) {
    lvOn = false;
    Serial.println(F("수평 유지 멈춤 (다른 명령)"));
  }
  if (wkCmd(s)) return;
  if (wkOn) {
    wkOn = wkStop = false;
    Serial.println(F("걷기 멈춤 (다른 명령)"));
  }
  if (rigCmd(s)) return;
  rigToolStop(F("다른 명령"));

  if (!strcmp_P(s, PSTR("help")) || !strcmp_P(s, PSTR("?")) || !strcmp_P(s, PSTR("h"))) {
    help();
    return;
  }
  if (!strcmp_P(s, PSTR("list")) || !strcmp_P(s, PSTR("l"))) {
    for (int i = 0; i < 8; i++) printJoint(i);
    return;
  }
  int n = findJoint(s);
  if (n >= 0) {
    select(n);
    return;
  }
  if (!strcmp_P(s, PSTR("off"))) {
    off();
    Serial.println(F("출력 끔 (서보 빼도 됨)"));
    return;
  }
  // PCA9685 펄스 보정
  if (!strcmp_P(s, PSTR("cal")) || (s[0] == 'c' && s[1] == 'a' && s[2] == 'l' && s[3] == ' ')) {
    float P = atof(s + 3);
    if (P <= 0) {
      Serial.println(F("PCA9685 15 번 채널 → D8 로 주기 재는 중..."));
      chUs(CAL_CH, 1500);
      delay(60);
      P = measurePeriod();
      chOff(CAL_CH);
      if (P <= 0) {
        Serial.println(F("!! D8 에 펄스가 안 들어옴: PCA9685 15 번 채널의 신호 핀(노랑) → " BOARD
                         " D8 점퍼를 확인하세요"));
        return;
      }
    }
    if (P < 15000 || P > 25000) {
      Serial.print(F("!! 잰 주기가 이상함: "));
      Serial.println(P, 0);
      return;
    }
    pcaPeriod = P;
    pcaCal = true;
    saveEe();
    Serial.print(F("PCA9685 실제 주기 "));
    Serial.print(P, 0);
    Serial.print(F(" us ("));
    Serial.print(1e6 / P, 2);
    Serial.print(F(" Hz, 발진기 약 "));
    Serial.print(25.0 * 20000.0 / P, 2);
    Serial.println(F(" MHz). 펄스 보정 적용·저장. 점퍼는 빼도 됨"));
    if (!isnan(cur)) writeDeg(cur);
    return;
  }
  if (!strcmp_P(s, PSTR("scan"))) {
    i2cScan();
    Serial.println(pcaFound() ? F("PCA9685 찾음 (0x40)") : F("!! PCA9685 0x40 없음"));
    if (pcaFound()) outBegin();
    return;
  }
  if (!strcmp_P(s, PSTR("alloff"))) {
    outAllOff();
    cur = NAN;
    for (int k = 0; k < 8; k++) allq[k] = NAN;
    Serial.println(F("전부 힘 뺌"));
    return;
  }
  // arm 시작 8 개 목표 8 개: 힘 빠진 관절은 시작 자세(누운 자세)로 켜고 8 개 같이 12°/s 로 목표까지
  if (!strncmp(s, "arm ", 4)) {
    float v[16];
    char *p = s + 3;
    int m = 0;
    while (m < 16) {
      while (*p == ' ' || *p == ',') p++;
      char *e;
      float x = strtod(p, &e);
      if (e == p) break;
      v[m++] = x;
      p = e;
    }
    if (m != 8 && m != 16) {
      Serial.println(F("!! arm 뒤에 각도 8 개 (목표) 또는 16 개 (시작 8 · 목표 8)"));
      return;
    }
    float tg[8], st0[8], maxd = 0;
    int n = 0;
    for (int k = 0; k < 8; k++) {
      tg[k] = v[m == 16 ? 8 + k : k];
      clampDeg(k, tg[k]);
      float s0 = v[k];
      clampDeg(k, s0);
      if (isnan(allq[k])) {
        st0[k] = (m == 16) ? s0 : tg[k];
        n++;
      } else
        st0[k] = allq[k];
      maxd = max(maxd, fabs(tg[k] - st0[k]));
    }
    // 8 개 동시에 켬
    for (int k = 0; k < 8; k++)
      if (isnan(allq[k])) {
        allq[k] = st0[k];
        chUs(chn[k], usOf(k, st0[k]));
      }
    if (n) delay(400);  // 켜진 자세에서 잠깐 멈춤
    const float ARM_DEG_PER_S = 12.0;  // 천천히
    int steps = max(1, (int)(maxd / (ARM_DEG_PER_S * 0.02) + 0.5));
    for (int i = 1; i <= steps; i++) {
      float a = (float)i / steps;
      for (int k = 0; k < 8; k++) {
        allq[k] = st0[k] + a * (tg[k] - st0[k]);
        chUs(chn[k], usOf(k, allq[k]));
      }
      if (sel >= 0) cur = allq[sel];
      if (i < steps) {
        delay(20);
        if (Serial.available()) break;
      }
    }
    Serial.print(F("ARM: 힘 빠졌던 관절 "));
    Serial.print(n);
    Serial.print(F(" 개를 누운 자세로 켜고 "));
    Serial.print(maxd, 0);
    Serial.println(F("° 를 12°/s 로 올림"));
    Serial.print(F("@Q"));
    for (int k = 0; k < 8; k++) {
      Serial.print(',');
      Serial.print(allq[k], 1);
    }
    Serial.println();
    return;
  }
  if (s[0] == 'q' && (s[1] == ' ' || s[1] == ',')) {  // 전체 자세: q a0 … a7
    float tg[8];
    char *p = s + 1;
    for (int k = 0; k < 8; k++) {
      while (*p == ' ' || *p == ',') p++;
      char *e;
      tg[k] = strtod(p, &e);
      if (e == p) {
        Serial.println(F("!! q 뒤에 각도 8 개 (fhl fkl fhr fkr thl tkl thr tkr 순서)"));
        return;
      }
      p = e;
      clampDeg(k, tg[k]);
    }
    float st0[8], maxd = 0;
    for (int k = 0; k < 8; k++) {
      st0[k] = isnan(allq[k]) ? tg[k] : allq[k];
      maxd = max(maxd, fabs(tg[k] - st0[k]));
    }
    int steps =
        max(1, (int)(maxd / (MOVE_DEG_PER_S * 0.02) + 0.5));  // 20 ms 마다, 가장 많이 가는 관절이 90°/s
    for (int n = 1; n <= steps; n++) {
      float a = (float)n / steps;
      for (int k = 0; k < 8; k++) {
        allq[k] = st0[k] + a * (tg[k] - st0[k]);
        chUs(chn[k], usOf(k, allq[k]));
      }
      if (sel >= 0) cur = allq[sel];
      if (n < steps) {
        delay(20);
        if (Serial.available()) break;
      }  // 새 명령이 오면 그 자리에서 멈추고 그 명령으로
    }
    Serial.print(F("@Q"));
    for (int k = 0; k < 8; k++) {
      Serial.print(',');
      if (isnan(allq[k]))
        Serial.print(F("nan"));
      else
        Serial.print(allq[k], 1);
    }
    Serial.println();
    return;
  }
  if (!strcmp_P(s, PSTR("all"))) {  // 8 개 모두 0° (조립 확인)
    for (int k = 0; k < 8; k++) {
      chUs(chn[k], usOf(k, 0));
      allq[k] = 0;
      delay(120);
    }
    if (sel >= 0) cur = 0;
    Serial.println(F("8 개 모두 0° (다리 편 상태)"));
    return;
  }
  if (!strcmp_P(s, PSTR("reset"))) {
    defaults();
    saveEe();
    Serial.println(F("전부 기본값으로 되돌리고 저장함"));
    return;
  }
  if (!strcmp_P(s, PSTR("p"))) {
    printFirmware();
    return;
  }
  if (!strcmp_P(s, PSTR("dump"))) {
    dump();
    return;
  }

  if (!needSel()) return;
  int i = sel;
  if (!strcmp_P(s, PSTR("save"))) {
    saveEe();
    Serial.print(FPSTR(J[i].ab));
    Serial.println(F(" 방향·보정·채널 저장함"));
    return;
  }
  if (s[0] == 'c' && s[1] == 'h') {
    int c = atoi(s + 2);
    if (c < 0 || c > 15) {
      Serial.println(F("채널은 0~15"));
      return;
    }
    off();
    chn[i] = (uint8_t)c;
    Serial.print(F("채널 "));
    Serial.print(c);
    Serial.println(F(" 로 바꿈 (힘 뺀 상태). z 로 움직여 보고 save"));
    return;
  }
  if (s[0] == 'g' &&
      (s[1] == ' ' || (s[1] >= '0' && s[1] <= '9') || s[1] == '-')) {  // 바로 이동 (출력 글 없음)
    float tgt = atof(s + 1);
    clampDeg(i, tgt);
    writeDeg(tgt);
    return;
  }
  if (!strcmp_P(s, PSTR("z"))) {
    moveTo(0);
    printJoint(i);
    return;
  }
  if (!strcmp_P(s, PSTR("c"))) {
    moveTo(mid(i));
    printJoint(i);
    return;
  }
  if (!strcmp_P(s, PSTR("lo"))) {
    moveTo(J[i].lo);
    printJoint(i);
    return;
  }
  if (!strcmp_P(s, PSTR("hi"))) {
    moveTo(J[i].hi);
    printJoint(i);
    return;
  }
  if (!strcmp_P(s, PSTR("sw"))) {
    Serial.println(F("왕복: 아래 제한 → 위 제한 → 0°"));
    if (moveTo(J[i].lo) && moveTo(J[i].hi)) moveTo(0);
    printJoint(i);
    return;
  }
  if (!strcmp_P(s, PSTR("r"))) {
    sgn[i] = -sgn[i];
    Serial.print(F("방향 뒤집음 → "));
    Serial.println(sgn[i] > 0 ? F("+") : F("-"));
    if (!isnan(cur)) writeDeg(cur);
    Serial.println(F("  save 로 저장"));
    return;
  }
  if (!strcmp_P(s, PSTR("+")) || !strcmp_P(s, PSTR("-")) || !strcmp_P(s, PSTR("++")) ||
      !strcmp_P(s, PSTR("--"))) {
    if (isnan(cur)) {
      Serial.println(F("먼저 z 로 0° 로 보내세요"));
      return;
    }
    float d = (s[1] ? 10.0 : 1.0) * (s[0] == '+' ? 1 : -1);
    float tgt = cur + d;
    if (clampDeg(i, tgt)) Serial.println(F("  URDF 제한 끝"));
    moveTo(tgt);
    Serial.print(F("  "));
    Serial.print(cur, 1);
    Serial.print(F("° = "));
    Serial.print(usOf(i, cur));
    Serial.print(F(" us"));
    printDir(i);
    Serial.println(F(" 반대로 움직였으면 r"));
    return;
  }
  if (s[0] == 'a' && (s[1] == ' ' || (s[1] >= '0' && s[1] <= '9') || s[1] == '-')) {
    float tgt = atof(s + 1);
    if (clampDeg(i, tgt)) {
      Serial.print(F("  URDF 제한 밖이라 "));
      Serial.print(tgt, 0);
      Serial.println(F("° 에서 멈춤"));
    }
    moveTo(tgt);
    printJoint(i);
    return;
  }
  if (s[0] == 't') {
    if (!strcmp_P(s, PSTR("t+")))
      trim[i] += 5;
    else if (!strcmp_P(s, PSTR("t-")))
      trim[i] -= 5;
    else
      trim[i] = (int16_t)atoi(s + 1);
    if (trim[i] > 300) trim[i] = 300;
    if (trim[i] < -300) trim[i] = -300;
    if (!isnan(cur)) writeDeg(cur);
    Serial.print(F("보정 "));
    Serial.print(trim[i]);
    Serial.print(F(" us (약 "));
    Serial.print(trim[i] / US_PER_DEG, 1);
    Serial.println(F("°). save 로 저장"));
    return;
  }
  if (s[0] == 'u' && s[1] == 's') {
    int us = atoi(s + 2);
    if (us < US_MIN || us > US_MAX) {
      Serial.println(F("500~2500 사이로"));
      return;
    }
    outUs(us);
    cur = NAN;
    Serial.print(F("펄스 "));
    Serial.print(us);
    Serial.println(F(" us (관절각 모름 상태, + / - 전에 z)"));
    return;
  }
  Serial.print(F("모르는 명령: "));
  Serial.print(s);
  Serial.println(F("  (help)"));
}
