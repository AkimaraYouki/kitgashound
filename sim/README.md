# arduino_quad — placo 보행 루프 → 아두이노 재생

4다리 바퀴로봇 (MG996R 8 · TT 모터 4 · Uno · PCA9685 · L298N 2). 다리 이름 FL FR BL BR.
관절축이 전부 x(좌우)라 다리는 앞뒤로만 움직임 → **옆걸음 불가**, 4방향 = 전진·후진·좌회전·우회전(탱크식).

| 파일 | 하는 일 | 파이썬 |
|---|---|---|
| `gait.py` | placo 전신 IK 로 4 명령 crawl 루프 생성 → `out/gaits.json` (TUNE 블록) | `~/.placo-env/bin/python` |
| `sim.py` | MuJoCo 로 50 Hz 재생, 4 조건 × 4 명령 추종·안정성 (SIM/CONDS 블록) | `python3` |
| `optimize.py` | optuna TPE → CMA-ES 로 TUNE 최적화 → `out/best_params.json` (OBJ 블록) | `python3` |
| `opencat.py` | OpenCat(Petoi, MIT) Bittle 걸음새를 이 로봇 관절로 변환·시험·export | `python3` |
| `es_refine.py` | 강화학습 계열 직접 정책 탐색(CMA-ES): OpenCat 시드 + 관절별 푸리에 잔차 → `out/gaits_es.json` | `python3` |
| `export_arduino.py` | `out/gaits.json` → `arduino/quad_gait/gait_tables.h` (명령별 길이, 서보 장착 중심) | `python3` |
| `arduino/quad_gait/` | 스케치. 시리얼/HC-06 `F B L R S H` | Arduino IDE |
| `robot/robot.urdf` | export(9) 재구성 URDF, 총 1 kg 균일 밀도 | |

## 흐름
```bash
cd ~/arduino_quad
~/.placo-env/bin/python gait.py            # 루프 생성 + 요약 (정적 여유·관절 속도)
python3 sim.py                              # 물리 평가 표
python3 sim.py --view                       # 뷰어: ↑↓←→ 명령, Space 정지. gait.py 저장하면 다시 생성
~/.placo-env/bin/python gait.py --view      # meshcat 으로 IK 결과만 보기
python3 export_arduino.py                   # 테이블 → 스케치 폴더
python3 optimize.py --tpe 320 --cma 640     # 다시 최적화 (약 5 분, 16 코어)
```

## 조작기 teleop.py (2026-11-22, dynamic2)
```bash
export QUAD_ROBOT=robot_dynamic2
python3 teleop.py                                   # pygame 창: ←↑→↓ 바퀴 · WASD 보행 · R/F 높이 · Space 정지
python3 teleop.py --record videos/run.mp4           # 조작하면서 녹화
python3 teleop.py --script --record videos/teleop_demo.mp4   # DEMO 시나리오 자동 녹화 (37 s)
```
- 가변 높이 보행 = 걸음새 관절표 → **발끝 루프**(footloop.py) → 높이만큼 이동 → 2 링크 IK. 표 크기는 관절표와 같음.
- 무릎 배치 `KNEES_OUT` (앞다리 무릎 앞, 뒷다리 무릎 뒤). 전부 뒤로면 h ≤ 140 mm 에서 앞다리가 몸통 옆판·옆 초음파에
  닿음 (`leg_clearance.py`, 실제 메시 1266 쌍). 바깥 배치는 h 90–185 전부 간섭 0.
- 회전 걸음새는 바깥 배치용으로 다시 ES (`es_turn_out.py`, h 100·160 동시 평가) → 회전 기울기 15–20° → 3.4° 이하 (h 90–165).
- 높이 범위 90–170 mm (185 에선 회전 기울기 11–13°). 보행 26–33 cm/s, 바퀴 39–41 cm/s, 낙상 0.
- 아두이노: `export_footloops.py --knees out|dog` → `arduino/footloop_test/` (발끝 표 2.2–2.5 KB + 높이별 속도표 + float IK)
  = 플래시 11.6–11.9 KB / RAM 545 B. IK 시간은 실기에서 시리얼 `IK us max` 로 확인 (추정 ~2 ms / 20 ms).
- 렌더는 별도 프로세스 (pygame X11 창과 MuJoCo GLFW 를 한 프로세스에 두면 창이 검게 나옴).
- `--knees dog` = 강아지형 (무릎 전부 뒤), **h 100–185**. 그대로 두면 h ≤ 150 에서 앞다리 ↔ 몸통 옆판·옆 초음파 충돌 →
  `front_workspace.py` 로 앞발 충돌 없는 영역(발끝 y·z 격자, 실제 메시)을 구하고 `dog_remap.py` 가 높이마다 앞발 루프를
  앞으로 옮김·보폭 줄임 (예: 전진 h 100 = +80 mm·×0.85). 회전은 낮은 자세용 `es_turn_dog.py` → `gaits_dog.json`.
  90 mm 는 앞 정강이 ↔ 뒷바퀴 틈 0.56 mm 라 100 부터. 검증: 100–185 충돌 0 (틈 ≥ 1.0 mm), MG996R 6 V/4.8 V 낙상 0, 기울기 ≤ 5°.
  실행 중 무릎 방향 전환은 없음 (다리가 특이점을 지나며 발이 땅을 파고들어야 해서). 시작할 때 고름.
- **서보 속도 (MG996R 4.8 V 5.5–6.2, 6 V 7.0–7.5 rad/s)**: 높이 양 끝에서 걸음이 11–12 rad/s 를 요구 → 서보가 0.72 rad
  늦음. `qd_max = 5.0 rad/s` 넘으면 걸음 재생을 느리게 (자동, 시뮬·조작기·아두이노 같은 식) → 지연 ~0.2 rad.
  `sim.SERVO_SPEC` (6 V / 4.8 V + PCA9685 0.44° 계단 + 데드밴드 0.45°) 조건 낙상 0.

## 가상 센서 (2026-11-23, `vsensors.py`, `sensor_test.py`)
Onshape 에서 지정한 프레임(URDF dummy link)에 붙임, 각 프레임 +z = 보는 방향. 초음파 5(trig·echo 중간, 15° 원뿔), IR 2(정강이),
MQ2 2 점(농도 모델 — 가정), IMU(프레임 x = 로봇 뒤). 광선은 몸통(볼록 껍질)만 빼고 맞음, 이름이 `vis_` 인 표시용 geom 은 제외.
`QUAD_ROBOT=robot_dynamic2 python3 sensor_test.py --video` → `out_robot_dynamic2/sensor_test.{json,png}`, `videos/sensor_drive.mp4`.
- 초음파 정확도 5–350 cm 오차 0, 450 cm 는 범위 밖(None). 주행 중 벽 거리 오차 ≤ 0.18 cm, 25 cm 정지 → 21.5 cm 에 섬.
- 앞 초음파는 10° 아래로 기울어 빔 중심이 h 100/130/160 에서 0.69/0.86/1.03 m 앞 바닥에 닿음 (아래 가장자리 0.39/0.48/0.58 m).
- IR = **적외선 반사 세기** (FC-51 류, 세기 > 임계 → LOW). 모델 I = ρ·cos(입사각)·(d0/d)², ρ·d0·원뿔·임계는 가정값(TUNE).
  정강이에 붙어 무릎 배치에 따라 방향이 바뀜: out = 바닥 위 2 mm 수직 아래(항상 포화 LOW, 쓸 수 없음),
  dog = 바퀴축 28 mm 앞에서 15° 위(h 100) ~ 8° 아래(h 160).
- 강아지형 보행 (`--dog`): h 160 에서 평지 반사가 걸음마다 0 → 1.3 으로 튀어 고정 임계는 평지 오감지 23 %.
  걸음 위상별 평지 최대 ×1.2 + 0.02 를 넘는 반사가 연속 2 회(40 ms)면 감지 → 6 V·4.8 V 모두 평지 오감지 0,
  4 cm 턱을 앞바퀴 앞 약 16–17 cm 에서 잡음. h 130 은 IR 이 약간 위를 봐서 턱에 닿을 때까지 못 잡음.
  걸음만으로는 4 cm 턱을 못 넘고 앞에서 멈춤(넘어짐 없음). 앞 초음파는 턱 윗면을 약 80 cm 앞에서 잡음(바닥 제외 가정).
- IMU: 보행 중 가속도만으로 기울기 최대 23° 오차, 상보 필터(0.98) 로 roll 5.3° / pitch 12.4° 최대.

## 미로 자율주행 (2026-11-24, `maze.py`, `maze_nav.py`) — 사용자 확인 대기
0.5 m 칸 5×4 완전 미로(고정 시드 DFS, 벽 0.3 m), 입구 왼쪽 아래 → 출구 오른쪽 위, 출구 밖 가스원.
`MazeController` = 칸 단위 오른손 법칙 상태머신 (센서값만, 지도 없음 → 아두이노 이식용).
**주행 자세 (사용자 지정 11-24): 강아지 자세(무릎 전부 뒤), IMU 지면 높이 항상 100 mm** → 다리 높이 명령 h 92.3 mm
(서보 처짐 2.7 mm 포함, 주행 중 IMU 99.4–100.6 mm). 무릎 사이각 55.0° (간섭 한계 53.5°), 실제 메시 간섭 0 (최소 1.0 mm).
이 자세는 무게중심이 33 mm 뒤·뒷바퀴 하중 1.7 배라 제자리 회전 중심이 몸통 중심 뒤 59 mm → 돌기 전에 5.9 cm 전진해
회전 중심을 칸 가운데에 맞춤 (`icr_y`, 회전 중심 기준 회전 반경 196 mm < 통로 반폭 240). 회전 PWM 0.8 (87°/s) → 끝 0.5.
- 한 칸 이동: 앞벽이 보이면 '칸 가운데 앞 거리'에서 멈춤(절대 기준), 아니면 앞 초음파 감소량 누적 + 옆벽 기둥 검출로 보정.
- 가운데 유지: 좌우 초음파 (k_c/k_yaw = 3 rad/m), 방향은 IMU 자이로 200 Hz 적분 + 멈춤 구간 바이어스 추정(`ImuYaw`).
- 판단: 최근 4 번 측정 중앙값 (실패 겹치면 0.6 s 까지 보류). 회전: PWM 1.0 → 25° 남으면 0.75 (0.7 아래는 스키드 마찰로 거의 안 돎).
- 목표: MQ2 경보(출구 밖 가스원) 또는 좌·앞·우 모두 열림(미로 밖). 걸리면 0.4 s 후진.
- 검증 (강아지 자세, 초음파 ±3 mm·실패 3 %, 자이로 바이어스·잡음): 기본 미로 12 회 + 다른 미로 2 개 + 잡음 2 배 → 20 회 모두
  정답 경로와 판단 일치·출구 도착, 벽 접촉 0 (짧은 접촉 3 회, 각 2 s 이하). 기본 미로 84 s.
  (이전 out 배치 h 170 판도 20 회 통과, 93 s — 회전 중심이 몸통 중심이라 icr_y = 0, 회전 PWM 1.0 / 0.75 필요)
- 초음파 모델에 입사각 한계(40°, 가정) 추가: 벽을 스치듯 맞으면 메아리 없음 (없으면 옆벽이 앞 1 m 로 계속 보임).
```bash
QUAD_ROBOT=robot_dynamic2 python3 maze_nav.py --video     # → out_robot_dynamic2/maze_path.png, videos/maze_nav.mp4 (2배속)
```

## 시험장 임무 (2026-11-24, `arena.py`, `mission.py`, `climb.py`) — 사용자 확인 대기
- `arena.py`: hallway2.stp → 벽(문 홈 5 개)·험지 3 층(30/50/70 mm)·상자. `mission.py [--video] [--seed N] [--no-terrain]`.
- 임무: 오른쪽 벽 따라가기 → 문 홈(오른쪽 초음파 거리 '점프' ≥ 8 cm) 정지·MQ2 4 s → 상자 회피·복귀 → 가스 > 150 ppm 정지 + 블루투스 `GAS_ALERT`.
- 턱 넘기 `climb.Climber`: IR 반사 → 앞다리 둘 → 뒷다리 둘 (무게중심 여유 18 mm 맞춰 발 전체 이동, IMU 로 착지 감지).
  단일 턱 40–60 mm 확실, 70 mm 경계(2 번 중 1 번 안전 포기), 72 mm 이상은 앞왼발로 높이 재고 물러남. 바퀴만은 20 mm.
- 수평 유지 `climb.Legs`: 고관절 모서리 높이 = IMU '위' 방향 · 위치, 주행 k 0.40 / 턱 넘을 때 0.12. 울퉁불퉁 길 PWM 0.45: roll RMS 1.1–1.4° → 0.4–0.7°, pitch 2.2–2.4° → 0.9–1.3°.
- 시험장 험지: 50 mm 턱 뒤 19–22 cm 에 20 mm 턱 (로봇 길이 23 cm 보다 짧음) → 뒷다리 자세로는 못 넘음, 되돌아 나와 왼쪽으로 돌아감(`STEP_SKIP`). 11 시드 접촉 0, 가스 경보까지.
- 계단 순서(`CT["stair_mode"]="legs"`, 앞다리를 다음 층에 먼저)와 무게중심 +18 mm(배터리 앞으로, `com_y0`) 도 시험: 50→+20 mm·디딤판 20 cm 에서
  legs 는 뒷다리 들 때 여유 4 mm, 무게중심 앞으로는 앞다리 들 때 여유 1 mm → 둘 다 최소 10 mm 미달로 물러남. 기본은 "undo".
- IR 프레임(앞 정강이)은 강아지 자세에서 17.5° 위를 봄 → 50 mm 이상만 보임. 장착 32° 아래로: 30 mm 부터, 40°: 15–20 mm 부터 (`vsensors` `ir_tilt_deg`).

## 발표 슬라이드 (2026-11-23)
`python3 slides/build_gait_slide.py --png` → `slides/gait_slide.html` (+ 3840×2160 PNG). 수치는 `slides/height_perf.json`,
`slides/gait_compare.json` (MuJoCo 재측정). 주의: `robot/robot.urdf` 는 11-18 에 export (16) 로 덮어써져 옛 로봇이 아님. 옛 1 kg 시험 로봇은 `robot_export9/` 로 복원
(`QUAD_ROBOT=robot_export9 python3 sim.py --view --demo 3 --gaits out/gaits_placo.json` = placo 정적 걸음 재생).

## dynamic2 (export 16, 2026-11-18)
`QUAD_ROBOT=robot_dynamic2`. 바뀐 점: HC-SR04 3 → 5 개 (앞 대각선 ±45° 2 개 추가), arduino 메시. 나머지 형상·치수 동일.
`python3 convert_dynamic1.py src_exports/export16/robot.urdf --out robot_dynamic2` (조인트 이름 중복은 이제 자동 수정).
dynamic1 ES 걸음새를 그대로 씀: 10 조건 전진 30~33 / 후진 31~34 cm/s / 회전 0.45~0.72 rad/s, 낙상 0, 충돌 0 (새 센서 포함).
초음파 5 개는 몸통 판 안쪽 구멍 뒤에 있어서 보통 화면에선 구멍 속 회색 원판으로만 보임 (`out_robot_dynamic2/front_sensors.png`).

## 로봇 고르기: dynamic1 (export 14, 2026-11-18)
`QUAD_ROBOT=robot_dynamic1` 이면 모든 스크립트가 `robot_dynamic1/` 로봇과 `out_robot_dynamic1/` 결과를 씀 (기본 = 옛 `robot/`).
- `convert_dynamic1.py` : Onshape 원본(몸통 adep_pitch1, 앞 −x) → 이 규약(base_link, 앞 +y, 관절축 +x, FL/FR/BL/BR),
  질량은 export 에 없어서 균일 밀도 총 1 kg, 배터리케이스 메시는 MuJoCo 20 만 면 한계로 5 만 면으로 간소화.
- 원본 URDF 는 왼쪽 뒷다리 조인트 이름이 왼쪽 앞다리와 같음(front_*_left 두 번) → `tail_*_left` 로 바꿔서 씀. **Onshape 메이트 이름 고칠 것.**
- 치수: 고관절 앞 y +70 / 뒤 −100 mm (간격 170), 좌우 ±50, 바퀴 ±69.5 mm, 바퀴 R 30 mm, 몸통 495 g.
```bash
export QUAD_ROBOT=robot_dynamic1
python3 sim.py                       # 4 조건 평가
python3 sim.py --view --demo 4       # 보행 뷰어
python3 es_refine.py                 # 이 로봇용 ES → out_robot_dynamic1/gaits_es.json
```
| dynamic1 (10 조건, 낙상 0, 충돌 0) | 전진 | 후진 | 회전 |
|---|---|---|---|
| 옛 로봇 ES 그대로 | 31~33 cm/s | 30~32 cm/s | 3/4 조건 낙상 ✗ |
| OpenCat 그대로 | 20~21 | 25~26 | 0.18~0.51 rad/s |
| **dynamic1 ES (현재 gaits.json)** | **30~33** | **31~34** | **0.45~0.73 rad/s** |

## 바퀴 주행 (`--wheel`, 2026-11-17)
다리는 주행 자세(고관절 −30°, 무릎 +60°, 무릎 뒤)로 고정하고 TT 모터 4 개를 좌우 속도 차로 조향 (스키드 스티어).
TT 모터는 DC 모터 모델: 토크 = 0.08·PWM − (0.08/21)·ω [N·m] (추정값, `SIM` 블록). PWM·자세는 `DRIVE` 블록.
```bash
python3 sim.py --wheel                     # 주행 표 (명목·모터 약함·몸통 무거움)
python3 sim.py --view --wheel              # 뷰어: ↑↓←→ 주행, Space 정지  (--demo 1 이면 3 s 씩 자동)
```
바닥 마찰 0.5, PWM 0.8: 전진 41 / 후진 42 cm/s (직진 드리프트 0), 제자리 회전 ±0.86 rad/s (모터 약하면 0.39).

## 걸음새 출처별 성능 (MuJoCo, 4 조건, 2026-11-16)
| 걸음새 | 전진 | 후진 | 회전 | 비고 |
|---|---|---|---|---|
| placo 정적 crawl (gait.py 최적화) | 3.5~4.0 cm/s | 3.8~4.2 cm/s | 0.08~0.18 rad/s | 보폭 3.5 cm, 너무 보수적 → `out/gaits_placo.json` |
| OpenCat wkF/bk/vtL/vtR @30 Hz | 20~21 cm/s | 25~26 cm/s | 0.13~0.38 rad/s | 바퀴 마찰과 무관하게 같은 속도 = 진짜 걸음 |

OpenCat 각도 규약은 데이터로 판별: 무릎이 뒤를 향하는 쪽(`knee_bwd`)에서만 wkF 지지 구간 발이 뒤로 감.
OpenCat crF 는 앞 정강이가 PCA9685·HC-06 에 1.6 mm 침투 → 제외 (`sim.selfcheck`).
OpenCat 걸음새 데이터: PetoiCamp/OpenCat `src/InstinctBittle.h`, MIT License © 2022 Rongzhong Li (`opencat_gaits.json` 에 표기).

```bash
python3 opencat.py test                                          # 전 걸음새 × 재생속도 × 보폭 표
python3 opencat.py export fwd=wkF@30 bwd=bk@30 left=vtL@30 right=vtR@30
python3 es_refine.py                                             # ES 다듬기 → out/gaits_es.json
```

## 실기 전에 할 것 (스케치 맨 위 TUNE)
0. **서보 장착 중심**: `H` → 모든 서보 중심 펄스 = `GAIT_ZERO_CDEG` 자세 (OpenCat 세트: 고관절 −40°, 무릎 +70°,
   무릎이 뒤를 향함). 이 자세에서 서보 혼을 끼운다.
1. **배선**: `SERVO_CH` (PCA9685 채널), `L298_EN/IN1/IN2` (바퀴 브레이크 핀). 기본값은 가정.
2. **미세 보정**: `H` 자세가 어긋나면 관절별 `SERVO_CENTER_US` 조정.
3. **방향**: 관절 하나씩 `SERVO_SIGN` 확인 — URDF 양(+)회전 = 오른쪽(+x) 축 기준 오른손,
   즉 고관절 + 면 무릎이 **앞으로**, 무릎 + 면 발이 **앞으로** 간다.
4. **바퀴 잡힘 실측**: 브레이크 켠 채 바퀴에 실 감고 물병 매달아 돌기 시작하는 질량 m →
   `sim.py` 의 `wheel_frictionloss = m × 9.8 × 0.0275` (N·m). 지금은 모름 → 0.008~0.5 범위로 평가 중.
   L298N 브레이크는 단락 제동이라 저속에선 거의 안 잡힘(바이폴라 전압강하 ~2 V 추정) → 실제로는 기어박스 마찰이 잡는다.
