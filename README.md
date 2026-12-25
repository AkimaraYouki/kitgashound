# Kumoh Gas Hound

복도를 혼자 돌면서 문 앞마다 가스를 재고, 가스가 새면 휴대폰으로 알려 주는 바퀴 다리 4족 로봇입니다. 평지는 바퀴로 달리고, 75mm 턱은 다리를 써서 넘고, 바퀴를 쓰지 않고 네 다리로 걸을 수도 있습니다.

금오공과대학교 모빌리티기초설계2 텀프로젝트 4조, 2026.12.
박수호(로봇 개발, 제작 총괄), 이민우(프린팅, 부품 구입 총괄), 박다원(시연 테스트 환경 제작 총괄).

![Arduino Mega 2560](https://img.shields.io/badge/Arduino-Mega%202560-00878F?logo=arduino)
![MuJoCo](https://img.shields.io/badge/MuJoCo-3-1F6FEB)
![Onshape](https://img.shields.io/badge/CAD-Onshape-0F7CFF)

<p align="center">
  <img src="docs/media/real_course.gif" width="49%" alt="복도 코스 주행 (실기, 7배속)">
  <img src="docs/media/real_walk.gif" width="49%" alt="4족 보행 (실기, 2배속)">
</p>
<p align="center">
  <img src="docs/media/climb_real_vs_sim.gif" width="99%" alt="75mm 턱 넘기, 실기와 시뮬레이션">
</p>
<p align="center"><sub>위: 복도 코스 주행(실기, 7배속), 4족 보행(실기, 2배속). 아래: 75mm 턱 넘기. 왼쪽이 실기, 오른쪽이 같은 관절 각도 표를 넣은 시뮬레이션입니다.</sub></p>

<p align="center"><a href="#개요">개요</a> · <a href="#하드웨어">하드웨어</a> · <a href="#기구학">기구학</a> · <a href="#제어-구조">제어 구조</a> · <a href="#결과">결과</a> · <a href="#시행착오">시행착오</a> · <a href="#발표-자료와-보고서">발표 자료와 보고서</a> · <a href="#폴더-구조">폴더 구조</a> · <a href="#실행">실행</a> · <a href="#복구-상태">복구 상태</a></p>

## 개요

학교 복도의 가스경보기는 대부분 천장 근처에 붙어 있는데, LPG나 부탄처럼 공기보다 무거운 가스는 바닥에 먼저 깔립니다. 그래서 바닥 높이에서 직접 돌아다니며 재는 로봇을 만들었습니다.

앱에서 코스 시작을 한 번 누르면 그다음부터는 사람이 손을 대지 않습니다.

1. 오른쪽 벽과 20cm 거리를 두고 복도를 따라갑니다.
2. 벽이 움푹 들어간 곳을 문으로 보고, 30cm 더 가서 멈춘 뒤 4초 동안 가스를 잽니다.
3. 가스 값이 문턱을 넘으면 그 자리에 멈추고 휴대폰으로 경보를 보냅니다. 앱에서 확인을 누르면 하던 일을 이어 갑니다.
4. 길을 막은 상자는 피해서 돌아가고, 75mm 턱은 다리를 써서 넘습니다.

과제 조건인 오감 센서는 MQ-2 가스 센서(후각)로, 가점 조건인 서로 다른 감각 두 가지는 정강이 리밋 스위치(촉각)를 더해 채웠습니다.

## 하드웨어

| 항목 | 사양 |
|---|---|
| 질량, 크기 | 1.57kg, 높이 약 30cm |
| 다리 | 다리마다 MG996R 서보 2개(고관절, 무릎), 허벅지와 정강이 링크 100mm, 무릎은 네 다리 모두 뒤로 접힘 |
| 바퀴 | 정강이 끝 TT 기어모터 4개, L298N 2개(몸 좌우에 하나씩), 스키드 조향 |
| 제어 | Arduino Mega 2560 하나, 서보와 모터 PWM은 PCA9685 |
| 센서 | 초음파 HC-SR04 5개(정면 F, 대각 FL FR, 옆 L R), IMU MPU6050, 가스 MQ-2 2개, 왼쪽 앞 정강이 리밋 스위치 1개 |
| 통신 | HC-06 블루투스 9600bps, 안드로이드 관제 앱 |
| 제어 주기 | IMU 200Hz, 다리 서보 50Hz, 초음파와 FSM 15Hz |

<p align="center">
  <img src="docs/media/robot_real.png" height="300" alt="실물">
  <img src="docs/media/robot_cad.png" height="300" alt="CAD">
</p>
<p align="center">
  <img src="docs/media/robot_parts.png" width="49%" alt="부품 배치">
  <img src="docs/media/sensor_layout.png" width="40%" alt="초음파 배치">
</p>

몸통과 다리는 Onshape로 설계해 3D 프린팅했습니다. 생김새는 Unitree Go2-W에서 아이디어를 얻었습니다. 관절 한계는 조립 모델의 메시로 충돌 검사를 해서 정했고, 무릎은 127°까지 씁니다.

<details>
<summary>배선도</summary>
<p align="center"><img src="docs/media/wiring.png" width="90%" alt="배선도"></p>
</details>

## 기구학

<p align="center">
  <img src="docs/media/leg_ik.gif" width="40%" alt="다리 역기구학">
  <img src="docs/media/kin_eqs.png" width="55%" alt="순기구학과 역기구학 식">
</p>

고관절 각 $q_h$, 무릎 각 $q_k$, 링크 길이 $L = 100$mm로 두고 고관절을 원점으로 발끝 위치 $(y, z)$를 구합니다.

$$y = L\sin q_h + L\sin(q_h + q_k), \qquad z = -L\cos q_h - L\cos(q_h + q_k)$$

$$q_k = \cos^{-1}\frac{y^2 + z^2 - 2L^2}{2L^2}, \qquad q_h = \operatorname{atan2}(y, -z) - \operatorname{atan2}(L\sin q_k,\ L + L\cos q_k)$$

발끝이 고관절 바로 아래 160mm에 있으면 $q_k = 73.7°$, $q_h = -36.9°$입니다. 바퀴에는 조향축이 없어서 좌우 바퀴 속도 차로 돕니다($u_L = v - k_s\omega$, $u_R = v + k_s\omega$). 엔코더가 없어서 속도는 자를 대고 쟀고, PWM 50%에서 25cm/s, 65%에서 34cm/s였습니다.

## 제어 구조

### 코스 주행 FSM

<p align="center"><img src="docs/media/fsm_course.png" width="100%" alt="코스 주행 상태전이도"></p>

상태 9개(대기, 벽 따라가기, 문 가스 측정, 오른쪽 회전, 왼쪽 회전, 상자 회피, 턱 넘기, 우회, 가스 경보), 전이 17개입니다. 강의의 상태전이도 형식대로 상태마다 출력을, 화살표마다 전이 조건을 적었고, 코드도 같은 구조의 switch-case로 짰습니다.

| 판단 | 방법 |
|---|---|
| 코너와 상자 구분 | 정면이 12cm 안으로 막히면 멈추고 0.33초 동안 5번 잽니다. 왼쪽 대각 FL이 35cm보다 가까우면 코너로 보고 왼쪽으로 돌고, 멀면 상자로 보고 피해 갑니다 |
| 턱과 높은 장애물 구분 | 리밋 스위치가 40ms 넘게 눌리고, 정면 초음파 20cm 안에 물체가 없을 때만 턱으로 봅니다 |
| 코스 끝 | 오른쪽 벽이 사라지면 돌고, 돈 뒤 PWM 45%로 5.5초(약 1.2m) 가는 동안 벽이 없으면 멈춥니다 |
| 가스 경보 | 어느 상태에서든 원시 ADC 값이 문턱을 넘으면 들어갑니다. 센서마다 4번 평균, 두 센서 중 큰 값, 시연 문턱 300(기본 245, 앱에서 바꿈) |

### 벽 거리 PID

<p align="center">
  <img src="docs/media/pid_eqs.png" width="45%" alt="PID 식">
  <img src="docs/media/pid_block.png" width="53%" alt="PID 블록도">
</p>

오른쪽 벽 거리 $d_R$을 20cm로 맞춥니다. $K_P = 12$, $K_I = 1.2$, $K_D = 4$입니다. D항에는 15Hz 초음파 거리를 미분하지 않고, 자이로로 구한 로봇 방향과 벽 방향의 차 $\psi_w - \psi$를 넣었습니다. 벽과 θ만큼 틀어진 채 가면 거리가 $v\sin\theta$로 변하므로 각도가 미분항 역할을 합니다. 적분은 오차 4cm 안에서만 쌓고 ±10°로 묶어 와인드업을 막았습니다.

### 턱 넘기

<p align="center"><img src="docs/media/fsm_climb.png" width="100%" alt="턱 넘기 세부 FSM"></p>

처음에는 센서로 판단하면서 다리를 하나씩 드는 방식이었는데, 실기에서는 MG996R이 무게 때문에 처지면서 계속 넘어졌습니다. 그래서 자세를 하나씩 잡아 각도 표로 만들고 그대로 재생하는 방식으로 바꿨습니다. 앞무릎을 꿇어 턱에 대고, 앞 두 발과 뒤 한 발로 삼각형을 만들어 버티는 것이 핵심이었습니다.

다가감(PWM 40%, 스위치가 눌릴 때까지), 밀기(PWM 30%, 0.6초), 살짝 후진(20mm), 각도 표 재생(24단계, 19.1초, 50Hz 보간) 순서로 넘고, 끝나면 벽 따라가기로 돌아갑니다. 다가감 1.4초 경과, 기울기 50° 초과, 시작 후 60초 경과 중 하나면 우회합니다.

### 4족 보행

<p align="center">
  <img src="docs/media/fsm_walk.png" width="58%" alt="보행 FSM">
  <img src="docs/media/sim_walk.gif" width="40%" alt="보행 시뮬레이션">
</p>

걸음새는 OpenCat 걸음을 시작점으로 잡고, 발끝 궤적을 푸리에 급수로 두어 CMA-ES로 다듬었습니다. 최종 걸음 표는 36프레임, 한 주기 0.92초이고, 좌우 보폭의 부호로 전진, 후진, 회전을 나눕니다. 걷기로 코스를 돌 때도 같은 코스 FSM을 쓰고, 출력만 좌우 PWM 대신 좌우 보폭 명령으로 바뀝니다.

## 결과

<p align="center"><img src="docs/media/sim_course_fsm.gif" width="90%" alt="코스 주행 시뮬레이션, 상태 표시"></p>
<p align="center"><sub>MuJoCo 코스 주행. 오른쪽에 지금 상태, 아래에 관절 각도와 바퀴 PWM을 표시했습니다.</sub></p>

| 평가 | 결과 |
|---|---|
| 일반 코스 18개 (시뮬) | 54 / 54 완주 |
| 시험장 문 번호 가스 판정 (시뮬) | 5 / 10에서 10 / 10 |
| 벽 PID, 목표보다 8cm 붙여 출발 (시뮬) | 1.5m 뒤 평균 오차 3.4cm에서 1.2cm |
| 폭 50, 55, 60cm 복도의 15cm 상자 (시뮬) | 12 / 12 통과 |
| 리밋 스위치 모델로 40~80mm 턱 (시뮬) | 10 / 10 |
| 75mm 턱 (실기, 2026.12.19) | 각도 표 방식으로 성공 |
| 4족 보행 전진 (시뮬, 실측 1.57kg) | 27.4cm/s, 최대 기울기 0.4° |

## 시행착오

| 문제 | 원인 | 해결 |
|---|---|---|
| 같은 명령인데 서보 각이 다름 | PCA9685 주기를 재 보니 20,000µs가 아니라 17,213µs | 실제 주기로 펄스 계산 |
| I2C 스캔이 3.2초로 느려짐 | 납땜이 붙어 SDA, SCL이 0.1~1.4V에 묶임 | 다시 배선, I2C에 25ms 시간 제한 |
| 블루투스가 끊기고 관절이 튐 | 남은 RAM 608B에 임시 객체 1,876B | 미리 잡은 자리에 객체 생성, 남은 RAM 1,524B |
| 가스가 없는데 1,113ppm | 모듈 부하 저항과 환산식 가정이 다름 | ppm 환산을 버리고 원시 ADC로 판단 |
| 턱 넘기 중 넘어짐 | 서보 처짐이 무게중심 쏠림을 키움 | 리깅 각도 표 방식으로 변경 |
| 걸을수록 한쪽이 올라감 | 걷는 가속도 때문에 IMU 기울기를 잘못 읽음 | 걷기에서는 IMU 수평 유지를 뺌 |

## 발표 자료와 보고서

| 자료 | 파일 |
|---|---|
| 최종 발표 (41장, 영상 포함) | [모빌리티기초설계2 4조 최종발표.pptx](docs/presentations/모빌리티기초설계2%204조%20최종발표.pptx) |
| 최종 발표 초안30 | [모빌리티기초설계2 4조 최종발표 초안30.pptx](docs/presentations/모빌리티기초설계2%204조%20최종발표%20초안30.pptx) |
| 박수호 발표 대본 | [박수호 발표 대본.pdf](docs/presentations/박수호%20발표%20대본.pdf) |
| 개인 개발 보고서 | [docs/reports](docs/reports) |
| 4조가 A+를 받아야 하는 이유 | [docs/reports](docs/reports) |

| 영상 | 내용 |
|---|---|
| [real_course.mp4](docs/videos/real_course.mp4) | 복도 코스 주행, 벽 따라가기와 상자 우회 (실기) |
| [real_walk.mp4](docs/videos/real_walk.mp4) | 4족 보행 (실기) |
| [climb_real_vs_sim.mp4](docs/videos/climb_real_vs_sim.mp4) | 75mm 턱 넘기, 실기와 시뮬레이션 나란히 |
| [sim_course_fsm.mp4](docs/videos/sim_course_fsm.mp4) | 코스 주행 시뮬레이션, 상태 표시 |
| [sim_limit_switch.mp4](docs/videos/sim_limit_switch.mp4) | 리밋 스위치로 턱 감지 (시뮬) |
| [sim_walk.mp4](docs/videos/sim_walk.mp4) | 4족 보행 전진, 후진, 회전 (시뮬) |
| [gait_joints.mp4](docs/videos/gait_joints.mp4) | 보행 관절 움직임 |
| [leg_ik.mp4](docs/videos/leg_ik.mp4) | 다리 역기구학 |
| [assembly_gui.mp4](docs/videos/assembly_gui.mp4) | 서보 영점 조립 GUI |

## 폴더 구조

```
firmware/
  quad_patrol/          제출한 메가 펌웨어 (한 파일판, hex 포함)
  quad_patrol_split/quad_patrol/
                        같은 펌웨어를 파일로 나눈 판
  variants/             조립 GUI 펌웨어(servo_zero_assembly), mission_mega, 배선과 초음파 시험
  compile_cache/        위 코드를 되살린 아두이노 컴파일 캐시 원본
sim/                    MuJoCo 시뮬레이션, 걸음 최적화, 턱 넘기, 코스와 FSM
tools/
  servo_zero_assembly/  서보 영점 조립 GUI, 턱 넘기 각도 표(리깅) 도구
  leg_range/            다리 충돌 각도 분석
docs/
  presentations/        최종 발표 pptx, 대본 pdf
  reports/              개인 개발 보고서, A+ 이유서
  videos/               발표에 쓴 영상
  media/                README 그림과 GIF
  slide_images/         발표 슬라이드에 들어간 그림 (final_p쪽번호)
  build_scripts/        발표 그림과 슬라이드를 만든 스크립트
```

## 실행

펌웨어는 외부 라이브러리 없이 짰습니다. 센서와 PCA9685 드라이버도 데이터시트를 보고 직접 구현했습니다.

보드 패키지 arduino:avr 1.8.8로 다시 컴파일하면 플래시 105,334B(41%), 전역 변수 5,354B(65%)입니다.

```bash
arduino-cli compile --fqbn arduino:avr:mega firmware/quad_patrol
arduino-cli upload -p /dev/ttyACM0 --fqbn arduino:avr:mega firmware/quad_patrol
```

서보 영점과 자세는 USB로 연결한 뒤 조립 GUI로 맞춥니다(pyserial 필요).

```bash
python3 tools/servo_zero_assembly/servo_gui.py
```

## 복구 상태

2026.12.26 원본이 있던 SSD가 포맷되어, 이 저장소는 남은 자료로 다시 모은 것입니다.

- 펌웨어는 아두이노 컴파일 캐시에서 되살렸습니다.
- 시뮬레이션 코드와 발표 제작 스크립트는 작업 기록에서 되살렸습니다. 마지막 판이 아닐 수 있고, 로봇 모델(URDF와 메시) 파일이 없어서 시뮬레이션은 그대로 돌아가지 않습니다.
- 사진과 영상은 발표 파일 안에 들어 있던 것을 꺼냈습니다. 실기 사진과 영상 원본, 관제 앱 소스는 없습니다.
