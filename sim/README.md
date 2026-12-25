# 시뮬레이션

MuJoCo로 걸음새, 턱 넘기, 코스 주행 FSM을 실기에 올리기 전에 시험한 코드입니다. 제어 판단은 아두이노로 그대로 옮길 수 있는 계산만 쓰도록 짰고, `arduino/sil`에서는 메가 펌웨어와 같은 C++ 코드를 PC에서 돌려 확인했습니다(SIL).

## 걸음새

| 파일 | 내용 |
|---|---|
| `gait.py` | placo 전신 IK로 4방향 crawl 루프 생성 |
| `opencat.py` | OpenCat(Petoi, MIT License) Bittle 걸음새를 이 로봇 관절로 옮겨 시험 |
| `es_refine.py` | OpenCat 시드에 관절별 푸리에 잔차를 더해 CMA-ES로 최적화 |
| `es_smooth.py` | 전진 발끝 루프(36프레임)를 푸리에 급수로 두고 흔들림을 줄이도록 다시 최적화 |
| `es_turn_dog.py`, `es_turn_out.py` | 무릎 배치별 회전 걸음새 |
| `optimize.py` | optuna TPE 다음 CMA-ES로 걸음 파라미터 최적화 |
| `footloop.py` | 발끝 궤적 루프와 2링크 IK, 다리 높이를 바꿔 가며 같은 걸음 재생 |
| `walkdrive.py` | 바퀴를 잠그고 걷기만으로 주행 |
| `sim.py` | 걸음 루프를 50Hz로 재생해 4방향 추종과 안정성 평가 |

## 턱 넘기

| 파일 | 내용 |
|---|---|
| `climb.py` | 센서로 판단하며 다리를 하나씩 드는 턱 넘기 상태기계와 몸통 수평 유지 |
| `es_climb.py`, `walkclimb.py` | 걸어서 턱을 넘는 걸음새 |
| `arduino/sil/climb_rig.py`, `rig_play.py`, `rig_to_header.py` | 직접 잡은 자세(리깅)를 각도 표로 만들고 재생, 펌웨어 헤더로 변환 |
| `switch_profile.py` | 정강이 리밋 스위치 레버가 턱에 얼마나 눌리는지 |

## 코스 주행

| 파일 | 내용 |
|---|---|
| `mission.py` | 벽 따라가기, 문 감지와 가스 측정, 장애물 회피, 턱 감지, 가스 경보 |
| `courses.py` | 같은 미션 제어기를 여러 코스에서 돌려 보는 시험 모음 |
| `arena.py`, `arena/extract_hallway.py` | 시험장 복도 CAD(hallway2)를 MuJoCo 장면으로 변환 |
| `maze.py`, `maze_nav.py` | 미로 코스와 칸 단위 오른손 법칙 주행 |
| `vsensors.py`, `sensor_test.py` | URDF 센서 프레임에 붙인 가상 초음파, IMU, 스위치 |

## 기구 검토와 도구

| 파일 | 내용 |
|---|---|
| `front_workspace.py`, `leg_clearance.py` | 실제 메시로 앞다리 작업 영역과 다리, 몸통 간섭 검사 |
| `dog_remap.py` | 낮은 자세 보행에서 앞다리 발끝 루프를 충돌 없는 영역으로 옮김 |
| `export_arduino.py`, `export_footloops.py`, `arduino/tools/export_walk_table.py` | 걸음 표를 펌웨어 헤더(PROGMEM)로 변환 |
| `teleop.py` | 키보드로 바퀴 주행과 보행을 시험하는 MuJoCo 창 |
| `docs/` | 배선 가이드, 코스 모음, FSM 설명 페이지, 개발 기록 |

로봇 모델(URDF와 메시)은 이 저장소에 들어 있지 않아서, 실행하려면 Onshape 모델을 URDF로 내보내 `QUAD_ROBOT` 경로에 두어야 합니다.
