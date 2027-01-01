# Robust Pick & Place

집기 직전에 물체가 밀리거나 미끄러워도, 위치를 다시 확인하고 재시도해서 옮기는 로봇팔 제어 프로젝트입니다. 제어기 다섯 개를 같은 조건에서 비교해, 재확인과 재시도가 성공률을 얼마나 바꾸는지 측정합니다.

> **현재 상태:** C++로 팔과 집게를 움직이고([측정 결과](pick_moveit/README.md)), [작업 장면](isaac_scene/README.md)에서 상태 머신으로 큐브 1개를 집어 상자로 옮깁니다. 방해를 일부러 주어 A, B, C의 차이와 실패 원인 4가지가 맞게 기록되는지 [점검](pick_moveit/README.md#방해를-주고-점검한-결과-2026-12-30)했습니다. [실험 관리자](experiment/README.md#실험-관리자)로 방해 없이 50회를 연속 실행해 [50회 모두 성공](experiment/README.md#예비-실험-결과-2026-12-30)했습니다(제어기 A, 큐브 위치는 시뮬레이터의 정답). 미끄러움의 마찰값은 [예비 실험](experiment/README.md#미끄러움-마찰값-정하기-2026-12-30)으로 정했습니다. 그 마찰에서 C가 옮기다 떨어뜨리면 그대로 끝나는 것을 보고, 떨어뜨려도 다시 집는 D를 더했습니다. 미끄러운 큐브로 20번씩 돌린 [예비 비교](experiment/README.md#떨어뜨린-뒤-다시-집기-c와-d-2027-01-01)에서 C는 8번, D는 17번 성공했습니다(큐브 위치는 시뮬레이터의 정답). 큐브 위치를 카메라로 구하기 위해 [고정 카메라](isaac_scene/README.md#고정-카메라)를 놓고 [위치 계산](cube_vision/README.md)을 만들었습니다. 정답과 비교한 오차는 접근과 재확인 단계에서 최대 0.15 mm였습니다(잡음 없는 시뮬레이션 영상). 이 위치로 방해 없이 집어 [20회 모두 성공](experiment/README.md#카메라로-보고-집기-2027-01-01)했고(제어기 A), 네 조건에서 A, B, C, D를 5번씩 시험으로 돌렸습니다. 다섯 제어기를 비교하는 본 실험은 아직 하지 않았습니다.

## 비교하는 제어기

| 제어기 | 위치 재확인 | 못 잡으면 재시도 | 떨어뜨려도 재시도 |
| --- | --- | --- | --- |
| A | 없음 | 없음 | 없음 |
| B | 있음 | 없음 | 없음 |
| C | 있음 | 최대 2회 | 없음 |
| D | 있음 | 둘을 합쳐 최대 2회 | 둘을 합쳐 최대 2회 |
| R (강화학습, 아직 없음) | 규칙 없이 학습한 동작 | 규칙 없이 학습한 동작 | 규칙 없이 학습한 동작 |

A, B, C, D는 같은 코드에 설정값 세 개만 다르고, 한 단계마다 기능이 하나씩 늘어납니다. 그래야 성공률 차이를 재확인과 재시도의 효과로 볼 수 있습니다.

실험은 방해 없음, 밀기 3 cm와 5 cm, 미끄러움(큐브 마찰 0.26)의 4개 조건에서 제어기마다 50회씩 1000회, 카메라 영향 비교 100회, 모두 1100회를 계획하고 있습니다.

## 폴더 구조

```
robust-pick-place/
├── pick_fsm/      재확인과 재시도 상태 머신 (C++17)
│   ├── include/   인터페이스, 상태 머신, 설정값
│   ├── src/       상태 머신 구현
│   ├── fake/      시뮬레이터 대신 쓰는 가짜 세계
│   ├── test/      테스트
│   └── demo/      상태 흐름 출력
├── pick_moveit/   MoveIt 2로 팔과 집게를 움직여 큐브를 집는 ROS 2 패키지 (C++17)
├── cube_vision/   카메라 영상으로 큐브 위치를 구하는 ROS 2 패키지 (C++17)
├── isaac_scene/   Isaac Sim 작업 장면과 관절 구동 비교 (Python)
├── experiment/    실험 조건, 실행 목록, 자동 실행과 결과 기록 (Python)
└── .github/       PR마다 빌드와 테스트 실행
```

자세한 설명은 [pick_fsm/README.md](pick_fsm/README.md)와 [experiment/README.md](experiment/README.md)에 있습니다. ROS 2 연동은 [pick_moveit/README.md](pick_moveit/README.md)에 있습니다. Isaac Sim 장면은 [isaac_scene/README.md](isaac_scene/README.md)에 있습니다. 카메라로 큐브 위치를 구하는 방법과 오차는 [cube_vision/README.md](cube_vision/README.md)에 있습니다.

## 실행해 보기

상태 머신은 CMake와 C++17 컴파일러만 있으면 됩니다.

```bash
sudo apt install build-essential cmake
cmake -S pick_fsm -B build
cmake --build build
ctest --test-dir build --output-on-failure
./build/pick_demo
```

`pick_demo`는 충돌과 마찰이 없는 가짜 세계에서 돌아갑니다. 출력된 성공 여부는 실험 결과가 아닙니다.

실험 도구는 Python 표준 라이브러리만 씁니다.

```bash
python3 experiment/experiment_log.py status
```

## 개발 환경

Ubuntu 24.04, Isaac Sim 5.1.0, ROS 2 Jazzy, GPU 메모리 12 GB를 기준으로 합니다.
