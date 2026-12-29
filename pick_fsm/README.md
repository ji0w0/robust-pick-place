# 재확인과 재시도 상태 머신 (C++17 초안)

집기 직전에 물체가 밀리거나 미끄러워도 다시 확인하고 재시도하는 로봇팔 제어 로직입니다. ROS 2, MoveIt 2, Isaac Sim 없이 빌드하고 테스트할 수 있습니다. Isaac Sim에는 [pick_moveit](../pick_moveit/README.md)으로 연결했고, 실제 로봇에는 연결하지 않았습니다.

## 빌드와 테스트

CMake 3.16 이상과 C++17 컴파일러만 있으면 됩니다.

```
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
./build/pick_demo
```

`pick_demo`는 세 가지 상황에서 A, B, C의 상태 흐름을 출력합니다. 가짜 세계에는 충돌과 마찰이 없으므로, 여기서 나온 성공 여부와 시간을 실험 결과로 쓰면 안 됩니다.

| 위치 | 내용 |
| --- | --- |
| `include/pick_fsm/interfaces.hpp` | 로봇팔, 집게, 물체 위치, 시계 인터페이스 |
| `include/pick_fsm/pick_state_machine.hpp`, `src/` | 상태 머신, 제어기 설정, 결과 |
| `fake/fake_world.hpp` | Isaac Sim 대신 쓰는 가짜 구현 |
| `test/`, `demo/` | 테스트 17개, 상태 흐름 출력 |

## 상태 흐름

```mermaid
stateDiagram-v2
    state "대기" as Idle
    state "접근" as Approach
    state "위치 재확인 (B, C)" as Recheck
    state "집기" as Grasp
    state "파지 확인" as Verify
    state "옮기기" as Transport
    state "놓기" as Place
    [*] --> Idle
    Idle --> Approach: start()
    Approach --> Recheck: B, C
    Approach --> Grasp: A
    Recheck --> Recheck: 밀렸으면 접근 위치 수정
    Recheck --> Grasp
    Grasp --> Verify: 집게를 닫음, 또는 내려가다 막힘
    Verify --> Transport: 쥐고 있음
    Verify --> Approach: 놓침, 재시도 남음 (C)
    Transport --> Place
    Place --> Idle: 완료
```

실패하면 어느 상태에서든 팔을 멈추고 원인을 기록한 뒤 대기로 돌아갑니다.

| 제어기 | 설정 |
| --- | --- |
| A | `ControllerConfig::A()`: 재확인 없음, 재시도 0회 |
| B | `ControllerConfig::B()`: 재확인 있음, 재시도 0회 |
| C | `ControllerConfig::C()`: 재확인 있음, 재시도 최대 2회 |

| 실패 원인 | CSV 값 | 기록되는 경우 |
| --- | --- | --- |
| 경로 계획 실패 | `planning_failed` | 경로를 못 찾음. 실행이 중단된 경우도 포함하고 `detail`로 구분 [추측] |
| 못 잡음 | `grasp_failed` | 들어 올린 뒤 쥐고 있지 않고, 남은 재시도가 없음. 내려가다 물체에 막힌 경우도 포함하고 `detail`로 구분 |
| 떨어뜨림 | `dropped` | 파지 확인 뒤에 놓침. 놓은 물체가 목표에서 5 cm 넘게 벗어난 경우도 포함 [추측] |
| 시간 초과 | `timeout` | 재시도를 포함해 60초가 넘음 [추측] |

## 설계 이유

**왜 A, B, C를 클래스 3개로 나누지 않았나?** 비교하려는 차이가 재확인 여부와 재시도 횟수뿐이기 때문입니다. 코드가 하나이고 설정값 두 개만 다르면, 성공률 차이를 다른 코드 차이로 의심할 여지가 줄어듭니다.

**왜 `tick()` 방식인가?** 이동이 끝날 때까지 기다리는 함수로 짜면 그동안 시간 초과나 떨어뜨림을 확인할 수 없습니다. `tick()`은 바로 반환하므로 옮기는 중에도 매번 확인합니다. 대신 상태마다 어느 단계인지 직접 기억해야 해서 코드가 조금 길어집니다.

**왜 로봇 호출을 인터페이스로 분리했나?** 미끄러짐이나 계획 실패를 원하는 순간에 만들어 재시도 로직을 바로 검사하기 위해서입니다. MoveIt 연동이 안 되어 Isaac Sim 내장 제어기로 바꾸더라도 상태 머신은 그대로 씁니다.

**왜 들어 올린 뒤에 파지를 확인하나?** 집게가 닫힌 직후에는 쥔 것처럼 보여도 들면 미끄러질 수 있습니다. 집게 폭과 물체 위치를 함께 봅니다. 폭만 보면 다른 것에 걸린 경우를, 위치만 보면 물체가 가까이 놓여만 있는 경우를 구분하기 어렵습니다.

**A와 B도 파지 확인을 하는 이유는?** 못 잡음과 떨어뜨림을 같은 기준으로 구분하기 위해서입니다. 확인은 셋 다 하고, 실패했을 때의 행동만 다릅니다.

**왜 재시도할 때 접근부터 다시 하나?** 실패한 파지가 물체를 밀었을 수 있어서 이전 위치를 믿을 수 없습니다. 집게를 열고 0.5초 기다린 뒤 위치를 새로 읽습니다.

**왜 내려가다 막힌 것을 못 잡음으로 보나?** 경로는 찾았는데 밀린 물체를 손가락이 눌러 못 내려간 것이기 때문입니다. 처음에는 경로 계획 실패로 기록했습니다. 그러면 원인이 틀릴 뿐 아니라 C가 재시도하지 않고 끝납니다. Isaac Sim에서 물체를 손가락 쪽으로 밀어 보고 찾았습니다. 이제 팔을 들어 올려 물체에서 뗀 뒤, 놓쳤을 때와 똑같이 처리합니다.

**왜 시간 초과를 한 곳에서 검사하나?** 상태마다 넣으면 하나만 빠져도 무인 실험이 밤새 멈출 수 있습니다. `tick()` 맨 앞에서 검사하면 어떤 상태에서 멈춰도 끝납니다.

**알고 있는 한계는?** 마지막 재확인 뒤, 내려가는 동안 밀리면 B는 놓칩니다. C는 재시도로 만회할 수 있습니다. 또 물체 위치로 시뮬레이터의 정확한 값을 쓰므로, 실제 로봇에서는 인식 오차를 따로 다뤄야 합니다.

## ROS 2와 MoveIt 2를 붙일 위치

`src/`와 `include/`는 고치지 않고, 인터페이스 4개를 별도 ROS 2 패키지에서 구현합니다. 네 개 모두 [pick_moveit](../pick_moveit/README.md)에 있습니다.

| 인터페이스 | 붙일 것 | 주의할 점 |
| --- | --- | --- |
| `IArm` | `MoveGroupInterface`의 `setPoseTarget()`, `plan()`, `execute()`, `stop()` | `plan()`과 `execute()`는 끝날 때까지 기다리므로 별도 스레드에서 실행하고 `status()`에는 결과만 전달 |
| `IGripper` | MoveIt의 `hand` 그룹 또는 집게 액션 | 물체에 막혀 멈춘 것은 실패가 아니라 `settled() == true` |
| `IObjectTracker` | Isaac Sim이 보내는 큐브 위치 토픽 | 메시지가 오래되면 `nullopt`. 로봇 베이스 좌표계로 변환하고, 큐브의 yaw는 집기 쉬운 각도로 정리 |
| `IClock` | `node->now()`와 `use_sim_time=true` | 벽시계를 쓰면 시뮬레이션이 느릴 때 시간 초과가 잘못 남 |

- **노드:** 타이머(예: 50 Hz)에서 `tick()`만 호출합니다. 실험 관리자의 시작 요청은 `start()`로, `result()`는 CSV로 연결합니다.
- **내려가고 올라가는 동작:** 일반 경로 계획은 옆으로 돌아올 수 있습니다. 짧은 수직 이동은 `computeCartesianPath()`로 직선으로 만드는 편이 안전합니다.
- **`stop()`:** `asyncExecute()`가 끝난 뒤에야 `stop()`이 적용됐다는 [사례](https://discourse.openrobotics.org/t/how-to-stop-an-ongoing-trajectory-execution-in-moveit2/42773)가 있습니다. `pick_moveit`에서는 이동 중 정지를 3번 측정해 모두 멈췄습니다. 옮기는 중 떨어뜨렸을 때도 바로 실패로 끝나는 것을 확인했지만, 그때 팔이 멈춘 거리는 따로 재지 않았습니다.
- **집게 닫기:** Isaac Sim 5.1.0 [MoveIt 튜토리얼](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/ros2_tutorials/tutorial_ros2_moveit.html)도 일부 PC에서 `close` 실행이 실패로 나올 수 있다고 적고 있습니다. 액션의 성공 여부보다 손가락이 멈췄는지로 판단하세요. 이 튜토리얼의 그룹 이름은 `panda_arm`과 `hand`입니다.
- **TCP:** 상태 머신은 손가락 끝 사이의 점을 기준으로 명령합니다. MoveIt이 손목이나 손 링크를 기준으로 하면 어댑터에서 차이를 더해야 합니다.
- **테스트:** ROS 2 패키지로 옮길 때 테스트의 `CHECK`를 `ament_cmake_gtest`로 바꾸면 됩니다.

## 추측한 값

모두 `Params`에 모았습니다. Isaac Sim 예비 실험으로 맞추되, A, B, C에는 같은 값을 쓰세요.

| 값 | 기본 | 근거 |
| --- | --- | --- |
| 접근 높이, 들어 올리는 높이 | 12 cm, 10 cm | 5 cm 큐브를 가정 |
| 재확인 허용 오차 | 5 mm | 가장 약한 밀기인 1 cm보다 작게 |
| 접근 위치 수정 | 시도마다 최대 3회 | 계속 밀려도 끝없이 쫓지 않도록 |
| 쥐었다고 보는 기준 | 폭 2 cm 이상, TCP와 4 cm 이내 | 5 cm 큐브를 가정 |
| 놓기 허용 오차 | 5 cm | 기획에 기준이 없음 |
| 제한 시간 | 60초 | 기획의 1회 30초에 재시도 여유를 더함 |

집게는 항상 위에서 아래로 접근한다고 가정했습니다.
