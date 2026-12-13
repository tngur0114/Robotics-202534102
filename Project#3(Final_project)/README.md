# Final Project | LiDAR 장애물 회피에서 Nav2 자율주행까지

202534102 전수혁

**로봇 자율주행 · 고수준 판단 및 저수준 제어**　


[발표 자료 PDF](docs/Final_Project_Presentation.pdf) · [과제 안내](https://github.com/kyu-rae-kim/GachonUniv-Robotics/tree/main/Final_Project) · [빌드 및 실행](#setup) · [파일 구성](#files)

처음에는 전방 장애물과의 거리만으로 모터를 멈췄다. 그러나 모서리에서 같은 방향으로 돌아오는 문제는 한 번의 스캔만으로 알아내기 어려웠다. 그래서 ROS 2에서는 이동 이력을 함께 기록하고, 회전 후 실제로 그 자리를 벗어났는지 확인했다. 이후에는 목적지를 지정하고 좁은 통로를 통과하는 문제, 위치 추정이나 경로 추종에 실패한 뒤 같은 목표로 다시 주행하는 문제를 순서대로 다뤘다.

| 실습 | 확인한 결과 | 시연 및 자료 |
|---|---|---|
| [1. ESP32 장애물 회피](#item1) | 실물 로봇의 바닥 주행과 장애물 앞 방향 전환 | [14초 요약](docs/videos/project1_obstacle_avoidance_14s.mp4) · [전체](docs/videos/project1_demo.mp4) |
| [2. 탈출 FSM과 매핑](#item2) | 탈출 6회 진입, 5회 복귀 확인. 마지막 1회는 회전 중 녹화 종료 | [개선 전](docs/videos/item2_local_minima_before_14s.mp4) · [개선 후](docs/videos/item2_mapping_after_24s.mp4) |
| [3. Narrow World](#item3) | 서·동·북·남 네 방 도달. 남쪽 목표는 한 번 다시 지정 | [네 방 주행](docs/videos/narrow_world_1min.mp4) |
| [4. Behavior Tree 복구](#item4) | 초기 위치 오류와 경로 차단 두 상황에서 기존 목표 도달 | [위치 오류](docs/videos/Final_success_initial_pose.mp4) · [추가 장애물](docs/videos/Final_success_Auto_driving.mp4) |
| [5. 실물 로봇 자율주행](#item5) | 실물 매핑 및 저장 지도 기반 자율주행 실패 | [펌웨어](robot_navigation/firmware/esp32/main/main.cpp) · [통합 실행 구성](robot_navigation/colcon_ws/src/final_project/launch/full_navigation.launch.py) |

### 실습별 제어 방식

| 구분 | 관측과 판단 | 모터까지 전달되는 명령 |
|---|---|---|
| 실습 1 | ESP32가 한 바퀴의 LiDAR 데이터에서 진행 가능한 방향을 판단 | 좌우 바퀴에 PWM 직접 출력 |
| 실습 2 | 회피 노드가 스캔과 오도메트리로 진행 방향 결정. SLAM Toolbox가 별도로 지도 작성 | `TwistStamped` → Gazebo Bridge → Burger |
| 실습 3·4 | AMCL로 지도상 위치 추정, NavFn으로 경로 계획, MPPI로 속도 계산. BT가 재계획과 복구 순서 결정 | `Twist` → Gazebo Bridge → Burger |
| 실습 5 설계 | 실제 엔코더와 LiDAR로 시뮬레이터가 제공하던 관측값을 생성 | `Twist` → micro-ROS Agent → ESP32 → PWM |

<a id="item1"></a>

## 1. Project #1 — ESP32 저수준 장애물 회피

[최종 스케치](robot_navigation/firmware/arduino/demo6/demo6.ino) · [버전별 코드](../Project%231/demos/) · [수도 코드 PDF](docs/project1_pseudocode.pdf) · [실물 시연](docs/videos/project1_demo.mp4)

### 바닥에서 출발하지 못한 원인을 어떻게 좁혔는가

첫 번째 버전은 바닥에서 정상적으로 전진하고 멈췄다. 회피를 추가한 뒤에는 차체를 들면 바퀴가 돌았지만 내려놓으면 움직이지 않는 경우가 있었다. 이때 확인할 것은 두 가지였다. 센서 검사에서 출발이 허용됐는지, 허용됐다면 모터가 바닥에서 출발할 만큼 구동력을 냈는지였다.

| 버전 | 변경한 판단과 제어 | 남은 문제와 다음 조치 |
|---|---|---|
| [demo1](../Project%231/demos/demo1.ino) | 전방 145°~215° 검사. 350 mm 이내 정지, 450 mm 초과 재출발 | 장애물이 그대로 있으면 정지 상태가 지속됐다. |
| [demo2](../Project%231/demos/demo2.ino) | 좌우 제자리 회전과 후진 추가. 동작 중에도 센서를 읽도록 시간을 따로 관리 | 후진 후 `WAIT_TURN`의 네 방향 검사와 회전 조건이 충족되지 않으면 대기가 길어졌다. |
| [demo3](../Project%231/demos/demo3.ino) | 동작했던 전방 검사를 복원하고 연속 두 스캔에서 막힘이 확인되면 회피 | 회전할 때 12개 구간이 모두 유효해야 했고 전방의 6° 연속성 검사도 남았다. |
| [demo4](../Project%231/demos/demo4.ino) | 출발 직후 160 ms 동안 PWM 200 적용. 방향별 70°를 5°씩 14칸으로 검사 | 일부 각도만 비어도 해당 방향을 사용할 수 없었다. |
| [demo5](../Project%231/demos/demo5.ino) | 유효 구간 8개 이상, 연속 빈 구간 최대 2개로 완화 | 누락은 일부 허용했지만 14개 구간의 개수와 연속성을 계속 관리해야 했다. |
| [demo6](robot_navigation/firmware/arduino/demo6/demo6.ino) | 방향별 세 구간의 관측 여부와 최소 거리로 판단. 후진 직후 회전 우선 | 회전 각도와 후진 거리는 바닥 상태와 배터리 전압에 따라 달라질 수 있다. |

### 한 패킷에서 한 바퀴의 스캔을 만들기까지

1. `readPacket()`은 UART2를 230400 baud로 읽는다. 47바이트의 시작 두 바이트가 `0x54 0x2C`인지 확인하고 앞 46바이트로 계산한 CRC와 마지막 바이트를 비교한다.
2. `processPacket()`은 시작각과 끝각을 0.01° 단위에서 도로 변환한다. 0°를 지나는 패킷은 끝각에 360°를 더한다. 양 끝을 포함한 12개 점 사이에는 간격이 11개이므로 각도 차이를 11로 나눈다.
3. `processPoint()`에서 이전 각도보다 180° 넘게 작아지면 한 바퀴의 경계로 본다. 0 mm 이하 또는 12,000 mm 초과인 거리는 제외한다. 방향별 최솟값과 별도로 전 방향 최솟값도 저장한다.
4. 실제 장착 기준 중심각은 전방 180°, 왼쪽 90°, 오른쪽 270°, 후방 0°다. 각 중심에서 ±35°를 보고 −15°와 +15°를 기준으로 세 구간을 나눈다. 세 구간에 모두 유효점이 있으면 `coverage == 0b111`이다. 일부가 비면 `knownDistance()`는 −1을 반환한다.

![LiDAR 패킷 해석과 스캔 처리 수도 코드](docs/images/pseudocode_algorithm_1.png)

### 정지와 출발을 서로 다르게 판단한 이유

전진 중 340 mm가 한 점이라도 들어오면 즉시 멈춘다. 다음 스캔에서 전방이 400 mm로 늘어도 곧바로 직진하지 않는다. 다시 전진하려면 450 mm를 넘어야 하므로 350 mm 부근의 작은 측정 변화에 따라 출발과 정지가 반복되는 현상을 줄일 수 있다. 회피 중에 시작된 스캔은 다음 출발 판단에 사용하지 않는다.

| 상태 | 진입과 동작 | 정지 또는 다음 상태 |
|---|---|---|
| `STOPPED` | 정지 중 시작한 스캔을 기다린다. 전방 관측이 불충분하면 대기한다. | 전방 여유, 회전 공간, 후방 여유 순으로 검사한다. 후진 직후에는 가능한 회전부터 시도한다. |
| `FORWARD` | 전방 > 450 mm. 기동 후 PWM 160 | 전방 ≤ 350 mm 또는 전방 관측 누락 시 정지 |
| `TURNING` | 전체 최솟값과 회전할 쪽의 거리가 모두 220 mm 초과. 좌우 바퀴를 반대 방향으로 PWM 175 구동 | 어느 방향이든 220 mm 이내로 접근하거나 유효점이 없으면 정지. 최대 350 ms 후 다시 스캔 |
| `REVERSING` | 회전 공간이 부족하고 후방 > 450 mm이면 PWM 150으로 후진 | 후방 ≤ 350 mm, 후방 관측 누락 또는 400 ms 경과 시 정지 |

양쪽 모두 회전할 수 있으면 최소 거리가 100 mm 넘게 더 긴 쪽을 선택한다. 차이가 작으면 이전 회전 방향을 유지한다. `updateMotion()`은 패킷 수신이 150 ms 이상 끊기거나 스캔이 400 ms 이상 지연될 때 출력을 끄고 스캔 상태를 초기화한다.

![전진과 후진, 회전 및 재스캔 판단 수도 코드](docs/images/pseudocode_algorithm_2.png)

**실행과 관찰**　Arduino IDE에서 ESP32 보드와 포트를 선택하고 `demo6/demo6.ino`를 연다. 센서 RX/TX는 16/17, 모터 핀은 FR 26/25, FL 19/27, RR 23/12, RL 0/15다. 실제 배선과 방향을 대조하고 바퀴를 띄워 출력 방향부터 확인한다. 115200 baud 시리얼 모니터에서 500 ms마다 출력되는 상태와 F·L·R·B 거리로 정지 이유를 확인한다.

[실물 영상](docs/videos/project1_obstacle_avoidance_14s.mp4)에서 바닥 주행과 방향 전환을 확인했다. PWM과 센서 조건을 함께 변경했으므로 각 변경의 효과를 따로 측정하지는 못했다. 특히 `backedUp`은 직전 후진만 기억한다. 여러 번 회전해 같은 모서리로 돌아오는 문제는 다음 실습에서 위치 이력을 사용해 다뤘다.

<a id="item2"></a>

## 2. 3_lidar — 반복 경로 탈출과 Custom World 매핑

[개선 전 원본 영상](docs/videos/item2_local_minima_before.webm) · [개선 후 원본 영상](docs/videos/item2_mapping_after.webm) · [검증 기록](docs/item2_validation.md) · [실행 방법](#run2)

### 회전 횟수만 세면 놓치는 상황

[수업 코드](robot_navigation/colcon_ws/src/final_project/final_project/simple_escape.py)는 `MOVE`, `TURN`, `ESCAPE` 상태를 사용한다. [비교 제어기](robot_navigation/colcon_ws/src/final_project/final_project/simple_escape_baseline.py)는 가까운 곳에서 두 번 회전하고 다시 막히면 후방을 확인한 뒤 최대 1초 후진하고 150° 회전을 시도한다. 그런데 기준 위치에서 0.10 m만 이동해도 회전 횟수가 초기화된다. 모서리 두 곳을 왕복하면 매번 조금씩 이동하기 때문에 카운터가 누적되지 않는다.

[개선 전 14초](docs/videos/item2_local_minima_before_14s.mp4)에서는 왼쪽 위 모서리와 보라색 가로 장애물 사이를 반복했다. 로봇은 움직이고 있었지만 약 59초부터 168초까지 새로 관측한 면적은 0.08 m²에 그쳤다. 이에 따라 [개선 제어기](robot_navigation/colcon_ws/src/final_project/final_project/simple_escape_fixed.py)에서는 같은 장소를 재방문하는 경우와 한자리에서 움직이지 못하는 경우를 따로 검출했다.

### FSM과 상태 전이

![거리와 방문 이력으로 전이하는 여섯 상태의 FSM](docs/images/item2_fsm.svg)

| 현재 상태 | 판단과 출력 | 전이 조건 |
|---|---|---|
| `MOVE` | 전방 ±30° 최솟값이 0.55 m 초과면 0.17 m/s, 0.30 m 초과 0.55 m 이하면 0.09 m/s | 0.30 m 이하면 보통 `TURN`. 반복 방문·정체·같은 지점의 두 번 회전 후 재차 막힘·후보 부재 시 `ESCAPE_BACK` |
| `TURN` | 목표 yaw와 현재 yaw의 차이를 −π~π로 보정해 회전 | 오차 ≤ 0.07 rad이면 `MOVE`. 15초 초과 시 `STOP` |
| `ESCAPE_BACK` | 뒤쪽 ±30°가 0.32 m보다 넓고 1.4초 및 0.16 m 제한에 모두 여유가 있을 때만 −0.10 m/s | 후진을 마치거나 후방이 막히면 방향을 다시 골라 `ESCAPE_TURN`. 후보가 없으면 120° 재관측을 시도하고 네 번째 시도에서도 없으면 정지 |
| `ESCAPE_TURN` | 선택한 탈출 방향으로 회전 | 오차 ≤ 0.07 rad이면 현재 위치를 기록하고 `ESCAPE_FORWARD`. 15초 초과 시 정지 |
| `ESCAPE_FORWARD` | 전방을 확인하며 0.14 m/s로 전진 | 회전이 끝난 위치에서 직선 변위 ≥ 0.75 m이면 `MOVE`. 막히거나 12초를 넘기면 다시 탈출하며 네 번째 실패 시 정지 |
| `STOP` | 매 주기 속도 0 전송 | 원인 확인 후 `stop`과 `start`로 주행 상태 재설정 |

### 코드 리뷰 — 어떤 관측을 믿고 어느 쪽으로 돌 것인가

- **`scan_cb() / sector()`**　각 인덱스를 `angle_min + i × angle_increment`로 환산한다. 관심 구간에서 유효 표본이 기대치의 80% 미만이면 거리 0으로 처리한다. +∞는 최대 거리, 0과 −∞는 즉시 막힘으로 처리한다. 일부 각도만 보이는 스캔에서 후방이 비었다고 판단해 후진하는 일을 막는다.
- **`odom_cb()`**　쿼터니언에서 yaw를 구하고 0.45 m 격자에 위치를 기록한다. 직전 표본과 0.22 m 미만으로 떨어져 있거나 같은 셀에 계속 있으면 방문 횟수를 늘리지 않는다. 같은 셀 진입이 3회 이상이거나 최근 최대 24개 기록 중 표본이 10개 이상이고 재방문 비율이 75% 이상이면 반복으로 표시한다.
- **`tick()`**　0.1초마다 상태를 판단한다. 약 8초 동안 기록한 위치가 현재 위치에서 모두 0.18 m 미만에 있으면 정체다. 반복 방문 신호에는 직전 탈출 기준 7초 간격을 둔다. 센서가 유효하지 않거나 수신 후 0.8초가 지나면 0속도를 보낸다. 다른 `/cmd_vel` 발행자가 있으면 주행을 비활성화하고 명령 발행을 중단한다.
- **`choose_heading()`**　15° 간격으로 후보를 검사한다. 후보 방향 ±25°의 여유 거리가 0.38 m 미만이면 제외한다. 전방 0.45·0.80·1.20 m 중 관측 범위 안에서 장애물까지 0.22 m를 남길 수 있는 지점의 방문 횟수를 읽는다. 각각의 점수 `1 / (1 + 방문 횟수)`를 평균하므로 미방문 셀은 1, 세 번 방문한 셀은 0.25가 된다.
- **`begin_escape()`**　탈출할 때는 미방문 점수의 가중치를 0.7에서 2.3으로 올리고 회전량에 대한 감점 계수를 0.45에서 0.12로 낮춘다. 조금 더 돌아야 하더라도 처음 가는 쪽을 선택할 가능성이 커진다. 재시도 시 선호 회전 방향도 바꾼다.

### 주행 로그로 확인한 탈출 한 사례

| 시뮬레이션 시각 | 상태 | 관측한 변화 |
|---:|---|---|
| 301.40 s | `ESCAPE_BACK` | 이미 지나온 격자를 반복해서 방문해 탈출 시작 |
| 302.80 s | `ESCAPE_TURN` | 1.40초 후 탈출 방향 결정 |
| 304.70 s | `ESCAPE_FORWARD` | 목표 방향에 도달해 이 위치를 변위 측정의 기준으로 기록 |
| 310.31 s | `MOVE` | 기준점과 0.75 m 이상 떨어진 뒤 일반 주행 복귀 |

**탈출 판정에는 8.91초가 걸렸다.** 304.70초에 회전은 끝났지만 아직 같은 모서리 안에 있을 수 있었다. 실제 복귀는 이후 5.61초간 이동해 변위 조건을 만족했을 때 기록했다.

### SLAM Toolbox 매핑 결과

[매핑 실행 파일](robot_navigation/colcon_ws/src/final_project/launch/mapping.launch.py)은 [2번 전용 월드](robot_navigation/colcon_ws/src/final_project/worlds/item2/custom_world.world)에 Burger를 생성한다. [SLAM 설정](robot_navigation/colcon_ws/src/final_project/config/mapper_params_online_async.yaml)은 해상도 0.05 m, 지도 갱신 간격 1초다. SLAM Toolbox는 스캔과 TF를 이용해 지도를 갱신한다. 제어기의 `map_cb()`는 관측 면적만 집계하며 회전 방향은 `/scan`과 `/odom`으로 결정한다.

![개선 주행 중 Gazebo와 RViz2에서 확인한 지도](docs/images/item2_mapping_result.png)

| 기록 | 관측 면적 | 해석 |
|---|---|---|
| [개선 전](docs/videos/item2_local_minima_before.webm) | 약 59초 18.12 m² → 약 168초 18.20 m² | 같은 구간에서 주행을 반복한 동안 면적 변화가 작았다. |
| [개선 후](docs/videos/item2_mapping_after.webm) | 초기 1.83 m² → 마지막 20.07 m² | 반복 방문 2회와 정체 4회로 탈출에 진입했다. 5회는 복귀했고 마지막 1회는 회전 중 기록이 끝났다. |

관측 면적은 미관측 값 −1을 제외한 셀 수에 한 셀의 면적 0.0025 m²를 곱해 계산했다. 점유 셀도 포함하므로 실제 주행 가능한 바닥 면적과는 다르다. 두 기록의 종료 시각이 달라 같은 시간 동안의 성능 차이나 전체 탐색률은 산출하지 않았다. [예행 주행 지도](robot_navigation/colcon_ws/map/item2_reference/custom_map.yaml)는 별도 실행에서 저장했으며, 개선 주행의 마지막 상태는 [24초 요약 영상](docs/videos/item2_mapping_after_24s.mp4)과 위 이미지에서 확인할 수 있다.

<a id="item3"></a>

## 3. Narrow World — 동서남북 네 방 자율주행

[시연 영상](docs/videos/narrow_world_1min.mp4) · [월드](robot_navigation/colcon_ws/src/final_project/worlds/narrow_world.world) · [지도](robot_navigation/colcon_ws/map/narrow_map.yaml) · [비교 설정](robot_navigation/colcon_ws/src/final_project/config/narrow_baseline.yaml) · [최종 설정](robot_navigation/colcon_ws/src/final_project/config/narrow_gate_footprint.yaml) · [실행 방법](#run3)

### 북쪽 입구에서 전진과 후진을 반복한 이유

중앙에서 북쪽으로 이동할 때 경로 재계획에 실패하거나 제어기가 충분히 이동하지 못하는 상황이 반복됐다. 반경과 Local 해상도를 바꿔 본 중간 설정에서도 통과가 불안정했고, MPPI의 경로 관련 가중치만 조정했을 때도 같은 입구에서 다시 막혔다. 먼저 월드의 장애물 간격과 Costmap이 가정한 로봇 폭을 비교했다.

| 계산 대상 | 파일에 정의된 값 | 계산 결과 |
|---|---|---|
| 북쪽 게이트 | `obs_n_1`, `obs_n_2` 중심은 x = 2.8 m, y = ±0.33 m. 각 상자의 폭은 0.35 m | 두 안쪽 면 사이가 0.66 − 0.35 = **0.31 m** |
| 기존 원형 모델 | 반경 0.15 m | 지름 0.30 m. 중앙을 정확히 지날 때 패딩 전 좌우 여유는 각각 5 mm |
| [Burger 차체](robot_navigation/colcon_ws/src/final_project/models/turtlebot3_burger/model.sdf) | `base_collision`의 x 중심 −0.032 m, 길이와 폭 0.14 m | x 범위 −0.102~+0.038 m, y 범위 ±0.070 m |
| 양쪽 바퀴 | 바퀴 중심 y = ±0.080 m, 축 방향 길이 0.018 m | 바퀴 바깥쪽은 중심선에서 0.080 + 0.009 = **0.089 m** |
| 적용 외곽선 | x = −0.105~+0.041 m, y = ±0.090 m, 패딩 0.005 m | 패딩 포함 폭 약 0.19 m. 정렬된 상태에서 좌우 여유는 각각 약 **0.06 m** |

`base_link`는 좌표를 표현하는 기준이고 `footprint`는 해당 좌표계에서 로봇이 차지하는 평면 외곽이다. 차체가 기준점보다 뒤쪽으로 치우쳐 있어 앞뒤를 비대칭으로 두었다. 아래 네 점은 바퀴와 차체의 충돌 형상을 포함한다. 이 계산은 게이트에 똑바로 들어갈 때의 기하학적 여유다. 주행 중 자세 오차와 지도 격자화까지 포함한 최소 간격은 별도로 측정하지 않았다.

```yaml
robot_base_frame: base_link
footprint: "[[-0.105, -0.090], [0.041, -0.090], [0.041, 0.090], [-0.105, 0.090]]"
footprint_padding: 0.005
```

### Local과 Global Costmap의 역할을 나눈 기준

| 파라미터 | 비교 설정 Local / Global | 최종 Local | 최종 Global |
|---|---|---|---|
| 기준 좌표계 | `odom` / `map` | `odom`, 로봇을 따라가는 3 × 3 m 창 | `map`, 저장 지도 전역 |
| `resolution` | 0.05 / 0.05 m | 0.025 m | 0.05 m |
| 갱신 / 발행 주파수 | 각 설정의 주기 유지 | 5 / 2 Hz | 1 / 1 Hz |
| 장애물 표현 | 근거리 관측 / 정적 지도와 관측 | Voxel + Inflation | Static + Obstacle + Inflation |
| 로봇 형상 | 양쪽 모두 반경 0.15 m | 직사각형 + 0.005 m 패딩 | 동일한 직사각형과 패딩 |
| `inflation_radius` | 0.70 / 0.70 m | 0.35 m | 0.55 m |
| `cost_scaling_factor` | 3.0 / 3.0 | 5.0 | 3.0 |

**Global**은 어느 통로를 따라 목표에 접근할지 정한다. 지도와 같은 0.05 m 해상도를 두고 벽 근처의 비용이 비교적 멀리까지 남도록 했다. `GridBased`는 NavFn의 `use_astar: false` 설정으로 전역 경로를 계산한다. 전역 경로가 생성돼도 회전 중 차체 모서리가 벽에 닿을 수 있어 지역 제어 단계에서 다시 검사한다.

**Local**은 가까운 벽과 로봇 사이의 작은 변화를 구분해야 한다. 0.31 m 입구는 0.05 m 격자로 약 6칸, 0.025 m 격자로 약 12칸에 해당한다. 팽창 반경을 줄이고 감쇠 계수를 키워 벽에서 멀어질수록 비용이 빠르게 낮아지도록 했다. 한쪽 벽과의 간격을 늘리다가 반대쪽 벽의 비용이 급격히 커지는 구간에서 조향할 여지를 확보하려는 조정이다. 팽창 반경 전체가 통과 금지 구간이 되는 것은 아니다.

### MPPI — 입구에서 정렬과 전진을 함께 유도하기

제어 주파수는 20 Hz다. MPPI는 한 번의 샘플링에서 2,000개 후보를 사용하고 각 후보를 0.05초씩 56단계, 약 2.8초 앞까지 예측한다. 여러 평가 항목의 비용을 합쳐 비용이 낮은 후보일수록 제어 입력 갱신에 크게 반영한다.

| 조정 항목 | 비교 설정 | 최종 설정 |
|---|---:|---:|
| `CostCritic` 가중치 / 외곽선 검사 | 3.81 / false | 3.81 / true |
| `PathAlignCritic` / `PathFollowCritic` | 14.0 / 5.0 | 10.0 / 7.0 |
| `vx_std` / `wz_std` | 0.20 / 0.40 | 0.12 / 0.25 |
| 전진·후진 한계 `vx_max` / `vx_min` | 0.50 / −0.35 m/s | 0.30 / −0.12 m/s |
| 회전 한계 `wz_max` | 1.90 rad/s | 1.10 rad/s |
| 진행 검사 거리 / 허용 시간 | 0.50 m / 10 s | 0.15 m / 15 s |

1. **입구 접근**　경로에 일치하는 정도만 강하게 요구하면 입구 앞에서 정렬을 반복할 수 있다. `PathAlign`의 비중을 낮추고 `PathFollow`를 높여 약간 벗어나더라도 경로 앞쪽으로 나아가는 후보에 여지를 줬다. `PathAngle`은 진행 방향이 크게 어긋나는 후보에 비용을 더한다.
2. **게이트 통과**　`CostCritic`의 가중치는 유지하고 외곽선 검사를 켰다. 중심점이 통로 안에 있어도 회전하면서 바퀴가 벽에 닿는 궤적은 높은 비용을 받는다. `PreferForward`는 불필요한 후진을 줄이고, 속도 한계와 샘플링 분산을 함께 낮춰 급회전이나 큰 전후진 변화가 생기는 범위를 줄였다.
3. **목표 근처**　`PathFollow`와 `GoalCritic`의 전환 기준은 1.4 m, `PathAlign`과 `GoalAngleCritic`의 기준은 0.5 m다. 목표에 접근하면 경로 중간을 따르는 것보다 최종 위치와 자세가 중요해진다. 별도로 진행 검사기의 이동 거리 조건을 완화해 느린 정렬 도중 곧바로 복구에 들어가지 않도록 했다.

### 네 방 주행 결과

[약 52초로 편집한 영상](docs/videos/narrow_world_1min.mp4)은 5분 8초 주행을 구간별로 배속한 기록이다. 각 방의 목표는 RViz2에서 사람이 지정했고 목표 사이의 경로 계획과 속도 제어는 Nav2가 수행했다.

| 순서 | 방향 | 구간별 확인 사항 |
|---:|---|---|
| 1 | 서쪽 (+Y) | 통로 중앙의 원통형 장애물을 지나 방 안에 도달 |
| 2 | 동쪽 (−Y) | 좌우로 번갈아 배치된 원통 사이를 지나 목표에 도달 |
| 3 | 북쪽 (+X) | 두 사각 장애물 사이의 0.31 m 입구를 통과 |
| 4 | 남쪽 (−X) | 영상 약 48초에 한 번 중단돼 목표를 다시 지정했고 마지막 화면에서 `reached` 확인 |

중앙에서 북쪽 `(5.58, 0.01)`로 가는 구간은 별도로 두 번 시험해 두 번 모두 Recovery 0회로 통과했다. 별도 Docker 작업공간에서 패키지를 다시 빌드한 시험에서도 약 22초, Recovery 0회로 도달했다. 이 수치는 북쪽 단일 구간의 기존 실험 기록이다. 네 방을 연속으로 무개입 완주한 기록이나 파라미터별 기여도 측정값으로 해석하지 않았다.

<a id="item4"></a>

## 4. Project #2 — Behavior Tree를 이용한 위치 복구와 재계획

[수정한 nav_to.xml](robot_navigation/colcon_ws/behavior_trees/nav_to.xml) · [Project #2 실험 기록](../Project%232/README.md) · [재현 방법](#run4)

### 실제 위치가 틀린 경우와 경로가 막힌 경우

경로에 장애물이 생기면 지도상 위치가 맞아도 기존 경로를 따라갈 수 없다. 반면 초기 위치를 잘못 입력하면 로봇이 장애물 옆에 있어도 AMCL은 벽 안에 있다고 추정할 수 있다. 첫 번째 상황에는 장애물 정보 갱신과 우회 경로가 필요하고, 두 번째 상황에는 지도와 실제 스캔을 다시 맞추는 과정이 필요하다.

**기본 트리**　`PipelineSequence`에서 `ComputePathToPose`와 `FollowPath`를 함께 진행한다. `RateController`는 1 Hz로 재계획을 조절한다. 경로 생성 실패는 Global Costmap, 추종 실패는 Local Costmap을 해당 오류 조건에 따라 지우고 각각 한 번 재시도한다. 여기서 해결되지 않으면 상위 `NavigateRecovery`가 시스템 복구를 판단한다.

[![Groot2에서 확인한 기본 Behavior Tree](docs/images/bt_baseline.png)](docs/images/bt_baseline.png)

**수정 트리**　기존 Planner·Controller 복구 조건에 시작 위치 오류를 추가하고, 여러 복구 방법을 순서대로 선택하는 `RoundRobin` 안에 `RelocalizationRecovery`를 배치했다.

[![시작 위치 오류 검사와 AMCL 재초기화 분기를 추가한 Behavior Tree](docs/images/bt_improved_relocalization.png)](docs/images/bt_improved_relocalization.png)

| 변경 지점 | 조건 및 실행 순서 | 설계 이유 |
|---|---|---|
| 시스템 복구 진입 | `Fallback`에 `AreErrorCodesPresent`를 추가하고 이름을 `InvalidStartPose`로 지정. Planner 오류 203(`START_OUTSIDE_MAP`), 205(`START_OCCUPIED`) 검사 | 시작점이 지도 밖이거나 점유 영역으로 판단된 경우에도 복구를 시도한다. |
| `RecoveryFallback` | 먼저 `GoalUpdated` 확인. 목표가 그대로면 `RoundRobin`으로 진행 | 새 목표가 들어오면 기존 목표에 대한 복구를 계속하지 않는다. |
| `RecoveryActions` | Local·Global 초기화 → 1.57 rad 회전 → 5초 대기 → **위치 재추정** → 0.30 m 후진 | 일시적인 장애물에는 먼저 비용 지도 갱신과 관측을 시도한다. 매 실패마다 정상적인 위치 가설을 버리는 일을 줄인다. |
| `RelocalizationRecovery` | AMCL 전역 재초기화 → 3.14 rad 회전 → 2초 대기 → Local·Global 초기화 | 위치 가설을 지도 전역에 다시 분포시키고 새로운 방향의 스캔을 받는다. 이전 위치를 기준으로 남은 비용을 지운다. |
| `NavigateRecovery` | 복구 성공 후 기존 목표로 계획·추종 재시도. 상위 재시도 설정은 6회 | 목표를 다시 입력하지 않고 주행을 이어 간다. |

`RoundRobin`은 복구 후보를 순환하며 선택한다. 한 번의 오류로 표의 모든 행동이 연속 실행되지는 않는다. 위치 재추정 분기 안에서는 `Sequence`가 각 행동의 성공을 확인하며 다음 단계로 진행한다. AMCL 초기화 서비스의 응답만으로 위치 수렴을 판단할 수 없어 RViz2의 지도·스캔 정렬과 Gazebo의 실제 도착 위치를 함께 봤다.

### 실패 재현과 결과

| 실험 기록 | Recovery 표시 | Nav2 표시 시간 | 결과 |
|---|---:|---:|---|
| 수정 전 잘못된 초기 위치 2차 | 16회 | 28초 | `aborted` |
| 수정 전 추가 장애물 | 8회 | 7초 | `aborted` |
| 수정 후 초기 위치 오류 탐색 시험 | 19회 | 38초 | `aborted` |
| 수정 후 [초기 위치 오류 최종 시연](docs/videos/Final_success_initial_pose.mp4) | 12회 | 30초 | `reached` |
| 수정 후 [추가 장애물 최종 시연](docs/videos/Final_success_Auto_driving.mp4) | 2회 | 25초 | `reached` |

**시연 A · 잘못된 Initial Pose**　영상 00:06에 실제와 다른 위치와 방향을 지정하고 00:12에 목표를 한 번 입력했다. 00:15에서 00:33에 스캔 불일치와 복구 횟수 증가가 나타났고, 00:36에서 00:45에 정렬이 개선되면서 새 경로를 따라갔다. 00:57에 추가 위치 보정이나 목표 재입력 없이 도착했다.

**시연 B · 경로에 장애물 추가**　00:04~00:08에 주행을 시작하고 00:12와 00:20에 각각 장애물을 추가했다. 00:24부터 변경된 경로를 따라 우회했고, 01:28에 두 장애물이 남은 상태에서 목표에 도달했다.

| [초기 위치 오류 복구](docs/videos/Final_success_initial_pose.mp4) | [장애물 추가 후 우회](docs/videos/Final_success_Auto_driving.mp4) |
|---|---|
| ![위치 보정 후 도착 화면](docs/images/initial_pose_result.png) | ![추가 장애물을 남겨 둔 채 도착한 화면](docs/images/obstacle_result.png) |

영상 재생 시간과 Nav2 표시 시간은 구분했다. 상위 노드의 재시도 한도와 화면의 누적 Recovery 횟수도 서로 다른 값이다. BT 실행 로그와 AMCL 서비스 호출 기록이 없어 각 시연에서 어느 분기가 몇 번 실행됐는지는 확정할 수 없다. 수정 전후의 초기 오차와 장애물 배치에도 차이가 있어 두 성공 사례만으로 복구 성공률을 계산하지 않았다.

<a id="item5"></a>

## 5. 실물 로봇 매핑과 자율주행

**실물 로봇으로 지도를 작성하고 저장된 지도에서 목표까지 주행하는 실습은 실패했다.** 실물 `final_map.yaml`·`final_map.pgm`과 자율주행 시연 영상은 확보하지 못했다. 아래는 실습 후 보완한 통합 코드의 동작 설계다. 실물에서 실패한 원인을 특정할 로그는 남아 있지 않다.

### ROS 2와 ESP32 사이의 데이터 흐름

| 데이터 | 생성 및 사용 방법 |
|---|---|
| `/scan` · LaserScan | MCU가 UART 패킷을 360개 각도 구간으로 조립하고 거리를 m로 변환해 `base_scan` 기준으로 발행한다. 매핑에는 SLAM Toolbox, 지도 기반 주행에는 AMCL과 Costmap이 사용한다. |
| `/odom` · Odometry | MCU가 좌우 엔코더의 변화량을 거리로 환산해 위치와 속도를 누적한다. PC의 [odom_dynamic_tf.py](robot_navigation/colcon_ws/src/final_project/final_project/odom_dynamic_tf.py)는 같은 시각과 자세로 `odom → base_footprint`를 방송한다. |
| TF와 위치 추정 | [PCB URDF](robot_navigation/colcon_ws/src/final_project/urdf/pcb_robot.urdf)의 고정 조인트가 `base_footprint → base_link → base_scan`을 연결한다. `map → odom`은 매핑 중 SLAM Toolbox가, 저장 지도 주행 중 AMCL이 담당한다. |
| `/cmd_vel` · Twist | 수동 주행 또는 Nav2의 속도 명령을 ESP32가 수신한다. `linear.x`와 `angular.z`를 각각 정규화한 뒤 좌우 출력을 차와 합으로 계산한다. 동일한 쪽의 앞뒤 바퀴에 같은 PWM을 보낸다. |

[엔코더 계산](robot_navigation/firmware/esp32/main/wheel_odometry.hpp)에서 바퀴 한 바퀴당 카운트를 N, 반지름을 r, 유효 좌우 간격을 B라고 두었다. 각 바퀴 이동량은 `Δs = 2πr × Δticks / N`이다. 두 이동량의 평균이 전진량이고 `(ΔsR − ΔsL) / B`가 회전량이다. 구간 중간의 방향으로 x와 y를 갱신하므로 제자리 회전에서는 전진량이 0에 가까워진다. 바퀴 미끄러짐으로 누적되는 오차는 지도와 스캔을 비교하는 위치 추정 단계에서 보정해야 한다.

### main.cpp의 FreeRTOS Task

[main.cpp](robot_navigation/firmware/esp32/main/main.cpp)의 `app_main()`은 모터 출력을 0으로 초기화하고 센서별 길이 1의 큐를 만든다. 센서 계산과 통신을 분리해 전송이 지연돼도 최신 위치와 스캔을 보관한다.

| Task | 설계 주기 | 역할 |
|---|---|---|
| `motor_task` | 20 ms | 명령이 350 ms, 센서 전송에 사용한 측정값이 400 ms를 초과하거나 연결이 끊기면 PWM 0 적용 |
| `encoder_task` | 25 ms | A/B 양쪽 에지에서 센 누적값을 동시에 읽고 이동량을 적분해 큐에 기록 |
| `lidar_task` | 센서 회전 기준 | [47바이트 패킷 검사](robot_navigation/firmware/esp32/main/lidar_scan.cpp) 후 한 회전의 관측 범위를 확인해 큐에 기록 |
| `micro_ros_task` | 연결 중 반복 | Agent 연결, 시각 동기화, 속도 수신, `/scan`·`/odom` 발행 및 재연결 |

25 ms는 엔코더 계산 주기다. 실제 토픽 수신 주파수는 통신 지연과 큐 갱신에 따라 달라진다. 실측 치수와 배선이 입력되기 전에는 모터 출력을 기본으로 차단한다.

<a id="setup"></a>

## 6. 설치와 실행

### 공통 환경

Ubuntu 24.04, ROS 2 Jazzy Desktop, Gazebo Harmonic, TurtleBot3 Burger, RViz2 기준이다. 의존성은 [package.xml](robot_navigation/colcon_ws/src/final_project/package.xml)에 정리했다. Arduino IDE와 ESP32 보드 지원은 1번, Groot2는 BT 편집, ESP-IDF와 micro-ROS Agent는 5번에 사용한다.

```bash
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install git python3-colcon-common-extensions python3-rosdep \
  ros-jazzy-ros-gz ros-jazzy-turtlebot3-gazebo ros-jazzy-slam-toolbox \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-tf-transformations
# rosdep을 한 번도 초기화하지 않은 장비에서만 sudo rosdep init 실행
rosdep update

cd "$HOME"
git clone https://github.com/tngur0114/Robotics-202534102.git
cd "$HOME/Robotics-202534102/Project#3(Final_project)/robot_navigation/colcon_ws"
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
colcon build --symlink-install --packages-select final_project
source install/setup.bash
ros2 pkg executables final_project
```

기존 저장소가 있다면 clone을 생략한다. **이후 새 ROS 터미널마다** 아래 공통 설정을 실행한다. 다른 위치에 복제한 경우 첫 줄의 경로만 바꾼다.

```bash
RN="$HOME/Robotics-202534102/Project#3(Final_project)/robot_navigation"
WS="$RN/colcon_ws"
PKG="$WS/src/final_project"
ASSETS="$HOME/.ros/final_project"
cd "$RN"
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
```

[setup.py](robot_navigation/colcon_ws/src/final_project/setup.py)는 launch, config, URDF, Burger 모델을 설치한다. 월드는 설치 대상에서 제외하고 스크립트가 원본 경로를 전달한다. 시뮬레이션은 저장소 안의 지도·BT·RViz 파일을 직접 읽는다. 실물용 설정의 복사 위치와 명령은 아래 5번 실행 절차에 정리했다.

<a id="run2"></a>

### 실습 2 · 비교 주행과 매핑

기존 Gazebo와 Nav2를 종료한다. [mapping.sh](robot_navigation/scripts/mapping.sh)는 기본 도메인 82, Gazebo 파티션 `item2-82`를 사용한다. 다른 도메인으로 변경할 때는 두 터미널 모두 같은 `ITEM2_DOMAIN`을 설정한다.

```bash
# 터미널 1. 개선 제어기를 정지 상태로 시작
bash scripts/mapping.sh prepare
# 비교 실험은 위 명령 대신 아래 명령으로 새로 시작
# bash scripts/mapping.sh prepare controller:=baseline
```

```bash
# 터미널 2. /scan, /odom, /clock, /map 및 /cmd_vel 발행자 확인
bash scripts/mapping.sh inspect
bash scripts/mapping.sh start

# 기록이 끝나면 터미널 1을 종료하기 전에 정지하고 저장
bash scripts/mapping.sh stop
bash scripts/mapping.sh save item2_mapping_result
```

시작 좌표는 `(2.17, 0.65)`, yaw는 0이다. RViz2에서 지도 갱신을 확인하고 터미널 1의 상태 전이, 탈출 횟수와 관측 면적을 비교한다. 저장 결과는 `colcon_ws/map/item2_mapping_result.yaml`과 같은 이름의 PGM이다. 비교 실험에서는 저장 이름을 바꿔 결과를 구분한다.

<a id="run3"></a>

### 실습 3 · Narrow World

[주행 스크립트](robot_navigation/scripts/run_narrow_navigation)는 Gazebo, RViz2, Nav2를 각각 실행한다. 세 터미널의 ROS 도메인을 맞추고 Burger가 생성된 뒤 RViz2와 Nav2를 차례로 시작한다.

```bash
# 터미널 1
bash scripts/run_narrow_navigation gazebo
# 터미널 2
bash scripts/run_narrow_navigation rviz
# 터미널 3
bash scripts/run_narrow_navigation nav2 --gate-footprint
```

1. RViz2에서 Localization과 Navigation의 활성화를 확인하고 `2D Pose Estimate`로 지도 중앙 (0, 0)에서 +X 방향을 지정한다.
2. 스캔과 벽이 겹치면 `Nav2 Goal`로 서 → 동 → 북 → 남 순서로 방 안의 빈 공간을 지정한다. 한 목표의 도착 상태를 확인한 뒤 다음 목표를 준다.
3. 게이트만 비교할 때는 중앙에서 북쪽 (5.58, 0.01)로 진행한다. 같은 초기 조건으로 다시 시작하고 터미널 3의 옵션을 `--baseline`으로 바꿔 통과 여부와 Recovery 횟수를 비교한다.

<a id="run4"></a>

### 실습 4 · Custom World에서 실패 상황 재현

3번의 세 프로세스를 모두 종료한다. 아래 옵션은 [Project #2 월드](robot_navigation/colcon_ws/src/final_project/worlds/custom_world.world), [저장 지도](robot_navigation/colcon_ws/map/custom_map.yaml), 당시 STEP 1 설정과 수정 BT를 사용한다. 기존 영상은 [Project #2 원래 실행 환경](../Project%232/README.md)에서 촬영했다.

```bash
# 터미널 1
bash scripts/run_narrow_navigation gazebo --custom-bt
# 터미널 2
bash scripts/run_narrow_navigation rviz --custom-bt
# 터미널 3
bash scripts/run_narrow_navigation nav2 --custom-bt
```

- **위치 오류**　초기 생성 위치 (−2.0, −0.5)와 다른 위치·방향으로 `2D Pose Estimate`를 지정한다. 한 번만 목표를 주고 위치를 수동으로 다시 맞추지 않은 상태에서 스캔 정렬, 계획 경로와 최종 위치를 확인한다.
- **경로 차단**　처음부터 다시 실행해 실제 위치에 초기 추정을 맞춘다. 목표를 지정하고 Gazebo에서 계획 경로 위에 장애물을 추가하되 우회 공간을 남긴다. 추가한 물체를 유지한 채 경로 변경과 도착 여부를 확인한다.
- **BT 확인**　`ros2 param get /bt_navigator default_nav_to_pose_bt_xml`로 로드된 XML 경로를 확인한다. Groot2에서 Nav2 노드 모델을 불러온 뒤 `behavior_trees/nav_to.xml`을 열면 수정 분기를 볼 수 있다.

<details>
<summary><strong>실습 5 · 실물 설정과 재시험 절차</strong> — 실측값과 현장 장비 필요</summary>

#### 1. 펌웨어와 통신 준비

ESP-IDF 5.5.5, ESP32, micro-ROS ESP-IDF component 24.0.0과 Jazzy용 micro-ROS Agent를 사용한다. [sdkconfig](robot_navigation/firmware/esp32/sdkconfig)는 접속 정보가 비어 있는 초기 설정이다. ESP-IDF 셸에서 아래와 같이 로컬 설정을 분리한다. `scripts/idfsh`는 ESP-IDF 활성화 스크립트를 찾을 수 있을 때 사용할 수 있다.

```bash
cd "$HOME/Robotics-202534102/Project#3(Final_project)/robot_navigation/firmware/esp32"
python -m pip install catkin_pkg colcon-common-extensions lark 'empy<4'
cp -n sdkconfig sdkconfig.local
idf.py -DSDKCONFIG="$PWD/sdkconfig.local" menuconfig
idf.py -DSDKCONFIG="$PWD/sdkconfig.local" build
# 실제 연결 포트를 확인하고 PORT에 지정한 뒤 사용
idf.py -DSDKCONFIG="$PWD/sdkconfig.local" -p "${PORT:?set PORT}" flash monitor
```

- `micro-ROS Settings`에 Wi-Fi와 Agent IPv4 주소, UDP 포트 8888을 입력한다. PC와 MCU의 ROS 도메인을 일치시킨다.
- [Final Project 5 hardware](robot_navigation/firmware/esp32/main/Kconfig.projbuild)에서 좌우 A/B GPIO와 전진 부호를 확인한다. 바퀴 반지름과 유효 좌우 간격은 µm, 1회전 카운트는 감속비와 x4 디코딩을 반영한 값, 최대 카운트율은 tick/s 단위다. LiDAR RX, 패킷 규격과 유효 거리 범위도 확인한다.
- PWM은 기본 비활성이다. 센서와 통신을 먼저 확인하고 바퀴를 띄워 PWM 상한, 모터 방향, 명령 중단·연결 상실 시 정지를 검증한 뒤에만 지면 시험을 진행한다.

#### 2. PC에서 설정 복사 및 매핑

모든 ROS 터미널에 공통 설정을 적용한다. `$ASSETS`에 복사한 [실물 Nav2 설정](robot_navigation/colcon_ws/src/final_project/config/nav2_params.yaml)의 Local·Global `footprint` 두 곳에 `base_footprint` 기준으로 측정한 같은 외곽 좌표를 m 단위로 입력한다. Burger의 좌표는 실물 PCB에 사용하지 않는다.

```bash
mkdir -p "$ASSETS"/{map,behavior_trees,rviz}
cp "$WS/rviz/hardware_config.rviz" "$ASSETS/rviz/"
cp "$WS/behavior_trees/nav_to.xml" "$ASSETS/behavior_trees/"
cp -n "$PKG/config/nav2_params.yaml" "$ASSETS/nav2_params.yaml"

# 터미널 1. 이후 자율주행 시험까지 유지
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
```

```bash
# 터미널 2
ros2 launch final_project hardware_mapping.launch.py rviz:=true

# 터미널 3. 각 hz 확인은 Ctrl+C로 마치고 다음 명령 실행
ros2 topic hz /scan
ros2 topic hz /odom
ros2 run tf2_ros tf2_echo odom base_scan
# TF 확인 종료 후 수동 주행
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.05 -p turn:=0.3
```

#### 3. 실제 지도를 얻은 뒤 단일 명령으로 자율주행 준비

수동 주행을 멈추고 매핑 노드가 동작하는 동안 아래 명령으로 저장한다. YAML의 `image`는 같은 폴더의 `final_map.pgm`을 가리켜야 한다.

```bash
ros2 run nav2_map_server map_saver_cli -f "$WS/map/final_map" --fmt pgm
cp "$WS/map/final_map.yaml" "$WS/map/final_map.pgm" "$ASSETS/map/"
```

Teleop과 매핑 launch를 종료한다. Agent만 유지한 뒤 아래 명령을 실행한다.

```bash
ros2 launch final_project full_navigation.launch.py
```

[full_navigation](robot_navigation/colcon_ws/src/final_project/launch/full_navigation.launch.py)이 지도, 외곽 좌표, BT와 RViz 설정을 확인한 뒤 [고정 TF](robot_navigation/colcon_ws/src/final_project/launch/pcb_robot_state_publisher.launch.py), `odom_dynamic_tf`, [Nav2 및 AMCL](robot_navigation/colcon_ws/src/final_project/launch/nav_bringup_final.launch.py), RViz2를 함께 시작한다. 실물 지도와 설정값이 없으면 시작 전에 중단한다. RViz2에서 실제 위치와 방향을 맞추고 가까운 목표부터 도착과 정지를 확인하는 절차다.

</details>

<a id="files"></a>

## 7. 제출 파일 구성

| 경로 | 확인할 내용 |
|---|---|
| [docs](docs/) | 발표 PDF와 수도 코드 PDF, [알고리즘·FSM·BT 이미지](docs/images/), [시연 영상](docs/videos/), [매핑 로그 요약](docs/item2_validation.md) |
| [colcon_ws/src/final_project](robot_navigation/colcon_ws/src/final_project/) | ROS 2 패키지. [실행 노드](robot_navigation/colcon_ws/src/final_project/final_project/), [launch](robot_navigation/colcon_ws/src/final_project/launch/), [파라미터](robot_navigation/colcon_ws/src/final_project/config/), [월드](robot_navigation/colcon_ws/src/final_project/worlds/), [모델](robot_navigation/colcon_ws/src/final_project/models/), [URDF](robot_navigation/colcon_ws/src/final_project/urdf/) |
| [map](robot_navigation/colcon_ws/map/) | 3번 `narrow_map`, 4번 `custom_map`, 2번 예행 지도 `item2_reference`. 각 YAML과 PGM을 함께 사용 |
| [behavior_trees](robot_navigation/colcon_ws/behavior_trees/) | 단일 목표 `nav_to.xml`과 복수 목표 `nav_thru.xml`. 4번은 단일 목표 트리 사용 |
| [rviz](robot_navigation/colcon_ws/rviz/) | 2번 `item2_mapping.rviz`, 3·4번 `final_config.rviz`, 5번 `hardware_config.rviz` |
| [firmware](robot_navigation/firmware/) | 1번 Arduino 스케치와 5번 ESP-IDF 프로젝트. 5번은 Wi-Fi UDP를 사용하고 UART 전송용 C·H 파일은 별도 보관 |
| [scripts](robot_navigation/scripts/) | `mapping.sh`, `run_narrow_navigation` 및 실습실의 Arduino IDE·Groot2·ESP-IDF 실행 스크립트 |
| [ROS 2 테스트](robot_navigation/colcon_ws/src/final_project/test/) · [펌웨어 계산 테스트](robot_navigation/firmware/esp32/test/) | 센서 콜백과 탈출 조건, LiDAR 프레임 조립 및 좌우 엔코더 적분 검사용 코드 |

<details>
<summary>센서 입력과 이동량 계산을 따로 확인하는 방법</summary>

공통 설정 후 ROS 2와 pytest가 있는 환경에서 두 제어기의 테스트를 실행한다. C++ 테스트는 ESP32 없이 실행할 수 있다.

```bash
cd "$WS"
python3 -m pytest -q "$PKG/test/test_simple_escape_baseline.py" "$PKG/test/test_simple_escape_fixed.py"

cd "$RN/firmware/esp32"
g++ -std=c++17 -Imain main/lidar_scan.cpp test/test_lidar_scan.cpp -o /tmp/fp_scan
g++ -std=c++17 -Imain test/test_wheel_odometry.cpp -o /tmp/fp_odom
/tmp/fp_scan && /tmp/fp_odom
```

두 C++ 테스트는 합성 패킷과 카운트로 CRC, 누락 구간, 직진·후진·회전, 카운터 경계 처리를 확인한다. 실제 ROS 2 통신 지연이나 바닥에서의 주행 오차는 측정하지 않는다.

</details>
