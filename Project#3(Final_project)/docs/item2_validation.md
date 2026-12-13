> 출처: [동기 저장소의 검증 기록](https://github.com/wjdals05/Robotics-202534003/blob/main/final_project/docs/item2_validation.md). 아래 수치와 시연은 원본 저장소의 기록이며, 이번 통합 환경에서 새로 측정한 값이 아니다.

# 2번 Gazebo 매핑 참고 검증 기록

2026년 12월 13일 Gazebo의 TurtleBot3 Burger와 SLAM Toolbox를 실행해 `custom_world.world`를 매핑했다. 호스트는 Ubuntu 22.04와 Humble을 사용했고, 기존 Bubblewrap 런처는 Jazzy와 Gazebo Harmonic을 사용했다. 기본 도메인은 82이며 `/cmd_vel` 타입 설정은 `TwistStamped`다.

| 확인 항목 | 결과 |
| --- | --- |
| [개선 전 영상](https://github.com/wjdals05/Robotics-202534003/blob/main/final_project/docs/videos/2_Local%20minima.webm) | 왼쪽 상단 모서리와 보라색 가로 장애물 사이에서 반복 주행. 약 59초의 18.12 m²에서 약 168초의 18.20 m²까지 관측 면적 증가 |
| [개선 후 영상](https://github.com/wjdals05/Robotics-202534003/blob/main/final_project/docs/videos/2_feedback%20auto.webm) | Gazebo와 RViz2 동시 표시 및 지도 갱신 확인. 로그 기준 초기 1.83 m², 마지막 20.07 m² |
| 탈출 진입 | 6회. 반복 격자 방문 2회와 정체 감지 4회 |
| 복귀 로그 | 5회. 여섯 번째는 탈출 회전 중 주행이 종료돼 복귀 여부 미검증 |
| 정량 비교 범위 | 서로 다른 시점에서 녹화가 종료됐다. 동일 시간 동안의 지도 면적 차이와 월드 전체 탐색 완료 여부는 미검증 |
| 저장 지도 | [예행 주행 지도](../robot_navigation/colcon_ws/map/item2_reference/custom_map.yaml)를 보존했다. 개선 시연의 PGM·YAML과 당시 `/cmd_vel` 발행자 수 출력은 확보하지 못했다. |

### 녹화 약 05:03의 후진

개선 주행 로그 `~/item2-fixed.log`에서 확인한 상태 전이와 시뮬레이션 시간이다.

| 시뮬레이션 시각 | 전이 로그 |
| --- | --- |
| 301.40초 | `ESCAPE_BACK: repeated odometry cells` |
| 302.80초 | `ESCAPE_TURN: selected escape heading` |
| 304.70초 | `ESCAPE_FORWARD: heading reached` |
| 310.31초 | `MOVE: escaped: displaced at least 0.75 m` |

[제어기별 변경 사항](../README.md#ros-2-fsm-및-custom-world-mapping) · [재현 명령](../README.md#2번-실행-방법)
