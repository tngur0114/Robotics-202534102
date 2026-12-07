# Project #2 - Behavior Tree 기반 Navigation Recovery 개선

## 프로젝트 개요

Nav2에서 Navigation을 수행하는 도중 초기 위치 추정이 잘못되거나 기존 지도에 없던 장애물이 나타나면 경로 계획 및 추종에 실패할 수 있다. 기존 Behavior Tree의 Recovery 구조를 분석하고 회복 행동의 조건, 순서 및 재시도 방식을 수정하여 Navigation의 복구 가능성을 높이는 것을 목표로 한다.

현재는 4주차 수업에서 프로젝트 요구사항을 안내받은 단계이며, 수정한 XML 및 실험 결과는 구현 이후 추가할 예정이다.

## 개발 환경

- Ubuntu 24.04 LTS / ROS 2 Jazzy
- TurtleBot3 Burger, Gazebo, RViz2
- Nav2, AMCL, BehaviorTree.CPP, Groot2

기존 실습 코드: [9_navigation](../20261206/9_navigation/), [10_costmap](../20261206/10_costmap/)

## 1. 프로젝트 요구사항

- RViz2의 2D Pose Estimate를 이용하여 실제 위치와 다른 초기 Pose를 설정한다.
- Gazebo에서 기존 지도에 없는 장애물(원기둥 등)을 추가하여 주행 중 경로가 막히는 상황을 구성한다.
- 기본 Behavior Tree에서 Navigation 실패 시 어떤 Recovery Action이 수행되는지 확인한다.
- Groot2를 이용해 기존 Behavior Tree를 수정하고 회복 행동을 고도화한다.
- 수정 전후의 복구 및 Navigation 성공 여부를 비교하고 변경한 노드와 설계 이유를 정리한다.

수업에서 안내된 제출물은 수정한 Behavior Tree XML 파일과 스크린샷이며, Project #1 및 최종 프로젝트와 함께 발표할 예정이다. 세부 제출 형식과 일정은 강사님의 추가 안내를 확인한다.

## 2. 기존 Navigation 구조

```text
BT Navigator
├── Planner Server      : Global Path 생성
├── Controller Server   : Path 추종 및 속도 명령 계산
└── Behavior Server     : Spin, BackUp, Wait 등 회복 행동
```

기존 Navigation에서는 경로 계획이나 경로 추종에 실패하면 Recovery Action을 수행한 뒤 다시 Navigation을 시도한다.

RecoveryNode는 Main Action과 Recovery Action의 두 Child로 구성된다. Main Action이 성공하면 종료하고, 실패하면 Recovery Action을 실행한 뒤 Main Action을 다시 시도한다. 회복 행동 자체가 실패하거나 설정한 재시도 횟수를 초과하면 실패로 종료한다.

## 3. Behavior Tree 작업 환경

수업에서 안내한 11번 BT 패키지를 구성하고 Nav2에서 제공하는 XML 원본과 수정본을 분리하여 관리한다.

원본 파일 위치:

```text
/opt/ros/jazzy/share/nav2_bt_navigator/behavior_trees/
```

위 경로의 실제 파일명을 확인한 후 NavigateToPose, NavigateThroughPoses 관련 기본 Tree와 Groot2에서 사용할 Node Model XML을 준비한다. Node Model 파일의 정확한 설치 위치 및 세부 복사 명령은 강사님이 추가 제공할 가이드와 로컬 설치 파일을 기준으로 확인한다.

예정 구조:

```text
11_bt/
├── behavior_trees_original/
└── behavior_trees_edit/
```

디렉토리명은 관리 방식의 예시이며, 실제 패키지를 생성한 뒤 확정한다. 원본 XML은 수정하지 않고 복사한 수정본에서 작업한다.

Groot2에서는 Node Model을 불러온 뒤 수정 대상 Tree를 열어 노드를 추가하거나 Child의 순서를 변경한다. 수정한 Tree는 XML로 저장한다.

## 4. 수정한 Behavior Tree 적용

기존 실습의 `10_costmap/config/nav2_params.yaml`에서 `bt_navigator` 설정을 관리한다.

수정한 XML을 실제 Nav2에 적용하기 위해 다음 Parameter의 경로를 지정할 예정이다.

- `default_nav_to_pose_bt_xml`
- `default_nav_through_poses_bt_xml`

XML 파일은 자체 패키지에 설치되도록 setup.py의 data_files에도 등록하고, Nav2 실행 시 실제 참조하는 XML 경로를 확인한다.

현재 저장소에는 11_bt 패키지 및 수정된 XML이 아직 등록되지 않았다. 위 내용은 구현 계획이다.

## 5. Recovery 설계 방향

| 상황 | 검토할 회복 행동 | 목적 |
|---|---|---|
| 초기 Pose 오차 | 안전한 위치에서 회전 또는 추가 관측 | AMCL이 다른 방향의 Scan 정보를 얻도록 유도 |
| 일시적인 동적 장애물 | Wait 및 경로 재계산 | 장애물이 이동할 기회 확보 |
| 좁은 공간에서 주행 실패 | 충돌 여부를 확인하며 BackUp | 회전 및 재계획에 필요한 공간 확보 |
| 경로 계획 실패 | Costmap 확인 및 필요한 경우 초기화, 재계획 | 일시적인 Costmap 오류에 대응 |
| 반복적인 복구 실패 | 재시도 횟수 제한 및 중단 | 무한 반복 방지 |

위 회복 행동의 순서와 조건은 아직 확정하지 않았다. 기본 Tree를 분석한 후 실제 실패 원인에 따라 변경한다. 회전이나 후진만으로 Localization 성공이 보장되는 것은 아니며 장애물에 대한 충돌 검사도 유지해야 한다.

## 6. 실험 계획

동일한 World, 지도, Nav2 Parameter 및 목표 Pose를 사용하여 기존 Tree와 수정한 Tree를 비교한다. 초기 Pose의 위치 및 방향 오차, 추가 장애물 배치 등 실험 조건을 기록한다.

| 실험 | 기본 Tree | 수정 Tree |
|---|---|---|
| 정상 초기 Pose | 미측정 | 미측정 |
| 초기 위치 오차 | 미측정 | 미측정 |
| 초기 방향 오차 | 미측정 | 미측정 |
| 경로상 장애물 추가 | 미측정 | 미측정 |

추가 기록 항목: 목표 도달 여부, Recovery 실행 횟수 및 순서, 소요 시간, 충돌 여부, 최종 위치와 방향의 오차. 필요하면 같은 조건을 여러 번 반복하여 성공률을 비교한다.

## 7. Repository Structure

현재는 프로젝트 안내 및 설계 계획만 정리하였다. 구현 이후 아래와 같이 XML, 스크린샷 및 실험 결과를 추가할 예정이다.

```text
Project#2/
├── README.md
├── behavior_trees/   # 수정 XML (추가 예정)
└── assets/           # Groot2 스크린샷 및 실험 자료 (추가 예정)
```

## 진행 상황

- [x] 프로젝트 요구사항 정리
- [ ] 기본 Behavior Tree 분석 및 원본 XML 확보
- [ ] Groot2 작업 환경 구성
- [ ] Recovery 구조 수정
- [ ] 수정 XML을 Nav2에 연결
- [ ] 기본 Tree와 수정 Tree 비교 실험
- [ ] XML, 스크린샷 및 결과 정리
