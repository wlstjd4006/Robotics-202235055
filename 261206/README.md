# 261206 (일) - Navigation2

## 1. Navigation2 (Nav2)

Navigation2는 ROS2에서 로봇의 자율주행을 구현하기 위한 패키지 모음이다. 지도를 기반으로 목표점까지 경로를 계획하고, 주행 중 예상하지 못한 장애물이 나타나면 상황에 따라 장애물을 회피하거나 경로를 재계산한다.

각 서버는 ROS2 Action 통신을 사용하며, Behavior Tree(BT)를 통해 전체 주행 흐름을 관리한다.

### 주요 Action Server

| Server | 역할 |
| --- | --- |
| Planner Server | 시작점에서 목표점까지의 전역 경로 계획 |
| Controller Server | 경로를 따라가기 위한 속도 명령 계산 |
| Behavior Server | 후진, 회전, 대기 등의 복구 행동 수행 |
| BT Navigator | Behavior Tree를 기반으로 전체 주행 과정 관리 |

## 2. Lifecycle Nodes

노드의 초기화, 활성화, 비활성화 및 종료를 관리하는 방식이다. Lifecycle Manager를 통해 여러 노드의 상태 전환을 순서에 맞게 관리할 수 있다.

| 상태 | 설명 |
| --- | --- |
| Unconfigured | 노드가 생성되었지만 아직 설정되지 않은 상태 |
| Inactive | 초기화 및 설정을 마쳤지만 주 기능은 활성화되지 않은 상태 |
| Active | 실제 기능을 수행하는 상태 |
| Finalized | 종료 절차를 거쳐 더 이상 활성화되지 않는 최종 상태 |

## 3. Navigation 실행

Gazebo 시뮬레이션 환경 실행

```bash
ros2 launch 9_navigation my_nav_world.launch.py
```

별도의 터미널에서 RViz 실행

```bash
rviz2
```

Nav2 실행

```bash
ros2 launch nav2_bringup bringup_launch.py map:=$HOME/robot_navigation/colcon_ws/map/custom_world.yaml use_sim_time:=true autostart:=true
```

- `map`: 주행에 사용할 지도 파일
- `use_sim_time`: 시뮬레이션 시간 사용
- `autostart`: Lifecycle 노드 자동 활성화

## 4. Planning

### 4.1 Global Planner

시작점에서 목표점까지의 전체 경로(Global Path)를 계산한다. 실제 모터 제어를 담당하지 않고 로봇이 따라갈 경로를 제공한다.

### 4.2 Costmap

주변 환경을 2차원 격자로 표현하고, 각 격자에 이동 비용을 부여한 지도이다. 장애물과 로봇의 크기, 장애물 주변의 위험도 등을 고려하여 경로를 계획한다.

Global Costmap은 전체 지도 또는 넓은 주행 영역을 대상으로 하며, 각 Cell의 비용은 `uint8`(1 Byte)로 표현한다.

| 비용 | 이름 | 의미 |
| --- | --- | --- |
| 255 | NO_INFORMATION | 관측되지 않은 영역. 통과 여부는 설정에 따라 달라짐 |
| 254 | LETHAL_OBSTACLE | 장애물이 위치한 영역 |
| 253 | INSCRIBED_INFLATED_OBSTACLE | 로봇의 내접 반경을 고려할 때 충돌 위험이 있는 영역 |
| 1~252 | Inflation Area | 장애물과 가까워질수록 이동 비용이 높아지는 영역 |
| 0 | FREE_SPACE | 장애물 비용이 없는 자유 공간 |

#### Costmap Layers

- **Static Layer**: SLAM 등으로 미리 생성한 지도를 기반으로 고정 환경을 반영한다.
- **Obstacle Layer / Voxel Layer**: 센서 데이터를 이용하여 장애물 정보를 실시간으로 반영한다. Voxel Layer는 높이 정보도 고려한다.
- **Inflation Layer**: 장애물 주변에 비용을 부여하여 로봇이 장애물과 일정 거리를 유지하도록 유도한다.

### 4.3 Dijkstra Algorithm

시작점에서 각 지점까지의 누적 비용이 가장 작은 지점부터 탐색한다. 음수가 아닌 비용을 사용하는 경우 최적 경로를 찾을 수 있지만, 목표점 방향을 별도로 고려하지 않아 탐색 범위가 넓어질 수 있다.

### 4.4 A* Algorithm

Dijkstra 알고리즘에 목표점까지의 예상 비용(Heuristic)을 추가한 방식이다.

$$f(n) = g(n) + h(n)$$

- `g(n)`: 시작점에서 현재 지점까지의 누적 비용
- `h(n)`: 현재 지점에서 목표점까지의 예상 비용
- `f(n)`: 탐색 우선순위를 결정하는 비용

적절한 Heuristic을 사용하면 목표점 방향으로 탐색을 집중하여 탐색량을 줄일 수 있다.

### 4.5 알고리즘 비교 실습

NavFn Planner를 사용하는 경우 `nav2_params.yaml`의 해당 Planner 설정에서 `use_astar` 값을 변경하여 비교할 수 있다.

```yaml
# Dijkstra
use_astar: false

# A*
# use_astar: true
```

동일한 지도, 시작점, 목표점에서 두 알고리즘의 경로와 계획 시간을 비교한다.

> 실제 실행 결과 및 RViz 스크린샷은 실습 후 추가한다.

## 5. Frontier Exploration

미탐색 영역을 탐험하여 지도 정보를 확장하는 방식이다. Frontier는 자유 공간(Free Cell)과 미관측 영역(Unknown Cell)의 경계를 의미한다.

1. Frontier 후보 생성
2. 후보 중 탐험할 목표점 선택
3. 목표점까지 Global Path 생성
4. Local Controller를 통해 이동
5. 센서 데이터를 이용하여 지도 갱신 및 반복

## 6. Local Planner (Controller)

Global Path를 따라가기 위해 실제 주행에 필요한 선속도와 각속도를 계산한다. Local Costmap을 이용하여 주변 장애물에 대응하며, 실시간 제어를 위해 비교적 빠른 주기로 동작한다(예: 20Hz).

| 구분 | Global Costmap | Local Costmap |
| --- | --- | --- |
| 범위 | 전체 또는 넓은 지도 영역 | 로봇 주변의 제한된 영역 |
| 목적 | 전역 경로 계획 | 실시간 주행 및 충돌 회피 |
| 좌표계 | 일반적으로 map | 일반적으로 odom |

Local Costmap은 Rolling Window 설정을 통해 로봇의 이동을 따라갈 수 있다. Trajectory는 로봇이 앞으로 이동할 것으로 예측되는 경로이며, 관련 시각화가 제공되는 경우 RViz에서 확인할 수 있다.

### 6.1 Look-ahead (Pure Pursuit)

1. Euclidean Distance 등을 이용해 현재 로봇 위치와 가까운 경로 지점을 찾는다.
2. 경로 위에서 일정 거리 앞의 Look-ahead Point를 선택한다.
3. 목표점 좌표를 로봇 기준 좌표계로 변환한다. 로봇의 위치를 원점, 진행 방향을 x축으로 둔다.
4. 목표점에 도달하기 위한 곡률을 계산한다. 일반적인 ROS 좌표계에서 양수는 좌회전, 음수는 우회전을 의미한다.
5. 선속도와 각속도를 계산하여 주행 명령을 전달한다.

$$\kappa = \frac{2y_L}{x_L^2+y_L^2}$$

$$\omega = v\kappa$$

### 6.2 Look-ahead Distance

- 너무 길면 급커브에서 경로 안쪽을 가로지르거나 경로를 크게 벗어날 수 있다.
- 너무 짧으면 작은 오차에도 민감하게 반응하여 주행이 불안정해질 수 있다.
- U자형 경로에서는 부적절한 목표점 선택으로 경로 추종에 어려움이 발생할 수 있다.
- 거리 단축, 목표점 방향 검사, 속도에 따라 거리를 조절하는 Adaptive Look-ahead 등을 활용할 수 있다.

## 7. Local Planner 알고리즘

### 7.1 DWA (Dynamic Window Approach) / DWB

현재 속도와 가속도 제한을 고려하여 가능한 속도 후보를 생성하고, 일정 시간 동안의 예상 이동 경로를 평가한다. DWB는 DWA를 기반으로 여러 Critic을 통해 후보를 평가하는 Nav2 Controller이다.

상대적으로 계산 구조가 단순하지만 짧은 범위의 후보 평가에 의존하므로 복잡한 환경에서 국소 최적점에 갇힐 수 있다.

### 7.2 TEB (Timed Elastic Band)

경로를 고무줄처럼 연결된 지점들의 집합으로 표현하고, 장애물과의 거리, 이동 시간, 로봇의 운동 제약 등을 고려해 경로를 최적화한다. 비선형 최적화를 사용하여 부드러운 경로를 생성한다.

### 7.3 MPPI (Model Predictive Path Integral)

로봇의 운동 모델과 속도, 가속도 등의 제약을 기반으로 제어 입력에 확률적 변화를 주어 여러 미래 Trajectory를 생성한다.

각 Trajectory를 여러 Critic으로 평가하고, 비용이 낮은 후보에 더 큰 가중치를 부여하여 제어 입력을 갱신한다. 단순히 최저 비용의 후보 하나만 선택하는 방식은 아니다.

많은 후보를 반복적으로 평가하므로 연산량이 비교적 많으며, 하드웨어 성능이 실시간 제어에 영향을 준다.

#### MPPI Critics

| Critic | 역할 |
| --- | --- |
| ConstraintCritic | 로봇 운동 모델의 제약 위반에 비용 부여 |
| CostCritic | Costmap을 기준으로 장애물 및 충돌 위험 평가 |
| GoalCritic | 최종 목표 위치까지의 거리 평가 |
| GoalAngleCritic | 최종 목표 방향(yaw)과의 차이 평가 |
| PreferForwardCritic | 후진보다 전진을 선호하도록 유도 |
| PathFollowCritic | 전역 경로를 따라 전진하도록 유도 |
| PathAlignCritic | 예측 경로와 전역 경로의 일치 정도 평가 |
| PathAngleCritic | 전역 경로 방향과 로봇 진행 방향의 차이 평가 |

Critic의 주요 설정값은 `cost_weight`와 `cost_power`이다.

- `weight`: 각 평가 항목이 전체 비용에 미치는 영향 조절
- `power`: 비용의 비선형적인 증가 정도 조절

비용 함수는 개념적으로 가중치와 지수를 이용해 표현할 수 있다. 실제 연산 순서는 Critic 구현에 따라 달라질 수 있으며, power를 3으로 설정한다고 해서 해당 행동이 절대 금지되는 것은 아니다.

## 8. Decision Making

### 8.1 FSM (Finite State Machine)

State(상태)와 Transition(전이)을 이용하여 행동을 결정한다. 상태와 전이 조건이 많아질수록 전체 구조가 복잡해지고 관리하기 어려워질 수 있다.

### 8.2 Behavior Tree (BT)

행동 결정 과정을 트리 구조로 표현하는 방식이다. 행동을 모듈 단위로 구성할 수 있어 복잡한 로봇 행동을 관리하기에 적합하다.

- 실행 노드(Leaf Node): Action 및 Condition 수행
- 제어 노드: Composite(Control) 및 Decorator 노드 등을 통해 실행 흐름 제어
- Tick 단위로 노드 실행 및 평가
- Child의 실행 결과가 Parent로 전달됨(Bubble Up)

| 반환 상태 | 의미 |
| --- | --- |
| SUCCESS (S) | 실행 성공 |
| FAILURE (F) | 실행 실패 |
| RUNNING (R) | 실행 진행 중 |

### 8.3 BT 제어 노드

#### Selector / Fallback

왼쪽부터 Child를 실행하며, 실패한 경우 다음 Child를 검사한다.

- SUCCESS: 하나의 Child가 성공한 경우
- FAILURE: 모든 Child가 실패한 경우
- RUNNING: 현재 Child가 실행 중인 경우
- 일반적인 Fallback은 다음 Tick에서 실행 중이던 Child부터 재개한다.

#### Sequence

왼쪽부터 Child를 순서대로 실행하며, 성공한 경우 다음 Child로 진행한다.

- SUCCESS: 모든 Child가 성공한 경우
- FAILURE: 하나의 Child가 실패한 경우
- RUNNING: 현재 Child가 실행 중인 경우

#### Parallel

여러 Child를 Tick하여 설정된 성공 및 실패 개수 조건에 따라 결과를 반환한다. 완료된 Child를 다시 Tick하는지는 구현에 따라 다르며, 반드시 별도 스레드에서 병렬 실행되는 것은 아니다.

#### Reactive Fallback

Fallback과 유사하지만 매 Tick에서 앞쪽 Child부터 다시 평가한다. 배터리 상태 등 우선순위가 높은 조건이나 행동을 지속적으로 확인할 때 유용하다.

#### Reactive Sequence

Sequence와 유사하지만 앞쪽 Child부터 다시 평가하여 선행 조건이 여전히 충족되는지 확인한다.

#### Pipeline Sequence

현재 실행 중인 Child뿐 아니라 이미 진행했던 앞쪽 Child도 다시 Tick할 수 있다. Nav2에서는 경로 추종 중에도 경로 계획을 갱신하는 데 활용한다.

```text
ComputePathToPose -> FollowPath
```

#### Recovery Node

두 개의 Child로 구성된다.

- Child 1: Main Action
- Child 2: Recovery Action

주 행동에 실패하면 복구 행동을 실행하고, 복구에 성공하면 주 행동을 다시 시도한다. 주 행동 성공 시 SUCCESS를 반환하고, 복구 실패 또는 재시도 횟수 초과 시 FAILURE를 반환한다.

#### Round Robin

Child를 순환하며 실행한다. Child가 성공하면 SUCCESS를 반환하고 다음 호출 시 다음 Child부터 실행한다. 실패한 경우 다음 Child를 시도하며, 모든 Child가 실패하면 FAILURE를 반환한다. 실행 중인 Child는 계속 Tick한다.
