# 2026.11.28 로보틱스 AI 실습

## 1. 이론적 배경

### AMR (Autonomous Mobile Robot)

AMR은 자율 이동 로봇으로, 주변 환경을 인지하고 스스로 주행 계획을 세워 이동하는 로봇이다.

- 인지(Perception): 센서를 이용하여 실시간으로 주변 정보를 수집한다.
- 계획(Planning): 수집한 정보를 바탕으로 주행 계획을 세우고 지속적으로 수정한다.
- 제어(Control): 주행 계획에 따라 로봇의 움직임을 제어한다.

인지 → 계획 → 행동(제어)의 과정이 반복된다.

### 로봇의 주요 센서

- GNSS (Global Navigation Satellite System): 위성 신호의 거리 정보를 이용해 위치를 추정한다. GPS는 GNSS의 한 종류이며, 실내에서는 위성 신호 수신이 어려워 사용이 제한된다.
- Encoder: 바퀴의 회전량을 측정하여 이동 거리와 속도를 추정한다. 바퀴의 반지름과 회전량을 이용하여 로봇의 상대적인 이동량을 계산할 수 있다.
- LiDAR (Light Detection and Ranging): 레이저를 이용하여 주변 물체까지의 거리를 측정한다. 회전형 LiDAR는 주변 360도를 스캔할 수 있다.

### 2D LiDAR와 3D LiDAR

| 구분 | 2D LiDAR | 3D LiDAR |
| --- | --- | --- |
| 측정 범위 | 하나의 평면 | 3차원 공간 |
| 좌표 | x, y | x, y, z |
| 데이터 | 평면 거리 데이터 | Point Cloud |
| 연산량 | 상대적으로 적음 | 상대적으로 많음 |

3D LiDAR는 16, 32, 128채널 등 여러 채널을 이용할 수 있으며, Point Cloud를 Voxel 단위로 처리할 수도 있다.

### LiDAR 데이터 구조

ROS2의 `sensor_msgs/msg/LaserScan` 메시지는 다음과 같은 정보를 포함한다.

| 항목 | 설명 |
| --- | --- |
| `angle_min`, `angle_max` | 측정 시작 및 종료 각도 |
| `angle_increment` | 각 측정 지점 사이의 각도 간격 |
| `range_min`, `range_max` | 유효한 최소 및 최대 측정 거리 |
| `scan_time` | 스캔 사이의 시간 |
| `time_increment` | 각 측정값 사이의 시간 간격 |
| `ranges` | 각 방향의 거리 측정값 배열 |
| `intensities` | 반사 신호 강도 배열(지원하는 경우) |

측정 개수는 `len(ranges)`로 확인할 수 있다.

각 측정 지점의 거리 r과 각도 θ를 이용하면 LiDAR 기준 좌표를 계산할 수 있다.

- x = r × cos(θ)
- y = r × sin(θ)

### Euler Angle과 Quaternion

Euler Angle은 세 축을 기준으로 물체의 회전을 표현하는 방식이다.

- Roll: x축을 기준으로 회전
- Pitch: y축을 기준으로 회전
- Yaw: z축을 기준으로 회전

Euler Angle은 회전 순서에 영향을 받으며, 두 회전축이 일치하여 회전 자유도를 하나 잃는 Gimbal Lock 문제가 발생할 수 있다.

Quaternion은 실수 성분 w와 허수 성분 x, y, z를 이용하여 회전을 표현한다. 회전을 나타내는 단위 Quaternion은 다음 조건을 만족한다.

`w² + x² + y² + z² = 1`

Quaternion은 Euler Angle에서 발생하는 Gimbal Lock 문제를 피할 수 있다.

## 2. 핵심 기술

### TF (Transform)

TF는 ROS2에서 여러 좌표계 사이의 위치 및 회전 관계를 관리하는 시스템이다. 로봇 본체와 각 센서 사이의 위치 관계를 정의하고 서로 다른 기준의 좌표를 변환할 수 있다.

- Parent Frame: 기준이 되는 부모 좌표계 (`header.frame_id`)
- Child Frame: 부모 좌표계에 대한 위치와 회전을 나타내는 자식 좌표계 (`child_frame_id`)

일반적인 로봇의 TF 구조 예시는 다음과 같다.

```text
map
 └── odom
      └── base_footprint
           └── base_link
                └── base_scan
```

- `map`: 지도 기준 좌표계
- `odom`: 초기 위치 등을 기준으로 누적 이동에 따라 추정되는 연속적인 좌표계
- `base_footprint`: 로봇 중심을 바닥에 투영한 좌표계
- `base_link`: 로봇 본체의 기준 좌표계
- `base_scan`: LiDAR의 기준 좌표계

### Static TF와 Dynamic TF

- Static TF: 로봇 본체와 고정된 센서처럼 상대적인 위치 및 회전 관계가 변하지 않는 좌표계 사이의 변환이다. 한 번 정의하여 발행한다.
- Dynamic TF: 로봇의 이동처럼 시간에 따라 위치 및 회전 관계가 변하는 좌표계 사이의 변환이다. 지속적으로 업데이트한다.

### Broadcaster와 Listener

- Broadcaster: 좌표계 사이의 변환 정보를 발행한다.
- Listener: 발행된 변환 정보를 수신하고, 필요한 좌표 변환에 활용한다.

LiDAR가 발행한 데이터의 구조를 파악하고, 측정값을 좌표로 변환하여 주변 환경을 알아낼 수 있다.

### ROS2 속도 제어

`/cmd_vel` 토픽에 `TwistStamped` 메시지를 발행하여 로봇의 선속도와 각속도를 제어한다.

```bash
ros2 topic pub /cmd_vel geometry_msgs/msg/TwistStamped "{twist: {angular: {z: 1.0}}}"
```

위 명령은 z축 기준 각속도 1.0 rad/s를 발행한다. 발행되는 메시지는 다음 명령으로 확인할 수 있다.

```bash
ros2 topic echo /cmd_vel
```

## 3. 실습 수행 내용

LiDAR 데이터를 이용해 장애물을 감지하고, 장애물이 존재할 경우 공간이 더 넓은 방향으로 회전하는 장애물 회피 알고리즘을 구현하였다. 이후 Odometry의 Yaw 값을 이용한 회전 제어와 후진 탈출 기능을 추가하였다.

### `simple_oa.py`

- `/scan` 토픽을 구독하여 전방 거리 데이터의 최솟값과 좌우 평균 거리를 계산한다.
- 전방 최솟값이 0.25m보다 크면 0.2m/s로 전진한다.
- 장애물이 감지되면 정지한 후 평균 거리가 더 큰 방향으로 0.5rad/s의 각속도로 회전한다.
- 회전 및 이동 명령을 `/cmd_vel` 토픽으로 발행한다.

### `simple_yaw_oa.py`

기존 장애물 회피 코드에 `/odom` 토픽을 구독하는 기능을 추가하였다. Quaternion을 Euler Angle로 변환하여 현재 Yaw 값을 얻고, 목표 회전 각도를 설정한다.

- MOVE: 전방에 장애물이 없으면 전진한다.
- TURN: 장애물이 감지되면 좌우 평균 거리를 비교하여 회전 방향과 목표 각도(30도)를 설정한다.
- 현재 Yaw와 목표 Yaw의 차이를 이용하여 회전을 제어하도록 구성하였다.

### `escape.py`

기존 Yaw 기반 장애물 회피 코드에 ESCAPE 상태를 추가하였다.

- 좌우 평균 거리가 모두 0.3m 미만이고 전방 장애물이 감지되면 ESCAPE 상태로 전환한다.
- 후방 최소 거리가 0.25m보다 크면 0.1m/s로 후진한다.
- 좌우 중 한쪽의 평균 거리가 0.3m보다 커지면 해당 공간을 고려하여 회전한 후 다시 전진한다.
- 후방에 장애물이 있거나 유효한 후방 측정값이 없으면 후진하지 않는다.

## 4. 구현 결과 및 분석

기본 장애물 회피 방식에서 Yaw를 이용한 목표 각도 기반 회전 방식으로 확장하고, 좌우가 모두 막힌 상황을 고려한 후진 탈출 상태를 추가하였다. 세 코드의 차이는 다음과 같다.

| 파일 | 주요 기능 |
| --- | --- |
| `simple_oa.py` | LiDAR 기반 장애물 회피 |
| `simple_yaw_oa.py` | Yaw 기반 목표 각도 회전 |
| `escape.py` | 후방 장애물 확인 및 후진 탈출 |

전방 좌우 영역을 배열의 앞부분과 뒷부분으로 구분하므로 실제 측정 각도와 해상도가 코드의 가정에 맞는지 확인할 필요가 있다. 또한 `simple_yaw_oa.py`의 회전 종료 조건은 음수 각도 오차를 고려하도록 보완할 필요가 있다.

실제 주행 결과와 탈출 성공 여부는 실행을 통해 확인해야 한다.

## 5. 실행 방법

ROS2 환경에서 `/scan`, `/odom`(Yaw 기반 코드에 필요), `/cmd_vel` 토픽을 확인하고 로봇 또는 시뮬레이션을 실행한 상태에서 원하는 코드 하나를 실행한다.
