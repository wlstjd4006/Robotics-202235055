# 261205 (토) - SLAM: Mapping

## 1. Occupancy Grid Map

Occupancy Grid Map은 지도를 일정한 크기의 격자(Grid)로 나누고, 각 Cell의 점유 상태를 표현하는 지도 방식이다.

- **Free**: 장애물이 없는 빈 공간
- **Occupied**: 장애물이 존재하는 공간
- **Unknown**: 관측되지 않았거나 데이터가 부족한 공간

각 Cell은 지도에서 하나의 픽셀에 대응하며, Resolution에 따라 실제 공간에서의 크기가 결정된다.

## 2. Bayesian Filter

SLAM에서는 센서의 관측값을 기반으로 각 Cell에 장애물이 존재할 확률을 갱신하기 위해 베이즈 정리를 사용한다.

$$
P(A|B)=\frac{P(B|A)P(A)}{P(B)}
$$

센서의 특성을 다음과 같은 확률로 표현할 수 있다.

- `P(hit | occ) = 0.8`: 실제 장애물이 있을 때 센서가 장애물을 감지할 확률
- `P(hit | free) = 0.02`: 실제 장애물이 없는데 센서가 장애물을 감지할 확률

위 수치는 센서 모델을 설명하기 위한 예시이며, 센서의 성능에 따라 달라진다. 반복적인 관측을 통해 Cell의 점유 확률을 갱신한다.

## 3. Occupancy 데이터 관리

### 3.1. 확률값 보존 (0 ~ 1)

- 원본 확률 정보를 직관적으로 보존할 수 있다.
- 고정밀도 실수형 데이터를 사용할 경우 메모리 부담이 커질 수 있다.
- 작은 확률값을 반복해서 곱할 경우 Underflow가 발생할 수 있다.

### 3.2. Log Space 변환

확률값에 로그를 적용하여 데이터를 관리하는 방식이다.

- 표현 범위: -∞ ~ 0 (Log Probability)
- Underflow 발생 위험 감소
- 작은 확률값을 안정적으로 표현 가능
- 곱셈을 덧셈으로 변환하여 연산 효율을 높일 수 있음

Occupancy Grid의 점유 확률 갱신에는 Log-Odds 방식도 사용된다. Log-Odds의 표현 범위는 -∞ ~ +∞이다.

### 3.3. 정수형 Scaling (0 ~ 100)

확률값을 일정한 범위의 정수로 변환하여 저장하는 방식이다.

- 효율적인 데이터 관리 및 메모리 절감
- 연산 단순화
- 변환 과정에서 정밀도 손실 발생

### 3.4. Trinary 표현

Threshold를 기준으로 Cell을 세 가지 상태로 구분한다.

| 상태 | ROS OccupancyGrid 값 |
| --- | ---: |
| Free | 0 |
| Occupied | 100 |
| Unknown | -1 |

- 고속 판별이 가능하다.
- 임계값 설정을 통해 일부 센서 노이즈의 영향을 줄일 수 있다.
- 세부적인 확률 정보가 손실된다.
- `int8` 자료형으로 표현할 수 있다.

## 4. Map 파일 데이터 형식

SLAM을 통해 생성된 지도는 일반적으로 PGM 이미지 파일과 YAML 설정 파일로 저장한다.

- `map.pgm`: Grayscale 형태의 지도 이미지
- `map.yaml`: 지도 이미지의 위치 및 속성을 정의하는 설정 파일

### map.yaml 주요 항목

| 항목 | 설명 |
| --- | --- |
| `image` | 지도 이미지 파일 경로 |
| `mode` | 지도 데이터의 변환 방식 |
| `resolution` | 한 픽셀이 나타내는 실제 거리(m/pixel) |
| `origin` | 지도 좌측 하단의 위치 및 방향 `[x, y, yaw]` |
| `negate` | 이미지 명암 해석의 반전 여부 |
| `occupied_thresh` | 장애물로 판단하는 점유 확률 임계값 |
| `free_thresh` | 빈 공간으로 판단하는 점유 확률 임계값 |

Trinary 모드에서는 두 임계값 사이의 영역을 Unknown으로 처리한다.

## 5. SLAM 동작 과정

### 시뮬레이션의 주요 전제

- 로봇 이동의 연속성을 가정한다.
- 시작 위치와 방향을 알고 시작한다.
- Kidnapped Robot Problem은 이번 시뮬레이션에서 다루지 않는다.

Kidnapped Robot Problem은 로봇의 실제 위치가 갑작스럽게 변경되어 기존 위치 추정 결과와 실제 위치가 일치하지 않는 문제이다.

### 처리 절차

```text
LiDAR 또는 Encoder Odometry
            ↓
Pose Prediction (30 Hz)
            ↓
Scan-to-Map Optimization
            ↓
Pose Update (10 Hz)
```

Odometry를 기반으로 로봇의 위치를 예측하고, LiDAR 관측값과 지도를 비교하여 위치를 보정한다. 위 주기는 수업에서 정리한 예시이며 실제 설정에 따라 달라질 수 있다.

SLAM(Simultaneous Localization and Mapping)은 위치 추정과 지도 생성을 함께 수행하는 기술이다. 두 과정은 서로 영향을 주며 반복적으로 갱신되지만 반드시 동일한 주기로 실행되는 것은 아니다.

## 6. Frontend / Backend

- **Frontend**: 센서 데이터를 처리하여 로봇의 이동 및 관측 정보를 추출한다. Scan Matching 등을 수행한다.
- **Backend**: Frontend에서 얻은 정보를 바탕으로 위치 및 지도에 대한 최적화를 수행한다.

### Factor Graph

Factor Graph는 SLAM의 위치 추정 및 최적화 문제를 그래프 형태로 표현하고 해결하기 위한 수학적 모델이다.

| 구성 요소 | 설명 |
| --- | --- |
| State (Variable Node) | 로봇의 Pose, Landmark 등의 상태 |
| Factor | Motion, Observation 등 상태 사이의 제약 조건 |

Factor Graph에서는 변수 노드와 Factor 노드를 연결하여 상태 간 관계를 표현한다.

### Loop Closure

로봇이 이전에 방문했던 위치를 다시 방문했음을 인식하고, 이동 과정에서 누적된 위치 추정 오차를 보정하는 과정이다.

## 7. Sensor Fusion

센서에서 얻은 데이터는 관측값이며 실제 값(Ground Truth)과 항상 일치하지는 않는다.

Sensor Fusion은 여러 센서의 데이터를 결합하여 각 센서의 약점을 보완하고, 관측값의 불확실성을 고려하여 보다 정확한 상태를 추정하는 기술이다.

IMU와 Encoder Odometry 등의 데이터를 융합하여 로봇의 위치, 방향, 속도 등을 추정할 수 있다.

### KF / EKF

| 구분 | KF (Kalman Filter) | EKF (Extended Kalman Filter) |
| --- | --- | --- |
| 시스템 모델 | 선형 | 비선형 |
| 추정 방식 | 선형 가우시안 모델 기반 | 비선형 모델을 국소적으로 선형화하여 가우시안 근사 |
| 주요 특징 | 선형 시스템의 상태 추정 | 로봇의 비선형 이동 및 관측 모델에 적용 가능 |

센서 융합의 갱신 주기는 센서의 주기와 시스템 설정에 따라 결정된다.

### EKF / AMCL

- **EKF**: 여러 센서 데이터를 융합하여 로봇의 상태를 추정한다.
- **AMCL (Adaptive Monte Carlo Localization)**: 기존 지도와 센서 관측값을 바탕으로 Particle Filter를 이용하여 로봇의 위치를 추정한다.

수업에서 다루는 로봇 시스템은 EKF와 AMCL을 모두 활용한다.
