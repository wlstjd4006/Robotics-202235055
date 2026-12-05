# 2026.11.29 로보틱스 AI 실습

## 1. 이론적 배경

### SLAM (Simultaneous Localization and Mapping)

로봇이 주변 환경의 지도를 작성하면서 동시에 지도 내 자신의 위치와 방향을 추정하는 기술이다.

- Input: 카메라, LiDAR, IMU, Wheel Encoder, GNSS 등
- 이번 실습에서 사용하는 센서: Wheel Encoder, LiDAR
- Output: Map, Robot Pose (Position + Orientation)

### Online SLAM vs Offline SLAM

| 구분 | Online SLAM | Offline SLAM |
| --- | --- | --- |
| 데이터 | 실시간 센서 데이터 | 저장된 로그 데이터 |
| 처리 | 실제 주행 시간에 맞추어 처리 | 컴퓨터의 연산 성능에 따라 처리 |
| 특징 | 주행하면서 지도 작성 | 데이터 수집 후 지도 작성 및 추가 최적화 가능 |

### Async SLAM vs Sync SLAM

- Async SLAM: 센서 데이터를 처리 가능한 시점에 처리하며, 처리량이 부족하면 일부 스캔을 건너뛸 수 있다. 실시간 주행에 유리하다.
- Sync SLAM: 유효한 스캔을 큐에 저장하고 순차적으로 처리한다. 데이터 누락을 줄일 수 있지만 연산이 밀릴 경우 지연이 발생할 수 있다.
- 지도 품질은 처리 방식뿐 아니라 센서 노이즈, 주행 환경, 스캔 정합 성능 등에 영향을 받는다.

### Localization

이미 작성된 지도에서 로봇의 위치와 방향을 추정하는 문제이다. 2D 환경에서는 일반적으로 Pose를 `(x, y, θ)`로 표현한다.

Kidnapped Robot Problem은 로봇이 위치 추정 과정에서 인지하지 못한 채 다른 위치로 옮겨졌을 때, 잘못된 위치 추정에서 벗어나 실제 위치를 다시 찾아야 하는 문제이다.

## 2. 핵심 기술

### Wheel Encoder와 Odometry

Wheel Encoder의 Pulse Count를 이용하여 바퀴 회전량을 구하고, 이를 통해 바퀴 이동거리, 로봇 이동거리 및 회전각을 계산할 수 있다. 이전 위치에 이동량을 누적하는 방식이 Wheel Odometry이다. 바퀴 미끄러짐 등으로 오차가 누적될 수 있다.

### 차동구동로봇 (Differential Drive Robot)

좌우 바퀴의 회전량을 각각 이용하여 로봇의 이동거리와 회전각을 구한다.

변수 정의:

- $r$: 바퀴 반지름 (m)
- $N$: 바퀴 한 바퀴당 유효 Encoder Count
- $\Delta n_L, \Delta n_R$: 좌우 바퀴의 Encoder Count 변화량
- $b$: 좌우 바퀴 사이의 거리 (m)
- $\theta$: 이동 전 로봇의 방향 (rad)

**1. 좌우 바퀴 이동거리**

$$\Delta s_L = 2\pi r\frac{\Delta n_L}{N}, \qquad \Delta s_R = 2\pi r\frac{\Delta n_R}{N}$$

**2. 로봇 중심의 이동거리**

$$\Delta s = \frac{\Delta s_R+\Delta s_L}{2}$$

**3. 로봇 회전각**

$$\Delta\theta = \frac{\Delta s_R-\Delta s_L}{b}$$

**4. 로봇 좌표 업데이트 (작은 시간 간격에서의 중점 근사)**

$$x_{new}=x+\Delta s\cos(\theta+\frac{\Delta\theta}{2})$$

$$y_{new}=y+\Delta s\sin(\theta+\frac{\Delta\theta}{2})$$

$$\theta_{new}=\theta+\Delta\theta$$

좌우 바퀴가 같은 거리만큼 이동하면 직진하고, 이동거리가 다르면 회전한다. 서로 반대 방향으로 같은 거리만큼 이동하면 제자리 회전한다.

### LiDAR와 Scan Matching

- Relative Pose (Odometry): 이전 위치를 기준으로 이동량과 회전량 추정
- Absolute Pose (Localization): 지도 좌표계를 기준으로 현재 위치와 방향 추정
- Scan to Scan Matching: 연속된 두 스캔을 비교하여 상대 이동량 추정
- Scan to Map Matching: 현재 스캔을 기존 지도와 비교하여 지도상의 위치 추정

### ICP (Iterative Closest Point)

두 Point Cloud 사이의 위치 관계를 구하는 정합 알고리즘이다.

1. 각 포인트에 대응하는 가장 가까운 포인트를 탐색한다.
2. 대응 포인트 사이의 오차를 줄이는 Rotation과 Translation을 계산한다.
3. 변환 후 대응 관계를 다시 구하고 계산을 반복한다.
4. 오차가 충분히 감소하거나 수렴하면 종료한다.

연속된 LiDAR 스캔을 비교하면 로봇의 이동거리와 회전량을 추정할 수 있다. 다만 대칭적인 공간이나 특징이 적은 긴 복도에서는 이동량을 정확하게 구하기 어려울 수 있다.

### Bayesian Estimation

이전 상태에 대한 확률 분포와 새로운 측정값을 이용하여 현재 상태에 대한 확률 분포를 갱신하는 방법이다.

- Prediction: 이전 상태와 이동 모델을 이용하여 현재 상태 예측
- Update: 현재 센서 측정값을 이용하여 예측 결과 보정

### Kalman Filter

Localization과 Tracking에 사용되는 상태 추정 알고리즘이다. 이전 상태의 추정값과 불확실성을 바탕으로 현재 상태를 예측하고, 센서 측정값을 반영하여 보정한다.

- 장점: 과거 정보와 현재 측정값을 결합하여 노이즈의 영향을 줄일 수 있다.
- 한계: 기본 Kalman Filter는 선형 모델과 Gaussian 잡음에 적합하며, 여러 위치 후보가 존재하는 다봉 분포를 표현하기 어렵다.
- 비선형 문제에는 EKF, UKF 등의 확장 방식이 사용되며, 실제 로봇에서도 널리 활용된다.

### Deterministic vs Stochastic

- Deterministic: 동일한 입력에 대해 동일한 결과를 내는 방식이다. 단일 위치 후보에 의존하는 방식은 대칭 환경에서 잘못된 위치에 수렴할 수 있다.
- Stochastic: 확률 모델을 활용하는 방식이다. 여러 위치 후보를 유지하는 확률적 방법은 위치가 불확실한 환경에서 유리할 수 있다.

### Monte Carlo

많은 무작위 샘플을 이용해 원하는 값을 근사하는 방법이다. 샘플 수가 충분하면 추정 정확도가 개선될 수 있지만 오차와 연산 비용이 존재한다.

### Particle Filter

여러 Particle을 로봇의 가능한 Pose로 사용하여 위치를 추정하는 확률적 방법이다.

1. Initialization: 가능한 위치에 Particle을 배치하고 초기 가중치를 $1/N$으로 설정한다.
2. Prediction: 로봇의 이동량에 따라 Particle을 이동시키고 노이즈를 반영한다.
3. Update: 센서 측정값과 각 Particle의 예상 측정값을 비교하여 가중치를 갱신하고 정규화한다.
4. Resampling: 가중치가 높은 Particle이 더 많이 선택되도록 N개의 샘플을 다시 추출한다. 중복 선택이 가능하다.

Resampling을 반복하면 Particle의 다양성이 줄어들고 잘못된 위치 후보에 수렴할 수 있다. 이를 완화하는 방법으로 샘플 수 증가, Jittering(작은 노이즈 추가), Systematic Resampling(CDF에서 일정 간격으로 샘플 선택), Adaptive Resampling 등이 있다.

Adaptive Resampling은 ESS(Effective Sample Size)가 낮아졌을 때만 Resampling을 수행하여 불필요한 샘플 제거를 줄이는 방법이다. 정규화된 가중치 $w_i$에 대해 다음과 같이 계산한다.

$$N_{eff}=\frac{1}{\sum_{i=1}^{N} w_i^2}$$

최종 위치는 MAP(Maximum a Posteriori), 즉 사후확률이 가장 높은 위치로 추정할 수 있다. Particle의 가중치 또는 위치 후보의 군집을 이용해 추정하며, 구현에 따라 가중 평균을 사용할 수도 있다.

### AMCL (Adaptive Monte Carlo Localization)

기존 지도에서 LiDAR와 Odometry 정보를 이용해 로봇의 위치를 추정하는 방법이다.

- 위치 추정이 확실할 때는 적은 Particle로 분포를 표현하고, 불확실할 때는 Particle 수를 늘린다.
- Nav2 AMCL은 KLD Sampling을 이용해 Particle 수를 조절한다.
- 위치 추정이 실패했을 때 무작위 Particle을 추가하는 복구 기능을 설정할 수 있다.
- ESS 기반 Adaptive Resampling은 일반적인 Particle Filter 기법이며, Nav2 AMCL의 Resampling 주기는 `resample_interval` 등의 설정을 따른다.

## 3. 실습 코드

### tf_static.py

`StaticTransformBroadcaster`를 사용하여 로봇 중심과 LiDAR, IMU 사이의 고정된 위치 관계를 발행한다.

- `hello_base_link` → `hello_laser`: (0.2, 0.3, 1.0)
- `hello_base_link` → `hello_imu`: (0.0, 0.0, -1.0)

### tf_dynamic.py

`TransformBroadcaster`를 사용하여 `hello_odom` 기준의 `hello_base_link` 위치를 0.1초마다 갱신한다. sin, cos를 이용해 원형으로 이동하는 좌표를 생성한다. 실제 로봇을 주행시키는 코드는 아니다.

### tf_listener.py

TF를 수신하여 `hello_base_link`의 원점 좌표를 `hello_laser` 기준으로 변환하고, 0.5초마다 터미널에 출력한다.

### tf_listener_laser.py

실습 목표는 LiDAR 스캔 데이터를 수신하고 거리 및 각도 정보를 x, y 좌표로 변환하여 RViz 없이 주변 환경의 형태를 파악하는 것이다.

- 각 측정값의 각도: `angle_min + i * angle_increment`
- 좌표 변환: `x = distance * cos(angle)`, `y = distance * sin(angle)`
- 유효하지 않은 거리값을 제외하고 좌표를 터미널에 출력한다.

확인한 GitHub 원본은 `tf_listener.py`와 동일하며, 위 기능은 별도로 작성한 보완 코드의 목표 및 동작 방식이다.

### lidar_mapper.py

`/scan` 토픽의 LiDAR 데이터를 수신하여 측정 지점을 `odom` 좌표계로 변환하고 RViz에 표시하는 실습이다. 최근 2,000개의 측정 지점을 `MarkerArray` 형태로 `/lidar_points`에 발행하도록 구성한다.

GitHub 원본에서는 `scan_callback()` 내부의 좌표 계산 및 저장 부분이 비어 있으며, 별도로 작성한 보완 코드에서는 해당 부분을 추가하였다.

### frames_2026-11-29_16.21.03.pdf

TF 프레임 시각화 결과 파일이다. 파일명과 목록을 기준으로 기록했으며 PDF 내부의 프레임 연결 관계는 확인하지 않았다.

## 4. 결과 및 분석

TF를 이용해 로봇과 센서 간 좌표 관계를 설정하고, LiDAR 거리 데이터를 좌표로 변환하여 주변 환경을 표현하는 실습이다. LiDAR 측정 지점을 공통 좌표계에 누적하는 방식은 주변 환경을 시각화할 수 있지만, 지도 최적화나 위치 보정이 포함된 완전한 SLAM 알고리즘은 아니다.

이번 정리는 강의 필기와 확인한 소스 코드, 별도로 작성한 보완 코드를 기준으로 하였으며 실제 주행 및 실행 결과는 검증하지 않았다.

## 5. 실행 방법

ROS2 환경을 설정하고 로봇 또는 시뮬레이터의 센서 토픽과 TF가 발행되는 상태에서 실행한다.

### SLAM Toolbox 실행

```bash
ros2 launch slam_toolbox online_async_launch.py
```

시뮬레이션 시간을 사용하는 경우 필요에 따라 `use_sim_time:=true`를 추가한다.

### TF 프레임 시각화

```bash
ros2 run tf2_tools view_frames
```

현재 TF 연결 관계를 PDF로 생성한다.

### TF 실습 코드 실행

각각 별도의 터미널에서 실행한다.

```bash
python3 tf_static.py
python3 tf_dynamic.py
python3 tf_listener.py
```
