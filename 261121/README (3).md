# 실습 #3 — 센서 통신 및 ROS2 기초

## 1. 학습 내용 및 이론적 배경

### 임베디드 시스템 및 통신

- **IMU(Inertial Measurement Unit):** 물체의 움직임과 자세를 파악하기 위한 관성 측정 장치이다. 가속도 센서(Accelerometer)는 선가속도를, 자이로 센서(Gyroscope)는 각속도를 측정한다. 지자기 센서(Magnetometer)를 함께 사용하여 방위 정보를 얻을 수도 있다.
- **동기식 통신(Synchronous Communication):** Clock 신호를 기준으로 송신 장치와 수신 장치가 데이터 전송 타이밍을 맞추는 통신 방식이다.
- **비동기식 통신(Asynchronous Communication):** 별도의 Clock 신호선 없이 사전에 약속된 전송 속도와 프레임 형식을 이용하는 통신 방식이다. Baud rate는 초당 전송되는 심볼의 수를 의미하며, 일반적인 UART에서는 bit/s와 동일하다.
- **UART(Universal Asynchronous Receiver/Transmitter):** TX와 RX 신호선을 이용하는 비동기 직렬 통신 방식이다. 일반적인 8N1 방식에서는 Start bit, 8개의 Data bit, Stop bit로 프레임을 구성하며, 데이터는 LSB부터 전송된다. 본 실습에서는 LiDAR와 MCU 간의 통신에 사용하였다.
- **I2C(Inter-Integrated Circuit):** SDA(Serial Data)와 SCL(Serial Clock) 두 신호선을 이용하는 동기식 통신 방식이다. 여러 센서를 동일한 버스에 연결할 수 있으며, 각 장치의 주소를 통해 통신 대상을 구분한다. Start Condition, Stop Condition 및 ACK/NACK를 통해 통신을 관리한다. 본 실습에서는 IMU와 MCU 간의 통신에 사용하였다.
- **모터 제어:** 모터 드라이버의 IN1, IN2 입력 신호를 제어하여 모터의 회전 방향을 변경할 수 있다.

### ROS2(Robot Operating System 2)

- **ROS:** 로봇 소프트웨어 개발을 위한 프레임워크로, 하드웨어 추상화, 표준화된 통신 인터페이스, 패키지 관리 등의 기능을 제공한다. RViz와 Gazebo 등의 도구를 활용하여 로봇의 상태를 시각화하거나 시뮬레이션할 수 있다.
- **ROS2의 특징:** ROS1과 달리 중앙 Master에 의존하지 않는 분산 통신 구조를 사용한다. DDS를 기반으로 노드를 발견하고 데이터를 교환하며, SROS2를 통해 인증, 접근 권한 관리 및 암호화 기능을 적용할 수 있다.
- **DDS(Data Distribution Service):** ROS2에서 노드 간 데이터 통신과 자동 발견을 지원하는 미들웨어 표준이다. Domain ID를 통해 통신 영역을 구분하며, 기본값은 0이다.
- **Node:** 로봇 시스템에서 특정 기능을 수행하는 소프트웨어 구성 단위이다.
- **Message:** 노드 간에 주고받는 데이터이며, Message Type을 통해 데이터의 구조를 정의한다.
- **Pose:** 로봇의 위치(Position)와 자세(Orientation)를 나타내는 정보이다.
- **Topic:** Publisher와 Subscriber가 메시지를 주고받는 통신 채널이다.
- **Publisher / Subscriber:** Publisher는 Topic에 메시지를 발행하고, Subscriber는 해당 Topic의 메시지를 구독하여 처리한다.

### QoS(Quality of Service)

노드 간 데이터를 주고받을 때 적용되는 통신 정책이다.

| 정책 | 종류 | 설명 |
|---|---|---|
| Reliability | Reliable | 재전송 등을 통해 데이터 전달의 신뢰성을 높임 |
| Reliability | Best Effort | 재전송을 보장하지 않고 데이터를 전달함 |
| Durability | Volatile | 이전에 발행된 메시지를 새로운 Subscriber에게 제공하지 않음 |
| Durability | Transient Local | Publisher가 일정량의 메시지를 보관하여 이후 연결된 Subscriber에게 제공할 수 있도록 함 |

### Colcon Workspace

ROS2 패키지를 개발하고 관리하기 위한 작업 공간이다. Colcon은 패키지 간의 의존성을 분석하고 빌드 순서를 결정하며, 여러 패키지를 일괄 또는 선택적으로 빌드할 수 있는 명령줄 도구이다.

| 디렉토리 | 역할 |
|---|---|
| `src/` | 개발할 패키지 및 소스코드 |
| `build/` | 빌드 과정에서 생성되는 중간 파일 |
| `install/` | 빌드 및 설치된 실행 파일, 라이브러리, 설정 파일 |
| `log/` | 빌드 및 실행 관련 로그 |

## 2. 실습 내용 및 핵심 기술

| 파일 | 구현 내용 |
|---|---|
| `imu_test.ino` | I2C 통신을 이용한 MPU6050의 3축 가속도 및 각속도 데이터 측정 |
| `lidar_test.ino` | UART 통신을 이용한 LiDAR 패킷 수신 및 각도별 거리 데이터 처리 |
| `motor_test.ino` | IN1, IN2 신호를 이용한 4개 모터의 순차적인 회전 방향 제어 |
| `1_pubsub/1_pubsub/talker.py` | 일정한 주기로 문자열 메시지를 발행하는 Publisher 노드 |
| `1_pubsub/1_pubsub/listener.py` | Topic을 구독하고 수신한 메시지를 출력하는 Subscriber 노드 |

## 3. 수행 과정 및 결과 분석

### 3.1 IMU 센서 데이터 측정

1. `Wire.begin()`을 이용하여 ESP32의 I2C 통신을 초기화한다.
2. MPU6050의 주소 `0x68`에 접근하여 전원 관리 레지스터의 Sleep 상태를 해제한다.
3. `0x3B` 레지스터부터 가속도, 온도, 자이로 데이터에 해당하는 총 14바이트를 읽는다.
4. 상위 바이트와 하위 바이트를 비트 연산을 이용하여 16비트 데이터로 변환한다.
5. 가속도는 `m/s²`, 각속도는 `deg/s` 단위로 변환하여 시리얼 모니터에 출력한다.

코드에서는 100ms의 대기 시간을 두고 센서 데이터를 반복적으로 측정한다. 이를 통해 I2C 통신을 이용한 센서 데이터 수신 및 물리량 변환 과정을 확인할 수 있다.

### 3.2 LiDAR 센서 데이터 측정

1. `Serial2.begin()`을 이용하여 230400 baud의 UART 통신을 초기화한다.
2. 패킷의 시작 바이트 `0x54`와 `0x2C`를 확인하고 총 47바이트의 데이터를 수신한다.
3. 패킷에서 시작 각도, 끝 각도 및 12개의 거리 측정값을 추출한다.
4. 시작 각도와 끝 각도 사이를 11개의 구간으로 나누어 각 측정점의 각도를 계산한다.
5. 거리 데이터를 `distances[360]` 배열에 각도별로 저장한다.
6. 각도가 360도 부근에서 0도 부근으로 넘어가는 시점을 기준으로 전체 거리 데이터를 출력한다.

각도별 거리 데이터를 이용하면 로봇 주변의 장애물 위치를 파악할 수 있으며, 이후 장애물 회피 주행 알고리즘에 활용할 수 있다.

현재 코드에서는 CRC 검증과 Confidence 값에 따른 데이터 필터링을 수행하지 않으므로, 실제 자율주행에 활용하기 위해서는 데이터의 신뢰성을 높이는 추가 처리가 필요하다.

### 3.3 모터 제어

4개 모터의 IN1, IN2 핀을 출력으로 설정하고 다음과 같은 신호를 순차적으로 전달한다.

| IN1 | IN2 | 동작 |
|---|---|---|
| HIGH | LOW | 한 방향으로 회전 |
| LOW | HIGH | 반대 방향으로 회전 |
| LOW | LOW | 구동 출력 해제 |

각 모터에 1초간 회전 명령을 전달하고 200ms의 대기 구간을 거친 뒤 반대 방향으로 회전하도록 작성하였다. 실제 회전 방향 및 정지 방식은 모터의 배선과 드라이버의 특성에 따라 달라질 수 있다.

### 3.4 ROS2 Publisher / Subscriber

1. `rclpy` 라이브러리를 이용하여 Talker와 Listener 노드를 생성한다.
2. Talker 노드에서 `create_publisher()`를 이용하여 `/demo_topic`에 문자열 메시지를 발행한다.
3. `create_timer()`를 이용하여 1초마다 경과 시간이 포함된 메시지를 생성한다.
4. Listener 노드에서 `create_subscription()`을 이용하여 동일한 Topic을 구독한다.
5. 메시지를 수신하면 Callback 함수를 실행하여 수신한 데이터를 출력한다.

**데이터 전달 구조**

`Talker (Publisher)` → `/demo_topic` → `Listener (Subscriber)`

코드상 Talker는 `Hello ROS2: 1`, `Hello ROS2: 2`와 같은 메시지를 순차적으로 발행하며, Listener는 수신한 메시지를 로그에 출력하도록 구현하였다.

이를 통해 ROS2의 기본적인 노드 구성과 Topic 기반 비동기 통신 구조를 확인할 수 있다.

## 4. 파일 구조

- `imu_test.ino`: MPU6050 센서 데이터 측정 코드
- `lidar_test.ino`: LiDAR 거리 데이터 수신 및 처리 코드
- `motor_test.ino`: 4개 모터의 회전 방향 제어 코드
- `1_pubsub/`: ROS2 Publisher / Subscriber 실습 패키지
  - `talker.py`: Publisher 노드
  - `listener.py`: Subscriber 노드
  - `setup.py`: 패키지 설치 및 실행 파일 설정
  - `package.xml`: 패키지 정보 및 의존성 설정
- `README.md`: 실습 기술문서

## 5. 실행 방법 및 참고 사항

### ESP32 센서 및 모터 실습

Arduino IDE에서 ESP32 보드 환경을 설정한 뒤 각 `.ino` 파일을 개별적으로 업로드하여 실행한다.

| 장치 | 연결 핀 |
|---|---|
| IMU SDA | GPIO 21 |
| IMU SCL | GPIO 22 |
| LiDAR RX(ESP32 수신 핀) | GPIO 16 |
| Front Right Motor | GPIO 26, 25 |
| Front Left Motor | GPIO 19, 27 |
| Rear Right Motor | GPIO 23, 12 |
| Rear Left Motor | GPIO 0, 15 |

시리얼 모니터는 115200 baud로 설정하며, 센서 및 모터 드라이버의 전원과 공통 접지 연결을 확인한다. 모터 실습은 바퀴를 지면에서 띄운 상태로 진행한다.

### ROS2 실습

Ubuntu 24.04 및 호환되는 ROS2 Jazzy 환경을 기준으로 `1_pubsub` 패키지를 Colcon Workspace의 `src/` 디렉토리에 배치하고 빌드한다.

```bash
colcon build
source install/setup.bash
```

각각의 터미널에서 다음 명령어를 실행한다.

**Terminal 1 — Publisher**

```bash
ros2 run 1_pubsub talker
```

**Terminal 2 — Subscriber**

```bash
ros2 run 1_pubsub listener
```

두 노드의 Domain ID와 Topic 이름, Message Type 및 QoS 호환성을 확인한다. 패키지 이름이 숫자로 시작하므로 ROS2 패키지 명명 규칙에 따른 경고 또는 도구 호환성 문제가 발생할 수 있다.

### 향후 과제

LiDAR의 각도별 거리 데이터와 모터 제어 기능을 활용하여 장애물 회피 주행 알고리즘을 설계하고, Overleaf를 이용하여 알고리즘의 Pseudocode를 작성한다.
