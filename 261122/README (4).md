# 실습 #4 — ROS2 Launch, Service 및 Custom Interface

## 1. 학습 내용 및 이론적 배경

- **Launch:** 여러 ROS2 노드를 개별적으로 실행하지 않고 하나의 명령어를 통해 실행하고 관리할 수 있도록 하는 기능이다. Python, XML, YAML 등의 형식으로 Launch 파일을 작성할 수 있으며, 노드의 실행 순서 및 실행 환경 등을 설정할 수 있다.
- **Service:** Client가 Server에 요청(Request)을 전달하고 Server가 응답(Response)을 반환하는 통신 방식이다. 일회성 요청이나 짧은 작업에 적합하며, `.srv` 파일을 통해 요청과 응답의 데이터 구조를 정의한다. Action과 달리 표준화된 작업 취소 및 진행 상황 전달 기능을 제공하지 않는다.
- **Action:** 장시간 수행되는 작업에 적합한 통신 방식으로, Goal, Feedback, Result의 세 가지 요소로 구성된다. 작업 진행 상황을 전달받을 수 있으며 작업 취소 요청도 가능하다. 로봇의 목표 지점 이동이나 로봇 팔의 동작 수행 등에 활용된다.
- **Custom Interface:** ROS2에서 기본적으로 제공하는 데이터 타입 이외에 사용자가 필요한 데이터 구조를 직접 정의하는 기능이다. `.msg`, `.srv`, `.action` 파일을 이용하여 각각 Message, Service, Action의 인터페이스를 정의할 수 있다.
- **Future:** 비동기 요청의 결과를 이후에 확인하기 위한 객체이다. `call_async()`를 통해 Service 요청을 전달하고, `spin_until_future_complete()`를 이용하여 요청의 처리가 완료될 때까지 기다릴 수 있다.
- **Command Line Argument:** 프로그램을 실행할 때 전달하는 인자이다. Python에서는 `sys.argv`를 통해 접근할 수 있으며, `sys.argv[0]`은 실행 프로그램에 해당하고 실제 입력 인자는 `sys.argv[1]`부터 접근한다.

### ROS2 통신 방식 비교

| 구분 | Topic | Service | Action |
|---|---|---|---|
| 통신 구조 | Publisher / Subscriber | Client / Server | Client / Server |
| 데이터 전달 | Message | Request / Response | Goal / Feedback / Result |
| 주요 용도 | 지속적인 데이터 전달 | 일회성 요청 및 응답 | 장시간 작업 수행 |
| 인터페이스 | `.msg` | `.srv` | `.action` |
| 활용 예시 | 센서 데이터 전달 | 좌표 계산 및 상태 요청 | 목표 지점까지 로봇 이동 |

## 2. 실습 내용 및 핵심 기술

| 파일 | 구현 내용 |
|---|---|
| `my_location.launch.py` | Talker와 Listener 노드를 하나의 Launch 파일을 통해 실행 |
| `add_ints_server.py` | 두 정수를 입력받아 합을 반환하는 Service Server |
| `add_ints_client.py` | 명령줄에서 두 정수를 입력받아 Service 요청을 전달하는 Client |
| `move_robot_server.py` | 현재 좌표, 방향 및 이동 거리를 이용한 이동 후 좌표 계산 실습 |
| `move_robot_client.py` | 현재 좌표, 방향 및 이동 거리를 입력받아 Service 요청 전달 |
| `Num.msg` | 정수 데이터를 위한 사용자 정의 Message |
| `RobotPose.msg` | 로봇의 x, y 좌표 및 방향을 표현하는 사용자 정의 Message |
| `AddTwoInts.srv` | 두 정수의 합을 계산하기 위한 Service 인터페이스 |
| `MoveRobot.srv` | 이동 후 로봇의 좌표를 계산하기 위한 Service 인터페이스 |

## 3. 수행 과정 및 결과 분석

### 3.1 Launch 파일 작성

1. `LaunchDescription`을 이용하여 실행할 프로세스를 정의한다.
2. `ExecuteProcess`를 이용하여 Talker와 Listener를 각각 별도의 터미널에서 실행하도록 설정한다.
3. `RegisterEventHandler`와 `OnProcessStart`를 이용하여 Talker 프로세스가 시작된 이후 Listener 프로세스를 실행하도록 구성한다.
4. 각 터미널에서 Workspace의 환경 설정 파일을 적용한 뒤 ROS2 노드를 실행한다.

Launch 파일을 이용하면 여러 노드를 개별적으로 실행해야 하는 번거로움을 줄이고 로봇 시스템을 구성하는 프로세스를 통합적으로 관리할 수 있다.

### 3.2 Custom Interface 정의

`custom_interfaces` 패키지에서 실습에 필요한 Message와 Service의 데이터 구조를 정의하였다.

| 인터페이스 | 역할 |
|---|---|
| `Num.msg` | 정수 데이터 표현 |
| `RobotPose.msg` | 로봇의 위치 및 방향 표현 |
| `AddTwoInts.srv` | 두 정수를 요청받아 합을 응답으로 반환 |
| `MoveRobot.srv` | 현재 자세와 이동 거리를 요청받아 이동 후 자세 및 성공 여부 반환 |

Service 인터페이스에서는 `---`를 기준으로 위쪽에 Request, 아래쪽에 Response의 데이터 구조를 정의한다.

`CMakeLists.txt`의 `rosidl_generate_interfaces()`를 이용하여 사용자 정의 인터페이스를 빌드하고, Python 노드에서 해당 인터페이스를 불러올 수 있도록 구성하였다.

### 3.3 AddTwoInts Service 구현

**Server**

1. `create_service()`를 이용하여 `/add_two_ints` Service를 생성한다.
2. Client로부터 두 정수를 요청받는다.
3. Callback 함수에서 두 정수의 합을 계산한다.
4. 계산 결과를 Response에 저장하고 Client에 반환한다.

**Client**

1. `create_client()`를 이용하여 `/add_two_ints` Service에 접근한다.
2. `wait_for_service()`를 이용하여 Server가 준비될 때까지 기다린다.
3. `sys.argv`를 이용하여 입력받은 두 값을 정수로 변환한다.
4. `call_async()`를 이용하여 Service 요청을 전달한다.
5. `spin_until_future_complete()`를 이용하여 응답을 기다리고 계산 결과를 출력한다.

**데이터 전달 구조**

`Client` → `Request(a, b)` → `Server`

`Client` ← `Response(sum)` ← `Server`

두 정수의 합을 계산하는 실습을 통해 Topic 기반 통신과 달리 요청과 응답이 존재하는 Service의 통신 구조를 구현하였다.

### 3.4 MoveRobot Service 구현

현재 로봇의 좌표 `(x, y)`, 방향 `theta`, 이동 거리 `distance`를 입력받아 이동 후의 좌표를 계산하는 Service를 구현하고자 하였다.

입력 데이터는 다음과 같다.

| 변수 | 의미 |
|---|---|
| `x` | 현재 x 좌표 |
| `y` | 현재 y 좌표 |
| `theta` | 로봇의 이동 방향(도 단위) |
| `distance` | 로봇의 이동 거리 |

삼각함수를 이용하여 이동 후의 좌표를 다음과 같이 계산할 수 있다.

```text
rad = theta × π / 180

new_x = x + distance × cos(rad)
new_y = y + distance × sin(rad)
```

Python의 `math.cos()`와 `math.sin()`은 라디안 단위의 각도를 사용하므로 `math.radians()`를 이용하여 각도를 변환해야 한다.

Client에서 네 개의 입력값을 전달하고, Server에서 이동 후 좌표를 계산하여 반환하는 구조로 설계하였다.

본 실습은 실제 모터를 구동하는 것이 아니라 로봇의 이동 후 좌표를 수학적으로 계산하는 것을 목적으로 한다.

## 4. 파일 구조

- `my_location.launch.py`: 여러 ROS2 노드를 실행하기 위한 Launch 파일
- `2_srvmsg/`: ROS2 Service 실습 패키지
  - `add_ints_client.py`: 정수 합 계산 Client
  - `add_ints_server.py`: 정수 합 계산 Server
  - `move_robot_client.py`: 로봇 좌표 계산 Client
  - `move_robot_server.py`: 로봇 좌표 계산 Server
  - `setup.py`: 패키지 설치 및 실행 파일 설정
  - `package.xml`: 패키지 정보 및 의존성 설정
- `custom_interfaces/`: 사용자 정의 인터페이스 패키지
  - `msg/Num.msg`: 정수 Message
  - `msg/RobotPose.msg`: 로봇 자세 Message
  - `srv/AddTwoInts.srv`: 정수 합 계산 Service
  - `srv/MoveRobot.srv`: 로봇 좌표 계산 Service
  - `CMakeLists.txt`: 인터페이스 빌드 설정
  - `package.xml`: 패키지 정보 및 의존성 설정
- `README.md`: 실습 기술문서

## 5. 실행 방법 및 참고 사항

### 패키지 빌드

`2_srvmsg`와 `custom_interfaces` 패키지를 Colcon Workspace의 `src/` 디렉토리에 배치한 뒤 Workspace의 루트 디렉토리에서 다음 명령어를 실행한다.

```bash
colcon build
source install/setup.bash
```

사용자 정의 인터페이스를 수정한 경우 패키지를 다시 빌드하고 환경 설정 파일을 적용해야 한다.

### Launch 실행

현재 Launch 파일은 `261122/` 디렉토리에 독립적인 파일로 저장되어 있으므로 해당 디렉토리에서 파일 경로를 이용하여 실행할 수 있다.

```bash
ros2 launch ./my_location.launch.py
```

Launch 파일 내부에서 사용하는 Workspace 경로와 `gnome-terminal` 설치 여부를 확인해야 한다. 또한 이전 실습의 `1_pubsub` 패키지가 해당 Workspace에 빌드되어 있어야 한다.

### AddTwoInts Service 실행

각각의 터미널에서 Server와 Client를 실행한다. 실행 이름은 `setup.py`의 `console_scripts` 설정과 일치해야 한다.

Client에 10과 20을 전달할 경우 예상되는 응답은 다음과 같다.

```text
Sum: 30
```

### MoveRobot Service 실행

Client에서 x, y, theta, distance 순서로 네 개의 값을 전달한다.

예를 들어 다음과 같은 값을 입력한다.

```text
x = 1
y = 2
theta = 0
distance = 3
```

이론적으로 예상되는 이동 후 좌표는 다음과 같다.

```text
x = 4
y = 2
```

위 결과는 좌표 계산 공식에 따른 이론적인 예시이다.
