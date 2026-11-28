
/* 
 * Simple Obstacle Avoidance
 *
 * Back  :   0°
 * Left  :  90°
 * Front : 180°
 * Right : 270°
 */


// ==============================
// LiDAR 설정
// ==============================

#define LIDAR_RX 16

uint8_t packet[47];
uint16_t distances[360] = {0};

float previousAngle = -1.0;

int packetIndex = 0;
bool scanStarted = false;

unsigned long lastScanTime = 0;


// ==============================
// Motor 설정
// ==============================

// Front Right
#define FR_IN1 26
#define FR_IN2 25

// Front Left
#define FL_IN1 19
#define FL_IN2 27

// Rear Right
#define RR_IN1 23
#define RR_IN2 12

// Rear Left
#define RL_IN1 0
#define RL_IN2 15

int motorPins[8] = {
    FR_IN1, FR_IN2,
    FL_IN1, FL_IN2,
    RR_IN1, RR_IN2,
    RL_IN1, RL_IN2
};

// 각 모터의 정방향 반전 여부
// FR, FL, RR, RL 순서
bool motorReverse[4] = {
    false, false, false, false
};


// ==============================
// 장애물 회피 설정
// ==============================

#define FRONT_THRESHOLD 250
#define SCAN_TIMEOUT 500
#define MIN_VALID_COUNT 10


// ==============================
// Motor 제어 함수
// ==============================

// direction
//  1 : 정방향
// -1 : 역방향
//  0 : 정지

void setMotor(int motor, int direction) {

    int index = motor * 2;

    if (motorReverse[motor]) {
        direction = -direction;
    }

    // 먼저 두 핀을 LOW로 설정
    digitalWrite(motorPins[index], LOW);
    digitalWrite(motorPins[index + 1], LOW);

    if (direction == 1) {
        digitalWrite(motorPins[index], HIGH);
    }
    else if (direction == -1) {
        digitalWrite(motorPins[index + 1], HIGH);
    }
}


// 모든 바퀴 정지
void stopMotors() {

    for (int i = 0; i < 4; i++) {
        setMotor(i, 0);
    }
}


// 직진
void moveForward() {

    setMotor(0, 1);  // FR
    setMotor(1, 1);  // FL
    setMotor(2, 1);  // RR
    setMotor(3, 1);  // RL
}


// 좌회전
void turnLeft() {

    setMotor(0, 1);   // FR
    setMotor(1, -1);  // FL
    setMotor(2, 1);   // RR
    setMotor(3, -1);  // RL
}


// 우회전
void turnRight() {

    setMotor(0, -1);  // FR
    setMotor(1, 1);   // FL
    setMotor(2, -1);  // RR
    setMotor(3, 1);   // RL
}


// ==============================
// 장애물 회피 알고리즘
// ==============================

void avoidObstacle() {

    float leftSum = 0;
    float rightSum = 0;

    int leftCount = 0;
    int rightCount = 0;

    uint16_t frontMin = 65535;

    // 전방 60도 거리 확인
    for (int i = 150; i < 210; i++) {

        uint16_t distance = distances[i];

        // 유효하지 않은 거리값 제외
        if (distance == 0) {
            continue;
        }

        // 전방 최소 거리 계산
        if (distance < frontMin) {
            frontMin = distance;
        }

        // 왼쪽 30도
        if (i < 180) {
            leftSum += distance;
            leftCount++;
        }

        // 오른쪽 30도
        else {
            rightSum += distance;
            rightCount++;
        }
    }

    // 측정값이 충분하지 않으면 정지
    if (leftCount < MIN_VALID_COUNT ||
        rightCount < MIN_VALID_COUNT) {

        stopMotors();
        Serial.println("Invalid scan");
        return;
    }

    // 좌우 평균 거리 계산
    float leftAvg = leftSum / leftCount;
    float rightAvg = rightSum / rightCount;

    // 측정 결과 출력
    Serial.print("Front Min: ");
    Serial.print(frontMin);

    Serial.print(" mm | Left Avg: ");
    Serial.print(leftAvg);

    Serial.print(" mm | Right Avg: ");
    Serial.print(rightAvg);

    Serial.print(" mm | Action: ");

    // 장애물이 없으면 직진
    if (frontMin > FRONT_THRESHOLD) {

        moveForward();
        Serial.println("FORWARD");
    }

    // 왼쪽 공간이 더 넓으면 좌회전
    else if (leftAvg > rightAvg) {

        turnLeft();
        Serial.println("LEFT");
    }

    // 오른쪽 공간이 더 넓거나 같으면 우회전
    else {

        turnRight();
        Serial.println("RIGHT");
    }
}


// ==============================
// LiDAR 데이터 처리
// ==============================

// 2바이트를 하나의 16비트 정수로 합친다
uint16_t readUInt16(uint8_t low, uint8_t high) {

    return low | (high << 8);
}


// 수신한 LiDAR 패킷 처리
void processPacket() {

    // 시작 각도와 끝 각도
    uint16_t startRaw = readUInt16(
        packet[4], packet[5]
    );

    uint16_t endRaw = readUInt16(
        packet[42], packet[43]
    );

    // 비정상적인 각도 데이터 제외
    if (startRaw >= 36000 || endRaw >= 36000) {
        return;
    }

    float startAngle = startRaw / 100.0;
    float endAngle = endRaw / 100.0;

    if (endAngle < startAngle) {
        endAngle += 360.0;
    }

    // 12개 측정점 사이의 각도 간격
    float angleStep = (endAngle - startAngle) / 11.0;

    for (int i = 0; i < 12; i++) {

        int index = 6 + i * 3;

        // 거리값 추출
        uint16_t distance = readUInt16(
            packet[index], packet[index + 1]
        );

        // 현재 측정점의 각도 계산
        float angle = startAngle + angleStep * i;

        if (angle >= 360.0) {
            angle -= 360.0;
        }

        // 360도에서 0도로 넘어오면
        // 한 바퀴 측정 완료
        if (previousAngle > 300.0 && angle < 60.0) {

            // 첫 번째 불완전한 스캔은 사용하지 않음
            if (scanStarted) {

                avoidObstacle();
                lastScanTime = millis();
            }

            scanStarted = true;

            // 이전 측정 데이터 초기화
            for (int j = 0; j < 360; j++) {
                distances[j] = 0;
            }
        }

        // 가장 가까운 정수 각도로 반올림
        int degree = (int)(angle + 0.5);

        if (degree >= 360) {
            degree = 0;
        }

        // 유효한 거리값 저장
        if (distance > 0) {
            distances[degree] = distance;
        }

        previousAngle = angle;
    }
}


// ==============================
// 초기 설정
// ==============================

void setup() {

    // 시리얼 모니터
    Serial.begin(115200);

    // LiDAR UART 통신
    Serial2.begin(
        230400, SERIAL_8N1, LIDAR_RX, -1
    );

    // 모터 핀 초기화
    for (int i = 0; i < 8; i++) {

        pinMode(motorPins[i], OUTPUT);
        digitalWrite(motorPins[i], LOW);
    }

    stopMotors();

    lastScanTime = millis();

    Serial.println("Obstacle Avoidance Start");
}


// ==============================
// 메인 반복문
// ==============================

void loop() {

    // LiDAR 데이터 수신
    while (Serial2.available()) {

        uint8_t data = Serial2.read();

        // 첫 번째 헤더 확인
        if (packetIndex == 0) {

            if (data == 0x54) {

                packet[0] = data;
                packetIndex++;
            }
        }

        // 두 번째 헤더 확인
        else if (packetIndex == 1) {

            if (data == 0x2C) {

                packet[1] = data;
                packetIndex++;
            }
            else if (data != 0x54) {

                packetIndex = 0;
            }
        }

        // 나머지 패킷 데이터 저장
        else {

            packet[packetIndex] = data;
            packetIndex++;

            // 47바이트 수신 완료
            if (packetIndex == 47) {

                processPacket();
                packetIndex = 0;
            }
        }

        // LiDAR 스캔이 끊기면 정지
        if (millis() - lastScanTime > SCAN_TIMEOUT) {

            stopMotors();
            scanStarted = false;
        }
    }

    // 수신 데이터가 없는 경우에도 정지 확인
    if (millis() - lastScanTime > SCAN_TIMEOUT) {

        stopMotors();
        scanStarted = false;
    }
}
