#include <Arduino.h>

const int LIDAR_RX = 16;
const int LIDAR_TX = 17;
const int MOTOR_PINS[4][2] = {{26, 25}, {19, 27}, {23, 12}, {0, 15}};
const bool MOTOR_REVERSED[4] = {false, false, false, false};  // FR, FL, RR, RL

const int STOP_MM = 350;
const int CLEAR_MM = 450;
const int TURN_GUARD_MM = 220;
const int START_PWM = 200;
const int DRIVE_PWM = 160;
const int TURN_PWM = 175;
const int REVERSE_PWM = 150;
const uint32_t START_PWM_MS = 160;
const uint32_t TURN_MS = 350;
const uint32_t REVERSE_MS = 400;
const uint32_t PACKET_TIMEOUT_MS = 150;
const uint32_t SCAN_TIMEOUT_MS = 400;

enum Motion { STOPPED, FORWARD, TURNING, REVERSING };
enum Direction { FRONT, LEFT_SIDE, RIGHT_SIDE, REAR, DIRECTIONS };
const char* MOTION_NAME[] = {"STOP", "FORWARD", "TURN", "REVERSE"};
const int CENTER_ANGLE[] = {180, 90, 270, 0};  // 앞, 왼쪽, 오른쪽, 뒤
const int PACKET_SIZE = 47;

struct Scan {
    int distance[DIRECTIONS];
    uint8_t coverage[DIRECTIONS];
    int nearest;
};

Motion motion = STOPPED;
uint32_t motionStarted = 0;
bool turnLeft = true;
bool backedUp = false;
bool starting = false;
const char* status = "WAIT_SCAN";

uint8_t packet[PACKET_SIZE];
uint32_t lastPacket = 0;
uint32_t scanStarted = 0;
uint32_t lastScan = 0;
float previousAngle = -1.0f;
bool scanning = false;
bool scanStartedStopped = false;
Scan scan = {};
Scan latest = {};

void setMotion(Motion next, uint32_t now, const char* reason);

void setDrive(int left, int right) {
    for (int i = 0; i < 4; i++) {
        analogWrite(MOTOR_PINS[i][0], 0);
        analogWrite(MOTOR_PINS[i][1], 0);
    }
    for (int i = 0; i < 4; i++) {
        int pwm = (i % 2 == 0) ? right : left;
        if (MOTOR_REVERSED[i]) pwm = -pwm;
        if (pwm > 0) analogWrite(MOTOR_PINS[i][0], pwm);
        if (pwm < 0) analogWrite(MOTOR_PINS[i][1], -pwm);
    }
}

void applyPwm(bool boost) {
    if (motion == FORWARD) {
        int pwm = boost ? START_PWM : DRIVE_PWM;
        setDrive(pwm, pwm);
    } else if (motion == REVERSING) {
        int pwm = boost ? START_PWM : REVERSE_PWM;
        setDrive(-pwm, -pwm);
    } else if (motion == TURNING) {
        int pwm = boost ? START_PWM : TURN_PWM;
        int left = turnLeft ? -pwm : pwm;
        setDrive(left, -left);
    } else {
        setDrive(0, 0);
    }
}

void setMotion(Motion next, uint32_t now, const char* reason) {
    status = reason;
    if (motion == next) return;

    motion = next;
    motionStarted = now;
    starting = next != STOPPED;
    applyPwm(starting);
    Serial.printf("%s | %s\n", MOTION_NAME[motion], status);
}

int knownDistance(int direction) {
    // 한 방향의 70도 구간을 세 부분으로 나눠, 각 부분에서 유효값을 확인한다.
    return latest.coverage[direction] == 0b111 ? latest.distance[direction] : -1;
}

void finishScan(uint32_t now) {
    latest = scan;
    lastScan = now;

    int front = knownDistance(FRONT);
    int rear = knownDistance(REAR);
    if (motion == FORWARD) {
        if (front < 0) setMotion(STOPPED, now, "FRONT_DATA");
        return;
    }
    if (motion == REVERSING) {
        if (rear < 0) setMotion(STOPPED, now, "REAR_DATA");
        return;
    }
    if (motion == TURNING) {
        if (latest.nearest == 0) setMotion(STOPPED, now, "TURN_DATA");
        return;
    }
    // 회피 중에 받은 스캔은 다음 출발 판단에 쓰지 않는다.
    if (!scanStartedStopped) return;
    if (front < 0) {
        status = "FRONT_DATA";
        return;
    }

    int left = knownDistance(LEFT_SIDE);
    int right = knownDistance(RIGHT_SIDE);
    bool roomToTurn = latest.nearest > TURN_GUARD_MM;
    bool canTurnLeft = roomToTurn && left > TURN_GUARD_MM;
    bool canTurnRight = roomToTurn && right > TURN_GUARD_MM;

    // 후진 직후에는 공간이 있으면 먼저 돌아서 같은 장애물로 되돌아가는 것을 줄인다.
    if (front > CLEAR_MM && (!backedUp || (!canTurnLeft && !canTurnRight))) {
        backedUp = false;
        setMotion(FORWARD, now, "FRONT_CLEAR");
    } else if (canTurnLeft || canTurnRight) {
        if (!canTurnRight || (canTurnLeft && left > right + 100)) turnLeft = true;
        if (!canTurnLeft || (canTurnRight && right > left + 100)) turnLeft = false;
        backedUp = false;
        setMotion(TURNING, now, turnLeft ? "LEFT" : "RIGHT");
    } else if (rear > CLEAR_MM) {
        backedUp = true;
        setMotion(REVERSING, now, "REAR_CLEAR");
    } else {
        status = "NO_CLEAR_PATH";
    }
}

void processPoint(float angle, int distance, uint32_t now) {
    if (previousAngle - angle > 180.0f) {
        if (scanning) finishScan(now);
        scan = {};
        scanning = true;
        scanStarted = now;
        scanStartedStopped = motion == STOPPED;
    }
    previousAngle = angle;
    if (!scanning || distance <= 0 || distance > 12000) return;

    if (scan.nearest == 0 || distance < scan.nearest) scan.nearest = distance;
    if (motion == TURNING && distance <= TURN_GUARD_MM) {
        setMotion(STOPPED, now, "TURN_TOO_CLOSE");
    }

    for (int d = 0; d < DIRECTIONS; d++) {
        float offset = angle - CENTER_ANGLE[d];
        if (offset > 180.0f) offset -= 360.0f;
        if (offset < -180.0f) offset += 360.0f;
        if (offset < -35.0f || offset > 35.0f) continue;

        int part = offset < -15.0f ? 0 : (offset > 15.0f ? 2 : 1);
        scan.coverage[d] |= uint8_t(1 << part);
        if (scan.distance[d] == 0 || distance < scan.distance[d]) scan.distance[d] = distance;
        if (motion == FORWARD && d == FRONT && distance <= STOP_MM) {
            setMotion(STOPPED, now, "FRONT_BLOCKED");
        } else if (motion == REVERSING && d == REAR && distance <= STOP_MM) {
            setMotion(STOPPED, now, "REAR_BLOCKED");
        }
        break;
    }
}

bool readPacket() {
    if (Serial2.available() < PACKET_SIZE) return false;
    if (Serial2.read() != 0x54 || Serial2.peek() != 0x2C) return false;

    packet[0] = 0x54;
    for (int i = 1; i < PACKET_SIZE; i++) packet[i] = uint8_t(Serial2.read());

    uint8_t crc = 0;
    for (int i = 0; i < PACKET_SIZE - 1; i++) {
        crc ^= packet[i];
        for (int bit = 0; bit < 8; bit++) {
            crc = uint8_t((crc & 0x80) ? (crc << 1) ^ 0x4D : crc << 1);
        }
    }
    return crc == packet[PACKET_SIZE - 1];
}

uint16_t readU16(int index) {
    return uint16_t(packet[index] | (uint16_t(packet[index + 1]) << 8));
}

void processPacket(uint32_t now) {
    float start = readU16(4) / 100.0f;
    float end = readU16(42) / 100.0f;
    if (start >= 360.0f || end >= 360.0f) return;
    if (end < start) end += 360.0f;
    if (end <= start || end - start > 30.0f) return;

    lastPacket = now;
    float step = (end - start) / 11.0f;
    for (int i = 0; i < 12; i++) {
        float angle = start + step * i;
        if (angle >= 360.0f) angle -= 360.0f;
        processPoint(angle, readU16(6 + 3 * i), now);
    }
}

void updateMotion(uint32_t now) {
    bool packetLost = now - lastPacket >= PACKET_TIMEOUT_MS;
    bool scanLost = (scanning && now - scanStarted >= SCAN_TIMEOUT_MS) ||
                    (motion != STOPPED && now - lastScan >= SCAN_TIMEOUT_MS);
    if (packetLost || scanLost) {
        setMotion(STOPPED, now, packetLost ? "NO_LIDAR" : "WAIT_SCAN");
        scanning = false;
        previousAngle = -1.0f;
        latest = {};
        backedUp = false;
        return;
    }

    uint32_t elapsed = now - motionStarted;
    if ((motion == TURNING && elapsed >= TURN_MS) ||
        (motion == REVERSING && elapsed >= REVERSE_MS)) {
        setMotion(STOPPED, now, "RESCAN");
    } else if (starting && elapsed >= START_PWM_MS) {
        starting = false;
        applyPwm(false);
    }
}

void setup() {
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 2; j++) {
            pinMode(MOTOR_PINS[i][j], OUTPUT);
            digitalWrite(MOTOR_PINS[i][j], LOW);
        }
    }
    Serial.begin(115200);
    Serial2.begin(230400, SERIAL_8N1, LIDAR_RX, LIDAR_TX);
    Serial.println("LidarAvoidance");
}

void loop() {
    uint32_t now = millis();
    updateMotion(now);
    if (readPacket()) processPacket(now);

    static uint32_t lastPrint = 0;
    if (now - lastPrint >= 500) {
        lastPrint = now;
        Serial.printf("%s | %s | F=%d L=%d R=%d B=%d mm\n",
                      MOTION_NAME[motion], status, knownDistance(FRONT),
                      knownDistance(LEFT_SIDE), knownDistance(RIGHT_SIDE), knownDistance(REAR));
    }
}
