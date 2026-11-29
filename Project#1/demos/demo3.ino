#include <Arduino.h>

// ==================================================
// 1. Pin Configuration (Original)
// ==================================================

#define LIDAR_RX 16

#define FR_IN1 26
#define FR_IN2 25
#define FL_IN1 19
#define FL_IN2 27
#define RR_IN1 23
#define RR_IN2 12
#define RL_IN1 0
#define RL_IN2 15

const uint8_t motorPins[] = {
    FR_IN1, FR_IN2,
    FL_IN1, FL_IN2,
    RR_IN1, RR_IN2,
    RL_IN1, RL_IN2
};

const bool reverseMotor[] = {
    false, false, false, false
};

// ==================================================
// 2. Original Parameters
// ==================================================

const int MOTOR_PWM = 100;

const int FRONT_START = 145;
const int FRONT_END = 215;

const int STOP_MM = 350;
const int RESUME_MM = 450;

const int PACKET_SIZE = 47;

uint8_t packet[PACKET_SIZE];

bool moving = false;
float lastAngle = 0;
int frontMin = 0;

uint32_t lastPacketMs = 0;
uint32_t lastFrontMs = 0;

// ==================================================
// 3. Avoidance Parameters (NEW)
// ==================================================

const int REVERSE_PWM = 120;
const int TURN_PWM = 145;

const int SIDE_CLEAR_MM = 450;
const int REAR_STOP_MM = 350;
const int REAR_CLEAR_MM = 450;
const int TURN_GUARD_MM = 220;

const uint32_t REVERSE_MS = 400;
const uint32_t TURN_MS = 600;
const uint32_t WAIT_TURN_MS = 1000;

const int CONFIRM_SCANS = 2;
const int MAX_TURN_ATTEMPTS = 2;
const int MAX_ESCAPE_ATTEMPTS = 3;

const int MAX_DISTANCE = 12000;
const int UNKNOWN_DISTANCE = 12001;

const uint32_t PACKET_TIMEOUT = 150;
const uint32_t SCAN_TIMEOUT = 300;

// Change to false if LiDAR left/right angles are reversed.
const bool LEFT_IS_LOW_ANGLE = true;

// ==================================================
// 4. Motion State (NEW)
// ==================================================

enum Mode {
    NORMAL,
    REVERSING,
    WAIT_TURN,
    TURN_LEFT,
    TURN_RIGHT,
    HOLD
};

Mode mode = NORMAL;

uint32_t stateSince = 0;
uint32_t stoppedAt = 0;
uint32_t forwardSince = 0;

bool linkOK = false;
bool frontValid = false;
bool lastTurnLeft = false;

int blockedScans = 0;
int turnAttempts = 0;
int escapeAttempts = 0;

int lastFrontMin = -1;

const char* reason = "Waiting for LiDAR";

// ==================================================
// 5. Motor Control
// ==================================================

int motorCommand[4] = {0, 0, 0, 0};

void setDrive(int leftPWM, int rightPWM) {

    bool changed = false;

    for (int i = 0; i < 4; i++) {

        // FR, RR: Right motors
        // FL, RL: Left motors
        int pwm = (i % 2 == 0)
                  ? rightPWM : leftPWM;

        if (reverseMotor[i]) {
            pwm = -pwm;
        }

        int previous = motorCommand[i];

        if (previous == pwm) {
            continue;
        }

        uint8_t in1 = motorPins[2 * i];
        uint8_t in2 = motorPins[2 * i + 1];

        // Disable the previously used motor output.
        if (previous > 0) {
            analogWrite(in1, 0);
        }
        else if (previous < 0) {
            analogWrite(in2, 0);
        }

        // Apply PWM to the required direction.
        if (pwm > 0) {
            analogWrite(in1, pwm);
        }
        else if (pwm < 0) {
            analogWrite(in2, -pwm);
        }

        motorCommand[i] = pwm;
        changed = true;
    }

    if (changed) {
        Serial.printf(
            "MOTOR L:%d R:%d\n",
            leftPWM, rightPWM
        );
    }
}

// Original forward / stop interface.
void setMotors(bool forward) {

    if (moving == forward) return;

    if (forward) {

        setDrive(MOTOR_PWM, MOTOR_PWM);
        forwardSince = millis();
    }
    else {

        setDrive(0, 0);
        stoppedAt = millis();
    }

    moving = forward;

    Serial.println(moving ? "FORWARD" : "STOP");
}

// ==================================================
// 6. Motion State Control
// ==================================================

const char* modeName() {

    switch (mode) {
        case NORMAL:
            return moving ? "FORWARD" : "STOP";

        case REVERSING:
            return "REVERSE";

        case WAIT_TURN:
            return "WAIT_TURN";

        case TURN_LEFT:
            return "TURN_LEFT";

        case TURN_RIGHT:
            return "TURN_RIGHT";

        case HOLD:
            return "HOLD";
    }

    return "UNKNOWN";
}

void resetFront() {

    lastAngle = 0;
    frontMin = 0;
    lastFrontMin = -1;

    frontValid = false;
    blockedScans = 0;
}

void enterMode(Mode next, uint32_t now);

void enterMode(Mode next, uint32_t now) {

    // Stop before changing the motion state.
    setDrive(0, 0);

    moving = false;
    stoppedAt = now;

    mode = next;
    stateSince = now;

    if (next == NORMAL) {
        resetFront();
    }

    Serial.printf(
        "MODE: %s | %s\n",
        modeName(), reason
    );
}

// ==================================================
// 7. LiDAR Packet Processing (Original)
// ==================================================

uint16_t readUInt16(uint8_t low, uint8_t high) {

    return low | (uint16_t(high) << 8);
}

bool readPacket() {

    if (Serial2.available() < PACKET_SIZE) {
        return false;
    }

    if (Serial2.read() != 0x54 ||
        Serial2.peek() != 0x2C) {
        return false;
    }

    packet[0] = 0x54;

    for (int i = 1; i < PACKET_SIZE; i++) {
        packet[i] = uint8_t(Serial2.read());
    }

    uint8_t crc = 0;

    for (int i = 0; i < PACKET_SIZE - 1; i++) {

        crc ^= packet[i];

        for (int bit = 0; bit < 8; bit++) {

            crc = uint8_t(
                (crc & 0x80)
                ? (crc << 1) ^ 0x4D
                : crc << 1
            );
        }
    }

    return crc == packet[PACKET_SIZE - 1];
}

// ==================================================
// 8. Front Obstacle Detection
//    Original logic + obstacle confirmation
// ==================================================

void checkFront(float angle, int distance) {

    if (angle >= FRONT_START &&
        angle <= FRONT_END) {

        if (distance == 0 ||
            distance > MAX_DISTANCE) {
            return;
        }

        if (lastAngle == 0) {

            lastAngle = FRONT_START;
            frontMin = distance;
        }

        // Original 6-degree continuity check.
        if (angle < lastAngle ||
            angle - lastAngle > 6) {

            frontMin = 0;

            frontValid = false;
            blockedScans = 0;

            reason = "Front angle gap";

            setMotors(false);
        }
        else if (distance < frontMin) {

            frontMin = distance;
        }

        lastAngle = angle;

        // Original immediate stop condition.
        if (distance <= STOP_MM) {

            reason = "Front obstacle";

            setMotors(false);
        }
    }

    else if (lastAngle != 0) {

        if (angle > FRONT_END &&
            lastAngle >= FRONT_END - 6 &&
            frontMin > 0) {

            // Prevent confirmation using widely separated scans.
            if (millis() - lastFrontMs >= SCAN_TIMEOUT) {
                blockedScans = 0;
            }

            lastFrontMs = millis();

            frontValid = true;
            lastFrontMin = frontMin;

            // Original resume condition.
            if (frontMin > RESUME_MM) {

                blockedScans = 0;

                reason = "Front clear";

                setMotors(true);
            }

            // NEW: Confirm a persistent obstacle.
            else if (frontMin <= STOP_MM) {

                if (blockedScans < CONFIRM_SCANS) {
                    blockedScans++;
                }

                reason = "Confirming obstacle";

                setMotors(false);
            }

            // Original hysteresis range.
            else {

                blockedScans = 0;

                reason = "Hysteresis: keep state";
            }
        }

        else {

            frontValid = false;
            blockedScans = 0;

            reason = "Incomplete front scan";

            setMotors(false);
        }

        lastAngle = 0;
    }
}

// ==================================================
// 9. Surrounding Scan (NEW)
//    Used only for avoidance decisions.
// ==================================================

const int BIN_COUNT = 12;
const int BIN_WIDTH = 30;
const int MIN_BIN_POINTS = 2;

struct RingScan {

    int distance[BIN_COUNT];
    int count[BIN_COUNT];
    uint32_t stamp[BIN_COUNT];

    uint32_t startMs;
    uint32_t endMs;
};

RingScan currentScan;
RingScan latestScan;

bool collecting = false;
bool ringReady = false;
bool haveAngle = false;

float previousAngle = 0;

void clearRing(RingScan &scan, uint32_t now);

void clearRing(RingScan &scan, uint32_t now) {

    for (int i = 0; i < BIN_COUNT; i++) {

        scan.distance[i] = UNKNOWN_DISTANCE;
        scan.count[i] = 0;
        scan.stamp[i] = 0;
    }

    scan.startMs = now;
    scan.endMs = now;
}

void resetRing(uint32_t now) {

    clearRing(currentScan, now);
    clearRing(latestScan, now);

    collecting = false;
    ringReady = false;
    haveAngle = false;
}

bool validDistance(int distance) {

    return distance > 0 &&
           distance <= MAX_DISTANCE;
}

void updateRing(
    float angle,
    int distance,
    uint32_t now
) {

    // Detect the beginning of a new LiDAR revolution.
    bool newSweep =
        haveAngle &&
        previousAngle - angle > 180.0f;

    if (newSweep) {

        if (collecting) {

            currentScan.endMs = now;
            latestScan = currentScan;

            ringReady = true;
        }

        clearRing(currentScan, now);
        collecting = true;
    }

    // Reject a large unexpected backward angle jump.
    else if (haveAngle &&
             previousAngle - angle > 6.0f) {

        collecting = false;
        ringReady = false;
    }

    previousAngle = angle;
    haveAngle = true;

    if (!collecting ||
        !validDistance(distance)) {
        return;
    }

    int index = int(angle / BIN_WIDTH);

    if (index < 0 || index >= BIN_COUNT) {
        return;
    }

    currentScan.count[index]++;
    currentScan.stamp[index] = now;

    if (distance < currentScan.distance[index]) {

        currentScan.distance[index] = distance;
    }
}

// ==================================================
// 10. Surrounding Distance
// ==================================================

bool ringFresh(uint32_t now, bool afterStop) {

    if (!ringReady ||
        now - latestScan.endMs >= SCAN_TIMEOUT) {

        return false;
    }

    // Require a complete sweep started after stopping
    // only when beginning an avoidance maneuver.
    if (afterStop &&
        now - latestScan.startMs > now - stoppedAt) {

        return false;
    }

    return true;
}

int binDistance(int index, uint32_t now) {

    if (latestScan.count[index] < MIN_BIN_POINTS ||
        now - latestScan.stamp[index] >= SCAN_TIMEOUT) {

        return -1;
    }

    int distance = latestScan.distance[index];

    // Include closer measurements from the ongoing sweep.
    if (collecting &&
        currentScan.count[index] > 0 &&
        now - currentScan.stamp[index] < SCAN_TIMEOUT) {

        distance = min(
            distance,
            currentScan.distance[index]
        );
    }

    return distance;
}

int pairDistance(int a, int b, uint32_t now) {

    int d1 = binDistance(a, now);
    int d2 = binDistance(b, now);

    if (d1 < 0 || d2 < 0) {
        return -1;
    }

    return min(d1, d2);
}

int leftDistance(uint32_t now) {

    return LEFT_IS_LOW_ANGLE
        ? pairDistance(2, 3, now)
        : pairDistance(8, 9, now);
}

int rightDistance(uint32_t now) {

    return LEFT_IS_LOW_ANGLE
        ? pairDistance(8, 9, now)
        : pairDistance(2, 3, now);
}

int rearDistance(uint32_t now) {

    // Rear: 330~360 and 0~30 degrees.
    return pairDistance(11, 0, now);
}

int nearestDistance(uint32_t now) {

    int distance = UNKNOWN_DISTANCE;

    for (int i = 0; i < BIN_COUNT; i++) {

        if (latestScan.count[i] > 0 &&
            now - latestScan.stamp[i] < SCAN_TIMEOUT) {

            distance = min(
                distance,
                latestScan.distance[i]
            );
        }

        if (collecting &&
            currentScan.count[i] > 0 &&
            now - currentScan.stamp[i] < SCAN_TIMEOUT) {

            distance = min(
                distance,
                currentScan.distance[i]
            );
        }
    }

    return distance == UNKNOWN_DISTANCE
        ? -1 : distance;
}

bool canRotate(uint32_t now, bool afterStop) {

    if (!ringFresh(now, afterStop)) {
        return false;
    }

    for (int i = 0; i < BIN_COUNT; i++) {

        int distance = binDistance(i, now);

        if (distance < 0 ||
            distance <= TURN_GUARD_MM) {

            return false;
        }
    }

    int nearest = nearestDistance(now);

    return nearest > TURN_GUARD_MM;
}

// ==================================================
// 11. Reverse and Turn Control (NEW)
// ==================================================

void startReverse(uint32_t now) {

    int rear = rearDistance(now);

    if (!ringFresh(now, true) ||
        rear <= REAR_CLEAR_MM) {

        reason = "Rear blocked or unknown";
        return;
    }

    if (escapeAttempts >= MAX_ESCAPE_ATTEMPTS) {

        reason = "Escape attempt limit";

        enterMode(HOLD, now);
        return;
    }

    escapeAttempts++;

    reason = "Corner escape";

    enterMode(REVERSING, now);

    setDrive(-REVERSE_PWM, -REVERSE_PWM);
}

void startTurn(uint32_t now) {

    if (!canRotate(now, true)) {

        reason = "Rotation clearance insufficient";
        return;
    }

    int dL = leftDistance(now);
    int dR = rightDistance(now);

    if (dL < 0 || dR < 0) {

        reason = "Side data unavailable";
        return;
    }

    bool turnLeft;

    if (abs(dL - dR) < 100) {

        // Alternate when both sides are similar.
        turnLeft = !lastTurnLeft;
    }
    else {

        turnLeft = dL > dR;
    }

    lastTurnLeft = turnLeft;

    if (turnAttempts < 255) {
        turnAttempts++;
    }

    reason = "Turning toward wider space";

    if (turnLeft) {

        enterMode(TURN_LEFT, now);

        setDrive(-TURN_PWM, TURN_PWM);
    }
    else {

        enterMode(TURN_RIGHT, now);

        setDrive(TURN_PWM, -TURN_PWM);
    }
}

// ==================================================
// 12. Avoidance Decision (NEW)
// ==================================================

void updateMotion(uint32_t now) {

    switch (mode) {

        // ------------------------------------------
        // Normal driving: original front logic
        // ------------------------------------------

        case NORMAL: {

            if (moving) {

                if (now - lastFrontMs >= SCAN_TIMEOUT) {

                    reason = "Front scan timeout";

                    setMotors(false);
                    resetFront();
                }

                else if (now - forwardSince >= 1000) {

                    turnAttempts = 0;
                    escapeAttempts = 0;
                }

                // IMPORTANT:
                // Side and rear data cannot stop
                // normal forward motion.
                return;
            }

            // Avoidance starts only after confirmation.
            if (!frontValid ||
                now - lastFrontMs >= SCAN_TIMEOUT ||
                blockedScans < CONFIRM_SCANS) {

                return;
            }

            if (!ringFresh(now, true)) {

                reason = "Waiting for avoidance scan";
                return;
            }

            int dL = leftDistance(now);
            int dR = rightDistance(now);
            int nearest = nearestDistance(now);

            bool corner =
                dL >= 0 && dR >= 0 &&
                dL <= SIDE_CLEAR_MM &&
                dR <= SIDE_CLEAR_MM;

            bool repeatedTurn =
                turnAttempts >= MAX_TURN_ATTEMPTS;

            bool tooCloseToRotate =
                nearest >= 0 &&
                nearest <= TURN_GUARD_MM;

            // Corner escape.
            if (corner ||
                repeatedTurn ||
                tooCloseToRotate) {

                startReverse(now);
            }

            // Normal obstacle avoidance.
            else if (canRotate(now, true)) {

                startTurn(now);
            }

            else {

                reason = "Rotation scan incomplete";
            }

            break;
        }

        // ------------------------------------------
        // Reverse
        // ------------------------------------------

        case REVERSING: {

            if (!ringFresh(now, false) ||
                rearDistance(now) <= REAR_STOP_MM) {

                reason = "Rear obstacle or invalid data";

                enterMode(WAIT_TURN, now);
            }

            else if (now - stateSince >= REVERSE_MS) {

                reason = "Reverse complete";

                enterMode(WAIT_TURN, now);
            }

            break;
        }

        // ------------------------------------------
        // Obtain a new scan after reversing
        // ------------------------------------------

        case WAIT_TURN: {

            if (canRotate(now, true)) {

                startTurn(now);
                break;
            }

            if (now - stateSince >= WAIT_TURN_MS) {

                // Retry reversing only if a known
                // obstacle prevents rotation.
                int nearest = nearestDistance(now);

                if (ringFresh(now, true) &&
                    nearest >= 0 &&
                    nearest <= TURN_GUARD_MM &&
                    rearDistance(now) > REAR_CLEAR_MM) {

                    startReverse(now);
                }

                else {

                    reason = "No confirmed safe escape";

                    enterMode(HOLD, now);
                }
            }

            break;
        }

        // ------------------------------------------
        // Rotation
        // ------------------------------------------

        case TURN_LEFT:
        case TURN_RIGHT: {

            if (!canRotate(now, false)) {

                reason = "Rotation obstacle or invalid scan";

                enterMode(NORMAL, now);
            }

            else if (now - stateSince >= TURN_MS) {

                reason = "Rotation complete";

                enterMode(NORMAL, now);
            }

            break;
        }

        // ------------------------------------------
        // Safety hold: manual reset required
        // ------------------------------------------

        case HOLD:

            break;
    }
}

// ==================================================
// 13. Point Processing
// ==================================================

void processPoint(
    float angle,
    int distance,
    uint32_t now
) {

    // Collect surrounding data without affecting
    // the original forward-driving logic.
    updateRing(angle, distance, now);

    // Normal driving uses the original function.
    if (mode == NORMAL) {

        checkFront(angle, distance);
        return;
    }

    if (!validDistance(distance)) {
        return;
    }

    // Rear obstacle detection during reverse.
    if (mode == REVERSING) {

        bool inRear =
            angle >= 330 || angle < 30;

        if (inRear &&
            distance <= REAR_STOP_MM) {

            reason = "Immediate rear stop";

            enterMode(WAIT_TURN, now);
        }
    }

    // Obstacle detection during rotation.
    else if (mode == TURN_LEFT ||
             mode == TURN_RIGHT) {

        if (distance <= TURN_GUARD_MM) {

            reason = "Immediate rotation stop";

            enterMode(NORMAL, now);
        }
    }
}

// ==================================================
// 14. Serial Debugging
// ==================================================

void printDebug(uint32_t now) {

    static uint32_t lastDebugMs = 0;

    if (now - lastDebugMs < 500) {
        return;
    }

    lastDebugMs = now;

    bool fresh = ringFresh(now, false);

    int dF =
        frontValid &&
        now - lastFrontMs < SCAN_TIMEOUT
        ? lastFrontMin : -1;

    Serial.printf(
        "State:%s F:%d L:%d R:%d B:%d "
        "Near:%d Confirm:%d/%d "
        "Ring:%d Turns:%d Escapes:%d | %s\n",

        modeName(),
        dF,
        fresh ? leftDistance(now) : -1,
        fresh ? rightDistance(now) : -1,
        fresh ? rearDistance(now) : -1,
        fresh ? nearestDistance(now) : -1,
        blockedScans,
        CONFIRM_SCANS,
        int(fresh),
        turnAttempts,
        escapeAttempts,
        reason
    );
}

// ==================================================
// 15. Setup (Original)
// ==================================================

void setup() {

    for (int i = 0; i < 8; i++) {

        pinMode(motorPins[i], OUTPUT);
        digitalWrite(motorPins[i], LOW);
    }

    Serial.begin(115200);

    Serial2.begin(
        230400,
        SERIAL_8N1,
        LIDAR_RX,
        17
    );

    stoppedAt = millis();
    stateSince = stoppedAt;

    resetRing(stoppedAt);

    Serial.println("SYSTEM START");
    Serial.println("STOP");
}

// ==================================================
// 16. Main Loop
// ==================================================

void loop() {

    uint32_t now = millis();

    // Original packet timeout protection.
    if (linkOK &&
        now - lastPacketMs >= PACKET_TIMEOUT) {

        linkOK = false;

        reason = "LiDAR packet timeout";

        if (mode != HOLD) {
            enterMode(NORMAL, now);
        }

        resetFront();
        resetRing(now);
    }

    // Original front scan timeout protection.
    if (mode == NORMAL &&
        moving &&
        now - lastFrontMs >= SCAN_TIMEOUT) {

        reason = "Front scan timeout";

        setMotors(false);
        resetFront();
    }

    // Original LiDAR packet decoding.
    if (readPacket()) {

        float start =
            readUInt16(packet[4], packet[5]) / 100.0f;

        float end =
            readUInt16(packet[42], packet[43]) / 100.0f;

        if (start < 360 && end < 360) {

            if (end < start) {
                end += 360;
            }

            if (end > start &&
                end - start <= 30) {

                lastPacketMs = millis();
                linkOK = true;

                float step = (end - start) / 11.0f;

                for (int i = 0; i < 12; i++) {

                    int index = 6 + 3 * i;

                    int distance = readUInt16(
                        packet[index],
                        packet[index + 1]
                    );

                    float angle = start + step * i;

                    if (angle >= 360) {
                        angle -= 360;
                    }

                    processPoint(
                        angle,
                        distance,
                        millis()
                    );
                }
            }
        }
    }

    // Non-blocking obstacle avoidance.
    now = millis();

    if (linkOK) {

        updateMotion(now);
    }

    printDebug(now);
}
