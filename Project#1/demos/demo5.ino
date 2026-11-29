#include <Arduino.h>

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
    FR_IN1, FR_IN2, FL_IN1, FL_IN2,
    RR_IN1, RR_IN2, RL_IN1, RL_IN2
};
const bool reverseMotor[] = {false, false, false, false};  // FR, FL, RR, RL

// PWM은 0~255. 출발할 때만 잠깐 높이고 이후에는 각 동작의 PWM으로 내린다.
const int START_PWM = 200;
const int DRIVE_PWM = 160;
const int REVERSE_PWM = 150;
const int TURN_PWM = 175;
const uint32_t START_PWM_MS = 160;

const int STOP_MM = 350;
const int CLEAR_MM = 450;
const int TURN_GUARD_MM = 220;
const uint32_t REVERSE_MS = 400;
const uint32_t SHORT_TURN_MS = 350;
const uint32_t ESCAPE_TURN_MS = 800;
const int SHORT_TURN_LIMIT = 2;
const uint32_t RESET_TURNS_MS = 1000;
const uint32_t PACKET_TIMEOUT = 150;
const uint32_t SCAN_TIMEOUT = 400;

enum Direction { FRONT, LEFT, RIGHT, REAR, DIRECTION_COUNT };
const int centerAngle[] = {180, 90, 270, 0};
const int SECTOR_BIN_DEG = 5;
const int SECTOR_BINS = 70 / SECTOR_BIN_DEG;
const int MIN_MEASURED_BINS = 8;
const int MAX_EMPTY_BINS_IN_ROW = 2;

struct Sector {
    int closest = 0;
    int sum = 0;
    int count = 0;
    bool measured[SECTOR_BINS] = {false};
};

Sector currentScan[DIRECTION_COUNT];
Sector completedScan[DIRECTION_COUNT];
int currentClosest = 0;
int completedClosest = 0;
float previousAngle = -1.0f;
bool scanning = false;
uint32_t scanStartedMs = 0;
uint32_t lastScanMs = 0;
uint32_t lastPacketMs = 0;

enum Motion { STOP, FORWARD, TURN, REVERSE, WAIT_ESCAPE_TURN, ESCAPE_TURN };
const char *motionName[] = {"STOP", "FORWARD", "TURN", "REVERSE", "WAIT_TURN", "ESCAPE_TURN"};
Motion motion = STOP;
uint32_t motionStartedMs = 0;
bool turnLeft = false;
int turnCount = 0;
int appliedPwm = 0;

const int PACKET_SIZE = 47;
uint8_t packet[PACKET_SIZE];

void setMotion(Motion next, uint32_t now);

void setDrive(int leftPwm, int rightPwm) {
    for (int i = 0; i < 8; i++) {
        analogWrite(motorPins[i], 0);
    }

    for (int i = 0; i < 4; i++) {
        int pwm = (i % 2 == 0) ? rightPwm : leftPwm;
        if (reverseMotor[i]) pwm = -pwm;
        if (pwm > 0) analogWrite(motorPins[2 * i], pwm);
        if (pwm < 0) analogWrite(motorPins[2 * i + 1], -pwm);
    }
}

void applyPwm(int pwm) {
    if (motion == FORWARD) {
        setDrive(pwm, pwm);
    } else if (motion == REVERSE) {
        setDrive(-pwm, -pwm);
    } else if (motion == TURN || motion == ESCAPE_TURN) {
        int leftPwm = turnLeft ? -pwm : pwm;
        setDrive(leftPwm, -leftPwm);
    } else {
        setDrive(0, 0);
    }
}
