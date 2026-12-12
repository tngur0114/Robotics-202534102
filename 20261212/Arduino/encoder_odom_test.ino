#define RL_ENC_A 18
#define RL_ENC_B 13


constexpr int PULSE_PER_REV = 2083;
constexpr int COUNT_PER_REV = PULSE_PER_REV * 4;

volatile long count = 0;
volatile uint8_t previousState = 0;

const int8_t transitionTable[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};


void IRAM_ATTR encoderISR() {
  uint8_t currentState = (digitalRead(RL_ENC_A) << 1) | digitalRead(RL_ENC_B);
  uint8_t transition = (previousState << 2) | currentState;

  count += transitionTable[transition];
  previousState = currentState;
}


void setup() {
  Serial.begin(115200);

  pinMode(RL_ENC_A, INPUT);
  pinMode(RL_ENC_B, INPUT);

  previousState = (digitalRead(RL_ENC_A) << 1) | digitalRead(RL_ENC_B);

  attachInterrupt(digitalPinToInterrupt(RL_ENC_A), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RL_ENC_B), encoderISR, CHANGE);
}


void loop() {
  long currentCount;

  noInterrupts();
  currentCount = count;
  interrupts();

  float deg = currentCount * 360.0f / COUNT_PER_REV;

  Serial.print("Count: ");
  Serial.print(currentCount);
  Serial.print(", Degree: ");
  Serial.print(deg);
  Serial.println("°");

  delay(100);
}