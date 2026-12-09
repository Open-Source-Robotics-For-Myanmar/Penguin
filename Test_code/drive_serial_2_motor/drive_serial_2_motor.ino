
#include <Arduino.h>

// ==================================================
// ESP32 DEVKIT V1
// TWO BTS7960 + TWO JGB37-520 MOTORS
// Serial Control + Encoder Feedback
// ESP32 Arduino Core 3.x
// ==================================================

// ---------------- MOTOR 1 PINS ----------------

#define M1_RPWM 25
#define M1_LPWM 26
#define M1_REN  27
#define M1_LEN  14

#define M1_ENC_A 32
#define M1_ENC_B 33

// ---------------- MOTOR 2 PINS ----------------

#define M2_RPWM 18
#define M2_LPWM 19
#define M2_REN  23
#define M2_LEN  5

#define M2_ENC_A 4
#define M2_ENC_B 13

// ---------------- PWM CONFIGURATION ----------------

#define PWM_FREQ 20000
#define PWM_RESOLUTION 8
#define PWM_MAX 255

int defaultSpeed = 80;

// ---------------- MOTOR STATE ----------------

enum MotorDirection {
  STOPPED,
  FORWARD,
  BACKWARD
};

MotorDirection m1Direction = STOPPED;
MotorDirection m2Direction = STOPPED;

int m1PWM = 0;
int m2PWM = 0;

// ---------------- ENCODER VARIABLES ----------------

volatile long m1EncoderCount = 0;
volatile long m2EncoderCount = 0;

volatile uint8_t m1PreviousState = 0;
volatile uint8_t m2PreviousState = 0;

const int8_t encoderTable[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

// ---------------- MOTOR 1 ENCODER ISR ----------------

void IRAM_ATTR m1EncoderISR() {

  uint8_t a = digitalRead(M1_ENC_A);
  uint8_t b = digitalRead(M1_ENC_B);

  uint8_t currentState = (a << 1) | b;

  uint8_t transition =
    (m1PreviousState << 2) | currentState;

  m1EncoderCount += encoderTable[transition];

  m1PreviousState = currentState;
}

// ---------------- MOTOR 2 ENCODER ISR ----------------

void IRAM_ATTR m2EncoderISR() {

  uint8_t a = digitalRead(M2_ENC_A);
  uint8_t b = digitalRead(M2_ENC_B);

  uint8_t currentState = (a << 1) | b;

  uint8_t transition =
    (m2PreviousState << 2) | currentState;

  m2EncoderCount += encoderTable[transition];

  m2PreviousState = currentState;
}

// ---------------- ENCODER READING ----------------

long getEncoderCount(int motor) {

  noInterrupts();

  long count = (motor == 1)
    ? m1EncoderCount
    : m2EncoderCount;

  interrupts();

  return count;
}

// ---------------- MOTOR STOP ----------------

void stopMotor(int motor) {

  if (motor == 1) {

    ledcWrite(M1_RPWM, 0);
    ledcWrite(M1_LPWM, 0);

    m1PWM = 0;
    m1Direction = STOPPED;
  }

  else {

    ledcWrite(M2_RPWM, 0);
    ledcWrite(M2_LPWM, 0);

    m2PWM = 0;
    m2Direction = STOPPED;
  }

  Serial.printf("Motor %d STOPPED\n", motor);
}

void stopAllMotors() {

  stopMotor(1);
  stopMotor(2);
}

// ---------------- MOTOR DRIVE ----------------

void driveMotor(int motor, MotorDirection direction, int speed) {

  speed = constrain(speed, 0, PWM_MAX);

  if (motor == 1) {

    ledcWrite(M1_RPWM, 0);
    ledcWrite(M1_LPWM, 0);
    delay(100);

    if (direction == FORWARD) {
      ledcWrite(M1_RPWM, speed);
    }

    else if (direction == BACKWARD) {
      ledcWrite(M1_LPWM, speed);
    }

    m1PWM = speed;
    m1Direction = speed == 0 ? STOPPED : direction;
  }

  else {

    ledcWrite(M2_RPWM, 0);
    ledcWrite(M2_LPWM, 0);
    delay(100);

    if (direction == FORWARD) {
      ledcWrite(M2_RPWM, speed);
    }

    else if (direction == BACKWARD) {
      ledcWrite(M2_LPWM, speed);
    }

    m2PWM = speed;
    m2Direction = speed == 0 ? STOPPED : direction;
  }

  Serial.printf(
    "Motor %d | Direction: %s | PWM: %d\n",
    motor,
    direction == FORWARD ? "FORWARD" :
    direction == BACKWARD ? "BACKWARD" : "STOPPED",
    speed
  );
}

// ---------------- STATUS ----------------

const char* directionName(MotorDirection direction) {

  switch (direction) {

    case FORWARD:
      return "FORWARD";

    case BACKWARD:
      return "BACKWARD";

    default:
      return "STOPPED";
  }
}

// ---------------- HELP ----------------

void printHelp() {

  Serial.println();
  Serial.println("======= DUAL MOTOR CONTROLLER =======");

  Serial.println("F 100      : Both motors forward");
  Serial.println("B 100      : Both motors backward");
  Serial.println("S          : Stop both motors");

  Serial.println("M1 F 100   : Motor 1 forward");
  Serial.println("M1 B 100   : Motor 1 backward");
  Serial.println("M1 S       : Stop Motor 1");

  Serial.println("M2 F 100   : Motor 2 forward");
  Serial.println("M2 B 100   : Motor 2 backward");
  Serial.println("M2 S       : Stop Motor 2");

  Serial.println("V 120      : Set default PWM");
  Serial.println("R          : Reset encoders");
  Serial.println("?          : Help");

  Serial.println("PWM RANGE: 0 - 255");
  Serial.println("=====================================");
  Serial.println();
}

// ---------------- COMMAND PROCESSOR ----------------

void processCommand(String command) {

  command.trim();
  command.toUpperCase();

  if (command.length() == 0) return;

  int speed = defaultSpeed;

  // Individual motor commands
  if (command.startsWith("M1 ") ||
      command.startsWith("M2 ")) {

    int motor = command.charAt(1) - '0';

    String action = command.substring(3);
    action.trim();

    if (action == "S") {
      stopMotor(motor);
      return;
    }

    int spaceIndex = action.indexOf(' ');

    String direction = action;

    if (spaceIndex >= 0) {

      direction = action.substring(0, spaceIndex);

      String value = action.substring(spaceIndex + 1);
      value.trim();

      speed = constrain(value.toInt(), 0, PWM_MAX);
    }

    if (direction == "F") {
      driveMotor(motor, FORWARD, speed);
    }

    else if (direction == "B") {
      driveMotor(motor, BACKWARD, speed);
    }

    else {
      Serial.println("Invalid motor command!");
    }

    return;
  }

  // Global commands
  char cmd = command.charAt(0);

  String argument = command.substring(1);
  argument.trim();

  if (argument.length() > 0) {
    speed = constrain(argument.toInt(), 0, PWM_MAX);
  }

  switch (cmd) {

    case 'F':
      driveMotor(1, FORWARD, speed);
      driveMotor(2, FORWARD, speed);
      break;

    case 'B':
      driveMotor(1, BACKWARD, speed);
      driveMotor(2, BACKWARD, speed);
      break;

    case 'S':
      stopAllMotors();
      break;

    case 'V':

      if (argument.length() > 0) {
        defaultSpeed = speed;
      }

      Serial.printf("Default PWM: %d\n", defaultSpeed);
      break;

    case 'R':

      noInterrupts();
      m1EncoderCount = 0;
      m2EncoderCount = 0;
      interrupts();

      Serial.println("Both encoders reset");
      break;

    case '?':
    case 'H':
      printHelp();
      break;

    default:
      Serial.println("Unknown command. Type ? for help.");
      break;
  }
}

// ---------------- SETUP ----------------

void setup() {

  Serial.begin(115200);

  // Motor 1 driver pins
  pinMode(M1_REN, OUTPUT);
  pinMode(M1_LEN, OUTPUT);

  // Motor 2 driver pins
  pinMode(M2_REN, OUTPUT);
  pinMode(M2_LEN, OUTPUT);

  // Disable drivers during initialization
  digitalWrite(M1_REN, LOW);
  digitalWrite(M1_LEN, LOW);

  digitalWrite(M2_REN, LOW);
  digitalWrite(M2_LEN, LOW);

  // Encoder inputs
  pinMode(M1_ENC_A, INPUT_PULLUP);
  pinMode(M1_ENC_B, INPUT_PULLUP);

  pinMode(M2_ENC_A, INPUT_PULLUP);
  pinMode(M2_ENC_B, INPUT_PULLUP);

  // Initialize PWM - ESP32 Core 3.x
  if (!ledcAttach(M1_RPWM, PWM_FREQ, PWM_RESOLUTION) ||
      !ledcAttach(M1_LPWM, PWM_FREQ, PWM_RESOLUTION) ||
      !ledcAttach(M2_RPWM, PWM_FREQ, PWM_RESOLUTION) ||
      !ledcAttach(M2_LPWM, PWM_FREQ, PWM_RESOLUTION)) {

    Serial.println("PWM initialization failed!");

    while (true) {
      delay(1000);
    }
  }

  // All PWM initially zero
  ledcWrite(M1_RPWM, 0);
  ledcWrite(M1_LPWM, 0);

  ledcWrite(M2_RPWM, 0);
  ledcWrite(M2_LPWM, 0);

  // Initial encoder states
  m1PreviousState =
    (digitalRead(M1_ENC_A) << 1) |
     digitalRead(M1_ENC_B);

  m2PreviousState =
    (digitalRead(M2_ENC_A) << 1) |
     digitalRead(M2_ENC_B);

  // Encoder interrupts
  attachInterrupt(
    digitalPinToInterrupt(M1_ENC_A),
    m1EncoderISR,
    CHANGE
  );

  attachInterrupt(
    digitalPinToInterrupt(M1_ENC_B),
    m1EncoderISR,
    CHANGE
  );

  attachInterrupt(
    digitalPinToInterrupt(M2_ENC_A),
    m2EncoderISR,
    CHANGE
  );

  attachInterrupt(
    digitalPinToInterrupt(M2_ENC_B),
    m2EncoderISR,
    CHANGE
  );

  // Enable drivers
  digitalWrite(M1_REN, HIGH);
  digitalWrite(M1_LEN, HIGH);

  digitalWrite(M2_REN, HIGH);
  digitalWrite(M2_LEN, HIGH);

  Serial.println();
  Serial.println("DUAL MOTOR CONTROLLER READY!");

  printHelp();
}

// ---------------- MAIN LOOP ----------------

void loop() {

  if (Serial.available()) {

    String command = Serial.readStringUntil('\n');

    processCommand(command);
  }

  // Status every 500 ms
  static unsigned long previousPrint = 0;

  if (millis() - previousPrint >= 500) {

    previousPrint = millis();

    Serial.printf(
      "M1: %s | PWM: %d | Encoder: %ld || "
      "M2: %s | PWM: %d | Encoder: %ld\n",

      directionName(m1Direction),
      m1PWM,
      getEncoderCount(1),

      directionName(m2Direction),
      m2PWM,
      getEncoderCount(2)
    );
  }
}
