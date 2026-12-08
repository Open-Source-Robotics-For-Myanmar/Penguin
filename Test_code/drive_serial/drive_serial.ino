
#include <Arduino.h>

// ==================================================
// ESP32 DEVKIT V1 + BTS7960 + JGB37-520
// Serial Motor Control with Encoder Feedback
// ==================================================

// ---------- BTS7960 PINS ----------
#define RPWM_PIN 25
#define LPWM_PIN 26
#define R_EN_PIN 27
#define L_EN_PIN 14

// ---------- ENCODER PINS ----------
#define ENCODER_A_PIN 32
#define ENCODER_B_PIN 33

// ---------- PWM CONFIGURATION ----------
#define PWM_FREQ 20000
#define PWM_RESOLUTION 8
#define PWM_MAX 255

// ---------- MOTOR SETTINGS ----------
int defaultSpeed = 80;
int currentPWM = 0;

enum MotorDirection {
  STOPPED,
  FORWARD,
  BACKWARD
};

MotorDirection motorDirection = STOPPED;

// ---------- ENCODER ----------
volatile long encoderCount = 0;
volatile uint8_t previousEncoderState = 0;

const int8_t encoderTable[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

void IRAM_ATTR encoderISR() {

  uint8_t a = digitalRead(ENCODER_A_PIN);
  uint8_t b = digitalRead(ENCODER_B_PIN);

  uint8_t currentState = (a << 1) | b;

  uint8_t transition =
    (previousEncoderState << 2) | currentState;

  encoderCount += encoderTable[transition];

  previousEncoderState = currentState;
}

long getEncoderCount() {

  noInterrupts();
  long count = encoderCount;
  interrupts();

  return count;
}

// ---------- MOTOR CONTROL ----------

void enableDriver() {
  digitalWrite(R_EN_PIN, HIGH);
  digitalWrite(L_EN_PIN, HIGH);
}

void stopMotor() {

  ledcWrite(RPWM_PIN, 0);
  ledcWrite(LPWM_PIN, 0);

  currentPWM = 0;
  motorDirection = STOPPED;

  Serial.println("Motor STOPPED");
}

void driveForward(int speed) {

  speed = constrain(speed, 0, PWM_MAX);

  // Stop before changing direction
  ledcWrite(RPWM_PIN, 0);
  ledcWrite(LPWM_PIN, 0);
  delay(100);

  ledcWrite(RPWM_PIN, speed);

  currentPWM = speed;
  motorDirection = (speed == 0) ? STOPPED : FORWARD;

  Serial.printf("FORWARD | PWM: %d\n", speed);
}

void driveBackward(int speed) {

  speed = constrain(speed, 0, PWM_MAX);

  // Stop before changing direction
  ledcWrite(RPWM_PIN, 0);
  ledcWrite(LPWM_PIN, 0);
  delay(100);

  ledcWrite(LPWM_PIN, speed);

  currentPWM = speed;
  motorDirection = (speed == 0) ? STOPPED : BACKWARD;

  Serial.printf("BACKWARD | PWM: %d\n", speed);
}

// ---------- SERIAL COMMANDS ----------

void printHelp() {

  Serial.println();
  Serial.println("===== MOTOR CONTROL =====");
  Serial.println("F       : Forward");
  Serial.println("B       : Backward");
  Serial.println("S       : Stop");
  Serial.println("F 100   : Forward PWM 100");
  Serial.println("B 100   : Backward PWM 100");
  Serial.println("V 150   : Set default PWM");
  Serial.println("R       : Reset encoder count");
  Serial.println("?       : Help");
  Serial.println("=========================");
  Serial.println();
}

void processCommand(String command) {

  command.trim();

  if (command.length() == 0) return;

  char cmd = toupper(command.charAt(0));

  String argument = command.substring(1);
  argument.trim();

  int speed = defaultSpeed;

  if (argument.length() > 0) {
    speed = constrain(argument.toInt(), 0, PWM_MAX);
  }

  switch (cmd) {

    case 'F':
      driveForward(speed);
      break;

    case 'B':
      driveBackward(speed);
      break;

    case 'S':
      stopMotor();
      break;

    case 'V':
      if (argument.length() > 0) {
        defaultSpeed = speed;
      }

      Serial.printf("Default PWM: %d\n", defaultSpeed);
      break;

    case 'R':
      noInterrupts();
      encoderCount = 0;
      interrupts();

      Serial.println("Encoder count reset");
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

// ---------- SETUP ----------

void setup() {

  Serial.begin(115200);

  pinMode(R_EN_PIN, OUTPUT);
  pinMode(L_EN_PIN, OUTPUT);

  pinMode(ENCODER_A_PIN, INPUT_PULLUP);
  pinMode(ENCODER_B_PIN, INPUT_PULLUP);

  // Keep driver disabled during initialization
  digitalWrite(R_EN_PIN, LOW);
  digitalWrite(L_EN_PIN, LOW);

  // ESP32 Arduino Core 3.x PWM API
  if (!ledcAttach(RPWM_PIN, PWM_FREQ, PWM_RESOLUTION)) {
    Serial.println("RPWM initialization failed!");
    while (true) delay(1000);
  }

  if (!ledcAttach(LPWM_PIN, PWM_FREQ, PWM_RESOLUTION)) {
    Serial.println("LPWM initialization failed!");
    while (true) delay(1000);
  }

  ledcWrite(RPWM_PIN, 0);
  ledcWrite(LPWM_PIN, 0);

  previousEncoderState =
    (digitalRead(ENCODER_A_PIN) << 1) |
     digitalRead(ENCODER_B_PIN);

  attachInterrupt(
    digitalPinToInterrupt(ENCODER_A_PIN),
    encoderISR,
    CHANGE
  );

  attachInterrupt(
    digitalPinToInterrupt(ENCODER_B_PIN),
    encoderISR,
    CHANGE
  );

  enableDriver();

  Serial.println();
  Serial.println("ESP32 BTS7960 MOTOR CONTROLLER READY!");

  printHelp();
}

// ---------- MAIN LOOP ----------

void loop() {

  if (Serial.available()) {

    String command = Serial.readStringUntil('\n');

    processCommand(command);
  }

  // Encoder and motor status
  static unsigned long previousPrint = 0;

  if (millis() - previousPrint >= 500) {

    previousPrint = millis();

    const char* direction = "STOPPED";

    if (motorDirection == FORWARD) {
      direction = "FORWARD";
    }
    else if (motorDirection == BACKWARD) {
      direction = "BACKWARD";
    }

    Serial.printf(
      "Direction: %s | PWM: %d | Encoder: %ld\n",
      direction,
      currentPWM,
      getEncoderCount()
    );
  }
}
