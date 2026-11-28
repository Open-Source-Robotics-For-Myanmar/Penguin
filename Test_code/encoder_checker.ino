// Standalone encoder counter checker for ESP32-WROOM DevKit V1.
// Counts only encoder A CHANGE events using the same convention as the main driver.

const int ENC1_A = 18;
const int ENC1_B = 19;
const int ENC2_A = 25;
const int ENC2_B = 26;

volatile long encoder1Count = 0;
volatile long encoder2Count = 0;
portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;

void IRAM_ATTR readEncoder1A() {
  const int a = digitalRead(ENC1_A);
  const int b = digitalRead(ENC1_B);
  portENTER_CRITICAL_ISR(&encoderMux);
  encoder1Count += (a == b) ? 1 : -1;
  portEXIT_CRITICAL_ISR(&encoderMux);
}

void IRAM_ATTR readEncoder2A() {
  const int a = digitalRead(ENC2_A);
  const int b = digitalRead(ENC2_B);
  portENTER_CRITICAL_ISR(&encoderMux);
  encoder2Count += (a == b) ? 1 : -1;
  portEXIT_CRITICAL_ISR(&encoderMux);
}

long readEncoder1Count() {
  portENTER_CRITICAL(&encoderMux);
  const long count = encoder1Count;
  portEXIT_CRITICAL(&encoderMux);
  return count;
}

long readEncoder2Count() {
  portENTER_CRITICAL(&encoderMux);
  const long count = encoder2Count;
  portEXIT_CRITICAL(&encoderMux);
  return count;
}

void resetCounts() {
  portENTER_CRITICAL(&encoderMux);
  encoder1Count = 0;
  encoder2Count = 0;
  portEXIT_CRITICAL(&encoderMux);
}

void setup() {
  Serial.begin(115200);

  pinMode(ENC1_A, INPUT_PULLUP);
  pinMode(ENC1_B, INPUT_PULLUP);
  pinMode(ENC2_A, INPUT_PULLUP);
  pinMode(ENC2_B, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(ENC1_A), readEncoder1A, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC2_A), readEncoder2A, CHANGE);

  Serial.println("Encoder count checker");
  Serial.println("Rotate encoder shafts or manually move the wheels.");
  Serial.println("Send 'r' over Serial to reset both counts.");
}

void loop() {
  static unsigned long lastPrintMs = 0;
  const unsigned long now = millis();

  if (Serial.available() > 0) {
    const char command = Serial.read();
    if (command == 'r' || command == 'R') {
      resetCounts();
      Serial.println("Counts reset");
    }
  }

  if (now - lastPrintMs >= 250) {
    lastPrintMs = now;
    const long leftCount = readEncoder1Count();
    const long rightCount = readEncoder2Count();

    Serial.printf("ENC1 (A18/B19): %ld  |  ENC2 (A25/B26): %ld  |  raw B: %d, %d\n",
                  leftCount, rightCount,
                  digitalRead(ENC1_B), digitalRead(ENC2_B));
  }
}
