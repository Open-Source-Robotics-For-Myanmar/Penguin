
#include <Arduino.h>
#include <math.h>

// ==========================================
// 1. PIN CONFIGURATION - ESP32-S3 N16R8
// ==========================================

// Motor 1 - BTS7960
#define M1_RPWM 4
#define M1_LPWM 5
#define M1_R_EN 6
#define M1_L_EN 7

// Motor 2 - BTS7960
#define M2_RPWM 42
#define M2_LPWM 41
#define M2_R_EN 1
#define M2_L_EN 2

// Encoder Motor 1
#define M1_ENC_A 10
#define M1_ENC_B 11

// Encoder Motor 2
#define M2_ENC_A 12
#define M2_ENC_B 13

// ==========================================
// 2. MOTOR CONFIGURATION
// ==========================================

// Initial assumption: 11 PPR, 90:1 gearbox
constexpr float ENCODER_PPR = 11.0f;
constexpr float GEAR_RATIO = 90.0f;
constexpr float ENCODER_CPR = ENCODER_PPR * GEAR_RATIO * 4.0f;

constexpr int PWM_MAX = 255;
constexpr int PWM_FREQ = 20000;

// ==========================================
// 3. PID CONFIGURATION
// ==========================================

float Kp = 1.0f;
float Ki = 0.2f;
float Kd = 0.0f;

constexpr float TARGET_RPM = 100.0f;
constexpr float MAX_RPM = 200.0f;
constexpr float MAX_ACCELERATION = 60.0f;

constexpr uint32_t CONTROL_INTERVAL = 20;
constexpr uint32_t PRINT_INTERVAL = 200;

// ==========================================
// 4. ENCODER VARIABLES
// ==========================================

volatile int32_t encoderM1 = 0;
volatile int32_t encoderM2 = 0;

volatile uint8_t stateM1 = 0;
volatile uint8_t stateM2 = 0;

portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;

const int8_t encoderTable[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};

// ==========================================
// 5. CONTROL VARIABLES
// ==========================================

float targetM1 = 0;
float targetM2 = 0;

float rampM1 = 0;
float rampM2 = 0;

float rpmM1 = 0;
float rpmM2 = 0;

float outputM1 = 0;
float outputM2 = 0;

float integralM1 = 0;
float integralM2 = 0;

float previousRPM1 = 0;
float previousRPM2 = 0;

int32_t previousCountM1 = 0;
int32_t previousCountM2 = 0;

uint32_t lastControl = 0;
uint32_t lastPrint = 0;

// ==========================================
// 6. ENCODER ISR
// ==========================================

void IRAM_ATTR encoderISR_M1() {
    uint8_t a = digitalRead(M1_ENC_A);
    uint8_t b = digitalRead(M1_ENC_B);

    uint8_t current = (a << 1) | b;

    portENTER_CRITICAL_ISR(&encoderMux);

    uint8_t index = (stateM1 << 2) | current;
    encoderM1 += encoderTable[index];
    stateM1 = current;

    portEXIT_CRITICAL_ISR(&encoderMux);
}

void IRAM_ATTR encoderISR_M2() {
    uint8_t a = digitalRead(M2_ENC_A);
    uint8_t b = digitalRead(M2_ENC_B);

    uint8_t current = (a << 1) | b;

    portENTER_CRITICAL_ISR(&encoderMux);

    uint8_t index = (stateM2 << 2) | current;
    encoderM2 += encoderTable[index];
    stateM2 = current;

    portEXIT_CRITICAL_ISR(&encoderMux);
}

// ==========================================
// 7. ENCODER READING
// ==========================================

void readEncoders(int32_t &m1, int32_t &m2) {
    portENTER_CRITICAL(&encoderMux);

    m1 = encoderM1;
    m2 = encoderM2;

    portEXIT_CRITICAL(&encoderMux);
}

// ==========================================
// 8. MOTOR INITIALIZATION
// ==========================================

void motorInit() {

    pinMode(M1_R_EN, OUTPUT);
    pinMode(M1_L_EN, OUTPUT);
    pinMode(M2_R_EN, OUTPUT);
    pinMode(M2_L_EN, OUTPUT);

    digitalWrite(M1_R_EN, LOW);
    digitalWrite(M1_L_EN, LOW);
    digitalWrite(M2_R_EN, LOW);
    digitalWrite(M2_L_EN, LOW);

    pinMode(M1_RPWM, OUTPUT);
    pinMode(M1_LPWM, OUTPUT);
    pinMode(M2_RPWM, OUTPUT);
    pinMode(M2_LPWM, OUTPUT);

    analogWriteFrequency(M1_RPWM, PWM_FREQ);
    analogWriteFrequency(M1_LPWM, PWM_FREQ);
    analogWriteFrequency(M2_RPWM, PWM_FREQ);
    analogWriteFrequency(M2_LPWM, PWM_FREQ);

    analogWriteResolution(M1_RPWM, 8);
    analogWriteResolution(M1_LPWM, 8);
    analogWriteResolution(M2_RPWM, 8);
    analogWriteResolution(M2_LPWM, 8);

    digitalWrite(M1_R_EN, HIGH);
    digitalWrite(M1_L_EN, HIGH);
    digitalWrite(M2_R_EN, HIGH);
    digitalWrite(M2_L_EN, HIGH);
}

// ==========================================
// 9. MOTOR CONTROL
// ==========================================

void setMotor(int rpwm, int lpwm, float command) {

    int pwm = constrain(
        (int)fabsf(command),
        0,
        PWM_MAX
    );

    if (command > 0) {
        analogWrite(lpwm, 0);
        analogWrite(rpwm, pwm);
    }
    else if (command < 0) {
        analogWrite(rpwm, 0);
        analogWrite(lpwm, pwm);
    }
    else {
        analogWrite(rpwm, 0);
        analogWrite(lpwm, 0);
    }
}

void applyMotorOutput() {
    setMotor(M1_RPWM, M1_LPWM, outputM1);
    setMotor(M2_RPWM, M2_LPWM, outputM2);
}

void stopMotors() {
    outputM1 = 0;
    outputM2 = 0;
    rampM1 = 0;
    rampM2 = 0;

    integralM1 = 0;
    integralM2 = 0;

    applyMotorOutput();
}

// ==========================================
// 10. ACCELERATION LIMITER
// ==========================================

float accelerationLimiter(float current, float target, float dt) {

    float maxChange = MAX_ACCELERATION * dt;

    float difference = constrain(
        target - current,
        -maxChange,
        maxChange
    );

    return current + difference;
}

// ==========================================
// 11. RPM CALCULATION
// ==========================================

float calculateRPM(
    int32_t current,
    int32_t previous,
    float dt
) {
    int32_t delta = current - previous;

    return ((float)delta / ENCODER_CPR) * 60.0f / dt;
}

// ==========================================
// 12. PID CONTROLLER
// ==========================================

float computePID(
    float setpoint,
    float measurement,
    float dt,
    float &integral,
    float &previousMeasurement
) {

    float error = setpoint - measurement;

    float derivative =
        (measurement - previousMeasurement) / dt;

    float candidateIntegral = integral + error * dt;

    float candidateOutput =
        Kp * error +
        Ki * candidateIntegral -
        Kd * derivative;

    if (
        (candidateOutput >= -PWM_MAX &&
         candidateOutput <= PWM_MAX) ||
        (candidateOutput > PWM_MAX && error < 0) ||
        (candidateOutput < -PWM_MAX && error > 0)
    ) {
        integral = candidateIntegral;
    }

    previousMeasurement = measurement;

    return constrain(
        Kp * error + Ki * integral - Kd * derivative,
        -255.0f,
        255.0f
    );
}

// ==========================================
// 13. CONTROL UPDATE
// ==========================================

void controlUpdate() {

    uint32_t now = millis();

    if (now - lastControl < CONTROL_INTERVAL)
        return;

    float dt = (now - lastControl) / 1000.0f;
    lastControl = now;

    int32_t count1, count2;
    readEncoders(count1, count2);

    rpmM1 = calculateRPM(count1, previousCountM1, dt);
    rpmM2 = calculateRPM(count2, previousCountM2, dt);

    previousCountM1 = count1;
    previousCountM2 = count2;

    rampM1 = accelerationLimiter(rampM1, targetM1, dt);
    rampM2 = accelerationLimiter(rampM2, targetM2, dt);

    if (fabsf(rampM1) < 0.01f) {
        outputM1 = 0;
        integralM1 = 0;
    } else {
        outputM1 = computePID(
            rampM1, rpmM1, dt,
            integralM1, previousRPM1
        );
    }

    if (fabsf(rampM2) < 0.01f) {
        outputM2 = 0;
        integralM2 = 0;
    } else {
        outputM2 = computePID(
            rampM2, rpmM2, dt,
            integralM2, previousRPM2
        );
    }

    applyMotorOutput();
}

// ==========================================
// 14. SERIAL COMMANDS
// ==========================================

void processCommand(char command) {

    switch (command) {

        case 'f':
        case 'F':
            targetM1 = TARGET_RPM;
            targetM2 = TARGET_RPM;
            Serial.println("FORWARD");
            break;

        case 'b':
        case 'B':
            targetM1 = -TARGET_RPM;
            targetM2 = -TARGET_RPM;
            Serial.println("BACKWARD");
            break;

        case 's':
        case 'S':
            targetM1 = 0;
            targetM2 = 0;
            Serial.println("STOP");
            break;

        case 'r':
        case 'R':
            targetM1 = TARGET_RPM;
            targetM2 = -TARGET_RPM;
            Serial.println("ROTATE RIGHT");
            break;

        case '0':
            portENTER_CRITICAL(&encoderMux);
            encoderM1 = 0;
            encoderM2 = 0;
            portEXIT_CRITICAL(&encoderMux);

            previousCountM1 = 0;
            previousCountM2 = 0;

            Serial.println("ENCODERS RESET");
            break;

        default:
            Serial.println("Unknown command: f/b/s/r/0");
            break;
    }
}

void serialUpdate() {

    while (Serial.available()) {
        char command = Serial.read();

        if (command != '\n' && command != '\r') {
            processCommand(command);
        }
    }
}

// ==========================================
// 15. TELEMETRY
// ==========================================

void printStatus() {

    int32_t count1, count2;
    readEncoders(count1, count2);

    Serial.printf(
        "M1 RPM: %7.2f | PWM: %6.1f | Count: %ld || "
        "M2 RPM: %7.2f | PWM: %6.1f | Count: %ld\n",
        rpmM1, outputM1, (long)count1,
        rpmM2, outputM2, (long)count2
    );
}

// ==========================================
// 16. SETUP
// ==========================================

void setup() {

    Serial.begin(115200);
    delay(2000);

    Serial.println();
    Serial.println("ESP32-S3 DUAL MOTOR CONTROLLER");

    // Encoder initialization
    pinMode(M1_ENC_A, INPUT_PULLUP);
    pinMode(M1_ENC_B, INPUT_PULLUP);

    pinMode(M2_ENC_A, INPUT_PULLUP);
    pinMode(M2_ENC_B, INPUT_PULLUP);

    stateM1 = (digitalRead(M1_ENC_A) << 1) |
              digitalRead(M1_ENC_B);

    stateM2 = (digitalRead(M2_ENC_A) << 1) |
              digitalRead(M2_ENC_B);

    attachInterrupt(M1_ENC_A, encoderISR_M1, CHANGE);
    attachInterrupt(M1_ENC_B, encoderISR_M1, CHANGE);

    attachInterrupt(M2_ENC_A, encoderISR_M2, CHANGE);
    attachInterrupt(M2_ENC_B, encoderISR_M2, CHANGE);

    motorInit();

    lastControl = millis();
    lastPrint = millis();

    Serial.println("Encoders initialized.");
    Serial.println("BTS7960 initialized.");
    Serial.println("Commands: F/B/S/R");
    Serial.println("System Ready!");
}

// ==========================================
// 17. MAIN LOOP
// ==========================================

void loop() {

    serialUpdate();

    controlUpdate();

    if (millis() - lastPrint >= PRINT_INTERVAL) {

        lastPrint = millis();

        printStatus();
    }
}
