
/*
 * =========================================================
 * JGB37-520 MOTOR CONTROLLER
 * =========================================================
 *
 * Controller : ESP32 DevKit V1
 * Motor      : JGB37-520, 12V, 1:90
 * Driver     : BTS7960 / IBT-2
 * Encoder    : Quadrature A/B
 *
 * Arduino-ESP32 Core 3.x
 *
 * FEATURES:
 * 1. Forward / Reverse
 * 2. BTS7960 PWM control
 * 3. Quadrature encoder x4
 * 4. RPM measurement
 * 5. PID velocity control
 * 6. Acceleration limiting
 * 7. Serial command interface
 *
 * =========================================================
 */

#include <Arduino.h>

// =========================================================
// 1. PIN CONFIGURATION
// =========================================================

// BTS7960
#define RPWM 25
#define LPWM 26
#define R_EN 27
#define L_EN 14

// Encoder
#define ENC_A 32
#define ENC_B 33

// =========================================================
// 2. MOTOR CONFIGURATION
// =========================================================

// Initial assumption: 11 encoder pulses per motor revolution
constexpr float ENCODER_PPR = 11.0f;
constexpr float GEAR_RATIO = 90.0f;

// Quadrature x4 decoding
constexpr float ENCODER_CPR =
    ENCODER_PPR * GEAR_RATIO * 4.0f;

// Change to -1 if direction is inverted
constexpr int ENCODER_SIGN = 1;
constexpr int MOTOR_SIGN = 1;

// =========================================================
// 3. PWM CONFIGURATION
// =========================================================

constexpr uint32_t PWM_FREQ = 20000;
constexpr uint8_t PWM_RESOLUTION = 8;
constexpr int PWM_MAX = 255;

// =========================================================
// 4. CONTROL CONFIGURATION
// =========================================================

constexpr uint32_t CONTROL_INTERVAL_MS = 20;

// Maximum acceleration in RPM/second
constexpr float MAX_ACCELERATION = 60.0f;

// Initial PID gains
// These values require experimental tuning.
float Kp = 1.0f;
float Ki = 0.2f;
float Kd = 0.0f;

// Maximum commanded RPM
constexpr float MAX_TARGET_RPM = 200.0f;

// =========================================================
// 5. ENCODER VARIABLES
// =========================================================

volatile int32_t encoderCount = 0;
volatile uint8_t previousEncoderState = 0;

// ESP32 critical-section lock
portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;

// Quadrature transition lookup table
const int8_t encoderTable[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};

// =========================================================
// 6. CONTROL VARIABLES
// =========================================================

float targetRPM = 0.0f;
float rampedRPM = 0.0f;
float measuredRPM = 0.0f;
float motorOutput = 0.0f;

int32_t previousCount = 0;

uint32_t previousControlTime = 0;
uint32_t previousPrintTime = 0;

// PID internal variables
float integral = 0.0f;
float previousMeasurement = 0.0f;

// =========================================================
// 7. ENCODER INTERRUPT
// =========================================================

void IRAM_ATTR encoderISR() {

    uint8_t a = digitalRead(ENC_A);
    uint8_t b = digitalRead(ENC_B);

    uint8_t currentState = (a << 1) | b;

    portENTER_CRITICAL_ISR(&encoderMux);

    uint8_t index =
        (previousEncoderState << 2) | currentState;

    int8_t movement = encoderTable[index];

    encoderCount += movement * ENCODER_SIGN;

    previousEncoderState = currentState;

    portEXIT_CRITICAL_ISR(&encoderMux);
}

// Read encoder count safely
int32_t getEncoderCount() {

    portENTER_CRITICAL(&encoderMux);

    int32_t count = encoderCount;

    portEXIT_CRITICAL(&encoderMux);

    return count;
}

// =========================================================
// 8. MOTOR DRIVER
// =========================================================

void motorInit() {

    pinMode(R_EN, OUTPUT);
    pinMode(L_EN, OUTPUT);

    // Disable driver during initialization
    digitalWrite(R_EN, LOW);
    digitalWrite(L_EN, LOW);

    // Attach ESP32 PWM channels
    bool pwm1 = ledcAttach(
        RPWM,
        PWM_FREQ,
        PWM_RESOLUTION
    );

    bool pwm2 = ledcAttach(
        LPWM,
        PWM_FREQ,
        PWM_RESOLUTION
    );

    if (!pwm1 || !pwm2) {
        Serial.println("ERROR: PWM initialization failed!");
        while (true) {
            delay(1000);
        }
    }

    ledcWrite(RPWM, 0);
    ledcWrite(LPWM, 0);

    // Enable motor driver
    digitalWrite(R_EN, HIGH);
    digitalWrite(L_EN, HIGH);

    Serial.println("BTS7960 initialized.");
}

// Stop motor PWM
void motorStop() {

    ledcWrite(RPWM, 0);
    ledcWrite(LPWM, 0);
}

// Set signed PWM command
void motorSetPWM(float command) {

    command *= MOTOR_SIGN;

    int pwm = constrain(
        (int)fabsf(command),
        0,
        PWM_MAX
    );

    if (command > 0.0f) {

        ledcWrite(LPWM, 0);
        ledcWrite(RPWM, pwm);

    } else if (command < 0.0f) {

        ledcWrite(RPWM, 0);
        ledcWrite(LPWM, pwm);

    } else {

        motorStop();
    }
}

// =========================================================
// 9. PID CONTROLLER
// =========================================================

float computePID(
    float setpoint,
    float measurement,
    float dt
) {

    float error = setpoint - measurement;

    // Derivative on measurement
    float derivative =
        (measurement - previousMeasurement) / dt;

    float candidateIntegral =
        integral + error * dt;

    float candidateOutput =
        Kp * error +
        Ki * candidateIntegral -
        Kd * derivative;

    // Conditional integration anti-windup
    if (
        (candidateOutput >= -PWM_MAX &&
         candidateOutput <= PWM_MAX) ||
        (candidateOutput > PWM_MAX && error < 0) ||
        (candidateOutput < -PWM_MAX && error > 0)
    ) {
        integral = candidateIntegral;
    }

    float output =
        Kp * error +
        Ki * integral -
        Kd * derivative;

    previousMeasurement = measurement;

    return constrain(
        output,
        -255.0f,
        255.0f
    );
}

void resetPID() {

    integral = 0.0f;
    previousMeasurement = 0.0f;
}

// =========================================================
// 10. RPM CALCULATION
// =========================================================

float calculateRPM(
    int32_t currentCount,
    int32_t oldCount,
    float dt
) {

    int32_t delta =
        currentCount - oldCount;

    float revolutions =
        (float)delta / ENCODER_CPR;

    return revolutions * 60.0f / dt;
}

// =========================================================
// 11. ACCELERATION LIMITER
// =========================================================

float accelerationLimiter(
    float current,
    float target,
    float dt
) {

    float maxChange =
        MAX_ACCELERATION * dt;

    float difference =
        target - current;

    difference = constrain(
        difference,
        -maxChange,
        maxChange
    );

    return current + difference;
}

// =========================================================
// 12. CONTROL UPDATE
// =========================================================

void controlUpdate() {

    uint32_t now = millis();

    if (
        now - previousControlTime <
        CONTROL_INTERVAL_MS
    ) {
        return;
    }

    float dt =
        (now - previousControlTime) / 1000.0f;

    previousControlTime = now;

    // Read encoder
    int32_t currentCount = getEncoderCount();

    // Calculate actual RPM
    measuredRPM = calculateRPM(
        currentCount,
        previousCount,
        dt
    );

    previousCount = currentCount;

    // Apply acceleration limit
    rampedRPM = accelerationLimiter(
        rampedRPM,
        targetRPM,
        dt
    );

    // PID control
    if (fabsf(rampedRPM) < 0.01f) {

        motorOutput = 0.0f;
        resetPID();

    } else {

        motorOutput = computePID(
            rampedRPM,
            measuredRPM,
            dt
        );
    }

    // Apply PWM
    motorSetPWM(motorOutput);
}

// =========================================================
// 13. SERIAL COMMAND INTERFACE
// =========================================================

void printHelp() {

    Serial.println();
    Serial.println("========= MOTOR COMMANDS =========");

    Serial.println("rpm <value>  : Set target RPM");
    Serial.println("stop         : Controlled stop");
    Serial.println("status       : Show motor status");

    Serial.println("kp <value>   : Set proportional gain");
    Serial.println("ki <value>   : Set integral gain");
    Serial.println("kd <value>   : Set derivative gain");

    Serial.println("zero         : Reset encoder count");
    Serial.println("help         : Show commands");

    Serial.println("==================================");
    Serial.println();
}

void processCommand(String command) {

    command.trim();
    command.toLowerCase();

    if (command.length() == 0) {
        return;
    }

    int separator = command.indexOf(' ');

    String keyword =
        separator < 0
        ? command
        : command.substring(0, separator);

    String argument =
        separator < 0
        ? ""
        : command.substring(separator + 1);

    float value = argument.toFloat();

    if (keyword == "rpm") {

        targetRPM = constrain(
            value,
            -MAX_TARGET_RPM,
            MAX_TARGET_RPM
        );

        Serial.printf(
            "Target RPM: %.2f\n",
            targetRPM
        );

    } else if (keyword == "stop") {

        targetRPM = 0.0f;

        Serial.println("Controlled stopping...");

    } else if (keyword == "kp") {

        Kp = max(0.0f, value);
        resetPID();

        Serial.printf("Kp = %.3f\n", Kp);

    } else if (keyword == "ki") {

        Ki = max(0.0f, value);
        resetPID();

        Serial.printf("Ki = %.3f\n", Ki);

    } else if (keyword == "kd") {

        Kd = max(0.0f, value);
        resetPID();

        Serial.printf("Kd = %.3f\n", Kd);

    } else if (keyword == "status") {

        Serial.println("\n--- MOTOR STATUS ---");

        Serial.printf(
            "Target RPM    : %.2f\n",
            targetRPM
        );

        Serial.printf(
            "Ramped RPM    : %.2f\n",
            rampedRPM
        );

        Serial.printf(
            "Measured RPM  : %.2f\n",
            measuredRPM
        );

        Serial.printf(
            "PWM Output    : %.2f\n",
            motorOutput
        );

        Serial.printf(
            "Encoder Count : %ld\n",
            (long)getEncoderCount()
        );

        Serial.printf(
            "Encoder CPR   : %.0f\n",
            ENCODER_CPR
        );

        Serial.println("--------------------");

    } else if (keyword == "zero") {

        portENTER_CRITICAL(&encoderMux);

        encoderCount = 0;

        portEXIT_CRITICAL(&encoderMux);

        previousCount = 0;

        Serial.println("Encoder count reset.");

    } else if (keyword == "help") {

        printHelp();

    } else {

        Serial.println(
            "Unknown command. Type help."
        );
    }
}

// Read serial commands
void serialUpdate() {

    static String input = "";

    while (Serial.available()) {

        char c = Serial.read();

        if (c == '\n' || c == '\r') {

            if (input.length() > 0) {

                processCommand(input);

                input = "";
            }

        } else if (input.length() < 64) {

            input += c;
        }
    }
}

// =========================================================
// 14. SETUP
// =========================================================

void setup() {

    Serial.begin(115200);

    delay(500);

    Serial.println();
    Serial.println("================================");
    Serial.println(" JGB37-520 MOTOR CONTROLLER");
    Serial.println(" ESP32 + BTS7960 + Encoder");
    Serial.println("================================");

    // Initialize encoder first
    pinMode(ENC_A, INPUT_PULLUP);
    pinMode(ENC_B, INPUT_PULLUP);

    previousEncoderState =
        (digitalRead(ENC_A) << 1) |
         digitalRead(ENC_B);

    // Attach encoder interrupts
    attachInterrupt(
        digitalPinToInterrupt(ENC_A),
        encoderISR,
        CHANGE
    );

    attachInterrupt(
        digitalPinToInterrupt(ENC_B),
        encoderISR,
        CHANGE
    );

    Serial.println("Encoder initialized.");

    // Initialize BTS7960
    motorInit();

    // Initialize control timing
    previousControlTime = millis();
    previousPrintTime = millis();

    previousCount = getEncoderCount();

    Serial.printf(
        "Encoder CPR assumption: %.0f\n",
        ENCODER_CPR
    );

    printHelp();

    Serial.println("System ready!");
}

// =========================================================
// 15. MAIN LOOP
// =========================================================

void loop() {

    // Read serial commands
    serialUpdate();

    // Update motor controller
    controlUpdate();

    // Print telemetry every 200 ms
    if (
        millis() - previousPrintTime >= 200
    ) {

        previousPrintTime = millis();

        Serial.printf(
            "Target: %6.1f | "
            "RPM: %6.1f | "
            "PWM: %6.1f | "
            "Count: %ld\n",

            rampedRPM,
            measuredRPM,
            motorOutput,
            (long)getEncoderCount()
        );
    }
}
