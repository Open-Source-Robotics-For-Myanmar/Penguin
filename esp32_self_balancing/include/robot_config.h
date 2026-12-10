#pragma once

// ESP32 DevKit V1 (ESP32-WROOM-32), MPU-9250/6500, BTS7960, encoder motors.
// GPIO34-39 are input-only and have no internal pull-ups. Encoder outputs must
// be 3.3 V logic and provide external pull-ups if the encoder boards need them.
constexpr int IMU_SDA = 21;
constexpr int IMU_SCL = 22;
// I2C slave address selected by the module's AD0 pin: LOW=0x68, HIGH=0x69.
// This is the bus address, not the sensor ID. Startup probes this and the alternate.
// WHO_AM_I register values: MPU-9250=0x71, MPU-6500=0x70, MPU-9255=0x73,
// MPU-6050=0x68.
constexpr uint8_t IMU_ADDRESS = 0x68;

// Motor 1 is the left wheel; motor 2 is the right wheel.
constexpr int M1_RPWM = 25;
constexpr int M1_LPWM = 26;
constexpr int M1_REN = 27;
constexpr int M1_LEN = 14;
constexpr int M1_ENC_A = 32;
constexpr int M1_ENC_B = 33;
constexpr int M2_RPWM = 18;
constexpr int M2_LPWM = 19;
constexpr int M2_REN = 23;
constexpr int M2_LEN = 5; // GPIO5 is a boot-strap pin; see wiring note in README.
constexpr int M2_ENC_A = 4;
constexpr int M2_ENC_B = 13;

constexpr int LEFT_RPWM = M1_RPWM;
constexpr int LEFT_LPWM = M1_LPWM;
constexpr int RIGHT_RPWM = M2_RPWM;
constexpr int RIGHT_LPWM = M2_LPWM;
constexpr int LEFT_ENC_A = M1_ENC_A;
constexpr int LEFT_ENC_B = M1_ENC_B;
constexpr int RIGHT_ENC_A = M2_ENC_A;
constexpr int RIGHT_ENC_B = M2_ENC_B;
constexpr int ARM_BUTTON = 0;     // DevKit V1 BOOT button; press after boot to arm

// Mechanical / encoder values from the article. Verify encoder count convention.
constexpr float WHEEL_DIAMETER_M = 0.067f;
constexpr float TRACK_WIDTH_M = 0.160f; // Measure axle-to-axle on your frame
constexpr float COUNTS_PER_WHEEL_REV = 1320.0f;

// Control starts disabled. The gains below are the article's reported values,
// but scaling/units depend on firmware conventions: begin with wheels raised.
constexpr float ANGLE_KP = 30.0f;       // output percentage per degree
constexpr float ANGLE_KI = 30.0f;       // percentage / (degree second)
constexpr float ANGLE_KD = 0.30f;       // percentage / (degree/second)
constexpr float ANGLE_TRIM_DEG = 0.3f;
constexpr float SPEED_KP = 5.0f;        // degree per (m/s)
constexpr float SPEED_KI = 1.0f;        // degree / (m/s second)
constexpr float POSITION_KP = 1.5f;     // (m/s) per metre

constexpr float MAX_TILT_DEG = 25.0f;
constexpr float MAX_SPEED_MPS = 0.10f;   // conservative initial limit
constexpr float MAX_TURN_DPS = 20.0f;
constexpr uint32_t CONTROL_PERIOD_US = 2000; // 500 Hz
constexpr uint8_t PWM_BITS = 10;
constexpr uint32_t PWM_HZ = 8000;
constexpr uint16_t PWM_MAX = (1U << PWM_BITS) - 1;

// Change signs after checking motor directions and encoder signs with wheels up.
constexpr int LEFT_MOTOR_SIGN = 1;
constexpr int RIGHT_MOTOR_SIGN = -1;
constexpr int LEFT_ENCODER_SIGN = -1;
constexpr int RIGHT_ENCODER_SIGN = 1;
