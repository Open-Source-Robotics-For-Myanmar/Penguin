#pragma once

// Set to 1 to stream labeled traces for VS Code Teleplot.
// Set to 0 for the normal text telemetry log.
#define PID_PLOT_DEBUG 0

// ESP32-S3-DevKitC-1, MPU-9250/6500, BTS7960, encoder motors.
// This map avoids the S3 flash/PSRAM pins (26-32) and USB pins (19-20).
constexpr int IMU_SDA = 8;
constexpr int IMU_SCL = 9;
// I2C slave address selected by the module's AD0 pin: LOW=0x68, HIGH=0x69.
// This is the bus address, not the sensor ID. Startup probes this and the alternate.
// WHO_AM_I register values: MPU-9250=0x71, MPU-6500=0x70, MPU-9255=0x73,
// MPU-6050=0x68.
constexpr uint8_t IMU_ADDRESS = 0x68;
// Flat IMU mounting: +Z points up. Set false if the board's +Y axis points
// toward the robot's front instead of its +X axis.
constexpr bool IMU_FORWARD_IS_X = true;

// AP mode lets the laptop connect directly to the robot's Wi-Fi network.
constexpr char ROBOT_AP_SSID[] = "Penguin";
constexpr char ROBOT_AP_PASSWORD[] = "hello123"; // Replace locally with an 8+ character password.
constexpr uint8_t ROBOT_AP_IP[] = {192, 168, 4, 1};
constexpr uint32_t REMOTE_COMMAND_TIMEOUT_MS = 400;
constexpr float REMOTE_MAX_SPEED_MPS = 0.10f;
constexpr float REMOTE_MAX_TURN_DPS = 10.0f;

// Motor 1 is the right wheel; motor 2 is the left wheel.
constexpr int M1_RPWM = 4;
constexpr int M1_LPWM = 5;
constexpr int M1_REN = 6;
constexpr int M1_LEN = 7;
constexpr int M1_ENC_A = 15;
constexpr int M1_ENC_B = 16;
constexpr int M2_RPWM = 12; 
constexpr int M2_LPWM = 13;
constexpr int M2_REN = 14;
constexpr int M2_LEN = 15;
constexpr int M2_ENC_A = 16;
constexpr int M2_ENC_B = 17;

constexpr int LEFT_RPWM = M2_RPWM;
constexpr int LEFT_LPWM = M2_LPWM;
constexpr int RIGHT_RPWM = M1_RPWM;
constexpr int RIGHT_LPWM = M1_LPWM;
constexpr int LEFT_ENC_A = M2_ENC_A;
constexpr int LEFT_ENC_B = M2_ENC_B;
constexpr int RIGHT_ENC_A = M1_ENC_A;
constexpr int RIGHT_ENC_B = M1_ENC_B;
constexpr int ARM_BUTTON = 0;     // DevKitC-1 BOOT button; press after boot to arm

// Mechanical / encoder values from the article. Verify encoder count convention.
constexpr float WHEEL_DIAMETER_M = 0.082f; //wheel diameter measured
constexpr float TRACK_WIDTH_M = 0.190f; // Measure axle-to-axle on your frame
constexpr float COUNTS_PER_WHEEL_REV = 1320.0f;

// Balance control is disarmed at boot. Angle gains are article starting values;
// outer-loop gains are initial estimates. Tune on this robot with wheels raised.
constexpr float ANGLE_KP = 30.0f;       // output percentage per degree
constexpr float ANGLE_KI = 30.0f;        // Keep I disabled during initial angle-loop tuning
constexpr float ANGLE_KD = 0.0f;       // percentage / (degree/second)
constexpr float ANGLE_I_LIMIT_PCT = 30.0f; //30.0
constexpr float ANGLE_TRIM_DEG = 0.0f; //imu offset trim to make the robot stand upright; positive tilts forward
constexpr float SPEED_KP = 2.00f;        // degree per (m/s); restored after speed-loop oscillation
constexpr float SPEED_KI = 0.50f;        // degree / (m/s second)
constexpr float SPEED_KD = 0.00f;       // degree / (m/s^2)
constexpr float SPEED_I_LIMIT_DEG = 1.0f;
constexpr float SPEED_ANGLE_LIMIT_DEG = 2.0f; //  lowering that limit would restrict how much the speed controller can tilt the robot to accelerate or brake
constexpr float SPEED_D_FILTER_TAU_S = 0.05f;
constexpr float POSITION_KP = 1.5f;     // (m/s) per metre
constexpr float POSITION_KI = 0.05f;    // (m/s) per (metre second)
constexpr float POSITION_KD = 0.02f;    // (m/s) per (m/s)
constexpr float POSITION_I_LIMIT_MPS = 0.05f;
// Speed hold brakes drift; position hold stays off until the speed loop is stable.
constexpr bool ENABLE_SPEED_HOLD = false;
constexpr bool ENABLE_POSITION_HOLD = false;

constexpr float MAX_TILT_DEG = 25.0f;
constexpr float MAX_SPEED_MPS = 0.10f;   // conservative initial limit
constexpr float MAX_TURN_DPS = 20.0f;
constexpr uint32_t CONTROL_PERIOD_US = 2000; // 500 Hz
constexpr uint8_t PWM_BITS = 10;
constexpr uint32_t PWM_HZ = 8000;
constexpr uint16_t PWM_MAX = (1U << PWM_BITS) - 1;

// Change signs after checking motor directions and encoder signs with wheels up.
constexpr int LEFT_MOTOR_SIGN = -1;
constexpr int RIGHT_MOTOR_SIGN = 1;
constexpr int LEFT_ENCODER_SIGN = -1;
constexpr int RIGHT_ENCODER_SIGN = -1;
// Reverse the balance correction as a pair if a forward tilt drives both
// wheels backward instead of under the robot.
constexpr int BALANCE_OUTPUT_SIGN = -1;
