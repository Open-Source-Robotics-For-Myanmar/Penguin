#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <math.h>
#include "robot_config.h"

namespace {
constexpr uint8_t REG_PWR_MGMT_1 = 0x6B;
constexpr uint8_t REG_SMPLRT_DIV = 0x19;
constexpr uint8_t REG_CONFIG = 0x1A;
constexpr uint8_t REG_GYRO_CONFIG = 0x1B;
constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;
constexpr float DEG_PER_RAD = 57.2957795f;
constexpr float GYRO_LSB_PER_DPS = 65.5f; // ±500 degrees/s
constexpr float ACCEL_LSB_PER_G = 8192.0f; // ±4 g
constexpr float FILTER_TAU_S = 2.0f;
constexpr float ARM_WINDOW_DEG = 5.0f;
constexpr uint32_t ARM_HOLD_MS = 200;
constexpr uint32_t IMU_FAIL_MS = 10;
constexpr uint8_t CH_LEFT_R = 0, CH_LEFT_L = 1, CH_RIGHT_R = 2, CH_RIGHT_L = 3;
constexpr uint8_t REG_WHO_AM_I = 0x75;
WebServer webServer(80);

const char CONTROL_PAGE[] PROGMEM = R"rawliteral(
<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>Penguin robot control</title>
<style>
body{font-family:system-ui,sans-serif;background:#101820;color:#eef;margin:0;padding:20px;text-align:center}
h1{margin:8px}p{color:#bdc8d4}.pad{display:grid;grid-template-columns:repeat(3, minmax(76px,110px));gap:12px;justify-content:center;margin:24px auto}
button{height:76px;border:0;border-radius:14px;background:#176b87;color:white;font-size:19px;font-weight:700;touch-action:none}
button:active{background:#25a1bd}.stop{background:#a83232}.hint{font-size:14px;line-height:1.5;max-width:520px;margin:12px auto}
</style></head><body>
<h1>Penguin</h1><p>Balance robot drive</p>
<div class="pad">
<span></span><button id="forward">Forward</button><span></span>
<button id="left">Turn left</button><button class="stop" id="stop">STOP</button><button id="right">Turn right</button>
<span></span><button id="backward">Backward</button><span></span>
</div>
<p class="hint">Hold a button or use arrow keys / W A S D. Releasing sends stop. Commands time out automatically. The robot must first be armed with its physical BOOT button.</p>
<script>
let v=0,t=0,timer=null;
function send(){fetch(`/drive?v=${v.toFixed(3)}&t=${t.toFixed(1)}`,{cache:'no-store'}).catch(()=>{});}
function setDrive(nv,nt){v=nv;t=nt;send();if(timer)clearInterval(timer);timer=setInterval(send,120);}
function stop(){v=0;t=0;send();if(timer){clearInterval(timer);timer=null;}}
function bind(id,nv,nt){const b=document.getElementById(id);b.addEventListener('pointerdown',e=>{e.preventDefault();setDrive(nv,nt)});['pointerup','pointercancel','pointerleave'].forEach(ev=>b.addEventListener(ev,stop));}
bind('forward',1.0,0);bind('backward',-1.0,0);bind('left',0,10);bind('right',0,-10);
document.getElementById('stop').addEventListener('pointerdown',e=>{e.preventDefault();stop()});
const keys={ArrowUp:[1.0,0],w:[1.0,0],ArrowDown:[-1.0,0],s:[-1.0,0],ArrowLeft:[0,10],a:[0,10],ArrowRight:[0,-10],d:[0,-10]};
window.addEventListener('keydown',e=>{const c=keys[e.key];if(c){e.preventDefault();setDrive(c[0],c[1]);}});
window.addEventListener('keyup',e=>{if(keys[e.key])stop();});window.addEventListener('blur',stop);
</script></body></html>
)rawliteral";

volatile int32_t leftTicks = 0;
volatile int32_t rightTicks = 0;
volatile uint8_t leftAB = 0;
volatile uint8_t rightAB = 0;
portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;

float gyroBiasPitch = 0.0f;
float pitchDeg = 0.0f;
float pitchRateDps = 0.0f;
float speedMps = 0.0f;
float leftSpeedMps = 0.0f;
float rightSpeedMps = 0.0f;
float balanceOutputPct = 0.0f;
float leftPwmCommandPct = 0.0f;
float rightPwmCommandPct = 0.0f;
float positionM = 0.0f;
float positionPidOutputMps = 0.0f;
float targetSpeed = 0.0f;
float targetTurnDps = 0.0f;
float speedIntegral = 0.0f;
float positionIntegral = 0.0f;
float speedDerivativeFiltered = 0.0f;
float lastSpeedMpsForD = 0.0f;
float angleIntegral = 0.0f;
float speedAngleOffset = 0.0f;
int32_t lastLeftTicks = 0;
int32_t lastRightTicks = 0;
uint32_t lastImuGoodUs = 0;
uint32_t lastControlUs = 0;
uint32_t armStartedMs = 0;
bool armed = false;
uint8_t imuAddress = IMU_ADDRESS;
portMUX_TYPE remoteCommandMux = portMUX_INITIALIZER_UNLOCKED;
float remoteSpeedCommand = 0.0f;
float remoteTurnCommand = 0.0f;
uint32_t remoteCommandAtMs = 0;
bool remoteCommandReceived = false;

inline int8_t IRAM_ATTR quadratureDelta(uint8_t previous, uint8_t current) {
  const uint8_t transition = (previous << 2) | current;
  if (transition == 2 || transition == 4 || transition == 11 || transition == 13) return 1;
  if (transition == 1 || transition == 7 || transition == 8 || transition == 14) return -1;
  return 0;
}

bool writeReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(imuAddress);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readReg(uint8_t reg, uint8_t &value) {
  Wire.beginTransmission(imuAddress);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(imuAddress, (uint8_t)1) != 1) return false;
  value = Wire.read();
  return true;
}

bool readImu(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(imuAddress);
  Wire.write(REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(imuAddress, (uint8_t)14) != 14) return false;
  ax = (int16_t)(Wire.read() << 8 | Wire.read());
  ay = (int16_t)(Wire.read() << 8 | Wire.read());
  az = (int16_t)(Wire.read() << 8 | Wire.read());
  (void)Wire.read(); (void)Wire.read(); // temperature
  gx = (int16_t)(Wire.read() << 8 | Wire.read());
  gy = (int16_t)(Wire.read() << 8 | Wire.read());
  gz = (int16_t)(Wire.read() << 8 | Wire.read());
  return true;
}

float motorWrite(uint8_t channelA, uint8_t channelB, float percent, int sign) {
  percent = constrain(percent * sign, -100.0f, 100.0f);
  const uint16_t duty = (uint16_t)(fabsf(percent) * PWM_MAX / 100.0f);
  ledcWrite(channelA, percent > 0 ? duty : 0);
  ledcWrite(channelB, percent < 0 ? duty : 0);
  return percent;
}

void setMotorEnable(bool enabled) {
  const uint8_t level = enabled ? HIGH : LOW;
  digitalWrite(M1_REN, level);
  digitalWrite(M1_LEN, level);
  digitalWrite(M2_REN, level);
  digitalWrite(M2_LEN, level);
}

void motorStop() {
  ledcWrite(CH_LEFT_R, 0); ledcWrite(CH_LEFT_L, 0);
  ledcWrite(CH_RIGHT_R, 0); ledcWrite(CH_RIGHT_L, 0);
  balanceOutputPct = 0.0f;
  leftPwmCommandPct = 0.0f;
  rightPwmCommandPct = 0.0f;
  setMotorEnable(false);
}

void setRemoteCommand(float speedMpsCommand, float turnDpsCommand) {
  portENTER_CRITICAL(&remoteCommandMux);
  remoteSpeedCommand = constrain(speedMpsCommand, -REMOTE_MAX_SPEED_MPS, REMOTE_MAX_SPEED_MPS);
  remoteTurnCommand = constrain(turnDpsCommand, -REMOTE_MAX_TURN_DPS, REMOTE_MAX_TURN_DPS);
  remoteCommandAtMs = millis();
  remoteCommandReceived = true;
  portEXIT_CRITICAL(&remoteCommandMux);
}

void clearRemoteCommand() {
  portENTER_CRITICAL(&remoteCommandMux);
  remoteSpeedCommand = 0.0f;
  remoteTurnCommand = 0.0f;
  remoteCommandAtMs = 0;
  remoteCommandReceived = false;
  portEXIT_CRITICAL(&remoteCommandMux);
}

bool getFreshRemoteCommand(float &speedMpsCommand, float &turnDpsCommand) {
  const uint32_t nowMs = millis();
  portENTER_CRITICAL(&remoteCommandMux);
  const bool fresh = remoteCommandReceived &&
      (uint32_t)(nowMs - remoteCommandAtMs) <= REMOTE_COMMAND_TIMEOUT_MS;
  speedMpsCommand = fresh ? remoteSpeedCommand : 0.0f;
  turnDpsCommand = fresh ? remoteTurnCommand : 0.0f;
  portEXIT_CRITICAL(&remoteCommandMux);
  return fresh;
}

void handleDriveRequest() {
  if (!webServer.hasArg("v") || !webServer.hasArg("t")) {
    webServer.send(400, "application/json", "{\"error\":\"provide v and t\"}");
    return;
  }
  const float requestedSpeed = webServer.arg("v").toFloat();
  const float requestedTurn = webServer.arg("t").toFloat();
  if (!isfinite(requestedSpeed) || !isfinite(requestedTurn)) {
    webServer.send(400, "application/json", "{\"error\":\"invalid command\"}");
    return;
  }
  setRemoteCommand(requestedSpeed, requestedTurn);
  webServer.send(200, "application/json", "{\"ok\":true}");
}

void wifiServerTask(void *parameter) {
  (void)parameter;
  webServer.on("/", HTTP_GET, []() {
    webServer.send_P(200, "text/html", CONTROL_PAGE);
  });
  webServer.on("/drive", HTTP_GET, handleDriveRequest);
  webServer.on("/stop", HTTP_GET, []() {
    setRemoteCommand(0.0f, 0.0f);
    webServer.send(200, "application/json", "{\"ok\":true}");
  });

  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  const IPAddress apIp(ROBOT_AP_IP[0], ROBOT_AP_IP[1], ROBOT_AP_IP[2], ROBOT_AP_IP[3]);
  const IPAddress subnet(255, 255, 255, 0);
  if (!WiFi.softAPConfig(apIp, apIp, subnet)) {
    Serial.println("[WiFi] AP IP configuration failed; trying the default AP address.");
  }
  bool apStarted = false;
  uint32_t retryAtMs = 0;
  for (;;) {
    if (!apStarted && (int32_t)(millis() - retryAtMs) >= 0) {
      apStarted = WiFi.softAP(ROBOT_AP_SSID, ROBOT_AP_PASSWORD);
      if (apStarted) {
        webServer.begin();
        Serial.printf("[WiFi] Robot AP '%s' ready; join it and open http://%s/\n",
                      ROBOT_AP_SSID, WiFi.softAPIP().toString().c_str());
      } else {
        Serial.println("[WiFi] AP start failed; retrying in 5 seconds.");
        retryAtMs = millis() + 5000U;
      }
    }
    if (apStarted) {
      webServer.handleClient();
      vTaskDelay(pdMS_TO_TICKS(1));
    } else {
      vTaskDelay(pdMS_TO_TICKS(100));
    }
  }
}

void IRAM_ATTR leftEncoderISR() {
  const uint8_t ab = (digitalRead(LEFT_ENC_A) << 1) | digitalRead(LEFT_ENC_B);
  portENTER_CRITICAL_ISR(&encoderMux);
  leftTicks += quadratureDelta(leftAB, ab) * LEFT_ENCODER_SIGN;
  leftAB = ab;
  portEXIT_CRITICAL_ISR(&encoderMux);
}

void IRAM_ATTR rightEncoderISR() {
  const uint8_t ab = (digitalRead(RIGHT_ENC_A) << 1) | digitalRead(RIGHT_ENC_B);
  portENTER_CRITICAL_ISR(&encoderMux);
  rightTicks += quadratureDelta(rightAB, ab) * RIGHT_ENCODER_SIGN;
  rightAB = ab;
  portEXIT_CRITICAL_ISR(&encoderMux);
}

bool initImu() {
  // MPU-9250/6500 modules can be strapped to either address using AD0.
  const uint8_t candidates[] = {IMU_ADDRESS, (IMU_ADDRESS == 0x68) ? 0x69 : 0x68};
  bool identified = false;
  for (uint8_t address : candidates) {
    imuAddress = address;
    uint8_t whoAmI = 0;
    if (!readReg(REG_WHO_AM_I, whoAmI)) {
      Serial.printf("No I2C response at 0x%02X\n", address);
      continue;
    }
    if (whoAmI == 0x70 || whoAmI == 0x71 || whoAmI == 0x73 || whoAmI == 0x68) {
      Serial.printf("IMU found: address=0x%02X WHO_AM_I=0x%02X\n", address, whoAmI);
      identified = true;
      break;
    }
    Serial.printf("Device at 0x%02X has unexpected WHO_AM_I=0x%02X\n", address, whoAmI);
  }
  if (!identified) {
    Serial.println("MPU-9250/6500 not detected. Check 3.3V, GND, SDA/SCL pins, and AD0/address.");
    return false;
  }

  if (!writeReg(REG_PWR_MGMT_1, 0x01)) return false; // PLL clock
  delay(100);
  if (!writeReg(REG_CONFIG, 0x03)) return false;     // gyro DLPF
  if (!writeReg(REG_SMPLRT_DIV, 0x01)) return false;  // 500 Hz
  if (!writeReg(REG_GYRO_CONFIG, 0x08)) return false; // ±500 dps
  if (!writeReg(REG_ACCEL_CONFIG, 0x08)) return false; // ±4 g
  return true;
}

void calibrateGyro() {
  // Flat board: use the gyro axis perpendicular to the robot's forward axis.
  // Keep the robot still and upright during the 2-second boot calibration.
  int64_t sum = 0;
  for (int i = 0; i < 1000; ++i) {
    int16_t ax, ay, az, gx, gy, gz;
    if (!readImu(ax, ay, az, gx, gy, gz)) { Serial.println("IMU read failed"); while (true) { motorStop(); delay(100); } }
    sum += IMU_FORWARD_IS_X ? gy : gx;
    delay(2);
  }
  gyroBiasPitch = (float)sum / 1000.0f / GYRO_LSB_PER_DPS;
  int16_t ax, ay, az, gx, gy, gz;
  if (!readImu(ax, ay, az, gx, gy, gz)) { Serial.println("IMU read failed"); while (true) { motorStop(); delay(100); } }
  // Flat mounting: +Z up. Pitch angle and gyro rate use matching axes.
  pitchDeg = IMU_FORWARD_IS_X
      ? atan2f(-(float)ax, (float)az) * DEG_PER_RAD
      : atan2f((float)ay, (float)az) * DEG_PER_RAD;
  lastImuGoodUs = micros();
}

void updateBalance(float dt) {
  int16_t ax, ay, az, gx, gy, gz;
  if (!readImu(ax, ay, az, gx, gy, gz)) {
    if ((uint32_t)(micros() - lastImuGoodUs) > IMU_FAIL_MS * 1000U) { armed = false; motorStop(); }
    return;
  }
  const uint32_t nowUs = micros();
  lastImuGoodUs = nowUs;
  const float accelAngle = IMU_FORWARD_IS_X
      ? atan2f(-(float)ax, (float)az) * DEG_PER_RAD
      : atan2f((float)ay, (float)az) * DEG_PER_RAD;
  const int16_t gyroPitchRaw = IMU_FORWARD_IS_X ? gy : gx;
  pitchRateDps = (float)gyroPitchRaw / GYRO_LSB_PER_DPS - gyroBiasPitch;
  const float k = dt / (FILTER_TAU_S + dt);
  pitchDeg += pitchRateDps * dt;
  pitchDeg += k * (accelAngle - pitchDeg);

  if (fabsf(pitchDeg) > MAX_TILT_DEG) {
    armed = false; targetSpeed = 0; angleIntegral = speedIntegral = 0; motorStop();
    return;
  }

  // Keep encoder velocity telemetry live while disarmed so wheel directions
  // can be checked with motor power disconnected.
  int32_t lt, rt;
  portENTER_CRITICAL(&encoderMux); lt = leftTicks; rt = rightTicks; portEXIT_CRITICAL(&encoderMux);
  const int32_t dlTicks = lt - lastLeftTicks, drTicks = rt - lastRightTicks;
  lastLeftTicks = lt; lastRightTicks = rt;
  const float metersPerCount = (PI * WHEEL_DIAMETER_M) / COUNTS_PER_WHEEL_REV;
  const float dl = dlTicks * metersPerCount, dr = drTicks * metersPerCount;
  leftSpeedMps = dl / dt;
  rightSpeedMps = dr / dt;
  const float wheelSpeed = (leftSpeedMps + rightSpeedMps) * 0.5f;
  speedMps = 0.9f * speedMps + 0.1f * wheelSpeed;

  if (!armed) {
    motorStop();
    if (digitalRead(ARM_BUTTON) == LOW && fabsf(pitchDeg) < ARM_WINDOW_DEG) {
      if (!armStartedMs) armStartedMs = millis();
      if (millis() - armStartedMs >= ARM_HOLD_MS) {
        armed = true;
        targetSpeed = 0.0f;
        positionPidOutputMps = 0.0f;
        speedIntegral = positionIntegral = angleIntegral = 0.0f;
        positionM = 0.0f;
        speedDerivativeFiltered = 0.0f;
        lastSpeedMpsForD = speedMps;
        speedAngleOffset = 0.0f;
        clearRemoteCommand();
        setMotorEnable(true);
        armStartedMs = 0;
      }
    } else armStartedMs = 0;
    return;
  }

  positionM += (dl + dr) * 0.5f;

  float requestedSpeedMps = 0.0f;
  float requestedTurnDps = 0.0f;
  const bool remoteCommandFresh = getFreshRemoteCommand(requestedSpeedMps, requestedTurnDps);
  targetTurnDps = remoteCommandFresh ? requestedTurnDps : 0.0f;

  // Keep the position loop independently disabled until speed hold is stable.
  static uint8_t speedPhase = 0, positionPhase = 0;
  if (remoteCommandFresh) {
    // Laptop velocity commands override position return-to-origin while held.
    targetSpeed = constrain(requestedSpeedMps, -REMOTE_MAX_SPEED_MPS, REMOTE_MAX_SPEED_MPS);
    positionPidOutputMps = 0.0f;
    positionIntegral = 0.0f;
    positionPhase = 0;
  } else if (ENABLE_POSITION_HOLD) {
    if (++positionPhase >= 25) {
      positionPhase = 0;
      const float positionDt = dt * 25.0f;
      const float positionError = -positionM;
      const float positionPD = POSITION_KP * positionError - POSITION_KD * speedMps;
      const float candidatePositionIntegral = constrain(
          positionIntegral + POSITION_KI * positionError * positionDt,
          -POSITION_I_LIMIT_MPS, POSITION_I_LIMIT_MPS);
      const float candidateTargetSpeed = positionPD + candidatePositionIntegral;
      if ((candidateTargetSpeed <= MAX_SPEED_MPS && candidateTargetSpeed >= -MAX_SPEED_MPS) ||
          (candidateTargetSpeed > MAX_SPEED_MPS && positionError < 0.0f) ||
          (candidateTargetSpeed < -MAX_SPEED_MPS && positionError > 0.0f)) {
        positionIntegral = candidatePositionIntegral;
      }
      targetSpeed = constrain(positionPD + positionIntegral, -MAX_SPEED_MPS, MAX_SPEED_MPS);
      positionPidOutputMps = targetSpeed;
    }
  } else {
    positionPhase = 0;
    targetSpeed = 0.0f;
    positionIntegral = 0.0f;
    positionPidOutputMps = 0.0f;
  }
  if (ENABLE_SPEED_HOLD) {
    if (++speedPhase >= 5) {
      speedPhase = 0;
      const float speedDt = dt * 5.0f;
      const float speedError = targetSpeed - speedMps;
      const float speedRate = (speedMps - lastSpeedMpsForD) / speedDt;
      lastSpeedMpsForD = speedMps;
      const float derivativeAlpha = speedDt / (SPEED_D_FILTER_TAU_S + speedDt);
      speedDerivativeFiltered += derivativeAlpha * (speedRate - speedDerivativeFiltered);
      const float speedPD = SPEED_KP * speedError - SPEED_KD * speedDerivativeFiltered;
      const float candidateSpeedIntegral = constrain(
          speedIntegral + SPEED_KI * speedError * speedDt,
          -SPEED_I_LIMIT_DEG, SPEED_I_LIMIT_DEG);
      const float candidateSpeedOffset = speedPD + candidateSpeedIntegral;
      if ((candidateSpeedOffset <= SPEED_ANGLE_LIMIT_DEG &&
           candidateSpeedOffset >= -SPEED_ANGLE_LIMIT_DEG) ||
          (candidateSpeedOffset > SPEED_ANGLE_LIMIT_DEG && speedError < 0.0f) ||
          (candidateSpeedOffset < -SPEED_ANGLE_LIMIT_DEG && speedError > 0.0f)) {
        speedIntegral = candidateSpeedIntegral;
      }
      speedAngleOffset = constrain(
          speedPD + speedIntegral, -SPEED_ANGLE_LIMIT_DEG, SPEED_ANGLE_LIMIT_DEG);
    }
  } else {
    speedPhase = 0;
    speedIntegral = 0.0f;
    speedAngleOffset = 0.0f;
    speedDerivativeFiltered = 0.0f;
    lastSpeedMpsForD = speedMps;
  }
  const float angleRef = ANGLE_TRIM_DEG + speedAngleOffset;
  const float angleError = pitchDeg - angleRef;
  const float pAndD = ANGLE_KP * angleError + ANGLE_KD * pitchRateDps;
  const float candidateIntegral = constrain(
      angleIntegral + ANGLE_KI * angleError * dt,
      -ANGLE_I_LIMIT_PCT, ANGLE_I_LIMIT_PCT);
  const float candidateOutput = pAndD + candidateIntegral;
  // Prevent integral windup at the output limits, but allow the integral to
  // unwind when the angle error pushes the output back toward its valid range.
  if ((candidateOutput <= 100.0f && candidateOutput >= -100.0f) ||
      (candidateOutput > 100.0f && angleError < 0.0f) ||
      (candidateOutput < -100.0f && angleError > 0.0f)) {
    angleIntegral = candidateIntegral;
  }
  const float balancePid = constrain(pAndD + angleIntegral, -100.0f, 100.0f);
  const float balance = balancePid * BALANCE_OUTPUT_SIGN;
  balanceOutputPct = balance;
  const float turn = constrain(targetTurnDps, -MAX_TURN_DPS, MAX_TURN_DPS) * 0.15f;
  const float turnRoom = fmaxf(100.0f - fabsf(balance), 0.0f);
  const float turnLimited = constrain(turn, -turnRoom, turnRoom);
  setMotorEnable(true);
  leftPwmCommandPct = motorWrite(CH_LEFT_R, CH_LEFT_L, balance - turnLimited, LEFT_MOTOR_SIGN);
  rightPwmCommandPct = motorWrite(CH_RIGHT_R, CH_RIGHT_L, balance + turnLimited, RIGHT_MOTOR_SIGN);
}
} // namespace

void setup() {
  Serial.begin(115200);
  pinMode(M1_REN, OUTPUT); pinMode(M1_LEN, OUTPUT);
  pinMode(M2_REN, OUTPUT); pinMode(M2_LEN, OUTPUT);
  pinMode(ARM_BUTTON, INPUT_PULLUP);
  pinMode(LEFT_ENC_A, INPUT); pinMode(LEFT_ENC_B, INPUT);
  pinMode(RIGHT_ENC_A, INPUT); pinMode(RIGHT_ENC_B, INPUT);
  pinMode(LEFT_RPWM, OUTPUT); pinMode(LEFT_LPWM, OUTPUT);
  pinMode(RIGHT_RPWM, OUTPUT); pinMode(RIGHT_LPWM, OUTPUT);
  ledcSetup(CH_LEFT_R, PWM_HZ, PWM_BITS); ledcAttachPin(LEFT_RPWM, CH_LEFT_R);
  ledcSetup(CH_LEFT_L, PWM_HZ, PWM_BITS); ledcAttachPin(LEFT_LPWM, CH_LEFT_L);
  ledcSetup(CH_RIGHT_R, PWM_HZ, PWM_BITS); ledcAttachPin(RIGHT_RPWM, CH_RIGHT_R);
  ledcSetup(CH_RIGHT_L, PWM_HZ, PWM_BITS); ledcAttachPin(RIGHT_LPWM, CH_RIGHT_L);
  motorStop();
  Wire.begin(IMU_SDA, IMU_SCL, 400000);
  Wire.setTimeOut(2);
  if (!initImu()) {
    motorStop();
    while (true) {
      Serial.println("[IMU ERROR] MPU-9250/6500 not found at I2C address 0x68 or 0x69.");
      Serial.println("[IMU ERROR] Check 3.3V, GND, SDA=GPIO8, SCL=GPIO9, and AD0.");
      Serial.println("[IMU ERROR] Motor outputs remain disabled.");
      Serial.flush();
      delay(2000);
    }
  }
  leftAB = (digitalRead(LEFT_ENC_A) << 1) | digitalRead(LEFT_ENC_B);
  rightAB = (digitalRead(RIGHT_ENC_A) << 1) | digitalRead(RIGHT_ENC_B);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A), leftEncoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_B), leftEncoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A), rightEncoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_B), rightEncoderISR, CHANGE);
  Serial.println("Hold still and upright: gyro calibration (2 s)");
  calibrateGyro();
  lastControlUs = micros();
  Serial.println("Ready. Hold BOOT while upright for 200 ms to arm.");
  const BaseType_t wifiTaskResult = xTaskCreatePinnedToCore(
      wifiServerTask, "penguin_wifi", 8192, nullptr, 1, nullptr, 0);
  if (wifiTaskResult != pdPASS) {
    Serial.println("[WiFi] Could not start control server task.");
  }
}

void loop() {
  const uint32_t now = micros();
  if ((uint32_t)(now - lastControlUs) < CONTROL_PERIOD_US) return;
  const float dt = (now - lastControlUs) * 1.0e-6f;
  lastControlUs = now;
  if (dt > 0.004f) { armed = false; motorStop(); return; }
  updateBalance(dt);
  static uint32_t lastLogMs = 0;
  if (millis() - lastLogMs >= 100) {
    lastLogMs = millis();
#if PID_PLOT_DEBUG
    // Teleplot serial input requires one >name:value telemetry per line.
    Serial.printf(">pos_sp:0.000\n>pos_pv:%.3f\n>pos_out:%.3f\n"
                  ">speed_sp:%.3f\n>speed_pv:%.3f\n>speed_out:%.3f\n"
                  ">angle_sp:%.2f\n>angle_pv:%.2f\n>angle_out:%.1f\n"
                  ">pwm_left:%.1f\n>pwm_right:%.1f\n",
                  positionM, positionPidOutputMps,
                  targetSpeed, speedMps, speedAngleOffset,
                  ANGLE_TRIM_DEG + speedAngleOffset, pitchDeg, balanceOutputPct,
                  leftPwmCommandPct, rightPwmCommandPct);
#else
    Serial.printf("armed=%d arm_low=%d speed_hold=%d position_hold=%d v_target=%.3f v_actual=%.3f vL=%.3f vR=%.3f pitch=%.2f rate=%.2f pos_i=%.3f speed_i=%.2f speed_d=%.2f angle_ref=%.2f angle_i=%.1f balance=%.1f x=%.3f\n",
                  armed, digitalRead(ARM_BUTTON) == LOW, ENABLE_SPEED_HOLD, ENABLE_POSITION_HOLD,
                  targetSpeed, speedMps,
                  leftSpeedMps, rightSpeedMps, pitchDeg, pitchRateDps,
                  positionIntegral, speedIntegral, speedDerivativeFiltered,
                  ANGLE_TRIM_DEG + speedAngleOffset, angleIntegral,
                  balanceOutputPct, positionM);
#endif
  }
}
