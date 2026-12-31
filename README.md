# $\color{#00c853}{\text{Penguin ESP32 Self Balancing စနစ်}}$

ဤ repo သည် ESP32-S3 N16R8 (WROOM-1, 16 MB QIO flash နှင့် 8 MB OPI PSRAM) ပေါ်တွင် MPU-9250/6500 မှ pitch ကိုဖတ်၍ ဘယ်/ညာ BTS7960 motor driver နှင့် encoder motor များကို ထိန်းချုပ်သော two-wheel self-balancing firmware ဖြစ်သည်။ 500 Hz angle loop ကို ESP32 ပေါ်တွင် တိုက်ရိုက် run ပြီး balance အတွက် ROS မလိုပါ။ Wi-Fi AP မှ live dashboard နှင့် telemetry ကိုလည်းပေးသည်။

## $\color{red}{\text{System Architecture}}$

အောက်ပါ diagram သည် startup, sensor feedback, control, motor output နှင့် telemetry လမ်းကြောင်းအပြည့်ကို ပြသည်။ လက်ရှိ [robot_config.h](./esp32_self_balancing/include/robot_config.h) တွင် speed နှင့် position hold ပိတ်ထားသည်။

```mermaid
flowchart TB
  subgraph power["Power and robot hardware"]
    battery["Battery and power switch"] --> driver
    battery --> regulator["ESP32 logic supply via USB or suitable regulator"]
    regulator --> esp
    wheels["Wheels and robot frame"] -->|"Pitch and angular rate"| imu
    wheels -->|"Wheel rotation"| encoders
    motors --> wheels
    imu["MPU-9250 or MPU-6500"]
    encoders["Left and right quadrature encoders"]
    boot["BOOT button GPIO0"]
    esp["ESP32-S3 DevKitC-1"]
    driver["Two BTS7960 motor drivers"]
    motors["Left and right DC gear motors"]
    esp --> setup
    driver --> motors
  end

  subgraph firmware["Firmware on ESP32-S3"]
    setup["GPIO and I2C setup"] --> probe{"IMU responds at 0x68 or 0x69?"}
    probe -->|"No"| fail["Keep motor outputs off and report IMU error"]
    probe -->|"Yes"| calibrate["Calibrate gyro bias for 2 seconds"]
    calibrate --> schedule["Main control loop every 2 ms"]
    schedule --> timing{"Loop timing valid?"}
    timing -->|"No, dt over 4 ms"| disarm["Disarm and disable motor outputs"]
    timing -->|"Yes"| sample["Read accelerometer and gyro"]
    sample --> imuok{"IMU read valid?"}
    imuok -->|"No for over 10 ms"| disarm
    imuok -->|"Yes"| estimate["Integrate gyro rate and correct pitch with accelerometer"]
    estimate --> tilt{"Absolute pitch over 25 degrees?"}
    tilt -->|"Yes"| disarm
    tilt -->|"No"| armed{"Armed?"}
    armed -->|"No"| armcheck{"BOOT held 200 ms while pitch is within 5 degrees?"}
    armcheck -->|"No"| safeoff["Keep motors disabled"]
    armcheck -->|"Yes"| active["Enable balance control"]
    armed -->|"Yes"| active
    active --> encspeed["Decode encoder ticks and estimate wheel speed"]
    encspeed --> optionalpos["Position hold: disabled"]
    optionalpos --> optionalspd["Speed hold: disabled"]
    optionalspd --> angle["Angle reference = trim plus speed correction"]
    angle --> pid["Angle P, I, D calculation and output saturation"]
    pid --> signs["Apply balance sign and mix turn command"]
    signs --> pwm["Apply left and right motor signs and PWM"]
    safeoff --> schedule
    disarm --> schedule
  end

  imu -->|"I2C SDA 8, SCL 9"| sample
  encoders -->|"GPIO interrupts"| encspeed
  boot --> armcheck
  pwm -->|"PWM and enable"| driver

  subgraph network["Network dashboard and telemetry"]
    ap["Wi-Fi access point"]
    server["HTTP server task on core 0"]
    page["Browser dashboard"]
    drive["GET /drive"]
    stopapi["GET /stop"]
    json["GET /telemetry"]
    history["Browser keeps up to 240 samples"]
    csv["Download CSV in browser"]
    serial["Serial telemetry at 10 Hz"]
    ap --> server
    server -->|"GET /"| page
    page -->|"Poll every 100 ms"| json
    page -->|"Drive controls and stop via /drive"| drive
    page -->|"Optional stop endpoint"| stopapi
    history --> csv
  end

  esp --> ap
  drive -->|"Speed target and turn target"| active
  stopapi -->|"Zero remote target"| active
  active -->|"Telemetry snapshot every 100 ms"| json
  active -->|"Telemetry snapshot every 100 ms"| serial
  json --> history

  classDef hardware fill:#dedede,stroke:#666,color:#111
  classDef firmware fill:#dcecff,stroke:#3973ac,color:#111
  classDef control fill:#ffe4bd,stroke:#c77d11,color:#111
  classDef safety fill:#ffdede,stroke:#bd4242,color:#111
  classDef network fill:#e8ddff,stroke:#7854a5,color:#111
  class battery,wheels,imu,encoders,boot,esp,driver,motors hardware
  class setup,probe,calibrate,schedule,timing,sample,imuok,estimate,armed,armcheck,safeoff,encspeed,optionalpos,optionalspd firmware
  class active,angle,pid,signs,pwm control
  class fail,disarm,tilt safety
  class ap,server,page,drive,stopapi,json,history,csv,serial network
```

### $\color{cyan}{\text{Control flow အကျဉ်း}}$

- Startup တွင် IMU ကို I2C address `0x68` နှင့် `0x69` နှစ်ခုစလုံးဖြင့်စစ်ပြီး `WHO_AM_I` ကိုအတည်ပြုသည်။ မတွေ့ပါက motor outputs ပိတ်ထားပြီး `[IMU ERROR]` ကို ထပ်ခါပြသည်။ တွေ့ပါက စက်ငြိမ်နေစဉ် gyro bias ကို ၂ စက္ကန့်တွက်သည်။
- Main loop သည် `CONTROL_PERIOD_US=2000` ဖြင့် 500 Hz အလုပ်လုပ်သည်။ Loop ကြာချိန် 4 ms ကျော်ခြင်း၊ IMU ကို 10 ms ကျော်မဖတ်နိုင်ခြင်း၊ သို့မဟုတ် pitch က `MAX_TILT_DEG=25` ကျော်ခြင်းရှိလျှင် disarm လုပ်ပြီး motor မောင်းအားကိုပိတ်သည်။
- Arm လုပ်ရန် robot ကို မတ်မတ်ထားပြီး BOOT ခလုတ်ကို pitch ±5° အတွင်း အနည်းဆုံး 200 ms ဖိထားရသည်။ Angle loop သည် `ANGLE_TRIM_DEG` ကို reference အဖြစ်သုံးပြီး P/I/D output ကို ±100% တွင်ကန့်သတ်သည်။
- Encoder များကို interrupt ဖြင့်ဖတ်၍ wheel speed ကိုတွက်သည်။ သို့သော် `ENABLE_SPEED_HOLD=false` နှင့် `ENABLE_POSITION_HOLD=false` ဖြစ်သောကြောင့် speed နှင့် position PID များ angle reference ကို မပြောင်းလဲပါ။ Disarmed ဖြစ်နေစဉ်လည်း encoder speed telemetry ကို ဆက်ထုတ်ပြသည်။
- `/drive` မှ speed target လက်ခံနိုင်သော်လည်း speed hold ပိတ်ထားသရွေ့ forward/backward speed request သည် angle control output ကို မထိန်းချုပ်ပါ။ Turn request ကို balance output နှင့် motor များသို့ mix လုပ်ပေးသည်။ Dashboard က motor ကို arm လုပ်မပေးပါ။
- Wi-Fi server သည် core 0 ပေါ်တွင် သီးခြား task အဖြစ် run သည်။ Browser သည် `/telemetry` ကို 100 ms တိုင်းဖတ်၍ sample 240 (24 စက္ကန့်) အထိကို ယာယီသိမ်းပြီး CSV ဖိုင်အဖြစ် ဒေါင်းလုဒ်လုပ်သည်။ Firmware ဘက်တွင် CSV ဖိုင်ကို မသိမ်းပါ။

## $\color{red}{\text{Hardware နှင့် Pin များ}}$

- Board: ESP32-S3-DevKitC-1 (N16R8၊ PlatformIO တွင် `esp32-s3-devkitc-1` profile နှင့် N16R8 memory setting ကို override လုပ်ထားသည်)
- IMU: MPU-9250 သို့မဟုတ် MPU-6500 (I2C)
- Motor driver: BTS7960 နှစ်ခု၊ encoder ပါ left/right DC gear motor များ
- USB: native USB CDC ကို boot တွင် ဖွင့်ထားသဖြင့် Serial Monitor အတွက် ESP32-S3 native USB port ကို သုံးနိုင်သည်

| ပစ္စည်း / signal | ESP32-S3 ချိတ်ဆက်မှု |
|---|---|
| MPU SDA / SCL | GPIO 8 / GPIO 9 |
| Right motor (M1) RPWM / LPWM / REN / LEN | GPIO 4 / 5 / 6 / 7 |
| Right encoder A / B | GPIO 10 / 11 |
| Left motor (M2) RPWM / LPWM / REN / LEN | GPIO 42 / 41 / 1 / 2 |
| Left encoder A / B | GPIO 12 / 13 |
| Arm button | BOOT ခလုတ်၊ GPIO 0 |

Pin အပြည့်အစုံ၊ polarity၊ IMU axis နှင့် controller setting များကို [robot_config.h](./esp32_self_balancing/include/robot_config.h) တွင်ထားသည်။ Battery နှင့် motor power ကို ESP32 ၏ 3.3 V pin မှ မပေးပါနှင့်။ Battery နှင့် ESP32 ကို သီးခြား supply ဖြင့်ပေးပြီး ground ကိုဆက်ပါ။ Wiring မပြောင်းမီ board နှင့် driver pin များကို တိုက်စစ်ပါ။

## $\color{red}{\text{Build, Upload နှင့် Serial Monitor}}$

Board, framework, flash နှင့် USB setting များကို [platformio.ini](./esp32_self_balancing/platformio.ini) တွင်သတ်မှတ်ထားသည်။ Repo root မှ PlatformIO command များ:

```bash
pio run -d esp32_self_balancing
pio run -d esp32_self_balancing -t upload
pio device monitor -d esp32_self_balancing -b 115200
```

Serial Monitor ဖွင့်ခြင်းက board ကို reset သို့မဟုတ် disarm လုပ်နိုင်သည်။ Monitor မဖွင့်မီ robot ကိုလုံခြုံအောင်ထားပါ။

## $\color{red}{\text{Wi-Fi Dashboard နှင့် Telemetry}}$

1. [robot_config.h](./esp32_self_balancing/include/robot_config.h) ရှိ `ROBOT_AP_PASSWORD` ကို ကိုယ်ပိုင်စကားဝှက် (၈ လုံးအထက်) ဖြင့်ပြင်ပြီး firmware ကို upload လုပ်ပါ။
2. Laptop ကို robot ၏ `Penguin` Wi-Fi network သို့ချိတ်ပါ။ Firmware ကပြသော AP address ကို browser တွင်ဖွင့်ပါ။ Default address သည် `http://192.168.4.1/` ဖြစ်သည်။
3. Dashboard တွင် Position PID, Speed PID, Angle PID, position/speed/pitch နှင့် motor PWM plots များကိုကြည့်နိုင်သည်။ **Download CSV** သည် browser တွင်စုထားသော နောက်ဆုံး 240 sample (24 စက္ကန့်) ကိုဒေါင်းလုဒ်လုပ်သည်။
4. Drive controls ကို screen button သို့မဟုတ် arrow keys / `W` `A` `S` `D` ဖြင့်သုံးနိုင်သည်။ Button လွှတ်လျှင် သို့မဟုတ် window focus ပျောက်လျှင် browser က `/drive?v=0&t=0` ပို့ပြီး ရပ်စေသည်။ `/stop` endpoint ကိုလည်း တိုက်ရိုက်ခေါ်နိုင်သည်။ Robot ကို physical BOOT ခလုတ်ဖြင့် အရင်တင် arm လုပ်ရသည်။

Angle loop equation နှင့် telemetry အဓိပ္ပာယ်အတွက် [control.md](./esp32_self_balancing/control.md) ကိုကြည့်ပါ။ IMU တပ်ဆင်မှုနှင့် startup gyro calibration အတွက် [gyro.md](./esp32_self_balancing/gyro.md) ကိုကြည့်ပါ။ COM တွက်ချက်ခြင်းအတွက် [com_calcullating_guide.md](./esp32_self_balancing/com_calcullating_guide.md) ကိုကြည့်ပါ။

### $\color{cyan}{\text{Linux မှာ တည်ငြိမ်သော USB device name သတ်မှတ်ခြင်း}}$

Linux က ESP32-S3 ကို reset လုပ်တိုင်း `/dev/ttyACM0` နံပါတ် ပြောင်းနိုင်သည်။ [99-penguin-bot.rules](./esp32_self_balancing/udev/99-penguin-bot.rules) သည် Espressif USB-JTAG/Serial device ၏ USB ID နှင့် serial number ကို match လုပ်ပြီး `/dev/penguin_bot` symlink ဖန်တီးပေးသည်။ Rule ထဲက serial `F8:5B:1B:8E:B7:60` သည် လက်ရှိစက်အတွက်သာဖြစ်သဖြင့် အခြား board အတွက် သင့် board ၏ serial ဖြင့် ပြင်ပါ။

Repo root မှ rule ကို install လုပ်ပြီး reload လုပ်ပါ:

```bash
sudo install -D -m 0644 esp32_self_balancing/udev/99-penguin-bot.rules /etc/udev/rules.d/99-penguin-bot.rules
sudo udevadm control --reload-rules
sudo udevadm trigger --action=add --subsystem-match=tty
ls -l /dev/penguin_bot
```

Rule မတပ်ဆင်ရသေးလျှင် ESP32 ၏ `/dev/serial/by-id/` symlink ကို port အဖြစ်ပေးနိုင်သည်။

### $\color{cyan}{\text{Serial log သိမ်းခြင်း}}$

Serial log ကို `~/Desktop/balancing_log/balance_YYYYMMDD_HHMMSS.log` အဖြစ်သိမ်းရန်:

```bash
bash esp32_self_balancing/capture_balance_log.sh /dev/penguin_bot
```

Script က port မပေးလျှင် `/dev/penguin_bot` ကို အလိုအလျောက်သုံးမည်ဖြစ်ပြီး မစမီ `YES` ဖြင့်အတည်ပြုခိုင်းမည်။ Serial Monitor ဖွင့်ခြင်းက ESP32 ကို reset/disarm လုပ်နိုင်သဖြင့် robot ကို လုံခြုံအောင်ထားပြီးမှ ချိတ်ပါ။

## $\color{red}{\text{Arm လုပ်ခြင်းနှင့် အခြေအနေ}}$

Serial Monitor မှာ `armed=0` သို့မဟုတ် `armed=1` ကို 100 ms တိုင်း ပြသည်။ မောင်းမီ သီးခြား manual calibration မလိုပါ။ Firmware စတင်တိုင်း IMU ကိုတွေ့ပြီးနောက် ၂ စက္ကန့် gyro calibration ကို အလိုအလျောက်လုပ်သဖြင့် ထိုအချိန်တွင် စက်ကို မတ်မတ်၊ လုံးဝငြိမ်ငြိမ်ထားပါ။ `Ready. Hold BOOT while upright for 200 ms to arm.` ပေါ်မှ BOOT ခလုတ်ကို pitch ±5° အတွင်း အနည်းဆုံး 200 ms ဖိပါ။ GPIO0 သည် boot-strap pin ဖြစ်သဖြင့် reset သို့မဟုတ် power-on လုပ်ချိန်တွင် မဖိပါနှင့်။

| အခြေအနေ | အဓိပ္ပာယ် |
|---|---|
| `armed=0` | စတင်ချိန်နှင့် disarm ပြီးနောက် ပုံမှန်အခြေအနေ။ Balance motor control ပိတ်ထားသည်။ |
| `armed=1` | Balance controller က IMU ကိုဖတ်ကာ motor output ကို ထိန်းချုပ်နေသည်။ |

Pitch က 25° ကျော်ခြင်း၊ IMU ဖတ်မရခြင်း သို့မဟုတ် control loop နောက်ကျခြင်းဖြစ်ပါက firmware က disarm လုပ်ပြီး motor output များကိုပိတ်သည်။ ပြန် arm လုပ်ရန် စက်ကိုမတ်မတ်ထားပြီး BOOT ခလုတ်ကို ထပ်ဖိပါ။

## $\color{red}{\text{လုံခြုံရေး}}$

ပထမ power စမ်းသပ်ချိန် ဘီးများကို မြှောက်ထားပြီး လက်လှမ်းမီသော physical power cutoff ထားပါ။ Arm မလုပ်မီ calibration ပြီးဆုံးကြောင်းစောင့်ပါ။ `armed=1` ဖြစ်ခြင်းသည် motor များက ပြင်ဆင်ထိန်းချုပ်နေသည်ဟုသာဆိုလိုပြီး စက်တည်ငြိမ်သည်ဟု အာမမခံပါ။ ရှေ့သို့စောင်းလျှင် ဘီးနှစ်ဘီးက စက်အောက်သို့ရွေ့ကြောင်း စစ်ပါ။ တုံ့ပြန်မှုမှားလျှင် switch ဖြင့် ချက်ချင်းရပ်ပါ။ Sustained PWM saturation သို့မဟုတ် လဲကျမည့်အခြေအနေတွေ့လျှင် ပါဝါဖြတ်ပါ။ Web control သည် authentication မပါသဖြင့် AP စကားဝှက်ကို မမျှဝေပါနှင့်။

## $\color{red}{\text{ဆက်စပ် စာတမ်းများ}}$

- [Control loop နှင့် telemetry လမ်းညွှန်](./esp32_self_balancing/control.md)
- [Motor bandwidth စမ်းသပ်ခြင်းနှင့် MCU update rate ရွေးချယ်ခြင်း](./esp32_self_balancing/motor_bandwidth_test.md)
- [Angle-loop plant model နှင့် transfer function](./esp32_self_balancing/control_details_design.md)
- [IMU နှင့် gyro calibration လမ်းညွှန်](./esp32_self_balancing/gyro.md)
- [COM တွက်ချက်ခြင်းလမ်းညွှန်](./esp32_self_balancing/com_calcullating_guide.md)
- [Hardware စစ်ဆေးခြင်းနှင့် tuning roadmap](./esp32_self_balancing/to_do.md)

References:
- [Firmware implementation](./esp32_self_balancing/src/main.cpp)
- [Firmware configuration](./esp32_self_balancing/include/robot_config.h)
- [PlatformIO configuration](./esp32_self_balancing/platformio.ini)
- [udev rule](./esp32_self_balancing/udev/99-penguin-bot.rules)
- [Serial log capture script](./esp32_self_balancing/capture_balance_log.sh)
- [PlatformIO Espressif 32 v6.10.0 release](https://github.com/platformio/platform-espressif32/releases/tag/v6.10.0)
- [Espressif ESP32-S3 GPIO လမ်းညွှန်](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-reference/peripherals/gpio.html)
- [Arduino ESP32 USB CDC လမ်းညွှန်](https://docs.espressif.com/projects/arduino-esp32/en/latest/tutorials/cdc_dfu_flash.html)
