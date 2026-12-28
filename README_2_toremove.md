

## $\color{red}{\text{ESP32 ကိုယ်တိုင် ဟန်ချက်ထိန်းခြင်း PlatformIO}}$

`esp32_self_balancing/` သည် ESP32-S3 N16R8 (WROOM-1, 16 MB QIO flash နှင့် 8 MB OPI PSRAM), MPU-9250/6500, BTS7960 driver နှင့် encoder motor များအတွက် သီးခြား PlatformIO firmware ဖြစ်သည်။ PlatformIO သည် S3 DevKitC-1 board profile ကိုသုံးပြီး N16R8 memory settings ကို override လုပ်ထားသည်။ USB CDC on boot ကိုဖွင့်ထားသောကြောင့် ESP32-S3 native USB port ကို Serial Monitor အတွက် သုံးနိုင်သည်။ 500 Hz balance controller ကို ESP32 ပေါ်တွင် တိုက်ရိုက် run သည်။ Balance အတွက် ROS မလိုပါ။ စတင်ချိန် gyro calibration နှင့် IMU ပြင်ဆင်ပုံကို [gyro.md](./esp32_self_balancing/gyro.md) တွင်၊ browser မှ မောင်းနှင်ပုံကို [control.md](./esp32_self_balancing/control.md) တွင်ဖော်ပြထားသည်။ အထက်ပါ micro-ROS sketch သည် differential-drive controller သီးခြားဖြစ်ပြီး ဟန်ချက်ထိန်းမပေးပါ။

Repo root မှ build၊ upload နှင့် serial log ကြည့်ရန်:

```bash
pio run -d esp32_self_balancing
pio run -d esp32_self_balancing -t upload
pio device monitor -d esp32_self_balancing -b 115200
```

### $\color{cyan}{\text{Linux မှာ တည်ငြိမ်သော USB device name သတ်မှတ်ခြင်း}}$

Linux က ESP32-S3 ကို reset လုပ်တိုင်း `/dev/ttyACM0` နံပါတ် ပြောင်းနိုင်သည်။ အောက်ပါ udev rule သည် ချိတ်ထားသော Espressif USB-JTAG/Serial device ၏ USB ID နှင့် serial number ကို match လုပ်ပြီး `/dev/penguin_bot` symlink ဖန်တီးပေးသည်။ ESP32 serial number သည် စက်တစ်လုံးချင်းစီအလိုက် ကွဲပြားသည်။ ဤ rule သည် ယခုစက်၏ serial `F8:5B:1B:8E:B7:60` အတွက်သာ ဖြစ်သည်။

Repo root မှ rule ကို install လုပ်ပြီး reload လုပ်ပါ။ လက်ရှိစက်ပေါ် rule ချက်ချင်းသက်ရောက်ရန် `ttyACM0` ကို အောက်ပါ trigger command တွင်အသုံးပြုထားသည်။ Device အမည်ကွဲလျှင် `ls /sys/class/tty/` မှ လက်ရှိ `ttyACM*` အမည်ကိုသုံးပါ။

```bash
sudo rm -f /etc/udev/rules.d/99-esp32-balancer.rules /etc/udev/rules.d/99-pengunbot.rules
sudo install -D -m 0644 esp32_self_balancing/udev/99-penguin-bot.rules /etc/udev/rules.d/99-penguin-bot.rules
sudo udevadm control --reload-rules
sudo udevadm trigger --action=add --subsystem-match=tty --sysname-match=ttyACM0
ls -l /dev/penguin_bot
```

Serial monitor ဖွင့်ခြင်းက ESP32 ကို reset/disarm လုပ်နိုင်သည်။ Robot ကို disarm လုပ်ပြီး လုံခြုံအောင်ထားမှ monitor ချိတ်ပါ။ Log ရယူရန်:

```bash
bash esp32_self_balancing/capture_balance_log.sh /dev/penguin_bot
```

Rule မတပ်ဆင်ရသေးလျှင်လည်း ESP32 ၏ `/dev/serial/by-id/` symlink ကို port အဖြစ်ပေးနိုင်သည်။

`esp32_self_balancing/include/robot_config.h` ရှိ default pin များ:

| Signal | ESP32-S3-DevKitC-1 GPIO |
|---|---:|
| MPU SDA / SCL | 8 / 9 |
| M1 left RPWM / LPWM / REN / LEN | 4 / 5 / 6 / 7 |
| M1 left encoder A / B | 10 / 11 |
| M2 right RPWM / LPWM / REN / LEN | 42 / 41 / 1 / 2 |
| M2 right encoder A / B | 12 / 13 |
| Arm button | BOOT (GPIO 0) |

အောက်ပါ pin map အတိုင်း driver, encoder နှင့် MPU ကို ပြန်ဝါယာချိတ်ပါ။ ESP32-S3 မှာ GPIO19/20 ကို USB အတွက်၊ GPIO26–37 ကို flash/PSRAM အတွက် သုံးနိုင်သောကြောင့် ဒီ project pin map မှာ မသုံးထားပါ။ Encoder signal များသည် 3.3 V logic ဖြစ်ရမည်။ Battery မချိတ်မီ `robot_config.h` နှင့် wiring ကို တိုက်စစ်ပါ။ ပထမ power စမ်းသပ်ရာတွင် ဘီးများကို မြှောက်ထားပါ။ Battery pack ကို ESP32 သို့ တိုက်ရိုက်မချိတ်ပါနှင့်။ GPIO0 က BOOT strap ဖြစ်သောကြောင့် power ပေးချိန်တွင် BOOT ခလုတ်ကို မဖိပါနှင့်; firmware စတင်ပြီးနောက် စက်ကိုမတ်မတ်ထားကာ arm လုပ်ရန် ဖိပါ။

### $\color{cyan}{\text{armed status အဓိပ္ပာယ်}}$

Serial Monitor မှာ `armed=0` သို့မဟုတ် `armed=1` ကို 100 ms တိုင်း ပြသည်။ ဒီ status သည် motor driver ကို balance control အတွက် ဖွင့်ထားခြင်း ရှိ/မရှိကို ပြသည်။ `armed=1` ဖြစ်တာက motor ကို ဆက်တိုက်လှည့်ခိုင်းခြင်း မဟုတ်ပါ။ စက်မတ်မတ်ရှိနေချိန်မှာ correction လိုအပ်မှုနည်းလျှင် ဘီးများ ရပ်နေနိုင်သည်။

| Status | အဓိပ္ပာယ် |
|---|---|
| `armed=0` | စတင်ချိန်တွင် ပုံမှန်အခြေအနေဖြစ်သည်။ Balance motor control ပိတ်ထားသည်။ |
| `armed=1` | စက်ကို arm လုပ်ပြီး balance controller က IMU ကိုဖတ်ကာ motor output ကို ထိန်းချုပ်နေသည်။ |

မောင်းမီ သီးခြား manual IMU calibration မလိုပါ။ Firmware စတင်တိုင်း IMU ကိုတွေ့ပြီးနောက် ၂ စက္ကန့် gyro calibration ကို အလိုအလျောက်လုပ်သည်။ ထိုအချိန်တွင် စက်ကို မတ်မတ်၊ လုံးဝငြိမ်ငြိမ်ထားပါ။ စက်ကိုရွှေ့ထားလျှင် gyro zero point မှားနိုင်ပြီး balance မတည်ငြိမ်နိုင်သည်။ Calibration ပြီး၍ Serial Monitor မှာ `Ready. Hold BOOT while upright for 200 ms to arm.` ပေါ်လာမှ arm လုပ်ပါ။ Pitch သည် `ARM_WINDOW_DEG` သတ်မှတ်ချက်အရ ±5° အတွင်းရှိချိန် ESP32-S3 DevKitC-1 ရဲ့ BOOT ခလုတ် (GPIO0) ကို အနည်းဆုံး 200 ms ဖိထားပါ။ ခလုတ်ကိုလွှတ်ပြီးနောက်လည်း arm အနေအထား ဆက်ရှိနေမည်။ GPIO0 က boot-strap pin ဖြစ်သောကြောင့် reset သို့မဟုတ် power-on လုပ်ချိန်တွင် ခလုတ်ကို မဖိပါနှင့်။

Pitch က `MAX_TILT_DEG` ဖြစ်သော 25° ကိုကျော်သွားခြင်း၊ IMU ဖတ်မရခြင်း၊ သို့မဟုတ် control loop နောက်ကျခြင်းဖြစ်ပါက firmware က disarm လုပ်ပြီး motor output များကို ပိတ်သည်။ အဲဒီနောက် ပြန် arm လုပ်ရန် စက်ကို မတ်မတ်ထားပြီး BOOT ခလုတ်ကို ထပ်ဖိပါ။ IMU မတွေ့ပါက `armed` status မထွက်ဘဲ `[IMU ERROR]` စာသားများကို ထပ်ခါပြမည်။

ပထမဆုံး power စမ်းသပ်ရာတွင် စက်ကို stand ပေါ်ခိုင်ခိုင်ထား၍ ဘီးများကို မြေပြင်မှ လွတ်နေစေပါ။ Battery switch ကို လက်လှမ်းမီရာတွင်ထားပါ။ ရှေ့သို့စောင်းလျှင် ဘီးနှစ်ဘီးက စက်အောက်သို့ ရွေ့ကြောင်း စစ်ပါ။ တုံ့ပြန်မှုမှားလျှင် switch ဖြင့် ချက်ချင်းရပ်ပါ။ ဆောင်းပါးပါ gain များသည် စတင်ချိန်ညှိရန်သာဖြစ်ပြီး တူညီသော performance ကို အာမမခံပါ။ ကိုယ့်စက်ပေါ်တွင် tune လုပ်ပါ။ တည်ငြိမ်စွာထိန်းနိုင်ပြီး cutoff မှန်ကန်ကြောင်း မစစ်ရသေးခင် လဲကျစမ်းခြင်း၊ ခုန်ချခြင်းနှင့် အမြန်နှုန်းမြင့်စမ်းခြင်း မလုပ်ပါနှင့်။

References:
- [Build Mode စက်ပုံစံနှင့် control loop](https://build-mode-ak.com/esp32-self-balancing-robot/)
- [Build Mode wiring schematic PDF](https://build-mode-ak.com/wp-content/uploads/2026/11/esp32-self-balancing-robot-wiring-schematic.pdf)
- [PlatformIO Espressif 32 v6.10.0 release](https://github.com/platformio/platform-espressif32/releases/tag/v6.10.0)
- [Espressif ESP32-S3 GPIO လမ်းညွှန်](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-reference/peripherals/gpio.html)
- [Arduino ESP32 module နှင့် PSRAM setting များ](https://docs.espressif.com/projects/arduino-esp32/en/latest/troubleshooting.html)
- [Arduino ESP32 USB CDC နှင့် Serial output လမ်းညွှန်](https://docs.espressif.com/projects/arduino-esp32/en/latest/tutorials/cdc_dfu_flash.html)

### References

- [micro_ros_arduino official repository](https://github.com/micro-ROS/micro_ros_arduino): supported boards, Wi-Fi transport examples, and release compatibility.
- [micro-ROS setup and Agent sources](https://github.com/micro-ROS/micro_ros_setup).


+X အပေါ်ဘက်
+Y စက်ရဲ့ ရှေ့ဘက်
+Z စက်ရဲ့ ဘယ်ဘက်၊ ဘီးဝင်ရိုးတစ်လျှောက်
