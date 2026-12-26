# $\color{#00c853}{\text{IMU နှင့် gyro calibration လမ်းညွှန်}}$

ဤလမ်းညွှန်သည် `esp32_self_balancing/` firmware တွင် MPU-9250/6500 ကိုတပ်ဆင်ခြင်း၊ startup gyro calibration နှင့် sensor အခြေခံစစ်ဆေးခြင်းကို ဖော်ပြသည်။ Control loop နှင့် tuning အကြောင်းကို [control.md](./control.md) တွင် ဆက်လက်ဖတ်ပါ။

## $\color{red}{\text{မောင်းမီ calibration လိုအပ်ချက်}}$

သီးခြား manual calibration မလိုပါ။ Firmware စတင်တိုင်း IMU ကိုစစ်ဆေးပြီး ၂ စက္ကန့်ကြာ gyro bias calibration ကို အလိုအလျောက်လုပ်သည်။ လုပ်ဆောင်ပုံမှာ:

1. MPU ကိုတွေ့ပြီးနောက် gyro နှင့် accelerometer ကို firmware က configure လုပ်သည်။
2. Gyro ၏ pitch ဝင်ရိုးကို 1,000 ကြိမ်ဖတ်သည်။ ဖတ်ချက်တစ်ခုနှင့်တစ်ခုကြား 2 ms နားသောကြောင့် စုစုပေါင်း ၂ စက္ကန့်ခန့်ကြာသည်။
3. ဖတ်ချက်များ၏ ပျမ်းမျှကို `gyroBiasPitch` အဖြစ် သိမ်းသည်။
4. Balance control လည်ပတ်ချိန်တွင် ဖတ်ရသော gyro တန်ဖိုးမှ ဒီ bias ကိုနုတ်ပြီး စက်မလှုပ်သည့်အခါ လည်နှုန်းကို သုညနားရောက်အောင် ပြင်ဆင်သည်။

Calibration အတွင်း စက်ကို မတ်မတ်နှင့် လုံးဝငြိမ်ငြိမ်ထားပါ။ အဲဒီအချိန် စက်လှုပ်ခြင်းက သိမ်းထားသော bias ကိုမှားစေနိုင်ပြီး balance ထိန်းချုပ်မှု မတည်ငြိမ်စေနိုင်သည်။

Calibration ပြီးလျှင် Serial Monitor တွင် `Ready. Hold BOOT while upright for 200 ms to arm.` ပေါ်လာမည်။ ထိုအချိန် စက်ကို မတ်မတ်ထားပြီး BOOT (GPIO 0) ကို အနည်းဆုံး 200 ms ဖိကာ arm လုပ်ပါ။ Reset သို့မဟုတ် power-on လုပ်ချိန်တွင် BOOT ကို မဖိပါနှင့်။

စက်ကို reboot လုပ်တိုင်း calibration ပြန်လုပ်သည်။ ဤလုပ်ငန်းစဉ်သည် gyro bias ကိုသာ ခန့်မှန်းပြီး MPU ၏ mounting angle သို့မဟုတ် accelerometer bias ကို အလိုအလျောက်ပြင်ဆင်ပေးခြင်းမဟုတ်ပါ။ စက်မတ်မတ်ထားသော်လည်း pitch အမြဲတမ်း offset ရှိပါက `robot_config.h` ရှိ IMU direction နှင့် `ANGLE_TRIM_DEG` ကို စစ်ဆေးပါ။

## $\color{red}{\text{ဝါယာနှင့် တပ်ဆင်မှု}}$

| MPU signal | ESP32-S3-DevKitC-1 GPIO |
|---|---:|
| VCC | 3.3 V |
| GND | GND |
| SDA | 8 |
| SCL | 9 |
| AD0 | LOW: `0x68`; HIGH: `0x69` |

IMU board ကို robot frame ပေါ် ခိုင်ခိုင်တပ်ပါ။ Default orientation သည် `robot_config.h` ရှိ `IMU_FORWARD_IS_X=false` နှင့် `IMU_FORWARD_AXIS_SIGN=-1` တန်ဖိုးများနှင့် ကိုက်ညီရမည်။ Board ၏ +Z ဘက်သည် အပေါ်သို့၊ +Y ဘက်သည် robot ၏ နောက်ဘက်သို့ ဦးတည်ရမည်။ အခြား orientation သုံးပါက axis setting များကို ပြင်ရန်လိုသည်။

## $\color{red}{\text{စတင်ချိန် စစ်ဆေးခြင်း}}$

ESP32 ကို USB-ээр ချိတ်ပြီး firmware ကိုစတင်ပါ။ IMU မတွေ့ပါက `[IMU ERROR]` ပေါ်မည်၊ motor output ပိတ်ထားမည်။ 3.3 V, GND, SDA/SCL နှင့် AD0/address ကိုစစ်ပါ။ `Ready...` မပေါ်မချင်း arm မလုပ်ပါနှင့်။

ပထမဆုံး စမ်းသပ်ချိန် ဘီးများကို မြှောက်ထားပြီး physical power switch ကို လက်လှမ်းမီရာတွင်ထားပါ။ စက်ကို ရှေ့သို့ အနည်းငယ်စောင်းရာတွင် ဘီးများက ကိုယ်ထည်အောက်ဘက်သို့ လှည့်တုံ့ပြန်ကြောင်း စစ်ပါ။ တုံ့ပြန်မှုမှားလျှင် ချက်ချင်း disarm လုပ်ပြီး motor direction နှင့် IMU axis setting များကို စစ်ဆေးပါ။

## $\color{red}{\text{MPU-6500 သို့မဟုတ် BNO085 ရွေးချယ်ခြင်း}}$

လက်ရှိ firmware နှင့် စမ်းသပ်တည်ငြိမ်အောင်လုပ်နေစဉ် MPU-6500 ကို ဆက်သုံးပါ။ Firmware သည် MPU register များကို တိုက်ရိုက်ဖတ်ပြီး raw gyro နှင့် accelerometer တန်ဖိုးများကို 500 Hz balance loop ထဲတွင် အသုံးပြုသည်။

BNO085 သည် onboard sensor fusion နှင့် calibrated angular velocity/orientation ကို ပေးနိုင်သော်လည်း လက်ရှိ MPU register ဖတ်သည့် code နှင့် တိုက်ရိုက်အစားထိုး၍မရပါ။ BNO085 အတွက် sensor initialization၊ data reading နှင့် control input ကို ပြောင်းရေးရမည်။ Fused orientation တွင် processing delay ပါနိုင်သောကြောင့် 500 Hz balance loop အတွက် timing ကို စစ်ဆေးပြီး stand ပေါ်တွင် သေချာစမ်းသပ်ရန်လိုသည်။ Onboard fusion ကို စမ်းသပ်လိုပြီး firmware ပြင်ဆင်ရန် အသင့်ဖြစ်မှ BNO085 ကို စဉ်းစားပါ။

BNO085 သုံးသော်လည်း IMU ကို မှန်ကန်သောဦးတည်ချက်ဖြင့် ခိုင်ခိုင်တပ်ရန်နှင့် startup calibration အတွင်း စက်ကို ငြိမ်ငြိမ်ထားရန် လိုအပ်သည်။

References:
- [MPU-9250/6500 register နှင့် calibration implementation](./src/main.cpp)
- [Robot pin နှင့် IMU axis configuration](./include/robot_config.h)
- [CEVA BNO08X datasheet: sensor fusion နှင့် latency](https://www.ceva-dsp.com/wp-content/uploads/2019/10/BNO080_085-Datasheet.pdf)
- [TDK InvenSense MPU-6500 product information](https://www.invensense.tdk.com/en-us/products/inertial-sensors/mpu-6500)
