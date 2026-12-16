# $\color{#00c853}{\text{Self balancing controller လမ်းညွှန်}}$

ဒီစာတမ်းသည် `esp32_self_balancing/src/main.cpp` ရှိ control loop များ၊ gain များနှင့် tuning လုပ်စဉ် လိုက်နာရန်အချက်များကို ရှင်းပြသည်။ PID gain များကို [robot_config.h](./include/robot_config.h) တွင် ပြင်ဆင်နိုင်သည်။

## $\color{red}{\text{Control loop အဆင့်များ}}$

Controller သည် loop ၃ ဆင့်ကို အပြင်ဘက်မှ အတွင်းဘက်သို့ ဆက်ထားသည်။ Angle loop သည် အမြဲအလုပ်လုပ်ပြီး speed နှင့် position loop များကို သီးခြားဖွင့်/ပိတ်နိုင်သည်။ လက်ရှိတွင် speed hold ဖွင့်ထားပြီး position hold ပိတ်ထားသည်။ ထို့ကြောင့် push ကြောင့်ဖြစ်သော speed ကို လျှော့ပေးသော်လည်း စတင်နေရာသို့ ပြန်မရွေ့ပါ။

| Loop | အကြိမ်နှုန်း | Input | PID output | လက်ရှိအခြေအနေ |
|---|---:|---|---|---|
| Position | 20 Hz | စတင်နေရာမှ ရွေ့သည့်အကွာအဝေး `positionM` | `targetSpeed` (m/s) | `ENABLE_POSITION_HOLD=true` ဖြစ်မှ လည်ပတ်သည် (လက်ရှိပိတ်ထားသည်) |
| Wheel speed | 100 Hz | `targetSpeed - speedMps` | `speedAngleOffset` (ဒီဂရီ) | `ENABLE_SPEED_HOLD=true` ဖြစ်မှ လည်ပတ်သည် (လက်ရှိဖွင့်ထားသည်) |
| Tilt angle | 500 Hz | `pitchDeg - angleRef` နှင့် gyro rate | Motor output (%) | အမြဲလည်ပတ်သည် |

ဤနှုန်းများသည် firmware တွင် သတ်မှတ်ထားသောနှုန်းများဖြစ်ပြီး runtime တိုင်းတာချက်မဟုတ်ပါ။ Angle loop သည် 2 ms တစ်ကြိမ် (500 Hz)၊ speed loop သည် 10 ms တစ်ကြိမ် (100 Hz)၊ position loop သည် ဖွင့်ထားမှ 50 ms တစ်ကြိမ် (20 Hz) လည်ပတ်သည်။ Serial telemetry ကို 100 ms တစ်ကြိမ် (10 Hz) ထုတ်ပေးသည်။

Position PID သည် arm လုပ်ချိန်တွင် သတ်မှတ်သောနေရာသို့ ပြန်ရောက်စေရန် speed target ထုတ်ပေးသည်။ Speed PID သည် speed error ကို angle reference ပြောင်းလဲမှုအဖြစ် ပြောင်းပေးသည်။ Angle PID သည် pitch ကို angle reference နားတွင်ထိန်းရန် BTS7960 motor များကို မောင်းနှင်သည်။

## $\color{red}{\text{Robot AP သို့ laptop ချိတ်၍ မောင်းနှင်ခြင်း}}$

Firmware သည် AP mode ဖြင့် `ROBOT_AP_SSID="Penguin"` network ကို robot ပေါ်မှာ တိုက်ရိုက်ဖန်တီးသည်။ `robot_config.h` ထဲရှိ `ROBOT_AP_PASSWORD` ကို ကိုယ့်စကားဝှက်ဖြင့် ပြင်ပါ။ Password သည် အနည်းဆုံး 8 characters ရှိရမည်။ Laptop ၏ Wi-Fi စာရင်းမှ `Penguin` ကိုရွေး၍ ထိုစကားဝှက်ဖြင့် ချိတ်ပါ။ Router မလိုပါ။

Robot ၏ AP IP သည် `192.168.4.1` ဖြစ်သည်။ Browser မှာ `http://192.168.4.1/` ကိုဖွင့်ပါ။ လက်ရှိ web ခလုတ်များသည် forward/backward target `1.0 m/s` ပေးပြီး `REMOTE_MAX_SPEED_MPS` ဖြင့် ကန့်သတ်သည်။ ဘယ်/ညာလှည့်ရန် `10 degree/s` အထိ ခလုတ်များနှင့် arrow key သို့မဟုတ် `W A S D` ကိုသုံးနိုင်သည်။ ခလုတ်လွှတ်သည့်အခါ speed နှင့် turn target သုညသို့ပြန်ပို့သည်။ Command အသစ်မရောက်ဘဲ 400 ms ကျော်ပါက firmware က target နှစ်ခုလုံးကို သုညထားသည်။ `1.0 m/s` သည် မြန်သော target ဖြစ်သောကြောင့် robot ကို မြှောက်ထားပြီးစမ်းကာ လက်တွေ့စမ်းသပ်ရာတွင် `REMOTE_MAX_SPEED_MPS` ကို နိမ့်သည့်တန်ဖိုးမှ စတင်ပါ။

Web control က robot ကို arm မလုပ်ပါ။ IMU calibration ပြီးပြီး Serial Monitor မှာ ready message ပေါ်မှသာ BOOT ခလုတ်ဖြင့် ကိုယ်တိုင် arm လုပ်ပါ။ Web page သည် authentication မပါသောကြောင့် robot ၏ AP password ကို အခြားသူများနှင့် မမျှဝေပါနှင့်။ ပထမ remote drive စမ်းသပ်မှုများတွင် ဘီးများကို မြှောက်ထားပြီး power switch ကို လက်လှမ်းမီရာတွင်ထားပါ။

## $\color{red}{\text{PID term နှင့် လက်ရှိ gain များ}}$

| PID | Proportional | Integral | Derivative | Output ကန့်သတ်ချက် |
|---|---|---|---|---|
| Angle | `ANGLE_KP=15` | `ANGLE_KI=0` (initial tuning) | `ANGLE_KD=0.36`၊ gyro rate မှတွက်သည် | ±100%; integral ±`ANGLE_I_LIMIT_PCT` (30%) |
| Speed | `SPEED_KP=3.0` | `SPEED_KI=0.5` | `SPEED_KD=0.08`၊ speed ပြောင်းလဲနှုန်းကို low-pass filter လုပ်သည် | angle offset ±`SPEED_ANGLE_LIMIT_DEG` (2°); integral ±`SPEED_I_LIMIT_DEG` (1°) |
| Position | `POSITION_KP=1.5` | `POSITION_KI=0.05` | `POSITION_KD=0.02`၊ speed ကို position error ၏ derivative အဖြစ်သုံးသည် | target speed ±`MAX_SPEED_MPS` (0.10 m/s); integral ±`POSITION_I_LIMIT_MPS` (0.05 m/s) |

Angle နှင့် speed loop များတွင် output saturation ဖြစ်ချိန် integral ပိုတက်မသွားစေရန် anti-windup ပါသည်။ ပထမဆုံး angle-loop tuning အတွင်း `ANGLE_KI=0` ထားပြီး P/D response တည်ငြိမ်မှသာ I ကို သေးငယ်သောတန်ဖိုးဖြင့် စတင်ပါ။ Derivative term သည် sensor noise ကို တိုက်ရိုက်မချဲ့စေရန် speed derivative အတွက် `SPEED_D_FILTER_TAU_S` filter ကို သုံးသည်။ ဤ gain များသည် စက်တစ်လုံးချင်းအတွက် အတည်ပြုပြီးသား tuning မဟုတ်ပါ။

## $\color{red}{\text{အကြံပြု tuning အစီအစဉ်}}$

1. စမ်းသပ်ရာတွင် ဘီးများကို မြှောက်ထားပါ သို့မဟုတ် frame ကို restraint လုပ်ပါ။ Battery ဖြတ်ခလုတ်ကို လက်လှမ်းမီရာတွင်ထားပါ။ Battery ကို အပေါ်ဆုံးတွင်မတပ်ဘဲ ဘီးဝင်ရိုးနား၊ အလယ်နှင့်နိမ့်သောနေရာတွင် ခိုင်မြဲစွာတပ်ပါ။
2. IMU orientation ကိုအရင်စစ်ပါ။ လက်ရှိ mapping သည် IMU ကို အလျားလိုက်ထားပြီး `+Z` အပေါ်၊ `+X` စက်ရှေ့ဟု ယူဆသည်။ `+Y` စက်ရှေ့ဖြစ်လျှင် `IMU_FORWARD_IS_X=false` ထားပါ။ ရှေ့သို့စောင်းသည့်အခါ Serial Monitor ရှိ `pitch` သည် ချောမွေ့စွာ ပြောင်းရမည်။
3. Motor direction ကို သေချာစစ်ပါ။ ရှေ့သို့စောင်းလျှင် ဘီးနှစ်ဘီးလုံးသည် ရှေ့ဘက်သို့ လှည့်ပြီး စက်အောက်သို့ဝင်လာရမည်။ အပြန်ဘက်သို့လှည့်ပါက `BALANCE_OUTPUT_SIGN` နှင့် `LEFT/RIGHT_MOTOR_SIGN` ကို စစ်ဆေးပါ။ တစ်ဖက်စီကို သီးခြားပြင်ပြီး ပြန်စမ်းပါ။
4. Angle loop ကို အရင် tune လုပ်ပါ။ စတင်ချိန်တွင် `ANGLE_KI=0` ထားနိုင်သည်။ Angle loop ကို စမ်းသပ်ချိန်တွင် `ENABLE_SPEED_HOLD=false` နှင့် `ENABLE_POSITION_HOLD=false` ထားပါ။ Tilt တုံ့ပြန်မှု နှေးနေပြီး တည်ငြိမ်နေမှ `ANGLE_KP` ကို အနည်းငယ်စီတိုးပါ။ လျင်မြန်စွာ တုန်ခါပါက `ANGLE_KP` လျှော့ပါ။ ပြန်ခုန်တုန်ခါပါက `ANGLE_KD` ကို အနည်းငယ်စီတိုးပါ။ Balance ရပြီးမှ `ANGLE_KI` ကို သေးငယ်သောတန်ဖိုးမှ ဖြည်းဖြည်းထည့်ပါ။
5. Angle loop တည်ငြိမ်ပြီးမှ encoder polarity စစ်ပါ။ စက်ကို disarm လုပ်ထားစဉ် motor power ကိုဖြုတ်ပြီး ဘီးနှစ်ဘီးကို တစ်ဘီးစီ ရှေ့သို့လက်ဖြင့်လှည့်ပါ။ Firmware log ရှိ `vL` နှင့် `vR` သည် ရှေ့လှည့်ရာတွင် တူညီသော sign ဖြစ်ရမည်။ တစ်ဖက်စီ ရှေ့လှည့်သည့်အခါ sign မတူပါက `LEFT_ENCODER_SIGN` / `RIGHT_ENCODER_SIGN` ကို ပြင်ပြီးမှ ဆက်လုပ်ပါ။
6. Encoder sign မှန်မှသာ `ENABLE_SPEED_HOLD=true` ဖွင့်ပါ။ Push ပြီးနောက် wheel speed သုညသို့ ပြန်လျော့ခြင်းကို restraint လုပ်ထားစဉ် စစ်ပါ။ Speed loop တည်ငြိမ်မှသာ `ENABLE_POSITION_HOLD=true` ဖွင့်ပြီး စတင်နေရာသို့ပြန်ထိန်းပါ။ တစ်ကြိမ်တွင် gain တစ်ခုသာ ပြောင်းပါ။
7. `balance` က ±100% တွင် ဆက်တိုက်ကပ်နေပါက gain ထပ်မတိုးပါနှင့်။ Controller သည် output အကန့်အသတ်ကို ရောက်နေပြီဖြစ်သည်။ Motor direction၊ IMU axis/sign၊ power supply voltage, wheel grip နှင့် စက်၏အလေးချိန်တည်နေရာကို အရင်စစ်ပါ။

## $\color{red}{\text{Serial log ဖတ်နည်း}}$

Serial Monitor သည် 10 Hz (100 ms) တိုင်း အောက်ပါ value များကို ထုတ်ပေးသည်။

| Field | အဓိပ္ပာယ် |
|---|---|
| `armed` | Balance controller arm ဖြစ်ထားခြင်း ရှိ/မရှိ |
| `arm_low` | BOOT/GPIO0 pin သည် LOW ဖတ်ခြင်း (ခလုတ်နှိပ်ထားခြင်း) ရှိ/မရှိ |
| `v_target`, `v_actual` | Speed loop ၏ target နှင့် encoder မှတိုင်းသော ပျမ်းမျှ speed (m/s) |
| `vL`, `vR` | ဘယ်/ညာ wheel ၏ signed speed (m/s) |
| `pitch`, `rate` | IMU tilt angle (degree) နှင့် angular rate (degree/s) |
| `pos_i`, `speed_i`, `angle_i` | သက်ဆိုင်ရာ PID integral contribution/state |
| `speed_d` | Filter လုပ်ထားသော speed derivative |
| `angle_ref` | Angle loop ၏ target tilt (degree) |
| `balance` | `BALANCE_OUTPUT_SIGN` ထည့်သွင်းပြီးနောက် balance motor command (%) |
| `speed_hold`, `position_hold` | Speed နှင့် position loop တစ်ခုစီ ဖွင့်ထားခြင်း ရှိ/မရှိ |

`position_hold=0` ဖြစ်ချိန်တွင် `v_target` သည် `0.000` ဖြစ်ပြီး speed loop သည် wheel speed ကို သုညနားတွင် ထိန်းပေးသည်။ `speed_hold=0` ဖြစ်ချိန်တွင် encoder များသည် balance command ကို မထိန်းချုပ်ပါ။ `vL` နှင့် `vR` ဆန့်ကျင်ဘက် sign ဖြစ်နေပါက encoder direction သို့မဟုတ် physical wheel direction ကို ပြန်စစ်ပါ။
