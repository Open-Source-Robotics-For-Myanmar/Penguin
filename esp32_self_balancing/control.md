
Blah Blah
```
output = BALANCE_OUTPUT_SIGN × clamp(Kp × (pitch − angle_ref) + Kd × pitch_rate + Ki × integral, −100%, +100%)
```



# $\color{#00c853}{\text{Self balancing controller လမ်းညွှန်}}$

ဒီစာတမ်းသည် `esp32_self_balancing/src/main.cpp` ရှိ control loop များနှင့် [robot_config.h](./include/robot_config.h) ထဲရှိ parameter များကို ရှင်းပြသည်။ ဖော်ပြထားသောတန်ဖိုးများသည် source config ထဲက လက်ရှိတန်ဖိုးများဖြစ်ပြီး စက်ပေါ် flash လုပ်ထားသော firmware နှင့် မတူနိုင်ပါ။

## $\color{red}{\text{Control loop အဆင့်များ}}$

Controller သည် loop ၃ ဆင့်ကို အပြင်ဘက်မှ အတွင်းဘက်သို့ ဆက်ထားသည်။ Angle loop သည် အမြဲအလုပ်လုပ်ပြီး speed နှင့် position loop များကို သီးခြားဖွင့်/ပိတ်နိုင်သည်။ လက်ရှိ source config တွင် loop နှစ်ခုစလုံး ပိတ်ထားသည်။ ထို့ကြောင့် angle loop တစ်ခုတည်းက pitch ကို ထိန်းသော်လည်း wheel speed ကို သုညသို့ ပြန်ထိန်းမည်မဟုတ်ပါ။

| Loop | အကြိမ်နှုန်း | Input | PID output | လက်ရှိအခြေအနေ |
|---|---:|---|---|---|
| Position | 20 Hz | စတင်နေရာမှ ရွေ့သည့်အကွာအဝေး `positionM` | `targetSpeed` (m/s) | `ENABLE_POSITION_HOLD=true` ဖြစ်မှ လည်ပတ်သည် (လက်ရှိပိတ်ထားသည်) |
| Wheel speed | 100 Hz | `targetSpeed - speedMps` | `speedAngleOffset` (ဒီဂရီ) | `ENABLE_SPEED_HOLD=true` ဖြစ်မှ လည်ပတ်သည် (လက်ရှိပိတ်ထားသည်) |
| Tilt angle | 500 Hz | `pitchDeg - angleRef` နှင့် gyro rate | Motor output (%) | အမြဲလည်ပတ်သည် |

ဤနှုန်းများသည် firmware တွင် သတ်မှတ်ထားသောနှုန်းများဖြစ်ပြီး runtime တိုင်းတာချက်မဟုတ်ပါ။ Angle loop သည် 2 ms တစ်ကြိမ် (500 Hz)၊ speed loop သည် 10 ms တစ်ကြိမ် (100 Hz)၊ position loop သည် ဖွင့်ထားမှ 50 ms တစ်ကြိမ် (20 Hz) လည်ပတ်သည်။ Serial telemetry ကို 100 ms တစ်ကြိမ် (10 Hz) ထုတ်ပေးသည်။

Position PID သည် arm လုပ်ချိန်တွင် သတ်မှတ်သောနေရာသို့ ပြန်ရောက်စေရန် speed target ထုတ်ပေးသည်။ Speed PID သည် speed error ကို angle reference ပြောင်းလဲမှုအဖြစ် ပြောင်းပေးသည်။ Angle PID သည် pitch ကို angle reference နားတွင်ထိန်းရန် BTS7960 motor များကို မောင်းနှင်သည်။

## $\color{red}{\text{Network live dashboard}}$

Robot ၏ Wi-Fi AP သို့ချိတ်ဆက်ပြီး browser တွင် `http://192.168.4.1/` ကိုဖွင့်ပါ။ Dashboard သည် position, speed, angle PID တို့၏ setpoint/PV/output နှင့် signed ဘယ်/ညာ motor PWM ကို 10 Hz ဖြင့်ပြပြီး နောက်ဆုံး 24 စက္ကန့်ခန့်ကို plot လုပ်သည်။ **Download CSV** ခလုတ်ဖြင့် ထိုနောက်ဆုံး 240 sample အထိကို `timestamp_ms` (စက်စတင်ချိန်မှ ms), armed/PID enabled status, PID setpoint/PV/output နှင့် ဘယ်/ညာ motor PWM အပါအဝင် CSV အဖြစ် သိမ်းနိုင်သည်။ Drive ခလုတ်များကိုလည်း မူလအတိုင်းသုံးနိုင်သည်။ `GET /telemetry` သည် အလားတူ data ကို JSON ဖြင့်ထုတ်ပေးသည်။ Network ချိတ်ဆက်မှုရှိသော်လည်း speed/position PID ကို config ထဲတွင်ပိတ်ထားလျှင် ၎င်းတို့၏ output သည် သုညဖြစ်နေမည်။

## $\color{red}{\text{Control loop equation များ}}$

ဤ equation များသည် `main.cpp` ထဲက discrete-time implementation ကို အကျဉ်းချုပ်ပြထားသည်။ `sat(x, L)` ဆိုသည်မှာ `x` ကို `-L` မှ `+L` အတွင်း ကန့်သတ်ခြင်းဖြစ်သည်။ Loop တစ်ခုချင်းစီ၏ integral term ကို limit လုပ်ထားပြီး output saturation ဖြစ်ချိန် anti-windup ဖြင့် ထိန်းထားသည်။

### $\color{cyan}{\text{Position loop}}$

Position hold ဖွင့်ပြီး remote speed command မရှိမှသာ လည်ပတ်သည်။ လက်ရှိ arm လုပ်သည့်နေရာမှ position error ကိုတွက်ပြီး speed target ထုတ်ပေးသည်။

$$
e_x[k] = -x[k]
$$

$$
u_{x,PD}[k] = K_{P,x}e_x[k] - K_{D,x}v[k]
$$

$$
I_x[k+1] = \operatorname{sat}\left(I_x[k] + K_{I,x}e_x[k]\Delta t_x,\ I_{x,\max}\right)
$$

$$
v_{\text{target}}[k] =
\operatorname{sat}\left(u_{x,PD}[k] + I_x[k+1],\ v_{\max}\right)
$$

ဤ loop သည် 20 Hz ဖြင့် update လုပ်သည်။ `v_max = MAX_SPEED_MPS`; target speed ကိုသာ ကန့်သတ်ပြီး actual wheel speed ကို hard limit မလုပ်ပါ။ `ENABLE_POSITION_HOLD=false` ဖြစ်လျှင်၊ remote command မရှိချိန် `v_target=0` ဖြစ်သည်။

### $\color{cyan}{\text{Wheel speed loop}}$

Speed hold ဖွင့်ထားမှသာ 100 Hz ဖြင့် လည်ပတ်သည်။ Speed error မှ angle target correction ထုတ်ပေးသည်။

$$
e_v[k] = v_{\text{target}}[k] - v[k]
$$

$$
\dot v[k] = \frac{v[k]-v[k-1]}{\Delta t_v},
\qquad
\alpha = \frac{\Delta t_v}{\tau_D+\Delta t_v}
$$

$$
\dot v_f[k] = \dot v_f[k-1] + \alpha\left(\dot v[k]-\dot v_f[k-1]\right)
$$

$$
u_{v,PD}[k] = K_{P,v}e_v[k] - K_{D,v}\dot v_f[k]
$$

$$
I_v[k+1] = \operatorname{sat}\left(I_v[k] + K_{I,v}e_v[k]\Delta t_v,\ I_{v,\max}\right)
$$

$$
\theta_v[k] =
\operatorname{sat}\left(u_{v,PD}[k] + I_v[k+1],\ \theta_{v,\max}\right)
$$

ဤနေရာတွင် `τ_D = SPEED_D_FILTER_TAU_S`၊ `θ_v,max = SPEED_ANGLE_LIMIT_DEG` ဖြစ်သည်။ `ENABLE_SPEED_HOLD=false` ဖြစ်လျှင် `θ_v=0` ဖြစ်ပြီး speed integral/filter state များကိုလည်း reset လုပ်သည်။ ထို့ကြောင့် speed loop ပိတ်ထားလျှင် speed gains များက သက်ရောက်မှုမရှိပါ။

### $\color{cyan}{\text{Tilt angle loop နှင့် motor output}}$

Speed correction ကို trim နှင့်ပေါင်းပြီး angle target ဖန်တီးသည်။ Angle loop သည် 500 Hz ဖြင့် motor output ထုတ်ပေးသည်။

$$
\theta_{\text{target}}[k] = ANGLE\_TRIM\_DEG + \theta_v[k]
$$

$$
e_\theta[k] = \theta[k]-\theta_{\text{target}}[k]
$$

$$
u_{\theta,PD}[k] =
K_{P,\theta}e_\theta[k] + K_{D,\theta}\dot\theta[k]
$$

$$
I_\theta[k+1] =
\operatorname{sat}\left(I_\theta[k] + K_{I,\theta}e_\theta[k]\Delta t,\ I_{\theta,\max}\right)
$$

$$
u_\theta[k] =
BALANCE\_OUTPUT\_SIGN \cdot
\operatorname{sat}\left(u_{\theta,PD}[k]+I_\theta[k+1],\ 100\%\right)
$$

`u_θ` သည် balance motor command ဖြစ်သည်။ Turning command ရှိလျှင် firmware က ဘယ်/ညာ motor output တွင် turn value ကို ဆန့်ကျင်ဘက်ပေါင်း/နုတ်ပြီး၊ motor sign များကို သုံးသည်။ `u_θ` သည် ±100% တွင်ကပ်နေပါက controller output saturation ဖြစ်နေခြင်းဖြစ်ပြီး gain တိုးရုံဖြင့် ထိုကန့်သတ်ချက်ကို ကျော်မရပါ။

## $\color{red}{\text{Robot AP သို့ laptop ချိတ်၍ မောင်းနှင်ခြင်း}}$

Firmware သည် AP mode ဖြင့် `ROBOT_AP_SSID="Penguin"` network ကို robot ပေါ်မှာ တိုက်ရိုက်ဖန်တီးသည်။ `robot_config.h` ထဲရှိ `ROBOT_AP_PASSWORD` ကို ကိုယ့်စကားဝှက်ဖြင့် ပြင်ပါ။ Password သည် အနည်းဆုံး 8 characters ရှိရမည်။ Laptop ၏ Wi-Fi စာရင်းမှ `Penguin` ကိုရွေး၍ ထိုစကားဝှက်ဖြင့် ချိတ်ပါ။ Router မလိုပါ။

Robot ၏ AP IP သည် `192.168.4.1` ဖြစ်သည်။ Browser မှာ `http://192.168.4.1/` ကိုဖွင့်ပါ။ Web ခလုတ်များက forward/backward speed target တောင်းဆိုပြီး firmware က `REMOTE_MAX_SPEED_MPS` အတွင်း ကန့်သတ်သည်။ လက်ရှိ cap သည် `0.10 m/s` ဖြစ်သည်။ ဘယ်/ညာလှည့်ရန် `REMOTE_MAX_TURN_DPS` က turn target ကို ကန့်သတ်သည်။ ခလုတ်လွှတ်သည့်အခါ speed နှင့် turn target သုညသို့ပြန်ပို့သည်။ Command အသစ်မရောက်ဘဲ 400 ms ကျော်ပါက firmware က target နှစ်ခုလုံးကို သုညထားသည်။ ဤ target cap များသည် အမှန်တကယ် wheel speed ကို hardware ဖြင့် ကန့်သတ်ခြင်းမဟုတ်ပါ။

Web control က robot ကို arm မလုပ်ပါ။ IMU calibration ပြီးပြီး Serial Monitor မှာ ready message ပေါ်မှသာ BOOT ခလုတ်ဖြင့် ကိုယ်တိုင် arm လုပ်ပါ။ Web page သည် authentication မပါသောကြောင့် robot ၏ AP password ကို အခြားသူများနှင့် မမျှဝေပါနှင့်။ ပထမ remote drive စမ်းသပ်မှုများတွင် ဘီးများကို မြှောက်ထားပြီး power switch ကို လက်လှမ်းမီရာတွင်ထားပါ။

## $\color{red}{\text{Control parameter လမ်းညွှန်}}$

P သည် လက်ရှိ error အပေါ် တုံ့ပြန်မှု၊ I သည် အချိန်ကြာ error ကျန်နေမှုကို စုစည်းတုံ့ပြန်မှု၊ D သည် ပြောင်းလဲနှုန်းကို တုံ့ပြန်ပြီး တုန်ခါမှုလျှော့ရန် အသုံးပြုသည်။ Gain တိုးခြင်းသည် သက်ဆိုင်ရာ loop ၏ တုံ့ပြန်မှုကို ပိုပြင်းစေသော်လည်း တုန်ခါမှု၊ overshoot နှင့် fall ဖြစ်နိုင်ခြေကိုလည်း တိုးစေနိုင်သည်။

### $\color{cyan}{\text{Angle loop parameter များ}}$

| Parameter | လက်ရှိတန်ဖိုး | အဓိပ္ပာယ်နှင့် အကျိုးသက်ရောက်မှု |
|---|---:|---|
| `ANGLE_KP` | `35.0` | Tilt error တစ်ဒီဂရီလျှင် motor output ဘယ်လောက်ပြောင်းမည် (%/degree)။ တိုးလျှင် ပိုပြင်းစွာပြန်တုံ့ပြန်သော်လည်း မြင့်လွန်းပါက မြန်မြန်တုန်ခါနိုင်သည်။ |
| `ANGLE_KI` | `35.0` | အချိန်ကြာကျန်နေသော tilt error အတွက် integral တုံ့ပြန်မှု။ အလွန်များလျှင် စုဆောင်းထားသော correction ကြောင့် လှုပ်ရှားမှုနှင့် overshoot ဖြစ်နိုင်သည်။ |
| `ANGLE_KD` | `0.3` | Gyro မှရသော pitch rate ကို အသုံးပြုသည့် damping (% per degree/second)။ များလွန်းပါက sensor noise ကို တုံ့ပြန်နိုင်သည်။ |
| `ANGLE_TRIM_DEG` | `0.0°` | Angle target ထဲ အမြဲပေါင်းသည့် bias ဖြစ်ပြီး speed setting မဟုတ်ပါ။ Robot ၏ weight balance သို့မဟုတ် IMU zero offset အတွက်သာ ချိန်ညှိသည်။ |
| `ANGLE_I_LIMIT_PCT` | `30.0%` | Angle integral က motor output ထဲ ထည့်နိုင်သည့် အများဆုံးပမာဏ။ |
| `MAX_TILT_DEG` | `25.0°` | `abs(pitch)` ဒီထက်ကျော်လျှင် firmware က disarm လုပ်ပြီး motor မောင်းခြင်းရပ်သည်။ ပုံမှန်ထိန်းချုပ်ရမည့် target angle မဟုတ်ပါ။ |

### $\color{cyan}{\text{Wheel speed loop parameter များ}}$

Speed loop သည် `v_target - v_actual` ကိုတွက်ပြီး angle target သို့ correction (`speedAngleOffset`) ထုတ်ပေးသည်။ Position hold ပိတ်ထားပြီး remote command မရှိချိန်တွင် `v_target=0` ဖြစ်သည်။

| Parameter | လက်ရှိတန်ဖိုး | အဓိပ္ပာယ်နှင့် အကျိုးသက်ရောက်မှု |
|---|---:|---|
| `ENABLE_SPEED_HOLD` | `false` | `true` ဖြစ်လျှင် wheel speed ကို target သို့ထိန်းရန် loop ဖွင့်သည်။ `false` ဖြစ်လျှင် speed gains မသုံးဘဲ speed correction သုညဖြစ်သည်။ |
| `SPEED_KP` | `2.0` | Speed error တစ် m/s လျှင် angle correction ဘယ်လောက်တောင်းမည် (degree per m/s)။ တိုးလျှင် speed error ကို ပိုပြင်းစွာတုံ့ပြန်ပြီး oscillation ဖြစ်နိုင်သည်။ |
| `SPEED_KI` | `0.5` | အချိန်ကြာ speed error အတွက် integral correction (degree per (m/s·s))။ မြင့်လွန်းလျှင် correction စုပုံပြီး အပြန်အလှန်လှုပ်ရှားနိုင်သည်။ |
| `SPEED_KD` | `0.0` | Speed ပြောင်းလဲနှုန်းကို ဆန့်ကျင်သည့် damping (degree per m/s²)။ လက်ရှိ သုညဖြစ်သောကြောင့် speed derivative damping မပါပါ။ |
| `SPEED_ANGLE_LIMIT_DEG` | `2.0°` | Speed loop က angle target ကို ပြောင်းနိုင်သည့် အများဆုံးပမာဏ။ လျှော့လျှင် အရှိန်တင်/နှေးစေသည့် authority လျော့မည်။ အမှန်တကယ် speed cap မဟုတ်ပါ။ |
| `SPEED_I_LIMIT_DEG` | `1.0°` | Speed integral contribution ၏ အများဆုံးပမာဏ။ |
| `SPEED_D_FILTER_TAU_S` | `0.05 s` | Speed derivative ကို low-pass filter လုပ်သည့် time constant။ ပိုကြီးလျှင် noise ပိုချောမွေ့သော်လည်း delay ပိုများသည်။ `SPEED_KD=0` ဖြစ်လျှင် D correction မသုံးပါ။ |

### $\color{cyan}{\text{Position loop နှင့် target limit များ}}$

| Parameter | လက်ရှိတန်ဖိုး | အဓိပ္ပာယ်နှင့် အကျိုးသက်ရောက်မှု |
|---|---:|---|
| `ENABLE_POSITION_HOLD` | `false` | Arm လုပ်ထားသည့်နေရာသို့ ပြန်ရွေ့ရန် position loop ကိုဖွင့်/ပိတ်သည်။ |
| `POSITION_KP`, `POSITION_KI`, `POSITION_KD` | `1.5`, `0.05`, `0.02` | Position error မှ speed target ထုတ်ပေးသည့် P/I/D gain များ။ D term သည် `-POSITION_KD * speedMps` ဖြင့် လှုပ်ရှားနေမှုကို damping လုပ်သည်။ Position loop ဖွင့်ထားမှသာ သက်ရောက်သည်။ |
| `POSITION_I_LIMIT_MPS` | `0.05 m/s` | Position integral မှ speed target ထဲထည့်နိုင်သည့် အများဆုံးပမာဏ။ |
| `MAX_SPEED_MPS` | `0.10 m/s` | Position loop ထုတ်ပေးသော `targetSpeed` ကို ကန့်သတ်သည်။ Position hold ပိတ်ထားလျှင် အသုံးမဝင်။ Actual wheel speed ကို ကန့်သတ်မည်မဟုတ်ပါ။ |
| `REMOTE_MAX_SPEED_MPS` | `0.10 m/s` | Remote drive command ၏ target ကို ကန့်သတ်သည်။ Actual wheel speed ကိုလည်း တိုက်ရိုက် hard limit မလုပ်ပါ။ |
| `REMOTE_MAX_TURN_DPS` | `10.0 degree/s` | Remote turn command ကို ကန့်သတ်သည်။ |
| `REMOTE_COMMAND_TIMEOUT_MS` | `400 ms` | အချိန်မီ command အသစ်မရောက်လျှင် remote speed နှင့် turn target ကို သုညပြန်ထားသည်။ |
| `MAX_TURN_DPS` | `20.0 degree/s` | Control loop ထဲသုံးမည့် turn target ၏ အများဆုံးတန်ဖိုး။ Remote command အတွက် `REMOTE_MAX_TURN_DPS` က ပိုနိမ့်သော cap ဖြစ်သည်။ |
| `CONTROL_PERIOD_US` | `2000 µs` | Angle/control loop အတွက် 500 Hz အချိန်ကာလ။ မပြောင်းမီ loop timing နှင့် sensor update ကို စစ်ဆေးရမည်။ |

အရေးကြီးသည်မှာ `MAX_SPEED_MPS` နှင့် `REMOTE_MAX_SPEED_MPS` တို့သည် target များကိုသာ ကန့်သတ်သည်။ Robot အမှန်တကယ်ရွေ့သော speed ကိုတိုက်ရိုက်မကန့်သတ်ပါ။ Actual speed ကိုနှေးစေဖို့ encoder feedback ဖတ်မှန်ပြီး speed loop ဖွင့်ထားကာ တည်ငြိမ်စွာ tune လုပ်ထားရန်လိုသည်။

**လက်ရှိ config သတိပြုရန်:** `ENABLE_SPEED_HOLD=false` ဖြစ်သဖြင့် speed PID သည် ယခုမလည်ပတ်ပါ။ လက်ရှိ `SPEED_KP=2.0`, `SPEED_KI=0.5`, `SPEED_KD=0.0` တန်ဖိုးများကို စမ်းသပ်ပြီးတည်ငြိမ်ကြောင်း အတည်ပြုထားခြင်းမရှိပါ။ Speed hold ဖွင့်လိုက်ရုံဖြင့် အဆင်ပြေမည်ဟု မယူဆပါနှင့်။ Angle loop တည်ငြိမ်ကြောင်း၊ encoder sign မှန်ကြောင်း၊ telemetry target/speed သင့်လျော်ကြောင်း စစ်ပြီးမှ restraint ဖြင့် စမ်းပါ။ တစ်ကြိမ်တွင် parameter တစ်ခုသာပြောင်းပါ။

### $\color{cyan}{\text{IMU နှင့် encoder setup parameter များ}}$

| Parameter | လက်ရှိတန်ဖိုး | အဓိပ္ပာယ် |
|---|---:|---|
| `IMU_FORWARD_IS_X` | `true` | IMU ကိုပြားပြားတပ်ပြီး `+Z` အပေါ်၊ စက်ရှေ့ဘက် `+X` ဟုယူဆသည်။ ရှေ့ဘက်သည် `+Y` ဖြစ်မှသာ `false` သုံးပါ။ IMU ကိုစမ်းသပ်ရန်အတွက်သာ လှည့်တပ်ခြင်းမပြုပါနှင့်။ |
| `WHEEL_DIAMETER_M` | `0.067 m` | Encoder count ကို wheel speed အဖြစ်ပြောင်းရာတွင်သုံးသည်။ တိုင်းတာထားသော အချင်းနှင့်မကိုက်လျှင် speed အားလုံး scale မှားမည်။ |
| `COUNTS_PER_WHEEL_REV` | `1320` | Wheel တစ်ပတ်လည်လျှင် firmware တွက်သည့် encoder count။ မှားလျှင် speed scale မှားမည်။ |
| `LEFT_ENCODER_SIGN`, `RIGHT_ENCODER_SIGN` | `-1`, `-1` | Encoder speed ၏ ရှေ့/နောက် sign ကို သတ်မှတ်သည်။ ရှေ့သို့လှည့်သော ဘီးနှစ်ဖက်၏ `vL`, `vR` sign တူရမည်။ |
| `LEFT_MOTOR_SIGN`, `RIGHT_MOTOR_SIGN` | `-1`, `1` | ဘယ်/ညာ motor output polarity ကို သတ်မှတ်သည်။ |
| `BALANCE_OUTPUT_SIGN` | `-1` | Tilt correction အတွက် motor output ကို ရှေ့/နောက်ပြောင်းပြန်လုပ်သည့် sign ဖြစ်သည်။ မှားလျှင် balance correction က လဲကျမှုကို ပိုဆိုးစေနိုင်သည်။ |
| `FILTER_TAU_S` (`main.cpp`) | `2.0 s` | Complementary pitch filter တွင် accelerometer correction ၏ အလေးချိန်ကို သတ်မှတ်သည်။ ပိုကြီးလျှင် accelerometer noise လျော့သော်လည်း gyro drift ကို ပိုကြာခံရနိုင်သည်။ |

## $\color{red}{\text{အကြံပြု tuning အစီအစဉ်}}$

1. စမ်းသပ်ရာတွင် ဘီးများကို မြှောက်ထားပါ သို့မဟုတ် frame ကို လုံခြုံစွာ restraint လုပ်ပါ။ Battery ဖြတ်ခလုတ်ကို လက်လှမ်းမီရာတွင်ထားပါ။ Battery ကို အပေါ်ဆုံးတွင်မတပ်ဘဲ ဘီးဝင်ရိုးနား၊ အလယ်နှင့်နိမ့်သောနေရာတွင် ခိုင်မြဲစွာတပ်ပါ။
2. IMU orientation ကိုအရင်စစ်ပါ။ လက်ရှိ mapping သည် IMU ကို အလျားလိုက်ထားပြီး `+Z` အပေါ်၊ `+X` စက်ရှေ့ဟု ယူဆသည်။ `+Y` စက်ရှေ့ဖြစ်လျှင် `IMU_FORWARD_IS_X=false` ထားပါ။ ရှေ့သို့စောင်းသည့်အခါ Serial Monitor ရှိ `pitch` သည် ချောမွေ့စွာ ပြောင်းရမည်။
3. Motor direction ကို သေချာစစ်ပါ။ ရှေ့သို့စောင်းလျှင် ဘီးနှစ်ဘီးလုံးသည် ရှေ့ဘက်သို့ လှည့်ပြီး စက်အောက်သို့ဝင်လာရမည်။ အပြန်ဘက်သို့လှည့်ပါက `BALANCE_OUTPUT_SIGN` နှင့် `LEFT/RIGHT_MOTOR_SIGN` ကို စစ်ဆေးပါ။ တစ်ဖက်စီကို သီးခြားပြင်ပြီး ပြန်စမ်းပါ။
4. Angle loop ကို အရင် tune လုပ်ပါ။ စတင်ချိန်တွင် `ANGLE_KI=0` ထားပြီး `ENABLE_SPEED_HOLD=false`, `ENABLE_POSITION_HOLD=false` ထားပါ။ Tilt တုံ့ပြန်မှု နှေးနေပြီး တည်ငြိမ်နေမှ `ANGLE_KP` ကို အနည်းငယ်စီတိုးပါ။ လျင်မြန်စွာ တုန်ခါပါက `ANGLE_KP` လျှော့ပါ။ ပြန်ခုန်တုန်ခါပါက `ANGLE_KD` ကို သေးငယ်စွာပြင်ပါ။ Balance ရပြီးမှ `ANGLE_KI` ကို သုညမှစ၍ သတိဖြင့် tune လုပ်ပါ။ လက်ရှိ source ၏ `ANGLE_KI=35.0` ကို tuning အကြံပြုတန်ဖိုးဟု မယူဆပါနှင့်။
5. Angle loop တည်ငြိမ်ပြီးမှ encoder polarity စစ်ပါ။ စက်ကို disarm လုပ်ထားစဉ် motor power ကိုဖြုတ်ပြီး ဘီးနှစ်ဘီးကို တစ်ဘီးစီ ရှေ့သို့လက်ဖြင့်လှည့်ပါ။ Firmware log ရှိ `vL` နှင့် `vR` သည် ရှေ့လှည့်ရာတွင် တူညီသော sign ဖြစ်ရမည်။ တစ်ဖက်စီ ရှေ့လှည့်သည့်အခါ sign မတူပါက `LEFT_ENCODER_SIGN` / `RIGHT_ENCODER_SIGN` ကို ပြင်ပြီးမှ ဆက်လုပ်ပါ။
6. Angle loop တည်ငြိမ်ပြီး encoder sign မှန်ကြောင်း အတည်ပြုပြီးမှ speed loop ကို conservative gain များဖြင့် restraint အောက်တွင် စမ်းပါ။ Speed loop တည်ငြိမ်မှသာ `ENABLE_POSITION_HOLD=true` ဖွင့်ပါ။ Robot ကို လွတ်လပ်စွာတွန်းခြင်း သို့မဟုတ် ခိုင်မာစွာ push လုပ်ခြင်းဖြင့် စတင်စမ်းသပ်ခြင်းမပြုပါနှင့်။ တစ်ကြိမ်တွင် gain တစ်ခုသာ ပြောင်းပါ။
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

Remote command မရှိ၊ `position_hold=0` ဖြစ်ချိန်တွင် `v_target` သည် `0.000` ဖြစ်သည်။ သို့သော် `speed_hold=1` ဖြစ်မှသာ speed loop က wheel speed ကို သုညနားတွင် ထိန်းရန်ကြိုးစားသည်။ `speed_hold=0` ဖြစ်လျှင် encoder feedback သည် balance command ကို မထိန်းချုပ်ပါ။ `vL` နှင့် `vR` ဆန့်ကျင်ဘက် sign ဖြစ်နေပါက encoder direction သို့မဟုတ် physical wheel direction ကို ပြန်စစ်ပါ။

## $\color{red}{\text{PID Serial Plotter debug mode}}$

`include/robot_config.h` ထဲရှိ `PID_PLOT_DEBUG` ကို `0` မှ `1` သို့ပြောင်းပြီး firmware ကို build/upload လုပ်ပါ။ VS Code တွင် Teleplot extension ထည့်ပြီး PlatformIO Serial Monitor ကိုပိတ်ပါ။ Teleplot တွင် board ၏ serial port (လက်ရှိ `platformio.ini` တွင် `/dev/penguin_bot`) နှင့် 115200 baud ရွေးပါ။ Debug mode သည် ပုံမှန်စာသား log အစား `>name:value` တစ်ကြောင်းစီဖြင့် 10 Hz တွင် series များထုတ်ပေးသည်။ Teleplot ဘယ်ဘက်ရှိ telemetry စာရင်းမှ လိုချင်သော series များကို graph dashboard ပေါ်သို့ drag လုပ်ပါ။

| Series | အဓိပ္ပာယ် |
|---|---|
| `pos_sp`, `pos_pv`, `pos_out` | Position target (လက်ရှိ origin `0 m`), တိုင်းထားသော position (m), position loop ၏ speed output (m/s) |
| `speed_sp`, `speed_pv`, `speed_out` | Speed target နှင့် encoder speed (m/s), speed loop ၏ angle output (degree) |
| `angle_sp`, `angle_pv`, `angle_out` | Pitch target နှင့် IMU pitch (degree), balance output command (%) |
| `pwm_left`, `pwm_right` | Motor polarity ထည့်ပြီးနောက် ဘယ်/ညာ motor သို့ပေးသည့် signed PWM command (%) |

Position သို့မဟုတ် speed loop ပိတ်ထားပါက သက်ဆိုင်ရာ output trace သည် သုညဖြစ်မည်။ Remote drive command үед position loop ကိုကျော်သွားသောကြောင့် `pos_out` သည် သုညဖြစ်သည်။ Series အားလုံးသည် တူညီသော graph scale ပေါ်တွင်ရှိပြီး unit မတူသောကြောင့် speed trace ကို zoom လုပ်ရန် လိုနိုင်သည်။ ပုံမှန် text log ပြန်လိုပါက `PID_PLOT_DEBUG` ကို `0` ပြန်ထားပြီး rebuild/upload လုပ်ပါ။
