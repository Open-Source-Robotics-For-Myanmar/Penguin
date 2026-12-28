# $\color{#00c853}{\text{Angle Control Plant နှင့် Design အသေးစိတ်}}$

ဤစာတမ်းသည် Penguin ၏ angle-only balancing controller ကို plant model, first-order approximation နှင့် transfer function `G(s)` ဖြင့် နားလည်အသုံးချရန် ရှင်းပြသည်။ လက်ရှိ firmware တွင် speed နှင့် position hold ပိတ်ထားသောကြောင့် ဤစာတမ်း၏ controller ဆွေးနွေးချက်သည် pitch angle loop ကိုသာ အဓိကထားသည်။

Firmware angle PID parameter နှင့် telemetry အဓိပ္ပာယ်ကို [control.md](./control.md)၊ COM အကြောင်းကို [com_calcullating_guide.md](./com_calcullating_guide.md) တွင်ကြည့်ပါ။

## $\color{red}{\text{Plant နှင့် Transfer Function ဆိုသည်မှာ}}$

**Plant** ဆိုသည်မှာ controller က မောင်းနှင်သည့် physical system ဖြစ်သည်။ ဤစက်တွင် plant ထဲ၌ motor, gearbox, wheel, robot frame, COM, inertia, tire-ground contact နှင့် battery voltage တို့ ပါဝင်သည်။

**Transfer function** သည် linear time-invariant (LTI) approximation တစ်ခုအတွက် input နှင့် output ကို Laplace domain တွင် ဆက်စပ်ပေးသည်။

```text
G(s) = Y(s) / U(s)
```

ဤနေရာတွင်:

- `U(s)` သည် plant သို့ပေးသည့် input ဥပမာ motor PWM သို့မဟုတ် wheel force ဖြစ်သည်။
- `Y(s)` သည်တိုင်းတာသည့် output ဥပမာ pitch angle, wheel speed ဖြစ်သည်။
- `s` သည် Laplace variable ဖြစ်ပြီး `G(s)` သည် input/output သတ်မှတ်ပုံနှင့် unit ပေါ်မူတည်သည်။

`G(s)` ကိုရေးရာတွင် input/output နှင့် unit ကို အမည်တပ်ပါ။ ဥပမာ `G_θu(s)=Θ(s)/U_PWM(s)` ဆိုလျှင် output သည် pitch angle၊ input သည် PWM percentage ဖြစ်သည်။ `G_θF(s)=Θ(s)/F(s)` ဆိုလျှင် input သည် ဘီးမြေပြင်သို့ပေးသည့် ရှေ့/နောက် force ဖြစ်သည်။ ဒီနှစ်ခုက မတူသော plant model များဖြစ်သည်။

## $\color{red}{\text{First-order model ကို ဘယ်အချိန်သုံးမလဲ}}$

First-order model တစ်ခုမှာ:

```text
G_1(s) = K / (τs + 1)
```

`K` သည် steady-state gain ဖြစ်ပြီး `τ` သည် time constant ဖြစ်သည်။ Input ကို step ပြောင်းပြီး output သည် တည်ငြိမ်သောတန်ဖိုးသို့ တက်သည့်အခါ အချိန် `τ` ရောက်လျှင် စုစုပေါင်းပြောင်းလဲမှု၏ `63.2%` ခန့်ကို ရောက်သည်။

ဤပုံစံကို motor **speed response** သို့မဟုတ် စမ်းသပ်ချက်တွင် first-order ဖြစ်ကြောင်း အတည်ပြုထားသည့် actuator response ကို ခန့်မှန်းရန် သုံးနိုင်သည်။ ဥပမာသာဖြစ်သော data မှ PWM ကို 10 percentage point တိုးရာတွင် wheel speed သည် `0.25 m/s` တိုးပြီး time constant သည် `0.12 s` ဟုတိုင်းရလျှင်:

```text
K = 0.25 / 10 = 0.025 (m/s) per PWM percentage point
G_vu(s) = 0.025 / (0.12s + 1)
```

ဤတန်ဖိုးများသည် တွက်နည်းပြသည့် စိတ်ကူးယဉ်ဥပမာသာဖြစ်ပြီး Penguin အတွက် တိုင်းတာထားသောတန်ဖိုးမဟုတ်ပါ။ စမ်းသပ် input အဖြစ် တိုက်ရိုက်မသုံးပါနှင့်။

သို့သော် **စက်တစ်ခုလုံး၏ open-loop angle plant ကို first-order ဟု မယူဆပါနှင့်**။ ဘီးနှစ်ဘီးပေါ်ရှိ inverted pendulum သည် မတ်တတ်အနေအထားတွင် မတည်ငြိမ်သော plant ဖြစ်ပြီး angle dynamics တွင် unstable pole ပါသည်။ `K/(τs+1)` ကို angle plant အဖြစ်သုံးလျှင် အရေးကြီးသော instability ကို ဖယ်ရှားပစ်သကဲ့သို့ဖြစ်မည်။

## $\color{red}{\text{Upright ပတ်လည်ရှိ Inverted-pendulum model}}$

အောက်ပါ simplified model သည် ဘီးမချော်၊ frame တောင့်တင်း၊ pitch သေးငယ်ပြီး upright အနီးတွင်သာ သက်ဆိုင်သည်။

| သင်္ကေတ | အဓိပ္ပာယ် |
|---|---|
| `M` | Wheel, motor နှင့် အောက်ခံရွေ့လျားအစိတ်အပိုင်းများ၏ equivalent mass |
| `m` | Axle အထက်ရှိ robot body ၏ mass |
| `l` | Wheel axle မှ body COM အထိ အကွာအဝေး |
| `J` | Body COM ပတ်လည် pitch axis inertia |
| `F` | ဘယ်/ညာဘီးများ၏ မြေပြင်သို့ပေးသော စုစုပေါင်း longitudinal force |
| `θ` | Upright မှတိုင်းသော body pitch angle၊ ဒီ model တွင် radian |
| `g` | Gravity acceleration၊ ခန့်မှန်းအားဖြင့် `9.81 m/s²` |

Linearized equations:

```text
(M + m) ẍ + m l θ̈ = F
(J + m l²) θ̈ + m l ẍ - m g l θ = 0
```

`x` သည် wheel axle ၏ရှေ့/နောက်ရွေ့လျားမှုဖြစ်သည်။ `ẍ` ကိုဖယ်ရှားရန်:

```text
Δ = (M + m)(J + m l²) - (m l)²
ω₀² = (M + m)mgl / Δ

G_θF(s) = Θ(s) / F(s)
        = -(m l / Δ) / (s² - ω₀²)
```

`s² - ω₀² = (s - ω₀)(s + ω₀)` ဖြစ်သဖြင့် `+ω₀` တွင် right-half-plane unstable pole တစ်ခုရှိသည်။ Controller မပါဘဲ upright စက်ကို မထိန်းထားလျှင် pitch က သူ့ဘာသာတည်ငြိမ်မနေကြောင်း ဒီ pole က ဖော်ပြသည်။ Force နှင့် pitch ၏အပေါင်းဦးတည်ရာကို ရွေးပုံ၊ IMU axis နှင့် motor polarity အလိုက် numerator sign ပြောင်းနိုင်သည်။ မိမိ firmware ၏ sign convention နှင့်ကိုက်အောင် အရင်စစ်ပါ။

ဤ model သည် motor electrical dynamics၊ wheel rotational inertia, gearbox backlash, friction, tire slip, PWM dead zone နှင့် saturation တို့ကို မထည့်ထားသေးပါ။ `M`, `m`, `l`, `J` များကို တိုင်းတာခြင်း သို့မဟုတ် စမ်းသပ်ချက်ဖြင့် ခန့်မှန်းခြင်းမရှိဘဲ Penguin အတွက် ကိန်းဂဏန်းတန်ဖိုးရှိသော `G(s)` ကို မတွက်နိုင်ပါ။

### $\color{cyan}{\text{COM offset ၏ အခန်းကဏ္ဍ}}$

Axle မှ COM ၏ ရှေ့/နောက်အကွာအဝေး `x_COM` မသုညဖြစ်လျှင် gravity torque ၏ static component သည်:

```text
τ_bias ≈ M_total × g × x_COM
```

ဖြစ်သည်။ ဤ torque သည် အဓိကအားဖြင့် bias/disturbance ဖြစ်ပြီး motor command မှ angle သို့ transfer function ကို အစားထိုးခြင်းမဟုတ်ပါ။ COM offset ကြီးလျှင် motor output အမြဲတမ်းပိုလိုနိုင်ပြီး saturation headroom လျော့နိုင်သည်။ `ANGLE_TRIM_DEG` သည် reference pitch ကိုပြောင်းပေးသော်လည်း COM ကိုတိုင်းတာခြင်း၊ သို့မဟုတ် mass imbalance ကိုဖယ်ရှားခြင်းမဟုတ်ပါ။

## $\color{red}{\text{Motor First-order နှင့် Angle Plant ကိုဆက်ခြင်း}}$

DC motor ၏ voltage မှ shaft speed သို့ model သည် armature inductance ကိုပါထည့်လျှင် second-order ဖြစ်နိုင်သည်:

```text
Ω_m(s) / V_m(s) =
K_t / ((L_a s + R_a)(J_eq s + b_eq) + K_t K_e)
```

`L_a`, `R_a` သည် armature inductance/resistance, `J_eq` သည် motor နှင့် load ၏ equivalent inertia, `b_eq` သည် viscous friction, `K_t` သည် torque constant, `K_e` သည် back-EMF constant ဖြစ်သည်။ `L_a` သေးငယ်ပြီး စိတ်ဝင်စားသည့် frequency band တွင် သက်ရောက်မှုမရှိဟု စမ်းသပ်အတည်ပြုနိုင်မှသာ motor speed ကို first-order `K/(τs+1)` ဖြင့်လျှော့ချစဉ်းစားနိုင်သည်။

Angle plant ကို PWM မှစ၍ ခန့်မှန်းလိုလျှင် actuator approximation ကို pendulum model နှင့်ဆက်နိုင်သည်:

```text
G_a(s) = F(s) / U_PWM(s)
G_θu(s) = Θ(s) / U_PWM(s) = G_θF(s) × G_a(s)
```

`G_a(s)` ကို motor, gearbox, driver, battery နှင့် wheel-ground interaction ပါဝင်သည့် **တိုင်းတာထားသော** PWM-to-force model အဖြစ်သာယူပါ။ `G_a(s)` သည် first-order ဖြစ်သည်ဟု အလိုအလျောက်မယူဆပါနှင့်။ PWM percentage သည် motor torque နှင့် တစ်သမတ်တည်းအချိုးကျသည်ဟုလည်း မသတ်မှတ်ပါနှင့်။ Battery voltage, current limit, friction, back-EMF နှင့် motor output saturation တို့ကြောင့် gain ကွာနိုင်သည်။

## $\color{red}{\text{Firmware Angle PID နှင့် G(s) ဆက်စပ်ပုံ}}$

လက်ရှိ [main.cpp](./src/main.cpp) သည် 500 Hz အနီးတွင် discrete-time controller ကို run သည်။ Speed နှင့် position hold ပိတ်ထားချိန် `speedAngleOffset=0` ဖြစ်သောကြောင့်:

```text
θ_ref = ANGLE_TRIM_DEG
e[k] = pitch[k] - θ_ref
I[k+1] = clamp(I[k] + ANGLE_KI × e[k] × Δt, ±ANGLE_I_LIMIT_PCT)
u_PID[k] = clamp(ANGLE_KP × e[k]
                 + ANGLE_KD × pitchRate[k]
                 + I[k+1], ±100%)
u_balance[k] = BALANCE_OUTPUT_SIGN × u_PID[k]
```

Firmware သည် angle output ကို signed motor PWM သို့ပြောင်းပြီး turn command ရှိလျှင် ဘယ်/ညာ output ထဲ mix လုပ်သည်။ `G(s)` တွင် `U` ကို raw PWM၊ balance output သို့မဟုတ် force မည်သည့်အရာအဖြစ်သတ်မှတ်သည်ကို အမြဲရှင်းလင်းစွာဖော်ပြပါ။ Input အဖြစ် raw PWM သုံးပါက motor polarity, `BALANCE_OUTPUT_SIGN` နှင့် motor sign များသည် plant polarity ထဲ ပါဝင်သည်။

Continuous-time controller သင်္ချာအတွက်:

```text
C(s) = Kp + Ki/s + Kd s
```

ဟုရေးနိုင်သော်လည်း firmware ၏ D term သည် error derivative ကိုမတွက်ဘဲ `pitchRate` ကို တိုက်ရိုက်သုံးသည်။ ထို့ကြောင့် setpoint မပြောင်းသည့်အချိန်၏ theoretical controller နှင့်သာ တိုက်ဆိုင်သည်။ Real firmware တွင် `dt`, integral clamp, anti-windup, output saturation နှင့် IMU filter ပါဝင်သည်။ သင်္ချာ model ကို code နှင့်တူအောင်လုပ်ရာတွင် အဲဒီကွာခြားချက်များကိုထည့်တွက်ပါ။

Polarity ကို negative-feedback convention အဖြစ် normalize လုပ်ပြီး linear unsaturated region တွင်သာ textbook closed-loop relation သည်:

```text
L(s) = C(s) G(s)
T(s) = Y(s) / R(s) = L(s) / (1 + L(s))
```

ဖြစ်သည်။ မိမိရွေးထားသော `G(s)` ထဲမှာ motor sign ထည့်ပြီးသားလား၊ controller output ထဲမှာ `BALANCE_OUTPUT_SIGN` ထည့်ပြီးသားလားကို မရောထွေးပါနှင့်။ Sign မှားလျှင် negative feedback ဖြစ်မည့်အစား positive feedback ဖြစ်၍ စက်ပိုလဲနိုင်သည်။ Saturation ရှိချိန်တွင် အထက်ပါ linear formula များက အမှန်တကယ် output ကို အပြည့်အဝ မဖော်ပြနိုင်ပါ။

### $\color{cyan}{\text{Angle estimator သည် plant မဟုတ်}}$

Firmware သည် gyro pitch rate ကို integrate လုပ်ပြီး accelerometer angle ဖြင့် ဖြည်းဖြည်းပြင်သည်။ `FILTER_TAU_S=2.0 s`, `α=dt/(FILTER_TAU_S+dt)` ဖြင့်:

```text
θ_pred[k] = θ_hat[k-1] + pitchRate[k] × dt
θ_hat[k] = θ_pred[k] + α × (accelAngle[k] - θ_pred[k])
```

`G(s)` သည် motor command မှ **တကယ့် mechanical pitch** သို့ plant ဖြစ်သည်။ `θ_hat` သည် controller အသုံးပြုသည့် filtered estimate ဖြစ်သည်။ Sensor noise, filter delay, I2C read delay နှင့် computation delay များသည် closed-loop response ကိုထပ်မံသက်ရောက်သောကြောင့် plant model တစ်ခုတည်းနဲ့ controller behavior အားလုံးကို မရှင်းပြနိုင်ပါ။

## $\color{red}{\text{Plant ကိုတိုင်းတာပြီး Model သုံးခြင်း}}$

1. **Input နှင့် output ကိုသတ်မှတ်ပါ။** ဥပမာ `u = common-mode signed PWM (%)`, `y = pitch (degree)` ဖြစ်သည်။ Commanded PWM နှင့် motor သို့တကယ်ရောက်သည့် signed output ကို ခွဲမှတ်ပါ။
2. **Operating condition ကိုတည်ငြိမ်ထားပါ။** Battery, mass/COM, wheel, floor grip, firmware setting, IMU mounting နှင့် motor driver မပြောင်းဘဲတစ်ကြိမ်စမ်းပါ။ Upright အနီး small-angle behavior ကိုသာ ဒီ linear model ကခန့်မှန်းသည်။
3. **လိုအပ်သော signals ကို sample မြန်မြန်ဖမ်းပါ။** အနည်းဆုံး timestamp, pitch, gyro rate, left/right PWM, battery voltage နှင့် စမ်းသပ် input ကိုမှတ်ပါ။ 500 Hz angle loop အတွက် 10 Hz web CSV သို့မဟုတ် 10 Hz Serial output သည် fast dynamics နှင့် time constant ကိုတိကျစွာခွဲရန် မလုံလောက်ပါ။ Loop တိုင်း `Serial.printf` လုပ်ခြင်းက timing ကိုပျက်စေနိုင်သည်။ High-rate data ကို RAM buffer ထဲတွင်သိမ်းပြီး test ပြီးမှ ထုတ်ခြင်းက ပိုသင့်တော်သည်။
4. **Open-loop upright test မလုပ်ပါနှင့်။** Inverted pendulum သည် open-loop unstable ဖြစ်သည်။ Motor output ကို controller မှဖြုတ်ပြီး စမ်းခြင်း၊ သို့မဟုတ် လက်ဖြင့်ကိုင်ထား၍ balancing test လုပ်ခြင်း မပြုပါနှင့်။ ခိုင်မာသော restraint/catch rig, အဝေးမှအသုံးပြုနိုင်သော physical power cutoff နှင့် နည်းသောစွမ်းအင်ဖြင့်သာ စမ်းပါ။ Closed-loop အတွင်း plant ကို identify လုပ်မည်ဆိုလျှင် feedback ရှိနေစဉ် ထည့်သွင်းထားသော perturbation ကို model-fitting နည်းလမ်းက ထည့်တွက်ရမည်။
5. **First-order fit ကို သင့်လျော်သော signal ပေါ်တွင်သာလုပ်ပါ။** Stable motor speed step response အတွက် baseline ကိုနုတ်ပြီး `K=Δy_ss/Δu` တွက်ပါ။ Output သည် final change ၏ 63.2% ရောက်သည့်အချိန်မှ input delay ကိုနုတ်ပြီး `τ` ခန့်မှန်းပါ။ Overshoot, oscillation, ramp မတည်ငြိမ်ခြင်း, saturation သို့မဟုတ် time constant တစ်ခုထက်ပိုထင်ရှားနေပါက first-order model မသင့်တော်နိုင်ပါ။
6. **Angle plant ၏ instability ကို model ထဲတွင်ထိန်းထားပါ။** `M,m,l,J` ရုပ်ပိုင်းဆိုင်ရာ parameter များကို ယုံကြည်စိတ်ချစွာသိပါက inverted-pendulum model မှစပါ။ မသိပါက safety rig ပေါ်ရှိ closed-loop စမ်းသပ်ချက်မှ high-rate data နှင့် သိထားသော input ကိုသုံး၍ system identification လုပ်ပါ။ Controller ကိုဖြုတ်ပြီး open-loop response မတိုင်းပါနှင့်။
7. **Model ကို သီးခြား validation data ဖြင့်စစ်ပါ။** Model ခန့်မှန်းထားသော pitch/rate response နှင့် အခြား test record မှ တိုင်းထားသော response ကို sampling, sign, delay နှင့် saturation မဖြစ်သေးသော range အတွင်း နှိုင်းယှဉ်ပါ။ Tuning data နှင့် validation data ကိုခွဲထား၍ model တစ်ခုတည်းကိုသာလိုက်ဖက်အောင် မညှိပါနှင့်။

လက်ရှိ dashboard CSV သည် နောက်ဆုံး 240 sample ကို browser မှတ်ဉာဏ်ထဲတွင်သာသိမ်းပြီး 100 ms တစ်ကြိမ်ခန့် poll လုပ်သည်။ Serial telemetry သည် 100 ms တစ်ကြိမ်ထုတ်သည်။ ထို့ကြောင့် ၎င်းတို့သည် long-term trend, drift နှင့် saturation ကိုကြည့်ရန်သင့်တော်သော်လည်း 500 Hz angle plant ၏ fast response ကိုတိကျစွာ identify လုပ်ရန်အတွက် မလုံလောက်ပါ။ High-rate logger မရှိပါက `G(s)` ကိန်းဂဏန်းများကို ခန့်မှန်းပြီးအတည်ပြုထားသကဲ့သို့ မရေးပါနှင့်။

## $\color{red}{\text{Angle Loop တွင် Model ကိုအသုံးပြုပုံ}}$

1. **Sign စစ်ပါ။** IMU pitch အပေါင်းဦးတည်ရာနှင့် motor PWM အပေါင်းဦးတည်ရာကို သတ်မှတ်ပါ။ Forward tilt ဖြစ်လျှင် ဘီးများသည် ကိုယ်ထည်အောက်သို့ ဝင်လာမည့်ဦးတည်ရာကို ပြင်ဆင်ပေးကြောင်း လုံခြုံစွာစစ်ပါ။
2. **Mechanical state ကိုသတ်မှတ်ပါ။** COM (`x_COM`, axle မှ COM အမြင့်), စက်၏ mass နှင့် ဘယ်/ညာ motor တို့ကို မှတ်တမ်းတင်ပါ။ COM offset ကြီးခြင်းကို trim သို့မဟုတ် gain တိုး၍ဖုံးမထားပါနှင့်။
3. **`Ki=0` ဖြင့် စတင်ပါ။** Source [robot_config.h](./include/robot_config.h) တွင် `ANGLE_KI=11.0` ဖြစ်ပြီး ဒီတန်ဖိုးက code အတွင်း အမှန်တကယ်အသုံးပြုနေသည်။ Comment တစ်ခုတည်းက integral ကိုပိတ်မထားပါ။ PD-only စမ်းသပ်လိုပါက `ANGLE_KI=0` ဟု သတ်မှတ်၍ rebuild/flash လုပ်ပြီး firmware ပေါ်တန်ဖိုးမှန်ကြောင်းစစ်ပါ။
4. **P ကိုအရင်ညှိပါ။** Model မှ stable margin များရမည့် gain ကိုအတိအကျမသိလျှင်လည်း controller ကိုနိမ့်သော output အခြေအနေမှ စ၍ လုံခြုံသော rig ပေါ်တွင် တစ်ဆင့်ချင်းတိုးပါ။ အမြဲတမ်း PWM saturation၊ အရှိန်တက်သွားခြင်း သို့မဟုတ် တုန်ခါမှုပိုလာလျှင် ရပ်ပြီး power ဖြတ်ပါ။
5. **D ဖြင့် damping ညှိပါ။** `pitchRate` သည် degree/s ဖြစ်သည်။ Noise, filter delay နှင့် vibration များရှိလျှင် D တိုးခြင်းက ပြဿနာပိုဆိုးစေနိုင်သည်။ တိုင်းထားသော rate နှင့် PWM ကိုကြည့်ပြီး အနည်းငယ်စီပြောင်းပါ။
6. **Trim ကိုသီးခြားညှိပါ။** Stable response ရပြီးမှ `ANGLE_TRIM_DEG` ကို steady upright bias အတွက် နည်းနည်းပြင်ပါ။ `x_COM` အမှန်တကယ် offset ကြီးပါက mass ကို axle နားရွှေ့ခြင်းက ပိုသင့်တော်သည်။
7. **I ကိုလိုအပ်မှသာထည့်ပါ။** PD stable ဖြစ်သော်လည်း bias ကျန်ကြောင်း data ဖြင့်သေချာမှ `ANGLE_KI` ကို သုညမှအနည်းငယ်သာတိုးပြီး `ANGLE_I_LIMIT_PCT` နှင့် output saturation ကိုစောင့်ကြည့်ပါ။ I စုပုံခြင်း သို့မဟုတ် စက်လှုပ်ရှားမှု ပြန်ပြင်းလာလျှင် ရပ်ပါ။
8. **Run တစ်ခုချင်းစီကိုနှိုင်းပါ။** တစ်ကြိမ်တွင် gain တစ်ခုသာပြောင်းပြီး firmware/build setting, battery state နှင့် စမ်းသပ်အခြေအနေတို့ကို မှတ်ပါ။ `pitch`, `rate`, `angle_ref`, `angle_i`, `balance`, left/right PWM နှင့် loop fault များကိုကြည့်ပါ။

လက်ရှိ config ၏ angle gain unit များမှာ `ANGLE_KP`: `%/degree`, `ANGLE_KI`: `%/(degree·second)`, `ANGLE_KD`: `%/(degree/second)` ဖြစ်သည်။ Physics model ထဲက `θ` ကို radian သုံးထားလျှင် gain ကို degree-based firmware value နှင့် တိုက်ရိုက်မပေါင်းဘဲ unit ပြောင်းပါ။

## $\color{red}{\text{လက်ရှိ Firmware က မော်ဒယ်ကို ဘယ်လိုကန့်သတ်သလဲ}}$

- `CONTROL_PERIOD_US=2000` သည် 500 Hz target ဖြစ်သည်။ Loop `dt` 4 ms ကျော်လျှင် firmware က disarm လုပ်သည်။
- `MAX_TILT_DEG=25` ကျော်လျှင် motor output ပိတ်သည်။ ဤသည် model operating range မဟုတ်ဘဲ safety cutoff ဖြစ်သည်။
- Angle output ကို ±100% တွင်ကန့်သတ်ထားပြီး anti-windup ပါသည်။ Saturation ဖြစ်နေစဉ် linear `G(s)` နှင့် `T(s)` များသည် အပြည့်အဝမသက်ဆိုင်တော့ပါ။
- Speed နှင့် position loop များသည် config တွင် ပိတ်ထားသည်။ ထို့ကြောင့် `angle_ref` သည် trim သာဖြစ်ပြီး encoder speed ကို angle loop ထဲပြန်မပို့ပါ။
- `x_COM` အတွက် firmware configuration parameter မရှိပါ။ Plant model ထဲထည့်တွက်မည်ဆိုလျှင် စက်ကိုယ်ထည်၏ mass geometry ကိုတိုင်းတာရမည်။

ဤ model များသည် design နှင့် analysis အတွက်သာဖြစ်သည်။ အမှန်တကယ်စက်ပေါ်တွင် closed-loop stability ကို အာမမခံပါ။ အမြဲတမ်း stand/catch rig နှင့် physical power cutoff အသုံးပြုပြီး model တန်ဖိုးတစ်ခုတည်းအပေါ်မူတည်ကာ gain မတိုးပါနှင့်။

References:
- [Angle loop equation နှင့် telemetry](./control.md)
- [COM တွက်ချက်နည်း](./com_calcullating_guide.md)
- [Firmware angle controller နှင့် estimator](./src/main.cpp)
- [Firmware parameter များ](./include/robot_config.h)
