# $\color{#00c853}{\text{Motor Bandwidth စမ်းသပ်ခြင်းနှင့် MCU Update Rate ရွေးချယ်ခြင်း}}$

ဤလမ်းညွှန်သည် Penguin ၏ motor၊ gearbox၊ wheel နှင့် driver တို့၏ PWM-to-wheel-speed response ကို တိုင်းတာပြီး ESP32 control-loop frequency ကို ခန့်မှန်းရန်ဖြစ်သည်။ လက်ရှိ firmware တွင် motor bandwidth တိုင်းတာချက် မရှိသေးသောကြောင့် အောက်ပါကိန်းများသည် တွက်ချက်နည်းနှင့် လက်ရှိ code configuration ကိုသာ ဖော်ပြသည်။

## $\color{red}{\text{Bandwidth အဓိပ္ပာယ်နှင့် ကန့်သတ်ချက်}}$

ဤစာတမ်းတွင် `motor bandwidth` ဆိုသည်မှာ စမ်းသပ်ထားသော load အောက်၌ PWM ပြောင်းလဲမှုကို wheel speed က မည်မျှမြန်မြန်လိုက်နိုင်သည်ကို ဆိုလိုသည်။ Motor, gearbox, wheel, driver, battery voltage နှင့် ဝန်အခြေအနေတို့ကြောင့် ရလဒ်ပြောင်းနိုင်သည်။ အလွတ်လည်နေသော motor ၏ရလဒ်ကို ကြမ်းပြင်ပေါ်ရှိ robot balancing အတွက် တိုက်ရိုက်မယူဆပါနှင့်။

Wheel-speed bandwidth တစ်ခုတည်းက balancing plant ကို ကိုယ်စားမပြုပါ။ Balancing စနစ်သည် inverted pendulum ဖြစ်ပြီး PWM မှ pitch သို့ တုံ့ပြန်မှုတွင် wheel force, robot mass/COM, IMU filter နှင့် feedback controller တို့ပါဝင်သည်။ ထို့ကြောင့် motor speed test ပြီးနောက် pitch loop ကို သီးခြား closed-loop စမ်းသပ်အတည်ပြုပါ။

## $\color{red}{\text{စမ်းသပ်မီ လုံခြုံရေးနှင့် စက်အခြေအနေ}}$

1. ဘီးများကို မြှောက်ထားပြီး chassis ကိုခိုင်မာသော stand ပေါ်တွင်ချည်ပါ။ ဘီးများနှင့် motor shaft အနီးတွင် လက်၊ ဝါယာနှင့် ပစ္စည်းများ မရှိစေပါနှင့်။
2. လက်လှမ်းမီသော physical power cutoff ထားပါ။ ဘက်ထရီ၊ driver နှင့် motor တို့၏ voltage/current rating များကို စစ်ဆေးပါ။
3. တစ်ကြိမ်တွင် motor တစ်လုံးသာစမ်းပါ။ ဘီးလည်နိုင်ရန်လိုသော်လည်း current နှင့် wheel speed လုံခြုံသည့်အဆင့်တွင်သာ စမ်းပါ။ Motor ကို stall/locked လုပ်ပြီး မတိုင်းပါနှင့်။
4. Balancing controller ကို disable လုပ်ထားသော motor step test ကို စက်မတည်ငြိမ်သော upright အနေအထားတွင် မလုပ်ပါနှင့်။ Motor-only test ကို ချည်ထားသော chassis နှင့် လွတ်လပ်စွာလည်နိုင်သော ဘီးများဖြင့်သာ လုပ်ပါ။
5. လက်ရှိ firmware တွင် dedicated motor-step test mode နှင့် high-rate logger မပါပါ။ Dashboard/Serial telemetry သည် 100 ms ခန့်ခြားပြီး ထွက်သောကြောင့် motor bandwidth ကိုတွက်ရန် မလုံလောက်ပါ။ စမ်းသပ်မှုအတွက် PWM step နှင့် encoder count များကို control loop မနှောင့်ယှက်ဘဲ RAM buffer ထဲ အချိန်တံဆိပ်နှင့်သိမ်းနိုင်သော test instrumentation လိုအပ်သည်။ Loop တိုင်း `Serial.printf` မလုပ်ပါနှင့်။

## $\color{red}{\text{တိုင်းတာရမည့်အချက်အလက်}}$

အောက်ပါတို့ကို တစ်ပြိုင်နက် သိမ်းပါ:

- တကယ့် loop timestamp သို့မဟုတ် `dt` (µs)
- ထုတ်ပေးသော signed PWM (%) နှင့် motor ဘယ်/ညာ
- စုစုပေါင်း encoder count (signed)
- စမ်းသပ်နေစဉ် battery voltage; ဖြစ်နိုင်ပါက motor current
- စမ်းသပ်သည့် motor, wheel/load အခြေအနေ, ဘက်ထရီအခြေအနေနှင့် firmware/config တန်ဖိုးများ

Encoder count ကို wheel speed သို့ပြောင်းရာတွင်:

$$
d_{\mathrm{count}} =
\frac{\pi D_{\mathrm{wheel}}}{N_{\mathrm{counts/rev}}}
$$

$$
v_{\mathrm{wheel}} =
\frac{\Delta n \, d_{\mathrm{count}}}{\Delta t}
$$

လက်ရှိ config အရ `WHEEL_DIAMETER_M=0.082 m`, `COUNTS_PER_WHEEL_REV=1320` ဖြစ်သော်လည်း encoder count convention ကို စက်ပေါ်တွင် အရင်အတည်ပြုပါ။ အမြန်နှုန်းနည်းချိန် 2 ms sample တစ်ခုအတွင်း count နည်းနိုင်ပြီး velocity အဆင့်ဆင့်ခုန်နိုင်သည်။ Raw count/time ကိုသိမ်းပြီး သင့်လျော်သော window သို့မဟုတ် encoder-edge period ဖြင့် speed တွက်ပါ။ Filter လုပ်ထားသည့် value ကိုသုံးလျှင် filter delay ကိုပါ မှတ်တမ်းတင်ပါ။

## $\color{red}{\text{Motor Speed Step စမ်းသပ်နည်း}}$

1. Encoder polarity ကို motor power ပိတ်ထားစဉ် ဘီးကိုလက်ဖြင့်လှည့်စစ်ပါ။ ရှေ့ဦးတည်ချက်တွင် speed sign မှန်ရမည်။ Encoder scale မှန်ကြောင်း wheel တစ်ပတ်လှည့်၍ count ပြည့်ကိုစစ်ပါ။
2. စမ်းသပ် load၊ battery voltage၊ wheel နှင့် firmware ကိုမပြောင်းဘဲထားပါ။ Motor ကိုမလှုပ်စေသော baseline PWM ကိုတည်ငြိမ်စေပါ။
3. Baseline ထက် အနည်းငယ်မြင့်သော၊ motor dead-zone ကိုကျော်ပြီး လုံခြုံသော PWM step တစ်ခု ပေးပါ။ Speed သည် တည်ငြိမ်လာသည်အထိ high-rate data မှတ်တမ်းတင်ပြီးနောက် baseline သို့ပြန်ပါ။ Output saturation/current limit မဖြစ်စေပါနှင့်။
4. Motor တစ်ဖက်စီနှင့် သက်ဆိုင်ရာ လည်ပတ်ဦးတည်ချက်များအတွက် စမ်းသပ်မှုကို အကြိမ်များစွာ ပြန်လုပ်ပါ။ ထို့နောက်မှသာ အမှန်တကယ်အသုံးပြုမည့် load အခြေအနေကို လုံခြုံစွာကိုယ်စားပြုသည့် စမ်းသပ်မှုလုပ်ပါ။
5. PWM step အတွက် response သည် overshoot မရှိဘဲ exponential ပုံစံတစ်ခုနှင့် လုံလောက်စွာကိုက်ညီမှ first-order model ကိုသုံးပါ။ Fit မကိုက်ပါက first-order bandwidth တစ်ခုတည်းဖြင့် မဖော်ပြပါနှင့်။

First-order approximation:

$$
G(s) = \frac{K}{\tau s + 1}
$$

$$
\tau = t_{63.2\%} - t_{\mathrm{delay}},
\qquad
f_{\mathrm{motor,bw}} = \frac{1}{2\pi \tau}
$$

$t_{63.2\%}$ သည် speed ပြောင်းလဲမှု၏ 63.2% ကိုရောက်သည့်အချိန်ဖြစ်သည်။ $t_{\mathrm{delay}}$ သည် PWM step စတင်ချိန်မှ တုံ့ပြန်မှုစတင်ချိန်အထိဖြစ်သည်။ Speed response သည် တည်ငြိမ်သော final value မရခြင်း၊ သိသာသော overshoot/oscillation ရှိခြင်း၊ သို့မဟုတ် PWM/current saturation ဖြစ်ခြင်းရှိပါက $\tau$ ဖတ်ချက်ကို ယုံကြည်စိတ်ချရသော bandwidth ဟု မယူဆပါနှင့်။ လိုအပ်လျှင် frequency sweep ဖြင့် gain အနိမ့်-frequency တန်ဖိုးထက် $-3\,\mathrm{dB}$ ကျသည့် frequency ကိုတိုင်းပါ။

## $\color{red}{\text{တိုင်းထားသော Bandwidth မှ MCU Hz တွက်ခြင်း}}$

Motor response ကို ခွဲခြားတိုင်းတာနိုင်ရန် sampling/update rate ကို motor bandwidth ထက် အများကြီးမြင့်ထားပါ။ အောက်ပါသည် စတင်ရွေးချယ်ရန် engineering heuristic ဖြစ်ပြီး stability အာမခံချက်မဟုတ်ပါ:

$$
f_{\mathrm{sample,min}} \approx 10 f_{\mathrm{motor,bw}},
\qquad
f_{\mathrm{sample,preferred}} \approx 20 f_{\mathrm{motor,bw}}
$$

$$
\mathrm{CONTROL\_PERIOD\_US}
\approx \frac{10^6}{f_{\mathrm{sample}}\,[\mathrm{Hz}]}\ \mu\mathrm{s}
$$

| တိုင်းထားသော $f_{\mathrm{motor,bw}}$ | $10\times$ အနည်းဆုံး MCU rate | $20\times$ အကြံပြု MCU rate | $20\times$ အတွက် period |
|---:|---:|---:|---:|
| 2 Hz | 20 Hz | 40 Hz | 25,000 µs |
| 5 Hz | 50 Hz | 100 Hz | 10,000 µs |
| 10 Hz | 100 Hz | 200 Hz | 5,000 µs |
| 20 Hz | 200 Hz | 400 Hz | 2,500 µs |
| 25 Hz | 250 Hz | 500 Hz | 2,000 µs |
| 50 Hz | 500 Hz | 1,000 Hz | 1,000 µs |

ဥပမာအဖြစ်သာ $\tau=0.080\ \mathrm{s}$ ဟုတိုင်းလျှင်:

$$
f_{\mathrm{motor,bw}} =
\frac{1}{2\pi \times 0.080\ \mathrm{s}}
\approx 1.99\ \mathrm{Hz}
$$

$$
f_{\mathrm{sample,preferred}}
\approx 20 \times 1.99\ \mathrm{Hz}
\approx 40\ \mathrm{Hz}
$$

ဤဥပမာသည် Penguin motor ၏ တိုင်းတာချက်မဟုတ်ပါ။

## $\color{red}{\text{Penguin Firmware နှင့် နှိုင်းယှဉ်ခြင်း}}$

- [robot_config.h](./include/robot_config.h) တွင် $\mathrm{CONTROL\_PERIOD\_US}=2000$ ဖြစ်သောကြောင့် target control-loop rate သည် $f_{\mathrm{control}} = 10^6/(2000\ \mu\mathrm{s}) = 500\ \mathrm{Hz}$ ဖြစ်သည်။ Actual $\Delta t$ ကို တိုင်းပြီးမှ 500 Hz ကိုရရှိကြောင်း အတည်ပြုပါ။ Loop $\Delta t > 4\ \mathrm{ms}$ ဖြစ်လျှင် လက်ရှိ firmware က disarm လုပ်သည်။
- ထို 500 Hz သည် $20\times$ sampling heuristic ဖြင့် motor bandwidth $25\ \mathrm{Hz}$ အထိကိုသာ အကြံပြုအတိုင်း sample လုပ်နိုင်သည် ($500/20=25\ \mathrm{Hz}$)။ $10\times$ အနိမ့် heuristic ဖြင့် 50 Hz ဖြစ်သော်လည်း phase delay, jitter နှင့် sensor/driver latency များကို သီးခြားစစ်ဆေးရမည်။
- `PWM_HZ=8000` သည် BTS7960 သို့ထုတ်သော PWM carrier frequency ဖြစ်ပြီး MCU angle-control update rate မဟုတ်ပါ။ Control output ကို 500 Hz target ဖြင့် update လုပ်သည်။ PWM carrier ကို 8 kHz သတ်မှတ်ထားခြင်းက control loop ကို 8 kHz ဖြစ်စေမည်မဟုတ်ပါ။
- Serial/dashboard telemetry သည် 10 Hz ခန့်သာဖြစ်သည်။ ထို့ကြောင့် 500 Hz control loop ၏ fast response, jitter သို့မဟုတ် motor bandwidth ကို အဲဒီ log များဖြင့် တိုက်ရိုက်သက်သေပြ၍မရပါ။

## $\color{red}{\text{Balancing အတွက် Controller Response စီမံခြင်း}}$

Motor bandwidth နှင့် balance-loop bandwidth မတူပါ။ တိုင်းထားသော $f_{\mathrm{motor,bw}}$ ကို actuator response ၏ အကန့်အသတ်အဖြစ်ယူပြီး balance-loop crossover $f_{\mathrm{balance}}$ ကို အစပိုင်းတွင် motor bandwidth ထက် 3–5 ဆနှေးအောင် ရည်ရွယ်ပါ။ ထို့နောက် control-loop rate သည် $f_{\mathrm{balance}}$ ၏ အနည်းဆုံး 20 ဆရှိစေရန်စစ်ပါ:

$$
\frac{f_{\mathrm{motor,bw}}}{5}
\lesssim f_{\mathrm{balance}}
\lesssim \frac{f_{\mathrm{motor,bw}}}{3}
$$

$$
f_{\mathrm{control}} \geq 20 f_{\mathrm{balance}}
$$

ဤအချိုးများသည် စတင်ဒီဇိုင်းလုပ်ရန်သာဖြစ်သည်။ Robot ၏ pitch closed-loop response, IMU/estimator delay, motor saturation, battery sag နှင့် stability ကို ဘီးမြှောက်ထားသော stand/catch rig ပေါ်တွင် တိုင်းပြီးအတည်ပြုရမည်။ Wheel-speed step response ကောင်းခြင်းတစ်ခုတည်းကြောင့် balance controller က တည်ငြိမ်မည်ဟု မသတ်မှတ်ပါနှင့်။

Validation အစီအစဉ်:

1. IMU axis နှင့် motor correction sign မှန်ကြောင်း၊ encoder sign မှန်ကြောင်း အရင်စစ်ပါ။ Sign မှားနေပါက tuning မဆက်ပါနှင့်။
2. `ENABLE_SPEED_HOLD=false` နှင့် `ENABLE_POSITION_HOLD=false` ထားပြီး angle loop ကိုသာ စမ်းပါ။ Initial tuning တွင် integral ကိုပိတ်ပြီး P/D response ကိုသတိဖြင့်စစ်ရန် project control guide ကိုလိုက်နာပါ။
3. ဘီးများမြှောက်ထားသော test stand သို့မဟုတ် fall ကိုကန့်သတ်နိုင်သော rig၊ physical cutoff နှင့် နည်းသော energy ဖြင့် စတင်ပါ။ Open-loop upright balancing မလုပ်ပါနှင့်။
4. High-rate log တွင် timestamp/`dt`, pitch, gyro rate, left/right PWM, encoder count, battery voltage နှင့် saturation/fault များကိုသိမ်းပါ။ စမ်းသပ်တိုင်း actual loop rate သည်လိုအပ်ချက်နှင့်ကိုက်ပြီး `dt` ကျော်လွန်မှုမရှိကြောင်း စစ်ပါ။
5. Pitch oscillation တဖြည်းဖြည်းမကြီးလာခြင်း၊ PWM သည် saturation တွင် ကြာရှည်မကပ်ခြင်းနှင့် safety cutoff အလုပ်လုပ်ခြင်းတို့ကို စစ်ပါ။ Run တစ်ခုချင်းစီတွင် gain တစ်ခုသာပြောင်းပြီး ထပ်တလဲလဲစမ်းပါ။ အခြေအနေယိုယွင်းလာလျှင် ချက်ချင်း motor power ဖြတ်ပါ။
6. Angle loop တည်ငြိမ်မှသာ speed loop ကိုထည့်စမ်းပါ။ လက်ရှိ config တွင် speed နှင့် position hold နှစ်ခုစလုံး ပိတ်ထားသည်။

Measured `f_motor_bw`, `τ`, test load, ဘက်ထရီအခြေအနေ၊ actual `dt` အနိမ့်/ပျမ်းမျှ/အမြင့်၊ left/right ကွာခြားချက်နှင့် saturation ဖြစ်/မဖြစ်တို့ကို စမ်းသပ်မှတ်တမ်းတွင် ရေးထားပါ။ တိုင်းတာချက်မရှိသေးသရွေ့ 500 Hz သည် code ၏ target ဖြစ်သည်ဟုသာဖော်ပြပြီး motor က ထို response ကို ပေးနိုင်သည်ဟု မဆိုပါနှင့်။

References:
- [Self-balancing controller လမ်းညွှန်](./control.md)
- [Angle-loop plant model နှင့် first-order approximation](./control_details_design.md)
- [Firmware control loop နှင့် encoder/motor update](./src/main.cpp)
- [Motor, PWM နှင့် loop configuration](./include/robot_config.h)
