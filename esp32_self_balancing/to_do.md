# $\color{#00c853}{\text{Performance ရရှိရန် လုပ်ဆောင်ရန်စာရင်း}}$

ရည်ရွယ်ချက်သည် reference balancer ၏ code ကိုတူအောင်ကူးခြင်းမဟုတ်ဘဲ Penguin ၏ hardware ပေါ်တွင် တည်ငြိမ်သော balance၊ ထိန်းချုပ်နိုင်သောမောင်းနှင်မှုနှင့် အန္တရာယ်ကင်းသော braking ကို ရရှိရန်ဖြစ်သည်။ Reference project ၏ gains နှင့် LQR/NN weights များသည် ထို project ၏ စက်အတွက်ဖြစ်ပြီး Penguin အတွက် အတည်ပြုထားခြင်းမရှိပါ။

လက်ရှိ source တွင် `ENABLE_SPEED_HOLD=false` ဖြစ်သည်။ ထို့ကြောင့် angle loop တစ်ခုတည်းက pitch ကိုထိန်းသော်လည်း wheel speed ကို သုညသို့ပြန်မထိန်းပါ။ Firmware ပေါ်ရှိ stored settings နှင့် source config မတူနိုင်သောကြောင့် အောက်ပါအဆင့်များတွင် တကယ်အသုံးပြုနေသည့် firmware နှင့် parameter များကို ဦးစွာအတည်ပြုပါ။

## $\color{red}{\text{အဆင့် ၁ — လက်ရှိအခြေအနေကို ကာကွယ်မှတ်တမ်းတင်ရန်}}$

- [ ] Robot ကိုပိတ်ပြီးမှ source ပြင်ဆင်ခြင်း၊ build လုပ်ခြင်းနှင့် flash လုပ်ခြင်းပြုပါ။ Runaway ဖြစ်ပါက အနီးကပ်မဖမ်းဘဲ လုံခြုံစွာရောက်နိုင်သည့် power cutoff ကိုသုံးပါ။
- [ ] `/home/zyme/build_mode/esp32-brushed-balancer-public` တွင် ရှိပြီးသား ပြင်ဆင်ချက်များကို backup/commit သို့မဟုတ် branch ဖြင့် ထိန်းသိမ်းပါ။ စစ်ဆေးချိန်တွင် reference clone တွင် tracked file များစွာ ပြင်ဆင်ထားပြီးသားဖြစ်သည်။ မသိသောပြင်ဆင်ချက်များကို reset/revert မလုပ်ပါနှင့်။
- [ ] Clone ၏ HEAD commit၊ working-tree diff၊ PlatformIO environment နှင့် build ရလဒ်ကို မှတ်တမ်းတင်ပါ။ Penguin project နှင့် clone project ကို သီးခြားထားပြီး ဘယ် project ကို build/flash လုပ်မည်ကို အမြဲစစ်ပါ။
- [ ] Firmware ပေါ်မှ အမှန်တကယ် PID/limit values များကို web settings သို့မဟုတ် telemetry မှ မှတ်တမ်းတင်ပါ။ Reference project သည် setting များကို flash/NVS ထဲသိမ်းထားနိုင်ပြီး `config.h` ထဲက default သည် အသုံးပြုနေသည့်တန်ဖိုး မဖြစ်နိုင်ပါ။
- [ ] လက်ရှိ firmware ကိုမပြောင်းမီ baseline telemetry ကိုသိမ်းပါ။ အနည်းဆုံး `pitch`, `rate`, `angle_ref`, `balance`, ဘယ်/ညာ PWM, `v_target`, `v_actual`, `armed`, `speed_hold` နှင့် missed-sample/loop timing ကို မှတ်တမ်းတင်ပါ။

## $\color{red}{\text{အဆင့် ၂ — စက်နှင့် power system ကိုတိုင်းတာရန်}}$

- [ ] Reference README ၏ hardware ကို Penguin နှင့်တစ်ခုချင်း နှိုင်းယှဉ်ပါ။ Reference စက်မှာ ESP32-S3, MPU မိသားစု IMU, BTS7960 driver နှစ်ခု၊ JGB37-520 12 V motor, 67 mm wheel, 3S battery ဖြစ်ပြီး mass `1.03 kg`, axle အထက် COM `68 mm` ဟုဖော်ပြထားသည်။ Penguin အတွက် တူသည်ဟု မယူဆဘဲ တကယ့်အစိတ်အပိုင်းကို စစ်ဆေးပါ။
- [ ] စက်၏ mass၊ wheel radius/diameter၊ axle မှ COM အမြင့်၊ track width၊ motor အမှတ်တံဆိပ်/rated voltage၊ gearbox ratio၊ encoder counts per wheel revolution နှင့် battery အားပြည့်/အနိမ့် voltage ကို တိုင်းတာ၍ မှတ်ပါ။
- [ ] BTS7960 board, motor, battery, regulator, wire, connector တို့၏ အများဆုံး voltage/current နှင့် အပူကန့်သတ်ချက်ကို အတည်ပြုပါ။ စက်တစ်ခုလုံး၏ rating မသေချာမီ battery voltage မတိုးပါနှင့်။
- [ ] ဘီး၊ gearbox နှင့် frame တွင် friction, looseness, backlash, tire slip, wiring ပြတ်တောက်မှုနှင့် IMU လှုပ်ခါမှု ရှိ/မရှိ စစ်ပါ။ IMU ကို frame ပေါ်တွင် တင်းကျပ်စွာတပ်ပါ။

## $\color{red}{\text{အဆင့် ၃ — sensor, sign နှင့် timing ကိုစစ်ရန်}}$

- [ ] IMU တပ်ဆင်ထားသည့် တကယ့် axes နှင့် `IMU_FORWARD_IS_X` mapping ကို ကိုက်ညီစေပါ။ Robot ကိုရှေ့သို့ အနည်းငယ်စောင်းလျှင် pitch sign သည် သတ်မှတ်ထားသော convention အတိုင်းပြောင်းရမည်။ Axis မသေချာမီ gain မညှိပါနှင့်။
- [ ] Robot မလှုပ်ဘဲ startup gyro calibration လုပ်ပါ။ ရပ်နေသည့်အချိန် pitch/rate log ကိုကြည့်ပြီး sensor bias, wiring နှင့် vibration ကို စစ်ဆေးပါ။
- [ ] Motor power ကိုဖြုတ်ထားပြီး ဘီးတစ်ဖက်စီကို ရှေ့သို့လက်ဖြင့်လှည့်ကာ encoder counts နှင့် `vL`, `vR` sign ကိုစစ်ပါ။ ဘီးနှစ်ဘီးလုံး ရှေ့သို့လှည့်သည့်အခါ speed sign တူရမည်။ Encoder polarity ကိုမှန်အောင်လုပ်ပြီးမှ speed loop သုံးပါ။
- [ ] ဘီးများကို မြှောက်ထားသည့်အခါသာ low-output motor direction စစ်ဆေးပါ။ Forward tilt ကိုတုပလျှင် နှစ်ဘီးစလုံးသည် robot အောက်သို့ဝင်လာမည့် ရှေ့ဘက်ကိုလှည့်ရမည်။ အမှားရှိလျှင် gain ကို negative မလုပ်ဘဲ IMU/motor sign ကိုပြင်ပါ။
- [ ] Control loop သည် IMU sample တစ်ခုစီနှင့် အချိန်မီလည်ပတ်ကြောင်းစစ်ပါ။ 500 Hz loop timing, stale/missed sample, I2C error နှင့် motor update latency ကို log လုပ်ပါ။ Telemetry ကိုသာ 10 Hz ကြည့်ခြင်းဖြင့် loop timing ကို မသက်သေပြနိုင်ပါ။

## $\color{red}{\text{အဆင့် ၄ — PID balance ကိုအရင်တည်ငြိမ်စေရန်}}$

- [ ] PID controller တစ်ခုတည်းကိုရွေးပြီး LQR/NN ကိုမဖွင့်သေးပါနှင့်။ Reference project ၏ control structure ကို အယူအဆအဖြစ်သုံးနိုင်သည် — angle loop 500 Hz, speed loop 100 Hz, position loop 20 Hz — သို့သော် code, axis convention နှင့် gain များကို Penguin အတွက် သီးခြားစစ်ပါ။
- [ ] Robot ကို မလွတ်လပ်စွာမောင်းထွက်နိုင်အောင် ထိန်းနိုင်သော test rig/ကာရံအသုံးပြုပြီး emergency cutoff ကိုလက်လှမ်းမီရာတွင်ထားပါ။ လက်ဖြင့်ကိုင်ပြီး ဘီးများလှည့်စေခြင်းကို tuning test အဖြစ်မသုံးပါနှင့်။
- [ ] Speed နှင့် position loop ပိတ်ထားစဉ် angle loop ကိုတည်ငြိမ်စေပါ။ `ANGLE_KI=0` မှစ၍ P ကိုသေးငယ်စွာတိုးပြီး တုံ့ပြန်မှုနှေးလျှင်သာတိုးပါ။ တုန်ခါမှုဖြစ်လာလျှင် P ကိုလျှော့ပါ။ Gyro-rate D ကို အနည်းငယ်ချင်းညှိ၍ damping ရှာပြီးမှ I ကို လိုအပ်ပါက သုညမှဖြည်းဖြည်းထည့်ပါ။
- [ ] `ANGLE_TRIM_DEG`/`theta_ref` ကို balance ဖြစ်သည့် တကယ့် neutral angle အတွက်သာ ချိန်ပါ။ Trim သည် wheel-speed brake မဟုတ်ပါ။
- [ ] Angle output/PWM ±100% တွင်ကြာကြာကပ်လျှင် P ထပ်တိုးခြင်းမပြုပါနှင့်။ ထိုအချိန်တွင် output saturation ဖြစ်နေသည်။ Motor torque/current, battery voltage sag, driver အပူ, tire grip, friction, mass/COM နှင့် sign/timing ကိုစစ်ပါ။

## $\color{red}{\text{အဆင့် ၅ — encoder speed hold ကိုသတိဖြင့် tune လုပ်ရန်}}$

- [ ] Encoder sign နှင့် speed scale မှန်ပြီး angle loop ထိန်းနိုင်မှ speed hold ကိုစမ်းပါ။ ပထမစမ်းသပ်မှုတွင် position hold ပိတ်ပြီး speed target သုညဖြစ်ကြောင်း telemetry မှအတည်ပြုပါ။
- [ ] Speed loop သည် `v_target - v_actual` မှ lean/angle correction ထုတ်ပေးရမည်။ Reference PID cascade တွင် speed loop သည် 100 Hz PI ဖြစ်ပြီး lean ကို `theta_max` ဖြင့်ကန့်သတ်သည်။ Penguin တွင်လည်း output limit နှင့် anti-windup ကိုစစ်ပါ။
- [ ] `SPEED_KI=0` ဖြင့် P ကိုသေးငယ်သောတန်ဖိုးမှ စ၍ speed error ကိုအနည်းငယ်ပြောင်းကာ trend ကိုကြည့်ပါ။ စက်လှုပ်ရှားမှုစတင်ခြင်း သို့မဟုတ် oscillation ဖြစ်ခြင်းရှိပါက gain တိုးခြင်းရပ်ပြီး target sign, encoder scale, sampling window, loop polarity နှင့် saturation ကိုစစ်ပါ။
- [ ] D သုံးပါက speed derivative ကို filter လုပ်ထားပြီး noise မချဲ့ကြောင်းစစ်ပါ။ တည်ငြိမ်သော P response ရပြီးမှ I ကိုသေးငယ်စွာထည့်ပါ။ တစ်ကြိမ်လျှင် parameter တစ်ခုသာပြောင်းပြီး run တစ်ခုစီ၏ firmware/gain ကိုမှတ်ပါ။
- [ ] အမှန်တကယ်စက်ရွေ့သည့်အမြန်နှုန်းသည် သုညသို့ပြန်ကျလာခြင်း၊ drive command လွှတ်ချိန်တွင် မပြေးထွက်ခြင်းနှင့် speed/angle oscillation မရှိခြင်းကို log ဖြင့် အတည်ပြုပါ။ `MAX_SPEED_MPS` သို့မဟုတ် remote target cap သည် actual wheel speed ကို hard limit မလုပ်ပါ။

## $\color{red}{\text{အဆင့် ၆ — drive command နှင့် position hold}}$

- [ ] Drive target ကို လက်ရှိ low limit မှစပြီး acceleration ramp ဖြင့်သာ ပြောင်းပါ။ Reference project တွင် `DRIVE_ACC` သီးခြားရှိသည်; အဲဒီတန်ဖိုးကို တိုက်ရိုက်ကူးမည့်အစား Penguin ၏ grip, motor နှင့် braking response ကိုကြည့်ပြီးရွေးပါ။
- [ ] Command timeout သည် target ကို သုညပြန်ထားခြင်းသာဖြစ်ပြီး braking guarantee မဟုတ်ကြောင်း သတိပြုပါ။ Speed hold ဖွင့်ပြီး တည်ငြိမ်နေမှသာ zero target သို့ decelerate လုပ်နိုင်သည်။
- [ ] Speed hold တည်ငြိမ်မှသာ position hold ထည့်ပါ။ Position loop သည် `position error` မှ speed target ထုတ်ပေးပြီး `MAX_SPEED_MPS` ဖြင့် target ကိုကန့်သတ်သည်။ Position loop ဖွင့်ခြင်းသည် speed loop tuning ကို အစားမထိုးပါ။
- [ ] ရှေ့/နောက် command ကို အနည်းငယ်သာပေးပြီး လွှတ်သည့်အခါ speed, stopping distance, angle peak နှင့် overshoot ကိုတိုင်းပါ။ Target acceleration နှင့် actual acceleration ကို သီးခြားမှတ်တမ်းတင်ပါ။

## $\color{red}{\text{အဆင့် ၇ — advanced controller များနှင့် performance အတည်ပြုခြင်း}}$

- [ ] PID cascade သည် ထပ်ခါတလဲလဲစမ်းသပ်ရာတွင် တည်ငြိမ်မှသာ LQR ကိုစဉ်းစားပါ။ Reference `tools/robot_model.py` တွင် Penguin ၏ mass, COM, wheel/motor constant နှင့် supply values ကိုတိုင်းတာပြီးထည့်ကာ `lqr_design.py check`, `gains`, `simulate` ရလဒ်များကိုစစ်ပါ။ Reference LQR gain များကို မကူးပါနှင့်။
- [ ] Neural network ကိုနောက်ဆုံးမှသာ စဉ်းစားပါ။ Reference network သည် ၎င်း၏ LQR ကိုလိုက်အောင် train ထားသည်; Penguin ၏ model/gains ပြောင်းလျှင် weights များလည်း မသက်ဆိုင်တော့ပါ။ PID fallback နှင့် controller handover ကို ဦးစွာစစ်ပါ။
- [ ] တူညီသော safe test, battery state, load နှင့် command ကို run အများအပြားလုပ်ပြီး angle အမြင့်ဆုံး, settling time, overshoot, stopping distance, PWM saturation, missed samples နှင့် motor/driver temperature ကို နှိုင်းယှဉ်ပါ။
- [ ] အောင်မြင်မှုကို “upright ဖြစ်နိုင်ခြင်း” တစ်ခုတည်းမဟုတ်ဘဲ stable idle, သေးငယ်သော drive command ကိုလိုက်နိုင်ခြင်း, command လွှတ်လျှင် ယုံကြည်ရစွာနှေးခြင်း, sustained saturation/oscillation မရှိခြင်း, repeated runs တွင် fall မဖြစ်ခြင်းဖြင့် သတ်မှတ်ပါ။
- [ ] ပြောင်းလဲမှုတိုင်းအတွက် firmware hash/commit, config values, test conditions နှင့် log ကိုသိမ်းပါ။ စမ်းသပ်နေစဉ် flash လုပ်ခြင်း၊ မသိသော setting များကိုပြောင်းခြင်း၊ အားကြီးစွာတွန်းစမ်းခြင်း မလုပ်ပါနှင့်။

## $\color{red}{\text{Reference နှင့် Penguin ၏ ကွာခြားချက်}}$

Reference README တွင် sample robot ၏ dimension/mass နှင့် drive tuning workflow ကိုဖော်ပြထားသည်။ Clone ထဲက `config.h` default များသည် အဲဒီ sample robot အတွက်ဖြစ်သည်။ Penguin ၏လက်ရှိ source သည် simple angle/speed/position controller ဖြစ်ပြီး speed hold ပိတ်ထားသည်။ Reference project တွင် သီးခြား estimator, encoder peripheral counter, sample-synchronized control task, persistent web parameters, PID cascade, LQR နှင့် neural-network controller ရှိသည်။ Performance ရရှိရန် အစဉ်မှာ **hardware/sign verification → angle PID → speed hold → drive ramp → position hold → optional LQR** ဖြစ်သည်။

References:
- [Penguin control guide](./control.md)
- [Penguin configuration](./include/robot_config.h)
- [Penguin control loop](./src/main.cpp)
- [Reference README](../../build_mode/esp32-brushed-balancer-public/README.md)
- [Reference configuration](../../build_mode/esp32-brushed-balancer-public/src/config.h)
- [Reference PID cascade](../../build_mode/esp32-brushed-balancer-public/src/controllers/pid_cascade.cpp)
- [Reference balancer loop](../../build_mode/esp32-brushed-balancer-public/src/control/balancer.cpp)
- [Reference attitude estimator](../../build_mode/esp32-brushed-balancer-public/src/estimation/attitude.cpp)
- [Reference odometry](../../build_mode/esp32-brushed-balancer-public/src/estimation/odometry.cpp)
- [Reference LQR design model](../../build_mode/esp32-brushed-balancer-public/tools/robot_model.py)
