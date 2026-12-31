# $\color{#00c853}{\text{Robot အတွက် အကြံပြုချက်များ}}$

ဤအကြံပြုချက်များသည် လက်ရှိ Penguin firmware နှင့် micro-ROS စမ်းသပ် sketch ကို အခြေခံထားသည်။ လုပ်ဆောင်မှုအစဉ်မှာ **local balance တည်ငြိမ်အောင်လုပ်ခြင်း → speed control အတည်ပြုခြင်း → micro-ROS command ပေါင်းစည်းခြင်း** ဖြစ်သည်။ Cybersecurity အကြံပြုချက်များကို ချန်ထားသော်လည်း motor စမ်းသပ်ရာတွင် physical power cutoff ကို အသင့်ထားပါ။

## $\color{red}{\text{အဆင့် ၁ — Local balance ကိုအရင်ပြီးစီးရန်}}$

- လက်ရှိ firmware သည် micro-ROS မလိုဘဲ ESP32-S3 ပေါ်တွင် 500 Hz balance loop ကို လည်ပတ်နိုင်သည်။ အရင်ဆုံး ROS/network မချိတ်ဘဲ angle loop ကိုတည်ငြိမ်အောင်လုပ်ပါ။
- ပထမစမ်းသပ်မှုများကို wheels-raised stand/catch rig ပေါ်တွင် low output ဖြင့်လုပ်ပြီး motor power ကို ချက်ချင်းဖြတ်နိုင်သည့် physical cutoff ကို လက်လှမ်းမီရာတွင်ထားပါ။
- ဘီးများမြှောက်ထားစဉ် IMU ဝင်ရိုးနှင့် sign၊ ဘယ်/ညာ motor correction direction၊ encoder sign နှင့် wheel တစ်ပတ်လျှင် count ကို စစ်ဆေးပါ။ Sign မှားနေပါက PID မညှိဘဲ config/wiring ကို ပြင်ပါ။
- `ENABLE_SPEED_HOLD=false` နှင့် `ENABLE_POSITION_HOLD=false` ထားပြီး angle PID ကိုသီးခြား tune လုပ်ပါ။ လက်ရှိ config တွင် `ANGLE_KI=11.0` ဖြစ်သော်လည်း comment က initial tuning အတွက် I ပိတ်ရန်ဆိုထားသောကြောင့် P/D တည်ငြိမ်သည်အထိ I ကို သုညထားပါ။
- Loop `dt`, pitch/rate, ဘယ်/ညာ PWM, encoder count နှင့် saturation ကို မှတ်တမ်းတင်ပါ။ Dashboard/Serial 10 Hz data တစ်ခုတည်းဖြင့် 500 Hz loop timing သို့မဟုတ် motor response ကို မအတည်ပြုပါနှင့်။
- **ပြီးမြောက်စံ:** ထပ်ခါတလဲလဲ run များတွင် upright balance တည်ငြိမ်ခြင်း၊ မမျှော်လင့်ဘဲ disarm မဖြစ်ခြင်း၊ PWM ကြာရှည် saturation မဖြစ်ခြင်းနှင့် sensor/control-loop fault မရှိခြင်း။

## $\color{red}{\text{အဆင့် ၂ — မောင်းနှင်ရန် speed loop ကို tune လုပ်ရန်}}$

- Local angle balance တည်ငြိမ်ပြီးမှ `ENABLE_SPEED_HOLD` ကို စမ်းသပ်ပါ။ Encoder scale/sign ကို အတည်ပြုပြီး `targetSpeed=0` မှစ၍ wheel speed ကို သုညသို့ပြန်ထိန်းနိုင်ကြောင်း စစ်ပါ။
- Speed PID ကို low target ဖြင့် တဖြည်းဖြည်း tune လုပ်ပြီး command လွှတ်ခြင်း၊ command timeout ဖြစ်ခြင်းတို့တွင် စက်အရှိန်ကို ထိန်းချုပ်နိုင်ကြောင်း အတည်ပြုပါ။ `MAX_SPEED_MPS` နှင့် `REMOTE_MAX_SPEED_MPS` သည် target cap များသာဖြစ်ပြီး actual speed limit မဟုတ်ပါ။
- အစပိုင်း micro-ROS teleop အတွက် position hold မလိုပါ။ Speed hold နှင့် acceleration limit/ramp ကို အရင်တည်ငြိမ်စေပြီးမှ position hold ကို သီးခြားစဉ်းစားပါ။

## $\color{red}{\text{PID တည်ငြိမ်ပြီးနောက် မောင်းနှင်ပုံနှင့် motor အရွယ်အစား}}$

### $\color{cyan}{\text{ပထမဆုံး မောင်းနှင်စမ်းသပ်ပုံ}}$

1. Firmware က IMU calibration ပြီးကြောင်းပြပြီး robot ကို upright ထားနိုင်ချိန်မှ physical BOOT ခလုတ်ဖြင့် arm လုပ်ပါ။ Local angle loop က motor PWM ကို အမြဲထိန်းရမည်။
2. **လက်ရှိ firmware သတိပြုရန်:** `ENABLE_SPEED_HOLD=false` ဖြစ်နေသောကြောင့် `/drive` သို့မဟုတ် `/cmd_vel` မှ forward/backward speed target ပို့ရုံဖြင့် wheel speed ကို မထိန်းနိုင်ပါ။ Speed loop ကို tune လုပ်ပြီး အတည်ပြုကာမှ ဖွင့်ပါ။
3. စတင်စမ်းသပ်ရာတွင် `0.03–0.05 m/s` ခန့်သာတောင်းပြီး telemetry တွင် `v_target`, `v_actual`, pitch နှင့် PWM ကိုစောင့်ကြည့်ပါ။ လက်ရှိ `REMOTE_MAX_SPEED_MPS` သည် `0.10 m/s` ဖြစ်သော်လည်း ၎င်းသည် actual speed hard limit မဟုတ်ပါ။
4. လက်ရှိ `/drive` interface သည် `v` (m/s), `t` (degree/s) ကို လက်ခံသည်။ micro-ROS မှ `/cmd_vel` (`geometry_msgs/msg/Twist`) သုံးလျှင် `linear.x` ကို m/s၊ `angular.z` ကို rad/s ဟုယူပြီး လက်ရှိ turn unit သို့ မှန်ကန်စွာပြောင်းပါ။ ROS command ကို `400 ms` မပြည့်မီ ထပ်မံပို့ပါ။ Command လွှတ်ခြင်း သို့မဟုတ် timeout ဖြစ်ခြင်းတွင် target သုညဖြစ်မည်။
5. Command ပြောင်းလဲမှုကို firmware အတွင်း acceleration/deceleration ramp ဖြင့် ကန့်သတ်ပြီး low target မှ စပါ။ Target သုညထားခြင်းသည် hard brake မဟုတ်ပါ။ Speed loop အလုပ်လုပ်ပြီး တည်ငြိမ်စွာ tune လုပ်ထားမှသာ အရှိန်ကို သုညသို့ ထိန်းချုပ်လျှော့ချနိုင်သည်။

### $\color{cyan}{\text{1 kg စက်အတွက် အကြမ်းဖျဉ်း motor ရွေးချယ်မှု}}$

အောက်ပါတွက်ချက်မှုသည် စုစုပေါင်း mass `1 kg`, wheel diameter `0.082 m` (လက်ရှိ `robot_config.h` တန်ဖိုး), level-floor target speed `0.3–0.5 m/s` ကို ယူဆထားသော **အစပြုရွေးချယ်မှု** သာဖြစ်သည်။ အခြားစာတမ်းတွင် `0.067 m`၊ micro-ROS နမူနာတွင် `0.065 m` ဟု ကွဲနေသောကြောင့် motor မဝယ်မီ wheel ကိုတိုင်းပြီး config ကိုညှိပါ။

Wheel output speed ကို အောက်ပါအတိုင်းတွက်သည်:

```text
wheel_rpm = 60 × target_speed_mps / (π × wheel_diameter_m)
```

| ရည်ရွယ်သည့် မြေပြင်အမြန်နှုန်း | 82 mm wheel ၏ loaded wheel RPM | ခန့်မှန်း no-load gearbox output RPM |
|---:|---:|---:|
| 0.3 m/s | 70 rpm ခန့် | 105–140 rpm |
| 0.5 m/s | 116 rpm ခန့် | 175–235 rpm |

ထို့ကြောင့် `0.5 m/s` အထိ မောင်းလိုလျှင် rated battery voltage တွင် gearbox output no-load speed `180–250 rpm` ခန့်ရှိသော motor ကို စတင်စဉ်းစားနိုင်သည်။ `0.3 m/s` အောက်သာလိုလျှင် `105–140 rpm` ခန့်လည်း လုံလောက်နိုင်သည်။ No-load RPM သည် စက်ပေါ်ရှိ actual RPM မဟုတ်ဘဲ motor တစ်လုံးတည်းဖြင့် မောင်းနှင်နိုင်သည့်အမြန်နှုန်းအမြင့်ဆုံးနားဖြစ်သည်။

Torque ကိုလည်း gearbox **output shaft** တွင်တိုင်းပါ။ အကြမ်းဖျဉ်း traction တွက်ချက်မှု:

```text
torque_per_motor ≈ wheel_radius × mass × (acceleration + g × sin(slope)) / 2
```

`mass=1 kg`, `wheel_radius=0.041 m`, slope `15°`, acceleration `0.5 m/s²` ဟုယူလျှင် တစ်မော်တာလျှင် ideal torque `0.062 N·m` ခန့်ရသည်။ ထို slope/acceleration ရည်မှန်းချက်အတွက် အပူ၊ gearbox loss နှင့် transient များပါ ထည့်တွက်၍ **တစ်မော်တာလျှင် continuous output torque `0.15–0.20 N·m`, short peak `0.3–0.4 N·m`** ကို ရည်မှန်းပါ။ ဤသည် level floor ပေါ်တွင် ရိုးရိုး balance လုပ်ရန် အနည်းဆုံးသတ်မှတ်ချက်မဟုတ်ပါ။ Datasheet ရှိ stall torque ကို continuous torque ဟု မယူဆပါနှင့်။

> **မှတ်ချက် — စတင်ရွေးချယ်ရန် target:** စုစုပေါင်း mass `1 kg`, `82 mm` ဘီးနှင့် `0.3–0.5 m/s` မောင်းနှင်မှုအတွက် gearbox output no-load speed `180–250 rpm`၊ မော်တာတစ်လုံးလျှင် continuous torque `0.15–0.20 N·m` နှင့် ခဏတာ peak torque `0.3–0.4 N·m` ကို ရည်မှန်းပါ။ Torque အပိုင်းသည် slope `15°` နှင့် acceleration `0.5 m/s²` ပါဝင်သည့် conservative sizing ဖြစ်ပြီး level floor ပေါ် basic balance အတွက် မဖြစ်မနေလိုအပ်သည့် minimum မဟုတ်ပါ။

ဤ torque ခန့်မှန်းချက်သည် slope/acceleration အတွက်သာဖြစ်ပြီး balancing torque ကို အပြည့်အဝမော်ဒယ်မလုပ်ထားပါ။ COM အမြင့်၊ mass distribution၊ acceleration/tilt recovery ရည်မှန်းချက်၊ battery voltage နှင့် gearbox efficiency မသိဘဲ 1 kg တစ်ခုတည်းမှ တိကျသော torque ကို အာမခံမရပါ။ ထို့ကြောင့် အထက်ပါကိန်းများကို datasheet စစ်ဆေးရန်အစအဖြစ်သာသုံးပြီး motor-driver current, အပူနှင့် actual balancing response ကို စမ်းသပ်ပါ။

### $\color{cyan}{\text{အသုံးပြုမည့် JGA25-370 မော်တာအပေါ် သုံးသပ်ချက်}}$

ပေးထားသော Seeed `SKU 114090046` datasheet သည် 12 V တွင် no-load `350 rpm`, maximum-efficiency point `245 rpm` / `1.4 kgf·cm` (`≈0.137 N·m`) / `0.65 A`, stall torque `5.2 kgf·cm` / `2.2 A` ဟုဖော်ပြသည်။

သင်ဖော်ပြသော 12 V, `≈280 rpm` variant ကို Aslong ၏ ဇယားတွင် reduction ratio `21.3` ဟုဖော်ပြထားသည်: no-load `280 rpm`; rated-load `220 rpm`, `0.5 kgf·cm` (`≈0.049 N·m`), `0.45 A`; stall `1.7 kgf·cm` (`≈0.167 N·m`), `1.3 A`။ အဆိုပါ 280 rpm row သည် အရင်ခန့်မှန်းထားသော တစ်လုံးလျှင် continuous `0.15–0.20 N·m` နှင့် short-peak `0.3–0.4 N·m` တို့ထက် နိမ့်သည်။ Seeed နှင့် Aslong ကိန်းများသည် အနည်းငယ်ကွာခြားခြင်းမဟုတ်ဘဲ အတော်ကွာနေသောကြောင့် motor ပေါ်ရှိ label, reduction ratio နှင့် ရရှိထားသော supplier datasheet ကို ကိုက်ညီစစ်ဆေးပါ။ SKU/variant မတူသော datasheet တန်ဖိုးကို တိုက်ရိုက်မယူပါနှင့်။

82 mm wheel နှင့် `0.3–0.5 m/s` target အတွက် `70–117 rpm` ခန့်လိုသဖြင့် 280 rpm variant သည် speed အရ လုံလောက်သည်။ Aslong 280 rpm row ၏ rated-load torque `0.049 N·m` တစ်လုံးလျှင်ရှိပါက **1 kg စက်ကို level floor ပေါ်တွင် basic balancing စမ်းသပ်ရန် သုံးလို့ရနိုင်သော်လည်း torque margin က နည်းပြီး disturbance recovery ကို အာမမခံနိုင်ပါ**။ `0.15–0.20 N·m` အကြံပြုချက်သည် slope/acceleration margin အတွက်ဖြစ်ပြီး basic flat-floor balancing ၏ မဖြစ်မနေလိုအပ်ချက်မဟုတ်ပါ။ Stall torque ကို continuous torque အဖြစ်မယူဆပါနှင့်၊ motor ကို stall လုပ်၍လည်း မစမ်းပါနှင့်။

သင်၏ motor တွင် encoder ပါသည်ဟု အတည်ပြုထားသည်။ Encoder သည် wheel speed feedback အတွက် အသုံးဝင်သော်လည်း motor torque ကို မတိုးစေပါ။ Encoder count per wheel revolution နှင့် wiring/sign ကို တိုင်းပြီးမှ speed hold ကိုဖွင့်ပါ။ ပေးထားသော Seeed `SKU 114090046` PDF က encoder မပါသော variant ကိုဖော်ပြထားသောကြောင့် 280 rpm encoder ပါသည့် unit အတွက် Aslong ဇယားနှင့် မော်တာ၏ label/spec ကို ဦးစားပေးစစ်ဆေးပါ။

#### $\color{orange}{\text{မော်တာအသစ်ဝယ်ရန် spec}}$

1 kg စက်၊ `82 mm` ဘီး၊ `0.3–0.5 m/s` ရည်မှန်းချက်အတွက် မော်တာတစ်လုံးချင်းစီ၏ **gearbox output shaft** မှာ အောက်ပါ spec များကို ရှာပြီးဝယ်ပါ။

| စစ်ဆေးရမည့်အချက် | ဝယ်ယူရန် target | ဝယ်မီစစ်ရန် |
|---|---|---|
| မော်တာအမျိုးအစားနှင့် ဗို့အား | `12 V` brushed DC geared motor | လက်ရှိ motor driver နှင့် battery က 12 V motor ကို မောင်းနိုင်ရမည် |
| Output speed | Rated voltage တွင် no-load `180–250 rpm` ခန့် | `82 mm` ဘီးအတွက် `0.3–0.5 m/s` သွားရာတွင် loaded speed `70–117 rpm` ခန့်လိုသည်။ `280 rpm` ကဲ့သို့ အနည်းငယ်ပိုမြန်ခြင်းကို speed တစ်ခုတည်းကြောင့် မပယ်ပါနှင့် |
| Continuous output torque | အနည်းဆုံး `0.15 N·m`; ဖြစ်နိုင်လျှင် `0.15–0.20 N·m` | Gearbox output တွင် rated/continuous torque ဖြစ်ကြောင်းစစ်ပါ။ Stall torque ကို continuous torque အစား မတွက်ပါနှင့် |
| Short peak output torque | `0.3–0.4 N·m` ခန့် | Peak torque ကြာချိန်နှင့် လိုအပ်သော current ကို datasheet မှစစ်ပါ။ Stall torque တစ်ခုတည်းနဲ့ peak ကို မဆုံးဖြတ်ပါနှင့် |
| Encoder | Quadrature encoder ပါဝင်ပြီး resolution သတ်မှတ်ထားသောမော်တာ | Encoder resolution ကို gearbox ထွက်ပြီးနောက် ဘီးတစ်ပတ်လျှင် count ဘယ်လောက်ရမည်ဆိုတာ သေချာဖော်ပြထားရမည်။ ESP32 input နှင့် count rate ကိုက်ညီမှုကို စစ်ပါ |
| လျှပ်စစ်နှင့် mechanical ကိုက်ညီမှု | Driver/battery current နှင့် ကိုက်ညီပြီး ဘီး/ကိုယ်ထည်နှင့် တပ်ဆင်နိုင်ခြင်း | Rated current, stall current, shaft အရွယ်အစား၊ mounting နှင့် ဘယ်/ညာ motor တူညီမှုကို စစ်ပါ |

ဤ torque target များသည် slope `15°` နှင့် acceleration `0.5 m/s²` ကို ထည့်တွက်ထားသော အကြမ်းဖျဉ်းရွေးချယ်မှုဖြစ်ပြီး၊ level floor ပေါ် basic balancing အတွက် အာမခံချက် သို့မဟုတ် တိကျသော minimum မဟုတ်ပါ။ ဝယ်ယူမီ datasheet သည် မော်တာ၏ တကယ့် voltage၊ gear ratio နှင့် encoder ပါ/မပါ variant ကိုက်ညီကြောင်း အတည်ပြုပါ။ Driver နှင့် battery က peak current ကို မပံ့ပိုးနိုင်လျှင် torque rating မြင့်သည့် motor ကိုသာ ဝယ်ခြင်းဖြင့် ပြဿနာမဖြေရှင်းနိုင်ပါ။

## $\color{red}{\text{အဆင့် ၃ — micro-ROS architecture ကိုရွေးချယ်ရန်}}$

- [micro-ROS စမ်းသပ် sketch](./Test_code/micro_ros_motor_driver/micro_ros_motor_driver.ino) ကို Penguin firmware ထဲ တိုက်ရိုက် flash/merge မလုပ်ပါနှင့်။ ၎င်းသည် motor ကိုတိုက်ရိုက်မောင်းသော wheel-speed PID နမူနာဖြစ်ပြီး လက်ရှိ MPU balance loop နှင့် BOOT arm flow မပါဝင်ပါ။
- စမ်းသပ် sketch ၏ [robot_config.h](./Test_code/micro_ros_motor_driver/robot_config.h) သည် ESP32-WROOM အတွက် GPIO၊ `WHEEL_DIAMETER_M=0.065`, `WHEEL_BASE_M=0.160`, `ENCODER_COUNTS_PER_REV=600` ကို သုံးထားသည်။ Penguin ၏ ESP32-S3 pin များနှင့် လက်ရှိ `0.082 m`, `0.190 m`, `1320` count တို့နှင့် မတူပါ။ Penguin ၏ တိုင်းတာထားသော config ကိုသာ အသုံးပြုပါ။
- micro-ROS ကို motor PWM ကိုတိုက်ရိုက်ထိန်းချုပ်သည့် ဒုတိယ controller အဖြစ်မဟုတ်ဘဲ **velocity target ပို့ပေးသည့် input** အဖြစ်သာ ပေါင်းပါ။ 500 Hz local balance loop က IMU ကိုဖတ်ပြီး motor PWM ကို သီးခြားထိန်းချုပ်နေစေရမည်။ micro-ROS callback သည် command ကိုစစ်ဆေးပြီး လက်ရှိ `setRemoteCommand()`/target path ထဲသို့သာ ထည့်ပေးရမည်။
- ROS 2 `/cmd_vel` အတွက် `geometry_msgs/msg/Twist` သုံးနိုင်သည်။ `linear.x` သည် m/s ဖြစ်ပြီး `angular.z` သည် rad/s ဖြစ်သောကြောင့် လက်ရှိ firmware ၏ turn target (degree/s) သို့ ပြောင်းရာတွင် unit/sign ကိုစစ်ပါ။ NaN/Inf နှင့် သတ်မှတ် limit ကျော်သော command များကို လက်မခံပါနှင့်။
- micro-ROS executor ကို balance loop ထဲတွင် block မဖြစ်စေပါနှင့်။ သီးခြား communication task ဖြင့် spin လုပ်ပြီး command ကို thread-safe နည်းဖြင့်သာ balance loop ထံပေးပါ။ Agent/link ပျောက်သည့်အခါ command timeout ဖြင့် speed/turn target သုညသို့ ပြန်သွားရမည်။ micro-ROS command က physical BOOT arm ကို အစားမထိုးရပါ။

## $\color{red}{\text{အဆင့် ၄ — Network နှင့် build ကိုပြင်ဆင်ရန်}}$

- ROS 2 computer နှင့် ESP32 တို့ အပြန်အလှန်ရောက်နိုင်သည့် network topology ကို အရင်ရွေးပါ။ လက်ရှိ firmware သည် `WiFi.mode(WIFI_AP)` ဖြင့် Penguin AP ဖန်တီးသည်။ micro-ROS sketch က SSID/password နှင့် Agent IP ထည့်၍ Wi-Fi transport စတင်သည့်ပုံစံဖြစ်သောကြောင့် ဒီနှစ်ခုကို တိုက်ရိုက်ပေါင်းမည်ဟု မယူဆပါနှင့်။
- ရွေးချယ်စရာမှာ ESP32 ကို ROS computer ရှိ router ၏ Wi-Fi သို့ချိတ်ခြင်း၊ သို့မဟုတ် Penguin AP ကိုဆက်သုံးမည်ဆိုလျှင် micro-ROS UDP transport က AP mode ကို ထောက်ပံ့ကြောင်း အတည်ပြုခြင်းဖြစ်သည်။ Agent IP, UDP port `8888`, subnet နှင့် host firewall ကိုလည်း စစ်ပါ။
- ROS 2 distro, `micro_ros_arduino`/ESP32-S3 support နှင့် host-side micro-ROS Agent version ကို တစ်ခုနှင့်တစ်ခု ကိုက်ညီစွာ ရွေးပါ။ လက်ရှိ [platformio.ini](./esp32_self_balancing/platformio.ini) တွင် micro-ROS dependency မသတ်မှတ်ရသေးသလို test sketch အတွက် PlatformIO project config လည်း မရှိသေးပါ။ Library/version အတည်ပြုပြီးမှ dependency နှင့် build target ကို ထည့်ပါ။
- ပထမဆုံး စမ်းသပ်ရာတွင် `/cmd_vel` ကို receive/log လုပ်ရုံသာပြု၍ balance loop, arm state နှင့် motor output ကို မထိခိုက်ကြောင်း စစ်ပါ။ ထို့နောက် wheels-raised rig ပေါ်တွင် အလွန်နိမ့်သော command ဖြင့် စမ်းပြီး၊ Agent ဖြုတ်/command ရပ်ချိန် target သုညသို့ပြန်ကြောင်း အတည်ပြုမှသာ ကြမ်းပြင်ပေါ်စမ်းပါ။
- `/odom` ကို နောက်အဆင့်တွင်သာ ထည့်ပါ။ Encoder count convention, wheel diameter နှင့် track width ကို အတည်ပြုပြီးမှ odometry သည် ယုံကြည်ရမည်။ စမ်းသပ် sketch ၏ wheel geometry/count ကို Penguin အတွက် မကူးပါနှင့်။

## $\color{red}{\text{ပြီးမြောက်မှု စစ်ဆေးစာရင်း}}$

| အဆင့် | ပြီးမြောက်ကြောင်း သတ်မှတ်ချက် |
|---|---|
| Balance | micro-ROS မပါဘဲ ထပ်ခါတလဲလဲ upright balance ရခြင်း |
| Speed loop | Zero နှင့် low-speed target များကို တည်ငြိမ်စွာလိုက်ခြင်း၊ timeout တွင် target သုညဖြစ်ခြင်း |
| Motor sizing | တကယ့် wheel diameter၊ output RPM/torque နှင့် motor-driver current ကို datasheet/စမ်းသပ်ချက်ဖြင့်စစ်ခြင်း |
| ROS connection | Agent နှင့် node ချိတ်ဆက်ပြီး `/cmd_vel` ကို unit မှန်ကန်စွာ လက်ခံခြင်း |
| Integration | ROS ချိတ်/ပြတ်ချိန်တွင် local 500 Hz balance timing နှင့် BOOT arm behavior မပြောင်းခြင်း |
| Odometry (နောက်မှ) | တိုင်းတာထားသော geometry နှင့် encoder scale ဖြင့် `/odom` ရလဒ်စစ်ဆေးပြီးမှ အသုံးပြုခြင်း |

## $\color{red}{\text{သတိပေးချက် — PID တန်ဖိုးနှင့် windup စစ်ဆေးရန်}}$

`control.md` တွင် `ANGLE_KP` နှင့် `ANGLE_KI` ကို `35` ဟုဖော်ပြထားသော်လည်း လက်ရှိ source config [robot_config.h](./esp32_self_balancing/include/robot_config.h) တွင် နှစ်ခုလုံး `11.0` ဖြစ်သည်။ လက်တွေ့အသုံးပြုနေသောတန်ဖိုးကို အတည်ပြုရာတွင် စာတမ်းထက် build/flash လုပ်ထားသည့် firmware နှင့် config ကို ဦးစားပေးစစ်ပါ။

Angle PID တွင် output saturation ကိုကန့်သတ်ပြီး integral windup ကိုလျှော့ချသည့် logic ရှိသော်လည်း setpoint ကျော်ပြီး ပြန်မလာခြင်းကို windup တစ်ခုတည်းကြောင့်ဟု မဆုံးဖြတ်ပါနှင့်။ `pitch`, `angle_ref`, `angle_i`, `balance`, `pwm_left/right` telemetry ကိုတွဲကြည့်ပြီး I-term စုပုံမှု၊ output saturation၊ PID gain နှင့် motor/IMU sign များကို စစ်ပါ။

References:
- [README.md](./README.md)
- [Robot configuration](./esp32_self_balancing/include/robot_config.h)
- [Control guide](./esp32_self_balancing/control.md)
- [Safety and tuning roadmap](./esp32_self_balancing/to_do.md)
- [Motor bandwidth test guide](./esp32_self_balancing/motor_bandwidth_test.md)
- [IMU and gyro calibration guide](./esp32_self_balancing/gyro.md)
- [micro-ROS motor-driver example](./Test_code/micro_ros_motor_driver/micro_ros_motor_driver.ino)
- [micro-ROS example configuration](./Test_code/micro_ros_motor_driver/robot_config.h)
- [Seeed JGA25-370 SKU 114090046 datasheet](https://media.digikey.com/pdf/Data%20Sheets/Seeed%20Technology/114090046_Web.pdf)
- [Aslong 25 mm Micro Spur Gear Motor datasheet](https://www.aslongdcmotor.com/photo/aslongdcmotor/document/26548/25mm%20Micro%20Spur%20Gear%20Motor_PDF00.pdf)
