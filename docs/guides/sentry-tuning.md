# 哨兵整车运动算法与分阶段调参手册

本手册基于实机 3D 模型（`一个烧饼.STEP`）与当前 `sentry` 分支固件编写，覆盖 **2 舵轮 + 2 从动全向轮底盘**、**共轴双 Yaw 云台（大 Yaw 360° + 小 Yaw ~180°）**、**四连杆 Pitch + 重力补偿** 的完整离线算法选型与上电实操步骤。

---

## 一、底盘结构分析与最佳运动算法

### 1.1 实测机械结构（来自 CAD + 实机接线确认）
- **驱动配置**：2 主动对角舵轮 + 2 从动 Ø153 mm 全向支撑轮（无动力、平面内自由滚滑，不引入额外运动学约束）。
- **几何参数**：
  - 两舵轮对称位于 `(±184, ±184) mm`，旋转半径 $R = 184\sqrt{2} = 0.2602\text{ m}$，对角轴距 $0.5204\text{ m}$。
  - 舵轮包胶外径 $96\text{ mm}$（半径 $r = 0.048\text{ m}$），控制器约束偏心方向，轮速解算仍采用中心舵轮近似，未补偿偏心距引起的附加速度。
  - 舵向 GM6020 为 **1:1 直驱、转子朝下**（A/B 两轮同极性，与转子朝上的小 Yaw 极性相反）。
- **实测底盘坐标系（FLU，零 45° 误差）**：
  - 定义底盘 **`+X` = 舵轮 A 指向舵轮 B 的对角线方向**（与两从动全向轮滚动方向平行），此时模块位置为 $r_A = (-R, 0)$（正后）、$r_B = (+R, 0)$（正前），配合 `steer_ccw_sign = -1`，小陀螺逆时针切线为精确的 **`+2048`（A）/ `-2048`（B）**，与 `config/robots/sentry_swerve.c` 一致。

### 1.2 偏心舵轮的成对转向

- **机械基准**。A、B 的 GM6020 零点分别为 5143、6500，M3508 的 `direction` 分别为 -1、+1。以轴心指向轮心定义偏心向量。两个零点对应的向量应相反，需在实车复核。两个编码器的安装零位不同，共舵向时的目标读数差为 `(B − A) mod 8192 = 1357`。两轮一起翻转半圈时，另一组直行目标为 A=1047、B=2404。
- **共同舵向**。纯平移、原地旋转、横移叠加自转、零速保持与主动制动都要求 `(A目标 − 5143) − (B目标 − 6500) ≡ 0 (mod 8192)`。以两轮相对角的圆周中点为参考，超过 90° 时两轮一起加半圈并同时反转滚动速度。零速时取共同中点，撤销使能或反馈失效时不主动维持角度。
- **组合转弯**。普通模式下 WASD 可与 Q/E 同按，固定底盘系与云台系均有效。按转换后的底盘坐标计算，平移幅值达到 0.08、`|vx| > 1e-6` 且 `|wz| > 0.05` 时，A、B 分别叠加负、正 Y 切向速度，独立选择较短转向并同步处理各自轮速符号。此时两轮偏心向量无法保持严格反向。纯横移叠加自转仍共用切向并差速。轮速超限时按同一比例缩放。R 小陀螺仍保留前后平移优先。
- **同步保护**。比较两轮各自的舵向跟踪误差，差值按一圈折返。偏差超过 100 刻度（约 4.39°）时暂停两轮驱动，同向转舵时领先轮以零速等待。任一舵向误差超过 45° 也暂停驱动。通过门控后按舵向误差的余弦降速，等幅驱动共用两者中较小的系数。跟踪误差、惯性和反馈延迟仍可造成瞬时偏差。

### 1.3 M3508 轮速同步

参数位于 `config/robots/sentry_swerve.c` 的 `g_swerve_sentry`。轮速均指转子 RPM，电流均为控制器原始刻度。

- **等幅驱动**。平移和原地自转时，先按两个电机目标的相对符号统一转速方向，再用平均转速运行一套 `drive_common_pid`（Kp 12，Ki 35，Kd 0）。组合转弯时按解算结果选择轮速环，两个单轮速度环只在需要差速时独立运行，切换时清除旧积分。
- **起步**。从实测平均速度起步，初值只沿请求方向且不超过请求幅值。加速 10000 RPM/s，减速 24000 RPM/s。由零升至 2700 RPM 的参考时间为 270 ms。电流指令幅值每秒最多增加 240000 刻度，撤力不受此限制，切换极性时从零起算。两项斜坡每次最多推进 10 ms。
- **差速修正**。两路反馈年龄均不超过 5 ms 时，`drive_sync_pid` 使用统一方向下的 A 减 B 转速差，扣除 80 RPM 死区后计算每轮修正（Kp 7，Ki 3，Kd 0，输出限幅 4800，积分限幅 400）。A 减去修正，B 加上修正。进入死区、误差换向或反馈变旧时清除差速环历史。反馈新鲜时，单轮超出自身参考 80 RPM 以上就撤去该轮牵引，允许单独制动超速轮。每轮驱动上限 12000，反向制动上限 6000。
- **松手与换向**。等幅运动后松手，或在同一配对下发出与实际转动相反的指令，先保持舵向并制动。制动参考从两轮实测转速绝对值的均值按 24000 RPM/s 下降。差速环只取比例项，优先制动快轮。各轮只逆着实际转速制动，降至 80 RPM 以内即撤力。换向制动开始后，等待两轮反馈均新鲜且均在 80 RPM 以内再起步。差速运动后沿用单轮比例制动。急停、撤防、失联直接切零。
- 核对直行记录时先把 A 轮转速取反，B 轮保持原符号。分方向比较起步及换向后 300 ms、松手后 100 ms 的最大轮速差，同时复核停车时间、停车距离和匀速误差。差速转弯应按两轮各自目标检查。


---

## 二、底盘标定与调参步骤（Phase 1：先调明白底盘）

全程保证 **Phase 1 默认配置 `s_dual_yaw.enabled = false`**（小 Yaw 强制 0 出力）。

### 每次实机实验前

1. 确认车型、构建变体、ELF 摘要及板上镜像匹配；普通固件与 `SENTRY_STAND_TUNE_YAW_ONLY` 的 Pitch 使能及扫描上限不同。
2. 确认独立急停、架空状态、机械限位、遥控器及 USB 控制权；网页 ARM/DISARM 仅反映主机请求，不证明板上 CAN 状态。
3. 先启动 `gimbal_monitor.py --elf <匹配的ELF> --csv <新文件>`，确认实际出现 CSV 数据行、`callback_count` 与 `tick_ms` 持续递增、反馈年龄及轴 ID 正确，随后再发运动指令。
4. CAN 连续 JSONL 采样使用 `can_calibrate.py --mode watch --duration 0 --json`；有限时长 `--duration N --json` 或 `sweep` 只输出汇总报告。
5. 同一 ST-Link 探针由一个采集工具独占；监控的 `command_raw` 是适配层反转前的服务请求，须结合 `command_unit` 与 `command_status` 判读。
6. 无遥控自主控制须明确核对 `SX_AUTONOMY=0x40`、有效期及控制源，视觉帧、导航速度与 SX 保活分别检查。

### 第 1 步：CAN 在线确认 + 手转标定（遥控关闭、24V 上电、底盘架空）
在 NUC 上运行实时探针：
```bash
PATH="$HOME/.local/opt/rm-firmware/openocd-0.12.0-7/xpack-openocd-0.12.0-7/bin:$PATH" \
/home/nyu/.local/share/uv/python/cpython-3.12-linux-x86_64-gnu/bin/python3.12 \
  ~/Codespace/rm-cboard-control/tools/can_calibrate.py \
  --elf ~/Codespace/rm-cboard-control/build/sen-debug/NYUSH_Infantry.elf \
  --serial 066FFF535548877187253359 \
  --with-imu --mode watch --duration 0 --hz 10
```
1. 确认 CAN1 四个底盘电机全部 ~1000 Hz 在线：`0x201`(驱动A)、`0x202`(驱动B)、`0x205`(舵向A)、`0x206`(舵向B)，以及 `0x207`(大Yaw)。
2. **标定舵向零点**：用直尺贴齐两舵轮，使两轮滚动方向平行于 **A → B**（底盘 `+X`），并确认轴心到轮心的偏心向量相反，记录静止编码器均值写入 `SENTRY_STEER_A_ZERO`、`SENTRY_STEER_B_ZERO`。
3. **标定舵向极性**：俯视逆时针手转两舵轮，若编码器增大则 `steer_ccw_sign = 1`，减小则 `-1`（两轮必须一致；由 CAD 预判两轮均朝下安装，极性相同）。
4. **标定驱动轮方向**：沿刚刚摆好的 B→A 正方向手滚两轮，看 `0x201`/`0x202` 的 `speed_rpm` 符号；若为负，把对应电机的 `.direction` 设为 `-1`（注意：舵向 6020 的 `.direction` 必须保持 `+1`，极性只由 `steer_ccw_sign` 控制）。
5. **标定大 Yaw 零点与方向**：把大 Yaw 转到与底盘 `+X`（B→A）同向，记录 `0x207` 写入 `SENTRY_YAW_FORWARD`；俯视逆时针转大 Yaw，看编码器增减确定 `s_chassis_follow.yaw_ccw_sign`。

#### 离线分析

在仓库根目录录制，每个动作单独保存，按 Ctrl+C 结束。`--duration 0` 配合 `--json` 才会逐行输出。
往返测试只截取等速直行的稳态段，`--speed-mps` 填实测速度大小。工具对每个文件的有效陀螺仪样本取均值，不自动截取稳态段。

```bash
python3 tools/can_calibrate.py --robot sentry_swerve --with-imu --mode watch --duration 0 --json > sweep.jsonl
python3 tools/sentry_tune_analyze.py limits --input sweep.jsonl --bus 2 --id 0x206 --margin-deg 5
python3 tools/sentry_tune_analyze.py swerve --input forward.jsonl --reverse reverse.jsonl --speed-mps 0.25
python3 tools/sentry_tune_analyze.py pitch-load --csv hover.csv
```

静止零点取 `circular_mean_ticks`。慢速扫动时相邻采样转角应小于半圈，跨零行程看展开值。
软限位按最小值、中点、最大值排列，行程不足时返回 `null`。跨零的原始端点不能直接填入要求下限小于上限的 Pitch 配置。

### 第 2 步：架空闭环验证（安全验证舵向与驱动 PID）
1. 遥控拨杆下位解锁 CAN 后，轻推摇杆：
   - 观察 `g_sentry_monitor.align_state` 从 `1` 跳到 `2`（两舵轮 10 周期稳在 100 ticks 内，无震荡）。
   - 若舵向震荡：先降舵向内环 `pid_inner.kp`（默认 `180` -> `120`）或降外环 `pid_outer.kp`（默认 `0.11` -> `0.07`）；若跟不上/静差大：适当提高内环 `kp` 再补少量 `ki`。
   - 轻推前后左右和旋转，架空肉眼确认：两轮平行、转动方向一致、纯旋转切向与驱动方向配合正确（不反向）。

#### 可选：网页遥控与短脉冲标定

先架空底盘、关闭遥控器。网页工具独占 USB CDC，如 `sentry_bridge.py` 正在使用同一端口，先将其停止。在 `nyush-nuc` 的仓库根目录运行（可加 `--port` 指定设备，或加 `--dry-run` 仅模拟串口）：

```bash
uv run --with pyserial python3 scripts/sentry_web_teleop.py
```

自动选口会跳过可识别的 ST-Link 和 J-Link 调试串口。若只检测到调试器，先检查 C 板的 USB CDC 是否已枚举，再启动网页服务。

在操作电脑运行 `ssh -N -L 8765:127.0.0.1:8765 nuc`，保持隧道开启，打开程序打印的完整带令牌网址。只开一个控制页。

- 打开页面时为 **DISARMED**。点 **ARM** 后保持零输入至少 500 ms，等待固件满足 CAN 解锁条件。页面的 ARMED 仅表示正在请求自主控制。
- 按住 W/S 前后、A/D 左右、Q/E 逆时针/顺时针旋转，松开归零。默认归一化速度 0.20，按 1–4 选 0.15/0.25/0.40/0.60。方向按钮按当前速度输出 0.5 s 标定脉冲，到时归零并保持 ARM，可对照 ST 指令和反馈。
- **DISARM** 或 **空格 / E-STOP** 取消脉冲并撤销自主控制。页面失焦、隐藏或心跳超时（默认 0.30 s）也会触发停车，恢复控制须重新点 **ARM**。网页急停只作用于 SX，不能切断电源或覆盖遥控器输入。

### 第 3 步：舵零点精修（刚性直梁硬对齐 / 落地微调）与小陀螺丝滑度
1. **方式 A（推荐优先）：手工刚性直梁硬对齐**
   - 保持 CAN 未解锁（零力矩），用刚性直尺或铝型材直梁贴紧两只主动舵轮轮面，使两轮偏心向量相反，轮面平行于两只从动全向轮滚动方向（`A→B` 为 `+X`）。
   - 用 `can_calibrate.py --robot sentry_swerve --mode watch --duration 0 --json` 静采 2~3 秒，再用 `sentry_tune_analyze.py limits` 取出两轴 `circular_mean_ticks` 直接写入 `SENTRY_STEER_A_ZERO` / `SENTRY_STEER_B_ZERO`。不受地面打滑或单轮阻力差影响，通常一步即可压到 `< 0.5°`。
2. **方式 B（可选复核）：下地直行消除内八/外八误差 $d = (\delta_A - \delta_B)/2$（最敏感方向 = 沿 A→B 对角线往返直行）**
   - 保持大/小 Yaw 相对底盘静止（顶部 IMU 随云台运动，开启世界航向稳像会污染底盘角速度），先排除单轮机械摩擦不均，再以低速（`0.2~0.3 m/s`）沿 `+X` 前进、再沿 `-X` 后退，记录 `can_calibrate.py --with-imu --json` 中的稳态 `gyro_z_deg_s`。
   - 计算奇对称角速度 $\omega_{\text{odd}} = (\bar\omega_+ - \bar\omega_-)/2$（自动抵消陀螺仪零偏）；在 A 后 `(-R,0)` / B 前 `(+R,0)` 坐标系下，平行度误差为：
     $$\hat d \approx -\frac{R\,\omega_{\text{odd}}}{u}\quad(\text{rad})$$
   - 运行 `tools/sentry_tune_analyze.py swerve --input fwd.jsonl --reverse rev.jsonl --speed-mps <u_mps>`（默认 `--steer-ccw-sign -1`，已对齐 A 后 B 前几何）获取 `delta_Z_A_ticks` / `delta_Z_B_ticks`（按 70% 步长、单次上限 1°），1~2 轮可压到 `< 0.25°`。
3. **复核混合运动**
   - `enable_spin_translate_mix` 默认开启。分别验证前后、横向、斜向平移叠加 Q/E，松开 Q/E 后确认恢复共舵向。云台系输入须先换算到底盘系。
4. **装上 Odin One 后**
   - 注意 Odin 装在大 Yaw 刚体上且水平偏心 `113.6 mm`，标定和导航 TF 需经 `chassis -> 大Yaw编码器 -> ODIN` 换算。

---

## 三、云台 Yaw 调参方案（先单大 Yaw -> 再双 Yaw 联动）

工具：全程用 `tools/gimbal_monitor.py` 录 CSV 波形（目标/实际转速、位置误差、电流/电压、PID 分项），每次只改一个参数。

### 3.1 Phase 1：先调通单大 Yaw（`s_dual_yaw.enabled = false`）
1. **确认模式与零限幅安全**：确认大 Yaw GM6020 电调模式与软件一致（当前 `GM6020_COMMAND_VOLTAGE`，`0x1FF`）；初始把外环 `pid_outer` 留保守值，重点先调内环。
2. **Step A — 调速度内环 `pid_inner`（最关键！）**
   - 可先设 `s_yaw_control.speed_loop_only = true`（仅大 Yaw 单独调试时可用！Phase 2 双 Yaw 会自动禁止此开关）。
   - `ki = 0, kd = 0`，从小到大调 `pid_inner.kp`（例如从 `80` 起步，步进 `+30`），轻推摇杆给阶跃转速，直到响应干脆、轻微超调后退回 15%。
   - 再加 `pid_inner.ki`（如 `5 ~ 20`，限制 `integral_max`），消除低速静差与阻力滞后。
3. **Step B — 加速度前馈 `feedforward`**
   - 让大 Yaw 以 2~3 个恒定低/中转速（如 10、30、60 RPM）转动，记录稳态指令电压 `command_raw` 与转速比值，得到 `feedforward.velocity_gain`（先取实测斜率的 70%~80%，设好 `output_max` 上限），能大幅减轻内环积分负担、提高匀速扫描和跟瞄跟手度。
4. **Step C — 闭合位置外环 `pid_outer` 与分段阻尼 `yaw_control`**
   - 关闭 `speed_loop_only = false`。
   - 调 `pid_outer.kp`（默认 `0.066` 对应 RPM/tick；先小后大，看 30° 阶跃无过冲）。
   - 用本仓库已内置的分段限速与阻尼收敛超调（`s_yaw_control`）：
     - `approach_error_deg` / `approach_speed_rpm`（接近区降速，默认 30° / 30 RPM）
     - `near_error_deg` / `near_speed_rpm`（近零区防冲过头，默认 10° / 10 RPM）
     - `near_damping_gain` / `approach_damping_gain` / `far_damping_gain`（速度阻尼，默认 `0.35`，过冲大就往上加，发粘就往下减）
   - 摇杆松手刹车：`manual_stop_speed_rpm`（需要急停手感时设为 `3~5 RPM`）。
5. **Step D — 小陀螺顶部 IMU 稳像**
   - 切小陀螺模式（`YAW_CONTROL_SPIN`），确认俯视逆时针转动云台时 BMI088 `gyro_z_deg_s` 与编码器增量符号一致；观察稳像残差，微调 `pid_inner` 与阻尼即可。

### 3.2 Phase 2：开启双 Yaw 联动（小 Yaw 高频 + 大 Yaw 跟随）
1. **上电前必须手转标定小 Yaw（CAN2 `0x205`）**：
   - CAN 未解锁状态下，手转小 Yaw 到左右两端接近 ODIN 保护架/硬限位前停住，记录两端编码器 `raw_L`、`raw_R`。
   - 取中位写入 `SENTRY_SMALL_YAW_CENTER`；算总行程的一半再**扣除 10°~15° 安全余量**写入 `s_dual_yaw.minor_half_range_deg`（例如实测总行程 170°，半行程设为 `70°~75°`，禁止直接用占位 `80°` 盲启！）。
   - 确认俯视逆时针转小 Yaw 时编码器增减，写入 `s_dual_yaw.minor_ccw_sign`（CAD 预判转子朝上，与舵向相反）。
2. **先单调小 Yaw，再调大 Yaw 跟随**：
   - 将 `s_dual_yaw.enabled = true`，先给极保守的大 Yaw 跟随参数：`follow_deadband_deg = 5.0f`、`follow_kp_rpm_per_deg = 0.25f`、`follow_max_rpm = 30.0f`。
   - 轻推摇杆验证三件事：
     1. 小 Yaw 快速响应、到达 `±minor_half_range_deg` 时被软限位稳稳拦住；
     2. 大 Yaw 往**使小 Yaw 回中**的方向平滑转动（若反而越推越偏，立即松手禁用并检查 `yaw_ccw_sign` / `minor_ccw_sign` 符号！）；
     3. 松开摇杆后，大 Yaw 继续把小 Yaw 带回中位且**枪口在空间中保持不动、最终双轴平稳归零停住**（运动解耦验证）。
   - 最后逐步调快大 Yaw 跟随：`follow_deadband_deg -> 2°~3°`，`follow_kp_rpm_per_deg -> 0.5~1.0 RPM/deg`（时间常数约 0.2~0.3 s），`follow_max_rpm -> 60~100 RPM`；若大 Yaw 带着小 Yaw 一起低频晃动，说明 `follow_kp` 过大或大 Yaw 内环太软，先硬大 Yaw `pid_inner` 再降 `follow_kp`。

---

## 四、Pitch 四连杆机构 + 重力补偿调参方案

### 4.1 机械关键特征（来自 `一个烧饼.STEP`）
- **四连杆尺寸**：机架 `75 mm` / 电机曲柄 `36 mm` / 长连杆 `70 mm` / 枪管曲柄 `30 mm`，水平附近局部传动比约 **`1.195°` 枪管 / `1°` 电机**，全行程约 `-31° ~ +46°`（对应电机转角约 `60°` ≈ `1365 ticks`）。
- **相机外参**：海康 CS016UC 随 Pitch 运动，光轴平行于枪管、正上方 **`40.5 mm`**。
- **为什么传统纯正弦重力补偿不够精准**：电机轴感受到的静态负载扭矩是
  $$\tau_{\text{motor}}(\alpha) = \big(m g L \cos(\theta(\alpha) - \theta_{\text{cg}}) + \tau_{\text{cable/spring}}\big)\cdot \frac{d\theta}{d\alpha}(\alpha)$$
  在 60° 电机转角行程内，受四连杆雅可比 $d\theta/d\alpha$ 与走弹管/线束弹性叠加影响，实测负载曲线往往更接近一条**带偏置的斜线**。本仓库 `pitch_control_math.c` **已经内置了经验负载前馈 `PitchControl_Load`**（外加 `gimbal_controller.c` 的 `gravity_compensation * sin(...)`），正好完美适配四连杆！

### 4.2 Pitch 五步实操调参法
1. **第 1 步：手转标定真实硬限位（最优先！）**
   - 保持 CAN 未解锁，手托枪管缓慢推到最低俯角和最高仰角（留出 3°~5° 机械余量），用 `can_calibrate.py` 读 `CAN2 0x206`（上次实测静止在 `6155`，对应仰角 `27.4°`）。
   - 将实测安全上下界写入 `SENTRY_PITCH_MIN`、`SENTRY_PITCH_MAX`，水平位写入 `SENTRY_PITCH_ZERO`，同时核对 `direction`（往上推遥控 Pitch 杆时目标应朝抬头方向移动）。
2. **第 2 步：极保守闭环先让 Pitch 稳住（关掉所有前馈/重力补偿）**
   - 确保 `gravity_compensation = 0`、`load_gain = 0`、`feedforward.output_max = 0`。
   - 给保守初始 PID：`pid_outer = {0.10, 0, 0, 30, 0}`、`pid_inner = {100, 10, 0, 8000, 1500}`（需要一点内环 `ki` 才能托住枪管静态悬停），`velocity_damping_gain = 0.4`。
   - 轻推摇杆确认上下限位保护生效、不撞机械止挡、不抖动。
3. **第 3 步：5 点静态悬停电压法拟合重力/连杆负载补偿（核心！）**
   - 打开 `tools/gimbal_monitor.py`，把 Pitch 依次停在均匀分布的 **5 个角度**（例如俯角下限+5°、-10°、水平 0°、+15°、仰角上限-5°），每个点静止稳住 2 秒，记录稳态编码器 `q_k` 和稳态输出电压 `u_k`（`pitch_command_raw`）。
   - 用 `pitch-load --points q1:u1 q2:u2 ...` 或上面的 CSV 命令进行线性最小二乘拟合。CSV 直接使用控制有效、实际速度绝对值小于 1 RPM 的电压样本，参考位置取样本均值。
     $$u(q) \approx b + k \cdot (q - q_{\text{ref}})$$
   - 填进 `sentry_swerve.c` 的 `s_pitch_control`：
     - `load_reference_ticks = q_ref`
     - `load_bias = b`
     - `load_slope_per_tick = k`
     - `load_min_ticks`、`load_max_ticks` 取拟合样本的最小和最大编码值
     - `load_output_max = 1.2 * max(|u_k|)`（限幅保护）
     - **`load_gain` 从 `0.5` 起步试车 -> 确认方向完全正确（撤掉大部分积分负担而非反推）-> 再提到 `0.85 ~ 0.95`！**（保留 5%~15% 给内环小积分兜底，防止过补偿漂移。）
   - 若 5 点数据呈现出明显弯曲（残差 > 400 电压刻度），再把主项留给 `load_bias`/`load_slope_per_tick`，并用少量 `gravity_compensation` 补二次曲率即可。
4. **第 4 步：精调 Pitch 动态手感与抗抖动**
   - 加上重力前馈后，Pitch 上下对称性会立刻变好：此时把内环 `pid_inner.ki` 调小（只做微弱残差兜底，避免换向积分饱和），逐步提高 `pid_inner.kp` 和 `pid_outer.kp` 直到俯仰跟手、指哪停哪；若停住时有微颤，增大 `velocity_damping_gain`（如 `0.6 -> 1.0`）。
5. **第 5 步：视觉自瞄阶段的四连杆精确映射**
   - 当前哨兵将 `vision_pitch_err_rad` 除以 `s_pitch_control.pitch_linkage_ratio = 1.195f` 再转换为电机刻度，只近似水平附近的传动比。大仰俯角需另行标定。手动摇杆和绝对限位仍使用电机侧单位。

---

## 五、整车调参总顺序 Checklist

| 阶段 | 目标 | 核心验证指标 |
|---|---|---|
| **Stage 1** | 修好 CAN1 `0x202`，4 底盘电机 1 kHz 全在线 | `can_calibrate.py` 无掉线 |
| **Stage 2** | 断力手转标定：两舵轮 B→A 零点、舵向/驱动极性、大 Yaw 前向零点、Pitch 安全限位 | 零点误差 `< 2°`，方向 100% 确认 |
| **Stage 3** | 底盘架空闭环：舵轮对齐、平移/小陀螺方向验证 | `align_state=2`，无震荡/反向 |
| **Stage 4** | 底盘落地微调：对角线往返消内八/外八、开 `enable_spin_translate_mix` | 平行度 `< 0.25°`，小陀螺不跑偏 |
| **Stage 5** | 云台 Phase 1：单大 Yaw PID/前馈 + Pitch 5 点重力补偿 + 动态精调 | 无静差、上下手感对称、无过冲 |
| **Stage 6** | 云台 Phase 2：标定小 Yaw 180° 限位，开启 `s_dual_yaw.enabled = true` | 小 Yaw 限位安全、大 Yaw 平滑跟中不打转 |
| **Stage 7** | 装机 Odin One + 导航桥联调（大 Yaw TF 外参 + `sentry_bridge.py` SX/ST + Nav2） | 定点往返与重定位扫描丝滑稳定 |
