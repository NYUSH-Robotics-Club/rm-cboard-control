# 哨兵整车联调与自瞄落地计划

本文档汇总当前 `sentry_swerve` 固件的整车联调顺序、各阶段验收标准与已知待办，覆盖**底盘机械对齐与下地**、**双 Yaw 三轴协同**、**`SP` 四元数自瞄闭环**、**发射机构验证**以及**导航与裁判系统赛场收尾**。所有配置真值以 [sentry_swerve.c](../../config/robots/sentry_swerve.c) 为准，实机实验前检流程见 [sentry-tuning.md](sentry-tuning.md)。

---

## 零、当前基线与上电前准备

- **已有控制基线**：
  - 底盘双舵轮逆运动学、180° 就近反转、45° 驱动门控、余弦降速、架空粗零点与舵向/驱动 PID（舵向内环已预留地面裕度 `output_max=15000, integral_max=3000`）。
  - 大 Yaw（`CAN1 0x207`）适配层指令反相（`protocol.dji.invert_command = true`）、串级 PID + 速度前馈 + 急停/换向/变速验证基线。
  - Pitch（`CAN2 0x206`）四连杆 12 点双向负载前馈（`PitchControl_Load`）、串级 PID + 速度前馈，以及分离的启动安全包络（`[5475, 6165]`）与主动工作限位（`[5495, 6135]`）。
  - 原生 `SP` 四元数视觉协议（43B `GimbalToVision` 回传 + 29B `VisionToGimbal` 世界系绝对角与速度前馈接收，与 `nyush-rm-vision/configs/sentry.yaml` 和 `scripts/sentry_bridge.py` 字节对齐）、`100 ms` 视觉超时、BMI088 采样健康校验、v3 三轴监控（`GimbalMonitor` 272B）与单小 Yaw 隔离调试宏 `SENTRY_STAND_TUNE_SMALL_YAW_ONLY`。
- **上电第一件事**：
  1. 确认遥控器关闭、底盘架空、独立物理急停就位。
  2. 将最新 `sentry_swerve` Debug ELF 刷入 C 板并确认与主机监控工具 ELF 一致（`gimbal_monitor.py --prepare-only` 验证 v3 272B 符号）。

---

## 阶段一：底盘机械排查、刚性直梁硬对齐与下地验证

### 1.1 机械排查（必须先于任何下地调参）
- 排查后驱 **Drive A（`CAN1 0x201`）** 轴承、齿轮啮合与安装同轴度（架空空转阻力显著高于 Drive B），消除单侧机械阻力差异，防止下地走偏或电机过热。

### 1.2 舵轮零点标定（支持两种方式，推荐先硬对齐再视需要软件复核）
- **方式 A（推荐优先）：手工刚性直梁硬对齐**
  1. 保持 CAN 未解锁（电机零力矩）。
  2. 用一根刚性直尺或铝型材直梁紧贴两只主动舵轮轮面（或贴齐底盘定位基准面），手工将两舵轮机械硬对齐至彼此共线，且严格平行于两只从动全向轮的滚动方向（底盘 FLU `+X = A→B`，A 在正后 `(-R,0)`，B 在正前 `(+R,0)`）。
  3. 在保持直梁贴紧不松动的状态下，运行只读探针静采 2~3 秒：
     ```bash
     python3 tools/can_calibrate.py --robot sentry_swerve --with-imu --mode watch --duration 0 --json > steer_zero.jsonl
     python3 tools/sentry_tune_analyze.py limits --input steer_zero.jsonl --bus 1 --id 0x205
     python3 tools/sentry_tune_analyze.py limits --input steer_zero.jsonl --bus 1 --id 0x206
     ```
  4. 将两轴 `circular_mean_ticks` 直接写入 `SENTRY_STEER_A_ZERO` 与 `SENTRY_STEER_B_ZERO`。
  5. **优势**：物理直观、完全不受地面打滑、单轮阻力差或顶部 IMU 耦合干扰，一次硬对齐通常即可将平行度压到 `< 0.5°`。
- **方式 B（可选精修）：下地往返直行自动消内八/外八**
  1. 仅在 Drive A/B 阻力对称且确认大/小 Yaw 相对底盘完全静止时执行。
  2. 低速（`0.2~0.3 m/s`）沿 `+X` 与 `-X` 匀速直行录制稳态段，用 `tools/sentry_tune_analyze.py swerve --input fwd.jsonl --reverse rev.jsonl --speed-mps <v>`（默认 `--steer-ccw-sign -1`，已对齐 A 后 B 前几何）核对或精修至 `< 0.25°`。

### 1.3 下地动态验证与混控开启
- 配合遥控器或 [sentry_web_teleop.py](../../scripts/sentry_web_teleop.py) 验证低速直行、横移、纯小陀螺及急停/重连安全性。
- 确认纯平移与纯旋转均不搓胎、不震荡后，再将 `g_swerve_sentry.enable_spin_translate_mix` 切换为 `true` 联调边转边走；若地面急启停出现打滑或扭尾，在 `sentry_controller.c` 补加可配置驱动加速度斜坡。

**退出标准**：直行无明显跑偏、急停平稳、舵轮无高频啸叫、Drive A/B 稳态电流对称且温升正常。

---

## 阶段二：小 Yaw 上线与双 Yaw 三轴协同

1. **断力手转标定小 Yaw（`CAN2 0x205`）**：
   - 接线并解除机械锁定，确认 `can_calibrate.py` 看到 `CAN2 0x205` ~1000 Hz 在线。
   - 手转小 Yaw 到左右机械限位前安全位置，用 `sentry_tune_analyze.py limits --bus 2 --id 0x205` 测出真实中位与总行程；写入 `SENTRY_SMALL_YAW_CENTER`，半行程扣 `10°~15°` 安全余量写入 `s_dual_yaw.minor_half_range_deg`（禁止使用占位 `4096 / 80°` 盲启！），并确认俯视逆时针编码增减方向写入 `minor_ccw_sign` 与独立验证电机指令极性。
2. **先单调小 Yaw（大 Yaw 零输出隔离）**：
   - 使用编译宏 `-DSENTRY_STAND_TUNE_SMALL_YAW_ONLY` 构建并刷入（`follow_disabled = true`，大 Yaw 强制 0 出力）。
   - 用低电压限幅确认极性无反转后，用 `gimbal_monitor.py`（v3）整定小 Yaw 串级 PID、速度前馈与阻尼，确认小角度阶跃快、无超调、软限位拦截稳固。
3. **开启双 Yaw 跟随与三轴联合录制**：
   - 刷回正常双 Yaw 构建（`s_dual_yaw.enabled = true, follow_disabled = false`），大 Yaw 跟随从保守参数起步（如 `follow_deadband_deg = 5°`, `follow_kp_rpm_per_deg = 0.25`, `follow_max_rpm = 30`）。
   - 用 v3 `gimbal_monitor.py` 同时录 `yaw`（小 Yaw）、`big_yaw`（大 Yaw）和 `pitch` 三轴：
     - 验证大 Yaw 朝**使小 Yaw 回中**的方向平滑转动（反向则立即停机核对符号）；
     - 验证松杆后大 Yaw 带小 Yaw 平稳归中且枪口空间指向基本不动；
     - 逐步提速跟随至 `deadband 2°~3°`、`follow_kp 0.5~1.0`、`follow_max_rpm 60~80`，验证双轴无低频互激晃动。

**退出标准**：小 Yaw 软限位保护可靠、三轴同录无振荡、大 Yaw 回中丝滑且反馈失联/越界三轴同步安全停机。

---

## 阶段三：自瞄（`SP` 四元数世界系闭环，先不开火）

全程保持**发射机构隔离**（摩擦轮/拨弹禁用，`mode=2` 仅跟踪目标不触发发射）。

1. **相机内参与机载外参标定（`nyush-rm-vision/configs/sentry.yaml`）**：
   - 将 CAD 实测相机相对枪管平移偏移（相机位于枪管正上方 **`40.5 mm`**）填入 `t_camera2gimbal`（替换当前占位 `[0, 0, 0]`）。
   - 按本车海康 CS016UC 实际安装姿态重新标定 `R_camera2gimbal` 与 `R_gimbal2imubody`（替换旧车标定矩阵）。
2. **静态底盘闭环锁靶验证**：
   - NUC 上启动 `scripts/sentry_bridge.py --port /dev/ttyACM0`，再启动 `nyush-rm-vision` 连接 `/tmp/nyush-rm-sentry-vision`。
   - 核对日志确认稳定收到 C 板 `SP` 四元数帧（单自瞄 ~100 Hz，开 `SX` 后与 `ST` 各 ~50 Hz）且无 CRC 错误。
   - 手持装甲板上下左右缓慢及快速移动，验证：
     - `sp_yaw_sign = -1` / `sp_pitch_sign = +1` 与 `sentry.yaml` 适配器同向，云台指哪锁哪、无反向甩头；
     - 目标短暂遮挡/丢帧时（`> 100 ms`）平滑保持当前角度，重捕不突变抽搐；
     - Pitch 高仰角/低俯角不触 `6135` / `5495` 软限位且无稳态漂移。
3. **延迟测量与运动/小陀螺跟瞄**：
   - 录制同步画面 + v3 三轴 CSV，测出真实端到端延迟并微调 `sentry.yaml` 的 `high_speed_delay_time` / `low_speed_delay_time`。
   - 验证底盘平移、小陀螺（`SPIN`）叠加 `SP` 世界系自瞄以及双 Yaw 协同下的连续锁靶稳度；若高仰角四连杆存在可见俯仰偏差，按实测表修正 Pitch 非线性映射。

**退出标准**：静态与匀速移动装甲板稳定锁死、无抽搐/反甩、丢帧与重连行为可预期、端到端延迟量化入档。

---

## 阶段四：发射机构实测与受控开火

1. **摩擦轮与弹速实测（`CAN2 0x201` 右 / `0x202` 左）**：
   - 遥控安全拨杆解锁后，确认两轮转向均为出弹方向（不反吸弹）。
   - 用测速仪测真实出弹初速，写入 `s_nav_bridge.sp_bullet_speed_mps`（替换当前占位 `25.0f`），同步校核弹道重力落差。
2. **拨弹盘实测（`CAN2 0x203`）**：
   - 验证供弹流畅度、射频稳定性与堵转自动反转恢复逻辑。
3. **受控自动开火边界（单独评审后再启用）**：
   - 仅在阶段三纯视觉锁靶稳定且具备热量/比赛状态门控后，再将视觉 `mode=2`（`VISION_TARGET_READY`）与受控发射授权对接，同时保留遥控与硬件急停最高优先级。

---

## 阶段五：Odin One 导航与裁判系统赛场收尾

1. **Odin One 安装与导航桥联调**：
   - 安装大 Yaw 刚体上的 Odin One（CAD 水平偏心 `+113.6 mm`），建立准确的 `chassis -> 大Yaw编码器 -> Odin` TF 链。
   - 联调 `scripts/sentry_bridge.py` + Nav2 的定点巡航、避障与重定位扫描（验证 `SX` 断流/重连及急停行为）。
2. **裁判系统串口接入**：
   - 接入裁判系统数据，替换 `ST` 里的血量/热量/比赛阶段占位值及 `SP` 里的 `bullet_count` 占位值。
   - 补齐底盘功率限幅、枪口热量限频及红蓝敌我颜色动态下发。

---

## 可选离线工具增强（按需随时补齐）
- **网页调试台云台/自瞄面板**：在 [sentry_web_teleop.py](../../scripts/sentry_web_teleop.py) 增补大小 Yaw/Pitch 点动、阶跃/正弦测试波与实时 `SP` 姿态回显。
- **分析器自动稳态截窗**：在 [sentry_tune_analyze.py](../../tools/sentry_tune_analyze.py) 增加自动去启停稳态窗口截取及 v3 三轴 CSV 指标汇总。
