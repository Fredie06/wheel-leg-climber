# 姿态自稳（Attitude Stabilization）

## 架构

```
ins_output (50Hz) → Attitude_Balance_Update() → pitch/roll 缓存
                       ↓
Joint_Ctrl 主循环 → Attitude_Balance_Get_Delta() → 纯修正量
                       ↓
                NORMAL 模式: default + offset + delta → 钳位 → ramp → 电机
                CLIMB 模式: 跳过 delta，目标直接钳位
```

`Attitude_Balance` 模块只负责读 IMU + 算修正量，**不关心任何限位**。钳位统一在 `Joint_Ctrl` 输出前完成。

---

## 几何推导

腿长 l = [MEASURED]，角度 θ 从水平面起算（-45° 默认前腿，-135° 默认后腿）。

单腿高度：h = l × sin|θ|。前腿（|θ| < 90°）和后腿（|θ| > 90°）的 dh/dθ 符号相反——这是所有 pitch 修正不需要区分前后腿符号的根本原因。

给定 pitch 误差 Δφ 和 roll 误差 Δψ：

$$\Delta h_{pitch} = \tan\Delta\phi \times wheelbase,\quad wheelbase = [MEASURED]$$
$$\Delta h_{roll}  = \tan\Delta\psi \times W,\quad W = [MEASURED]$$

线性近似（在 |θ| = 45° 附近）：

$$\Delta\theta_{pitch} \approx \frac{\Delta h_{pitch}}{2 \cdot l \cdot \cos45°} \approx \tan\Delta\phi \times [CALIBRATED]$$
$$\Delta\theta_{roll}  \approx \frac{\Delta h_{roll}}{2 \cdot l \cdot \cos45°}  \approx \tan\Delta\psi \times [CALIBRATED]$$

---

## 对称分配 — 消除棘轮

以默认高度 h₀ 为基准，对称分配（有降有升）：

$$h_{target} = h_0 \pm \frac{\Delta h}{2}$$

φ → 0 时 Δh → 0，所有腿自然回到默认角度。不会累积降低。

---

## Pitch/Roll → 四腿分配（实测验证正确）

pitch 修正：**四条腿同向**（前/后因处在 90° 两侧，高度效果自然相反）
roll 修正：左侧抬高、右侧降低

| 腿 | pitch | roll | 合计 |
|------|-------|------|------|
| deg1 (前左) | +dp | −dr | +dp − dr |
| deg2 (后左) | +dp | +dr | +dp + dr |
| deg3 (后右) | +dp | −dr | +dp − dr |
| deg4 (前右) | +dp | +dr | +dp + dr |

---

## 增益与死区

| 参数 | 值 | 说明 |
|------|-----|------|
| PITCH_TARGET | [CALIBRATED] | 实测水平 pitch（IMU 安装偏移） |
| ROLL_TARGET | [CALIBRATED] | |
| DEADZONE | [CALIBRATED] | 误差低于此不修正 |
| RAMP_HI | [CALIBRATED] | 过渡上限，线性渐入 |

软死区解决硬切换导致的小幅震荡：死区边界附近修正力从 0 平滑过渡到 100%，不会跳变。

---

## 钳位

钳位在 `Joint_Ctrl` 中按模式区分，不放在 `Attitude_Balance` 中。

| 模式 | 前腿 | 后腿 | 说明 |
|------|------|------|------|
| NORMAL | [-75°, -20°] | [-195°, -91°] | -89°/-91° 避 90° 陷阱 |
| CLIMB | [-190°, -20°] | [-195°, -85°] | 纯机械限位，允许跨 90° |

---

## 自救程序（Nose-dive 保护）

触发：NORMAL 模式 + pitch < -70°
行为：不可中断，平衡计算暂停

| 阶段 | 前腿 | 后腿 | 钳位 |
|------|------|------|------|
| ① 收 | -180° | hold 当前 | 前 [-190°, -20°] |
| ② 撑 | -45° | hold 当前 | 前 [-75°, -20°] |

阶段切换条件：两前腿 ±7° 到位 + 100ms 去抖。进入 CLIMB 模式时强制重置。
