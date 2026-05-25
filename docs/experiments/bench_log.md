# 实车参数记录

> 记录调参过程中的关键参数和观察结果。
> 具体数值已脱敏，实际参数见 `Control/robot_config.h`。

---

## 当前参数

### DM4340 MIT 增益

| 模式 | KP | KD | T_FF | 用途 |
|------|-----|-----|------|------|
| 硬态（默认） | [CALIBRATED] | [CALIBRATED] | [CALIBRATED] | P1/P4 主动跟踪 |
| 软态 | [CALIBRATED] | [CALIBRATED] | [CALIBRATED] | P2/P3/P5 被动收缩 |
| 辅助 | [CALIBRATED] | — | [CALIBRATED] | 防卡死辅助 |

### 姿态自稳

| 参数 | 值 | 说明 |
|------|-----|------|
| PITCH_TARGET | [CALIBRATED] | IMU 安装偏置 |
| DEADZONE | [CALIBRATED] | 死区下限 |
| RAMP_HI | [CALIBRATED] | 死区上限 |
| KD_ATT | [CALIBRATED] | D 项增益 |

### 几何参数

| 参数 | 值 |
|------|-----|
| 腿长 L | [MEASURED] |
| 默认前腿角 | [CALIBRATED] |
| 默认后腿角 | [CALIBRATED] |
| 默认高度 h₀ | [MEASURED] |
| Wheelbase | [MEASURED] |
| Chasis Width | [MEASURED] |

---

## 调参记录

| 日期 | 变更 | 原因 | 效果 |
|------|------|------|------|
| | | | |
