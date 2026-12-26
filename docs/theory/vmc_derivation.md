# 从任务空间 VMC 到准静态几何姿态配平的退化推导

从单腿运动学、标准任务空间 VMC（$J^T F$）到实车采用的**准静态几何逆解姿态配平**的完整数学路径。  
**核心结论**：由于 DM4340 关节电机运行在内置 MIT 位置-阻尼阻抗环下，本车采用准静态几何逆解（叠加速度阻尼项）作为标准任务空间 VMC 的退化工程实现。

---

## 1. 坐标系与约定

```
         +y (上)
          ↑
          |
          |
          |
          |
----------+----------→ +x (车头方向)
          |
          |
          |
          ↓
```

| 符号 | 含义 | 值/范围 |
|------|------|---------|
| L | 腿长 | 0.15 m |
| θ | 关节角（从 +x 逆时针为正） | 前腿 −45°, 后腿 −135° |
| W | WHEELBASE（45° 展开轮轴距） | 0.612 m（关节安装距 0.40 m） |
| S | CHASIS_WIDTH（左右轮距） | 0.296 m |
| φ | Pitch 误差（nose-up 为正） | — |
| ψ | Roll 误差（右侧抬高为正） | — |

**关键**：前后腿默认角度跨在 θ = −90°（竖直）两侧：
- 前腿 cos(−45°) = **+0.707**
- 后腿 cos(−135°) = **−0.707**

---

## 2. 单腿正运动学

足端相对于关节的坐标：

$$
\begin{bmatrix} x \\ y \end{bmatrix} =
\begin{bmatrix} L \cos\theta \\ L \sin\theta \end{bmatrix}
$$

关节的高度（取绝对值）：

$$
H(\theta) = -L \sin\theta = \left| L \sin\theta \right|
$$

> 补充：前后腿关节在 chassis 上的绝对坐标不同（前腿 x=+W/2，后腿 x=−W/2），但因为 VMC 只关心垂向偏差 ΔH 而非绝对坐标，后续推导中关节水平位置不出现在公式里。

### 2.1 雅可比矩阵

唯一变量是 θ，2×1 列向量：

$$
\mathbf{J}(\theta) = \begin{bmatrix}
\frac{\partial x } {\partial\theta} \\ \\
\frac{\partial y } {\partial\theta}
\end{bmatrix} =
\begin{bmatrix} -L\sin\theta \\ L\cos\theta \end{bmatrix}
$$

正向：$\mathbf{v} = \mathbf{J}\,\dot\theta$，关节角速度 → 足端线速度。

### 2.2 高度-角度关系

仅关注垂向分量（VMC 不修正水平位置）。关节离地高度与腿角 θ 的关系：

$$
H(\theta) = -L\sin\theta
$$

当腿角从 θ 变为 θ + Δθ 时，用三角恒等式展开：

$$
\begin{aligned}
H(\theta + \Delta\theta) &= -L\sin(\theta + \Delta\theta) \\
&= -L\left[\sin\theta\cos\Delta\theta + \cos\theta\sin\Delta\theta\right]
\end{aligned}
$$

对微小 Δθ 做小角度近似（$\cos\Delta\theta \approx 1$, $\sin\Delta\theta \approx \Delta\theta$，Δθ 以弧度计）：

$$
\begin{aligned}
H(\theta + \Delta\theta) &\approx -L\left[\sin\theta \cdot 1 + \cos\theta \cdot \Delta\theta\right] \\
&= -L\sin\theta - L\cos\theta \cdot \Delta\theta \\
&= H(\theta) - L\cos\theta \cdot \Delta\theta
\end{aligned}
$$

两式相减即得高度变化：

$$
\boxed{\Delta H = H(\theta+\Delta\theta) - H(\theta) = -L\cos\theta \cdot \Delta\theta} \qquad(1)
$$


> **数值例子**（L=0.15 m, θ=−45°, Δθ=+1°=0.01745 rad）：  
> cos(−45°) = +0.707，ΔH = −0.15×0.707×0.01745 ≈ −0.00185 m = −1.85 mm。  
> 即前腿多转 1°，关节（chassis）相对于足端下降约 1.85 mm。

**负号含义**：式 (1) 中的负号表示"Δθ > 0 时 ΔH < 0（关节下降）"还是"Δθ > 0 时 ΔH > 0（关节上升）"取决于 cos(θ) 的符号：
- 前腿 cos(−45°) = +0.707 ：Δθ > 0 → ΔH < 0（关节下降，chassis 被压低）
- 后腿 cos(−135°) = −0.707 ：Δθ > 0 → ΔH > 0（关节上升，chassis 被抬高）

这个符号差异是后面 pitch 四腿同号分配能产生正确力矩的几何根源。

---

## 3. 标准 Task-Space VMC（力矩路径）

### 3.1 虚拟弹簧-阻尼

在足端施加纯垂向虚拟力：

$$
F_y = K_p^{\text{vmc}} \cdot (H_{\text{des}} - H_{\text{act}}) + K_d^{\text{vmc}} \cdot (\dot H_{\text{des}} - \dot H_{\text{act}})
$$

### 3.2 足端力 → 关节力矩（Jᵀ 映射）

功率守恒：

$$
\boldsymbol{\tau} \cdot \dot{\boldsymbol{\theta}} = \mathbf{F} \cdot \mathbf{v}
$$

代入 $\mathbf{v} = \mathbf{J}\dot{\boldsymbol{\theta}}$，对任意 $\dot{\boldsymbol{\theta}}$ 成立：

$$
\boldsymbol{\tau} = \mathbf{J}^T \mathbf{F}
$$

纯垂向力（$F_x = 0$）时：

$$
\tau_{\text{vmc}} = L\cos\theta \cdot F_y \qquad(2)
$$

**物理含义**：同一个腿部几何，正向传速度（J），转置传力（Jᵀ）。cos(θ) 越小（腿越接近竖直），同样的垂向力需要的关节力矩越小——力臂随角度变化。

### 3.3 执行路径

$\tau_{\text{vmc}}$ 通过 DM4340 MIT 模式的前馈力矩（T_FF）执行。这条路径需要定义 $K_p^{\text{vmc}}$ 和 $K_d^{\text{vmc}}$ 两个虚拟阻抗参数，以及将力矩值正确编码到 MIT 控制帧。

---

## 4. Joint-Space 几何捷径（代码实际路径）

实际代码跳过了虚拟力和关节力矩两个中间层，直接从倾角误差计算角度修正量。

### 4.1 Pitch 轴

chassis 绕中心旋转 φ，前后关节的高度偏差：

$$
\Delta H_{\text{pitch}} = \sin\varphi \cdot \frac{W}{2} \qquad(3)
$$



由式 (1)，补偿 ΔH 需要的转角（取绝对值）：

$$
|\Delta\theta| = \frac{|\Delta H|}{|L\cos\theta|} = \frac{\sin\varphi \cdot W}{2L \cdot |\cos\theta|}
$$

在默认角度 |θ| = 45° 处，|cosθ| = cos45°：

$$
\boxed{dp = \frac{\sin\varphi \cdot W}{2L \cdot \cos45°} \cdot \frac{180}{\pi}} \qquad(4)
$$

dp 为度值，可直接叠加到 DM4340 的 `pos_tar`。

### 4.2 Roll 轴

同理：

$$
\boxed{dr = \frac{\sin\psi \cdot S}{2L \cdot \cos45°} \cdot \frac{180}{\pi} \qquad(5)}
$$

### 4.3 与代码的对应

```c
// Attitude_Balance.c — 参数见 robot_config.h
float dp = sinf(pe / DEG_PER_RAD) * wheelbase
         / (2.0f * ROBOT_LEG_LENGTH * cos45) * DEG_PER_RAD;
float dr = sinf(re / DEG_PER_RAD) * ROBOT_CHASSIS_WIDTH
         / (2.0f * ROBOT_LEG_LENGTH * cos45) * DEG_PER_RAD;
```

**逐项对照：** sin(φ) ↔ sinf(pe/DEG_PER_RAD)，W ↔ wheelbase，L ↔ ROBOT_LEG_LENGTH，cos45° ↔ cosf(45°/DEG_PER_RAD)，结果度值 ↔ ×DEG_PER_RAD。

---

## 5. 四腿分配表

### 5.1 Pitch：四腿同号

给定 nose-up pitch error（φ > 0），需前端压低、后端抬高：

| 腿 | θ | cos(θ) | Δθ | ΔH 效果 |
|----|---|--------|-----|---------|
| 前左 (1) | −45° | +0.707 | +dp | chassis↓ |
| 后左 (2) | −135° | −0.707 | +dp | chassis↑  |
| 后右 (3) | −135° | −0.707 | +dp | chassis↑  |
| 前右 (4) | −45° | +0.707 | +dp | chassis↓  |

前后腿 cos 符号相反，+dp 施加到全部四条腿上，自动产生 nose-down 纠正力矩。
**无需区分前后腿的 dp 符号。**

### 5.2 Roll：双侧交叉

给定右侧抬高 roll error（ψ > 0），需左侧推高、右侧压低：

| 腿 | cos(θ) | 侧别 | 需推高/压低 | Δθ | ΔH 效果 |
|----|--------|------|-----------|-----|---------|
| 前左 (1) | +0.707 | 左 | 推高 | −dr | chassis↑  |
| 后左 (2) | −0.707 | 左 | 推高 | +dr | chassis↑  |
| 后右 (3) | −0.707 | 右 | 压低 | −dr | chassis↓  |
| 前右 (4) | +0.707 | 右 | 压低 | +dr | chassis↓  |

同侧两条腿 cos 符号相反，需要反号的 Δθ 才能产生同向的高度效应。
因此 roll 修正必须**交叉分配**：左侧 (−dr,+dr)，右侧 (−dr,+dr)。

### 5.3 合成

```c
out_delta->deg1 = dp - dr;   // 前左
out_delta->deg2 = dp + dr;   // 后左
out_delta->deg3 = dp - dr;   // 后右
out_delta->deg4 = dp + dr;   // 前右
```

---

## 6. 棘轮效应避免

**棘轮效应**：如果仅对部分腿做修正，每次修正 Δθ ≠ 0 累积净高度漂移，chassis 越来越低，最终撞限位。在最开始构思的时候我想要确定的原则是“降低优先于抬高”，在我的构思中这样有益于底盘的稳定性但是有一个问题就是当底盘的角度由不水平到回正之后原先对于关节电机角度的补偿并不会消失，所以电机的角度陷入了一个 **“棘轮困境”**，底盘永远无法回正。因此这里我们需要对四条腿同时进行补偿。

四条腿的净高度变化求和：

$$
\sum_{i=1}^{4} \Delta H_i = \sum_{i=1}^{4} -L\cos\theta_i \cdot \Delta\theta_i
$$

代入 Δθ = [dp−dr, dp+dr, dp−dr, dp+dr] 和对应的 cos(θ)：

```
Pitch 分量:  L·(+0.707)·dp + L·(−0.707)·dp + L·(−0.707)·dp + L·(+0.707)·dp = 0
Roll 分量:   L·(+0.707)·(−dr) + L·(−0.707)·(+dr) + L·(−0.707)·(−dr) + L·(+0.707)·(+dr) = 0
```

**一阶完全消去。** 每次修正只产生旋转力矩，chassis 平均高度不漂移。


---

## 7. D 项：角速度阻尼

```c
dp += kd_att * pitch_rate;   // kd_att = ROBOT_KD_ATT / ROBOT_JOINT_KD_ATT
dr += kd_att * roll_rate;
```

### 7.1 物理意义

| | P 项 | D 项 |
|---|------|------|
| 依赖量 | 倾角偏差 Δφ | 倾角速度 ω |
| 作用 | 偏了往回拽 | **正在偏就提前顶住** |
| 缺了会怎样 | 稳态误差 | 过冲、震荡、下台阶前翻 |

D 项在倾角偏差还很小的时候就提前出手，本质是速度前馈。最关键的应用场景是下台阶：pitch_rate 瞬间飙升，D 项立刻把腿前撑，防止车头栽下去。

### 7.2 量纲

`kd_att` 量纲为**秒**。实车整定 `kd_att = 0.15 s` 含义：chassis 以 10°/s 倾转时，D 项立即额外贡献 1.5° 关节修正；对比 P 项在一个控制周期（20 ms）内仅累积 0.2° 角度变化——**D 项对下台阶瞬态俯仰冲击的响应比 P 项快近一个数量级。**

### 7.3 与标准 VMC 的对应

标准 VMC 的阻尼项通过力矩路径：$\tau_d = K_d^{\text{vmc}} \cdot L\cos\theta \cdot (-\Delta\dot H)$。

几何捷径将角速度直接乘系数加到 Δθ，其等效性依赖于 MIT 模式 KP 足够大的假设（见第 9 节）。

---

## 8. 软死区设计

```c
// 参数定义见 robot_config.h: ROBOT_DEADZONE, ROBOT_RAMP_HI

ae = fabsf(pe);
if (ae < ROBOT_DEADZONE)      pe = 0.0f;
else if (ae < ROBOT_RAMP_HI)  pe *= (ae - ROBOT_DEADZONE) / (ROBOT_RAMP_HI - ROBOT_DEADZONE);
```

### 8.1 设计意图

| 区间 | 行为 | 原因 |
|------|------|------|
| 0 ~ 2.5° | 死区，pe = 0 | IMU 噪声、地面微小不平不需要修正，避免"抖腿" |
| 2.5° ~ 7° | 线性渐入 | 从零平缓过渡到全量，防止突然切入产生冲击 。 在实际调试的过程中发现如果没有线性渐入的话车辆在偏移角度不大的情况下会抖动|
| > 7° | 全量修正 | 明显偏差，全力修正 |

### 8.2 为什么不用纯死区（hard deadzone）？

纯死区在 2.5° 边界处增益突变：死区内 0 → 边界处瞬间满增益。这个增益不连续性会导致腿角指令跳变，在边界附近引发高频震荡。线性渐入（soft ramp）以很小的计算代价消除了这个不连续性。


---

## 9. 标准 VMC vs Joint-Space 捷径：等价条件

```
路径 A（正交）：Δφ → ΔH → F_y → τ → MIT 执行
路径 B（捷径）：Δφ → ΔH → Δθ → MIT 执行
```

### 9.1 路径 B 隐含的假设

| # | 假设 | 说明 | 失效场景 |
|---|------|------|---------|
| 1 | **准静态** | 忽略 chassis 惯性/动量，每时刻假设静力平衡 | 快速晃动、下台阶 |
| 2 | **刚性接触 + 无滑移** | Δθ 100% 转化为 ΔH | 打滑、软地面、台阶攀爬 |
| 3 | **MIT KP 足够大** | 位置跟踪足够"硬"，力矩通过位置环间接产生 | CLIMB 模式软档 KP=0，VMC 彻底失效 |
| 4 | **四腿独立无耦合** | 忽略四腿通过 chassis 刚体的力耦合 | 崎岖地形、左右轮不同高度 |

### 9.2 总结

**路径 B 是路径 A 在平坦硬地、小角度、准静态条件下的特例。** 代码在实际场景中能跑通，说明这些假设在当前工况下近似成立。D 项（角速度前馈）为假设 1（忽略惯性）打了补丁——在快速运动中额外注入与速度成比例的修正，部分弥补了准静态假设的不足。


---

## 代码索引

| 公式 | 代码位置 | 变量 |
|------|---------|------|
| 式 (4) dp 公式 | `Attitude_Balance.c` | `dp`, `wheelbase`, `ROBOT_LEG_LENGTH`, `cos45` |
| 式 (5) dr 公式 | `Attitude_Balance.c` | `dr`, `ROBOT_CHASSIS_WIDTH` |
| 软死区 | `Attitude_Balance.c` | `ROBOT_DEADZONE`, `ROBOT_RAMP_HI` |
| D 项 | `Attitude_Balance.c` | `kd_att`, `pitch_rate` |
| 四腿分配 | `Attitude_Balance.c` | `deg1..deg4` |
| 默认角度 | `Joint_Ctrl.c` | `ROBOT_J1_DEFAULT_ANGLE..ROBOT_J4_DEFAULT_ANGLE` |
