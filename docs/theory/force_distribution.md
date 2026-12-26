# 矢状面力分配模型

底盘在矢状面（前进方向 + 重力方向）内的力分配推导，覆盖准静态与加速工况。目标：已知底盘几何、COM 位置与加速度，输出四轮法向力分配，为功率控制提供负载分布依据。

---

## 1. 坐标系与约定

```
         +z (上)
         ↑
         |
         |   
         |
    ─────● ─────→ +x (车头)
      几何中心 (0,0)
```

| 符号 | 含义 | 值 |
|------|------|-----|
| $L$ | 腿长 | 0.15 m |
| $W_j$ | 前后关节安装轴距 | 0.40 m（第 5 节算例取 0.30 m 演示） |
| $\theta_f$ | 前腿关节角（从 +x 逆时针） | $-45^\circ + dp$ |
| $\theta_r$ | 后腿关节角 | $-135^\circ + dp$ |
| $\phi$ | chassis pitch 角（nose-up 为正） | — |
| $dp$ | 准静态几何姿态配平输出的角度修正量 | 见式(1) |
| $\text{COM}$ | 质心在 chassis 系中的坐标 | $(\text{COM}_x, \text{COM}_z)$ |

> COM 坐标由实测标定，默认取 $(-0.05, 0)$（几何中心后方 5cm）。

几何中心的选取与底盘物理结构有关，此处选取底盘在矢状面下的几何中心为坐标原点。

---

## 2. 几何建模

### 2.1 足端坐标（chassis 系，姿态自稳后 chassis 回归水平）

前足端（J1/J4）相对于关节安装点 $(+W_j/2,\;0)$：

$$
\begin{aligned}
x_f &= \frac{W_j}{2} + L\cos\theta_f \\
z_f &= L\sin\theta_f
\end{aligned}
$$

后足端（J2/J3）相对于关节安装点 $(-W_j/2,\;0)$：

$$
\begin{aligned}
x_r &= -\frac{W_j}{2} + L\cos\theta_r \\
z_r &= L\sin\theta_r
\end{aligned}
$$

> $\theta_f, \theta_r$ 是**最终关节角**——即用户手动设定的角度 + 准静态几何姿态配平修正量 $dp$ 叠加后的值。公式本身不依赖默认角度，任意 $\theta_f, \theta_r$ 均适用。

### 2.2 姿态自稳耦合

几何姿态配平控制器检测 $\phi$ 后输出角度修正量 $dp$（推导见 `vmc_derivation.md` 式(4)）：

$$
dp(\phi) = \frac{\sin\phi \cdot W_j}{2L \cdot \cos45^\circ} \cdot \frac{180}{\pi} \qquad(1)
$$

最终关节角 = 用户设定角 + 几何配平修正：

$$
\theta_f = \theta_f^{\text{set}} + dp(\phi), \quad \theta_r = \theta_r^{\text{set}} + dp(\phi)
$$

默认设定角为 $\theta_f^{\text{set}} = -45^\circ$、$\theta_r^{\text{set}} = -135^\circ$，遥控器 CH3 可动态调节。

### 2.3 dp 参数化简

代入 $L = 0.15\text{m}$、$W_j = 0.30\text{m}$、$\cos45^\circ = \sqrt{2}/2$，式(1)简化为：

$$
dp(\phi) \approx 81.0 \times \sin\phi \quad (\phi \text{ 单位：弧度}) \qquad(2)
$$

对应关系：$\phi$ 每变化 1°，$dp$ 变化约 1.4°。

---

## 3. 力平衡（Newton-Euler）

将底盘整体（chassis + 四腿 + 轮）视为一个系统，关节力矩为内力，仅考虑外力。

### 3.1 外力列表

| 力 | 符号 | 作用点 | 方向 |
|----|------|--------|------|
| 重力 | $mg$ | COM $( \text{COM}_x, \text{COM}_z)$ | $-z$ |
| 前轮法向力（左右合并） | $N_f$ | 前足端 $(x_f, z_f)$ | $+z$ |
| 后轮法向力（左右合并） | $N_r$ | 后足端 $(x_r, z_r)$ | $+z$ |
| 地面摩擦力（水平驱动） | $f_f + f_r = m a_x$ | 足端接触点（地面高度） | $\pm x$ |

> **负载转移的物理本质**：摩擦力 $m a_x$ 作用在接触点（地面高度），COM 高于地面 $h_{\text{COM}}$，因此摩擦力绕 COM 产生力矩 $m a_x \cdot h_{\text{COM}}$。这就是加速时后轮负载增大、前轮负载减小的根源。

### 3.2 力臂定义

平衡方程需要用到的三个几何量——先定义清楚，再列方程：

$$
\begin{aligned}
d_f &= x_f - \text{COM}_x \quad &\text{（前足端相对 COM 的水平力臂）} \\[2pt]
d_r &= x_r - \text{COM}_x \quad &\text{（后足端相对 COM 的水平力臂）} \\[2pt]
h_{\text{COM}} &= |z_{\text{foot}} - \text{COM}_z| \quad &\text{（COM 离地高度）}
\end{aligned}
$$

> $z_{\text{foot}}$ 为足端 z 坐标。默认关节角下 $z_{\text{foot}} \approx -0.106\text{m}$（几何中心下方 10.6cm）。COM 高度由实测标定，暂取 $h_{\text{COM}} \approx 0.1\text{m}$。

### 3.3 平衡方程

**竖直力**（始终相同）：

$$
N_f + N_r = mg \qquad(1)
$$

**绕 COM 力矩**：

准静态（$a_x = 0$）：

$$
N_f \cdot d_f + N_r \cdot d_r = 0 \qquad(2a)
$$

加速（$a_x \neq 0$）——摩擦力 $m a_x$ 作用在 COM 下方 $h_{\text{COM}}$ 处，叉积得 $+m a_x h_{\text{COM}}$：

$$
N_f \cdot d_f + N_r \cdot d_r + m a_x \cdot h_{\text{COM}} = 0 \qquad(2b)
$$

### 3.4 求解

以加速工况（式 2b）为例——令 $a_x = 0$ 即退化为准静态解。

代入式(1) $N_r = mg - N_f$：

$$
\begin{aligned}
N_f d_f + (mg - N_f) d_r + m a_x h_{\text{COM}} &= 0 \\[4pt]
N_f (d_f - d_r) + mg \cdot d_r + m a_x h_{\text{COM}} &= 0 \\[4pt]
N_f (d_f - d_r) &= -mg \cdot d_r - m a_x h_{\text{COM}}
\end{aligned}
$$

由于 $d_r < 0$（后足端在 COM 后方），引入绝对值 $-d_r = |d_r|$，且 $d_f - d_r = |d_f| + |d_r|$：

$$
\begin{aligned}
N_f (|d_f| + |d_r|) &= mg \cdot |d_r| - m a_x h_{\text{COM}} \\[4pt]
N_f &= \frac{mg \cdot |d_r|}{|d_f| + |d_r|} - \frac{m a_x h_{\text{COM}}}{|d_f| + |d_r|}
\end{aligned}
$$

第一项即准静态解，第二项即负载转移量。同理 $N_r = mg - N_f$ 得对称结果。

---

## 4. 最终公式 — 即插即用

**输入**：

| 参数 | 符号 | 来源 |
|------|------|------|
| 腿长 | $L$ | 实测 |
| 前后关节水平距离 | $W_j$ | 实测 |
| 当前前腿关节角 | $\theta_f$ | 编码器读数（已含 几何配平修正） |
| 当前后腿关节角 | $\theta_r$ | 编码器读数（已含 几何配平修正） |
| COM 在 chassis 系下的 x 坐标 | $\text{COM}_x$ | 离线标定 |
| COM 离地高度 | $h_{\text{COM}}$ | 离线标定（默认 ~0.1m） |
| 底盘总质量 | $m$ | 称重 |
| 底盘水平加速度 | $a_x$ | M3508 转速差分估算 |

**Step 1 — 足端坐标与力臂**：

$$
\begin{aligned}
x_f &= \frac{W_j}{2} + L\cos\theta_f, \quad &d_f &= x_f - \text{COM}_x \\[4pt]
x_r &= -\frac{W_j}{2} + L\cos\theta_r, \quad &d_r &= x_r - \text{COM}_x
\end{aligned}
$$

**Step 2 — 法向力分配**：

准静态（$a_x = 0$）：

$$
\boxed{N_f^{\text{static}} = \frac{|d_r|}{|d_f| + |d_r|} \cdot mg, \quad N_r^{\text{static}} = \frac{|d_f|}{|d_f| + |d_r|} \cdot mg} \qquad(3)
$$

加速工况（$a_x \neq 0$）：

$$
\boxed{N_f = N_f^{\text{static}} - \Delta N, \quad N_r = N_r^{\text{static}} + \Delta N, \quad \Delta N = \frac{m a_x \cdot h_{\text{COM}}}{|d_f| + |d_r|}} \qquad(4)
$$

> $a_x > 0$（向前加速）→ $\Delta N > 0$ → 前轮减载、后轮加载。




---

## 5. 算例

以 $\theta_f = -45^\circ$、$\theta_r = -135^\circ$（默认设定角）、COM = $(-0.05, 0)$、$L = 0.15\text{m}$、$W_j = 0.30\text{m}$ 为例。

### 5.1 准静态（$a_x = 0$）

| $\phi$ | $dp$ | $\theta_f$ | $\theta_r$ | $d_f$ | $d_r$ | $N_f/mg$ | $N_r/mg$ |
|--------|------|-----------|-----------|-------|-------|----------|----------|
| 0° | 0° | −45° | −135° | 0.306 | −0.206 | **40%** | **60%** |
| +5° | 7.1° | −37.9° | −127.9° | 0.298 | −0.195 | 40% | 60% |
| +10° | 14.1° | −30.9° | −120.9° | 0.283 | −0.178 | 39% | 61% |
| −5° | −7.1° | −52.1° | −142.1° | 0.313 | −0.216 | 41% | 59% |

**结论 A**：在正常 $\phi$ 范围（±10°）内，姿态自稳将力分配变化压缩到 1% 以内。力分配由 COM 位置主导，$\phi$ 的影响可忽略。

### 5.2 加速工况（$\phi = 0$, $h_{\text{COM}} = 0.1\text{m}$）

由式(4)，$|d_f| + |d_r| = 0.512\text{m}$：

| $a_x$ | 场景 | $\Delta N / mg$ | $N_f/mg$ | $N_r/mg$ |
|-------|------|-----------------|----------|----------|
| 0 | 匀速 | 0 | 40% | 60% |
| $+1 \text{ m/s}^2$ | 轻推 | +2% | 38% | 62% |
| $+3 \text{ m/s}^2$ | 猛推 | +6% | 34% | 66% |
| $+5 \text{ m/s}^2$ | 极限加速 | +10% | 30% | 70% |
| $-2 \text{ m/s}^2$ | 急刹 | −4% | 44% | 56% |

**结论 B**：$a_x \approx 3\text{m/s}^2$ 时（P4 怼台阶的典型加速度），后轮负载从 60% 升到 66%——**负载转移效应在猛推时不可忽略**。功率控制应在加速阶段进一步向后轮倾斜功率配额。

> 若用户通过遥控器 CH3 调节了关节角度（$\theta_f, \theta_r$ 偏离默认值），直接用当前角度代入第 4 节即可。

---

## 代码索引

| 公式 | 用途 | 变量 |
|------|------|------|
| 式(2) $dp(\phi)$ | $\phi$ → 角度修正量 | 见 `Attitude_Balance.c` |
| 式(3)(4) $N_f, N_r$ | 法向力分配 | `d_f`, `d_r`, COM |
| $P \propto N \cdot v$ | 功率估算 | 各轮 $N$, 各轮速度指令 |
