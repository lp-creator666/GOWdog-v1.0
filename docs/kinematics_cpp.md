# `kinematics.cpp` 完整技术解析与全变量字典

本文档对四足机器人并联同轴五连杆平面运动学求解器 `kinematics.cpp` 进行全面拆解，涵盖**机构几何拓扑、坐标系与角度映射约定、配置与状态结构体字段字典**，以及 **6 个核心函数（辅助几何求解器、正运动学 `fk`、逆运动学 `ik`、解析雅可比 `jacobian`、软件限位 `inLimits`）** 的逐行代码分析与参数变量说明。

---

## 1. 整体架构与五连杆几何拓扑

### 1.1 代码组织结构
`kinematics.cpp` 采用“内部无状态几何原语 + 外部面向对象封装”的分层设计：
1. **匿名命名空间（`namespace { ... }`）**：存放纯数学工具函数 `u()`、`perp()` 和 `circleIntersect()`。它们不依赖任何机器人配置状态，仅在当前编译单元内部可见，避免污染全局符号表。
2. **`LegKinematics` 类成员函数**：绑定单条机械腿的物理参数 `cfg_`，对外提供标准化的运动学与微分运动学接口：
   * `fk()`：已知电机角 $\mathbf{q}$，求足端位置 $\mathbf{F}$、闭环铰链 $\mathbf{C}$ 及被动膝关节角。
   * `ik()`：已知目标足端位置 $\mathbf{F}$，反解两台主动电机的控制角 $\mathbf{q}$。
   * `jacobian()`：求解当前位形下的 $2 \times 2$ 解析雅可比矩阵 $\mathbf{J}(\mathbf{q}) = \frac{\partial \mathbf{F}}{\partial \mathbf{q}}$，支撑速度映射 $\dot{\mathbf{F}} = \mathbf{J}\dot{\mathbf{q}}$ 与虚拟模型力控 $\boldsymbol{\tau} = \mathbf{J}^T \mathbf{f}$。
   * `inLimits()`：校验输入关节角是否处于合法软件限位区间内。

### 1.2 并联同轴五连杆平面拓扑（矢状面 $XZ$）
两台主动电机在髋关节原点 $\mathbf{H}(0, 0)$ 处同轴安装，分别驱动前、后两根主动大腿；远端通过两根等长从动小腿在被动铰链 $\mathbf{C}$ 处闭环连接，且足端 $\mathbf{F}$ 刚性固连在后侧（$0$ 号）小腿零件的延长端上：

```text
                H (0, 0)  <-- 同轴双电机髋关节原点
               / \
          L1  /   \  L1   <-- 两根主动大腿（绝对极角 th0, th1）
             /     \
           K0       K1    <-- 后侧（0号）与前侧（1号）主动肘关节
             \     /
          L2  \   /  L2   <-- 两根从动小腿（绝对极角 psi0, psi1）
               \ /
                C         <-- 远端闭环被动铰链（两圆交点）
                 \
                  \  Lf 刚性延伸段（与 K0-C 构成同一刚体，固有夹角 delta）
                   \
                    F     <-- 最终足端触地点（极角 phi = psi0 + delta）
```

### 1.3 坐标系与角度换算约定
* **平面直角坐标系**：以髋关节 $\mathbf{H}$ 为原点 $(0, 0)$，水平向前为 $+X$ 轴（极角 $0^\circ$），垂直向上为 $+Z$ 轴（代码中用二维向量 `Vec2` 的 `.x()` 和 `.y()` 分量表示），逆时针旋转为正方向。
* **电机角 $\mathbf{q}$ 与连杆绝对极角 $\boldsymbol{\theta}$ 的映射**：
  $$\theta_i = \alpha_i - s_i q_i \qquad (i \in \{0, 1\})$$
  * 当 $q_i = 0$（机器狗处于标定站立零位）时，主动大腿正好停留在初始标定极角 $\alpha_i$ 处。
  * $s_i \in \{+1, -1\}$ 为电机转向符号，用于消除左右腿镜像安装导致的旋转方向相反问题。

---

## 2. 全局配置 `cfg_` 与输出状态 `LegKinematicsState` 字典

在进入具体函数前，先明确文件中频繁访问的类的私有配置成员 `cfg_`（`LegConfig` 类型）和正运动学输出结构体 `LegKinematicsState` 的每一个字段含义：

| 变量 / 字段名 | 类型 | 单位 | 物理与几何含义说明 |
| :--- | :--- | :--- | :--- |
| `cfg_.L1` | `double` | $\text{m}$ | **主动大腿长度**：髋关节原点 $\mathbf{H}$ 到主动肘关节 $\mathbf{K}_0$、$\mathbf{K}_1$ 的连杆中心距。 |
| `cfg_.L2` | `double` | $\text{m}$ | **从动小腿长度**：肘关节 $\mathbf{K}_0$、$\mathbf{K}_1$ 到远端闭环铰链 $\mathbf{C}$ 的连杆中心距。 |
| `cfg_.Lf` | `double` | $\text{m}$ | **足端刚体有效臂长**：后肘关节 $\mathbf{K}_0$ 到最终足端触地点 $\mathbf{F}$ 的直线距离（$\mathbf{K}_0, \mathbf{C}, \mathbf{F}$ 固连在同一刚体上）。 |
| `cfg_.axis_sign[0..1]` | `int` | 无量纲 | **电机转向符号 $s_0, s_1$**：取值只能为 $+1$ 或 $-1$，使左右两侧镜像安装电机的指令正方向在物理摆腿方向上保持一致。 |
| `cfg_.alpha_rad[0..1]` | `double` | $\text{rad}$ | **大腿零位偏置角 $\alpha_0, \alpha_1$**：标定零位（$q_0=0, q_1=0$）时，两根主动大腿向量 $\mathbf{H} \to \mathbf{K}_0$、$\mathbf{H} \to \mathbf{K}_1$ 相对 $+X$ 轴的绝对极角。 |
| `cfg_.beta_rad[0..1]` | `double` | $\text{rad}$ | **小腿零位偏置角 $\beta_0, \beta_1$**：标定零位时，两根从动小腿向量 $\mathbf{K}_0 \to \mathbf{C}$、$\mathbf{K}_1 \to \mathbf{C}$ 相对 $+X$ 轴的绝对极角。 |
| `cfg_.gamma_rad` | `double` | $\text{rad}$ | **足端零位偏置角 $\gamma$**：标定零位时，后肘关节指向足端向量 $\mathbf{K}_0 \to \mathbf{F}$ 相对 $+X$ 轴的绝对极角。 |
| `cfg_.fk_branch` | `int` | 无量纲 | **正运动学构型分支符号**（$+1$ 或 $-1$）：在以 $\mathbf{K}_0, \mathbf{K}_1$ 为圆心的两个交点中，选定位于下侧（工作空间内）的闭环铰链 $\mathbf{C}$。 |
| `cfg_.ik_branch[0..1]` | `int` | 无量纲 | **逆运动学构型分支符号**（$+1$ 或 $-1$）：`[0]` 用于从 $(\mathbf{H}, \mathbf{F})$ 求后肘关节 $\mathbf{K}_0$ 时的分支选择；`[1]` 用于从 $(\mathbf{H}, \mathbf{C})$ 求前肘关节 $\mathbf{K}_1$ 时的分支选择。 |
| `cfg_.q_min_rad[0..1]` | `double` | $\text{rad}$ | **关节最小软件限位**：0 号与 1 号主动电机允许运行的最小弧度下限。 |
| `cfg_.q_max_rad[0..1]` | `double` | $\text{rad}$ | **关节最大软件限位**：0 号与 1 号主动电机允许运行的最大弧度上限。 |
| `out.knee` | `Vec2` | $\text{m}$ | **远端闭环铰链坐标 $\mathbf{C}$**：两根从动小腿汇合处的二维平面位置。 |
| `out.foot` | `Vec2` | $\text{m}$ | **足端触地点坐标 $\mathbf{F}$**：最终末端执行器在髋关节坐标系下的二维位置。 |
| `out.passive_q[0..1]` | `double` | $\text{rad}$ | **被动膝关节相对转角**：两根小腿相对各自大腿偏离标定零位夹角的相对角度，用于仿真闭环约束初始化及死点监控。 |
| `out.valid` | `bool` | 无量纲 | **正运动学求解有效标志**：为 `true` 表示当前关节角处于闭链物理可达域内，所有输出字段均合法。 |

---

## 3. 逐模块详解与全变量说明

### 3.1 匿名命名空间：平面向量与双圆求交原语

#### (1) `Vec2 u(double a)`
```cpp
Vec2 u(double a){
    return Vec2(std::cos(a),std::sin(a));
}
```
* **参数与变量**：
  * `a`（`double`）：平面极角（单位 $\text{rad}$），定义为从 $+X$ 轴逆时针旋转到目标方向的有向角。
  * 返回值（`Vec2`）：长度恒为 $1$ 的平面单位方向向量 $\mathbf{u}(a) = [\cos a,\ \sin a]^T$。
* **作用**：将标量角度映射为二维方向向量，避免在正逆解中反复书写零散的 `std::cos` 和 `std::sin`。

#### (2) `Vec2 perp(const Vec2& e)`
```cpp
Vec2 perp(const Vec2&e){
    return Vec2(-e.y(),e.x());
}
```
* **参数与变量**：
  * `e`（`const Vec2&`）：任意输入的二维平面向量 $[e_x,\ e_y]^T$。
  * 返回值（`Vec2`）：将输入向量逆时针旋转 $90^\circ$ 得到的正交向量 $\text{perp}(\mathbf{e}) = [-e_y,\ e_x]^T$。
* **作用**：
  1. **双圆求交**：配合连心线单位向量 $\mathbf{e}$ 构造局部正交基，沿垂直方向偏移弦高。
  2. **解析求导**：利用恒等式 $\frac{d}{da}\mathbf{u}(a) = [-\sin a,\ \cos a]^T = \text{perp}(\mathbf{u}(a))$，直接将旋转导数转化为向量操作。

#### (3) `bool circleIntersect(...)`
```cpp
bool circleIntersect(const Vec2& a,double ra,
                     const Vec2& b,double rb,
                     int branch,Vec2& out)
```
* **所有参数与局部变量字典**：

| 名称 | 角色 | 类型 | 详细说明 |
| :--- | :--- | :--- | :--- |
| `a` | 输入参数 | `const Vec2&` | 第一个圆的圆心二维坐标。 |
| `ra` | 输入参数 | `double` | 第一个圆的半径（必须为正长度，单位 $\text{m}$）。 |
| `b` | 输入参数 | `const Vec2&` | 第二个圆的圆心二维坐标。 |
| `rb` | 输入参数 | `double` | 第二个圆的半径（必须为正长度，单位 $\text{m}$）。 |
| `branch` | 输入参数 | `int` | 构型分支选择标志（仅接受 $+1$ 或 $-1$），决定选取连心线 $\mathbf{ab}$ 左侧（$+1$）还是右侧（$-1$）的交点。 |
| `out` | 输出参数 | `Vec2&` | 求交成功时写入的目标交点二维坐标。 |
| `d` | 局部变量 | `const Vec2` | 从圆心 `a` 指向圆心 `b` 的连心线向量 $\mathbf{d} = \mathbf{b} - \mathbf{a}$。 |
| `D` | 局部变量 | `const double` | 两圆心之间的欧氏距离 $D = \|\mathbf{d}\|$。 |
| `e` | 局部变量 | `const Vec2` | 沿连心线 $\mathbf{a} \to \mathbf{b}$ 方向的单位基向量 $\mathbf{e} = \mathbf{d}/D$。 |
| `n` | 局部变量 | `const Vec2` | 垂直于连心线（逆时针 $90^\circ$）的单位法向基向量 $\mathbf{n} = \text{perp}(\mathbf{e})$。 |
| `x` | 局部变量 | `const double` | 两圆交点向连心线作垂线时，垂足距离圆心 `a` 的有向投影长度。 |
| `h2` | 局部变量 | `const double` | 公共弦半弦长的平方 $h^2 = r_a^2 - x^2$。 |

* **逐行逻辑与数学推导**：
  1. **分支符号检查**：`if(branch != 1 && branch != -1) return false;` 防止非法分支值破坏杆长约束。
  2. **同心与 `NaN` 防护**：`if(!(D > 1e-12)) return false;` 写成否定形式可同时拦截两圆同心（防止后续除以 $D$ 除零）以及坐标中含有 `NaN` 的脏数据。
  3. **三角形可达域检查**：`if(D > ra + rb || D < std::abs(ra - rb)) return false;` 拦截两圆相离（超最大伸展半径）或大圆内含小圆（超最小折叠限位）的无解情形。
  4. **勾股定理求垂足投影 $x$ 与半弦高 $h$**：左右两个直角三角形共享同一条半弦高 $h$：
     $$r_a^2 - x^2 = h^2 = r_b^2 - (D - x)^2 \implies x = \frac{r_a^2 - r_b^2 + D^2}{2D}$$
  5. **向量合成**：从圆心 $\mathbf{a}$ 出发，先沿 $\mathbf{e}$ 走距离 $x$ 到达弦中点，再沿法向 $\mathbf{n}$ 偏移 $\text{branch} \cdot \sqrt{h^2}$ 到达交点：
     $$\mathbf{out} = \mathbf{a} + x\mathbf{e} + \text{branch} \cdot \sqrt{h^2}\,\mathbf{n}$$

---

### 3.2 构造函数与配置访问器

```cpp
LegKinematics::LegKinematics(const LegConfig& config) : cfg_(config) {}
const LegConfig& LegKinematics::config() const { return cfg_; }
```
* **参数与变量**：
  * `config`（`const LegConfig&`）：构造时传入的单条腿机械几何配置。
  * `cfg_`（`LegConfig`）：类私有成员，使用成员初始化列表直接拷贝保存，将几何尺寸与运行期求解逻辑绑定。`config()` 返回常量引用，供外部只读查阅腿部参数。

---

### 3.3 正运动学求解：`LegKinematics::fk`

```cpp
bool LegKinematics::fk(const Vec2& q, LegKinematicsState& out) const
```

* **所有参数与局部变量字典**：

| 名称 | 角色 | 类型 | 详细说明 |
| :--- | :--- | :--- | :--- |
| `q` | 输入参数 | `const Vec2&` | 两台主动电机相对标定零位的控制角向量 $[q_0,\ q_1]^T$（单位 $\text{rad}$）。 |
| `out` | 输出参数 | `LegKinematicsState&` | 存放正运动学所有解算结果的完整状态结构体。 |
| `s0, s1` | 局部变量 | `const double` | 将整型的 `cfg_.axis_sign[0..1]` 转为双精度浮点数的电机转向符号（$+1.0$ 或 $-1.0$）。 |
| `th0, th1` | 局部变量 | `const double` | 当前时刻后侧（$0$ 号）与前侧（$1$ 号）主动大腿在平面坐标系中的绝对极角 $\theta_0, \theta_1$（$\text{rad}$）。 |
| `H` | 局部变量 | `const Vec2` | 同轴双电机髋关节旋转中心，固定为原点 $(0.0, 0.0)$。 |
| `K0, K1` | 局部变量 | `const Vec2` | 后侧与前侧主动大腿末端的肘关节二维坐标（作为下一步双圆求交的两个圆心）。 |
| `C` | 局部变量 | `Vec2` | 远端闭环被动铰链（两根从动小腿汇合点）的二维坐标。 |
| `r0, r1` | 局部变量 | `const Vec2` | 分别从肘关节 `K0`、`K1` 指向闭环铰链 `C` 的从动小腿向量（模长均为 `cfg_.L2`）。 |
| `psi0, psi1` | 局部变量 | `const double` | 当前时刻两根从动小腿向量 $\mathbf{r}_0, \mathbf{r}_1$ 在平面坐标系下的绝对极角 $\psi_0, \psi_1$（$\text{rad}$）。 |
| `delta` | 局部变量 | `const double` | 后小腿刚体零件上射线 $\mathbf{K}_0 \to \mathbf{C}$ 与射线 $\mathbf{K}_0 \to \mathbf{F}$ 之间的固有机械夹角 $\delta = \gamma - \beta_0$（$\text{rad}$）。 |

* **逐行执行流程**：
  1. **输出清零与参数安检**：先执行 `out = LegKinematicsState{};` 重置输出（保证中途失败返回 `false` 时 `out.valid` 为 `false`）；接着检查输入 `q` 不含 `NaN/Inf`、三段有效杆长均大于 $0$，且 `cfg_.fk_branch` 为 $\pm 1$。
  2. **求主动肘关节坐标 `K0`、`K1`**：由 $\theta_i = \alpha_i - s_i q_i$ 算出两根大腿的绝对方向，沿着半径 $L_1$ 推出：
     $$\mathbf{K}_0 = \mathbf{H} + L_1 \mathbf{u}(\theta_0), \qquad \mathbf{K}_1 = \mathbf{H} + L_1 \mathbf{u}(\theta_1)$$
  3. **双圆求交定位闭环铰链 `C`**：分别以 $\mathbf{K}_0$、$\mathbf{K}_1$ 为圆心，小腿长 $L_2$ 为半径，传入 `cfg_.fk_branch` 调用 `circleIntersect()` 求解两根小腿的交点 $\mathbf{C}$。若返回 `false`，说明当前指令超出了五连杆闭链物理可达范围。
  4. **反推被动膝关节角 `out.passive_q[0..1]`**：通过 `std::atan2` 计算小腿当前极角 $\psi_0, \psi_1$，扣除零位偏置角 $\beta_i$ 与主动大腿转角 $q_i$ 得到膝关节相对转角：
     $$q_{\text{passive}, i} = s_i(\beta_i - \psi_i) - q_i$$
  5. **沿后小腿刚体偏角 $\delta$ 计算足端 `out.foot`**：因为 $\mathbf{K}_0, \mathbf{C}, \mathbf{F}$ 固连在同一块后小腿金属件上，射线 $\mathbf{K}_0 \to \mathbf{F}$ 的当前极角恒为 $\psi_0 + \delta$，从 $\mathbf{K}_0$ 出发沿该方向走过足端臂长 $L_f$ 即得足端坐标：
     $$\mathbf{F} = \mathbf{K}_0 + L_f \mathbf{u}(\psi_0 + \delta)$$

---

### 3.4 逆运动学求解：`LegKinematics::ik`

```cpp
bool LegKinematics::ik(const Vec2& foot, Vec2& q) const
```

* **所有参数与局部变量字典**：

| 名称 | 角色 | 类型 | 详细说明 |
| :--- | :--- | :--- | :--- |
| `foot` | 输入参数 | `const Vec2&` | 目标足端在髋关节平面坐标系下的二维坐标 $[x_f,\ z_f]^T$（单位 $\text{m}$）。 |
| `q` | 输出参数 | `Vec2&` | 求解得到的两轴主动电机目标控制角向量 $[q_0,\ q_1]^T$（单位 $\text{rad}$）。 |
| `H` | 局部变量 | `const Vec2` | 同轴髋关节原点 $(0.0, 0.0)$。 |
| `delta` | 局部变量 | `const double` | 后小腿刚体固有机械夹角 $\delta = \gamma - \beta_0$（$\text{rad}$）。 |
| `K0` | 局部变量 | `Vec2` | 第一步双圆求交解出的后侧（$0$ 号）主动肘关节二维坐标。 |
| `phi` | 局部变量 | `const double` | 当前姿态下向量 $\mathbf{K}_0 \to \mathbf{foot}$ 在平面坐标系中的绝对极角 $\varphi$（$\text{rad}$）。 |
| `psi0` | 局部变量 | `const double` | 减去固有夹角 $\delta$ 后还原出的后小腿 $\mathbf{K}_0 \to \mathbf{C}$ 绝对极角 $\psi_0 = \varphi - \delta$（$\text{rad}$）。 |
| `C` | 局部变量 | `const Vec2` | 还原出的远端闭环被动铰链二维坐标。 |
| `K1` | 局部变量 | `Vec2` | 第二步双圆求交解出的前侧（$1$ 号）主动肘关节二维坐标。 |
| `kPi` | 局部变量 | `constexpr double` | 编译期高精度圆周率常量 $\pi = 3.14159265358979323846$，避免跨平台 `M_PI` 宏缺失。 |
| `theta0, theta1` | 局部变量 | `const double` | 由 $\mathbf{K}_0, \mathbf{K}_1$ 坐标通过 `std::atan2` 反推的两根主动大腿绝对极角 $\theta_0, \theta_1$。 |
| `s0, s1` | 局部变量 | `const double` | 电机转向符号（$+1.0$ 或 $-1.0$）。 |
| `q0, q1` | 局部变量 | `const double` | 反解并经 `std::remainder(..., 2.0 * kPi)` 归一化到主值区间 $(-\pi, \pi]$ 后的电机控制角。 |

* **逐行执行流程（两阶段双圆求交法）**：
  1. **第一轮求交锁定后肘关节 $\mathbf{K}_0$**：由于 $\mathbf{K}_0, \mathbf{C}, \mathbf{F}$ 刚性一体，$\|\mathbf{K}_0 - \mathbf{F}\| \equiv L_f$ 且 $\|\mathbf{K}_0 - \mathbf{H}\| \equiv L_1$。因此以 $\mathbf{H}$（半径 $L_1$）和 $\mathbf{foot}$（半径 $L_f$）为两圆圆心，传入 `cfg_.ik_branch[0]` 直接锁定 $\mathbf{K}_0$。
  2. **还原后小腿极角 $\psi_0$ 与闭环铰链 $\mathbf{C}$**：先用 `std::atan2` 求向量 $\mathbf{foot} - \mathbf{K}_0$ 的极角 $\varphi$，减去固定机械夹角 $\delta$ 退回后小腿朝向 $\psi_0 = \varphi - \delta$，再沿小腿长 $L_2$ 算出闭环铰链 $\mathbf{C} = \mathbf{K}_0 + L_2 \mathbf{u}(\psi_0)$。
  3. **第二轮求交锁定前肘关节 $\mathbf{K}_1$**：闭环点 $\mathbf{C}$ 确定后，前侧链条退化为标准二连杆，以 $\mathbf{H}$（半径 $L_1$）和 $\mathbf{C}$（半径 $L_2$）为圆心，传入 `cfg_.ik_branch[1]` 解出 $\mathbf{K}_1$。
  4. **极角反解电机角 $\mathbf{q}$ 并做周期归一化**：由 $\theta_i = \alpha_i - s_i q_i$ 移项得 $q_i = s_i(\alpha_i - \theta_i)$，外层套用 `std::remainder(..., 2\pi)` 消除跨 $-\pi/+\pi$ 边界时的 $2\pi$ 多圈跳变。

---

### 3.5 解析雅可比矩阵求解：`LegKinematics::jacobian`

```cpp
bool LegKinematics::jacobian(const Vec2& q, Mat2& out) const
```

* **所有参数与局部变量字典**：

| 名称 | 角色 | 类型 | 详细说明 |
| :--- | :--- | :--- | :--- |
| `q` | 输入参数 | `const Vec2&` | 当前主动电机关节角向量 $[q_0,\ q_1]^T$（单位 $\text{rad}$）。 |
| `out` | 输出参数 | `Mat2&` | 输出的 $2 \times 2$ 解析雅可比矩阵 $\mathbf{J}(\mathbf{q}) = \begin{bmatrix} \frac{\partial F_x}{\partial q_0} & \frac{\partial F_x}{\partial q_1} \\ \frac{\partial F_z}{\partial q_0} & \frac{\partial F_z}{\partial q_1} \end{bmatrix}$。 |
| `s` | 局部变量 | `LegKinematicsState` | 内部临时状态结构体，用于接收 `fk(q, s)` 解算出的当前构型节点坐标。 |
| `s0, s1` | 局部变量 | `const double` | 电机转向符号（$+1.0$ 或 $-1.0$）。 |
| `th0, th1` | 局部变量 | `const double` | 两根主动大腿的当前绝对极角 $\theta_0, \theta_1$。 |
| `u0, u1` | 局部变量 | `const Vec2` | 两根主动大腿的单位方向向量 $\mathbf{u}(\theta_0), \mathbf{u}(\theta_1)$。 |
| `K0, K1` | 局部变量 | `const Vec2` | 两主动肘关节二维坐标 $L_1\mathbf{u}_0, L_1\mathbf{u}_1$。 |
| `C` | 局部变量 | `const Vec2` | 远端闭环被动铰链坐标（直接取自 `s.knee`）。 |
| `r0, r1` | 局部变量 | `const Vec2` | 两根从动小腿向量 $\mathbf{C} - \mathbf{K}_0$ 与 $\mathbf{C} - \mathbf{K}_1$（模长均为 $L_2$）。 |
| `det` | 局部变量 | `const double` | 二维向量叉积 $\mathbf{r}_0 \times \mathbf{r}_1 = r_{0x}r_{1y} - r_{0y}r_{1x} = L_2^2 \sin(\psi_1 - \psi_0)$，既是闭链奇异度指标，也是克莱姆法则求解器的分母行列式。 |
| `uf` | 局部变量 | `const Vec2` | 从后肘关节 $\mathbf{K}_0$ 指向足端 `s.foot` 的单位方向向量 $\mathbf{u}_f$。 |
| `dK0, dK1` | 局部变量 | `const Vec2` | 主动肘关节 $\mathbf{K}_0, \mathbf{K}_1$ 对各自电机角 $q_0, q_1$ 的位置偏导向量 $\frac{\partial \mathbf{K}_i}{\partial q_i} = -s_i L_1 \text{perp}(\mathbf{u}_i)$。 |
| `solve_dc` | 局部 Lambda | 闭包函数 | 闭环约束微分方程组求解器。接收右端标量 `b0`, `b1`，用克莱姆法则解出闭环铰链偏导向量 `dc`。 |
| `dc` | 局部变量 | `Vec2` | 闭环被动铰链 $\mathbf{C}$ 对当前求偏导关节角 $q_i$ 的灵敏度向量 $\frac{\partial \mathbf{C}}{\partial q_i}$。 |
| `dpsi_q0` | 局部变量 | `const double` | 固定 $q_1$ 时，后小腿极角 $\psi_0$ 对 $q_0$ 的角速度灵敏度 $\frac{\partial \psi_0}{\partial q_0}$。 |
| `dpsi_q1` | 局部变量 | `const double` | 固定 $q_0$ 时，后小腿极角 $\psi_0$ 对 $q_1$ 的角速度灵敏度 $\frac{\partial \psi_0}{\partial q_1}$。 |

* **逐行微分推导原理**：
  1. **软件限位与正运动学前置校验**：先清零 `out`，随后要求 `inLimits(q)` 与 `fk(q, s)` 均通过，确保求解点在安全工作区内。
  2. **闭链奇异位形熔断**：计算 $\text{det} = \mathbf{r}_0 \times \mathbf{r}_1$。当两根小腿完全折叠共线或拉直成一条直线时，$\sin(\psi_1 - \psi_0) \to 0$，机构进入运动学死点，`!(std::abs(det) > 1e-9)` 会立即拦截并返回 `false`，防止后续除零产生无穷大力矩指令。
  3. **闭环杆长约束求导（`solve_dc`）**：由于两根小腿刚体长度恒为 $L_2$，恒有 $\|\mathbf{C} - \mathbf{K}_0\|^2 = L_2^2$ 和 $\|\mathbf{C} - \mathbf{K}_1\|^2 = L_2^2$。对任一关节角 $q_i$ 求偏导得线性方程组：
     $$\begin{cases} r_{0x}\frac{\partial C_x}{\partial q_i} + r_{0y}\frac{\partial C_y}{\partial q_i} = \mathbf{r}_0 \cdot \frac{\partial \mathbf{K}_0}{\partial q_i} \triangleq b_0 \\ r_{1x}\frac{\partial C_x}{\partial q_i} + r_{1y}\frac{\partial C_y}{\partial q_i} = \mathbf{r}_1 \cdot \frac{\partial \mathbf{K}_1}{\partial q_i} \triangleq b_1 \end{cases}$$
     `solve_dc` 直接应用克莱姆法则（Cramer's Rule）在常数时间内解出 $\mathbf{dc} = \frac{\partial \mathbf{C}}{\partial q_i}$。
  4. **分列组装足端偏导数**：对足端位置公式 $\mathbf{F} = \mathbf{K}_0 + L_f \mathbf{u}(\psi_0 + \delta)$ 求偏导（$\delta$ 为常数，偏导为 $0$）：
     * **第 $0$ 列（对 $q_0$ 求偏导，固定 $q_1$ 使得 $\frac{\partial \mathbf{K}_1}{\partial q_0} = \mathbf{0}$）**：传入 $b_0 = \mathbf{r}_0 \cdot \mathbf{dK}_0,\ b_1 = 0$ 求得 $\mathbf{dc}$，利用 $\frac{\partial \psi_0}{\partial q_0} = \frac{\text{perp}(\mathbf{r}_0) \cdot (\mathbf{dc} - \mathbf{dK}_0)}{L_2^2}$ 算出小腿角速度灵敏度，合成第 $0$ 列：
       $$\mathbf{J}_{:, 0} = \frac{\partial \mathbf{F}}{\partial q_0} = \mathbf{dK}_0 + L_f \frac{\partial \psi_0}{\partial q_0} \text{perp}(\mathbf{u}_f)$$
     * **第 $1$ 列（对 $q_1$ 求偏导，固定 $q_0$ 使得 $\frac{\partial \mathbf{K}_0}{\partial q_1} = \mathbf{0}$）**：传入 $b_0 = 0,\ b_1 = \mathbf{r}_1 \cdot \mathbf{dK}_1$ 求得 $\mathbf{dc}$，此时 $\mathbf{K}_0$ 不动，足端位移完全由后小腿绕 $\mathbf{K}_0$ 转动产生：
       $$\mathbf{J}_{:, 1} = \frac{\partial \mathbf{F}}{\partial q_1} = L_f \frac{\partial \psi_0}{\partial q_1} \text{perp}(\mathbf{u}_f)$$

---

### 3.6 关节软件限位检查：`LegKinematics::inLimits`

```cpp
bool LegKinematics::inLimits(const Vec2& q) const {
    if (!q.allFinite()) return false;
    return q[0] >= cfg_.q_min_rad[0] && q[0] <= cfg_.q_max_rad[0] &&
           q[1] >= cfg_.q_min_rad[1] && q[1] <= cfg_.q_max_rad[1];
}
```
* **参数与变量**：
  * `q`（`const Vec2&`）：待检查的两轴主动电机关节角向量 $[q_0,\ q_1]^T$（单位 $\text{rad}$）。
  * `cfg_.q_min_rad[0..1]`、`cfg_.q_max_rad[0..1]`：配置文件中设定的两轴电机允许工作的闭区间边界 $[\,q_{\min, i},\ q_{\max, i}\,]$。
* **作用**：先用 `q.allFinite()` 排除 `NaN/Inf` 异常浮点数，再逐轴验证 $q_0$ 和 $q_1$ 是否均落在合法物理安全范围内，防止机械腿发生自碰撞或拉扯损坏。