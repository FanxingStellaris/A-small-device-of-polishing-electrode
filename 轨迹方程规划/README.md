## 1. 两种候选 8 字轨迹方程对比

用于玻碳电极（GCE）打磨的轨迹，经验上需要用到 **8 字形轨迹**。我挑了两种经典的平面 8 字曲线对比：**利萨茹（Lissajous / Gerono）曲线**和 **Booth 双纽线**。

- **① 利萨茹曲线（Lissajous）**：

$$
x = \sin \theta,\qquad y = k \sin 2\theta
$$

$k = 1.0$ 时为标准 Gerono 8 字（单瓣瘦高）；调小 $k \approx 0.55$ 可压扁比例，但腰部交叉角仍偏尖、外瓣弧度不够饱满。

- **② Booth 双纽线（本项目首选）**：

$$
(x^2 + y^2)^2 + \frac{y^2}{c} = x^2 + y^2
$$

$c$ 越接近 $1$ 两瓣越圆润（取 $c = 1$ 时退化为两相切圆）；取 $c = 0.85$ 时既保留顺滑的中心交叉，又拥有接近圆盘的饱满两瓣。

![利萨茹曲线与 Booth 双纽线对比](./images/01_lissajous_vs_booth.png)

> Booth 双纽线的极坐标形式参数方程是：
>
> $$
> x(\psi) = \pm A \cos\psi \sqrt{1 - c \sin^2\psi},\qquad y(\psi) = A\sqrt{c}\sin\psi\cos\psi \quad \left(\psi \in \left[-\frac{\pi}{2}, \frac{\pi}{2}\right]\right)
> $$
>
> 其中 $A$ 为物理半宽。

---

## 2. 两种候选机械结构

对应上述两种曲线，候选的纯机械实现方案有两种：

- **① 齿轮双偏心轮机构（对应利萨茹曲线）**：结构简单，靠 1:2 齿轮带两个偏心销配正交滑槽直接合成正弦运动。
- **② 齿轮五杆机构（对应 Booth 双纽线）**：全转动副（铰链），通过数值方法（**Symmetric Chamfer RMS**）优化连杆参数逼近 Booth 曲线，从而约束出整套机构尺寸。

我先选了**第二种（齿轮五杆）**完成实物原型，打算等后面自制的电化学工作站电路板和 **AD5941** 到货后，实测玻碳电极铁氰化钾 CV 的 $\Delta E_p$ 验收抛光效果，再看实测表现决定是否补做第一种做对照。

### 先把齿轮五杆看成一个“黑盒函数”

在展开细节推导前，不妨把最终承载麂皮盘的输出点 $F$ 简单地理解成一个包含 11 个结构/位姿参数和 1 个输入转角 $\theta$ 的函数：

$$
F_{\text{world}}(a, r_2, L_1, L_2, u, v, \varphi_0, s, \alpha, t_x, t_y \,;\, \theta) \in \mathbb{R}^2
$$

固定一组 11 个设计变量 $\mathbf{x} = [a, r_2, L_1, L_2, u, v, \varphi_0, s, \alpha, t_x, t_y]$ 后，让输入角 $\theta$ 从 $0^\circ$ 遍历到 $360^\circ$ 即可得到由这 11 个参数唯一确定的一条轨迹采样**点集（点云）** $\mathcal{P}(\mathbf{x}) = \{p_1, p_2, \dots, p_M\}$ 。用这个点集与目标 Booth 点云 $\mathcal{Q}$ 计算误差并最小化，就能反推出我们需要的整套连杆尺寸。

---

## 3. 五杆机构的建系说明与坐标点命名

| 符号 | 几何含义 |
| :---: | :--- |
| $O_1$ | 齿轮 1 中心（输入轴），坐标 $(-a, 0)$ |
| $O_2$ | 齿轮 2 中心（输出轴），坐标 $(+a, 0)$ |
| $A$ | 连杆 1（输入曲柄）端点，满足 $\lvert O_1 A \rvert = r_1 = 1$ |
| $B$ | 连杆 2（输出曲柄）端点，满足 $\lvert O_2 B \rvert = r_2$ |
| $D$ | 连杆 $AD$ 与 $BD$ 的铰接点，满足 $\lvert AD \rvert = L_1,\; \lvert BD \rvert = L_2$ |
| $F$ | 输出描迹点（三元杆 $\triangle ADF$ 顶点，装麂皮盘） |
| $P$ | 点 $D$ 在底边 $AB$ 所在直线上的垂足 |
| $a$ | 两齿轮中心距的一半，满足 $\lvert O_1 O_2 \rvert = 2a$ |
| $e$ | 线段 $AB$ 的长度 $\lvert AB \rvert$ |
| $\ell$ | 线段 $AP$ 的有向长度 |
| $h$ | 连杆 $AD$ 与 $BD$ 构成的 $\triangle ABD$ 底边 $AB$ 的高 $\lvert PD \rvert$ |
| $u, v$ | 点 $F$ 沿向量 $\overrightarrow{AD}$ 及其法向 $(\overrightarrow{AD})^\perp$ 的比例坐标 |

![R50 齿轮五杆建系与向量分解示意](./images/02_fivebar_kinematics_frame.png)

---

## 4. 通过向量分解求输出点 $\overrightarrow{OF}$

因为三元杆 $\triangle ADF$ 是一块刚体，只要边 $AD$ 的两个端点位置确定，描迹点 $F$ 的位置就完全锁定。我们以 $A$ 为起点、以向量 $\overrightarrow{AD} = \overrightarrow{OD} - \overrightarrow{OA}$ 为局部主轴，引入逆时针旋转 $90^\circ$ 的垂直算子 $(x, y)^\perp = (-y, x)$ ，用两个无量纲局部坐标 $(u, v)$ 表示 $F$ ：

$$
\overrightarrow{OF}_{\text{raw}} = \overrightarrow{OA} + u\,\overrightarrow{AD} + v\,(\overrightarrow{AD})^\perp
$$

> 注：由于 $\overrightarrow{AD} = -\overrightarrow{DA}$ ，若以 $\overrightarrow{OD}$ 为起点等价写作 $\overrightarrow{OF}_{\text{raw}} = \overrightarrow{OD} + (u - 1)\overrightarrow{AD} + v(\overrightarrow{AD})^\perp = \overrightarrow{OD} + (1 - u)\overrightarrow{DA} - v(\overrightarrow{DA})^\perp$ ；从 $\overrightarrow{OA}$ 出发直接写 $\overrightarrow{OA} + u\,\overrightarrow{AD} + v\,(\overrightarrow{AD})^\perp$ 最不容易弄错正负号。

- **沿杆分量** $u\,\overrightarrow{AD}$ ：从 $A$ 出发沿着 $A \to D$ 方向走 $u$ 倍杆长（R50 中 $u \approx +0.781$ ，靠近 $D$ 端）；
- **垂杆分量** $v\,(\overrightarrow{AD})^\perp$ ：再垂直于 $\overrightarrow{AD}$ 向左转 $90^\circ$ 走 $v$ 倍杆长（R50 中 $v \approx -0.423$ ，负号表示向右拐）。

---

## 5. 用 11 个参数把 $\overrightarrow{OA}$ 、 $\overrightarrow{AD}$ 、 $(\overrightarrow{AD})^\perp$ 与世界坐标完整写出

### 第 ① 步：写出两曲柄端点 $\overrightarrow{OA}$ 与 $\overrightarrow{OB}$（用到 $a, r_2, \varphi_0$ ）

$$
\overrightarrow{OA}(\theta) = \begin{pmatrix} -a + \cos\theta \\ \sin\theta \end{pmatrix}, \qquad
\overrightarrow{OB}(\theta) = \begin{pmatrix} a + r_2 \cos(2\theta + \varphi_0) \\ r_2 \sin(2\theta + \varphi_0) \end{pmatrix}
$$

### 第 ② 步：两圆求交点算出 $\overrightarrow{OD}$ 与 $\overrightarrow{AD}$ 、 $(\overrightarrow{AD})^\perp$（用到 $L_1, L_2$ ）

点 $D$ 同时满足 $\lvert AD \rvert = L_1$ 和 $\lvert BD \rvert = L_2$ 。记弦向量 $\mathbf{e} = \overrightarrow{OB} - \overrightarrow{OA} = (e_x, e_y)$ ，弦长 $e = \sqrt{e_x^2 + e_y^2}$ 。在 $\triangle ABD$ 中由勾股定理（等价于余弦定理）求出垂足投影 $\ell$ 与垂高 $h$ ：

$$
\ell = \frac{L_1^2 - L_2^2 + e^2}{2e}, \qquad h = \sqrt{L_1^2 - \ell^2}
$$

于是直接得到从 $A$ 指向 $D$ 的向量 $\overrightarrow{AD}$ 及其逆时针 $90^\circ$ 垂直向量 $(\overrightarrow{AD})^\perp$ （选取 $+h$ 装配分支）：

$$
\overrightarrow{AD}(\theta) = \frac{\ell}{e}\begin{pmatrix} e_x \\ e_y \end{pmatrix} + \frac{h}{e}\begin{pmatrix} -e_y \\ e_x \end{pmatrix} = \begin{pmatrix} AD_x \\ AD_y \end{pmatrix}, \qquad
(\overrightarrow{AD})^\perp = \begin{pmatrix} -AD_y \\ AD_x \end{pmatrix}
$$

### 第 ③ 步：代入 $u, v$ 得到 `raw` 坐标下的 $\overrightarrow{OF}_{\text{raw}}$ （前 7 个纯形状参数全部到齐）

$$
\overrightarrow{OF}_{\text{raw}}(\theta) = \begin{pmatrix} A_x + u \cdot AD_x - v \cdot AD_y \\ A_y + u \cdot AD_y + v \cdot AD_x \end{pmatrix}
$$

### 第 ④ 步：相似变换映射到世界坐标 $F_{\text{world}}$ （补齐后 4 个参数 $s, \alpha, t_x, t_y$ ）

`raw` 坐标系里画出来的 8 字位置歪斜、尺寸也不等于目标半宽 $A$ （R50 为 $30\text{ mm}$ ，R50-Lite 缩半为 $15\text{ mm}$ ）。用**相似变换**（旋转 $\alpha$ + 等比缩放 $S = A \cdot s$ + 平移 $T = A(t_x, t_y)$ ）把整台机构连同 8 字一起搬正到固定电极轴 $(0, 0)$ ：

$$
F_{\text{world}}(\theta) = A \begin{pmatrix} t_x \\ t_y \end{pmatrix} + (A \cdot s) \begin{pmatrix} \cos\alpha & -\sin\alpha \\ \sin\alpha & \cos\alpha \end{pmatrix} \overrightarrow{OF}_{\text{raw}}(\theta)
$$

> 注：由于旋转平移同时作用在 $O_1, O_2$ 上，这就是实物底板上 36T 与 18T 两个齿轮呈倾斜排布（倾角 $\alpha = 144.56^\circ$ ）而不是水平并排的数学原因。

| 分组 | 参数符号 | 个数 | 职责说明 |
| :--- | :--- | :---: | :--- |
| 机构骨架与相位 | `a, r2, L1, L2, u, v, phi0` | 7 | 唯一决定 8 字的**纯几何形状**与传动角好坏（已归一化 $r_1 = 1$ ） |
| 相似变换对齐 | `s, alpha, tx, ty` | 4 | 把画出的 8 字等比缩放、旋转掰水平、平移对齐原点 $(0, 0)$ |
| 内部扫描角 | `theta ∈ [0, 2π)` | — | 不在 11 维优化变量中；每次评估在内部遍历一圈生成点集 $\mathcal{P}(\mathbf{x})$ |

---

## 6. 误差评估：Symmetric Chamfer RMS（双向对称点云均方根误差）

连杆按输入角 $\theta$ 走线和目标 Booth 按参数 $\psi$ 走线的**速度分布不同**，不能直接拿相同下标的点相减；而且只算单向误差会导致优化器把机构缩成原点附近一个微小圆圈来“作弊”（每点离目标都很近，但根本没画完 8 字）。

因此采用**双向对称 Chamfer RMS** 同时约束“不画歪”和“要画全”：

$$
\text{RMS}_{\text{Chamfer}}(\mathbf{x}) = \sqrt{ \frac{1}{2} \left( \frac{1}{\lvert \mathcal{P} \rvert} \sum_{p \in \mathcal{P}} \min_{q \in \mathcal{Q}} \|p - q\|^2 + \frac{1}{\lvert \mathcal{Q} \rvert} \sum_{q \in \mathcal{Q}} \min_{p \in \mathcal{P}} \|q - p\|^2 \right) }
$$

- **前向项** $\mathcal{P} \to \mathcal{Q}$ ：机械轨迹上每个点离目标 Booth 最近的距离平方均值——确保轨迹不跑出目标线外；
- **反向项** $\mathcal{Q} \to \mathcal{P}$ ：目标 Booth 上每个点离机械轨迹最近的距离平方均值——确保目标 8 字的每一段都被机械曲线完整覆盖；
- **寻优器**：由于目标函数非凸且嵌套开方与最近邻查找，直接采用无导数的 **Nelder–Mead（单纯形法）** 多初值搜索最优 11 维向量 $\mathbf{x}$ 。

---

## 7. 高精度解的不可行性与 R50 稳健取舍

> [!WARNING]
> **只最小化 RMS 会踩大坑：**
> 早期高精度解（09 版）在纸面上极其漂亮——缩放到 R50-Lite（半宽 $A = 15\text{ mm}$ ）后 RMS 仅 **0.04 mm**，但在 $\theta \approx 0^\circ$ 附近，浮动三角形 $\triangle ABD$ 被压扁到了 **0.050°**（两杆几乎折叠/拉直成一条直线，推力全变成轴向死顶，实物必卡死！）。

为此，我们在目标函数中加入了**全周最小有效传动角罚函数**：在每个角度用余弦定理算出 $\triangle ABD$ 的三个内角 $\angle A, \angle B, \angle D$ ，定义有效内角 $`\text{eff}_i = \min(\angle_i, 180^\circ - \angle_i)`$ （理论极限为等边三角形的 **60°**），并惩罚所有低于目标下界 $`\mu_{\text{target}} = 50^\circ`$ 的点：

$$
\mathcal{L}(\mathbf{x}) = \text{RMS}_{\text{Chamfer}}(\mathbf{x}) + w \cdot \operatorname{mean}_{\theta,\; i \in \{A,B,D\}} \Big( \max\big(0,\; \mu_{\text{target}} - \text{eff}_i(\theta)\big)^2 \Big)
$$

![09 旧高精度死点解与 R50 稳健解对比](./images/03_old09_vs_r50_tradeoff.png)

| 对比项（均按 R50-Lite 半宽 $A = 15\text{ mm}$ ） | 09 旧高精度解 | R50 稳健选用解 | 工程取舍解读 |
| :--- | :---: | :---: | :--- |
| 最小有效传动角 $\mu_{\min}$ （上限 60°） | **0.050°** | **49.994°** | 全周三内角稳在 50°~80°，彻底消灭死点 |
| 对称 Chamfer RMS 误差 | $\approx 0.042\text{ mm}$ | $0.645\text{ mm}$ | 主动让步约 0.6 mm 精度，仍为光滑对称 8 字 |
| 半机架距 $a$ / 杆长 $L_1, L_2$ （raw） | 0.288 / 1.34 | 3.080 / 5.54 | 拉大机架与连杆相对曲柄比例，是高传动角的几何根源 |
| 输出点位置 $u$ / 相位差 $\varphi_0$ | −0.021 / −0.03° | +0.781 / 153.63° | 在新骨架上重新组合，保持 Booth 8 字形态 |
| 实物可运行性 | 不可运转 | **丝滑运行 ✓** | 已通过 v38/v39 3D 打印整机实装验证 |

> [!TIP]
> **结论：** 对于玻碳电极抛光而言，**丝滑不卡死、全周力传递均匀**远比“亚毫米级严格贴合 Booth 方程”重要得多。R50 用 0.64 mm 的微小轮廓让步换来了接近理论极限的 50° 传动角，是当前桌面 3D 打印样机的最优平衡点。

---

*可交互滑块演示版：[在线交互版（需开启 GitHub Pages）](https://fanxingstellaris.github.io/A-small-device-of-polishing-electrode/%E8%BD%A8%E8%BF%B9%E6%96%B9%E7%A8%8B%E8%A7%84%E5%88%92/README.html) ｜ 本地离线文件 [README.html](./README.html)*
