# 四足机器人运动学分析

## 机器人运动学基础
### 点的齐次坐标
#### 定义
齐次坐标与三维坐标略有不同，多一个比例系数$w$

一般表示为$\boldsymbol{p}=a\boldsymbol{i}+b\boldsymbol{j}+c\boldsymbol{k}$

其中，$\boldsymbol{i},\boldsymbol{j},\boldsymbol{k}$为$x,y,z$轴上的单位矢量，$a=\frac{x}{w},b=\frac{y}{w},c=\frac{z}{w}$，其中，$w$为比例系数，一般取1。

若某点在三位坐标系下坐标的向量表示形式为$\boldsymbol{p}=\begin{bmatrix} x\\y\\z \end{bmatrix}$

则该点的齐次坐标表示形式为$\boldsymbol{p}=\begin{bmatrix} x\\y\\z\\w \end{bmatrix}$

#### 常见举例
几个常用的特殊的齐次坐标如下。

+ (1)$[0,0,0,1]^T$,坐标原点的齐次坐标。
+ (2)$[1,0,0,0]^T$,指向无穷远处的x轴。
+ (3)$[0,1,0,0]^T$,指向无穷远处的y轴。
+ (4)$[0,0,1,0]^T$,指向无穷远处的z轴。

#### 点乘
在齐次坐标变换中，有两个常用的的概念：点乘和叉乘。向量的点乘（又称内积、数量积）操作，就是对两个向量对应位一一相乘之后求和的操作，其结果是一个标量。例如，设有两个向$\boldsymbol{a} = [a_x, a_y, a_z]^T, \boldsymbol{b} = [b_x, b_y, b_z]^T$，则两个向量的点乘公式为

$\boldsymbol{a} \cdot \boldsymbol{b} = a_x b_x + a_y b_y + a_z b_z$

#### 叉乘
两个向量叉乘（又称为向量积、外积、叉积）的结果仍然仍然是一个向量，且结果与这两个向量组成的坐标平面垂直。上述向量$\mathbf{a}$和$\mathbf{b}$的叉乘公式为

$$
\boldsymbol{a} \times \boldsymbol{b} = \begin{vmatrix}
i & j & k \\
a_x & a_y & a_z \\
b_x & b_y & b_z
\end{vmatrix} = (a_y b_z - a_z b_y)i + (a_z b_x - a_x b_z)j + (a_x b_y - a_y b_x)k
$$

### 平面的齐次坐标
平面齐次坐标由行矩阵$\boldsymbol{p}=[a,b,c,d]$来表示，当$\boldsymbol{v}=\begin{bmatrix}x,y,z,w\end{bmatrix}^T$处于平面$II$内时，矩阵乘积$\boldsymbol{p} \cdot \boldsymbol{v}=0$，或记为

$$
\boldsymbol{p} \cdot \boldsymbol{v} = \begin{bmatrix}a,b,c,d\end{bmatrix} \begin{bmatrix}x\\y\\z\\w\end{bmatrix} = ax+by+cz+dw = 0
$$

如果定义一个常数$m=\sqrt{a^2+b^2+c^2}$，则有

$\frac{x}{wm}a+\frac{y}{wm}b+\frac{z}{wm}c=-\frac{d}{m} = \left( \frac{x}{w}i+\frac{y}{w}j+\frac{z}{w}k \right) \cdot \left( ai+bj+ck \right)$

可以把$(ai+bj+ck)$矢量解释为某个平面的外法线，此平面沿着法线方向与坐标原点的距离为$-\frac{d}{m}$。因此一个平行于$x,y$轴，且在$z$轴上的坐标为单位距离的平面$II$可以表示为 $\boldsymbol{p}=[0,0,1,-1]$或$\boldsymbol{p}=[0,0,2,-2]$。

从而有

$$
\boldsymbol{pv} = \begin{cases}
>0, & \boldsymbol{v}\text{点在平面上方} \\
=0, & \boldsymbol{v}\text{点在平面上} \\
<0, & \boldsymbol{v}\text{点在平面下方}
\end{cases}
$$

### 旋转矩阵

![图 1](https://cdn.nlark.com/yuque/0/2024/png/39231470/1730461768936-336660b8-8b8f-49d6-b8c2-ca980becb594.png)

设图 2.1 所示的固定坐标系一直角坐标系为$\{O\}$，动坐标系为$\{O'\}$，初始时刻，两个坐标系重合，设动坐标系$\{O'\}$中有一点$\boldsymbol{p}$，该点用$\boldsymbol{p}_{uvw} = p_u i_v + p_v j_w + p_w k_w$表示，其中$i_u, j_v, k_w$为坐标系 $\{O'\}$的单位矢量，则$\boldsymbol{p}$点在$\{O\}$中可表示为$\boldsymbol{p}_{xyz} = p_x i_x + p_y j_y + p_z k_z$，其中$i_x, j_y, k_z$为坐标系$\{O\}$的单位矢量，则$\boldsymbol{p}_{uvw}$和$\boldsymbol{p}_{xyz}$相等。 当动坐标系 $\{O'\}$绕原点旋转时，点$\boldsymbol{p}$在$\{O'\}$ 中仍然保持不变，由于$\{O'\}$旋转，则点$P$在固定绕坐标系$\{O'\}$中的位置可以表示为

$$
\begin{aligned}
p_x &= \boldsymbol{p}_{uvw} \boldsymbol{i}_x = \boldsymbol{i}_x (p_u \boldsymbol{i}_u + p_v \boldsymbol{j}_v + p_w \boldsymbol{k}_w) \\
p_y &= \boldsymbol{p}_{uvw} \boldsymbol{j}_y = \boldsymbol{j}_y (p_u \boldsymbol{i}_u + p_v \boldsymbol{j}_v + p_w \boldsymbol{k}_w) \\
 p_z &= \boldsymbol{p}_{uvw} \boldsymbol{k}_z = \boldsymbol{k}_z (p_u \boldsymbol{i}_u + p_v \boldsymbol{j}_v + p_w \boldsymbol{k}_w) \end{aligned}
$$

用矩阵表示为

$$
\begin{bmatrix} p_x \\ p_y \\ p_z \end{bmatrix} = \begin{bmatrix} \boldsymbol{i}_x \boldsymbol{i}_u & \boldsymbol{i}_x \boldsymbol{j}_v & \boldsymbol{i}_x \boldsymbol{k}_w \\ \boldsymbol{j}_y \boldsymbol{i}_u & \boldsymbol{j}_y \boldsymbol{j}_v & \boldsymbol{j}_y \boldsymbol{k}_w \\ \boldsymbol{k}_z \boldsymbol{i}_u & \boldsymbol{k}_z \boldsymbol{j}_v & \boldsymbol{k}_z \boldsymbol{k}_w \end{bmatrix} \begin{bmatrix} p_u \\ p_v \\ p_w \end{bmatrix}
$$

式(2.9)中，$R$为旋转矩阵，此时$\boldsymbol{p}_{xyz} = R \boldsymbol{p}_{uvw}$，$\boldsymbol{p}_{uvw} = R^{-1} \boldsymbol{p}_{xyz}$。 旋转矩阵为正交矩阵，满足正交矩阵的性质，因此，有$R^{-1} = R^T / det(R)$成立，其中，$R^*$为$R$的伴随矩阵，$det(R)$为$R$的行列式。 旋转矩阵坐标系定义示意图如图 2.2 所示。

![图 2](https://cdn.nlark.com/yuque/0/2024/png/39231470/1730461799397-351f555d-aa49-47f7-9aac-5389f33a1e9d.png)

### 旋转齐次变换

![图 3](https://cdn.nlark.com/yuque/0/2024/png/39231470/1730463510615-9eb037e2-250e-468b-ac33-876dd5c577a8.png)

如图所示，动坐标系为$\{O'\}$绕$x$轴转动$\alpha$角，所得旋转矩阵

$$
R(x, \alpha) =
\begin{bmatrix}
i_x i_u & i_x j_v & i_x k_w \\
j_y i_u & j_y j_v & j_y k_w \\
k_z i_u & k_z j_v & k_z k_w
\end{bmatrix}
\overset{i_x = i_u}{\Longleftrightarrow}
\begin{bmatrix}
1 & 0 & 0 \\
0 & \cos\alpha & -\sin\alpha \\
0 & \sin\alpha & \cos\alpha
\end{bmatrix}
$$

同理，可以求得动坐标系$\{O'\}$绕$y$轴转动 $\beta$角的旋转矩阵为

$$
R(y, \beta) =
\begin{bmatrix}
\cos\beta & 0 & \sin\beta \\
0 & 1 & 0 \\
-\sin\beta & 0 & \cos\beta
\end{bmatrix}
$$

坐标系$\{O'\}$绕$z$轴转动 $\gamma$角的旋转矩阵为

$$
R(z, \gamma) =
\begin{bmatrix}
\cos\gamma & -\sin\gamma & 0 \\
\sin\gamma & \cos\gamma & 0 \\
0 & 0 & 1
\end{bmatrix}
$$

### 平移齐次变换
坐标系在空间中平移时，其姿态保持不变。设坐标系空间中某点用向量$\left( ai + bj + ck \right)$表示，则该点用平移齐次变换表示为

$$
\text{Trans}(a,b,c) =
\begin{bmatrix}
1 & 0 & 0 & a \\
0 & 1 & 0 & b \\
0 & 0 & 1 & c \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

在**齐次变换**中，**旋转变换之间不可以交换次序，平移变换之间可以交换次序，平移和旋转变换之间不可以交换次序**。

从数学的角度看，齐次变换矩阵 $_B^A T$可以看成一个点的运动算子，描述坐标系$\{B\}$相对于坐标系$\{A\}$的位置和方位，可以看成同一点在不同坐标系$\{B\}\$和$\{A\}$中的变换。

### 齐次变换矩阵
机器人在运动过程中，一般既要进行旋转变换，又要进行平移变换，即所谓的复合变换，用齐次变换矩阵表示如下：

![图 4](https://cdn.nlark.com/yuque/0/2024/png/39231470/1730464836659-7f3a94b7-6650-4ee5-862b-50e29c552b84.png)

其中，$\boldsymbol{R}_{3\times3} = \begin{bmatrix} \mu_x & \theta_x & w_x \\ \mu_y & \theta_y & w_y \\ \mu_z & \theta_z & w_z \end{bmatrix}$为姿态矩阵，表示动坐标系在固定坐标系中的姿态，即表示各坐标轴单位矢量在各轴上的投影；$\boldsymbol{P}_{3\times1} = [P_x, P_y, P_z]^T$为位置矢量，代表动坐标系坐标原点在固定坐标系中的位置$\boldsymbol{f}_{1\times3} = [0, 0, 0]$为透视矩阵，在视觉中进行图像计算，一般置为0；$w_{1\times1} = [1]$为比例系数。如果需要求解 $\{O\}\$在$\{O'\}\$中的位置和姿态，此时的齐次变换矩阵为$\boldsymbol{T}^{-1}$。

动坐标系在固定坐标系中的齐次变换有**两种情况**：一种是**动坐标系绕某个固定坐标轴**做齐次变换，称为**绝对变换**；另一种是**动坐标系绕自身坐标轴**做齐次变换，称为**相对变换**。从而有下面的两个定义。

**绝对变换**：如果所有的变换都是**相对于固定坐标系**中各坐标轴的旋转或平移，则依次**左乘**，称为绝对变换。

**相对变换**：如果动坐标系相**对于自身坐标系**的当前坐标轴旋转或平移，则依次**右乘**，称为相对变换。

## 齐次变换矩阵性质
在研究机器人运动学的过程中，齐次变换矩阵的一般形式为

$$
\boldsymbol{T} = \begin{bmatrix}
\boldsymbol{R}_{3 \times 3} & \boldsymbol{P}_{3 \times 1} \\
0 & 1
\end{bmatrix}
$$

其中，纯旋转的齐次变换矩阵中，$P_{3 \times 1} = [0, 0, 0]^T$，因此，绕$x,y,z$轴旋转$\theta$角的基本齐次变换矩阵为

$$
\begin{aligned}
\boldsymbol{R}(x,\theta) &= \begin{bmatrix}
1 & 0 & 0 & 0 \\
0 & \cos\theta & -\sin\theta & 0 \\
0 & \sin\theta & \cos\theta & 0 \\
0 & 0 & 0 & 1
\end{bmatrix} \\
\boldsymbol{R}(y,\theta) &= \begin{bmatrix}
\cos\theta & 0 & \sin\theta & 0 \\
0 & 1 & 0 & 0 \\
-\sin\theta & 0 & \cos\theta & 0 \\
0 & 0 & 0 & 1
\end{bmatrix} \\
\boldsymbol{R}(z,\theta) &= \begin{bmatrix}
\cos\theta & -\sin\theta & 0 & 0 \\
\sin\theta & \cos\theta & 0 & 0 \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
\end{aligned}
$$

纯平移的齐次变换矩阵中，$\boldsymbol{R}_{3 \times 3} = \boldsymbol{I}_{3 \times 3}$（单位阵）。因此，沿$x,y,z$轴移动$P_x, P_y, P_z$单位的基本平移变换矩阵为

$$
\begin{aligned}
Trans(x,P_x) &= \begin{bmatrix}
1 & 0 & 0 & P_x \\
0 & 1 & 0 & 0 \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix} \\
Trans(y,P_y) &= \begin{bmatrix}
1 & 0 & 0 & 0 \\
0 & 1 & 0 & P_y \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix} \\
Trans(z,P_z) &= \begin{bmatrix}
1 & 0 & 0 & 0 \\
0 & 1 & 0 & 0 \\
0 & 0 & 1 & P_z \\
0 & 0 & 0 & 1
\end{bmatrix}
\end{aligned}
$$

4×4 的齐次变换矩阵具有不同的物理解释，可以进行坐标系的描述，实现坐标映射，构造不同的运动算子。坐标系$\{B\}$相对于参考系$\{A\}\$的位姿描述可以表示为

$$
{}^{A}_{B}\boldsymbol{T} = \begin{bmatrix}
{}^{A}_{B}\boldsymbol{R} & {}^{A}_{B}\boldsymbol{P} \\
0 & 1
\end{bmatrix}
$$

其中，${}^{A}_{B}\boldsymbol{R}$的各列分别描述坐标系$\{B\}$的 3 个坐标轴的方向；${}^{A}_{B}\boldsymbol{P}$描述$\{B\}$的坐标原点的位置；${}^{A}_{B}\boldsymbol{T}$的前 3 列表示$\{B\}$相对于$\{A\}$的 3 个坐标轴的方向，最后 1 列表示$\{B\}$的坐标原点。

### 齐次变换矩阵相乘
在坐标系的变换中，一个坐标系变换至另一个坐标系的齐次变换矩阵等于中间坐标系各齐次变换矩阵的连乘积。给定坐标系$\{A\}$，$\{B\}$，$\{C\}$，已知$\{B\}$相对于$\{A\}$的描述为${}^{A}_{B}\boldsymbol{T}$，$\{C\}$相对于$\{B\}$的描述为${}^{B}_{C}\boldsymbol{T}$。

变换矩阵${}^{B}_{C}\boldsymbol{T}$将${}^{C}\boldsymbol{p}$映射为${}^{B}\boldsymbol{p}$，表示为

${}^{B}\boldsymbol{p} = {}^{B}_{C}\boldsymbol{T} {}^{C}\boldsymbol{p}$

变换矩阵${}^{A}_{B}\boldsymbol{T}$将${}^{B}\boldsymbol{p}$映射为${}^{A}\boldsymbol{p}$，表示为

${}^{A}\boldsymbol{p} = {}^{A}_{B}\boldsymbol{T} {}^{B}\boldsymbol{p}$

合并式$\left(14\right)$和式$\left(15\right)$，可得

${}^{A}\boldsymbol{p} = {}^{A}_{B}\boldsymbol{T} {}^{B}_{C}\boldsymbol{T} {}^{C}\boldsymbol{p}$

从而，可得复合矩阵

${}^{A}_{C}\boldsymbol{T} = {}^{A}_{B}\boldsymbol{T} {}^{B}_{C}\boldsymbol{T}$

${}^{A}_{C}\boldsymbol{T}$将${}^{C}\boldsymbol{p}$映射为${}^{A}\boldsymbol{p}$，推广到更一般的情况，有${}^{A}_{F}\boldsymbol{T} = {}^{A}_{B}\boldsymbol{T} {}^{B}_{C}\boldsymbol{T} {}^{C}_{D}\boldsymbol{T} {}^{D}_{E}\boldsymbol{T} {}^{E}_{F}\boldsymbol{T}$。

### ⭐齐次变换矩阵的相对性
在刚体的方位描述中，除用旋转矩阵$\boldsymbol{R}$外，还可以用航海和天文学中常用的$RPY$角和欧拉角，本节利用上述两种方法描述刚体的方位变换并比较变换的相对性。$RPY$角用于相对于**固定坐标系**的变换；欧拉角用于相对于**运动坐标系**的变换。

![图 5](https://cdn.nlark.com/yuque/0/2024/png/39231470/1730538149904-1d91b51b-4ba8-44ae-a1a0-2b439eadfd11.png)

如图2.6所示，将船的行驶方向取为轴正方向，**绕该轴的旋转角**$\alpha$**称为旋转角；绕y轴的旋转角**$\beta$**称为俯仰角；绕x轴的旋转角**$\gamma$**称为偏转角**。设描述坐标系为$\{B\}$,$\{B\}$初始方位和参考坐标系$\{A\}$重合，依次将$\{B\}$绕x轴旋转$\gamma$角，绕y轴旋转$\beta$角，再绕轴旋转$\alpha$角，因此又称为绕固定轴$x—y—z$旋转的$RPY$角方法。

上述三次旋转都是绕固定坐标系$\{A\}$依次进行的坐标系转换，各齐次变换矩阵按“从右向左”依次相乘的原则（左乘）进行运算，相应的旋转矩阵为

$$
\begin{aligned}
{}^{A}_B\boldsymbol{R}_{xyz} &= (\gamma,\beta,\alpha) = \boldsymbol{R}(z_A,\alpha)\boldsymbol{R}(y_A,\beta)\boldsymbol{R}(x_A,\gamma) \\
&=
\begin{bmatrix}
cos\alpha cos\beta & cos\alpha sin\beta sin\gamma - sin\alpha cos\gamma & cos\alpha sin\beta cos\gamma + sin\alpha sin\gamma \\
sin\alpha cos\beta & sin\alpha sin\beta sin\gamma + cos\alpha cos\gamma & sin\alpha sin\beta cos\gamma - cos\alpha sin\gamma \\
-sin\beta & cos\beta sin\gamma & cos\beta cos\gamma
\end{bmatrix}
\end{aligned}
$$

在欧拉角方法中，坐标系的描述都是相对于运动坐标系的某轴进行旋转的，相应的3次转动都成为欧拉角，上述绕固定轴$x—y—z$旋转的$RPY$角方法可以看成绕$z,y,x$轴的变换。绕动坐标系轴依次进行齐次变换，按“从左向右”依次相乘的原则（右乘），相应的旋转矩阵为

${}^{A}_B\boldsymbol{R}_{xyz} = (\alpha,\beta,\gamma) = \boldsymbol{R}(z,\alpha)\boldsymbol{R}(y,\beta)\boldsymbol{R}(x,\gamma)$

上述结果和式$\left(17\right)$相同。因为描述坐标系绕固定轴旋转的顺序如果与运动轴旋转的次序相反，旋转角度对应相等，那么根据旋转变换的相对性，所得到的变换矩阵是相同的。

### 齐次变换矩阵的可逆性
齐次坐标变换过程是可逆的。若有${}^{A}_{B}\boldsymbol{T}$，则有逆变换${}^{B}_{A}\boldsymbol{T} = {}^{A}_{B}\boldsymbol{T}^{-1}$。从而有

$$
\begin{aligned}
\boldsymbol{I}_{4\times4} &= {^B_A \boldsymbol{T}} {^A_B \boldsymbol{T}} =
\begin{bmatrix}
{^B_A \boldsymbol{R}} & {^B \boldsymbol{P}}_{A_o} \\
0       & 1
\end{bmatrix}
\begin{bmatrix}
{^A_B \boldsymbol{R}} & {^A \boldsymbol{P}}_{B_o} \\
0       & 1
\end{bmatrix} \\
&=
\begin{bmatrix}
{^B_A \boldsymbol{R}} {^A_B \boldsymbol{R}} & {^B_A \boldsymbol{R}} {^A \boldsymbol{P}}_{B_o} + {^B \boldsymbol{P}}_{A_o} \\
0               & 1
\end{bmatrix} =
\begin{bmatrix}
\boldsymbol{I}_{3\times3} & 0 \\
0             & 1
\end{bmatrix}
\end{aligned}
$$

利用对应元素相等可以得到

$$
\begin{cases}
{^B_A \boldsymbol{R}} {^A_B \boldsymbol{R}} = I_{3 \times 3} \\
{^B_A \boldsymbol{R}} {^A \boldsymbol{P}}_{B_o} + {^B \boldsymbol{P}}_{A_o} = 0 \
\end{cases}
$$

又由旋转矩阵的正交性，可得矩阵的转置与矩阵的逆相等，上式可进一步表示为

$$
\begin{cases}
{^B_A \boldsymbol{R}} = {^A_B \boldsymbol{R}^T} = {^A_B \boldsymbol{R}^{-1}} \\
{^B \boldsymbol{P}}_{A_o} = -{^A_B \boldsymbol{R}^T} {^A \boldsymbol{P}}_{B_o} = -{^B_A \boldsymbol{R}} {^A \boldsymbol{P}}_{B_o} \
\end{cases}
$$

从而可得

$$
\begin{aligned}
{^B_A \boldsymbol{T}}= {^A_B \boldsymbol{T}^{-1}}
&= \begin{bmatrix}
{^A_B \boldsymbol{R}}^T & -{^A_B \boldsymbol{R}}^T {^A \boldsymbol{P}}_{B_o} \\
0          & 1
\end{bmatrix}
=
\begin{bmatrix}
{^B_A \boldsymbol{R}} & {^B \boldsymbol{P}}_{A_o} \\
0          & 1
\end{bmatrix}
\end{aligned}
$$

### 齐次变换矩阵的封闭性
建立一个连杆模型

![图 6](https://cdn.nlark.com/yuque/0/2024/png/39231470/1730550547671-1bdb8a9d-978e-4117-8c0f-99d667bd0a51.png)

在上图中，工具坐标系$\{T\}$相对于极坐标系$\{B\}$有两种表示方式。

一种是

${}^{B}_{T}\boldsymbol{T} = {}^{B}_{W}\boldsymbol{T} {}^{W}_{T}\boldsymbol{T}$

另一种是

${}^{B}_{T}\boldsymbol{T} = {}^{B}_{S}\boldsymbol{T} {}^{S}_{G}\boldsymbol{T} {}^{G}_{T}\boldsymbol{T}$

由上面两式相等可得变换方程：

${}^{B}_{W}\boldsymbol{T} {}^{W}_{T}\boldsymbol{T} = {}^{B}_{S}\boldsymbol{T} {}^{S}_{G}\boldsymbol{T} {}^{G}_{T}\boldsymbol{T}$

根据齐次变换矩阵的封闭性，上式中的**任一变换矩阵都可以用其他的变换矩阵进行表示**，例如

${}^{B}_{W}\boldsymbol{T} = {}^{B}_{S}\boldsymbol{T} {}^{S}_{G}\boldsymbol{T} {}^{G}_{T}\boldsymbol{T} {}^{W}_{T}\boldsymbol{T}^{-1}$

## 机器人连杆参数与连杆坐标系
机器人由运动副和杆件连接而成，这些杆件称为连杆，连接相邻两个连杆的运动副称为关节，多自由度关节可以看成由多个单自由度关节与长度为0的连杆构成。

前面几部分直接放图

### 关节和连杆

![图 7](https://cdn.nlark.com/yuque/0/2024/png/39231470/1730552610400-640670dd-5c99-487c-a914-79604dc4f963.png)

![图 8](https://cdn.nlark.com/yuque/0/2024/png/39231470/1730552624593-83056794-81c0-43f8-a065-96e412b92a0c.png)

### 连杆坐标系定义

![图 9](https://cdn.nlark.com/yuque/0/2024/png/39231470/1730553009245-f32ee3b4-57c4-44dc-9999-24ebcddcf900.png)

### 基于D-H方法的连杆坐标系和变换矩阵
连杆坐标系有多种建立方法，**标准（经典）D-H方法**是将连杆的坐标系固定在该连杆的输出端(下一关节)，也即坐标系$i-1$与关节i对齐；**改进D-H(modifieddenavit-hartenberg,MD-H)方法**是将连杆的坐标系固定在该连杆的输入端（同一关节），也即坐标系$i-1$与关节$i-1$对齐，因此它们对应的变换矩阵不同。下面分别给出这两种不同的坐标系建立方法，并给出对应的坐标变换矩阵。

#### 基于D-H方法的连杆变换矩阵
在D-H方法中,其连杆参数的定义如图 2.12 所示

![图 10](https://cdn.nlark.com/yuque/0/2024/png/39231470/1730554248924-fca5647c-790c-43b2-a425-3314415074d5.png)

通过利用 D-H 方法建立的连杆坐标系，可以得到相邻连杆之间的连杆变换矩阵。在坐标系变换中，连杆$i-1$的坐标系经过两次旋转和两次平移可以变换到连杆 $i$的坐标系。这 4 次变换分别如下：

第 1 次：以$z_{i-1}$轴为转轴，旋转$\theta_{i}$角度，使新的$x_{i-1}$轴$\left(x'_{i-1}\right)$与$x_{i}$轴同向。变换后的连杆$i-1$的坐标系如图 2.14(a) 所示。

第 2 次：沿$z_{i-1}$轴平移$d_{i}$，使新的$O_{i-1}\left(O'_{i-1}\right)$移动到关节轴线$i$与$i+1$的公垂线与关节$i$的交点。变换后的连杆$i-1$的坐标系如图 2.14(b) 所示。

第 3 次：沿$x'_{i-1}$轴$\left(x_{i}轴\right)$平移$a_{i}$，使新的$O_{i-1}\left(O'_{i-1}\right)$移动到$O_{i}$。变换后的连杆$i-1$的坐标系如图 2.14(c) 所示。

第 4 次：以$x_{i}$轴为转轴，旋转$\alpha_{i}$角度，使新的$z_{i-1}$、$\left(z'_{i-1}\right)$轴与$z_{i}$轴同向。变换后的连杆$i-1$的坐标系如图 2.14(d) 所示。

![图 11](https://cdn.nlark.com/yuque/0/2024/png/39231470/1730556232331-a1e3de94-5a14-4ae1-b686-d003c19e1164.png)

至此，坐标系$O_{i-1}$与坐标系$O_{i}$已经完全重合。这种关系可以用连杆$i-1$到连杆$i$的 4 次齐次变换来描述。这 4 次齐次变换构成的总变换矩阵如式（22）所示。

$$
\begin{aligned}
\mathbf{T}_i &= \text{Rot}(z, \theta_i) \text{Trans}(0, 0, d_i) \text{Trans}(a_i, 0, 0) \text{Rot}(x_i, \alpha_i)
\\
&= \begin{bmatrix}
\cos \theta_i & -\sin \theta_i & 0 & 0 \\
\sin \theta_i & \cos \theta_i & 0 & 0 \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
\begin{bmatrix}
1 & 0 & 0 & 0 \\
0 & 1 & 0 & 0 \\
0 & 0 & 1 & d_i \\
0 & 0 & 0 & 1
\end{bmatrix}
\begin{bmatrix}
1 & 0 & 0 & a_i \\
0 & 1 & 0 & 0 \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
\begin{bmatrix}
1 & 0 & 0 & 0 \\
0 & \cos \alpha_i & -\sin \alpha_i & 0 \\
0 & \sin \alpha_i & \cos \alpha_i & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
\\
&=
\begin{bmatrix}
\cos{\theta_i} & -\sin{\theta_i}\cos{\alpha_i} & \sin{\theta_i}\sin{\alpha_i} & a_i\cos{\theta_i} \\
\sin{\theta_i} & \cos{\theta_i}\cos{\alpha_i} & -\cos{\theta_i}\sin{\alpha_i} & a_i\sin{\theta_i} \\
0 & \sin{\alpha_i} & \cos{\alpha_i} & d_i \\
0 & 0 & 0 & 1
\end{bmatrix}
\end{aligned}
$$

#### 基于改进D-H方法（MD-H）的连杆变换矩阵

![图 12](https://cdn.nlark.com/yuque/0/2024/png/39231470/1730556299956-2e363eaa-647a-4816-8981-3c03e518dbba.png)

同样地，对于基于改进D-H方法建立的连杆坐标系（图 2.16），连杆$i-1$的坐标系经过两次旋转和两次平移可以变换到连杆$i$的坐标系。这4次变换分别如下。

![图 13](https://cdn.nlark.com/yuque/0/2024/png/39231470/1730556455708-14dbb753-8bf2-4ff2-bdf2-c223eb61c89c.png)

第 1 次：沿$x_{i-1}$轴平移$a_{i-1}$，将$O_{i-1}$移动到$O'_{i-1}$。变换后的连杆$i-1$的坐标系如图 2.17(a) 所示。

第 2 次：以$x_{i-1}$轴为转轴，旋转$\alpha_{i-1}$角度，使新的$z_{i-1}$轴$\left(z'_{i-1}\right)$与$z_{i}$轴同向。变换后的连杆$i-1$的坐标系如图 2.17(b) 所示。

第 3 次：沿$z_{i}$轴平移$d_{i}$，使新的$O'_{i-1}$移动到$O_{i}$。变换后的连杆$i-1$的坐标系如图 2.17(c) 所示。

第 4 次：以$z_{i}$轴为转轴，旋转$\theta_{i}$角度，使新的$x_{i-1}$轴$\left(x'_{i-1}\right)$与$x_{i}$轴同向。变换后的连杆$i-1$的坐标系如图 2.17(d) 所示。

![图 14](https://cdn.nlark.com/yuque/0/2024/png/39231470/1730557052765-0b2d9aff-76eb-4ed9-8799-65788f729ec8.png)

同样地，基于上述这4次齐次变换，可以得到由改进D-H方法构成的总变换矩阵如式（23）所示

$$
\begin{aligned}
\mathbf{T}_i &= \text{Trans}(a_{i-1}, 0, 0)\text{Rot}(x_{i-1}, \alpha_{i-1})\text{Trans}(0, 0, d_i)\text{Rot}(z_i, \theta_i) \\
&= \begin{bmatrix}
1 & 0 & 0 & a_{i-1} \\
0 & 1 & 0 & 0 \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
\begin{bmatrix}
1 & 0 & 0 & 0 \\
0 & \cos\alpha_{i-1} & -\sin\alpha_{i-1} & 0 \\
0 & \sin\alpha_{i-1} & \cos\alpha_{i-1} & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
\begin{bmatrix}
1 & 0 & 0 & 0 \\
0 & 1 & 0 & 0 \\
0 & 0 & 1 & d_i \\
0 & 0 & 0 & 1
\end{bmatrix}
\begin{bmatrix}
\cos\theta_i & -\sin\theta_i & 0 & 0 \\
\sin\theta_i & \cos\theta_i & 0 & 0 \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix} \\
&= \begin{bmatrix}
\cos\theta_i & -\sin\theta_i & 0 & a_{i-1} \\
\sin\theta_i\cos\alpha_{i-1} & \cos\theta_i\cos\alpha_{i-1} & -\sin\alpha_{i-1} & d_i\sin\alpha_{i-1} \\
\sin\theta_i\sin\alpha_{i-1} & \cos\theta_i\sin\alpha_{i-1} & \cos\alpha_{i-1} & d_i\cos\alpha_{i-1} \\
0 & 0 & 0 & 1
\end{bmatrix}
\end{aligned}
$$

#### 标准D-H方法和改进D-H方法的区别

![图 15](https://cdn.nlark.com/yuque/0/2024/png/39231470/1730557110022-d7e523da-0a86-4828-9d9a-a7cf13664d2c.png)

**一般使用改进D-H方法，即MD-H方法。**

## ⭐基于MD-H坐标系的四足机器人运动学建模
与参考资料所言的12自由度机器人不同，我们采用的机器人是8自由度，所以各个关节的z轴都是平行的。

![图 16](https://cdn.nlark.com/yuque/0/2024/jpeg/39231470/1730597192255-55133ed9-7165-419d-b89f-2668b717973e.jpeg)

### 右前腿分析
根据教程方法对我们所使用的机器人右前腿进行分析，下图为机器人RF结构图

![图 17](https://cdn.nlark.com/yuque/0/2024/jpeg/39231470/1730601668721-2997030c-2d98-4a88-9721-59cc6ec6daba.jpeg)

#### 正运动学分析
建立躯干固连坐标系$\left(x_b,y_b,z_b \right)$，其原点$O_b$为机体质心的初始位置，根据D-H方法的齐次变换矩阵公式：列出MD-H参数，其中w,h都是正值，右前腿b为正，右后腿b为负，两个b的绝对值不一定相等。

右前腿参数表（这里需要注意一点，需要考虑$\theta_3$，而不是与原文档一样直接置0，轮足结构角度环需要）

| 编号$i$ | 关节长度$a_{i-1}$ | 杆件扭角$\alpha_{i-1}$ | 关节距离$d_i$ | 关节转角$\theta_i$ |
| :---: | :---: | :---: | :---: | :---: |
| 0 | b | 90° | w | -90° |
| 1 | h | 0° | 0 | $\theta_1$ |
| 2 | L1 | 0° | 0 | $\theta_2$ |
| 3 | L2 | 0° | 0 | $\theta_3$ |

其中，第0行和第1行杆件长度为坐标变换值，允许取负值。根据MD-H方法得到的齐次变换矩阵公式，有

$$
{}^{i-1}_{i}\boldsymbol{T}

= \begin{bmatrix}
\cos\theta_i & -\sin\theta_i & 0 & a_{i-1} \\
\sin\theta_i\cos\alpha_{i-1} & \cos\theta_i\cos\alpha_{i-1} & -\sin\alpha_{i-1} & -d_i\sin\alpha_{i-1} \\
\sin\theta_i\sin\alpha_{i-1} & \cos\theta_i\sin\alpha_{i-1} & \cos\alpha_{i-1} & d_i\cos\alpha_{i-1} \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

在上式中分别代入右前腿的MD-H参数

$$
{}^{b}_{0}\boldsymbol{T}

= \begin{bmatrix}
0 & 1 & 0 & b \\
0 & 0 & -1 & -w \\
-1 & 0 & 0 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

${}^{0}_{1}\boldsymbol{T}  = \begin{bmatrix} \cos\theta_1 & -\sin\theta_1 & 0 & h \\ \sin\theta_1 & \cos\theta_1\ & 0 & 0 \\ 0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 1 \end{bmatrix}$

$$
{}^{1}_{2}\boldsymbol{T}

= \begin{bmatrix}
\cos\theta_2 & -\sin\theta_2 & 0 & L_1 \\
\sin\theta_2 & \cos\theta_2\ & 0 & 0 \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

${}^{2}_{3}\boldsymbol{T}  = \begin{bmatrix} \cos\theta_3 & -\sin\theta_3 & 0 & L_2 \\ \sin\theta_3 & \cos\theta_3\ & 0 & 0 \\ 0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 1 \end{bmatrix}$

相对于躯干固连坐标系的右前腿足端末端位姿矩阵为

$$
{}^{b}_{3}\boldsymbol{T}={}^{b}_{0}\boldsymbol{T}{}^{0}_{1}\boldsymbol{T}{}^{1}_{2}\boldsymbol{T}{}^{2}_{3}\boldsymbol{T}=\\
\begin{bmatrix}
\sin\left(\theta_1+\theta_2+\theta_3\right) & \cos\left(\theta_1+\theta_2+\theta_3\right)
& 0 &
L_2\sin\left(\theta_1+\theta_2\right)+L_1\sin\theta_1+b
\\
0 & 0 & -1 & -w \\
-\cos\left(\theta_1+\theta_2+\theta_3\right) &
\sin\left(\theta_1+\theta_2+\theta_3\right)
& 0 &
-L_2\cos\left(\theta_1+\theta_2\right)-L_1\cos\theta_1-h
 \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

从而有

$$
{}^{b}_{3}\boldsymbol{T}=
\begin{bmatrix}
n_x & o_x & a_x & p_x \\
n_y & o_y & a_y & p_y \\
n_z & o_z & a_z & p_z \\
0 & 0 & 0 & 1
\end{bmatrix}
=
\begin{bmatrix}
& & & p_x \\
& \boldsymbol{R} & & p_y \\
& & & p_z \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

得到

$$
\boldsymbol{R} =
\begin{bmatrix}
\sin\left(\theta_1+\theta_2+\theta_3\right) & \cos\left(\theta_1+\theta_2+\theta_3\right)
& 0
\\
0 & 0 & -1 \\
-\cos\left(\theta_1+\theta_2+\theta_3\right) &
\sin\left(\theta_1+\theta_2+\theta_3\right)
& 0
\end{bmatrix}
$$

$$
\boldsymbol{P}=
\begin{bmatrix}
p_x \\
p_y \\
p_z
\end{bmatrix}
=
\begin{bmatrix}
L_2\sin\left(\theta_1+\theta_2\right)+L_1\sin\theta_1+b \\
-w \\
-L_2\cos\left(\theta_1+\theta_2\right)-L_1\cos\theta_1-h
\end{bmatrix}
$$

雅可比（Jacobian）矩阵的推导过程如下。

对式$\left(24\right)$进行时间微分，得到

$$
\dot{p_x}=L_2\left(\dot\theta_1+\dot\theta_2\right)\cos\left(\theta_1+\theta_2\right)+L_1\dot\theta_1\cos\theta_1
\\
\dot{p_y}=0
\\
\dot{p_z}=L_2\left(\dot\theta_1+\dot\theta_2\right)\sin\left(\theta_1+\theta_2\right)+L_1\dot\theta_1\sin\theta_1
\\
$$

将式$\left(25\right)$整理成矩阵形式，得到

$$
\begin{bmatrix}
v_x \\
v_y \\
v_z
\end{bmatrix}
=
\begin{bmatrix}
\dot{p_x}\\
\dot{p_y} \\
\dot{p_z}
\end{bmatrix}
=
\begin{bmatrix}
L_2\cos\left(\theta_1+\theta_2\right)+L_1\cos\theta_1
&
L_2\cos\left(\theta_1+\theta_2\right) & 0
 \\
0 & 0 & 0\\
L_2\sin\left(\theta_1+\theta_2\right)+L_1\sin\theta_1
& L_2\sin\left(\theta_1+\theta_2\right) & 0
\end{bmatrix}
\begin{bmatrix}
\dot{\theta_1}\\
\dot{\theta_2} \\
\dot{\theta_3}
\end{bmatrix}
$$

其中

$$
\boldsymbol{J}\left(\theta\right)=
\begin{bmatrix}
L_2\cos\left(\theta_1+\theta_2\right)+L_1\cos\theta_1
&
L_2\cos\left(\theta_1+\theta_2\right) & 0
 \\
0 & 0 & 0\\
L_2\sin\left(\theta_1+\theta_2\right)+L_1\sin\theta_1
& L_2\sin\left(\theta_1+\theta_2\right) & 0
\end{bmatrix}
$$

为雅可比矩阵。从而角速度$\dot{\theta_1},\dot{\theta_2},\dot{\theta_3}$可以利用下式计算：

$$
\begin{bmatrix}
\dot{\theta_1}\\
\dot{\theta_2} \\
\dot{\theta_3}
\end{bmatrix}
=
\begin{bmatrix}
L_2\cos\left(\theta_1+\theta_2\right)+L_1\cos\theta_1
&
L_2\cos\left(\theta_1+\theta_2\right) & 0
 \\
0 & 0 & 0\\
L_2\sin\left(\theta_1+\theta_2\right)+L_1\sin\theta_1
& L_2\sin\left(\theta_1+\theta_2\right) & 0
\end{bmatrix}^{-1}
\begin{bmatrix}
v_x \\
v_y \\
v_z
\end{bmatrix}
$$

当机器人足端运动的速度和腿相位角已知时，就可以利用上式计算各个关节的角速度。

#### 逆运动学分析
讨论**正运动学问题**可以对已完成运动学设计的机器人逐个地判断**是否满足运动要求**，为逆运动学问题讨论做准备。讨论**逆运动学问题**可以验证机器人**能否使其足端达到需要的位姿**，另外在机器人实行位姿控制和轨迹规划时，**即在已知足端要达到的空间位姿的情况下，求出关节变量以驱动各个关节的马达，使足端的位姿得到满足**。因此，机器人逆运动学分析是机器人运动控制系统所必备的知识。

由${}^{b}_{3}\boldsymbol{T}={}^{b}_{0}\boldsymbol{T}{}^{0}_{1}\boldsymbol{T}{}^{1}_{2}\boldsymbol{T}{}^{2}_{3}\boldsymbol{T}$，可得

$$
{}^{0}_{1}\boldsymbol{T}^{-1}{}^{b}_{0}\boldsymbol{T}^{-1}
{}^{b}_{3}\boldsymbol{T}={}^{1}_{2}\boldsymbol{T}{}^{2}_{3}\boldsymbol{T}=
\begin{bmatrix}
\cos\left(\theta_2+\theta_3\right)
& -\sin\left(\theta_2+\theta_3\right)
& 0 & L_2\cos\theta_2+L_1 \\
\sin\left(\theta_2+\theta_3\right)
&
\cos\left(\theta_2+\theta_3\right)
& 0 & L_2\sin\theta_2 \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

变换矩阵

$$
\boldsymbol{T}=
\begin{bmatrix}
\boldsymbol{Q} & \boldsymbol{R} \\
0^T & 1
\end{bmatrix}
$$

其逆矩阵

$$
\boldsymbol{T}^{-1}=
\begin{bmatrix}
\boldsymbol{Q}^T & -\boldsymbol{Q}^T\boldsymbol{R} \\
0^T & 1
\end{bmatrix}
$$

得到

$$
{}^{b}_{0}\boldsymbol{T}

= \begin{bmatrix}
0 & 1 & 0 & b \\
0 & 0 & -1 & -w \\
-1 & 0 & 0 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

${}^{b}_{0}\boldsymbol{T}^{-1}  = \begin{bmatrix} 0 & 0 & -1 & 0 \\ 1 & 0 & 0 & -b \\ 0 & -1 & 0 & -w \\ 0 & 0 & 0 & 1 \end{bmatrix}$

$$
{}^{0}_{1}\boldsymbol{T}

= \begin{bmatrix}
\cos\theta_1 & -\sin\theta_1 & 0 & h \\
\sin\theta_1 & \cos\theta_1\ & 0 & 0 \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

${}^{0}_{1}\boldsymbol{T}^{-1}  = \begin{bmatrix} \cos\theta_1 & \sin\theta_1 & 0 & -h\cos\theta_1 \\ -\sin\theta_1 & \cos\theta_1\ & 0 & -h\sin\theta_1 \\ 0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 1 \end{bmatrix}$

从而

$$
{}^{0}_{1}\boldsymbol{T}^{-1}{}^{b}_{0}\boldsymbol{T}^{-1}=
\begin{bmatrix}
\sin\theta_1 & 0 & -\cos\theta_1 & -b\sin\theta_1-h\cos\theta_1 \\
\cos\theta_1 & 0 & \sin\theta_1 & -b\cos\theta_1-h\sin\theta_1 \\
0 & -1 & 0 & -w \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

得到

$$
\begin{bmatrix}
\sin\theta_1 & 0 & -\cos\theta_1 & -b\sin\theta_1-h\cos\theta_1 \\
\cos\theta_1 & 0 & \sin\theta_1 & -b\cos\theta_1-h\sin\theta_1 \\
0 & -1 & 0 & -w \\
0 & 0 & 0 & 1
\end{bmatrix}
\begin{bmatrix}
& & & p_x \\
& \boldsymbol{R} & & p_y \\
& & & p_z \\
0 & 0 & 0 & 1
\end{bmatrix}
=
\begin{bmatrix}
\cos\left(\theta_2+\theta_3\right)
& -\sin\left(\theta_2+\theta_3\right)
& 0 & L_2\cos\theta_2+L_1 \\
\sin\left(\theta_2+\theta_3\right)
&
\cos\left(\theta_2+\theta_3\right)
& 0 & L_2\sin\theta_2 \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

由等式两端的第四列，可以得到

$p_x\sin\theta_1-p_z\cos\theta_1-b\sin\theta_1-h\cos\theta_1=L_2\cos\theta_2+L_1$

$p_x\cos\theta_1+p_z\sin\theta_1-b\cos\theta_1-h\sin\theta_1=L_2\sin\theta_2$

$-p_y-w=0$

令$A=p_x-b,B=p_z-h,C=p_z+h$

由$A\times \left(27\right) + C \times \left(28\right)$得

$$
\sin\theta_1 = \frac{CL_2\sin\theta_2+AL_2\cos\theta_2+AL_1}{A^2+BC} \ \ \
\theta_1 ∈ \left(-\frac{\pi}{2},\frac{\pi}{2}\right)
$$

由$-B \times\left(27\right)+A \times\left(28\right)$得

$$
\cos\theta_1=\frac{AL_2\sin\theta_2-BL_2\cos\theta_2-BL_1}{A^2-BC} \ \ \
\theta_1 ∈ \left(-\frac{\pi}{2},\frac{\pi}{2}\right)
$$

由于上述方法有些复杂，不妨尝试从正运动学和几何方法来逆解算。

由正运动学得

$$
\boldsymbol{P}=
\begin{bmatrix}
p_x \\
p_y \\
p_z
\end{bmatrix}
=
\begin{bmatrix}
L_2\sin\left(\theta_1+\theta_2\right)+L_1\sin\theta_1+b \\
-w \\
-L_2\cos\left(\theta_1+\theta_2\right)-L_1\cos\theta_1-h
\end{bmatrix}
$$

对关节首端进行分析

![图 18](https://cdn.nlark.com/yuque/0/2024/png/39231470/1732026334213-9a10661e-c0b7-46ef-bb23-fa1822990eff.png)

在上图中，以A为原点，C的坐标也可以表示为$\left(-p_z-h,p_x-b\right)$，那么$AC=\sqrt{(p_z+h)^2+(p_x-b)^2}$。由余弦定理，可得

$$
\cos\theta_1=
\frac{(p_z+h)^2+(p_x-b)^2+L_1^2-L_2^2}{2L_1\sqrt{(p_z+h)^2+(p_x-b)^2}} \ \ \ \theta_1 ∈ \left(-\frac{\pi}{2},0\right)
$$

$$
\cos\theta_2=
\frac{(p_z+h)^2+(p_x-b)^2-L_1^2-L_2^2}{2L_1L_2} \ \ \ \theta_2 ∈ \left(0,\pi\right)
$$

所以，有

$$
\theta_1=
-\arccos{\frac{(p_z+h)^2+(p_x-b)^2+L_1^2-L_2^2}{2L_1\sqrt{(p_z+h)^2+(p_x-b)^2}}}
$$

$$
\theta_2=
\arccos{\frac{(p_z+h)^2+(p_x-b)^2-L_1^2-L_2^2}{2L_1L_2}}
$$

### 右后腿分析
与右前腿类似，只是部分参数不同，下面直接给出参数表

| 编号$i$ | 关节长度$a_{i-1}$ | 杆件扭角$\alpha_{i-1}$ | 关节距离$d_i$ | 关节转角$\theta_i$ |
| :---: | :---: | :---: | :---: | :---: |
| 0 | -b | 90° | w | -90° |
| 1 | h | 0° | 0 | $\theta_1$ |
| 2 | L1 | 0° | 0 | $\theta_2$ |
| 3 | L2 | 0° | 0 | $\theta_3$ |

#### 正运动学分析
由上述可得

$$
\boldsymbol{R} =
\begin{bmatrix}
\sin\left(\theta_1+\theta_2+\theta_3\right) & \cos\left(\theta_1+\theta_2+\theta_3\right)
& 0
\\
0 & 0 & -1 \\
-\cos\left(\theta_1+\theta_2+\theta_3\right) &
\sin\left(\theta_1+\theta_2+\theta_3\right)
& 0
\end{bmatrix}
$$

$$
\boldsymbol{P}=
\begin{bmatrix}
p_x \\
p_y \\
p_z
\end{bmatrix}
=
\begin{bmatrix}
L_2\sin\left(\theta_1+\theta_2\right)+L_1\sin\theta_1-b \\
-w \\
-L_2\cos\left(\theta_1+\theta_2\right)-L_1\cos\theta_1-h
\end{bmatrix}
$$

雅可比矩阵：

对式$\left(30\right)$进行时间微分，得到

$$
\dot{p_x}=L_2\left(\dot\theta_1+\dot\theta_2\right)\cos\left(\theta_1+\theta_2\right)+L_1\dot\theta_1\cos\theta_1
\\
\dot{p_y}=0
\\
\dot{p_z}=L_2\left(\dot\theta_1+\dot\theta_2\right)\sin\left(\theta_1+\theta_2\right)+L_1\dot\theta_1\sin\theta_1
\\
$$

将式$\left(31\right)$整理成矩阵形式，得到

$$
\begin{bmatrix}
v_x \\
v_y \\
v_z
\end{bmatrix}
=
\begin{bmatrix}
\dot{p_x}\\
\dot{p_y} \\
\dot{p_z}
\end{bmatrix}
=
\begin{bmatrix}
L_2\cos\left(\theta_1+\theta_2\right)+L_1\cos\theta_1
&
L_2\cos\left(\theta_1+\theta_2\right) & 0
 \\
0 & 0 & 0\\
L_2\sin\left(\theta_1+\theta_2\right)+L_1\sin\theta_1
& L_2\sin\left(\theta_1+\theta_2\right) & 0
\end{bmatrix}
\begin{bmatrix}
\dot{\theta_1}\\
\dot{\theta_2} \\
\dot{\theta_3}
\end{bmatrix}
$$

其中

$$
\boldsymbol{J}\left(\theta\right)=
\begin{bmatrix}
L_2\cos\left(\theta_1+\theta_2\right)+L_1\cos\theta_1
&
L_2\cos\left(\theta_1+\theta_2\right) & 0
 \\
0 & 0 & 0\\
L_2\sin\left(\theta_1+\theta_2\right)+L_1\sin\theta_1
& L_2\sin\left(\theta_1+\theta_2\right) & 0
\end{bmatrix}
$$

为雅可比矩阵。从而角速度$\dot{\theta_1},\dot{\theta_2},\dot{\theta_3}$可以利用下式计算：

$$
\begin{bmatrix}
\dot{\theta_1}\\
\dot{\theta_2} \\
\dot{\theta_3}
\end{bmatrix}
=
\begin{bmatrix}
L_2\cos\left(\theta_1+\theta_2\right)+L_1\cos\theta_1
&
L_2\cos\left(\theta_1+\theta_2\right) & 0
 \\
0 & 0 & 0\\
L_2\sin\left(\theta_1+\theta_2\right)+L_1\sin\theta_1
& L_2\sin\left(\theta_1+\theta_2\right) & 0
\end{bmatrix}^{-1}
\begin{bmatrix}
v_x \\
v_y \\
v_z
\end{bmatrix}
$$

当机器人足端运动的速度和腿相位角已知时，就可以利用上式计算各个关节的角速度。

#### 逆运动学分析
根据右前腿的结论，注意到$\theta_1>0,\theta_2<0$，则有

$$
\theta_1=
\arccos{\frac{(p_z+h)^2+(p_x+b)^2+L_1^2-L_2^2}{2L_1\sqrt{(p_z+h)^2+(p_x+b)^2}}}
$$

$$
\theta_2=-
\arccos{\frac{(p_z+h)^2+(p_x+b)^2-L_1^2-L_2^2}{2L_1L_2}}
$$

### 总结
综上所述，机器人4条腿的总坐标变换公式如下。

右前腿（RF）坐标变换：

$$
\boldsymbol{P}=
\begin{bmatrix}
p_x \\
p_y \\
p_z
\end{bmatrix}
=
\begin{bmatrix}
L_2\sin\left(\theta_1+\theta_2\right)+L_1\sin\theta_1+b \\
-w \\
-L_2\cos\left(\theta_1+\theta_2\right)-L_1\cos\theta_1-h
\end{bmatrix}
$$

右后腿（RH）坐标变换：

$$
\boldsymbol{P}=
\begin{bmatrix}
p_x \\
p_y \\
p_z
\end{bmatrix}
=
\begin{bmatrix}
L_2\sin\left(\theta_1+\theta_2\right)+L_1\sin\theta_1-b \\
-w \\
-L_2\cos\left(\theta_1+\theta_2\right)-L_1\cos\theta_1-h
\end{bmatrix}
$$

左前腿（LF）坐标变换：

$$
\boldsymbol{P}=
\begin{bmatrix}
p_x \\
p_y \\
p_z
\end{bmatrix}
=
\begin{bmatrix}
L_2\sin\left(\theta_1+\theta_2\right)+L_1\sin\theta_1+b \\
w \\
-L_2\cos\left(\theta_1+\theta_2\right)-L_1\cos\theta_1-h
\end{bmatrix}
$$

左后腿（LH）坐标变换：

$$
\boldsymbol{P}=
\begin{bmatrix}
p_x \\
p_y \\
p_z
\end{bmatrix}
=
\begin{bmatrix}
L_2\sin\left(\theta_1+\theta_2\right)+L_1\sin\theta_1-b \\
w \\
-L_2\cos\left(\theta_1+\theta_2\right)-L_1\cos\theta_1-h
\end{bmatrix}
$$

总逆运动学变换公式如下。

RF角度表示公式：

$$
\theta_1 = -\arccos{\frac{(p_z+h)^2+(p_x-b)^2+L_1^2-L_2^2}{2L_1\sqrt{(p_z+h)^2+(p_x-b)^2}}} \ \ \
\theta_1 ∈ \left(-\frac{\pi}{2},0\right)
$$

$$
\theta_2=\arccos{\frac{(p_z+h)^2+(p_x-b)^2-L_1^2-L_2^2}{2L_1L_2}} \ \ \
\theta_2 ∈ \left(0,\pi\right)
$$

RH角度表示公式：

$$
\theta_1 = \arccos{\frac{(p_z+h)^2+(p_x+b)^2+L_1^2-L_2^2}{2L_1\sqrt{(p_z+h)^2+(p_x+b)^2}}} \ \ \
\theta_1 ∈ \left(0,\frac{\pi}{2}\right)
$$

$$
\theta_2=-\arccos{\frac{(p_z+h)^2+(p_x+b)^2-L_1^2-L_2^2}{2L_1L_2}} \ \ \
\theta_2 ∈ \left(-\pi,0\right)
$$

LF角度表示公式：

$$
\theta_1 = -\arccos{\frac{(p_z+h)^2+(p_x-b)^2+L_1^2-L_2^2}{2L_1\sqrt{(p_z+h)^2+(p_x-b)^2}}} \ \ \
\theta_1 ∈ \left(-\frac{\pi}{2},0\right)
$$

$$
\theta_2=\arccos{\frac{(p_z+h)^2+(p_x-b)^2-L_1^2-L_2^2}{2L_1L_2}} \ \ \
\theta_2 ∈ \left(0,\pi\right)
$$

LH角度表示公式：

$$
\theta_1 = \arccos{\frac{(p_z+h)^2+(p_x+b)^2+L_1^2-L_2^2}{2L_1\sqrt{(p_z+h)^2+(p_x+b)^2}}} \ \ \
\theta_1 ∈ \left(0,\frac{\pi}{2}\right)
$$

$$
\theta_2=-\arccos{\frac{(p_z+h)^2+(p_x+b)^2-L_1^2-L_2^2}{2L_1L_2}} \ \ \
\theta_2 ∈ \left(-\pi,0\right)
$$

可以注意到，前侧的左右腿旋转角度一样；后侧的左右腿旋转角度也一样。这与我们的8自由度轮腿机器人实际相符合。

## 参考资料
[阅读器](https://wqbook.wqxuetang.com/deep/read/pdf?bid=3248056)
