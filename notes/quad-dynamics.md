# 四足机器人动力学分析

机器人的运动学分析与建模主要侧向于运动本身，经常将物体抽象为质点来 研究运动时的速度、加速度的大小和方向，可以实现一定的运动功能，但相对来说控制更消耗能量，响应速度较慢。因此在设计机器人初期，研究关键零部件的运动轨迹与速度满足要求时，仅使用运动学即可。在实际中需要考虑整体的质量和需要多大的力让物体保持运动以完成控制需要考虑动力学问题。

动力学主要研究物体运动与受到的力之间的关系。目前应用于机器人动力学分析的方法主要有**牛顿-欧拉法(Newton-Euler)**与**拉格朗日法(Lagrange)**。牛顿-欧拉方程是将动力学问题转换成静力学来求解，也称为力的动态平衡法；拉格朗日方程是以系统的能量为基础，以简单的微分方程来求解复杂的系统动力学。在结构相对来说较为复杂的轮足混合式机器人运动系统中选择拉格朗日方程。

## 拉格朗日法
系统的拉格朗日函数$L$定义为系统的动能$K$和势能$P$之差，可以表示为

$L=K-P$

其中，动能$K$和势能$P$可以在任何坐标系中表示，坐标系定义不同，势能P的表示形式不同。对于一般的机器人系统，拉格朗日动力学模型的通用形式为

$\boldsymbol{M \ddot q}+\boldsymbol{C \dot q}+\boldsymbol G = \boldsymbol \tau$

其中，$\boldsymbol{M}$为质量矩阵，$\boldsymbol{C}$为哥氏力和向心力矩阵，$\boldsymbol{G}$为重力矩阵，$\boldsymbol{\tau}$为广义力向量。

用$\boldsymbol{q}$表示多自由度机器人关节向量（旋转关节一般用$\boldsymbol{\theta}$表示，平移关节用$\boldsymbol{d}$表示），则拉格朗日动力学方程可写为如下形式

$\boldsymbol{\tau} = \frac{d}{dt} \frac{\partial L}{\partial \boldsymbol{\dot  q}} - \frac{\partial L}{\partial \boldsymbol q}$

利用式$\left( 1 \right)$，拉格朗日函数$L$的重新表示为

$$
L \left( \boldsymbol{q},\boldsymbol{\dot q} \right)
=
K \left( \boldsymbol{q},\boldsymbol{\dot q} \right)
-
P \left( \boldsymbol{q} \right)
$$

从而式$\left( 2 \right)$可以写成

$\boldsymbol{\tau} = \frac{d}{dt} \frac{\partial K}{\partial \boldsymbol{\dot  q} } - \frac{\partial K}{\partial \boldsymbol q} + \frac{\partial P}{\partial \boldsymbol q}$

## 简化动力学推导
为了简单，由于所研究的四足机器人每条腿结构均相同，因此本部分内容只推导一条腿的动力学方程。以右前腿为例，首先，使用改进D-H(MD-H)方法推导其正运动学方程。机器人每条腿有2个自由度，均为俯仰自由度。在前文已叙述过，现直接展示MD-H参数表。

| 编号$i$ | 关节长度$a_{i-1}$ | 杆件扭角$\alpha_{i-1}$ | 关节距离$d_i$ | 关节转角$\theta_i$ |
| :---: | :---: | :---: | :---: | :---: |
| 0 | b | 90° | w | -90° |
| 1 | h | 0° | 0 | $\theta_1$ |
| 2 | L1 | 0° | 0 | $\theta_2$ |
| 3 | L2 | 0° | 0 | $\theta_3$ |

以及有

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

于是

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

所以，在躯干坐标系$O_b$下，右前腿的足端坐标为

$$
^b\boldsymbol{p}=

\begin{bmatrix}
L_2\sin\left(\theta_1+\theta_2\right)+L_1\sin\theta_1+b \\
-w \\
-L_2\cos\left(\theta_1+\theta_2\right)-L_1\cos\theta_1-h
\end{bmatrix}
$$

在机器人的动力学推导过程中，$K$为所有杆件的动能，$P$为所有杆件的势能。为简化方程，所有坐标都在髋关节坐标系$O_{\text{hip}}$下求取，$\boldsymbol{p}_{\text{org}1}$、$\boldsymbol{p}_{\text{org}2}$、$\boldsymbol{p}_{\text{org}3}$分别表示各个坐标原点的位置，其取值如下：

$$
\boldsymbol{p}_{\text{org}1}
=
\begin{bmatrix}
x_{\text{org}1} \\
y_{\text{org}1} \\
z_{\text{org}1}
\end{bmatrix}
=
\begin{bmatrix}
0 \\
0 \\
0
\end{bmatrix}
$$

$$
\boldsymbol{p}_{\text{org}2}
=
\begin{bmatrix}
x_{\text{org}2} \\
y_{\text{org}2} \\
z_{\text{org}2}
\end{bmatrix}
=
\begin{bmatrix}
L_1\sin\theta_1 \\
0 \\
-L_1\cos\theta_1
\end{bmatrix}
$$

$$
\boldsymbol{p}_{\text{org}3}
=
\begin{bmatrix}
x_{\text{org}3} \\
y_{\text{org}3} \\
z_{\text{org}3}
\end{bmatrix}
=
\begin{bmatrix}
L_2\sin\left(\theta_1+\theta_2\right)+L_1\sin\theta_1 \\
0 \\
-L_2\cos\left(\theta_1+\theta_2\right)-L_1\cos\theta_1
\end{bmatrix}
$$

其中，缩写org表示各个坐标的原点(origin)。

分别对各坐标原点位置取微分，获得各坐标原点的运动速度：

$$
\boldsymbol{v}_{\text{org}1}
=
\begin{bmatrix}
\dot x_{\text{org}1} \\
\dot y_{\text{org}1} \\
\dot z_{\text{org}1}
\end{bmatrix}
=
\begin{bmatrix}
0 \\
0 \\
0
\end{bmatrix}
$$

$$
\boldsymbol{v}_{\text{org}2}
=
\begin{bmatrix}
\dot x_{\text{org}2} \\
\dot y_{\text{org}2} \\
\dot z_{\text{org}2}
\end{bmatrix}
=
\begin{bmatrix}
L_1 \dot\theta_1 \cos\theta_1 \\
0 \\
L_1 \dot\theta_1 \sin\theta_1
\end{bmatrix}
$$

$$
\boldsymbol{v}_{\text{org}3}
=
\begin{bmatrix}
\dot x_{\text{org}3} \\
\dot y_{\text{org}3} \\
\dot z_{\text{org}3}
\end{bmatrix}
=
\begin{bmatrix}
L_2 \left( \dot\theta_1+\dot\theta_2\right) \cos\left(\theta_1+\theta_2\right)+L_1 \dot\theta_1 \cos\theta_1 \\
0 \\
L_2 \left(\dot\theta_1+\dot\theta_2\right) \sin\left(\theta_1+\theta_2\right)+L_1 \dot\theta_1 \sin\theta_1
\end{bmatrix}
$$

杆件$i$的总动能为

$$
\begin{aligned}
K_i &= \int_0^{L_i} \frac{m_i}{2L_i} \left( \frac{v_{\text{org}i+1} - v_{\text{org}i}}{L_i}  x + v_{\text{org}i} \right)^2 dx
\\
&= \frac{m_i}{6} (v_{\text{org}i+1} - v_{\text{org}i})^2 + \frac{m_i v_{\text{org}i} v_{\text{org}i+1}}{2}
\\
&= \frac{m_i}{6} \left( v_{\text{org}i+1}^2 + v_{\text{org}i}^2 + v_{\text{org}i} v_{\text{org}i+1} \right)
\end{aligned}
$$

由式$\left( 5 \right)$可得各杆件的动能

$$
K_1 =
\frac{1}{6}m_1 L^2_1 \dot{\theta}_1^2
$$

$K_2 = \frac{m_2}{6} \left[ 3L_1^2 \dot{\theta}_1^2 + L_2^2 \dot{\theta}_1^2 + L_2^2 \dot{\theta}_2^2 + 3L_1L_2 \dot{\theta}_1^2 \cos(\theta_2) + 2L_2^2 \dot{\theta}_1 \dot{\theta}_2 + 3L_1 L_2 \dot{\theta}_1 \dot{\theta}_2 \cos \theta_2 \right]$

杆件$i$的总势能为

$P_i = m_i g \frac{z_{\text{org}i} + z_{\text{org}i+1}}{2}$

由式$\left( 6 \right)$可得各杆件的势能

$P_1 = -\frac{1}{2} m_1 g L_1 c_1$

$P_2 = -\frac{m_2 g}{2} \left( 2L_1 c_1 + L_2 c_{12} \right)$

将各杆件的动能和势能带入拉格朗日函数：

$L = K_1 + K_2 - P_1 - P_2$

然后由式$\left( 2 \right)$可得各广义力矩：

$$
\begin{aligned}
\tau_1
&= \frac{d}{dt} \frac{\partial L}{\partial \dot \theta_1} - \frac{\partial L}{\partial \theta_1}
\\
&=
\frac{ \ddot \theta_1 }{3} \left[ L_1^2 m_1 + 3L_1^2 m_2 + L_2^2 m_2 + 3L_1 L_2 \cos\theta_2 \right]
+
\frac{ \ddot \theta_2 }{6} \left[ 2L_2^2 m_2 + 3L_1 L_2 \cos\theta_2 \right]
\\
&- \ddot \theta_1 \ddot \theta_2 L_1 L_2 m_2 \sin\theta_2
- \frac{\dot{\theta_2^2}}{2} L_1 L_2 m_2 \sin \theta_2
\\
&+ \frac{L_1 g m_1 \sin\theta_1}{2} + L_1 g m_2 \sin\theta_1 + \frac{L_2 g m_2 \sin\left( \theta_1+\theta_2 \right)}{2}
\end{aligned}
$$

$$
\begin{aligned}
\tau_2
&= \frac{d}{dt} \frac{\partial L}{\partial \dot \theta_2} - \frac{\partial L}{\partial \theta_2}
\\
&= \frac{ \ddot \theta_2 }{3} L_2^2 m_2
+ \frac{ \ddot\theta_1 }{6} \left[ 2L_2^2 m_2 + 3L_1 L_2 m_2 \cos\theta_2 \right]
+ \frac{ \dot{\theta_1^2} }{2} L_1 L_2 m_2 \sin\theta_2
\\
&+ \frac{L_2 g m_2 \sin \left( \theta_1 + \theta_2 \right)}{2}
\end{aligned}
$$

将动力学方程整理成式$\left( 3 \right)$的通用形式，结果为

$$
\begin{bmatrix}
M_{11} & M_{12} \\
M_{21} & M_{22}
\end{bmatrix}
\begin{bmatrix}
\ddot\theta_1 \\
\ddot\theta_2
\end{bmatrix}
+
\begin{bmatrix}
C_{11} & C_{12} & C_{13} \\
C_{21} & C_{22} & C_{23}
\end{bmatrix}
\begin{bmatrix}
\dot\theta_1^2 \\
\dot\theta_2^2 \\
\dot\theta_1 \dot\theta_2
\end{bmatrix}
+
\begin{bmatrix}
G_1 \\
G_2
\end{bmatrix}
=
\begin{bmatrix}
\tau_1 \\
\tau_2
\end{bmatrix}
$$

其中

$$
\begin{aligned}
M_{11} &= \frac{1}{3} \left[ L_1^2 m_1 + 3L_1^2 m_2 + L_2^2 m_2 + 3L_1 L_2 \cos\theta_2 \right] \\
M_{12} &= \frac{1}{6} \left[ 2L_2^2 m_2 + 3L_1 L_2 \cos\theta_2 \right] \\
M_{21} &= \frac{1}{6} \left[ 2L_2^2 m_2 + 3L_1 L_2 m_2 \cos\theta_2 \right] \\
M_{22} &= \frac{1}{3} L_2^2 m_2 \\
C_{12} &= - \frac{1}{2} L_1 L_2 m_2 \sin \theta_2 \\
C_{13} &= - L_1 L_2 m_2 \sin\theta_2 \\
C_{21} &= \frac{1}{2} L_1 L_2 m_2 \sin\theta_2 \\
C_{11} &= C_{22} = C_{23} = 0 \\
G_1 &= \frac{L_1 g m_1 \sin\theta_1}{2} + L_1 g m_2 \sin\theta_1 + \frac{L_2 g m_2 \sin\left( \theta_1+\theta_2 \right)}{2} \\
G_2 &= \frac{L_2 g m_2 \sin \left( \theta_1 + \theta_2 \right)}{2}
\end{aligned}
$$

## 参考资料
[阅读器](https://wqbook.wqxuetang.com/deep/read/pdf?bid=3248056)
