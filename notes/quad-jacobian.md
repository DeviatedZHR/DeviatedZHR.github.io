# 四足机器人雅可比矩阵静力学

在前面讲述的机器人运动学中，描述的是关节位置与末端执行器位姿之间的关系。在本章中，将推导两者之间的速度关系，利用雅可比矩阵将关节的速度和末端执行器的线速度和角速度联系起来。

雅可比矩阵用于对多自由度机器人各个关节之间速度进行分析，反映操作空间速度和关节空间速度之间的映射关系，同时也表示出了两空间之间力的传递关系。而对于四足机器人来说，将一条腿视为一个机械手，足端可达区域即操作空间，腿部的3个关节即关节空间。

机器人静力学研究机器人静止或缓慢运动时作用在机器人上的力和力矩问题，特别是当机械手与环境接触时，各个关节力（矩）与接触力的关系。

## 微分运动与广义速度
### 微分变换
为了补偿机器人末端执行器位姿与目标物体之间的误差，以及解决2个不同坐标系之间的微位移关系问题，需要讨论机器人杆件在做微小运动时的位姿变化。基于微分的变换定义为用该变换矩阵各元素对该变量的偏导数所组成的变换矩阵乘以该变量的微分。

设存在变换$\mathbf{T} = \begin{bmatrix} t_{11} & t_{12} & t_{13} & t_{14} \\ t_{21} & t_{22} & t_{23} & t_{24} \\ t_{31} & t_{32} & t_{33} & t_{34} \\ t_{41} & t_{42} & t_{43} & t_{44} \end{bmatrix}$，若它的元素是变量x的函数，则$\mathbf{T}$的微分为

$$
d\mathbf{T} =
\begin{bmatrix}
\frac{\partial t_{11}}{\partial x} & \frac{\partial t_{12}}{\partial x} & \frac{\partial t_{13}}{\partial x} & \frac{\partial t_{14}}{\partial x} \\
\frac{\partial t_{21}}{\partial x} & \frac{\partial t_{22}}{\partial x} & \frac{\partial t_{23}}{\partial x} & \frac{\partial t_{24}}{\partial x} \\
\frac{\partial t_{31}}{\partial x} & \frac{\partial t_{32}}{\partial x} & \frac{\partial t_{33}}{\partial x} & \frac{\partial t_{34}}{\partial x} \\
\frac{\partial t_{41}}{\partial x} & \frac{\partial t_{42}}{\partial x} & \frac{\partial t_{43}}{\partial x} & \frac{\partial t_{44}}{\partial x}
\end{bmatrix} dx
$$

刚体微分运动的计算与坐标密切相关，坐标系不同，刚体微分运动的计算方法也不同：相对于固定坐标系进行左乘，相对于运动坐标系进行右乘。

设机器人某一杆件相对于基坐标系的位姿为$\mathbf{T}$，经过微运动后，该杆件相对基坐标系的位姿变为$\mathbf{T}+d\mathbf{T}$，则有$\mathbf{T}+d\mathbf{T}=\text{Trans}(d_x,d_y,d_z)\text{Rot}(k,d\theta)\mathbf{T}$，从而有

$d\mathbf{T}=[\text{Trans}(d_x,d_y,d_z)\text{Rot}(k,d\theta)-\mathbf{I}_{4 \times 4}]\mathbf{T}$

根据齐次运动的相对性，若微分运动是相对某个杆件坐标系{i}（动坐标系）进行的（右乘），则$\mathbf{T}+d\mathbf{T}$可以表示为$\mathbf{T}+d\mathbf{T}=\mathbf{T}\text{Trans}(d_x,d_y,d_z)\text{Rot}(k,d\theta)$，从而有

$d\mathbf{T}=\mathbf{T}[\text{Trans}(d_x,d_y,d_z)\text{Rot}(k,d\theta)-\mathbf{I}_{4 \times 4}]$

### 微分运动
机器人刚体或坐标系的微分运动包括微分平移和微分旋转，微分平移用3个坐标轴的微分移动矢量$\boldsymbol{d}$表示，微分旋转用绕3个坐标轴的微分运动矢量$\boldsymbol{\delta}$表示，即

$\boldsymbol{d}=d_x\boldsymbol{i}+d_y\boldsymbol{j}+d_z\boldsymbol{k}$或$\boldsymbol{d}=[d_x,d_y,d_z]^T$

$\boldsymbol{\delta}=\delta_x\boldsymbol{i}+\delta_y\boldsymbol{j}+\delta_z\boldsymbol{k}$或$\boldsymbol{\delta}=[\delta_x,\delta_y,\delta_z]^T$

将两者合并为6维列矢量$\boldsymbol{D}$，称为刚体或坐标系的微分运动矢量。

$$
\boldsymbol{D}=
\begin{bmatrix}
\boldsymbol{d} \\
\boldsymbol{\delta}
\end{bmatrix}
$$

相应地，刚体与坐标系的广义速度$\boldsymbol{V}$是由线速度$\boldsymbol{v}$和角速度$\boldsymbol{\omega}$组成的6维列矢量。

$$
\boldsymbol{V}=
\begin{bmatrix}
\boldsymbol{v} \\
\boldsymbol{\omega}
\end{bmatrix}=
\lim_{\Delta t \to 0}
\begin{bmatrix}
\boldsymbol{d} \\
\boldsymbol{\delta}
\end{bmatrix}
$$

微分变换与一般平移变换一样，其变换矩阵为

$$
\text{Trans}(d_x,d_y,d_z) = \begin{bmatrix}
1 & 0 & 0 & d_x \\
0 & 1 & 0 & d_y \\
0 & 0 & 1 & d_z \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

在微分旋转中，当$\theta \to 0$时，有$\lim_{\theta \to 0}\sin\theta=0$，$\lim_{\theta \to 0}\cos\theta=1$，$\lim_{\theta \to 0}\text{versin}\theta=\lim_{\theta \to 0}(1-\cos\theta)=0$。从而$\sin\theta \to d\theta$，$\cos\theta \to 1$，$\text{versin}\theta \to 0$，将它们代入旋转变换通式中，得微分旋转表达式为

$$
\text{Rot}(k,d\theta) = \begin{bmatrix}
1 & -k_zd\theta & k_yd\theta & 0 \\
k_zd\theta & 1 & -k_xd\theta & 0 \\
-k_yd\theta & k_xd\theta & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

从而可得相对于基坐标系的微分运动公式为

$$
\boldsymbol{\Delta}=\text{Trans}(d_x,d_y,d_z)\text{Rot}(k,d\theta)-\boldsymbol{I}_{4 \times 4}\\
=
\begin{bmatrix}
0 & -k_zd\theta & k_yd\theta & d_x \\
k_zd\theta & 0 & -k_xd\theta & d_y \\
-k_yd\theta & k_xd\theta & 0 & d_z \\
0 & 0 & 0 & 0
\end{bmatrix}
$$

微分旋转与前述的一般旋转不同，具有无序性和可加性。所谓无序性，即两次不同的微分旋转（无论是左乘还是右乘）结果一致。例如，令$\delta_x=d\theta_x,\delta_y=d\theta_y,\delta_z=d\theta_z$，则绕三个坐标轴的微分旋转矩阵分别为

$$
\mathrm{Rot}(x,\delta_x) = \begin{bmatrix}
1 & 0 & 0 & 0 \\
0 & 1 & -\delta_x & 0 \\
0 & \delta_x & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

$\mathrm{Rot}(y,\delta_y) = \begin{bmatrix} 1 & 0 & \delta_y & 0 \\ 0 & 1 & 0 & 0 \\ -\delta_y & 0 & 1 & 0 \\ 0 & 0 & 0 & 1 \end{bmatrix}$、$\mathrm{Rot}(z,\delta_z) = \begin{bmatrix} 1 & -\delta_z & 0 & 0 \\ \delta_z & 1 & 0 & 0 \\ 0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 1 \end{bmatrix}$

所以

$$
\mathrm{Rot}(x,\delta_x)\mathrm{Rot}(y,\delta_y) =
\begin{bmatrix}
1 & 0 & \delta_y & 0 \\
\delta_x\delta_y & 1 & -\delta_x & 0 \\
-\delta_y & \delta_x & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
=
\begin{bmatrix}
1 & 0 & \delta_y & 0 \\
0 & 1 & -\delta_x & 0 \\
-\delta_y & \delta_x & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

$$
\mathrm{Rot}(y,\delta_y)\mathrm{Rot}(x,\delta_x) = \begin{bmatrix}
1 & \delta_x\delta_y & \delta_y & 0 \\
0 & 1 & -\delta_x & 0 \\
-\delta_y & \delta_x & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
=
\begin{bmatrix}
1 & 0 & \delta_y & 0 \\
0 & 1 & -\delta_x & 0 \\
-\delta_y & \delta_x & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

式$\left(3\right)$和式$\left(4\right)$的结果一致。

另外, 微分旋转具有可加性, 任意两个微分旋转的结果为绕每个轴转动的元素的代数和。设$\text{Rot}(\delta_x, \delta_y, \delta_z)$和$\text{Rot}(\delta'_x, \delta'_y, \delta'_z)$表示两个不同的微分旋转, 则两次连续转动的结果为：

$$
\begin{aligned}
\text{Rot}(\delta_x, \delta_y, \delta_z) \cdot \text{Rot}(\delta'_x, \delta'_y, \delta'_z)
&= \begin{bmatrix}
1 & -(\delta_z + \delta'_z) & (\delta_y + \delta'_y) & 0 \\
\delta_z + \delta'_z & 1 & -(\delta_x + \delta'_x) & 0 \\
-(\delta_y + \delta'_y) & \delta_x + \delta'_x & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix} \\

\end{aligned}
$$

由等效转轴和等效转角与$\text{Rot}(x, \delta_x) \text{Rot}(y, \delta_y) \text{Rot}(z, \delta_z)$等效, 有

$\text{Rot}(k, d\theta) = \text{Rot}(x, \delta_x) \text{Rot}(y, \delta_y) \text{Rot}(z, \delta_z)$

即

$$
\begin{bmatrix}
1 & -k_z d\theta & k_y d\theta & 0 \\
k_z d\theta & 1 & -k_x d\theta & 0 \\
-k_y d\theta & k_x d\theta & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
= \begin{bmatrix}
1 & -\delta_z & \delta_y & 0 \\
\delta_z & 1 & -\delta_x & 0 \\
-\delta_y & \delta_x & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

所以有$k_x d\theta = \delta_x, k_y d\theta = \delta_y, k_z d\theta = \delta_z$。因此$\boldsymbol{\Delta}$可以看成是由$\boldsymbol{\delta}$和$\boldsymbol{d}$两个矢量组成，$\boldsymbol{\delta}$称为微分转动矢量，$\boldsymbol{d}$称为微分平移矢量，$\boldsymbol{D}$可表示为$\boldsymbol{D} = (\delta_x, \delta_y, \delta_z, d_x, d_y, d_z)^T$。

下面可以看两个例题加深理解

![图 1](https://cdn.nlark.com/yuque/0/2024/png/39231470/1730711130536-3bba5b68-b4de-40dd-b487-0f4b3b5ada03.png)

### 坐标系间的微分关系
在微分运动中，微分运动矢量$\boldsymbol{D}$和广义速度也是相对于不同坐标系而言的，现在讨论两个坐标系之间的微分关系。设相对于基坐标系的微分运动为$\boldsymbol{D}$，相对于坐标系$\{T\}$的微分运动为$^T\boldsymbol{D}$，则$\boldsymbol{\Delta}$和坐标变换$\boldsymbol{T}$的乘积可以表示为

$$
\begin{aligned}
\boldsymbol{\Delta T} &= \begin{bmatrix}
0 & -\delta_z & \delta_y & d_x \\
\delta_z & 0 & -\delta_x & d_y \\
-\delta_y & \delta_x & 0 & d_z \\
0 & 0 & 0 & 0
\end{bmatrix}
\begin{bmatrix}
n_x & o_x & a_x & p_x \\
n_y & o_y & a_y & p_y \\
n_z & o_z & a_z & p_z \\
0 & 0 & 0 & 1
\end{bmatrix}
\\
&=
\begin{bmatrix}
-\delta_z n_y + \delta_y n_z & -\delta_z o_y + \delta_y o_z & -\delta_z a_y + \delta_y a_z & -\delta_z p_y + \delta_y p_z + d_x \\
\delta_z n_x + \delta_x n_z & \delta_z o_x + \delta_x o_z & \delta_z a_x + \delta_x a_z & \delta_z p_x + \delta_x p_z + d_y \\
-\delta_y n_x + \delta_x n_y & -\delta_y o_x + \delta_x o_y & -\delta_y a_x + \delta_x a_y & -\delta_y p_x + \delta_x p_y + d_z \\
0 & 0 & 0 & 0
\end{bmatrix}
\\
&=
\begin{bmatrix}
(\boldsymbol{\delta} \times \boldsymbol{n})_x & (\boldsymbol{\delta} \times \boldsymbol{o})_x & (\boldsymbol{\delta}\times \boldsymbol{a})_x & (\boldsymbol{\delta}\times \boldsymbol{p }+ \boldsymbol{d})_x \\
(\boldsymbol{\delta}\times \boldsymbol{n})_y & (\boldsymbol{\delta}\times \boldsymbol{o})_y & (\boldsymbol{\delta}\times \boldsymbol{a})_y & (\boldsymbol{\delta}\times \boldsymbol{p }+ \boldsymbol{d})_y \\
(\boldsymbol{\delta}\times \boldsymbol{n})_z & (\boldsymbol{\delta}\times \boldsymbol{o})_z & (\boldsymbol{\delta}\times \boldsymbol{a})_z & (\boldsymbol{\delta}\times \boldsymbol{p }+ \boldsymbol{d})_z \\
0 & 0 & 0 & 0
\end{bmatrix}
\end{aligned}
$$

其中，$a \times b = (a_y b_z - a_z b_y)\boldsymbol{i} + (a_z b_x - a_x b_z)\boldsymbol{j} + (a_x b_y - a_y b_x)\boldsymbol{k}$。

相对于基坐标的微分表示为$d\boldsymbol{T} = \boldsymbol{\Delta T}$，相对于坐标系$\{T\}$的微分表示为$^Td\boldsymbol{T}=\boldsymbol{T}^T\boldsymbol{\Delta}$，由微分运动的等价关系，$d\boldsymbol{T}=^Td\boldsymbol{T}$可知，$\boldsymbol{\Delta T}=\boldsymbol{T}^T\boldsymbol{\Delta} \to ^T\boldsymbol{\Delta}=\boldsymbol{T}^{-1}\boldsymbol{\Delta}\boldsymbol{T}$，从而，用$\boldsymbol{T}^{-1}$乘以$\boldsymbol{\Delta T}$，有

$$
\begin{aligned}
^{T}\boldsymbol\Delta = \boldsymbol T^{-1} \boldsymbol{\Delta T} &= \begin{bmatrix}
n_x & n_y & n_z & - \boldsymbol p \cdot \boldsymbol n \\
o_x & o_y & o_z & - \boldsymbol p \cdot \boldsymbol o \\
a_x & a_y & a_z & - \boldsymbol p \cdot \boldsymbol a \\
0 & 0 & 0 & 1
\end{bmatrix}
\begin{bmatrix}
(\boldsymbol\delta \times \boldsymbol n)_x & (\boldsymbol\delta \times \boldsymbol o)_x & (\boldsymbol\delta \times \boldsymbol a)_x & (\boldsymbol\delta \times \boldsymbol p + \boldsymbol d)_x \\
(\boldsymbol\delta \times \boldsymbol n)_y & (\boldsymbol\delta \times \boldsymbol o)_y & (\boldsymbol\delta \times \boldsymbol a)_y & (\boldsymbol\delta \times \boldsymbol p + \boldsymbol d)_y \\
(\boldsymbol\delta \times \boldsymbol n)_z & (\boldsymbol\delta \times \boldsymbol o)_z & (\boldsymbol\delta \times \boldsymbol a)_z & (\boldsymbol\delta \times \boldsymbol p + \boldsymbol d)_z \\
0 & 0 & 0 & 0
\end{bmatrix}
\\
&=
\begin{bmatrix}
n \cdot (\boldsymbol\delta \times \boldsymbol n) & n \cdot (\boldsymbol\delta \times \boldsymbol o) & n \cdot (\boldsymbol\delta \times \boldsymbol a) & n \cdot (\boldsymbol\delta \times \boldsymbol p + \boldsymbol d) \\
o \cdot (\boldsymbol\delta \times \boldsymbol n) & o \cdot (\boldsymbol\delta \times \boldsymbol o) & o \cdot (\boldsymbol\delta \times \boldsymbol a) & o \cdot (\boldsymbol\delta \times \boldsymbol p + \boldsymbol d) \\
a \cdot (\boldsymbol\delta \times \boldsymbol n) & a \cdot (\boldsymbol\delta \times \boldsymbol o) & a \cdot (\boldsymbol\delta \times \boldsymbol a) & a \cdot (\boldsymbol\delta \times \boldsymbol p + \boldsymbol d) \\
0 & 0 & 0 & 0
\end{bmatrix}
\end{aligned}
$$

由矢量相乘的性质，有$\boldsymbol a \cdot (\boldsymbol b \times \boldsymbol c)=\boldsymbol b \cdot (\boldsymbol c \times \boldsymbol a)=\boldsymbol c \cdot (\boldsymbol a \times \boldsymbol b), \boldsymbol a \cdot (\boldsymbol a \times \boldsymbol c)=0$从而上式可简化为

$$
\begin{aligned}
^{T}\boldsymbol\Delta &= \begin{bmatrix}
0 & \boldsymbol \delta \cdot (\boldsymbol o \times \boldsymbol n) & \boldsymbol \delta \cdot (\boldsymbol a \times \boldsymbol n) & \boldsymbol \delta \cdot (\boldsymbol p \times \boldsymbol n)+\boldsymbol d \cdot \boldsymbol n \\
\boldsymbol \delta \cdot (\boldsymbol n \times \boldsymbol o) & 0 & \boldsymbol \delta \cdot (\boldsymbol a \times \boldsymbol o) & \boldsymbol \delta \cdot (\boldsymbol p \times \boldsymbol o)+\boldsymbol d \cdot \boldsymbol o \\
\boldsymbol \delta \cdot (\boldsymbol n \times \boldsymbol a) & \boldsymbol \delta \cdot (\boldsymbol o \times \boldsymbol a) & 0 & \boldsymbol \delta \cdot (\boldsymbol p \times \boldsymbol a)+\boldsymbol d \cdot \boldsymbol a \\
0 & 0 & 0 & 0
\end{bmatrix}
\\
&=
\begin{bmatrix}
0 & -\boldsymbol \delta \cdot \boldsymbol a & \boldsymbol \delta \cdot \boldsymbol o & \boldsymbol \delta \cdot (\boldsymbol p \times \boldsymbol n)+\boldsymbol d \cdot \boldsymbol n \\
\boldsymbol \delta \cdot \boldsymbol a & 0 & -\boldsymbol \delta \cdot \boldsymbol n & \boldsymbol \delta \cdot (\boldsymbol p \times \boldsymbol o)+\boldsymbol d \cdot \boldsymbol o \\
-\boldsymbol \delta \cdot \boldsymbol o & 0 & -\boldsymbol \delta \cdot \boldsymbol n & \boldsymbol \delta \cdot (\boldsymbol p \times \boldsymbol o)+\boldsymbol d \cdot \boldsymbol o \\
0 & 0 & 0 & 0
\end{bmatrix}
\end{aligned}
$$

从而可以得到，两者微分平移和微分旋转之间的关系为

$$
\left\{
\begin{aligned}
^Td_x &= \boldsymbol \delta \cdot (\boldsymbol p \times \boldsymbol n)+\boldsymbol d \cdot \boldsymbol n = \boldsymbol n \cdot (\boldsymbol \delta \times \boldsymbol p+\boldsymbol d) \\
^Td_y &= \boldsymbol \delta \cdot (\boldsymbol p \times \boldsymbol o)+\boldsymbol d \cdot \boldsymbol o = \boldsymbol o \cdot (\boldsymbol \delta \times \boldsymbol p+\boldsymbol d) \\
^Td_z &= \boldsymbol \delta \cdot (\boldsymbol p \times \boldsymbol a)+\boldsymbol d \cdot \boldsymbol a = \boldsymbol a \cdot (\boldsymbol \delta \times \boldsymbol p+\boldsymbol d)
\end{aligned}
\ \ \ ,\right.

\left\{
\begin{aligned}
^T\delta_x= \boldsymbol \delta \cdot \boldsymbol n
\\
^T\delta_x=\boldsymbol \delta \cdot \boldsymbol o
\\
^T\delta_x=\boldsymbol \delta \cdot\boldsymbol a
\end{aligned}
\right.
$$

将$\{^T\boldsymbol d \ \ \ \ ^T\boldsymbol \delta\}$与$\{\boldsymbol d \ \ \ \ \boldsymbol \delta\}$的关系用矩阵表示为

$$
\begin{bmatrix}
^Td_x \\
^Td_y \\
^Td_z \\
^T\delta_x \\
^T\delta_y \\
^T\delta_z
\end{bmatrix}
=
\begin{bmatrix}
n_x & n_y & n_z & (\boldsymbol p \times \boldsymbol n)_x & (\boldsymbol p \times \boldsymbol n)_y & (\boldsymbol p \times \boldsymbol n)_z \\
o_x & o_y & o_z & (\boldsymbol p \times \boldsymbol o)_x & (\boldsymbol p \times \boldsymbol o)_y & (\boldsymbol p \times \boldsymbol o)_z \\
a_x & a_y & a_z & (\boldsymbol p \times \boldsymbol a)_x & (\boldsymbol p \times \boldsymbol a)_y & (\boldsymbol p \times \boldsymbol a)_z \\
0 & 0 & 0 & n_x & n_y & n_z \\
0 & 0 & 0 & o_x & o_y & o_z \\
0 & 0 & 0 & a_x & a_y & a_z
\end{bmatrix}
\begin{bmatrix}
d_x \\
d_y \\
d_z \\
\delta_x \\
\delta_y \\
\delta_z
\end{bmatrix}
\Rightarrow
\begin{bmatrix}
^T \boldsymbol d \\
^T \boldsymbol \delta
\end{bmatrix}
=
\begin{bmatrix}
\boldsymbol R^T & -\boldsymbol R^T \boldsymbol S(\boldsymbol p) \\
0 & \boldsymbol R^T
\end{bmatrix}
\begin{bmatrix}
\boldsymbol d \\
\boldsymbol \delta
\end{bmatrix}
$$

其中，

$$
\boldsymbol R
=
\begin{bmatrix} n_x & o_x & a_x \\ n_y & o_y & a_y \\ n_z & o_z & a_z
\end{bmatrix}
,
\boldsymbol S(\boldsymbol p)
=
\begin{bmatrix} 0 & -p_z & p_y \\ p_z & 0 & -p_x \\ -p_y & p_x & 0
\end{bmatrix}
$$

$$
\boldsymbol R^T \boldsymbol S(\boldsymbol p)=
\begin{bmatrix} n_x & o_x & a_x \\ n_y & o_y & a_y \\ n_z & o_z & a_z
\end{bmatrix}
\begin{bmatrix} 0 & -p_z & p_y \\ p_z & 0 & -p_x \\ -p_y & p_x & 0
\end{bmatrix}
=
\begin{bmatrix}
n_y p_z - n_z p_y & -n_x p_z + n_z p_x & n_x p_y - n_y p_x \\
o_y p_z - o_z p_y & -o_x p_z + o_z p_x & o_x p_y - o_y p_x \\
a_y p_z - a_z p_y & -a_x p_z + a_z p_x & a_x p_y - a_y p_x
\end{bmatrix}
$$

相应地,任意两坐标系$\{A\}$和$\{B\}$之间广义速度的坐标变换为

$$
\begin{bmatrix}
^B \boldsymbol v \\
^B \boldsymbol \omega
\end{bmatrix}
=
\begin{bmatrix}
^B_A\boldsymbol R & -^B_A\boldsymbol R\boldsymbol S(^A \boldsymbol P_{BO}) \\
0 & ^B_A\boldsymbol R
\end{bmatrix}
\begin{bmatrix}
^A\boldsymbol v \\
^A \boldsymbol \omega
\end{bmatrix}
$$

$$
\begin{bmatrix}
^A \boldsymbol v \\
^A \boldsymbol \omega
\end{bmatrix}
=
\begin{bmatrix}
^A_B\boldsymbol R & -^A_B\boldsymbol R\boldsymbol S(^B \boldsymbol P_{BO}) \\
0 & ^A_B\boldsymbol R
\end{bmatrix}
\begin{bmatrix}
^B\boldsymbol v \\
^B \boldsymbol \omega
\end{bmatrix}
$$

## 雅可比矩阵
两空间之间速度的线性映射关系可表示为雅可比矩阵（简称雅可比)。它可以看成从关节空间到操作空间（笛卡儿空间）运动速度的传动比，同时也可用来表示两空间之间**力的传递关系**。首先来看一个2自由度的平面机械手，如图3.1所示。

![图 2](https://cdn.nlark.com/yuque/0/2024/png/39231470/1730729004712-8f2d1818-8f84-4a2e-8874-782e1bec0819.png)

基于前面讲述的机器人运动学建模方法，容易求得图3.1所示的平面机械手末端手爪相对于基坐标系的位置关系为

$$
\left\{
\begin{aligned}
x &= l_1 c_1 + l_2 c_{12} \\
y &= l_1 s_1 + l_2 s_{12}
\end{aligned}
\right.
$$

，将其微分得

$$
\left\{
\begin{aligned}
dx &= \frac{\partial x}{\partial \theta_1} d\theta_1 + \frac{\partial x}{\partial \theta_2} d\theta_2 \\
dy &= \frac{\partial y}{\partial \theta_1} d\theta_1 + \frac{\partial y}{\partial \theta_2} d\theta_2
\end{aligned}
\right.
$$

，写成矩阵形式为

$$
\begin{bmatrix}
dx \\
dy
\end{bmatrix}
=
\begin{bmatrix}
\frac{\partial x}{\partial \theta_1} & \frac{\partial x}{\partial \theta_2} \\
\frac{\partial y}{\partial \theta_1} & \frac{\partial y}{\partial \theta_2}
\end{bmatrix}
\begin{bmatrix}
d\theta_1 \\
d\theta_2
\end{bmatrix}
$$

，即$\begin{bmatrix} dx \\ dy \end{bmatrix} = \begin{bmatrix} -l_1 s_1 - l_2 s_{12} & -l_2 s_{12} \\ l_1 c_1 + l_2 c_{12} & l_2 c_{12} \end{bmatrix} \begin{bmatrix} d\theta_1 \\ d\theta_2 \end{bmatrix}$，简写成

$d\boldsymbol x = \boldsymbol J d\boldsymbol \theta$

式中，$\boldsymbol J$称为机械手的雅可比矩阵，它由函数$x,y$的偏微分组成，反映了关节微小位移$d \boldsymbol \theta$与手爪微小运动$d \boldsymbol x$的关系。

假设关节速度为$\boldsymbol {\dot\theta} = [\dot{\theta_1},\dot{\theta_2}]^T$，手爪速度为$\boldsymbol v=\boldsymbol {\dot x} = [\dot x,\dot y]^T$。对$d\boldsymbol x = \boldsymbol J d\boldsymbol \theta$两边同时除以$dt$，得$\frac{dx}{dt}=\boldsymbol J \frac{d \boldsymbol{\theta}}{dt} \Rightarrow \boldsymbol{\dot x}=\boldsymbol{J \dot\theta} \Rightarrow \boldsymbol v=\boldsymbol{J \omega}$。因此机械手的雅可比矩阵定义为它的操作空间速度与关节空间速度的线性变换。$\boldsymbol{\dot x}$（或$\boldsymbol{v}$）为手爪在操作空间中的广义速度，简称操作速度；$\boldsymbol{\dot \theta}$为关节速度。

机器人的雅可比矩阵描述了机器人关节空间相对操作空间速度的速度的传动比。设$\boldsymbol{x}$为表示机械手末端位姿（位置和姿态）的广义位置矢量，$\boldsymbol{q}$为机械手的关节坐标矢量，若有$n$个关节，则为$n$维矢量。$x=\boldsymbol{x(q)} \Rightarrow \boldsymbol{\dot x}= \sum_{i=1}^6 \sum_{j=1}^n \frac{\partial x_i}{\partial q_j} \dot q_j = \boldsymbol{J(q)\dot q}$，$\boldsymbol{J(q)}$为$i \times j$的矩阵，从而，$\boldsymbol{J}$是$6 \times n$的偏导数矩阵，它的第$i$行第$j$列的元素为

$$
\boldsymbol{J_{ij}(q)}=
\frac{\partial x_i (\boldsymbol{q})}{\partial q_j} \ \ \ \ i=1,2,…,6;j=1,2,…,n
$$

矩阵形式可以表示为

$$
\begin{bmatrix}
\boldsymbol v \\ \boldsymbol w
\end{bmatrix} =
\begin{bmatrix}
J_{11} & J_{12} & \cdots & J_{1n} \\
J_{21} & J_{22} & \cdots & J_{2n} \\
\vdots & \vdots & \ddots & \vdots \\
J_{51} & J_{52} & \cdots & J_{5n} \\
J_{61} & J_{62} & \cdots & J_{6n}
\end{bmatrix}
\begin{bmatrix}
\dot{q}_1 \\
\dot{q}_2 \\
\vdots \\
\dot{q}_{n-1} \\
\dot{q}_n
\end{bmatrix}
$$

机器人雅可比矩阵$\boldsymbol{J}$可写成分块的形式:

$$
\begin{bmatrix}
\boldsymbol v \\ \boldsymbol \omega
\end{bmatrix} =
\begin{bmatrix}
J_{L1} & J_{L2} & \cdots & J_{Ln} \\
J_{A1} & J_{A2} & \cdots & J_{An}
\end{bmatrix}
\begin{bmatrix}
\dot{q}_1 \\
\dot{q}_2 \\
\vdots \\
\dot{q}_n
\end{bmatrix}
$$

于是，手爪的线速度$\boldsymbol v$和角速度$\boldsymbol \omega$即可表示为各个关节速度$\dot{q}_i$的线性函数。$\boldsymbol{v} = \boldsymbol{J}_{L1} \dot{q}_1 + \boldsymbol{J}_{L2} \dot{q}_2 + \cdots + \boldsymbol{J}_{Ln} \dot{q}_n$，$\boldsymbol{\omega} = \boldsymbol{J}_{A1} \dot{q}_1 + \boldsymbol{J}_{A2} \dot{q}_2 + \cdots + \boldsymbol{J}_{An} \dot{q}_n$。

上述 2 自由度的平面机械手的雅可比矩阵$\boldsymbol{J} = \begin{bmatrix} -l_1s_1 - l_2s_{12} & -l_2s_{12} \\ l_1c_1 + l_2c_{12} & l_2c_{12} \end{bmatrix}$，可以看出，$\boldsymbol J$的值随手爪位置的不同而不同，即$\theta_1$和$\theta_2$的改变会导致$\boldsymbol J$的变化。对于关节空间的某些形位，机械手的雅可比矩阵的行列式减小，这些形位称为操作臂（机械手）的奇异形位。当$\theta_2 = 0^\circ$或$\theta_2 = 180^\circ$时，机械手的雅可比矩阵行列式为 0，矩阵的秩为 1，因此处于奇异状态。在奇异形位时，机械手在操作空间的自由度将减少。

只要知道机械手的雅可比矩阵$\boldsymbol J$是满秩的方阵，相应的关节速度即可求出，即$\dot{\boldsymbol{\theta}} = \boldsymbol{J}^{-1} \dot{\boldsymbol{x}}$。上例平面 2 自由度机械手的逆雅可比矩阵$\boldsymbol{J}^{-1} = \frac{1}{l_1l_2s_2} \begin{bmatrix} l_2c_{12} & l_2s_{12} \\ -l_1c_1 - l_2c_{12} & -l_1s_1 - l_2s_{12} \end{bmatrix}$，于是得到与末端速度$\dot{\boldsymbol{x}} = [1, 0]^T$相应的关节速度：$\dot{\theta}_1 = \frac{c_{12}}{l_1s_2}$，$\dot{\theta}_2 = -\frac{c_1}{l_2s_2} - \frac{c_{12}}{l_1s_2}$。显然，当$\theta_2$趋于$0^\circ$（或$180^\circ$）时，机械手接近奇异形位，相应的关节速度将趋于无穷大。

## 四足机器人雅可比矩阵的一般求解方法
对于本书中的四足机器人来说，将一条腿视为一个机械手，足端可达区域即操作空间，腿部的3个关节即关节空间。有4种方法可以用于推导雅可比矩阵，分别为正运动学方法、矢量积法、微分变换法和连杆速度法。这4种方法都是基于连杆空间坐标系求解雅可比矩阵。4种方法中，正运动学方法需要知道各个连杆的齐次变换矩阵，同样地，微分变换法也需要知道各个连杆的齐次变换矩阵。矢量积法求解雅可比矩阵的列矩阵时，在计算过程中是基于基础坐标系进行求解的。连杆速度法表示基于基础坐标系的连杆速度进行变换，计算从连杆线速度和角速度到末端连杆线速度和角速度的变换。

本章利用机器人右后腿的结构示意图，基于**矢量积法**、**微分变换法**和**连杆速度法**来推导机器人的雅可比矩阵，以提升对机器人关节运动速度的理解。

### 基于矢量积法的雅可比矩阵计算方法
#### 矢量积法
矢量积法将每个关节对末端手爪速度的影响表示为雅可比矩阵的一列，因为雅可比矩阵是关节空间的所有关节速度相对操作空间的传递，用此种方法得到的是相对于基坐标系的雅可比矩阵。

矢量积法直接着眼于雅可比矩阵的构造。它基于运动坐标系，来构造末端手爪的线速度和角速度与基坐标系的线性映射，也就是从关节空间速度到操作空间速度的映射：

$$
\begin{bmatrix}
\boldsymbol v \\ \boldsymbol w
\end{bmatrix} =
\boldsymbol J_n(\boldsymbol \theta)\boldsymbol{\dot{\theta}}
$$

式中，$\boldsymbol \theta = [\theta_1, \theta_2, \cdots, \theta_n]^T，\boldsymbol {\dot{\theta}} = [\dot{\theta}_1, \dot{\theta}_2, \cdots, \dot{\theta}_n]^T$。

由上述公式可看出，雅可比矩阵的行数等于操作空间的维数，四足机器人腿末端为6维，所以，其广义速度为6×1的矢量，则雅可比矩阵$\boldsymbol J_n(\boldsymbol \theta)$也为6维；雅可比矩阵的列数等于从基坐标系到末端手爪所包含的关节个数。所以雅可比矩阵的前 3 行表示各个关节到手爪的线速度的传递，后 3 行表示各个关节到末端手爪角速度的传递。而$\boldsymbol J(\boldsymbol \theta)$的每一列表示相应的关节速度，即$\dot{\theta_i}$对末端手爪速度的传递。下面以关节 i 的运动为例，介绍$\boldsymbol J_i(\boldsymbol \theta)$的计算。假设 i 是旋转关节，$\{b\}$为基坐标系。

##### 角速度求解
首先求其相对于自身坐标系的角速度，由于关节围绕轴旋转，所以在x、y轴上无分量，表示为

$$
{}^b_i \boldsymbol R ^i \boldsymbol{\omega}_i =
{}^b_i \boldsymbol R {}^i \boldsymbol z_i \boldsymbol {\dot{\theta}}_i =
{}^b_i \boldsymbol R
\begin{bmatrix}
0 \\
0 \\
1
\end{bmatrix}
\boldsymbol {\dot{\theta}}_i =
{}^b \boldsymbol z_i \boldsymbol {\dot{\theta}}_i
$$

式中，${}^b \boldsymbol z_i$为${}^b_i \boldsymbol R$矩阵的第3列。

##### 线速度求解
旋转关节上的线速度是由该关节上的角速度引起的。以关节 i 为例，设其自身坐标系原点处的矢径为$\boldsymbol {p}^i$，原点处线速度就为角速度$\boldsymbol {\omega}$在矢径$\boldsymbol {p}^i$处引起的线速度，所以

$\boldsymbol {v}_i = \boldsymbol {p}^i \boldsymbol {\omega}$

$\boldsymbol {p}^i = {}^b \boldsymbol z_i \times {}^i \boldsymbol p^b_n$

式中，${}^b \boldsymbol z_i$为 i 关节相对于基坐标系在$z_i$轴方向的旋转变量；$\boldsymbol p^b_n$表示末端手爪坐标系的原点相对于坐标系 i 的位置在基坐标系$\{b\}$的表示：${}^b \boldsymbol z_i = {}^b_i \boldsymbol R {}^i \boldsymbol z_i = {}^b \boldsymbol R \ [0 \ \ 0 \ \ 1]^T$，${}^i \boldsymbol p^b_n = {}^b_i \boldsymbol R {}^i \boldsymbol p_n$中${}^i \boldsymbol p_n$为齐次变换矩阵$^i_n \boldsymbol T$中的第 4 列$[p_x \ \ p_y \ \ p_z]^T$。将式(8)代入式(7)中，得到第 i 个关节的线速度为

$\boldsymbol v = ({}^b \boldsymbol z_i \times {}^i \boldsymbol p^b_n) \boldsymbol{\dot{\theta}}_i$

##### 广义速度求解
综合以上所求得的线速度和角速度，相对于基坐标系广义速度为：

$$
\begin{bmatrix}
\boldsymbol v \\
\boldsymbol \omega
\end{bmatrix}
= \begin{bmatrix}
^b \boldsymbol z_i \times {^{i}\boldsymbol p^b_n} \\
^b \boldsymbol z_i
\end{bmatrix} \boldsymbol {\dot{\theta}}_i
$$

利用雅可比矩阵分块公式，可得到整个雅可比矩阵：

$$
\boldsymbol J(\boldsymbol \theta) = \begin{bmatrix}
^b \boldsymbol z_1 \times {^{1}\boldsymbol p^b_n} & ^b \boldsymbol z_2 \times {^{2}\boldsymbol p^b_n} & \cdots & ^b \boldsymbol z_n \times {^{n}\boldsymbol p^b_n} \\
^b \boldsymbol z_1 & ^b \boldsymbol z_2 & \cdots & ^b \boldsymbol z_n
\end{bmatrix}
$$

上述求得的雅可比矩阵是相对于基坐标系$\{b\}$而言的，有时候会要求手爪绕某一个轴进行控制，则需要得到广义速度在手爪坐标系中的表示，只要在$\boldsymbol v$和$\boldsymbol \omega$前同时乘上从$\{b\}$到$\{n\}$的旋转矩阵$\{^n_b \boldsymbol R\}$即可，有

$$
\begin{bmatrix}
^n\boldsymbol v \\
^n\boldsymbol \omega
\end{bmatrix}
= \begin{bmatrix}
{^n_b\boldsymbol R} & 0 \\
0 & {^n_b\boldsymbol R}
\end{bmatrix}
\begin{bmatrix}
\boldsymbol v \\
\boldsymbol \omega
\end{bmatrix}
$$

将式(6)代入式(9)，得到手爪相对于自身坐标系的广义速度：

$$
\begin{bmatrix}
^n\boldsymbol v \\
^n\boldsymbol \omega
\end{bmatrix}
= \begin{bmatrix}
{^n_b\boldsymbol R} & 0 \\
0 & {^n_b\boldsymbol R}
\end{bmatrix}
\boldsymbol J(\boldsymbol \theta)\boldsymbol{\dot{\theta}}
$$

进而得到两个雅可比矩阵的相互关系：

$$
^T\boldsymbol J(\boldsymbol \theta) = \begin{bmatrix}
{^n_b\boldsymbol R} & 0 \\
0 & {^n_b\boldsymbol R}
\end{bmatrix}
\boldsymbol J(\boldsymbol \theta)
$$

#### 基于矢量积法的四足机器人雅可比矩阵推导
在开始计算之前，根据上文所述的计算方法可知，我们需要计算出${}^b \boldsymbol z_i$、${}^i \boldsymbol p_n$、${}^b_i \boldsymbol R$，将所得值代入公式$\boldsymbol {V}_n = \boldsymbol {J}(\boldsymbol{\theta}) [\dot{\theta}_1 \quad \dot{\theta}_2 \quad \cdots \quad \dot{\theta}_n]^T$，可直接求得末端手爪相对于基坐标系$\{b\}$的雅可比矩阵。（以下基于MD-H对英雄轮腿运动学分析）

1）计算${}^b \boldsymbol z_i$

求各个关节相对于基坐标系的旋转矩阵：

$$
{}^{b}_{0}\boldsymbol{R}

= \begin{bmatrix}
0 & 1 & 0  \\
0 & 0 & -1  \\
-1 & 0 & 0
\end{bmatrix}
$$

${}^{b}_{1}\boldsymbol{R}  = \begin{bmatrix} \sin\theta_1 & \cos\theta_1 & 0  \\ 0 & 0 & -1  \\ -\cos\theta_1 & \sin\theta_1 & 0 \end{bmatrix}$

$$
{}^{b}_{2}\boldsymbol{R}

= \begin{bmatrix}
\sin\left(\theta_1+\theta_2\right) & \cos\left(\theta_1+\theta_2\right) & 0  \\
0 & 0 & -1  \\
-\cos\left(\theta_1+\theta_2\right) & \sin\left(\theta_1+\theta_2\right) & 0
\end{bmatrix}
$$

$$
{}^{b}_{3}\boldsymbol{R}

= \begin{bmatrix}
\sin\left(\theta_1+\theta_2+\theta_3\right) & \cos\left(\theta_1+\theta_2+\theta_3\right) & 0  \\
0 & 0 & -1  \\
-\cos\left(\theta_1+\theta_2+\theta_3\right) & \sin\left(\theta_1+\theta_2+\theta_3\right) & 0
\end{bmatrix}
$$

由此可得到

${}^b \boldsymbol z_0 = [0 \quad -1 \quad 0]^T$、${}^b \boldsymbol z_1 = [0 \quad -1 \quad 0]^T$

${}^b \boldsymbol z_2 = [0 \quad -1 \quad 0]^T$、${}^b \boldsymbol z_3 = [0 \quad -1 \quad 0]^T$

2）计算${}^i \boldsymbol p_n$

求各个关节到末端手爪的变换矩阵

$$
{}^{0}_{3}\boldsymbol{T}

= \begin{bmatrix}
\cos\left(\theta_1+\theta_2+\theta_3\right) & -\sin\left(\theta_1+\theta_2+\theta_3\right) & 0 & L_2\cos\left(\theta_1+\theta_2\right)+L_1\cos\theta_1+h \\
\sin\left(\theta_1+\theta_2+\theta_3\right) & \cos\left(\theta_1+\theta_2+\theta_3\right)\ & 0 & L_2\sin\left(\theta_1+\theta_2\right)+L_1\sin\theta_1 \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

$$
{}^{1}_{3}\boldsymbol{T}

= \begin{bmatrix}
\cos\left(\theta_2+\theta_3\right) & -\sin\left(\theta_2+\theta_3\right) & 0 & L_2\cos\theta_2+L_1 \\
\sin\left(\theta_2+\theta_3\right) & \cos\left(\theta_2+\theta_3\right)\ & 0 & L_2\sin\theta_2 \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

$$
{}^{2}_{3}\boldsymbol{T}

= \begin{bmatrix}
\cos\theta_3 & -\sin\theta_3 & 0 & L_2 \\
\sin\theta_3 & \cos\theta_3\ & 0 & 0 \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

${}^{3}_{3}\boldsymbol{T}  = \begin{bmatrix} 0 & 0 & 0 & 0 \\ 0 & 0 & 0 & 0 \\ 0 & 0 & 0 & 0 \\ 0 & 0 & 0 & 0 \end{bmatrix}$

由此可得到

$$
{}^0 \boldsymbol p_3

= \begin{bmatrix}
L_2\cos\left(\theta_1+\theta_2\right)+L_1\cos\theta_1+h \\
L_2\sin\left(\theta_1+\theta_2\right)+L_1\sin\theta_1 \\
0
\end{bmatrix}
$$

${}^1 \boldsymbol p_3  = \begin{bmatrix} L_2\cos\theta_2+L_1 \\ L_2\sin\theta_2 \\ 0 \end{bmatrix}$

$$
{}^2 \boldsymbol p_3

= \begin{bmatrix}
L_2 \\
0 \\
0
\end{bmatrix}
$$

${}^3 \boldsymbol p_3  = \begin{bmatrix} 0 \\ 0 \\ 0 \end{bmatrix}$

3）计算${}^i \boldsymbol p^b_3$

由上文得${}^i \boldsymbol p^b_n = {}^b_i \boldsymbol R {}^i \boldsymbol p_n$，即${}^i \boldsymbol p^b_4 = {}^b_i \boldsymbol R {}^i \boldsymbol p_4$，所以得到

$$
{}^0 \boldsymbol p^b_3 =
\begin{bmatrix}
L_2\sin\left(\theta_1+\theta_2\right)+L_1\sin\theta_1 \\
0 \\
-L_2\cos\left(\theta_1+\theta_2\right)-L_1\cos\theta_1-h
\end{bmatrix}
$$

${}^1 \boldsymbol p^b_3  = \begin{bmatrix} L_2\sin\left(\theta_1+\theta_2\right)+L_1\sin\theta_1 \\ 0 \\ -L_2\cos\left(\theta_1+\theta_2\right)-L_1\cos\theta_1 \end{bmatrix}$、${}^2 \boldsymbol p^b_3  = \begin{bmatrix} L_2\sin\left(\theta_1+\theta_2\right) \\ 0 \\ -L_2\cos\left(\theta_1+\theta_2\right) \end{bmatrix}$、${}^3 \boldsymbol p^b_3  = \begin{bmatrix} 0 \\ 0 \\ 0 \end{bmatrix}$

4）计算$\boldsymbol {J}(\boldsymbol{\theta})$的每一列

由上文可以得到

$$
\boldsymbol {J}_1(\boldsymbol{\theta})=
\begin{bmatrix}
^b \boldsymbol z_0 \times {^{0}\boldsymbol p^b_3} \\
^b \boldsymbol z_0
\end{bmatrix} =
\begin{bmatrix}
L_2\cos\left(\theta_1+\theta_2\right)+L_1\cos\theta_1+h \\
0 \\
L_2\sin\left(\theta_1+\theta_2\right)+L_1\sin\theta_1 \\
0 \\
-1 \\
0

\end{bmatrix}
$$

$$
\boldsymbol {J}_2(\boldsymbol{\theta})=
\begin{bmatrix}
^b \boldsymbol z_1 \times {^{1}\boldsymbol p^b_3} \\
^b \boldsymbol z_1
\end{bmatrix} =
\begin{bmatrix}
L_2\cos\left(\theta_1+\theta_2\right)+L_1\cos\theta_1 \\
0 \\
L_2\sin\left(\theta_1+\theta_2\right)+L_1\sin\theta_1 \\
0 \\
-1 \\
0

\end{bmatrix}
$$

$$
\boldsymbol {J}_3(\boldsymbol{\theta})=
\begin{bmatrix}
^b \boldsymbol z_2 \times {^{2}\boldsymbol p^b_3} \\
^b \boldsymbol z_2
\end{bmatrix} =
\begin{bmatrix}
L_2\cos\left(\theta_1+\theta_2\right) \\
0 \\
L_2\sin\left(\theta_1+\theta_2\right) \\
0 \\
-1 \\
0

\end{bmatrix}
$$

$$
\boldsymbol {J}_4(\boldsymbol{\theta})=
\begin{bmatrix}
^b \boldsymbol z_3 \times {^{3}\boldsymbol p^b_3} \\
^b \boldsymbol z_3
\end{bmatrix} =
\begin{bmatrix}
0 \\
0 \\
0 \\
0 \\
-1 \\
0

\end{bmatrix}
$$

综上所述，由式$(9)$的表示形式，最后可以得到相对于基坐标系$\{b\}$的雅可比矩阵$\boldsymbol {J}(\boldsymbol{q}) = [\boldsymbol {J}_1(\boldsymbol{q}),\boldsymbol {J}_2(\boldsymbol{q}),\boldsymbol {J}_3(\boldsymbol{q}),\boldsymbol {J}_4(\boldsymbol{q})]$。

#### 基于微分变换法的雅可比矩阵计算方法
##### 微分变换法

![图 3](https://cdn.nlark.com/yuque/0/2024/png/39231470/1731413410255-f8667d34-c75e-4612-8ea0-4aefe31f98f2.png)

##### 基于微分变换法的四足机器人雅可比矩阵推导

## 参考资料
[阅读器](https://wqbook.wqxuetang.com/deep/read/pdf?bid=3248056)
