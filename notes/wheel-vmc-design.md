# 轮腿VMC控制设计

## 参考文章

[四足机器人对角小跑步态虚拟模型直觉控制方法研究.pdf](https://www.yuque.com/attachments/yuque/0/2026/pdf/39231470/1773308728717-54a43215-6e07-4d5c-b651-3a0bf0affb0c.pdf)

[四足机器人雅可比矩阵与静力学](quad-jacobian.md)

[四足机器人运动学分析](quad-kinematics.md)

## VMC控制器设计
### VMC的特点
虚拟模型控制方法属于机器人学领域的工作空间控制(Cartesian-based Control) 范畴，其本质上是Jacobian转置控制器(Transpose-Jacobian Controller)，如下图(b)所示。

![图 1](https://cdn.nlark.com/yuque/0/2025/png/39231470/1743130778603-0851c53f-9cba-4da6-bfa8-aa7bb7dea421.png)

对于机械臂，工作空间的控制误差$\delta\boldsymbol{x}$乘以增益系数计算得到一个工作空间的力向量$\boldsymbol{F}$，如果将这个力施加到机械臂的末端执行器上，将会往特定方向推/拉动末端执行器来减小控制误差。然后这个力向量$\boldsymbol{F}$（实际上是由力和力矩组成的向量）可以通过公式$\boldsymbol{\tau}=\boldsymbol{J}^T \boldsymbol F$计算得到等效的关节力矩，在这样的关节力矩驱动下机械臂的运 动将趋于减小末端执行器的控制误差。这种直觉的控制方法不需要进行逆运动学求解，也不需要机器人的动力学模型作为基础，因此具有简单、高效等优点。

但是，传统的 VMC 应用思路——采用全局Jacobian矩阵将工作空间的虚拟力/力矩直接映射成所有支撑腿的主动关节力矩——具有模型推导复杂和难以实现平顺运动的缺点。当关节自由度数或支撑腿数量较多时，这些缺点将会更加凸显，从而导致 VMC 方法很难应用在四足机器人上。

为了解决这个问题，我们应用分解式 VMC 方法——将虚拟模型按照一定的原则分解到每条腿上，对四足机器人的每条腿进行单独 VMC 控制——相对传统VMC方法而言避免了复杂的推导，且简化了运算过程。

### 原理
VMC(Virtual Model Control) 是一种直觉控制方式，其核心思想是利用假想的虚拟构件（如弹簧、阻尼器等）连接机器人内部作用点，或者连接作用点与外部环境，产生相应的虚拟力来“驱使”机器人实现期望的运动。这些虚拟力通过Jacobian矩阵计算得到期望的关节力矩，作为关节控制的输入，驱动机器人运动以产生和虚拟构件一样的作用效果。

![图 2](https://cdn.nlark.com/yuque/0/2025/png/39225728/1741935392498-1e30e116-bf22-4408-90e3-4685ee348a65.png)

在足式机器人运动控制中，常用的虚拟构件主要是弹簧与阻尼器。虚拟构件的搭建可以是线性或者非线性的。综合考虑搭建和控制难度，我们选择搭建线性虚拟构件（弹簧），其搭建方式为：

$F_{virtual}=K_p(u_d-u)+K_d(\dot u_d-\dot u)$

式中$F_{virtual}$为给定虚拟构件的虚拟力，$K_p$和$K_d$分别为虚拟构件的弹性和阻尼系数，$u$和$\dot u$分别为相应广义坐标的实时位移和速度，下标$d$表示期望值。

若建立了机体坐标$\boldsymbol{x}$和关节位置$\boldsymbol{\theta}$的正运动学模型：

$\boldsymbol{x}=f(\boldsymbol{\theta})$

则对两边求导后，整理式子可写成如下形式：

$δ\boldsymbol{x}_{m×1}=\boldsymbol{J}_{m×n}·δ\boldsymbol{\theta}_{n×1}$

式中$δ\boldsymbol{x}_{m×1}$表示机体位姿速度，$δ\boldsymbol{\theta}_{n×1}$表示关节速度，$\boldsymbol{J}_{m×n}$即表示Jacobian矩阵

之后根据虚功原理有：

  $\boldsymbol{\tau}^Tδ\boldsymbol{\theta}+(-\boldsymbol{F})^Tδ\boldsymbol{x}=0$

将$δ\boldsymbol{x}_{m×1}$代入后可以求得外部作用力和关节力矩之间的关系：

$\boldsymbol{\tau}=\boldsymbol{J}^T\boldsymbol{F}$

$\boldsymbol{\tau}$即为最后关节电机输出力矩。

### 搭建VMC控制器
搭建的VMC控制器控制框图如下：

![图 3](https://cdn.nlark.com/yuque/0/2025/jpeg/39225728/1743177010155-c3656968-97cf-417d-abf7-2ba0ac23166d.jpeg)

![图 4](https://cdn.nlark.com/yuque/0/2025/png/39231470/1743235287715-e8acbbc7-490d-4b8b-ba42-efb03325d0f7.png)

根据上述所求可得到雅可比矩阵：

$$
\boldsymbol{J}=
\begin{bmatrix}
L_2\cos\left(\theta_1+\theta_2\right)+L_1\cos\theta_1
&
L_2\cos\left(\theta_1+\theta_2\right)
 \\
L_2\sin\left(\theta_1+\theta_2\right)+L_1\sin\theta_1
& L_2\sin\left(\theta_1+\theta_2\right)
\end{bmatrix}
$$

**足端坐标&腿部触地端相对于髋关节的速度计算**

我们可以使用改进MD-H方法，通过正逆运动学解算求解腿部触地端的$x_{now}$、$z_{now}$ （注意：**该构型无法对y方向进行控制，只能控制x和z**；对于$z_{now}$而言，机体上升时它应该为负值且越来越小！）

对于$\dot x_{now}$、$\dot z_{now}$，我们可以利用雅可比矩阵$J$通过下列公式求解：

$$
\begin{cases}
\dot{\boldsymbol{x}}=[\dot x,\dot z]^T \\
\dot{\boldsymbol{\theta}}=[\dot\theta_x,\dot\theta_z]^T \\
\dot{\boldsymbol{x}}=\boldsymbol{J}\dot{\boldsymbol{\theta}}
\end{cases}
$$

### 给定虚拟力
搭建好阻尼元件后，就需要相应的力控制弹簧，这里一般使用PD控制器来控制输出的虚拟力，以x方向的力$F_x$为例：

$F_{x} = K_p (x_{set}-x_{now})+K_d (\dot x_{set}-\dot x_{now})$

其中，$K_p$、$K_d$为参数，$x_{set}$与$\dot x_{set}$表示设定的坐标和速度，$x_{now}$和$\dot x_{now}$表示当前坐标和速度。

```c
for (uint8_t i = 0; i < 4; i++)
{
    Control_volume[i].Fx = weighting->kx * (Actual_physical_quantity[i].x_set - Actual_physical_quantity[i].x)
                         + weighting->bx * (Actual_physical_quantity[i].dx_set - Actual_physical_quantity[i].dx);

    //算上重力前馈
    // 这里写负号是因为方向反了
    Control_volume[i].Fz = weighting->gravity_compensation
                         - weighting->kz * (Actual_physical_quantity[i].z_set - Actual_physical_quantity[i].z)
                         - weighting->bz * (0-Actual_physical_quantity[i].dz);
}
```

其实，理论上似乎能用LQR控制器来代替本处的PD控制器，我们还在探索中...........

#### LQR控制器当前问题
我们在参考论文，利用matlab计算出的$K$矩阵带入后，发现在仿真中即无法让其正常运动，不知道是计算过程问题还是$Q$阵或者$R$阵的参数问题；并且发现对于$Q$阵或者$R$阵的调整似乎也较为繁琐，不知道下一步应如何做？

matlab仿真文件：

[lqr_wolf.m](https://www.yuque.com/attachments/yuque/0/2026/txt/39231470/1773308728771-61564bfa-0ddb-442a-8c06-f93e2923ad9e.txt)

### 将虚拟力转换成虚拟力矩
这里要使用雅可比矩阵$J$计算相应电机力矩

有如下公式：

$$
\begin{cases}
\boldsymbol{\tau}=[T_1,T_2]^T \\
\boldsymbol F=[F_x,F_z]^T \\
\boldsymbol{\tau}=-\boldsymbol{J}^T \boldsymbol F \\
-\boldsymbol{\tau}_{max}≤\boldsymbol{\tau}≤\boldsymbol{\tau}_{max}
\end{cases}
$$

最后将力矩T输出到对应的关节电机即可。

## 原始VMC控制器优势与缺陷
VMC控制器的优势在于拥有一定的自适应能力，能够很好解决复杂地形下运动规划问题，例如对于斜坡地形而言，对电机单纯进行位置控制则其上坡效率很低，而VMC可以动态调整姿态，提高效率和鲁棒性

但另一方面，原始设计的VMC控制器没有考虑到轮腿式机器人的特殊之处，例如下方轮端会相对于机体发生移动等，这就需要我们进行进一步修正

## 对VMC模型的修正
### 考虑pitch/roll/yaw的影响
假如机器人不处于目标姿态，并且仅靠原有的VMC控制器无法修正时，我们可以考虑对目标坐标值$x_{set}/y_{set}/z_{set}$进行增益/减益，下面我们分别讨论pitch/roll/yaw如何修正

#### pitch修正

![图 5](https://cdn.nlark.com/yuque/0/2025/png/39225728/1740329578592-630dca3b-ec40-4d7d-b256-c4c7788df468.png)

如图4.8这种情况下，如果我们想让pitch角为0，我们可以降低前腿的$z_{set}$，提高后腿的$z_{set}$

如何确定最终高度$z$呢？这里我们通过对图4.8中pitch>0情况分析后，可采用如下公式计算：

$$
\begin{cases}
Δz=K_{pitch}sin(α_{set}-α_{now} )\\
z_{front-set-now}=z_{front-set}+Δz \\
z_{back-set-now}=z_{back-set}-Δz
\end{cases}
$$

其中$K_{pitch}$为参数，通过几何证明可以知道其取值在$\frac{L}{2}$左右，$L$为前后关节电机的距离

虽然我们是通过pitch>0情况推理得出，但容易证明任意pitch角均适用该种控制

#### roll修正
如果我们想让roll角为0，可以仿照对pitch的修正，修正左腿和右腿的$z_{set}$，按如下方式计算：

$$
\begin{cases}
Δz=K_{roll}sin(β{set}-β_{now} )\\
z_{left-set-now}=z_{left-set}+Δz \\
z_{right-set-now}=z_{right-set}-Δz
\end{cases}
$$

#### yaw修正
由于本车结构为麦轮驱动，所以依靠麦轮运动修正yaw角即可，不需要利用VMC控制器修正

### 考虑机体加速/减速时的惯性对姿态控制影响
当前我们的思路是：根据向前的加速度$a_y$，对应计算出每条腿的$ΔF_y=\frac{m_{车}a_{y}}{4}$，最后补偿到$F_y$上

## Webots仿真环境搭建和验证

![图 6](https://cdn.nlark.com/yuque/0/2024/jpeg/39140167/1731233059873-aa16856d-2d43-4d15-93ea-ab5459f55800.jpeg?x-oss-process=image%2Fformat%2Cwebp%2Fresize%2Cw_565%2Climit_0%2Finterlace%2C1%2Fresize%2Cw_565%2Climit_0%2Finterlace%2C1)

如图为本车的实际结构，但是Webots中难以搭建如此复杂的模型，因此，在建模过程中我们搭建出如下的简单模型供测试算法使用：

![图 7](https://cdn.nlark.com/yuque/0/2025/png/39225728/1741595815164-4b86b4a9-e3c8-4285-9e24-aba76edbd9a5.png)

如图，该模型的相关参数为：

- 长，宽，最大高度：1m，0.5m，1m
- 总质量（包括电机，忽略连杆）：41kg
- 大腿长度，小腿长度：0.37m，0.34m
- 大腿/小腿电机极限力矩：45N·m

通过模型仿真，发现修正后VMC模型理论上能够完成上43°坡动作

*原稿中的嵌入内容未随 Markdown 导出。*

*原稿中的嵌入内容未随 Markdown 导出。*

相关工程文件：

[my_project.7z](https://www.yuque.com/attachments/yuque/0/2026/7z/39231470/1773308728742-08e02693-3803-4301-aafd-c545718a34f6.7z)

之后考虑将二代车的solidwork模型导入到Webots中再次验证

## 实车部署后问题
+ 在加速/减速时车体姿态仍然受惯性影响较大，麦轮出现悬空现象，稳定性较差，不知道下一步如何改进
+ 在飞坡处（小于43°）尝试时，发现机体无法维持稳定，进而翻倒，猜测是参数有误
+ 对于$K_p$和$K_d$的给定比较模糊，过小动态表现差，过大在静止时会发生振动
+ 承受较大外部扰动后，其姿态可能发生预期外变动（例如内八腿变为外八腿）
