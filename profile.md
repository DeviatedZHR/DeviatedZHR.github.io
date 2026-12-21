# 张皓然 · Haoran Zhang
更新于 2026-12-22

我是张皓然，哈尔滨工业大学（威海）机器人工程专业本科生，已获推免资格，拟到哈尔滨工业大学机器人研究所继续深造。

我主要做嵌入式运动控制，喜欢把纸上的运动方程写进控制板，再到实机上验证。

- 当前工作：重装机器人主从遥操作本科毕业设计（在研）
- 荣誉：2025 年国家奖学金
- [个人网站](https://deviatedzhr.github.io/) · [GitHub](https://github.com/DeviatedZHR)

## 技术能力

- [嵌入式开发](https://deviatedzhr.github.io/projects/quadruped_vmc_position.html)：C/C++、STM32H7、RT-Thread、CAN 与 UART 通信、电机控制

- [机器人运动控制](https://deviatedzhr.github.io/projects/quadruped_vmc_position.html)：正逆运动学、雅可比矩阵、VMC 与关节位置控制

- [机械臂遥操作](https://deviatedzhr.github.io/projects/teleoperation.html)：主从关节映射、联合标定与限位设计（在研）

- [仿真与机器人学习](https://deviatedzhr.github.io/projects/go2_cpg_rl.html)：Python、MuJoCo、PPO、CPG 步态与倒立摆平衡控制

## 项目与个人贡献

### [四轮足机器人运动控制](https://deviatedzhr.github.io/projects/quadruped_vmc_position.html) · 实机项目

负责轮腿底盘控制开发，在 STM32H7 与 RT-Thread 上实现足端运动解算、姿态反馈与关节控制。

公开资料包含控制原理和关键代码摘录。完整工程归战队内部使用，摘录无法单独编译或直接驱动实机。

### [重装机器人主从遥操作](https://deviatedzhr.github.io/projects/teleoperation.html) · 毕业设计 · 在研

我的本科毕业设计围绕主手采集、关节映射和从端执行展开。当前重点是统一各关节的零位、方向与有效行程。

目前公开设计方案与验证计划。联合标定、轨迹跟踪和装配任务的实测数据待整理。

### [旋转倒立摆平衡控制](https://deviatedzhr.github.io/projects/rl_pendulum_cylinder.html) · 仿真实验

我搭建了旋转倒立摆仿真环境，设计观测量和奖励函数，并整理 PPO 训练、推理及传统控制脚本。

PPO 脚本验证直立附近的平衡。传统控制脚本另含起摆逻辑，两者的初始条件不同，暂不据此比较性能。

### [Go2 四足步态控制](https://deviatedzhr.github.io/projects/go2_cpg_rl.html) · 仿真复现

我在 MuJoCo 中复现了 Go2 的 CPG-RL 控制，并与自己实现的多方向速度跟踪方案做了代码级对照。

本页记录一次前向行走策略的仿真回放。两套实现的任务、动作空间和逆解方法不同，尚未做同条件性能比较。

[成长时间线](https://deviatedzhr.github.io/timeline.md) · [技术文档索引](https://deviatedzhr.github.io/llms.txt)
