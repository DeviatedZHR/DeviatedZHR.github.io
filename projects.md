# 项目与个人贡献



### [四轮足机器人运动控制](https://deviatedzhr.github.io/projects/quadruped_vmc_position.html) · 实机项目

负责轮腿底盘控制开发，在 STM32H7 与 RT-Thread 上实现足端运动解算、姿态反馈与关节控制。

公开资料包含控制原理和关键代码摘录。完整工程归战队内部使用，摘录无法单独编译或直接驱动实机。

### [重装机器人主从遥操作](https://deviatedzhr.github.io/projects/teleoperation.html) · 毕业设计 · 在研

我的本科毕业设计围绕主手采集、关节映射和从端执行展开。当前重点是统一各关节的零位、方向与有效行程。

目前公开设计方案与验证计划。联合标定、轨迹跟踪和装配任务的实测数据待整理。

### [旋转倒立摆平衡控制](https://deviatedzhr.github.io/projects/rl_pendulum_cylinder.html) · 仿真实验

摆杆回到竖直时，旋臂可能还在漂移。这个实验同时检查摆杆和旋臂的位置，并比较原 PPO、重新训练的 PPO 和 LQR。

验证范围是直立附近的平衡和回正。测试不包含下垂起摆、传感器噪声或实机验证。

### [Go2 四足步态控制](https://deviatedzhr.github.io/projects/go2_cpg_rl.html) · 仿真复现

原策略能向前跑，却会逐渐偏离直线。保留 PPO 权重，在足端轨迹上加入左右步幅差，比较直线精度和前进距离。

仅在 MuJoCo 平地模型上验证 6 秒直线运动。反馈直接读取仿真状态，尚未测试定位误差、复杂地形或实机。

[成长时间线](https://deviatedzhr.github.io/timeline.md) · [技术文档索引](https://deviatedzhr.github.io/llms.txt)
