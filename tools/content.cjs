// Public facts only. Run npm run build after editing.
const bio = '我是张皓然，哈尔滨工业大学（威海）机器人工程专业本科生，已获推免资格，拟到哈尔滨工业大学机器人研究所继续深造。'
const focus = '我主要做嵌入式运动控制，喜欢把纸上的运动方程写进控制板，再到实机上验证。'
const timeline = [
  ['2026.09 至今','主从遥操作与推免','开展重装机器人主从遥操作毕业设计，拟于 2027 年进入哈尔滨工业大学机器人研究所。'],
  ['2026.05','RoboMaster 北部赛区','哈尔滨工业大学（威海）HERO 战队获北部赛区季军。'],
  ['2026.02','南京大学具身智能冬令营','参与 LaViRA 视觉语言导航框架复现，负责多模态模型调用和导航流程分析，所在小组获优秀小组。'],
  ['2025','轮腿底盘与电控','参与 HERO 战队机器人研发和比赛，负责轮腿底盘运动控制相关工作。'],
  ['2024.10','加入 HERO 战队','参与电控研发，担任英雄机器人组组长，推进轮腿底盘控制开发。'],
  ['2023.09','哈尔滨工业大学（威海）','就读海洋工程学院机器人工程专业，学习机构学、机电系统控制和机器人运动学。']
]
const projects = [
  {id:'wheel',page:'quadruped_vmc_position',title:'四轮足机器人运动控制',en:'Wheel-legged robot',stage:'实机项目',tags:['STM32H7','RT-Thread','VMC'],
    summary:'在同一套轮腿底盘上，按运动模式切换关节位置控制和虚拟模型控制。',role:'负责轮腿底盘控制开发，在 STM32H7 与 RT-Thread 上实现足端运动解算、姿态反馈与关节控制。',steps:[
    ['状态采集','读取 IMU、关节角和角速度，计算足端位置与速度。'],
    ['模式调度','按运动状态选择位置目标或虚拟力，分开处理轮毂速度与腿部关节指令。'],
    ['关节输出','位置模式跟踪目标角度，VMC 模式将足端力映射为关节力矩。']],
    limit:'公开资料包含控制原理和关键代码摘录。完整工程归战队内部使用，摘录无法单独编译或直接驱动实机。'},
  {id:'arm',page:'teleoperation',title:'重装机器人主从遥操作',en:'Manipulator teleoperation',stage:'毕业设计 · 在研',tags:['主从映射','关节标定','STM32H7'],
    summary:'用主手关节角驱动从端机械臂，研究取放和装配任务中的标定、跟随与安全限位。',role:'我的本科毕业设计围绕主手采集、关节映射和从端执行展开。当前重点是统一各关节的零位、方向与有效行程。',steps:[
    ['主手采集','采集编码器数据，记录零位偏置与旋转方向，检查关节行程。'],
    ['关节映射','根据标定参数将主手角度换算为从端目标，约束速度和关节范围。'],
    ['执行与反馈','计划先用 RS232 做桌面联调，核对期望角、反馈角与通信异常时的响应。']],
    limit:'目前公开设计方案与验证计划。联合标定、轨迹跟踪和装配任务的实测数据待整理。'},
  {id:'pendulum',page:'rl_pendulum_cylinder',title:'旋转倒立摆平衡控制',en:'Rotary inverted pendulum',stage:'仿真实验',tags:['MuJoCo','PPO','Python'],
    summary:'在 MuJoCo 里训练旋臂平衡策略，观察摆角、旋臂漂移和动作变化之间的关系。',role:'我搭建了旋转倒立摆仿真环境，设计观测量和奖励函数，并整理 PPO 训练、推理及传统控制脚本。',steps:[
    ['建模','电机驱动水平旋臂，摆杆绕被动关节转动。圆柱体是固定基座。'],
    ['训练','用摆角的正余弦、旋臂角度和两个角速度构造观测，策略输出旋臂力矩指令。'],
    ['验证','默认演示从直立附近的小扰动开始。使用 --no-demo-mode 可切换至训练时的初始范围。']],
    limit:'PPO 脚本验证直立附近的平衡。传统控制脚本另含起摆逻辑，两者的初始条件不同，暂不据此比较性能。'},
  {id:'go2',page:'go2_cpg_rl',title:'Go2 四足步态控制',en:'CPG-RL / Unitree Go2',stage:'仿真复现',tags:['CPG-RL','MuJoCo','PPO'],
    summary:'用 PPO 调节四条腿的节律与步幅，在 MuJoCo 中观察对角小跑的前进与侧偏。',role:'我在 MuJoCo 中复现了 Go2 的 CPG-RL 控制，并与自己实现的多方向速度跟踪方案做了代码级对照。',steps:[
    ['策略调制','每 10 ms 读取 42 维观测，输出四组振幅参数与角速度。'],
    ['足端轨迹','四个 Hopf 振子通过相位耦合维持对角小跑节律，生成足端参考位置。'],
    ['关节跟踪','每 2 ms 求解一次平面逆运动学，由 PD 控制器计算 12 个关节的力矩。']],
    limit:'本页记录一次前向行走策略的仿真回放。两套实现的任务、动作空间和逆解方法不同，尚未做同条件性能比较。'}
]
projects.forEach(p=>p.url='projects/'+p.page+'.html')
const skills=[
 ['嵌入式开发','C/C++、STM32H7、RT-Thread、CAN 与 UART 通信、电机控制',0],
 ['机器人运动控制','正逆运动学、雅可比矩阵、VMC 与关节位置控制',0],
 ['机械臂遥操作','主从关节映射、联合标定与限位设计（在研）',1],
 ['仿真与机器人学习','Python、MuJoCo、PPO、CPG 步态与倒立摆平衡控制',3]
]
const docs = [
 ['overview','轮腿机器人控制概览','README','控制架构','STM32H7'],
 ['architecture','实时控制系统架构','01_architecture','控制架构','RT-Thread'],
 ['vmc','虚拟模型控制与雅可比映射','02_VMC','控制算法','VMC'],
 ['position','关节位置控制','03_position_control','控制算法','E-MIT'],
 ['kinematics','轮腿与麦轮运动学','04_kinematics','控制算法','运动学'],
 ['modes','底盘运动模式','05_motion_modes','控制架构','FootPack'],
 ['ppo','旋转倒立摆强化学习详解','RL_强化学习详解','机器人学习','PPO']
].map(([id,title,file,group,tag],i)=>({id,title,group,tags:[tag,i===6?'MuJoCo':'四轮足'],project:i===6?2:0,path:'files/'+(i===6?'rl_pendulum_cylinder':'quadruped_vmc_position')+'/'+file+'.md'}))
docs.push(
  {id:'go2-cpg',title:'Go2 四足步态控制与 CPG-RL 复现',group:'机器人学习',tags:['CPG-RL','Go2','PPO'],project:3,path:'files/go2/cpg-rl.md',date:'2026.12'},
  ...[
    ['rm-full-scheme','完整形态技术方案','HERO','RMUC 2025'],
    ['wheel-vmc-design','轮腿 VMC 控制设计','VMC','Webots'],
    ['quad-kinematics','四足机器人运动学分析','运动学','MD-H'],
    ['quad-jacobian','四足机器人雅可比矩阵静力学','雅可比','静力学'],
    ['quad-dynamics','四足机器人动力学分析','动力学','拉格朗日'],
    ['rm-induction-first-stage','电控软件新生第一阶段适应性任务','RT-Thread','CAN'],
    ['rm-induction-cubemx-git','CubeMX + Git 入门考核','CubeMX','IMU']
  ].map(([id,title,...tags])=>({id,title,tags,group:id==='rm-full-scheme'||id==='wheel-vmc-design'?'HERO 技术方案':id.startsWith('rm-')?'电控培训':'四足机器人',project:0,path:'notes/'+id+'.md',date:'2026.12'}))
)
module.exports={bio,focus,timeline,skills,projects,docs,award:'2025 年国家奖学金',date:'2026-12-22',base:'https://deviatedzhr.github.io/'}
