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
  {id:'pendulum',page:'rl_pendulum_cylinder',title:'旋转倒立摆平衡控制',en:'Rotary inverted pendulum',stage:'仿真实验',tags:['MuJoCo','PPO','LQR'],
    summary:'用 LQR 示范训练 PPO，观察摆杆在两次反向扰动后如何回正，并对照原策略。',role:'摆杆回到竖直时，旋臂可能还在漂移。这个实验同时检查摆杆和旋臂的位置，并比较原 PPO、重新训练的 PPO 和 LQR。',steps:[
    ['检查模型','原模型的基座与旋臂在铰接处重叠约 2 cm。修订版关闭基座的碰撞响应，保留质量、惯量和关节阻尼。'],
    ['学习控制增量','用离散 LQR 的力矩增量初始化策略，再执行 49,152 步 PPO 训练。测试时由网络独立控制，不调用 LQR。'],
    ['限制输出','每 50 ms 更新一次，峰值仍限于 ±12 N·m。每次允许的力矩变化从 0.288 提至 3 N·m，需要更快的执行器。']],
    limit:'验证范围是直立附近的平衡和回正。测试不包含下垂起摆、传感器噪声或实机验证。'},
  {id:'go2',page:'go2_cpg_rl',title:'Go2 四足步态控制',en:'CPG-RL / Unitree Go2',stage:'仿真复现',tags:['CPG-RL','MuJoCo','PPO'],
    summary:'让 Go2 沿直线小跑。在 15 组仿真中比较原策略、航向纠偏和增大步幅的效果。',role:'原策略能向前跑，却会逐渐偏离直线。保留 PPO 权重，在足端轨迹上加入左右步幅差，比较直线精度和前进距离。',steps:[
    ['节律生成','原 PPO 每 10 ms 读取 42 维观测，调节四个 Hopf 振子的振幅与角速度。对角腿按小跑节律耦合。'],
    ['左右纠偏','根据横向偏差、偏航角和机身绕 z 轴的角速度调节左右腿的纵向步幅，单侧修正不超过 30%。'],
    ['关节跟踪','每 2 ms 运行一次逆运动学与关节 PD。保持原关节增益和力矩范围，单独比较步幅尺度 0.11 m 和 0.12 m。']],
    limit:'仅在 MuJoCo 平地模型上验证 6 秒直线运动。反馈直接读取仿真状态，尚未测试定位误差、复杂地形或实机。'}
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
