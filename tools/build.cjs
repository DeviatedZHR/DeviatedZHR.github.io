const fs=require('node:fs')
const path=require('node:path')
const {projects,docs,bio,focus,skills,timeline,date,award,base}=require('./content.cjs')
const external=require('./external.cjs')
const matches=require('./matches.json')
const robot=require('../assets/leg.js')
const {render}=require('./markdown.cjs')
const pages=[]
function write(file,value){
  fs.mkdirSync(path.dirname(file),{recursive:true})
  fs.writeFileSync(file,value.trim().replace(/\r\n/g,'\n').replace(/[ \t]+$/gm,'')+'\n')
}
const esc=s=>s.replaceAll('&','&amp;').replaceAll('<','&lt;').replaceAll('>','&gt;').replaceAll('"','&quot;')
const gh='https://github.com/DeviatedZHR'
const nav=[['index','首页'],['projects','项目'],['notes','笔记'],['blog','博客'],['about','关于'],['cv','简历']]
const icon='<svg width="17" height="17" viewBox="0 0 20 20" fill="none" stroke="currentColor" stroke-width="1.6" aria-hidden="true"><path d="M3 10h14m-6-6 6 6-6 6"/></svg>'
const button=(href,title,cls='')=>`<a class="button ${cls}" href="${href}">${title} ${icon}</a>`
const tags=items=>`<div class="tags">${items.map(t=>`<span>${t}</span>`).join('')}</div>`
const head=(en,title,lead='')=>`<div class="intro"><small>${en}</small><h1>${title}</h1>${lead?`<p>${lead}</p>`:''}</div>`
const section=(title,href='',label='')=>`<div class="heading"><h2>${title}</h2>${href?`<a href="${href}">${label} ${icon}</a>`:''}</div>`
const row=(link,title,text,meta='')=>`<a class="row" href="${link}"><div>${meta?`<small>${meta}</small>`:''}<h3>${title}</h3><p>${text}</p></div>${icon}</a>`
function page(file,title,active,main,extra=''){
  const root=file.includes('/')?'../':''
  const url=base+file.replace(/^index\.html$/,'')
  pages.push(url)
  write(file,`<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>${title} · Haoran Zhang</title>
<meta name="description" content="${title} · 张皓然的机器人运动控制、嵌入式开发与仿真实验笔记">
<link rel="canonical" href="${url}">
<link rel="alternate" type="application/rss+xml" title="DeviatedZHR" href="${root}feed.xml">
<link rel="icon" href="${root}img/avatar.png">
<link rel="stylesheet" href="${root}css/style.css">
<script>try{if(localStorage.getItem('dzhr-theme')==='light') document.documentElement.dataset.theme='light'}catch{}</script>
<script defer src="${root}assets/site.js"></script>
</head>
<body id="top" class="${active}">
<header><nav aria-label="主导航">
<a class="brand" href="${root}index.html"><img src="${root}img/avatar.png" width="36" height="36" alt="">DeviatedZHR</a>
<div class="links">${nav.map(([id,t])=>`<a href="${root}${id}.html"${active===id?' aria-current="page"':''}>${t}</a>`).join('')}</div>
<button id="theme" aria-label="切换明暗主题" title="切换明暗主题"><svg width="19" height="19" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.6"><circle cx="12" cy="12" r="4"/><path d="M12 1v4m0 14v4M1 12h4m14 0h4M4 4l3 3m10 10 3 3M4 20l3-3M17 7l3-3"/></svg></button>
</nav></header>
<main>${main}</main>
<footer><span>© 2026 张皓然 · Haoran Zhang</span><a href="${gh}">GitHub ↗</a><a href="${root}profile.md">公开档案</a><a href="${root}feed.xml">RSS</a><a href="#top">回到顶部 ↑</a></footer>
${extra}</body></html>`)
}
const [wheel,arm,pend,go2]=projects
const order=[wheel,arm,go2,pend]
const featured=order.map((p,i)=>`<a class="card ${p.id}" href="${p.url}"><small>0${i+1} &nbsp; / &nbsp; ${p.stage} ${icon}</small><h3>${p.title}</h3><p>${p.summary}</p>${tags(p.tags)}</a>`).join('')
const projectsGrid=`<div class="grid portfolio">${featured}</div>`
const figure=`<figure><div id="model">${robot()}</div><figcaption><span>轮腿机构示意</span><label for="height">髋轴高度</label><input type="range" id="height" min="220" max="330" value="268" step="1"><output for="height" id="mm">268 mm</output></figcaption></figure>`
const legScript='<script src="assets/leg.js"></script>'
page('index.html','张皓然 · 机器人运动控制','index',`
<section class="hero"><div><small class="kicker">ROBOTICS &nbsp; / &nbsp; MOTION CONTROL</small>
<h1>张皓然 <span>Haoran Zhang</span></h1>
<p class="school">哈尔滨工业大学（威海） · 机器人工程本科</p>
<p>${focus}目前正在做重装机器人主从遥操作的毕业设计。</p>
<div class="actions">${button(wheel.url,'查看轮腿项目','primary')}${button('cv.html','个人简历')}</div>
</div>${figure}</section>
${section('代表项目','projects.html','全部项目') }${projectsGrid}
<div class="columns"><section>${section('最近更新','blog.html','阅读博客')}
${row('blog.html#switch','从足端力到电机指令','为什么看完雅可比矩阵，还要回到电机驱动层？',date)}
${row(go2.url,go2.title,'查看 6 秒策略回放与机身位移曲线。',date)}</section>
<section>${section('技术笔记','notes.html','进入知识库')}
${row('notes.html#note=vmc',docs[2].title,'从虚拟弹簧、阻尼到关节力矩。')}
${row('notes.html#note=ppo',docs[6].title,'观测、奖励设计与策略推理。')}</section></div>`,legScript)

const team='https://space.bilibili.com/208915710'
page('projects.html','项目作品集','projects',head('Projects','机器人项目','轮腿底盘、机械臂遥操作与 MuJoCo 控制实验。')+projectsGrid+
`<section id="hero" class="team-overview">
<div class="team-lead">
  <img src="img/hero-field.jpg" alt="RoboMaster 场地上的机器人与基地，来自 HERO 战队介绍">
  <div><small>RoboMaster / HIT Weihai</small><h2>HERO 竞技机器人队</h2>
  <p>哈尔滨工业大学（威海）HERO 战队成立于 2015 年。机械、视觉、电控和赛务四个组协作，开发步兵、英雄、工程等不同兵种的机器人。</p>
  <h3>我的工作 · 2025 赛季</h3>
  <p>担任英雄机器人组组长，前期负责轮腿底盘控制，后期参与常规底盘维护、运动参数整定和赛场联调。</p></div>
</div>
<div class="results"><div><small>2025 · 东部分区赛</small><strong>亚军</strong></div><div><small>2025 · 全国赛</small><strong>全国二等奖</strong></div><div><small>2026 · 北部分区赛</small><strong>季军</strong></div></div>
<div class="columns"><section>${section('电控与培训')}
${row('notes.html#note=wheel-vmc-design','轮腿 VMC 控制设计','从建模到 Webots 仿真与实车部署')}
${row(wheel.url,'轮腿底盘开发','控制架构、虚拟模型控制与代码摘录')}
${row('notes.html#note=rm-induction-cubemx-git','CubeMX + Git 入门','MPU6050、姿态解算与串口 DMA')}
${row('notes.html#note=rm-induction-first-stage','新生电控训练','RT-Thread、CAN 与电机闭环控制')}</section>
<section>${section('赛场与资料')}
${row('projects/robomaster_matches.html','2025 赛季回放','东部分区赛 8 场 · 全国赛 5 场')}
${row('notes.html#note=rm-full-scheme','完整形态技术方案','2025 赛季英雄机器人 · 机械、硬件、固件、算法与测试记录')}
<details><summary>战队介绍 · 2026 赛季纳新 PDF</summary>${pdf('files/team_intro.pdf','HERO 战队介绍')}</details>
<div class="actions">${button(team,'战队 B 站')}${button('https://www.robomaster.com','赛事官网')}</div></section></div></section>`)
function pdf(src,title){return `<p><a href="${src}" target="_blank" rel="noopener">单独打开 PDF ↗</a>　<a href="${src}" download>下载 PDF ↓</a></p><iframe loading="lazy" title="${title}" src="${src}"></iframe>`}
page('projects/robomaster_matches.html','RMUC 2025 比赛回放','projects','<a href="../projects.html#hero">← HERO 战队</a>'+head('RoboMaster / HERO','2025 赛季回放','选择场次即可播放，播放器仅在选择后连接 B 站。')+
`<div class="replay"><section class="player" aria-live="polite">
<div class="cover"><img src="../img/hero-field.jpg" alt="赛场上的机器人"><button id="play-first" class="button primary">▶ 播放首场</button></div>
<h2 id="match-name">东部分区赛 · 第 1 场</h2><a id="watch" href="https://www.bilibili.com/video/${matches[0]}/" target="_blank" rel="noreferrer">在 B 站观看 ↗</a>
</section><div class="playlist">${['东部分区赛','全国赛'].map((name,round)=>{
  const ids=round?matches.slice(8):matches.slice(0,8)
  return `<section><h3>${name} <small>${ids.length} 场</small></h3><div>${ids.map((id,i)=>`<a data-match="${id}" href="https://www.bilibili.com/video/${id}/" aria-label="${name} · 第 ${i+1} 场">${String(i+1).padStart(2,'0')}</a>`).join('')}</div></section>`
}).join('')}<p>若播放受限，请使用视频下方的 B 站链接。</p></div></div>
<div class="actions">${button('https://space.bilibili.com/20554233/lists','官方赛事主页')}${button('https://space.bilibili.com/20554233/lists/5950748?type=season','全国赛合集')}</div>`)
for(const [file,p] of [['quadruped',wheel],['reinforcement_learning',pend]]){
  page('projects/'+file+'.html',p.en,'projects',head('Projects',p.en)+row(p.page+'.html',p.title,p.summary)+row(go2.page+'.html',go2.title,go2.summary)+section('相关笔记')+docs.filter(d=>!d.id.startsWith('rm-')&&(projects[d.project]===p||projects[d.project]===go2)).map(d=>row('../notes.html#note='+d.id,d.title,d.tags.join(' · '))).join(''))
}

const profileMD=`# 张皓然 · Haoran Zhang
更新于 ${date}

${bio}

${focus}

- 当前工作：重装机器人主从遥操作本科毕业设计（在研）
- 荣誉：${award}
- [个人网站](${base}) · [GitHub](${gh})

## 技术能力

${skills.map(([k,v,i])=>'- ['+k+']('+base+projects[i].url+')：'+v).join('\n\n')}

## 项目与个人贡献

${projects.map(p=>`### [${p.title}](${base}${p.url}) · ${p.stage}

${p.role}

${p.limit}`).join('\n\n')}

[成长时间线](${base}timeline.md) · [技术文档索引](${base}llms.txt)`
write('profile.md',profileMD)
write('projects.md','# 项目与个人贡献\n\n'+profileMD.split('## 项目与个人贡献')[1])
write('skills.md','# 技术能力\n\n'+profileMD.split('## 技术能力')[1].split('## 项目')[0])
write('timeline.md','# 成长时间线\n\n'+timeline.map(([time,t,v])=>`## ${time} · ${t}\n\n${v}`).join('\n\n'))
write('llms.txt',`# 张皓然 · Haoran Zhang
> ${focus}

## 公开资料
${['profile','projects','skills','timeline'].map((k,i)=>`- [${['简介与项目','项目经历','技术能力','时间线'][i]}](${base}${k}.md)`).join('\n')}

## 技术笔记
${docs.map(d=>`- [${d.title}](${base}${encodeURI(d.path)})`).join('\n')}
- [从足端力到电机指令](${base}blog/switch.md)`)
page('about.html','关于张皓然','about',head('About / Haoran Zhang','关于我',bio)+`<p>${focus}我也在用 MuJoCo 研究学习算法的控制效果。</p>
<div class="actions">${button('cv.html','查看简历','primary')}<button class="button" data-copy="profile">复制公开档案</button><a class="button" href="profile.md" download>下载 Markdown ↓</a></div>
<details><summary>查看可供 AI 读取的公开资料</summary><pre id="profile">${esc(profileMD)}</pre><a href="llms.txt">完整文档索引 ↗</a></details>
<div class="columns"><section>${section('成长经历')}${timeline.map(([time,t,v])=>`<article class="event"><small>${time}</small><h3>${t}</h3><p>${v}</p></article>`).join('')}${section('荣誉')}<p>${award}</p><p>2024、2025 年人民奖学金一等奖</p><p>2024 年全国大学生数学建模竞赛山东省一等奖</p></section>
<section>${section('技术实践')}${skills.map(([t,v,i])=>row(projects[i].url,t,v)).join('')}</section></div>`)
const cvRoles=[wheel.role,'围绕主手采集、关节映射与从端执行，设计关节零位、方向及有效行程的联合标定方法。','在 MuJoCo 中搭建旋转倒立摆环境，实现 PPO 训练、推理及传统控制基线。','复现 Go2 四足步态控制，使用 PPO 调节 Hopf 振子，再通过逆运动学和 PD 控制关节。']
const cvDetails=[
 '设计位置与力矩控制的切换逻辑，结合雅可比矩阵完成足端力到关节力矩的映射。',
 '拟通过静态标定、轨迹跟踪和装配实验，评估关节误差、跟随时延与任务完成情况。',
 '围绕摆杆角度、旋臂漂移和动作变化设计奖励项，使用小扰动初始状态观察平衡表现。',
 '对照前向行走与多方向速度跟踪的动作空间、腿间相位耦合和逆解方法。'
]
page('cv.html','个人简历','cv',`<div class="cvhead">${head('Curriculum vitae','张皓然 <span>Haoran Zhang</span>','机器人工程　/　嵌入式系统　/　运动控制')}<div class="actions"><a class="button primary" href="cv/cv.pdf" download>下载简历 PDF ↓</a><a class="button" href="cv/cv.pdf" target="_blank" rel="noopener">打开 PDF ↗</a></div></div>
<p class="contact"><a href="${base}">deviatedzhr.github.io</a>　·　<a href="${gh}">github.com/DeviatedZHR</a></p>
${section('教育背景与荣誉')}<h3>哈尔滨工业大学（威海） · 机器人工程本科</h3><p>2023.09 — 2027.06（预计）　｜　海洋工程学院　｜　${award}</p><p>已获推免资格，拟到哈尔滨工业大学机器人研究所继续深造。</p>
${section('项目经历')}${projects.map((p,i)=>`<article><h3><a href="${p.url}">${p.title}</a>　<small>${p.stage}</small></h3><p>${cvRoles[i]}</p><p>${cvDetails[i]}</p></article>`).join('')}
${section('竞赛与实践')}<h3>RoboMaster · HERO 战队</h3><p>担任 2025 赛季英雄机器人组组长，负责底盘控制开发、调参与赛场联调。战队获 2025 年全国二等奖、2026 年北部赛区季军。</p>
<h3>南京大学具身智能冬令营　<small>2026.02</small></h3><p>${timeline.find(([,title])=>title.includes('冬令营'))[2]}</p>
${section('技术能力')}${skills.map(([t,v])=>`<p><b>${t}</b>　${v}</p>`).join('')}
<details><summary>预览公开版 PDF</summary>${pdf('cv/cv.pdf','张皓然公开版简历')}</details>`)
write('cv/cv.md','# 张皓然 · Haoran Zhang\n\n'+bio+'\n\n[公开版简历](cv.pdf) · [个人档案](../profile.md)')
write('projects/quadruped.md','# '+wheel.title+'\n\n'+wheel.summary+'\n\n[项目主页]('+base+wheel.url+') · [技术文档](../files/quadruped_vmc_position/README.md)')
write('_sidebar.md',nav.map(([key,t])=>'- ['+t+']('+key+'.html)').join('\n')+'\n- [公开档案](profile.md)')
write('files/README.md','# 公开资料\n\n[战队介绍](team_intro.pdf) · [Go2 步态复现](go2/cpg-rl.md) · [四轮足控制](quadruped_vmc_position/README.md) · [旋转倒立摆](rl_pendulum_cylinder/RL_强化学习详解.md)')
write('upload.html','<!doctype html><html lang="zh-CN"><meta charset="UTF-8"><title>简历 · DeviatedZHR</title><meta name="robots" content="noindex"><meta http-equiv="refresh" content="0;url=cv.html"><a href="cv.html">返回个人简历</a></html>')
const codeDir=['quadruped_vmc_position','','rl_pendulum_cylinder']
const resources={
  wheel: {
    'drv_motionSolve_FootWheel.c':'足轮运动学',
    'drv_motionSolve_Mecanum.c':'麦轮运动解算',
    'drv_wheel_VMC_switch.c':'位置与力矩模式切换',
    'fun_Jacobi_get_Force.c':'虚拟力计算',
    'fun_Jacobi_get_torque.c':'关节力矩映射',
    'mod_motion_ExMotMod_Output.c':'统一运动输出',
    'mod_motion_FootPack_Present.c':'预备模式'
  },
  pendulum: {
    'pid_balance.py':'传统控制基线',
    'rl_balance.py':'PPO 训练环境',
    'rl_demo.py':'策略推理',
    'rotary_pendulum.xml':'物理模型',
    'rotary_rl_model.zip':'训练权重'
  }
}
for(const [i,p] of projects.entries()){
  let content=`<a href="../projects.html">← 全部项目</a>${head(p.stage+' / '+p.en,p.title,p.role)}${tags(p.tags)}
  <div class="grid steps">${p.steps.map(([k,v],j)=>`<article class="surface"><small>0${j+1}</small><h3>${k}</h3><p>${v}</p></article>`).join('')}</div><p class="notice">${p.limit}</p>`
  if(p===go2){
    content=content.replace('<div class="grid steps">',go2Panel()+'<div class="grid steps">')
    content+=row('../notes.html#note=go2-cpg','从 Hopf 振子到关节力矩','阅读控制方程、参数范围和两套实现的对照分析。')
  }else if(p===arm){
    content+=section('一条指令要经过哪些检查？')+
    `<div class="reading"><p>以主手一个关节为例，先减掉主手零位，按关节方向和比例换算，再加上从端零位。把结果限制在从端的有效行程内，同时限制相邻控制周期的目标角变化。</p>
    <p>遇到通信中断、关节读数异常或急停时，控制器应优先进入保护状态。桌面验证要覆盖指令异常和恢复流程。</p></div>`+
    section('验证计划')+
    [['静态标定','逐个关节检查零位、方向和量程，记录重复回零的偏差。'],['动态跟踪','对齐主手与从端时间戳，比较期望角与反馈角的差异和时延。'],['任务装配','从空载取放过渡到接触装配，统计任务完成时间、成功次数与异常触发情况。']].map(([t,v])=>`<article class="event"><h3>${t}</h3><p>${v}</p></article>`).join('')
  }else{
    const dir='files/'+codeDir[i]+'/code/'
    const files=Object.keys(resources[p.id])
    content+=section('技术文档')+`<div class="doclinks">${docs.filter(d=>d.project===i&&!d.id.startsWith('rm-')).map(d=>button('../notes.html#note='+d.id,d.title)).join('')}</div>`
    if(p===wheel) content+=row('../blog.html#switch','从足端力到电机指令','沿着 C 代码读懂位置与力矩模式的切换。')
    else content+=section('运行仿真')+`<p>解压实验包，进入解压目录。演示需要图形界面，使用随附的模型权重，权重保存时的 Stable-Baselines3 版本为 2.7.1。</p><pre><code>python -m pip install mujoco numpy gymnasium stable-baselines3==2.7.1
python rl_demo.py</code></pre>
    <p>运行 <code>python pid_balance.py</code> 查看传统控制。训练脚本会向工作目录写入同名权重，重新训练前请另存原模型。</p>`+button('../files/rl_pendulum_cylinder/experiment.zip','下载实验包','primary')
    content+=section(i===0?'控制代码摘录':'实验文件')+files.map(f=>`<a class="file" href="../${dir+f}" download><span>${resources[p.id][f]}</span><code>${f}</code> ↓</a>`).join('')
    if(i===0) content+=' <a href="../'+dir+'README.md">代码来源与移植说明 ↗</a>'
  }
  const next=order[(order.indexOf(p)+1)%order.length]
  page(p.url,p.title,'projects',content+section('下一个项目')+row(next.page+'.html',next.title,next.summary))
}
async function experiment(){
  const zip=new (require('jszip'))()
  const src='files/rl_pendulum_cylinder/'
  for(const f of Object.keys(resources.pendulum)){
    zip.file(f,fs.readFileSync(src+'code/'+f),{date:new Date(date+'T00:00:00Z')})
  }
  fs.writeFileSync(src+'experiment.zip',await zip.generateAsync({type:'nodebuffer',compression:'DEFLATE'}))
}
experiment().catch(e=>{console.error(e);process.exitCode=1})

const internal=Object.fromEntries(docs.map(d=>[path.basename(d.path),'#note='+d.id]))
internal['code/']=wheel.url
internal['../../notes/wheel-vmc-design.md']='#note=wheel-vmc-design'
const all=[...docs,...external.flatMap(g=>g.children.map(d=>({...d,group:g.label.split(' · ').pop()})))]
const groups=Object.groupBy(all,d=>d.group)
const list=Object.entries(groups).map(([group,notes])=>`<details open><summary>${group}</summary>${notes.map(d=>`<a href="#note=${d.id}" data-id="${d.id}">${d.title}<em>${d.path?'MD':'微信'}</em></a>`).join('')}</details>`).join('')
const content=all.map(d=>{
  let body
  if(d.path){
    const src=fs.readFileSync(d.path,'utf8')
    const {html,toc}=render(src,d.id,internal)
    body=`<div class="actions"><a href="${d.id.startsWith('rm-')?'projects.html#hero':projects[d.project].url}">相关项目 ↗</a><a href="${d.path}" download>下载 Markdown ↓</a><span>文档收录于 ${d.date||'2026.03'}</span></div>
    ${src.includes('cdn.nlark.com')?'<p class="notice">正文已保存在本站，原稿中的插图和附件仍需联网访问。</p>':''}
    ${d.id==='rm-full-scheme'?'<div class="actions"><a href="#note=rm-full-scheme-10">直达固件设计 ↓</a><a href="#note=rm-full-scheme-13">查看测试记录 ↓</a></div>':''}
    <details class="toc"><summary>本文目录</summary>${toc}</details>${html}${section('相关笔记')}
    ${docs.filter(x=>x!==d&&x.group===d.group).slice(0,2).map(x=>button('#note='+x.id,x.title)).join('')}`
  }else body=button(d.url,'在微信公众号阅读','primary')
  return `<article class="paper" id="note-${d.id}" ${d.id==='overview'?'':'hidden'}><small>${d.group} / ${d.tags.join(' · ')}</small><h1>${d.title}</h1>${body}</article>`
}).join('\n')
page('notes.html','技术笔记','notes',`<div class="workspace"><aside>
<h2>技术笔记</h2><p>站内全文检索，外链按标题与标签搜索。</p>
<input id="search" type="search" aria-label="搜索技术笔记" placeholder="输入关键词，如雅可比">
<select id="tag" aria-label="按标签筛选"><option value="">全部标签</option>${[...new Set(all.flatMap(d=>d.tags))].map(t=>`<option>${t}</option>`).join('')}</select>
<div id="count" role="status"></div>${list}</aside><div id="reader">${content}</div></div>`)
const story=render(fs.readFileSync('blog/switch.md','utf8'),'switch').html
page('blog.html','博客与工程随笔','blog',head('Writing','博客与工程随笔')+`<div class="actions">${button('#switch','从足端力到电机指令')}${button('#post=robomaster-tech-scheme','完整形态技术方案')}</div>
<article class="paper" id="switch"><small>${date} · 轮腿控制</small><h1>从足端力到电机指令</h1>${story}
<div class="actions">${button('notes.html#note=vmc','VMC 计算过程')}${button(wheel.url,'查看代码摘录')}<a href="blog/switch.md" download>下载 Markdown ↓</a></div></article>
<article class="paper" id="post=robomaster-tech-scheme"><small>RoboMaster · HERO</small><h1>完整形态技术方案</h1><p>这份报告由 HERO 战队共同编制，记录了 2025 赛季英雄机器人从方案设计到赛场测试的过程。我参与了软件部分的编写。</p>${row('notes.html#note=rm-full-scheme','阅读完整技术方案','机械结构、硬件、固件、算法和迭代记录')}${row('notes.html#note=wheel-vmc-design','轮腿 VMC 控制设计','虚拟力、关节力矩、姿态修正与实车问题')}${row('notes.html#note=architecture','控制系统架构','控制周期、状态调度与电机接口')}${row(wheel.url,'四轮足底盘控制','技术笔记和七段关键 C 代码')}</article>`)
write('sitemap.xml',`<?xml version="1.0" encoding="UTF-8"?>
<urlset xmlns="http://www.sitemaps.org/schemas/sitemap/0.9">
${pages.map(u=>'<url><loc>'+u+'</loc></url>').join('\n')}
</urlset>`)
write('feed.xml',`<?xml version="1.0" encoding="UTF-8"?>
<rss version="2.0"><channel><title>张皓然 · 机器人运动控制</title><link>${base}</link><description>技术笔记和项目进展</description>
${[['从足端力到电机指令','blog.html#switch','从控制模式、坐标系和采样时序读懂关节输出。'],...projects.map(p=>[p.title,p.url,p.summary])].map(([t,u,v])=>`<item><title>${t}</title><link>${base+u}</link><guid>${base+u}</guid><description>${v}</description><pubDate>${new Date(date).toUTCString()}</pubDate></item>`).join('\n')}
</channel></rss>`)
console.log(pages.length+' pages, '+all.length+' notes, '+matches.length+' replays')

function go2Panel(){
  const points=fs.readFileSync('files/go2/trajectory.csv','utf8').trim().split('\n').slice(1).map(s=>s.split(',').map(Number))
  const [sec,forward,lateral]=points.at(-1)
  const line=idx=>points.map(p=>[40+p[0]*62,171-p[idx]*56].join(',')).join(' ')
  return `<section class="rollout">
  <video controls muted loop playsinline preload="metadata" poster="../files/go2/poster.jpg" src="../files/go2/rollout.webm" aria-label="Go2 在 MuJoCo 中行走 6 秒的策略回放"></video>
  <div><small>MuJoCo / ${sec} s · 25 Hz 采样</small><h2>机身位移</h2>
  <div class="legend"><span>前向 ${forward.toFixed(2)} m</span><span>横向 ${lateral.toFixed(2)} m</span></div>
  <svg viewBox="0 0 434 239" role="img" aria-label="6 秒内前向位移约 2.45 米，横向位移约负 0.47 米">
    ${[-.5,0,1,2,2.5].map(v=>`<path d="M40 ${171-v*56}H412" stroke="var(--line)"/><text x="31" y="${176-v*56}" text-anchor="end">${v}</text>`).join('')}
    ${[0,2,4,6].map(t=>`<text x="${40+t*62}" y="225" text-anchor="middle">${t} s</text>`).join('')}
    <g fill="none" stroke-width="3" stroke-linejoin="round"><polyline points="${line(1)}" stroke="var(--aqua)"/><polyline points="${line(2)}" stroke="var(--blue)" stroke-dasharray="6 3"/></g>
    <path id="cursor" d="M40 20V200" stroke="currentColor" stroke-opacity=".7" stroke-width="1.5"/>
  </svg>
  <a href="../files/go2/trajectory.csv" download>下载轨迹 CSV ↓</a></div>
  </section><p>回放中，Go2 的平均前向速度约为 ${(forward/sec).toFixed(2)} m/s，同时出现横向偏移。当前奖励侧重沿世界坐标系 x 轴前进，未直接约束侧向位移。</p>`
}
