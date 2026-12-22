const fs=require('node:fs')
const mean=(rows,key)=>rows.reduce((sum,r)=>sum+Math.abs(r[key]),0)/rows.length
const modes={original:'原策略',steered:'航向纠偏',tuned:'纠偏＋增步幅'}
const pendulum={old:'原 PPO',old_fixed:'原 PPO · 修正碰撞',old_fast:'原 PPO · 修正碰撞并放宽限幅',limited:'LQR · 原变化上限',lqr:'LQR',ppo_slow:'新 PPO · 原变化上限',ppo:'新 PPO'}
function read(file){
  const [head,...lines]=fs.readFileSync(file,'utf8').trim().split(/\r?\n/)
  const keys=head.split(',')
  return lines.map(l=>Object.fromEntries(l.split(',').map((v,i)=>[keys[i],v===''||isNaN(+v)?v:+v])))
}
function table(head,rows){
  return '<div class="trial-table"><table><thead><tr>'+head.map(h=>'<th scope="col">'+h+'</th>').join('')+'</tr></thead><tbody>'+
    rows.map(([name,...values])=>'<tr><th scope="row">'+name+'</th>'+values.map(v=>'<td>'+v+'</td>').join('')+'</tr>').join('')+'</tbody></table></div>'
}
function plot(series,go){
  const x=t=>44+360*t/6
  const y=v=>go?22+(10-v)*160/60:22+(22-v)*160/36
  const marks=go?[10,0,-10,-20,-30,-40,-50]:[20,10,0,-10]
  const toPoint=r=>[x(r.time_s).toFixed(1),y(go?r.lateral_m*100:r.pole_rad*180/Math.PI).toFixed(2)].join(',')
  return `<svg viewBox="0 0 420 220" role="img" aria-label="${go?'三种步态相对起点的横向位移，单位厘米':'摆杆与竖直方向的夹角，单位度。第 2 和 4 秒施加扰动'}">
  ${marks.map(v=>`<path d="M44 ${y(v)}H404" stroke="var(--${v===0?'faint':'line'})"/><text x="34" y="${y(v)+5}" text-anchor="end">${v}</text>`).join('')}
  ${[0,2,4,6].map(t=>`<text x="${x(t)}" y="207" text-anchor="middle">${t} s</text>`).join('')}
  ${go?'':[2,4].map(t=>`<path d="M${x(t)} 13V182" stroke="var(--warm)" stroke-dasharray="4 4"/><text x="${x(t)+6}" y="21" fill="var(--warm)">扰动</text>`).join('')}
  ${Object.entries(series).map(([id,rows])=>`<polyline data-line="${id}" fill="none" stroke-width="2.8" stroke-linejoin="round" points="${rows.map(toPoint).join(' ')}"/>`).join('')}
  <path id="cursor" d="M44 13V182" stroke="currentColor" stroke-opacity=".75" stroke-width="1.5"/>
  </svg>`
}
module.exports=function experiment(id){
  const go=id==='go2'
  const dir='files/'+(go?'go2':'rl_pendulum_cylinder')+'/'
  const metrics=go?'go2':'balance'
  const results=read(dir+metrics+'.csv')
  const series=Object.fromEntries((go?Object.keys(modes):['ppo']).map(k=>[k,read(dir+k+'.csv')]))
  const first=go?'tuned':'ppo'
  const files=k=>k==='original'?'rollout':k
  const summary=go?Object.entries(modes).map(([k,v])=>{
    const runs=results.filter(r=>r.seed!==42&&r.mode===k)
    if(runs.length!==15||runs.some(r=>!r.completed))throw Error('Check incomplete Go2 trials')
    return [v,mean(runs,'forward_m').toFixed(3)+' m',(mean(runs,'rms_lateral_m')*100).toFixed(2)+' cm',mean(runs,'yaw_end_deg').toFixed(2)+'°']
  }):Object.entries(pendulum).map(([k,v])=>[v,...['demo','wide','random'].map(c=>{
    const runs=results.filter(r=>r.mode===k&&r.case===c)
    if(runs.length!==(c==='random'?100:55))throw Error('Missing balance trials')
    return runs.filter(r=>r.success).length+' / '+runs.length
  })])
  return `<section class="rollout">
    <div class="motion">
    <video controls muted loop playsinline preload="metadata" poster="../${dir}poster.jpg" src="../${dir+files(first)}.webm" aria-label="${go?'Go2 直线行走':'旋转倒立摆受扰恢复'}仿真回放"></video>
    ${go?`<div class="traces" role="group" aria-label="选择回放">${Object.entries(modes).map(([k,v])=>`<button type="button" data-run="${k}" data-src="../${dir+files(k)}.webm" data-poster="../${dir+(k===first?'poster':k)}.jpg" aria-pressed="${k===first}">${v}</button>`).join('')}</div>`:
    '<div class="traces"><button type="button" data-seek="0">初始偏转</button><button type="button" data-seek="1.85">2 s · 正向扰动</button><button type="button" data-seek="3.85">4 s · 反向扰动</button></div>'}
    </div>
    <div class="telemetry"><small>MuJoCo / 6 s · ${go?'平地直行':'直立平衡'}</small>
    <h2>${go?'横向偏差 · cm':'摆杆偏角 · °'}</h2>
    ${plot(series,go)}
    <div class="readings">
    ${Object.entries(series).map(([key,data])=>`<div hidden data-trace="${key}" data-samples="${data.map(r=>go?[r.forward_m,r.lateral_m*100].map(v=>v.toFixed(4)).join(','):[r.pole_rad*180/Math.PI,r.torque_Nm].map(v=>v.toFixed(4)).join(',')).join(';')}"></div>`).join('')}
    <span id="position"></span><span id="secondary"></span></div>
    <a id="trace-csv" href="../${dir+first}.csv" download>下载当前轨迹 ↓</a></div>
  </section>
  <p class="trial-caption">${go?'同一初始状态，随机种子 42，无外力。地面虚线标出目标直线。切换方案时保留播放进度。':'初始摆角约 20°。第 2 秒和第 4 秒分别给摆杆施加 +1.2 和 −1.2 rad/s 的角速度增量。两次扰动后，摆角分别在 0.85 秒和 0.95 秒内回到 ±1° 并保持至下一次扰动或回放结束。'}</p>
  <div class="heading trial-title"><h2>${go?'走得更直，还是走得更远？':'在不同初始角度下能否回正？'}</h2><a href="../${dir+metrics}.csv" download>全部测试 CSV ↓</a></div>
  <p>${go?'每种方案跑 15 次，每次 6 秒。初始偏航取 −8°、−4°、0°、4°、8°，每个角度分别测试无侧推和左右 16 N 侧推。侧推从第 2 秒开始，持续 0.15 秒。三组均全部完成。':'每个控制器接受相同的 55 组小角度、55 组大范围和 100 组独立随机测试。每次从静止开始，持续 6 秒。最后 1 秒的 20 个采样点都满足摆角在 ±1°、旋臂在 ±5° 内才计为成功。上面的扰动演示另行测试。'}</p>
  ${table(go?['方案','前向距离','横偏 RMS','末端偏航绝对值']:['控制方案','小角度','大范围','随机测试'],summary)}
  <p class="trial-caption">${go?'各列为 15 次均值。每次先对 600 个横偏采样点计算均方根（RMS）。单加纠偏的横偏最小，步幅增大后前进更远，末端航向误差也更大。':'小角度范围为摆杆 ±0.15 rad、旋臂 ±0.1 rad，大范围和随机测试为摆杆 ±0.5 rad、旋臂 ±0.3 rad。旧变化上限下的 LQR 另调了增量惩罚。新 PPO 在旧变化上限下只通过 22 次随机测试。LQR 与新 PPO 在放宽限制后都通过 100 次。'}</p>`
}
