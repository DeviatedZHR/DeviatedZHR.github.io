'use strict'
const $=sel=>document.querySelector(sel)
const $$=sel=>[...document.querySelectorAll(sel)]
const theme=$('#theme')
const root=document.documentElement
function themeLabel(){
  const light=root.dataset.theme==='light'
  theme.title=light?'切换至深色':'切换至浅色'
  theme.setAttribute('aria-label',theme.title)
}
theme.onclick=()=>{
  root.dataset.theme=root.dataset.theme==='light'?'dark':'light'
  try{localStorage.setItem('dzhr-theme',root.dataset.theme)}catch{}
  themeLabel()
}
themeLabel()
for(const frame of $$('iframe[data-src]')){
  frame.closest('details').addEventListener('toggle',e=>{
    if(e.currentTarget.open&&!frame.hasAttribute('src')) frame.src=frame.dataset.src
    if(!e.currentTarget.open&&frame.classList.contains('video')) frame.removeAttribute('src')
  })
}
async function copy(btn,target){
  try{
    await navigator.clipboard.writeText(target.textContent)
    const old=btn.textContent
    btn.textContent='已复制'
    setTimeout(()=>btn.textContent=old,1900)
  }catch{
    const details=target.closest('details')
    if(details)details.open=true
    window.getSelection().selectAllChildren(target)
    btn.textContent='已选中，请手动复制'
  }
}
for(const btn of $$('[data-copy]'))btn.onclick=()=>copy(btn,document.getElementById(btn.dataset.copy))
for(const code of $$('.paper pre>code')){
  const b=document.createElement('button')
  b.className='copy'
  b.textContent='复制'
  b.onclick=()=>copy(b,code)
  code.parentNode.prepend(b)
}
if($('#reader')){
  const search=$('#search'),tags=$('#tag'),reader=$('#reader')
  const notes=$$('aside a[data-id]').map(a=>{
    const article=document.getElementById('note-'+a.dataset.id)
    return {a,article,id:a.dataset.id,text:article.textContent.toLowerCase(),tags:article.querySelector('small').textContent.split(' / ').pop().split(' · ')}
  })
  function filter(){
    const q=search.value.trim().toLowerCase()
    let count=0
    for(const n of notes){
      n.a.hidden=!n.text.includes(q)||!!(tags.value&&!n.tags.includes(tags.value))
      if(!n.a.hidden) count++
    }
    for(const group of $$('aside details')){
      group.hidden=!group.querySelector('a:not([hidden])')
      if(q||tags.value)group.open=true
    }
    $('#count').textContent=count?count+' 篇笔记':'未匹配到笔记，请更换关键词或标签。'
  }
  function show(scroll){
    const hash=location.hash.slice(1)
    if(hash==='top')return
    const key=new URLSearchParams(hash).get('note')||'overview'
    const anchor=document.getElementById(key)?.closest('h2[id]')||null
    const active=notes.find(n=>n.id===key||n.article.contains(anchor))||notes[0]
    for(const n of notes){
      n.article.hidden=n!==active
      if(n===active)n.a.setAttribute('aria-current','page')
      else n.a.removeAttribute('aria-current')
    }
    if(scroll) (active.article.contains(anchor)?anchor:reader).scrollIntoView({block:'start'})
  }
  search.addEventListener('input',filter)
  tags.addEventListener('change',filter)
  window.addEventListener('hashchange',()=>show(true))
  const topLink=$('footer a[href="#top"]')
  topLink.addEventListener('click',e=>{
    e.preventDefault()
    window.scrollTo(0,0)
    search.focus({preventScroll:true})
  })
  document.addEventListener('click',e=>{
    const a=e.target.closest('a')
    if(a?.hash.startsWith('#note=')&&a.hash===location.hash)show(true)
  })
  filter()
  show(location.hash.startsWith('#note='))
}

if($('#reader')){
  for(const image of $$('.paper img')){
    function unavailable(){
      if(!image.isConnected)return
      const link=document.createElement('a')
      link.href=image.src
      link.target='_blank'
      link.rel='noreferrer'
      link.className='missing-image'
      link.textContent=image.alt+' 未加载，尝试打开原图 ↗'
      image.replaceWith(link)
    }
    image.addEventListener('error',unavailable)
    if(image.complete&&!image.naturalWidth)unavailable()
  }
}
if($('.playlist')){
  const games=$$('[data-match]')
  function select(a){
    games.forEach(g=>g.setAttribute('aria-current',String(g===a)))
    const frame=document.createElement('iframe')
    frame.title=a.getAttribute('aria-label')
    frame.allowFullscreen=true
    frame.allow='autoplay; fullscreen'
    frame.src='https://player.bilibili.com/player.html?bvid='+a.dataset.match+'&autoplay=1'
    $('.cover').replaceChildren(frame)
    $('#watch').href=a.href
    $('#match-name').textContent=frame.title
  }
  for(const a of games)a.addEventListener('click',e=>{
    if(e.ctrlKey||e.metaKey||e.shiftKey)return
    e.preventDefault()
    select(a)
  })
  $('#play-first').onclick=()=>select(games[0])
}
if($('.rollout')){
  const video=$('.rollout video')
  const series=new Map($$('[data-trace]').map(el=>[el.dataset.trace,
    el.dataset.samples.split(';').map(s=>s.split(',').map(Number))]))
  let active=$('[data-run][aria-pressed="true"]')?.dataset.run||'ppo'
  let resume=false, desiredTime=0
  function update(){
    const data=series.get(active)
    const t=Math.min(6,video.currentTime)
    const [first,second]=data[Math.round(t/6*(data.length-1))]
    $('#cursor').setAttribute('transform','translate('+60*t+' 0)')
    const pend=active==='ppo'
    $('#position').textContent=pend?'摆杆 '+first.toFixed(2)+'°':'前向 '+first.toFixed(2)+' m'
    $('#secondary').textContent=pend?'力矩 '+second.toFixed(2)+' N·m':'横偏 '+second.toFixed(2)+' cm'
  }
  function play(){video.play().catch(()=>{})}
  for(const button of $$('[data-run]'))button.onclick=()=>{
    if(active===button.dataset.run)return
    if(video.readyState>=1){
      desiredTime=video.currentTime
      resume=!video.paused
    }
    active=button.dataset.run
    for(const tab of $$('[data-run]'))tab.setAttribute('aria-pressed',String(tab===button))
    $('.rollout').dataset.active=active
    $('#trace-csv').href='../files/go2/'+active+'.csv'
    video.poster=button.dataset.poster
    video.onloadedmetadata=()=>{
      video.currentTime=desiredTime
      if(resume)play()
      video.onloadedmetadata=null
    }
    video.src=button.dataset.src
    video.load()
  }
  for(const button of $$('[data-seek]'))button.onclick=()=>{
    video.currentTime=Number(button.dataset.seek)
    play()
  }
  function frame(){
    if(video.paused)return
    update()
    requestAnimationFrame(frame)
  }
  $('.rollout').dataset.active=active
  video.addEventListener('play',frame)
  video.addEventListener('timeupdate',update)
  video.addEventListener('seeked',update)
  update()
}
