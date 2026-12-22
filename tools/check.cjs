const {chromium}=require('playwright')
const {pathToFileURL,fileURLToPath}=require('node:url')
const assert=require('node:assert/strict')
const fs=require('node:fs')
const docs=require('./content.cjs').docs
const pages=fs.globSync(['*.html','projects/*.html']).filter(x=>x!=='upload.html')
const output=process.env.CHECK_DIR
;(async()=>{
 const b=await chromium.launch({channel:process.env.BROWSER_CHANNEL||'chrome'})
 try{
  const page=await b.newPage()
  page.setDefaultTimeout(3500)
  const errors=[]
  page.on('pageerror',e=>errors.push(String(e)))
  await page.route(/^https?:/,r=>r.abort())
  const go=file=>page.goto(pathToFileURL(file.split('#')[0]).href+(file.includes('#')?'#'+file.split('#')[1]:''))
  const shot=async name=>{if(output)await page.screenshot({path:output+'/'+name+'.png'})}
  for(const width of [1366,390,768,320]){
    await page.setViewportSize({width,height:875})
    for(const file of pages){
      await go(file)
      if(width===1366){
        const links=await page.locator('a[href],script[src],link[href],img[src],iframe[src]').evaluateAll(items=>items.map(n=>n.href||n.src))
        for(const item of links.filter(x=>x.startsWith('file:'))){
          const url=new URL(item),target=fileURLToPath(url)
          if(!fs.existsSync(target))errors.push('Missing '+file+' -> '+target)
          if(url.hash&&url.hash!=='#top'&&fs.existsSync(target)){
            const hash=decodeURIComponent(url.hash.slice(1))
            const key=hash.replace(/^note=/,'')
            const id=hash.startsWith('note=')&&docs.some(d=>d.id===key)?'note-'+key:key
            if(!fs.readFileSync(target,'utf8').includes('id="'+id+'"'))errors.push('Bad anchor '+url.hash)
          }
        }
      }
      const measure=async name=>{
        const w=await page.evaluate(()=>document.documentElement.scrollWidth)
        if(w>width+1)errors.push([width,name,'overflow',w])
      }
      await measure(file)
      if(file==='index.html'){
        await shot('home'+width)
        assert.equal(await page.locator('.portfolio .card').count(),4)
        for(const key of ['Home','End']){
          await page.locator('#height').press(key)
          assert(await page.locator('#model svg').evaluate(svg=>{
            const r=svg.viewBox.baseVal
            const legs=[...svg.querySelectorAll('.linkage')]
            if(legs.length!==4||legs.some(g=>{
              const [a,k,b]=['hip','knee','axle'].map(key=>g.dataset[key].split(',').map(Number))
              const len=(u,v)=>Math.hypot(...u.map((x,i)=>x-v[i]))
              return Math.abs(len(a,k)-180)>1e-6||Math.abs(len(k,b)-180)>1e-6||Math.abs(k[0])>=Math.abs(a[0])||a[0]*k[0]<=0
            }))return false
            return [...svg.querySelectorAll('circle')].every(c=>{
              const x=c.cx.baseVal.value,y=c.cy.baseVal.value,a=c.r.baseVal.value
              return x-a>=r.x&&x+a<=r.x+r.width&&y-a>=r.y&&y+a<=r.y+r.height
            })
          }),'Joint clipped at '+key)
        }
        await page.locator('#height').evaluate(el=>el.value=el.defaultValue)
        await page.locator('#height').press('ArrowRight')
        assert.equal(await page.locator('output').textContent(),'269 mm')
        await page.locator('#theme').click()
        await page.reload()
        assert.equal(await page.locator('html').getAttribute('data-theme'),'light')
        if(width===1366)await shot('light')
        await page.locator('#theme').click()
      }
      if(file==='notes.html'){
        assert.equal(await page.locator('aside [data-id]').count(),26)
        for(const {id} of docs){
          await page.locator('[data-id="'+id+'"]').click()
          await page.locator('#note-'+id).waitFor()
          await measure('note '+id)
          if(width===320){
            const bad=await page.locator('#note-'+id+' .inline-math').evaluateAll(items=>items.some(m=>
              !m.closest('table')&&m.getBoundingClientRect().right>m.closest('article').getBoundingClientRect().right+1))
            assert(!bad,'Clipped inline math in '+id)
          }
          if(id==='rm-full-scheme'||id==='wheel-vmc-design'||id==='quad-jacobian'||id==='go2-cpg')await shot(id+width)
        }
        assert.equal(await page.locator('[id^="note-quad-"] math').count(),584)
        assert.equal(await page.locator('#note-rm-full-scheme math').count(),817)
        assert.equal(await page.locator('#note-wheel-vmc-design math').count(),60)
        assert.equal(await page.locator('a[href^="about:blank"],merror,pre math').count(),0)
        await page.locator('#search').fill('虚拟弹簧')
        assert(await page.locator('aside [data-id="vmc"]').isVisible())
        await page.locator('#tag').selectOption('VMC')
        assert.equal(await page.locator('aside a:visible').count(),1)
        await page.locator('aside a[data-id="vmc"]').click()
        await page.locator('#note-vmc').waitFor()
        await page.locator('#note-vmc summary').click()
        await page.locator('a[href="#note=vmc-5"]').click()
        await page.waitForFunction(()=>document.getElementById('vmc-5').getBoundingClientRect().top<180)
        const eq=await page.locator('#note-vmc .equation math').first().boundingBox()
        assert(eq.width>eq.height*2&&eq.height<80,'Equation layout')
        await shot('note'+width)
        await go('notes.html#note=quad-kinematics')
        const fallback=page.locator('#note-quad-kinematics .missing-image').first()
        await page.locator('#note-quad-kinematics img,#note-quad-kinematics .missing-image').first().scrollIntoViewIfNeeded()
        await fallback.waitFor()
        assert.match(await fallback.getAttribute('href'),/^https:\/\/cdn\.nlark\.com\//)
        await go('notes.html#note=quad-jacobian')
        await page.locator('#note-quad-jacobian').waitFor()
        await page.locator('#note-quad-jacobian summary').click()
        await page.locator('a[href="#note=quad-jacobian-2"]').click()
        await page.waitForFunction(()=>Math.abs(document.getElementById('quad-jacobian-2').getBoundingClientRect().top-110)<80)
      }
      if(file==='projects\\robomaster_matches.html'||file.endsWith('robomaster_matches.html')){
        assert.equal(await page.locator('[data-match]').count(),13)
        assert.equal(await page.locator('iframe').count(),0)
        await page.locator('#play-first').click()
        await page.locator('[data-match]').last().click()
        assert.equal(await page.locator('iframe').count(),1)
        assert.equal(await page.locator('#match-name').textContent(),'全国赛 · 第 5 场')
      }
      if(file.endsWith('go2_cpg_rl.html')||file.endsWith('rl_pendulum_cylinder.html')){
        const go2=file.endsWith('go2_cpg_rl.html')
        const video=page.locator('video')
        await video.evaluate(v=>{v.currentTime=3})
        await page.waitForFunction(()=>document.querySelector('video').readyState>=2)
        assert(await video.evaluate(v=>v.videoWidth===848&&Math.abs(v.duration-6)<.1))
        await page.waitForFunction(()=>document.querySelector('#cursor').getAttribute('transform')==='translate(180 0)')
        await shot((go2?'go2-':'pendulum-')+width)
        assert.equal(await page.locator('.trial-table tbody tr').count(),go2?3:7)
        if(go2){
          for(const key of ['original','steered','tuned']){
            await page.locator('[data-run="'+key+'"]').click()
            await page.waitForFunction(()=>document.querySelector('video').readyState>=2&&Math.abs(document.querySelector('video').currentTime-3)<.1)
            assert((await page.locator('#trace-csv').getAttribute('href')).endsWith(key+'.csv'))
            assert.equal(await page.locator('[data-run="'+key+'"]').getAttribute('aria-pressed'),'true')
          }
        }else{
          await page.locator('[data-seek="3.85"]').click()
          await page.waitForFunction(()=>document.querySelector('video').currentTime>3.85&&!document.querySelector('video').paused)
        }
        await page.locator('.trial-table').scrollIntoViewIfNeeded()
        await shot((go2?'go-table-':'pen-table-')+width)
      }
      if(file==='projects.html'){
        await page.locator('#hero').scrollIntoViewIfNeeded()
        await page.evaluate(()=>document.querySelector('#hero').scrollIntoView())
        await shot('hero-'+width)
      }
    }
  }
  await go('upload.html')
  await page.waitForURL('**/cv.html')
  await go('about.html')
  await page.locator('[data-copy]').click()
  await page.getByText(/已复制|已选中/).waitFor()
  assert.deepEqual(errors,[])
  console.log('OK:',pages.length,'pages at 4 widths, links, theme, model, notes, search, tags, deep links, profile and redirect')
 }finally{await b.close()}
})()
