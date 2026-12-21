// Isometric view of four identical two-link legs. Lengths are illustrative (mm).
function robot(height=268) {
  const project=([x,y,z])=>[299+.94*x-.44*y,300+.136*x+.29*y-z*.95].map(Math.round)
  const point=p=>project(p).join(',')
  const poly=(ps,fill,stroke='#75b6da')=>'<polygon points="'+ps.map(point).join(' ')+'" fill="'+fill+'" stroke="'+stroke+'" stroke-width="1.15"/>'
  const line=(a,b,color,w=1,dash='')=>'<path d="M'+point(a)+' L'+point(b)+'" stroke="'+color+'" stroke-width="'+w+'" stroke-dasharray="'+dash+'"/>'
  const ring=(p,r,c,f)=>'<circle cx="'+project(p)[0]+'" cy="'+project(p)[1]+'" r="'+r+'" stroke="'+c+'" stroke-width="2" fill="'+f+'"/>'
  const box=(x,y,z,w,l,t,top,front,side)=>{
    const a=[x,y,z],b=[x+w,y,z],c=[x+w,y+l,z],d=[x,y+l,z],down=p=>[p[0],p[1],p[2]-t]
    return poly([d,c,down(c),down(d)],front)+poly([c,b,down(b),down(c)],side)+poly([a,b,c,d],top)
  }
  const leg=(s,f)=>{
    const hip=[s*185,f*119,height], axle=[s*222,f*119,40]
    const dz=height-40,dx=37,len=Math.hypot(dx,dz),offset=Math.sqrt(180**2-(len/2)**2)
    const knee=[s*(203.5-offset*dz/len),119*f,(height+40)/2-offset*dx/len]
    const wheel=()=> {
      const [x,y]=project(axle)
      // Wheel planes span x and z. The two faces are offset along the transverse y axis.
      const face=(dy,detail)=>`<g transform="translate(${-.44*dy} ${.29*dy}) matrix(.94 .136 0 .95 0 0)">
        <circle r="40" fill="#0b1c30" stroke="#7eaccd" stroke-width="1.7"/>
        ${detail?`<circle r="35" stroke="#467899" stroke-width="6" stroke-dasharray="3 4" fill="none"/>
        <circle r="27" fill="#234767" stroke="#addfff" stroke-width="2"/>
        <circle r="21" fill="#11263c" stroke="#6de2df" stroke-width="3"/>
        ${Array.from({length:6},(_,j)=>`<path transform="rotate(${60*j})" d="M0 9V17" stroke="#6293bb" stroke-width="4"/>`).join('')}
        <circle r="7" fill="#93e6ef" stroke="#487c97" stroke-width="2"/>`:''}</g>`
      return `<g class="wheel" transform="translate(${x} ${y})">${face(-16,false)}${face(-6,false)}${face(5,false)}${face(16,true)}</g>`
    }
    const bar=(a,b)=>line(a,b,'#81bedf',19)+line(a,b,'#10283f',16)+line(a,b,'#396380',9)+line(a,b,'#b8eeff',1.2,'15 5')
    const motor=p=>ring(p,15,'#aedbfa','#193854')+ring(p,10,'#61c8f5','#0b1c30')+ring(p,4,'#83e5ed','#4595c9')
    return `<g class="linkage" data-hip="${hip}" data-knee="${knee}" data-axle="${axle}">`+
      bar(hip,knee)+bar(knee,axle)+wheel()+motor(hip)+motor(knee)+'</g>'
  }
  let body=''
  for(let a=-320;a<=320;a+=40) body+=line([a,-240,0],[a,240,0],'#264766',.6)+line([-320,a,0],[320,a,0],'#264766',.6)
  body+=leg(-1,-1)+leg(1,-1)
  body+=box(-206,-99,height+20,412,198,43,'#305977','#173752','#152a44')
  body+=box(-151,-69,height+32,302,138,12,'#183651','#102036','#132942')
  for(let i=-122;i<133;i+=17)body+=line([i,-44,height+33],[i,32,height+33],'#4385ab',5)
  for(let f of [-1,1])for(let s of [-1,1])body+=ring([s*182,f*81,height+21],3,'#9bdaee','#07172b')
  body+=line([-72,100,height],[-12,100,height],'#70edef',4)+line([0,100,height],[14,100,height],'#70edef',4)
  body+=leg(-1,1)+leg(1,1)
  return '<svg viewBox="-55 -119 710 552" role="img" aria-label="四个膝关节向机身中心弯曲，四轮沿车身纵向滚动" stroke-linejoin="round" stroke-linecap="round">'+body+'</svg>'
}
if(typeof module !== 'undefined') module.exports=robot
else {
  const input=document.querySelector('#height')
  input.addEventListener('input',()=>{
    document.querySelector('#model').innerHTML=robot(+input.value)
    document.querySelector('#mm').value=input.value+' mm'
  })
}
