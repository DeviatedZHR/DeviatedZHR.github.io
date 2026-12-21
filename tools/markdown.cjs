const {mathjax}=require('mathjax-full/js/mathjax.js')
const {TeX}=require('mathjax-full/js/input/tex.js')
const {liteAdaptor}=require('mathjax-full/js/adaptors/liteAdaptor.js')
const {RegisterHTMLHandler}=require('mathjax-full/js/handlers/html.js')
const {SerializedMmlVisitor}=require('mathjax-full/js/core/MmlTree/SerializedMmlVisitor.js')
require('mathjax-full/js/input/tex/ams/AmsConfiguration.js')
require('mathjax-full/js/input/tex/boldsymbol/BoldsymbolConfiguration.js')
const {marked}=require('marked')
RegisterHTMLHandler(liteAdaptor())
const doc=mathjax.document('',{InputJax:new TeX({packages:['base','ams','boldsymbol']})})
const visitor=new SerializedMmlVisitor()
function formula(tex,display){
  const m=visitor.visitTree(doc.convert(tex,{display,end:20}))
  if(m.includes('merror')) throw Error('Invalid formula '+tex)
  return '<span class="'+(display?'equation':'inline-math')+'">'+m+'</span>'
}
function highlight(_,lang,body){
  if(!['c','python','bash'].includes(lang))return _
  const pattern=/(\/\/[^\n]*|#[^\n]*|&quot;.*?&quot;|&#39;.*?&#39;|".*?"|\b(?:for|in|from|import|if|else|while|class|return|def|with|as|int|float|double|void|struct|self|const|static|bool|True|False|None|break|switch|case|uint8_t)\b|\b\d+(?:\.\d+)?f?\b)/g
  return '<pre><code class="language-'+lang+'">'+body.replace(pattern,s=>'<span class="'+(/^(#|\/\/)/.test(s)?'comment':/^\w*[0-9"&]/.test(s)?'literal':'keyword')+'">'+s+'</span>')+'</code></pre>'
}
function render(src,id,links={}){
  const math=[]
  const toc=[]
  const text=src.replace(/^# .+\r?\n/,'').replace(/## 目录[\s\S]*?---\r?\n/,'')
    .replace(/```[\s\S]*?```|`[^`\n]+`|\$\$([^$]+?)\$\$|\$([^$\n]+?)\$/g,(all,block,inline)=>{
      if(!block&&!inline)return all
      const tex=(block||inline).trim()
      const display=Boolean(block)
      return 'MATHSLOT'+(math.push(formula(tex,display))-1)+'END'
    })
  const html=marked.parse(text,{gfm:true})
    .replace(/<h2>(.*?)<\/h2>/g,(_,title)=>{
      title=title.trim()
      const anchor=id+'-'+(toc.length+1)
      toc.push('<a href="#note='+anchor+'">'+title+'</a>')
      return '<h2 id="'+anchor+'">'+title+'</h2>'
    }).replace(/MATHSLOT(\d+)END/g,(_,n)=>math[n])
    .replace(/<img src=/g,'<img loading="lazy" referrerpolicy="no-referrer" src=')
    .replace(/href="([^"]+)"/g,(m,k)=>links[k]?'href="'+links[k]+'"':m)
    .replace(/<pre><code class="language-(\w+)">([\s\S]*?)<\/code><\/pre>/g,highlight)
  return {html,toc:toc.join('').replace(/MATHSLOT(\d+)END/g,(_,n)=>math[n])}
}
module.exports={render}
