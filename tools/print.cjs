const {chromium}=require('playwright')
const {pathToFileURL}=require('node:url')
const fs=require('node:fs')
;(async()=>{
  const browser=await chromium.launch({channel:process.env.BROWSER_CHANNEL||'chrome'})
  try{
    const page=await browser.newPage()
    await page.emulateMedia({media:'print'})
    await page.goto(pathToFileURL('cv.html').href)
    await page.locator('main article a').evaluateAll((links,base)=>{
      for(const link of links)link.href=new URL(link.getAttribute('href'),base).href
    },require('./content.cjs').base)
    const pdf=await page.pdf({format:'A4',preferCSSPageSize:true,printBackground:true})
    if((pdf.toString('latin1').match(/\/Type\s*\/Page\b/g)||[]).length!==1)throw Error('CV must fit a single page')
    if(pdf.includes('file:///'))throw Error('PDF contains a local path')
    fs.writeFileSync('cv/cv.pdf',pdf)
  }finally{await browser.close()}
})()
