#!/usr/bin/env node
'use strict';
// The freeze recorder (js/freeze-log.js), on a page held on purpose: a freeze that ends is noted with the code that held
// it, one that ends with the tab closed is there at the next start, and a confirm() left open is not a freeze.
const fs=require('fs'),path=require('path'),http=require('http'),assert=require('assert');
const {chromium}=require(process.env.PLAYWRIGHT_PATH || '/Users/mrtksn/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright');
const root=path.resolve(__dirname,'..');
const files={'/':['text/html','<!doctype html><script src="app-console.js"></script><script src="freeze-log.js"></script><script src="hold.js"></script><button id="b">b</button>'],
 '/hold.js':['application/javascript','function holdThePage(ms){const end=performance.now()+ms;while(performance.now()<end);}function holdSoon(ms){setTimeout(holdThePage,50,ms);}']};
for(const f of ['app-console.js','freeze-log.js'])files['/'+f]=['application/javascript',fs.readFileSync(path.join(root,'js',f))];
const server=http.createServer((req,res)=>{const f=files[req.url];if(!f){res.writeHead(404).end();return;}res.setHeader('Content-Type',f[0]+';charset=utf-8');res.end(f[1]);});
const notes=page=>page.evaluate(()=>liftlabFreezes());
const said=page=>page.evaluate(()=>liftlabConsole.rows().filter(r=>r.source==='Freeze recorder').map(r=>r.text));
(async()=>{await new Promise(r=>server.listen(0,'127.0.0.1',r));let browser;
try{
 browser=await chromium.launch({executablePath:process.env.CHROME_PATH || '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome',headless:true});
 const context=await browser.newContext(),url='http://127.0.0.1:'+server.address().port+'/';
 let page=await context.newPage();await page.goto(url);await page.waitForTimeout(1500);
 assert.deepStrictEqual(await notes(page),[],'a quiet page has no notes');
 page.once('dialog',d=>setTimeout(()=>d.accept(),3500));
 await page.evaluate(()=>confirm('wait'));await page.waitForTimeout(1500);
 assert.deepStrictEqual(await notes(page),[],'a dialog left open is not a freeze');
 await page.evaluate(()=>{holdSoon(4000);});await page.waitForTimeout(6000);
 let list=await notes(page);
 assert.strictEqual(list.length,1,JSON.stringify(list));
 assert(list[0].ms>=3500&&list[0].ms<8000&&list[0].over,JSON.stringify(list[0]));
 let text=(await said(page)).at(-1);console.log('     '+text);
 assert(/froze for .*holdThePage in hold\.js/.test(text),text);
 await page.evaluate(()=>{holdSoon(600000);});await new Promise(r=>setTimeout(r,4500));
 await page.close();
 page=await context.newPage();await page.goto(url);await page.waitForTimeout(7500);
 list=await notes(page);
 assert.strictEqual(list.length,2,JSON.stringify(list));assert(list[1].closed&&list[1].ms>=3000,JSON.stringify(list[1]));
 text=(await said(page)).at(-1);console.log('     '+text);
 assert(/froze for at least .*closed or reloaded/.test(text),text);
 // the pulse: frames and clicks that arrived; then a screen that stops redrawing while the code runs
 await page.mouse.click(15,15);await page.waitForTimeout(5500);
 let beats=(await page.evaluate(()=>liftlabPulse())).at(-1).beats;
 assert(beats.some(b=>b.clicks===1&&b.on==='button#b')&&beats.at(-1).fps>5,JSON.stringify(beats));
 await page.evaluate(()=>{const raf=requestAnimationFrame;window.requestAnimationFrame=f=>setTimeout(()=>raf(f),7000);});
 await page.waitForTimeout(9000);
 list=await notes(page);
 assert(list.some(n=>n.kind==='screen'&&n.ms>=6000),JSON.stringify(list));
 text=(await said(page)).find(t=>/redrawn/.test(t));console.log('     '+text);
 console.log('ok   freezes are noted, with their cause; a dialog is not one; the pulse and a still screen too');
}finally{await browser?.close();server.close();}
})().catch(e=>{console.error(e);process.exit(1);});
