// Exercise the delivered site with an isolated Chromium profile and the DevTools protocol.
import assert from "node:assert/strict";
import { spawn } from "node:child_process";
import { createServer } from "node:http";
import { existsSync, readFileSync, writeFileSync, mkdtempSync, rmSync, cpSync } from "node:fs";
import { tmpdir } from "node:os";
import path from "node:path";
import { pathToFileURL } from "node:url";
import { setTimeout as sleep } from "node:timers/promises";

const dist=path.resolve(process.argv[2]),browser=process.argv[3],screenshot=process.argv[4];
const scratch=mkdtempSync(path.join(tmpdir(),"roboguard-web-"));
const local=path.join(scratch,"site"),profile=path.join(scratch,"profile");
cpSync(dist,local,{recursive:true});
const server=createServer((req,res)=>{
  const pathname=decodeURIComponent(new URL(req.url,"http://localhost").pathname);
  if(!pathname.startsWith("/roboguard/")){res.writeHead(404).end();return;}
  const name=pathname.slice(11)||"index.html";
  const file=path.resolve(local,name);
  if(!file.startsWith(local+path.sep)||!existsSync(file)){res.writeHead(404).end();return;}
  const mime={".html":"text/html;charset=utf-8",".css":"text/css",".js":"text/javascript",".svg":"image/svg+xml",".json":"application/json",".csv":"text/csv"};
  res.writeHead(200,{"Content-Type":mime[path.extname(file)]||"application/octet-stream"}).end(readFileSync(file));
});
await new Promise(resolve=>server.listen(0,"127.0.0.1",resolve));
const origin="http://127.0.0.1:"+server.address().port;
const chrome=spawn(browser,["--headless=new","--disable-gpu","--disable-background-networking","--disable-extensions",
  "--no-first-run","--no-default-browser-check","--remote-debugging-port=0","--window-size=1440,1000",
  ...(process.platform==="linux"&&process.getuid?.()===0?["--no-sandbox"]:[]),
  "--user-data-dir="+profile,"about:blank"],{windowsHide:true,stdio:"ignore"});
let socket;
try {
  const portfile=path.join(profile,"DevToolsActivePort");
  for(let i=0;!existsSync(portfile)&&i<200;i++)await sleep(100);
  assert(existsSync(portfile),"Chromium did not expose DevTools");
  const port=readFileSync(portfile,"utf8").split(/\r?\n/)[0];
  const tabs=await (await fetch("http://127.0.0.1:"+port+"/json/list")).json();
  socket=new WebSocket(tabs.find(t=>t.type==="page").webSocketDebuggerUrl);
  await new Promise((ok,fail)=>{socket.onopen=ok;socket.onerror=fail;});
  let seq=0;const pending=new Map(),errors=[];
  socket.onmessage=e=>{
    const d=JSON.parse(e.data);
    if(d.id){const p=pending.get(d.id);if(p){pending.delete(d.id);d.error?p.reject(Error(d.error.message)):p.resolve(d.result);}return;}
    const q=d.params||{};
    if(d.method==="Runtime.exceptionThrown")errors.push(q.exceptionDetails.exception?.description||q.exceptionDetails.text);
    if(d.method==="Runtime.consoleAPICalled"&&["warning","error","assert"].includes(q.type))errors.push(q.type+": "+q.args.map(a=>a.value||a.description).join(" "));
    if(d.method==="Log.entryAdded"&&["error","warning"].includes(q.entry.level))errors.push(q.entry.text);
    if(d.method==="Network.loadingFailed"&&!q.canceled)errors.push(q.errorText);
    if(d.method==="Network.requestWillBeSent" && /^https?:/.test(q.request.url)&&!q.request.url.startsWith(origin+"/roboguard/"))errors.push("unexpected network request "+q.request.url);
    if(d.method==="Network.responseReceived"&&q.response.status>=400)errors.push(q.response.url+" HTTP "+q.response.status);
  };
  function send(method,params={}){
    const id=++seq;
    return new Promise((resolve,reject)=>{pending.set(id,{resolve,reject});socket.send(JSON.stringify({id,method,params}));});
  }
  async function js(expression){
    const r=await send("Runtime.evaluate",{expression,returnByValue:true,awaitPromise:true});
    if(r.exceptionDetails)throw Error(r.exceptionDetails.exception?.description||r.exceptionDetails.text);
    return r.result.value;
  }
  for(const method of ["Runtime.enable","Page.enable","Network.enable","Log.enable"])await send(method);
  const ready=async exp=>{for(let i=0;i<160;i++){if(await js(exp))return;await sleep(60);}throw Error("timeout: "+exp);};
  const go=async id=>{await js(`document.querySelector('nav a[href="#${id}"]').click()`);await ready(`document.querySelector('nav a[href="#${id}"]').getAttribute('aria-current')==="page"`);};
  const change=async(id,value)=>js(`(()=>{const s=document.querySelector('#${id}');s.value=${JSON.stringify(String(value))};s.dispatchEvent(new Event("change"));return s.value})()`);
  for(const [protocol,url] of [["file",pathToFileURL(path.join(local,"index.html")).href],["http",origin+"/roboguard/"]]){
    await send("Page.navigate",{url});await ready('document.readyState==="complete" && !!document.querySelector("#preview svg")');
    assert.equal(await js("document.querySelectorAll('.kpis .card').length"),5);
    if(screenshot&&protocol==="file"){
      const png=await send("Page.captureScreenshot",{format:"png"});writeFileSync(screenshot,Buffer.from(png.data,"base64"));
    }
    await js("document.querySelector('#source-open').click()");assert(await js("document.querySelector('dialog').open"));await js("document.querySelector('dialog button').click()");
    await go("matrix");await js("document.querySelector('[data-model=Go2]').click()");await change("mode","roboguard");await change("heat","applied_D_rel_p3");
    await js("document.querySelector('[data-case=delay_20][data-mode=roboguard]').click()");
    assert((await js("document.querySelector('#case-detail').innerText")).includes("FALL"));
    await go("wave");
    for(let i=0;i<6;i++){
      await change("case",i);
      const keys=await js("Array.from(document.querySelector('#channel').options,o=>o.value)");
      for(const key of keys){await change("channel",key);assert.equal(await js("document.querySelectorAll('#large-wave path').length"),3);}
    }
    await change("window","last");
    await js("document.querySelector('#large-wave svg').dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight'}))");
    assert((await js("document.querySelector('#large-wave .plot-read').innerText")).includes("RoboGuard"));
    await go("fatigue");await change("case",2);await change("joint",1);await change("fea","Go2-RR");
    assert((await js("document.querySelector('.dl a').getAttribute('href')")).endsWith("Go2-RR/loads.csv"));
    assert(await js("document.querySelector('#hist svg') && !!document.querySelector('#damage svg')"));
    await go("bench");await change("percentile","p99_9_us");assert(await js("!!document.querySelector('#bench-chart svg')"));
    await send("Emulation.setDeviceMetricsOverride",{width:390,height:844,deviceScaleFactor:1,mobile:true});
    for(const id of ["overview","matrix","wave","fatigue","bench"]){await go(id);assert(await js("document.documentElement.scrollWidth<=window.innerWidth+1"),"horizontal overflow: "+id);}
    await send("Emulation.clearDeviceMetricsOverride");await sleep(100);
    assert.deepEqual(errors,[]);
    console.log(`browser ${protocol}: 5 views, 6 waveforms, filters, mobile bounds; 0 console errors, 0 failed/external requests`);
  }
} finally {
  socket?.close();chrome.kill();server.close();
  for(let i=0;chrome.exitCode===null&&chrome.signalCode===null&&i<50;i++)await sleep(50);
  try{rmSync(scratch,{recursive:true,force:true,maxRetries:8,retryDelay:150});}catch{/* Chromium may briefly retain its temp profile on Windows. */}
}
