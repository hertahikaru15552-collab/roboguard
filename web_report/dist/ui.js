"use strict";
window.RG = (() => {
  const data=window.RG_DATA;
  const modes=["raw","clamp_only","roboguard"];
  const names={raw:"Raw",clamp_only:"ClampOnly",roboguard:"RoboGuard"};
  const palette={raw:"#637890",clamp_only:"#ae752c",roboguard:"#2469cc"};
  const darkPalette={raw:"#d1dcee",clamp_only:"#ffc179",roboguard:"#6dbaff"};
  const states=["INIT","IDLE","ACTIVE","DEGRADED","SAFE_DAMPING","ESTOP"];
  const bandColors=["#edf0f2","#e0e5eb","#e9f4ff","#ffedc3","#dddff7","#f6d9d7"];
  const tasks={tilted_wipe:"斜面擦拭",near_singular:"近腕奇异",trot:"对角小跑"};
  const cases={combined:"组合故障",replay:"旧包重放",delay_60:"60 ms 延迟",burst_replay:"断连与重放",delay_20:"20 ms 延迟",push_60_250ms:"60 N 侧推 · 250 ms"};
  const paths={
    overview:'<rect x="3" y="3" width="7" height="8" rx="1"/><rect x="14" y="3" width="7" height="5" rx="1"/><rect x="3" y="15" width="7" height="6" rx="1"/><rect x="14" y="12" width="7" height="9" rx="1"/>',
    matrix:'<rect x="3" y="3" width="18" height="18" rx="2"/><path d="M3 9h18M3 15h18M9 3v18M15 3v18"/>',
    wave:'<path d="M2 13h5l3-9 4 16 3-10 2 3h3"/>',
    fatigue:'<path d="M3 20h18M5 17v-4h3v4m2 0V6h3v11m2 0V9h3v8"/>',
    bench:'<path d="M4 18a9 9 0 1 1 16 0M12 13l5-5"/><circle cx="12" cy="13" r="1.5"/>',
    memory:'<rect x="5" y="5" width="14" height="14" rx="2"/><path d="M9 2v3m6-3v3M9 19v3m6-3v3M2 9h3m-3 6h3m14-6h3m-3 6h3"/><rect x="9" y="9" width="6" height="6" rx="1"/>',
    parity:'<path d="M3 7h17l-4-4m5 14H4l4 4"/>',
    ros:'<circle cx="12" cy="5" r="2.5"/><circle cx="5" cy="18" r="2.5"/><circle cx="19" cy="18" r="2.5"/><path d="M11 8l-5 7m7-7 5 7M8 18h8"/>'};
  const icon=id=>`<svg class="icon" aria-hidden="true" viewBox="0 0 24 24">${paths[id]}</svg>`;
  const esc=x=>String(x).replace(/[&<>"']/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;","'":"&#39;"}[c]));
  function fmt(x,digits=3) {
    if(x===undefined) return "—";
    if(x!==0 && (Math.abs(x)<.001 || Math.abs(x)>=1e7)) return x.toExponential(2);
    return x.toLocaleString("en-US",{maximumFractionDigits:digits});
  }
  const label=c=>`${c.model} · ${tasks[c.task]} / ${cases[c.condition]||c.condition}`;
  const grade=s=>s==="PASS"?"pass":s==="DEGRADED_SAFE"?"warn":"fail";
  const badge=s=>`<span class="chip ${grade(s)}">${esc(s)}</span>`;
  const mast=(k,t,caption)=>`<div class="mast"><div class="eyebrow">${k}</div><h1>${t}</h1><p>${caption}</p></div>`;
  const head=(t,sub="",more="")=>`<div class="panel-head"><div><h2>${t}</h2><div class="sub">${sub}</div></div>${more}</div>`;
  const opt=(v,title,selected)=>`<option value="${esc(v)}" ${String(v)===String(selected)?"selected":""}>${esc(title)}</option>`;
  const select=(id,title,options,value)=>`<label>${title}<select id="${id}">${options.map(([v,t])=>opt(v,t,value)).join("")}</select></label>`;
  const legend=(items,colors)=>`<div class="legend">${items.map(([key,title])=>`<span><i class="swatch" style="background:${colors[key]}"></i>${esc(title)}</span>`).join("")}</div>`;
  const rowsFor=c=>modes.map(mode=>data.matrix[c.model].find(r=>r.task===c.task && r.condition===c.condition && r.mode===mode));
  const period=data.cases[0].dt;
  return {data,modes,names,palette,darkPalette,states,bandColors,tasks,cases,icon,esc,fmt,label,grade,badge,mast,head,select,legend,rowsFor,period};
})();
