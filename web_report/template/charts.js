"use strict";
RG.charts=(()=>{
  const {esc,fmt,states,bandColors,modes,names}=RG;
  const line=(x1,y1,x2,y2,color,extra="")=>`<line x1="${x1}" x2="${x2}" y1="${y1}" y2="${y2}" stroke="${color}" ${extra}/>`;
  const txt=(x,y,value,anchor="start")=>`<text x="${x}" y="${y}" text-anchor="${anchor}" fill="currentColor">${esc(value)}</text>`;
  const rect=(x,y,w,h,color)=>`<rect x="${x}" y="${y}" width="${Math.max(0,w)}" height="${Math.max(0,h)}" fill="${color}"/>`;
  const svg=(w,h,title,body)=>`<svg role="img" aria-label="${esc(title)}" viewBox="0 0 ${w} ${h}"><title>${esc(title)}</title>${body}</svg>`;
  function nearest(points,index) {
    let lo=0,hi=points.length-1;
    while(lo<hi){const mid=(lo+hi)>>1;if(points[mid][0]<index)lo=mid+1;else hi=mid;}
    return lo && index-points[lo-1][0]<points[lo][0]-index?points[lo-1]:points[lo];
  }
  function wave(el,c,key,joint,unit,{dark=false,start=0,end=c.time.length-1}={}) {
    const w=800,h=dark?235:290,l=62,r=18,top=20,bottom=h-34;
    const t0=c.time[start],t1=c.time[end]+c.dt;
    const series=modes.map(m=>{
      const channel=c.modes[m][key];
      const points=(key==="torque"||key==="slew")?channel[joint]:channel;
      return points.filter(p=>p[0]>=start&&p[0]<=end);
    });
    const values=series.flat().map(p=>p[1]); let ymin=Math.min(...values),ymax=Math.max(...values);
    const pad=(ymax-ymin)*.09||Math.abs(ymax)*.05||1;
    ymin-=pad; ymax+=pad;
    const x=t=>l+(w-l-r)*(t-t0)/(t1-t0);
    const y=v=>bottom-(bottom-top)*(v-ymin)/(ymax-ymin);
    const colors=dark?RG.darkPalette:RG.palette;
    let body=txt(l,12,unit)+txt(w-r,h-3,"t / s","end");
    for(const [a,b,state] of c.bands){
      const s=Math.max(a,t0),e=Math.min(b,t1);
      if(e>s)body+=rect(x(s),top,x(e)-x(s),bottom-top,dark?["#293d59","#39465b","#1d3e6a","#504336","#394368","#54393c"][state]:bandColors[state]);
    }
    const grid=dark?"#506c91":"#c6d6ea";
    for(let i=0;i<=4;i++){
      const v=ymin+i*(ymax-ymin)/4;
      body+=line(l,y(v),w-r,y(v),grid,'stroke-dasharray="3 4"')+txt(l-8,y(v)+4,fmt(v,2),"end");
    }
    for(let i=0;i<=6;i++){
      const t=t0+i*(t1-t0)/6;
      body+=line(x(t),top,x(t),bottom,grid,'stroke-opacity=".5"')+txt(x(t),bottom+17,fmt(t,2),"middle");
    }
    series.forEach((points,i)=>{
      const d=points.map(([k,v],j)=>`${j?"L":"M"}${x(c.time[k]).toFixed(2)},${y(v).toFixed(2)}`).join(" ");
      body+=`<path d="${d}" stroke="${colors[modes[i]]}" stroke-width="${i===1?1.9:1.5}" ${i===1?'stroke-dasharray="4 3"':""} fill="none" vector-effect="non-scaling-stroke"/>`;
    });
    body+=`<line class="cursor" y1="${top}" y2="${bottom}" stroke="currentColor" stroke-dasharray="2 2" visibility="hidden"/>`;
    el.innerHTML=svg(w,h,"三模式时序 · "+unit,body)+`<div class="plot-read" aria-live="off"></div>`;
    let k=start;
    const chart=el.querySelector("svg"),cursor=el.querySelector(".cursor"),read=el.querySelector(".plot-read");
    function update(i) {
      k=Math.max(start,Math.min(end,i));
      const t=c.time[k];cursor.setAttribute("x1",x(t));cursor.setAttribute("x2",x(t));cursor.setAttribute("visibility","visible");
      const state=c.bands.find(([a,b])=>t>=a&&t<b);
      read.textContent=`t ${fmt(t)} s · ${states[state?.[2]??0]}　`+series.map((p,j)=>{
        const sample=nearest(p,k);
        return `${names[modes[j]]} ${fmt(sample[1],2)} @ ${fmt(c.time[sample[0]])}s`;
      }).join("　");
    }
    chart.setAttribute("tabindex","0");
    chart.onpointermove=e=>{const pt=chart.createSVGPoint();pt.x=e.clientX;pt.y=e.clientY;const px=pt.matrixTransform(chart.getScreenCTM().inverse()).x;update(start+Math.round((px-l)/(w-l-r)*(end-start)));};
    chart.onkeydown=e=>{if(["ArrowLeft","ArrowRight"].includes(e.key)){e.preventDefault();update(k+(e.key==="ArrowRight"?1:-1));}};
    read.textContent="移动指针或使用方向键读取最近保留样本";
  }
  function bars(el,labels,series,unit,{log=false,title=""}={}) {
    const w=620,h=226,l=63,r=12,top=24,bottom=h-31;
    const values=series.flatMap(s=>s.values);
    const hi=Math.max(...values,1);
    const transform=v=>log?Math.log10(1+v):v;
    const limit=log?Math.ceil(transform(hi)):hi*1.08;
    const y=v=>bottom-transform(v)/limit*(bottom-top);
    const step=(w-l-r)/labels.length,groupWidth=step*.70;
    let body=txt(l,13,unit+(log?" · log₁₀(1+x)":""));
    for(let k=0;k<=4;k++){
      const v=log?10**(limit*k/4)-1:limit*k/4;
      body+=line(l,y(v),w-r,y(v),"#d6e1f0",'stroke-dasharray="3 3"')+txt(l-7,y(v)+4,fmt(v,2),"end");
    }
    labels.forEach((s,i)=>{
      if(labels.length<=8||i%2===0)body+=txt(l+step*(i+.5),bottom+18,s,"middle");
      series.forEach((a,j)=>{
        const v=a.values[i], bw=groupWidth/series.length, x=l+i*step+(step-groupWidth)/2+j*bw;
        body+=`<g><title>${esc(a.label)} · ${esc(s)} · ${fmt(v)} ${esc(unit)}</title>${rect(x,y(v),Math.max(1,bw-1.4),bottom-y(v),a.color)}</g>`;
      });
    });
    el.innerHTML=svg(w,h,title||unit,body);
  }
  return {wave,bars};
})();
