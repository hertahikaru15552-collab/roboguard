"use strict";
RG.views=(()=>{
  const {data,modes,names,palette,darkPalette,states,bandColors,tasks,esc,fmt,label,grade,badge,mast,head,select,legend,rowsFor,icon}=RG;
  const main=document.querySelector("main"),$=s=>document.querySelector(s);
  const modeOptions=modes.map(m=>[m,names[m]]),caseOptions=data.cases.map((c,i)=>[i,label(c)]);
  const all=Object.values(data.matrix).flat();
  const ui={model:"UR5e",mode:"all",heat:"status",task:"tilted_wipe",condition:"combined",case:3,joint:2,channel:"torque",window:"full",fea:"UR5e-probe",percentile:"p99_us"};
  const channels={torque:["执行器力矩","N·m"],slew:["执行器力矩变化率","N·m/s"],force:["探针接触力 Fz","N"],tilt:["机身倾角","°"],age:["已采纳指令龄","ms"],sigma:["缩放雅可比最小奇异值","m"]};
  const fields=[["tracking_rmse_mm","轨迹 RMSE","mm"],["velocity_rmse_m_s","水平速度 RMSE","m/s"],["force_rmse_N","接触力 RMSE","N"],["contact_rate","接触率","%"],["applied_max_abs_dtau_Nm_s","执行器峰值 |dτ/dt|","N·m/s"],["applied_p99_abs_dtau_Nm_s","执行器 P99 |dτ/dt|","N·m/s"],["applied_D_rel_p3","执行器 D_rel · p=3","倍"],["applied_D_rel_p10_3","执行器 D_rel · p=10/3","倍"],["applied_saturation_ms","执行器饱和","ms"],["enabled_s","驱动使能","s"],["max_tilt_rad","最大机身倾角","rad"],["fall_s","首次跌倒","s"],["first_estop_s","首次急停","s"],["all_frames_applied_max_abs_dtau_Nm_s","含禁能撤矩的峰值","N·m/s"]];
  const jump=(hash,title)=>`<a class="link" href="#${hash}">${title} ↗</a>`;
  const seriesLegend=dark=>legend(modeOptions,dark?darkPalette:palette);
  const table=(headers,rows)=>`<div class="scroll"><table class="compact"><thead><tr>${headers.map(v=>`<th>${v}</th>`).join("")}</tr></thead><tbody>${rows.map(row=>`<tr>${row.map(v=>`<td>${v}</td>`).join("")}</tr>`).join("")}</tbody></table></div>`;
  const card=(i,t,value,detail)=>`<section class="card"><div class="tagline">${icon(i)}${t}</div><div class="metric">${value}</div><small>${detail}</small></section>`;
  const polled=data.ros.filter(r=>r.transport==="async");
  function overview(){
    const test=data.tests.Release,zero=Math.max(...Object.values(data.tests).map(r=>r.new+r.malloc));
    const c=data.cases.find(c=>c.condition==="burst_replay");
    const asyncFrames=Math.min(...polled.map(r=>r.frames)),matches=Math.min(...polled.map(r=>r.offline_fsm_match));
    const bench=data.bench.default, twelve=bench.find(r=>r.dof===12);
    const colors={pass:"#65ac90",warn:"#dcad55",fail:"#c78472"},keys=["pass","warn","fail"],titles=["正常完成","降级完成","未达任务判据"];
    main.innerHTML=mast("SYSTEM OVERVIEW","跨机型诊断总览","UR5e 与 Go2 闭环仿真的力矩保护、时序一致性与机械载荷。")+
    `<div class="kpis">${card("matrix","闭环运行",`${all.length}<em>组</em>`,Object.entries(data.matrix).map(([m,r])=>m+" "+r.length).join("　/　"))}
    ${card("bench","12 轴 · 1 kHz · P99",fmt(twelve.p99_us)+"<em>µs</em>",bench.map(r=>r.dof+" 轴 "+fmt(r.p50_us)+" / "+fmt(r.p99_us)).join("　")+"　(P50 / P99，µs)")}
    ${card("memory","热路径堆分配",`${zero}<em>次</em>`,`${test.dof} 轴 · ${fmt(test.steps)} 步 · 双构建`)}
    ${card("parity","跨语言最大误差",`${(test.error/10**Math.floor(Math.log10(test.error))).toFixed(2)}<span class="slash"> × 10</span><sup>${Math.floor(Math.log10(test.error))}</sup>`,`N·m　/　${fmt(test.frames)} 帧数值对拍`)}
    ${card("ros","ROS 2 状态一致",`${fmt(matches)}<span class="slash"> / ${fmt(asyncFrames)}</span>`,`Humble · ${polled.length} 组异步闭环，各组统计`)}</div>
    <div class="two"><section class="panel scope"><div class="eyebrow">SIGNAL MONITOR</div>${head("断连与重放 · 执行器力矩",`Go2　/　${esc(c.joints[2])}　/　全历程`,jump("wave","分析波形"))}
    ${seriesLegend(true)}<div class="plot" id="preview"></div></section>
    <section class="panel"><div class="eyebrow">TEST MATRIX</div>${head("闭环结果分布","各模式合计 · 含故障工况",jump("matrix","查看矩阵"))}
    ${Object.entries(data.matrix).map(([m,rows])=>{const counts=keys.map(k=>rows.filter(r=>grade(r.label)===k).length);return `<div class="split-head"><strong>${m}</strong><span class="tech">${rows.length} 组</span></div><div class="stack">${counts.map((n,i)=>`<i title="${titles[i]} ${n}" style="width:${100*n/rows.length}%;background:${colors[keys[i]]}"></i>`).join("")}</div>`;}).join("")}
    <div class="status-grid divider">${keys.map((k,i)=>`<span><i class="dot" style="background:${colors[k]}"></i>${titles[i]}</span><strong>${all.filter(r=>grade(r.label)===k).length}</strong>`).join("")}</div></section></div>
    <div class="two equal"><section class="panel">${head("C++20 控制周期","1 kHz · Release · 默认滤波配置",jump("bench","全部分位数"))}
    ${table(["自由度","P50 / µs","P99 / µs","单组步数"],data.bench.default.map(r=>[r.dof+" 轴",fmt(r.p50_us),fmt(r.p99_us),fmt(r.steps)]))}</section>
    <section class="panel">${head("ROS 2 异步闭环","对照离线 FSM · 每拍比对状态与受保护力矩")}
    ${table(["工况","一致帧","接收间隔 P99"],polled.map(r=>[({nominal:"零故障",delay_8:"8 ms 延迟",burst_replay:"断连与重放"})[r.case],fmt(r.offline_fsm_match)+" / "+fmt(r.frames),fmt(r.receiver_P99_ms)+" ms"]))}</section></div>`;
    RG.charts.wave($("#preview"),c,"torque",2,"N·m",{dark:true});
    main.querySelector('a[href="#wave"]').onclick=()=>{ui.case=data.cases.indexOf(c);ui.joint=2;ui.channel="torque";ui.window="full";};
  }
  function detail(rows){
    const metric=k=>fmt(rows[0][k])+" → "+fmt(rows[2][k]);
    const rmse=rows[0].task==="trot"?"velocity_rmse_m_s":"tracking_rmse_mm";
    const fieldRows=fields.filter(([k])=>rows.some(r=>k in r)).map(([k,t,u])=>[esc(t)+" <small>"+u+"</small>",...rows.map(r=>fmt(k==="contact_rate"&&k in r?100*r[k]:r[k]))]);
    return head(tasks[rows[0].task]+" · "+esc(rows[0].condition),"同初态、同故障种子　"+rows[0].seed)+
      table(["实测指标",...modes.map(m=>names[m])],[["主标签",...rows.map(r=>badge(r.label))],...fieldRows,["分类依据",...rows.map(r=>esc(r.reason))]])+
      `<div class="note">Raw → RoboGuard：峰值变化率 ${metric("applied_max_abs_dtau_Nm_s")} N·m/s，跟踪 RMSE ${metric(rmse)} ${rmse==="tracking_rmse_mm"?"mm":"m/s"}，使能时长 ${metric("enabled_s")} s。累计损伤比以该任务零故障 Raw 为基准。</div>
      <details><summary>查看三模式完整汇总字段</summary>${table(["源字段",...modes.map(m=>names[m])],Array.from(new Set(rows.flatMap(Object.keys))).sort().map(k=>[esc(k),...rows.map(r=>esc(r[k]??"—"))]))}</details>`;
  }
  const heats=[["status","状态标签"],["applied_max_abs_dtau_Nm_s","峰值变化率"],["applied_p99_abs_dtau_Nm_s","P99 变化率"],["applied_D_rel_p3","D_rel · p=3"],["enabled_s","使能时长"]];
  function matrix(){
    const rows=data.matrix[ui.model], taskNames=[...new Set(rows.map(r=>r.task))], conditions=[...new Set(rows.map(r=>r.condition))];
    if(!rows.some(r=>r.task===ui.task&&r.condition===ui.condition)){ui.task=rows[0].task;ui.condition=rows[0].condition;}
    const selected=()=>rowsFor({model:ui.model,task:ui.task,condition:ui.condition});
    main.innerHTML=mast("STABILITY MATRIX","稳定性边界矩阵","每个工况保留三种模式的独立判据与执行器载荷。")+
      `<section class="panel"><div class="filters"><div class="seg" aria-label="切换机型">${Object.keys(data.matrix).map(m=>`<button class="${ui.model===m?"on":""}" data-model="${m}">${m}</button>`).join("")}</div>
      ${select("mode","模式高亮",[["all","全部模式"],...modeOptions],ui.mode)}${select("heat","指标高亮",heats,ui.heat)}</div>
      <div class="caption">格内从左至右为 Raw、ClampOnly、RoboGuard。颜色表示状态；选择指标后显示数值，底线按同任务对数尺度着色。</div>
      <div class="matrix-wrap"><table class="compact matrix"><thead><tr><th>故障工况</th>${taskNames.map(t=>`<th>${tasks[t]}</th>`).join("")}</tr></thead><tbody></tbody></table></div></section>
      <section class="panel" id="case-detail" tabindex="-1"></section>`;
    const limits={};
    if(ui.heat!=="status")taskNames.forEach(t=>limits[t]=Math.max(...rows.filter(r=>r.task===t).map(r=>r[ui.heat])));
    $("table.matrix tbody").innerHTML=conditions.map(cond=>`<tr><td>${esc(cond)}</td>${taskNames.map(t=>{
      const group=modes.map(m=>rows.find(r=>r.task===t&&r.condition===cond&&r.mode===m));
      if(!group[0])return '<td class="hint">—</td>';
      return `<td><div class="triplet">${group.map(r=>{
        const val=r[ui.heat],heat=ui.heat==="status"?"transparent":`hsl(${173-150*Math.log1p(val)/(Math.log1p(limits[t])||1)} 55% 44%)`;
        const text=ui.heat==="status"?r.label:fmt(val,2);
        return `<button data-task="${t}" data-case="${cond}" data-mode="${r.mode}" class="chip ${grade(r.label)} ${ui.mode!=="all"&&ui.mode!==r.mode?"dim":""}" style="--heat:${heat}" title="${esc(names[r.mode]+" · "+r.label+" · RMSE "+fmt(r.tracking_rmse_mm??r.velocity_rmse_m_s)+(t==="trot"?" m/s":" mm")+" · D_rel(p=3) "+fmt(r.applied_D_rel_p3)+" · "+r.reason)}">${esc(text)}</button>`;
      }).join("")}</div></td>`;
    }).join("")}</tr>`).join("");
    function paint(){main.querySelectorAll(".triplet button").forEach(b=>b.classList.toggle("selected",b.dataset.task===ui.task&&b.dataset.case===ui.condition));$("#case-detail").innerHTML=detail(selected());}
    paint();
    main.querySelectorAll("[data-model]").forEach(b=>b.onclick=()=>{ui.model=b.dataset.model;matrix();});
    $("#mode").onchange=e=>{ui.mode=e.target.value;matrix();};$("#heat").onchange=e=>{ui.heat=e.target.value;matrix();};
    main.querySelectorAll(".triplet button").forEach(b=>b.onclick=()=>{ui.task=b.dataset.task;ui.condition=b.dataset.case;paint();$("#case-detail").focus({preventScroll:true});$("#case-detail").scrollIntoView({block:"start"});});
  }
  function caseControls(c){
    return select("case","对照工况",caseOptions,ui.case)+select("joint","关节 / Joint",c.joints.map((v,i)=>[i,v]),ui.joint);
  }
  function bindCase(change){
    $("#case").onchange=e=>{ui.case=Number(e.target.value);ui.joint=Math.min(ui.joint,data.cases[ui.case].joints.length-1);change();};
    $("#joint").onchange=e=>{ui.joint=Number(e.target.value);change();};
  }
  function wave(){
    const c=data.cases[ui.case],options=Object.keys(c.modes.raw);
    if(!options.includes(ui.channel))ui.channel="torque";
    const windows=[["full","全历程"],["first","前半段"],["last","后半段"]];
    main.innerHTML=mast("SIGNAL INSPECTOR","时序波形对比","三种模式共用仿真时间轴；背景色带来自 RoboGuard 的逐拍状态。")+
      `<section class="panel"><div class="filters">${caseControls(c)}${select("channel","遥测通道",options.map(k=>[k,channels[k][0]]),ui.channel)}${select("window","时间窗",windows,ui.window)}</div>
      ${head(channels[ui.channel][0],label(c))}${seriesLegend(false)}
      <div class="plot" id="large-wave"></div><div class="wave-metadata"><div class="keys">${states.slice(1).map((v,i)=>`<span style="background:${bandColors[i+1]}">${v}</span>`).join("")}</div><small class="caption">${fmt(c.time.length)} 原始帧 · 按桶保留峰谷</small></div></section>
      <section class="panel">${detail(rowsFor(c))}</section>`;
    const mid=Math.floor(c.time.length/2);
    RG.charts.wave($("#large-wave"),c,ui.channel,ui.joint,channels[ui.channel][1],{start:ui.window==="last"?mid:0,end:ui.window==="first"?mid:c.time.length-1});
    bindCase(wave);$("#channel").onchange=e=>{ui.channel=e.target.value;wave();};$("#window").onchange=e=>{ui.window=e.target.value;wave();};
    $("#joint").disabled=!["torque","slew"].includes(ui.channel);
  }
  function fatigue(){
    const c=data.cases[ui.case],hist=c.spectra[ui.joint],rows=rowsFor(c);
    const pair=[["raw","Raw"],["roboguard","RoboGuard"]],fea=data.fea.find(item=>item.model+"-"+item.tag===ui.fea);
    const peak=fea.peak_by_absolute_value;
    main.innerHTML=mast("LOAD SPECTRUM","机械载荷谱与 FEA","按连续使能段计雨流，按原始仿真时刻提取离线边界载荷。")+
      `<section class="panel"><div class="filters">${caseControls(c)}</div><div class="two equal"><div>${head("关节雨流幅值分布",esc(c.joints[ui.joint])+" · 执行器力矩 · 横轴为幅值箱左边界，N·m")}${legend(pair,palette)}<div id="hist" class="plot"></div></div>
      <div>${head("整机相对损伤比","分母为同任务零故障 Raw · 按所有关节累加")}${legend(pair,palette)}<div id="damage" class="plot"></div>
      ${table(["模式","p = 3","p = 10/3"],[rows[0],rows[2]].map(r=>[names[r.mode],fmt(r.applied_D_rel_p3),fmt(r.applied_D_rel_p10_3)]))}</div></div>
      <div class="note">在相同几何、材料和载荷路径假设下，D_rel 比较 Σn·(range/2)ᵖ。半循环权重为 0.5。停机缩短有效载荷历程；绝对应力与寿命预测还需几何传递关系和材料数据。</div></section>
      <section class="panel">${head("FEA 边界载荷导出","世界系接触载荷与关节坐标系力矩 · 原始窗口无重采样")}
      <div class="filters">${select("fea","数据集",data.fea.map(f=>[f.model+"-"+f.tag,f.model+" / "+f.tag]),ui.fea)}</div>
      <dl class="fea-fields">${[["试验",fea.trial],["坐标系",fea.coordinate_frame],["参考点",fea.reference_point],["采样",`${fmt(fea.samples)} 点 · ${fmt(fea.sampling_rate_Hz)} Hz · ${fea.sampled_window_s.map(v=>fmt(v)).join("–")} s`],["SHA-256",fea.loads_csv_sha256]].map(([k,v])=>`<dt>${k}</dt><dd class="tech">${esc(v)}</dd>`).join("")}</dl>
      ${table(["通道","绝对峰值","时刻 / s"],Object.entries(peak).map(([k,v])=>[esc(k),fmt(v.absolute_value)+" "+esc(fea.channel_units[k]||(k==="force_norm_N"?"N":"N·m")),fmt(v.time_s)]))}
      <div class="dl"><a class="action" download href="${fea.url}/loads.csv">↓ 载荷 CSV</a><a class="action" download href="${fea.url}/metadata.json">↓ metadata.json</a></div></section>
      <section class="panel">${head("Stage 2 独立校验","ASTM 九点算例与合成冲击请求")}${table(["同一合成时序","峰值 / N·m/s","P99 / N·m/s","D_rel · p=3","D_rel · p=10/3"],pair.map(([m,name])=>{const v=data.synthetic[m];return [name,fmt(v.max_abs_dtau_Nm_s),fmt(v.p99_abs_dtau_Nm_s),fmt(v.D_rel["3"]),fmt(v.D_rel["10/3"])];}))}
      <p class="rule">合成损伤比分母为低频参考。九点序列 ${esc(data.rainflow.history.join(", "))} 计得 ${fmt(data.rainflow.cycles.reduce((a,c)=>a+c[2],0))} 个加权循环；Stage 2 pytest 通过 ${data.rainflow.tests} 项。</p></section>`;
    RG.charts.bars($("#hist"),hist.edges.slice(0,-1).map(x=>fmt(x,2)),pair.map(([m,name])=>({label:name,values:hist.counts[m],color:palette[m]})),"加权循环数");
    RG.charts.bars($("#damage"),["p=3","p=10/3"],[rows[0],rows[2]].map(r=>({label:names[r.mode],values:[r.applied_D_rel_p3,r.applied_D_rel_p10_3],color:palette[r.mode]})),"D_rel",{log:Math.max(rows[0].applied_D_rel_p3,rows[0].applied_D_rel_p10_3)>100});
    bindCase(fatigue);$("#fea").onchange=e=>{ui.fea=e.target.value;fatigue();};
  }
  function bench(){
    const configs=Object.keys(data.bench),labels={default:"默认投影","total-absolute-power":"整机绝对功率耦合"};
    const percs=[["p50_us","P50"],["p95_us","P95"],["p99_us","P99"],["p99_9_us","P99.9"]];
    const active=percs.find(([k])=>k===ui.percentile)[1],budget=RG.period*1e6;
    main.innerHTML=mast("RUNTIME PROFILING","C++20 实时性微基准","Release · -O3 · 完整 step() 耗时，包含向遥测 FIFO 入队。")+
      `<section class="panel">${head("控制周期耗时",`每配置每轴数 ${fmt(data.bench.default[0].steps)} 步 · ${fmt(1/RG.period)} Hz 控制预算`)}
      <div class="filters">${select("percentile","分位数",percs,ui.percentile)}</div>${legend([["raw",labels.default],["roboguard",labels["total-absolute-power"]]],palette)}
      <div class="two equal"><div class="plot" id="bench-chart"></div><div><h3>${active} 占单周期预算</h3><p class="caption">每周期 ${fmt(budget)} µs</p>
      ${table(["轴数","默认","功率耦合"],data.bench.default.map((r,i)=>[r.dof,fmt(100*r[ui.percentile]/budget,4)+"%",fmt(100*data.bench["total-absolute-power"][i][ui.percentile]/budget,4)+"%"]))}</div></div></section>
      <section class="panel">${head("原始测量分位数","单位 µs；主机调度和缓存状态会影响尾部耗时。")}
      ${table(["配置","轴数","步数",...percs.map(v=>v[1])],configs.flatMap(k=>data.bench[k].map(r=>[labels[k],r.dof,fmt(r.steps),...percs.map(([p])=>fmt(r[p]))])))}</section>`;
    RG.charts.bars($("#bench-chart"),data.bench.default.map(r=>r.dof+" 轴"),configs.map((k,i)=>({label:labels[k],color:i?palette.roboguard:palette.raw,values:data.bench[k].map(r=>r[ui.percentile])})),"µs");
    $("#percentile").onchange=e=>{ui.percentile=e.target.value;bench();};
  }
  return {overview,matrix,wave,fatigue,bench};
})();
