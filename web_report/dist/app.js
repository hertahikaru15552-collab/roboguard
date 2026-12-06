"use strict";
(()=>{
  const nav={overview:"诊断总览",matrix:"稳定性矩阵",wave:"时序波形",fatigue:"载荷谱与 FEA",bench:"实时性基准"};
  const menu=document.querySelector("#nav");
  menu.innerHTML=Object.entries(nav).map(([id,name])=>`<a class="nav-item" href="#${id}">${RG.icon(id)}<span>${name}</span></a>`).join("");
  function render(){
    const route=location.hash.slice(1), id=Object.hasOwn(nav,route)?route:"overview";
    document.querySelector("#current").textContent=nav[id];
    for(const a of menu.querySelectorAll("a")){
      const active=a.hash==="#"+id;
      a.classList.toggle("active",active);if(active)a.setAttribute("aria-current","page");else a.removeAttribute("aria-current");
    }
    RG.views[id]();window.scrollTo(0,0);document.title=nav[id]+" · RoboGuard";
  }
  const dialog=document.querySelector("#sources");
  document.querySelector("#source-open").onclick=()=>{
    document.querySelector("#source-list").innerHTML=Object.entries(RG.data.sources).map(([p,h])=>`<div>${RG.esc(p)}<small>${h}</small></div>`).join("");
    dialog.showModal();
  };
  window.addEventListener("hashchange",render);render();
})();
