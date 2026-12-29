// All text supplied by the operator is outside this data block.
(() => {
"use strict";
const model = JSON.parse(document.getElementById("plot-data").textContent);
const left=86, top=64, width=649, height=187, right=left+width, bottom=top+height;
const colors=["#117e78","#c45931","#475baf","#965093"];
const timeMin=document.querySelector("#t0"), timeMax=document.querySelector("#t1");
const charts=[], NS="http://www.w3.org/2000/svg";
const clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
const fmt=x=>Number(x.toPrecision(4)).toString();
function elem(g,tag,attrs,text){
  const child=document.createElementNS(NS,tag);
  for(const [key,value] of Object.entries(attrs)) child.setAttribute(key,value);
  if(text!==undefined) child.textContent=text;
  g.appendChild(child);
}
function select(a,b){
  if(!Number.isFinite(a+b) || a>=b) return;
  a=clamp(a,0,model.duration); b=clamp(b,0,model.duration);
  if(a>=b) return;
  timeMin.value=a.toFixed(4); timeMax.value=b.toFixed(4);
  for(const chart of charts) if(chart.link) chart.draw(a,b);
}
function init(p,i){
  const panel=document.querySelector("#fig"+i), svg=panel.querySelector("svg");
  const axes=svg.querySelector(".axes"), traces=svg.querySelector(".traces");
  const info=panel.querySelector("output");
  const space=p.kind==="space", xy=space||p.kind==="xy";
  const link=xy||p.kind==="time", names=xy?["轨迹"]:p.labels;
  let yaw=Math.PI/6,pitch=Math.PI/6,drag=null,limits=null,window=[0,model.duration];
  const toPoint=r=>{
    if(!r) return null;
    if(space){
      const [,n,e,h]=r;
      return [e*Math.cos(yaw)+n*Math.sin(yaw),
              (n*Math.cos(yaw)-e*Math.sin(yaw))*Math.sin(pitch)+h*Math.cos(pitch)];
    }
    return xy?r.slice(1):r;
  };
  function draw(a,b){
    window=[a,b];
    const data=p.points.map(r=>r&&(a===null||(r[0]>=a&&r[0]<=b))?toPoint(r):null);
    let xmin=Infinity,ymin=Infinity,xmax=-Infinity,ymax=-Infinity;
    for(const row of data) if(row){
      xmin=Math.min(row[0],xmin); xmax=Math.max(row[0],xmax);
      for(const y of row.slice(1)) if(y!==null){ymin=Math.min(ymin,y); ymax=Math.max(ymax,y);}
    }
    axes.replaceChildren(); traces.replaceChildren(); limits=null;
    if(!isFinite(ymin)){
      elem(axes,"text",{x:370,y:165,"text-anchor":"middle"},"选区内没有可用样本");
      return;
    }
    if(a!==null&&!xy){xmin=a;xmax=b;}
    if(xmin===xmax){xmin-=.5;xmax+=.5;}
    if(ymin===ymax){ymin-=.5;ymax+=.5;}
    if(xy){
      const k=1.1*Math.max((xmax-xmin)/width,(ymax-ymin)/height);
      xmin=(xmin+xmax-k*width)/2; xmax=xmin+k*width;
      ymin=(ymin+ymax-k*height)/2; ymax=ymin+k*height;
    }else{
      const padding=(ymax-ymin)*.07;
      ymin-=padding; ymax+=padding;
    }
    limits=[xmin,xmax];
    const x=t=>left+width*(t-xmin)/(xmax-xmin), y=v=>bottom-height*(v-ymin)/(ymax-ymin);
    if(p.kind==="time") for(const [l,r,c] of model.bands){
      const start=Math.max(l,xmin),end=Math.min(r,xmax);
      if(end>start) elem(axes,"rect",{x:x(start),width:Math.max(.7,x(end)-x(start)),y:top,height,fill:c,opacity:.09});
    }
    for(let k=0;k<5;k++){
      const ax=left+width*k/4,ay=bottom-height*k/4;
      elem(axes,"path",{stroke:"#dfe8ee",d:"M"+left+" "+ay+"H"+right+"M"+ax+" "+top+"V"+bottom});
      elem(axes,"text",{x:ax,y:273,"text-anchor":"middle"},fmt(xmin+(xmax-xmin)*k/4));
      elem(axes,"text",{x:77,y:ay+4,"text-anchor":"end"},fmt(ymin+(ymax-ymin)*k/4));
    }
    names.forEach((_,j)=>{
      let path="",move=true;
      for(const row of data){
        if(!row||row[j+1]==null){move=true;continue;}
        path+=(move?"M":"L")+x(row[0]).toFixed(2)+" "+y(row[j+1]).toFixed(2)+(move?"h.1":"");
        move=false;
      }
      elem(traces,"path",{d:path,stroke:colors[j],"stroke-width":1.7,"stroke-linecap":"round",fill:"none"});
    });
    if(space){
      // Orientation triad in the same orthographic projection as the trajectory.
      [[1,0,0],[0,1,0],[0,0,1]].forEach((u,j)=>{
        const [dx,dy]=toPoint([0,...u]);
        elem(axes,"path",{d:"M132 112l"+dx*23+" "+(-dy*23),stroke:colors[j],"stroke-width":2});
        elem(axes,"text",{x:132+dx*34,y:116-dy*34,"text-anchor":"middle",fill:colors[j]},p.labels[j]);
      });
    }
  }
  function coord(e){
    const pt=svg.createSVGPoint(); pt.x=e.clientX; pt.y=e.clientY;
    return pt.matrixTransform(svg.getScreenCTM().inverse());
  }
  function value(x){return limits[0]+clamp((x-left)/width,0,1)*(limits[1]-limits[0]);}
  svg.onpointerdown=e=>{
    if(!limits||(!space&&xy)) return;
    svg.setPointerCapture(e.pointerId); drag=coord(e);
  };
  svg.onpointermove=e=>{
    if(!limits) return;
    const pt=coord(e);
    if(space&&drag){
      yaw+=(pt.x-drag.x)*.012; pitch=clamp(pitch+(pt.y-drag.y)*.012,-1.55,1.55);
      drag=pt; draw(...window);
      return;
    }
    if(xy) return;
    const t=value(pt.x);
    if(drag){info.textContent="选择区间　"+fmt(value(drag.x))+" → "+fmt(t);return;}
    let best=null;
    for(const r of p.points) if(r&&r[0]>=limits[0]&&r[0]<=limits[1]&&(!best||Math.abs(r[0]-t)<Math.abs(best[0]-t))) best=r;
    if(best) info.textContent=fmt(best[0])+(p.kind==="freq"?" Hz":" s")+"　"+names.map((name,j)=>name+" "+(best[j+1]==null?"—":fmt(best[j+1]))).join("　");
  };
  svg.onpointerup=e=>{
    if(drag&&limits&&!xy){
      const pt=coord(e),a=value(drag.x),b=value(pt.x);
      if(Math.abs(pt.x-drag.x)>5&&a!==b) (link?select:draw)(Math.min(a,b),Math.max(a,b));
    }
    drag=null;
  };
  svg.onpointercancel=()=>{drag=null;};
  svg.ondblclick=()=>{
    yaw=pitch=Math.PI/6;
    if(link) select(0,model.duration); else draw(null,null);
  };
  panel.querySelector("button").onclick=()=>{
    const blob=new Blob([new XMLSerializer().serializeToString(svg)],{type:"image/svg+xml;charset=utf-8"});
    const a=document.createElement("a"); a.href=URL.createObjectURL(blob);
    a.download=p.title+".svg"; a.click(); setTimeout(()=>URL.revokeObjectURL(a.href),3000);
  };
  charts.push({link,draw});
  if(!link||model.duration===0) draw(null,null);
}
model.plots.forEach(init);
document.querySelector("#apply").onclick=()=>select(+timeMin.value,+timeMax.value);
document.querySelector("#all").onclick=()=>select(0,model.duration);
for(const button of document.querySelectorAll("[data-start]"))
  button.onclick=()=>{select(+button.dataset.start,+button.dataset.end); document.querySelector("#plots").scrollIntoView();};
select(0,model.duration);
})();
