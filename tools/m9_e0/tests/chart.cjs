// Offline interaction smoke test. Execute our own source, never code from an input HTML.
"use strict";
const fs=require("node:fs"), assert=require("node:assert/strict");
const html=fs.readFileSync(process.argv[2],"utf8");
const json=html.match(/<script id="plot-data" type="application\/json">(.+?)<\/script>/s)[1];
const model=JSON.parse(json);
assert(html.includes(fs.readFileSync(require.resolve("../chart.js"),"utf8")));
assert(!/<script[^>]+src=/.test(html));
assert.equal(model.plots.length,(html.match(/<figure id=/g)||[]).length);
class Element {
  constructor(){this.nodes={};this.children=[];}
  appendChild(el){this.children.push(el);}
  replaceChildren(){this.children=[];}
  setAttribute(key,value){this[key]=value;}
  querySelector(s){return this.nodes[s]??=new Element();}
  createSVGPoint(){return {matrixTransform(){return this;}};}
  getScreenCTM(){return {inverse(){return {};}};}
  setPointerCapture(){}
  scrollIntoView(){}
  click(){assert(this.href.startsWith("blob:")); this.clicked=true;}
}
const root=new Element(), el=s=>root.querySelector(s);
const phase={dataset:{start:"7",end:"9"}};
let anchor;
global.document={
  createElementNS(){return new Element();},
  createElement(){return (anchor=new Element());},
  getElementById(){return {textContent:json};},
  querySelector:el,
  querySelectorAll(){return [phase];}
};
global.XMLSerializer=class {serializeToString(){return "<svg/>";}};
require("../chart.js");
function panel(kind){return el("#fig"+model.plots.findIndex(p=>p.kind===kind));}
const space=panel("space").querySelector("svg");
const trace=svg=>svg.querySelector(".traces").children[0].d;
for(const i in model.plots){
  const svg=el("#fig"+i).querySelector("svg");
  assert(svg.querySelector(".axes").children.length>0);
  assert(!trace(svg).includes("NaN"));
}
const drag=(svg,x,y)=>{
  svg.onpointerdown({clientX:100,clientY:110});
  svg.onpointermove({clientX:x,clientY:y});
  svg.onpointerup({clientX:x,clientY:y});
};
const old=trace(space);
drag(space,200,200);
assert.notEqual(old,trace(space));
const time=panel("time").querySelector("svg");
drag(time,500,200);
assert(+el("#t0").value>0 && +el("#t1").value<model.duration);
time.ondblclick();
assert.equal(+el("#t0").value,0);
phase.onclick();
assert.equal(+el("#t0").value,7);
el("#all").onclick();
el("#t0").value=8; el("#t1").value=12; el("#apply").onclick();
assert.equal(+el("#t1").value,12);
time.onpointermove({clientX:250,clientY:120});
assert.match(panel("time").querySelector("output").textContent,/ s/);
panel("space").querySelector("button").onclick();
assert(anchor.clicked && anchor.download.endsWith(".svg"));
console.log("Chart data and interaction handlers OK",model.plots.length);
