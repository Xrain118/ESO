// Usage: node verify.cjs ISOLATED_SITE_PATH [browser executable]. Requires playwright-core.
const {chromium}=require('playwright-core'),fs=require('fs'),path=require('path');
const {pathToFileURL,fileURLToPath}=require('url');
if (!process.argv[2]) throw new Error('Supply an isolated copy of docs/site as the first argument');
const root=fs.realpathSync(process.argv[2]), failures=[], assets=new Set(),refs=new Map();
const all=fs.readdirSync(root,{recursive:true}).map(f=>path.join(root,f)).filter(f=>fs.statSync(f).isFile());
const docs=all.filter(x=>x.endsWith('.html')), ids=new Map();
const within=f=>f.startsWith(root+path.sep)&&!path.relative(root,f).startsWith('..');
const stats={files:all.length,bytes:0,largest:0,pages:0,images:0,tables:0,svg:0,canvas:0,links:0,inline:0,records:0,network:0};
const fail=(url,m)=>failures.push([path.relative(root,url),String(m).slice(0,210)]);
for(const f of all){
 const n=fs.statSync(f).size;
 stats.bytes+=n;stats.largest=Math.max(stats.largest,n);
 if(fs.lstatSync(f).isSymbolicLink()||!within(fs.realpathSync(f))||n>=10000000||n===0||!/(\.html|\.css|\.js|\.png|\.svg|\.webp|\.jpe?g)$/.test(f))fail(f,'unexpected file');
 if(!/\.(html|css|js|svg)$/.test(f))continue;
 const t=fs.readFileSync(f,'utf8');
 const bad=t.match(/file:\/{1,3}|wsl\.localhost|\/home\/|\/mnt\/|[CDE]:[\\/]|https?:\/\/(?!www\.w3\.org\/)|@import\s|\bfetch\s*\(|XMLHttpRequest|__DATA__/i);
 if(bad)fail(f,'path or network: '+bad[0]);
 for(const m of t.matchAll(/url\(\s*['"]?([^)'"]+)/g))if(!/^(#|data:)/.test(m[1]))validate(f,m[1]);
}
function validate(base,ref){
 if(!ref||/^(?:[a-z][a-z+.-]*:|[\\/])/i.test(ref))return fail(base,'not relative '+ref);
 try{
 const url=new URL(ref,pathToFileURL(base)), f=fileURLToPath(url);
 if(!within(f)||!fs.existsSync(f)||!fs.statSync(f).isFile())return fail(base,'missing '+ref);
 const arr=refs.get(base)||[];arr.push([f,decodeURIComponent(url.hash.slice(1))]);refs.set(base,arr);stats.links++;
 }catch(error){fail(base,error)}
}
(async()=>{
const browser=await chromium.launch({executablePath:process.argv[3]||'C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe',headless:true,args:['--disable-background-networking']});
try {
const ctx=await browser.newContext({offline:true,serviceWorkers:'block',viewport:{width:1420,height:940}});
await ctx.route('**/*',r=>{
 const u=r.request().url();
 if(u.startsWith('file:')&&within(fileURLToPath(u)))return r.continue();
 if(u.startsWith('data:'))return r.continue();
 stats.network++;fail(root,u);return r.abort();
});
let cursor=0;
async function worker(){
 const p=await ctx.newPage();let file;
 p.on('pageerror',e=>fail(file,'script: '+e.message));p.on('console',e=>{if(e.type()==='error')fail(file,'console: '+e.text())});
 p.on('requestfailed',r=>fail(file,'request: '+r.url()));
 while(cursor<docs.length){
  file=docs[cursor++];
  try{
   await p.goto(pathToFileURL(file).href,{waitUntil:'load',timeout:18000});
   const res=await p.evaluate(async()=>{
    const a=q=>[...document.querySelectorAll(q)],bad=[];
    for(const tab of a('button[role=tab]')){
      tab.click();await new Promise(r=>requestAnimationFrame(()=>requestAnimationFrame(r)));
      const panel=document.getElementById(tab.getAttribute('aria-controls'));
      if(tab.getAttribute('aria-selected')!=='true'||!panel||panel.hidden||!panel.querySelector('svg path,svg line,svg circle,svg rect'))bad.push('tab '+tab.id);
    }
    const imgs=a('img');await Promise.all(imgs.map(im=>im.decode().catch(()=>bad.push('cannot decode '+im.getAttribute('src').slice(0,90)))));
    if(imgs.some(im=>!im.naturalWidth||!im.naturalHeight))bad.push('broken image');
    if(document.body.innerText.trim().length<12)bad.push('empty body');
    for(const t of a('table'))if(![...t.querySelectorAll('td')].some(el=>el.textContent.trim()))bad.push('empty table '+t.outerHTML.slice(0,110));
    for(const c of a('canvas')){const data=c.getContext('2d').getImageData(0,0,c.width,c.height).data;if(!data.some((v,i)=>i%4===3&&v))bad.push('blank canvas')}
    for(const s of a('svg'))if(!s.querySelector('path,rect,line,polyline,polygon,circle,ellipse,text,use,image'))bad.push('empty SVG');
    const urls=[], add=e=>{if(e.startsWith('data:image/'))return; urls.push(e)};
    for(const el of a('*'))for(const k of ['href','src','xlink:href','poster','data-src','action','srcset','srcdoc'])if(el.hasAttribute(k))add(el.getAttribute(k));
    const cat=document.querySelector('#file-data,#files[type="application/json"]');let records=0;
    if(cat){
      const v=JSON.parse(cat.textContent);
      for(const row of (Array.isArray(v)?v:Object.values(v).flat())){
       records++;const link=row[2];
       if(typeof link==='string'){if(!link.startsWith(':'))add(link)}
       else if(!Number.isInteger(link)||!bundles[link])bad.push('missing bundle '+row[0]);
      }
      if(!records)bad.push('empty catalogue');
      if(document.querySelector('#query')){
       if(!a('.filepanel').length)bad.push('missing panels');
       for(const box of a('.filepanel')){box.open=true;box.dispatchEvent(new Event('toggle'));if(!box.querySelector('.filerows').childElementCount)bad.push('empty filepanel');box.open=false}
       const q=document.querySelector('#query');q.value='B5';q.dispatchEvent(new Event('input'));q.value='';q.dispatchEvent(new Event('input'));
      }else if(!a('#results .pair').length)bad.push('empty legacy results');
    }
    for(const span of a('small[title^="外部归档"]')){
      const code=span.textContent.match(/外档 (\d{3})/);
      if(!code||!a('.offline-notes li').some(li=>li.textContent.startsWith('外档 '+code[1]+'　')))bad.push('missing archive legend');
    }
    const chart=a('#r1303 [data-batch]');
    for(const b of chart){b.click();if(a('#r1303 svg polyline').length!==3||b.getAttribute('aria-pressed')!=='true')bad.push('plot toggle')}
    for(const el of a('select')){if(el.options.length>1){el.selectedIndex=1;el.dispatchEvent(new Event('change',{bubbles:true}));}}
    for(const el of a('button[onclick],button[data-t]'))el.click();
    for(const el of a('input[type=range]')){el.value=el.max;el.dispatchEvent(new Event('input',{bubbles:true}))}
    return {bad,urls,records,ids:a('[id]').map(i=>i.id),tables:a('table').length,images:imgs.length,svg:a('svg').length,canvas:a('canvas').length,inline:imgs.filter(i=>i.src.startsWith('data:')).length};
   });
   for(const k of ['records','tables','images','svg','canvas','inline'])stats[k]+=res[k];stats.pages++;
   for(const err of res.bad)fail(file,err);for(const u of res.urls)validate(file,u);ids.set(file,new Set(res.ids));
  }catch(e){fail(file,e.stack)}
 }
 await p.close();
}
await Promise.all(Array.from({length:5},worker));
for(const [base,urls] of refs)for(const [f,id] of urls)if(id&&f.endsWith('.html')&&!ids.get(f)?.has(id))fail(base,'missing anchor '+path.relative(root,f)+'#'+id);
const queue=[path.join(root,'index.html')];while(queue.length){const f=queue.pop();if(assets.has(f))continue;assets.add(f);for(const [g] of refs.get(f)||[])queue.push(g)}
for(const f of all)if(!assets.has(f))fail(f,'unreachable');
if (stats.pages!==docs.length||stats.pages<387||stats.records<29883) fail(root, 'Incomplete delivery or catalogue');
console.log(JSON.stringify({stats,reachable:assets.size,errors:failures.length,failures:failures.slice(0,70)},null,2));
process.exitCode=failures.length?1:0;
}finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
