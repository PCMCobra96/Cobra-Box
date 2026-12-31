// Slow phone: node slow.js <root> <fw 27|28> <cpu throttle> <ms each message takes the browser> <seconds> [w h]
const {chromium}=require('playwright'),http=require('http'),fs=require('fs'),path=require('path');
const [root,fw,rate,bridge,secs,w,h]=[process.argv[2],...process.argv.slice(3).map(Number)];
const srv=http.createServer((q,r)=>{const f=path.join(root,q.url.split('?')[0].replace(/^\/$/,'/index.html'));fs.readFile(f,(e,b)=>{if(e){r.writeHead(404);return r.end()}r.writeHead(200,{'content-type':f.endsWith('html')?'text/html':f.endsWith('js')?'text/javascript':'application/octet-stream'});r.end(b)})}).listen(0);
(async()=>{const b=await chromium.launch(),c=await b.newContext({viewport:{width:w||390,height:h||844},deviceScaleFactor:3,isMobile:true,hasTouch:true}),p=await c.newPage();
 const errsJs=[];p.on('pageerror',e=>errsJs.push(e.message));await p.route('**/cdn.jsdelivr.net/**',r=>r.abort());
 await p.addInitScript({path:__dirname+'/mock.js'});await p.goto('http://localhost:'+srv.address().port+'/');await p.waitForTimeout(1500);
 const cdp=await c.newCDPSession(p);await cdp.send('Emulation.setCPUThrottlingRate',{rate});
 const r=await p.evaluate(({secs,fw,bridge})=>new Promise(res=>{let tick=0,seq=0,ack=0,acks=false,ackT=0,seen=performance.now(),last=0,start=performance.now(),done=false,fr=0;const q=[],lag=[],mc=new MessageChannel();let run=false,sent=0,frees=0;
  window.__onw=t=>{seen=performance.now();if(t.startsWith('hi ')&&fw>=28){ack=+t.slice(3);acks=true;ackT=seen}};
  (function f(){fr++;if(!done)requestAnimationFrame(f)})();
  const next=()=>{if(performance.now()<frees){setTimeout(next,Math.max(0,frees-performance.now()));return}const x=q.shift();if(x){lag.push([performance.now()-start,performance.now()-x[0]]);__deliver(1,x[1]);frees=performance.now()+bridge}if(q.length)mc.port2.postMessage(0);else run=false};mc.port1.onmessage=next;
  const iv=setInterval(()=>{const now=performance.now();if(!last)last=now;let guard=0;
   while(guard++<400){const page=now-seen<6000,step=page?50:1000;if(now-last<step)break;
    if(page&&acks&&seq-ack>=12&&(now-ackT<=2000||now-last<500)){last=Math.max(last,now-50);break}
    last+=step;if(now-last>500)last=now; seq++;tick++;const t=(now-start)/1000;let fs=mkFrames(tick,t+5,fw>=28?seq:null);
    fs=fs.map(s=>s.replace(/"up":(\d+)/,(m,u)=>`"up":${Math.floor(now/1000)}`+(fw>=28?`,"t":${Math.round(now)}`:'')));
    if(!page)fs=fs.slice(0,2);for(const s of fs){q.push([now,s]);sent++}}
   if(q.length&&!run){run=true;mc.port2.postMessage(0)}
   if(now-start>secs*1000){clearInterval(iv);done=true;const at=(a,b)=>{const l=lag.filter(x=>x[0]>=a*1000&&x[0]<b*1000).map(x=>x[1]).sort((x,y)=>x-y);return l.length?+(l[l.length>>1]/1000).toFixed(2):null};
    res({medianLagBy10s:Array.from({length:Math.ceil(secs/10)},(_,i)=>at(i*10,i*10+10)),max:+(Math.max(...lag.map(x=>x[1]))/1000).toFixed(2),perSec:Math.round(lag.length/secs),left:q.length,fps:Math.round(fr/secs),pill:document.getElementById('connTxt').textContent,rpm:document.getElementById('rpm').textContent,errs:errs.map(e=>e.t)})}},5)}),{secs,fw,bridge});
 console.log(path.basename(root)||'new','fw',fw,'cpu/'+rate,'bridge',bridge,w||'upright',JSON.stringify(r),errsJs.join('|'));
 if(process.env.SHOT)await p.screenshot({path:process.env.SHOT});
 await b.close();srv.close()})();
