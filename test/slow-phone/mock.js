// Fake Bluefy: native side queues every notification and hands them to the page one at a time (own task each)
window.__q=[];window.__stat={busy:0,n:0,writes:[],wdelay:5};
class Ch extends EventTarget{constructor(n){super();this.n=n;this.value=null}
 async startNotifications(){(window.__chs[this.n]=window.__chs[this.n]||[]).push(this);return this}
 async writeValueWithResponse(b){await new Promise(r=>setTimeout(r,__stat.wdelay));__stat.writes.push([performance.now(),new TextDecoder().decode(b)]);if(window.__onw)__onw(new TextDecoder().decode(b))}
 async writeValueWithoutResponse(b){__stat.writes.push([performance.now(),new TextDecoder().decode(b)]);if(window.__onw)__onw(new TextDecoder().decode(b))}
 async writeValue(b){return this.writeValueWithResponse(b)}}
window.__chs={};
window.__deliver=(n,s)=>{const b=new TextEncoder().encode(s);const l=(window.__chs[n]||[]).slice(-1);for(const c of l){c.value=new DataView(b.buffer);c.dispatchEvent(new Event('characteristicvaluechanged'))}};
const dev=new EventTarget();dev.name='Cobra Box';dev.gatt={connect:async()=>({getPrimaryService:async()=>({getCharacteristic:async u=>new Ch(+String(u).slice(7,8))})}),disconnect(){}};
window.__dev=dev;
Object.defineProperty(navigator,'bluetooth',{value:{getDevices:async()=>[dev],requestDevice:async()=>dev}});
// frames like firmware v2.7
window.mkFrames=(tick,t,seq)=>{const cyc=t%40,wot=cyc>30&&cyc<36,r=wot?2500+700*(cyc-30):1500+900*Math.sin(t*.7)+300*Math.sin(t*3),m=30+25*Math.sin(t*.1),o=[];
 const S=seq!=null?',"s":'+seq:'';
 o.push(tick%20?`{"f":"G","x":null,"y":null,"r":${r.toFixed(0)},"m":${m.toFixed(1)}${S}}`:`{"f":"G","i":0,"x":null,"y":null,"am":0.00,"bm":0.00,"lm":0.00,"r":${r.toFixed(0)},"m":${m.toFixed(1)},"gp":0,"gs":0,"gm":null,"cl":-1,"rg":0,"ts":0${S}}`);
 if(!(tick&1)) o.push(`{"f":"A","rpm":${r.toFixed(0)},"mph":${m.toFixed(1)},"g":${1+Math.floor(t/7)%5},"tp":${wot?90:20+(t*3|0)%9},"afr":${(14.7+Math.sin(t)).toFixed(2)},"oil":${(50+5*Math.sin(t)).toFixed(0)},"fp":null,"spk":${(25+5*Math.sin(t)).toFixed(1)},"ect":190,"iat":80,"eg":4,"ov":2.10,"obd":1${tick%20?'':`,"oh":30,"om":0,"qh":0,"qn":0,"as":1,"ka":0,"kc":0,"od":1.0,"os":0,"of":0,"rr":1,"up":${Math.floor(t)}`}}`);
 else if((tick&3)===1){const k=(tick>>2)%5;o.push([
 `{"f":"B","mpg":22.1,"trip":19.4,"mi":${(t/90).toFixed(1)},"gal":9.1,"fv":2.10,"ff":2.11,"vb":14.1,"sf":2,"st":3,"sr":3200,"sn":${Math.floor(t/7)},"park":0,"wl":0,"wr":0,"flo":0,"fhi":0,"ac":0,"tm":19.0,"ma":18.8,"rg":170,"tc":4.20,"mf":88,"pr":4.99,"odo":101234.5,"os":1,"ol":1500,"oi":3000}`,
 `{"f":"C","rs":0,"el":null,"ft":null,"t30":null,"t60":null,"t100":null,"e8":null,"m8":null,"e4":null,"m4":null,"r37":null}`,
 `{"f":"D","al":0,"slot":0,"pn":${Math.floor(t/40)},"ps":5.0,"r0":2500,"r1":6500,"a0":12.1,"a1":12.9,"s0":20.0,"s1":28.0,"ih":90,"ol":55,"f0":null,"f1":null,"ic":0,"iv":3.20,"ip":0,"ifl":0,"io":4,"im":0,"ir":3250,"id":1,"it":0.0,"mn":90000,"my":0,"mc":"0,0,0,0,0,0,0,0"}`,
 `{"f":"E","df":4,"dt":3,"dr":2800,"dg":2900,"ds":88,"da":80,"dn":${Math.floor(t/15)},"t6":null,"lr":null,"ls":null,"lw":null,"lm":null,"lpg":null,"lsc":null,"lt":0,"q":0,"lg":0,"lgs":0}`,
 `{"f":"F","pn":${Math.floor(t/40)},"sh":"","ss":0,"tg":"6500,6500,6500,6500"}`][k])}
 return o};
