// Run the unmodified page script against a lightweight DOM and a fake GATT peripheral.
const fs=require('node:fs'),vm=require('node:vm'),assert=require('node:assert/strict');
const html=fs.readFileSync(__dirname+'/../controller/index.html','utf8');
const ino=fs.readFileSync(__dirname+'/../esp32_bridge/esp32_bridge.ino','utf8');
const elements={},listeners={},events={},writes=[];
let tick,now=0,block=false,resume;
function element(){
  return {children:[],style:{},classList:{toggle(){},add(){},remove(){}},
    appendChild(e){this.children.push(e)},setPointerCapture(){},
    getBoundingClientRect(){return {left:0,top:0,width:200,height:200}}};
}
for(const [,id] of html.matchAll(/ id="(\w+)"/g))elements[id]=element();
elements.height.value='38';elements.stride.value='50';
const stick=element();
const document={hidden:false,createElement:element,getElementById:id=>elements[id],
  querySelector:q=>q==='.stick-wrap'?stick:null,addEventListener:(k,f)=>listeners[k]=f};
const rx={async writeValue(buf){
  writes.push(new TextDecoder().decode(buf));
  if(block)await new Promise(resolve=>resume=resolve);
}};
const tx={addEventListener:(k,f)=>events[k]=f,async startNotifications(){}};
const peripheral={addEventListener:(k,f)=>events[k]=f,gatt:{
  connected:true,disconnect(){events.gattserverdisconnected()},
  async connect(){return {async getPrimaryService(uuid){
    assert(ino.includes(uuid.toUpperCase()));
    return {async getCharacteristic(id){assert(ino.includes(id.toUpperCase()));return id.startsWith('6e400002')?rx:tx}};
  }}}
}};
const ctx={document,window:{addEventListener:document.addEventListener},
  navigator:{bluetooth:{requestDevice:async()=>peripheral}},performance:{now:()=>now},
  TextEncoder,TextDecoder,setInterval:(fn,n)=>{assert.equal(n,100);tick=fn},
  setTimeout(){},clearTimeout(){}};
vm.runInNewContext(html.split('<script>')[1].split('</script>')[0],ctx);
const emit=s=>events.characteristicvaluechanged({target:{value:new TextEncoder().encode(s)}});
const flush=()=>new Promise(resolve=>setImmediate(resolve));
const point=(x,y)=>({pointerId:1,clientX:100+62*x,clientY:100+62*y,button:0});
(async()=>{
  for(let i=0;i<8;i++){
    let a=i*Math.PI/4;
    stick.onpointerdown(point(Math.cos(a),-Math.sin(a)));
    assert.equal(elements.cmd.textContent,'RHFGLJBK'[i]);
    stick.onpointerup(point(0,0));
  }
  assert.equal(writes.length,0);
  await elements.connectBtn.onclick();await flush();
  assert(elements.standBtn.disabled);emit('V2:IDLE');
  stick.onpointerdown(point(0,-1));assert.equal(writes.at(-1),'X');
  elements.standBtn.onclick();await flush();assert.equal(writes.at(-1),'S');
  emit('V2:READY');emit('PWR:6.80,1.50,10.20');assert.equal(elements.tWatts.textContent,'10.20');
  stick.onpointerdown(point(0,-.30));assert.equal(writes.at(-1),'S');
  stick.onpointermove(point(0,-1));await flush();assert.equal(writes.at(-1),'MF1003850');
  now+=100;tick();await flush();assert.equal(writes.at(-2),writes.at(-1));
  elements.height.value='43';elements.stride.value='20';
  stick.onpointermove(point(0,-.675));now+=100;tick();await flush();
  assert.equal(writes.at(-1),'MF0604320');
  stick.onpointercancel(point(0,0));await flush();assert.equal(writes.at(-1),'T');
  block=true;stick.onpointerdown(point(1,0));stick.onpointermove(point(-1,0));
  stick.onpointerup(point(0,0));block=false;resume();await flush();
  assert.deepEqual(writes.slice(-2),['MR1004320','T']);
  stick.onpointerdown(point(1,0));await flush();listeners.blur();await flush();
  assert.equal(writes.at(-1),'X');
  emit('V2:IDLE');elements.standBtn.onclick();await flush();emit('V2:READY');
  stick.onpointerdown(point(0,-1));await flush();now+=901;tick();await flush();
  assert.equal(writes.at(-1),'X');assert(elements.standBtn.disabled);
  emit('V2:LOCK');assert(elements.standBtn.disabled&&elements.restBtn.disabled);
  events.gattserverdisconnected();assert.equal(elements.statusTxt.textContent,'OFFLINE');
  console.log('Controller checks passed. BLE writes:',writes.join(' '));
})().catch(e=>{console.error(e);process.exitCode=1});
