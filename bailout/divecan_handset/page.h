#pragma once
static const char PAGE[] PROGMEM = R"HTML(<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>DiveCAN bench handset</title>
<style>
:root{--bg:#0d1416;--panel:#152024;--line:#2a393e;--ink:#e8f0ef;--dim:#93a6a8;--ok:#6fd6a0;--warn:#ffc55c;--bad:#ff8577;--act:#8fd3e8}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--ink);font:16px/1.45 system-ui,sans-serif}
main{max-width:980px;margin:auto;padding:16px;display:grid;gap:16px}
main>*{min-width:0}
header{display:flex;flex-wrap:wrap;gap:8px 16px;align-items:center;justify-content:space-between}
h1{font-size:1.15rem;margin:0}h2{font-size:1rem;margin:0 0 12px}
.warn{color:var(--warn);margin:0}
#power{font-weight:650}
.cells{display:grid;grid-template-columns:repeat(4,1fr);gap:8px}
.cell,section{background:var(--panel);border:1px solid var(--line);border-radius:8px;padding:14px}
.cell b{display:block;font-size:clamp(1.7rem,7vw,3rem);line-height:1.15;font-variant-numeric:tabular-nums}
.cell span,dt,label{color:var(--dim);font-size:.875rem}
.cell span{display:block}
.cell.out{border-color:var(--warn)}.cell.out b{color:var(--warn)}
.cell.bad{border-color:var(--bad)}.cell.bad b{color:var(--bad)}
.cols{display:grid;grid-template-columns:1fr 1fr;gap:16px}
dl{display:grid;grid-template-columns:auto 1fr;gap:6px 16px;margin:0}
dd{margin:0;text-align:right;font-variant-numeric:tabular-nums}
.row{display:flex;flex-wrap:wrap;gap:8px;align-items:end;margin-bottom:12px}
button,input{font:inherit;color:inherit;background:var(--bg);border:1px solid var(--line);border-radius:6px;padding:9px 12px;min-height:44px}
button{cursor:pointer}button:hover:not(:disabled){border-color:var(--act)}button:disabled{opacity:.45;cursor:default}
button.go{background:var(--act);color:#08262e;border-color:var(--act);font-weight:600}
input{width:104px;display:block}
:focus-visible{outline:2px solid var(--act);outline-offset:2px}
#msg{min-height:1.45em;margin:0;color:var(--warn)}
#log{height:300px;overflow:auto;font:13px/1.6 ui-monospace,Consolas,monospace}
#log div{white-space:pre}#log .n{color:var(--warn)}#log .s{color:var(--act)}
@media(max-width:700px){.cols{grid-template-columns:1fr}.cells{grid-template-columns:1fr 1fr}}
</style></head><body><main>
<header><h1>DiveCAN bench handset</h1><span id="power" role="status">Loading</span></header>
<p class="warn">Bench testing only. The head can fire the solenoid by itself, so disconnect the solenoid or the oxygen first.</p>
<div class="cells" id="cells"></div>
<div class="cols">
<section><h2>Head</h2><dl id="info"></dl></section>
<section><h2>Controls</h2>
<div class="row"><button class="go" id="on">Turn head on</button><button id="off">Shut head down</button></div>
<div class="row"><label>Setpoint (bar)<input id="sp" type="number" min="0.4" max="1.6" step="0.05" value="0.70"></label><button id="spb">Set setpoint</button></div>
<div class="row"><label>Pressure (mbar)<input id="atm" type="number" min="500" max="1100" value="1013"></label><button id="atmb">Set pressure</button></div>
<div class="row"><label>Cal gas O2 (%)<input id="fo2" type="number" min="1" max="100" value="100"></label><button id="calb">Calibrate cells</button></div>
<p id="msg" role="status"></p></section>
</div>
<section><div class="row" style="justify-content:space-between;align-items:center"><h2 style="margin:0">Bus traffic</h2><button id="pause">Pause log</button></div><div id="log" tabindex="0"></div></section>
</main><script>
const $=i=>document.getElementById(i);let seq=0,paused=false,fails=0;
const bar=v=>v==null?'--':v==255?'FAIL':(v/100).toFixed(2);
function tile(name,val,sub,cls){
  const d=document.createElement('div');d.className='cell '+cls;
  for(const[t,x]of[['span',name],['b',val],['span',sub]]){const e=document.createElement(t);e.textContent=x;d.append(e)}
  return d}
function draw(r){
  const s=r.state,c=r.can;
  $('power').textContent=c.ok?s.power:'MCP2515 not answering';
  $('power').style.color=!c.ok?'var(--bad)':s.linked?'var(--ok)':s.on?'var(--warn)':'var(--dim)';
  const t=[0,1,2].map(i=>{
    const v=s.ppo2?s.ppo2[i]:null,out=s.mask!=null&&!(s.mask>>i&1);
    return tile('Cell '+(i+1),bar(v),(s.mv?(s.mv[i]/100).toFixed(2)+' mV':'no data')+(out?', voted out':''),v==255?'bad':out?'out':'')});
  const needs=s.ppo2&&s.ppo2.every(v=>v==255);
  t.push(tile('Consensus PPO2',bar(s.consensus),needs?'needs calibration':s.consensus==null?'no data':'bar',s.consensus==255?'bad':''));
  $('cells').replaceChildren(...t);
  const tank=v=>(v/10).toFixed(1)+' bar',rows=[
    ['Name',s.name||'--'],['Type',s.type?s.type+', firmware '+s.fw:'--'],
    ['Battery',s.battery==null?'--':(s.battery/10).toFixed(1)+' V, '+s.batteryText.toLowerCase()],
    ['Setpoint in use',bar(s.headSetpoint)],['Setpoint requested',bar(s.setpoint)],
    ['Solenoid',s.solenoid||'--'],['Calibration',s.cal],
    ['Bus Enable',(s.enable?'Pulled low':'Released')+', reads '+(c.enHigh?'high':'low')],
    ['Frames in / out',c.rx+' / '+c.tx],['Unacknowledged',c.noAck],['Missed (overflow)',c.overflows],['MCP2515 dropouts',c.dropouts],['Garbled',c.garbled],
    ['CAN errors in / out',c.rec+' / '+c.tec]];
  if(s.serial)rows.splice(2,0,['Serial',s.serial]);
  if(s.tankO2!=null)rows.push(['O2 tank',tank(s.tankO2)]);
  if(s.tankDil!=null)rows.push(['Diluent tank',tank(s.tankDil)]);
  $('info').replaceChildren(...rows.flatMap(([k,v])=>{
    const a=document.createElement('dt'),b=document.createElement('dd');a.textContent=k;b.textContent=v;return[a,b]}));
  $('on').disabled=s.on;$('off').disabled=!s.on;$('calb').disabled=!s.linked||s.calBusy;
  const L=$('log');
  if(r.seq<seq)L.replaceChildren();
  seq=r.seq;
  if(paused)return;
  const end=L.scrollHeight-L.scrollTop-L.clientHeight<40;
  for(const e of r.log){
    const d=document.createElement('div'),tm=(e.t/1000).toFixed(2).padStart(8);
    d.className=['','s','n'][e.k];
    d.textContent=e.k==2?tm+'  '+e.m:tm+(e.k?'  OUT ':'  IN  ')+e.id+'  '+e.d.padEnd(23)+'  '+e.m;
    L.append(d)}
  while(L.childElementCount>400)L.firstChild.remove();
  if(end)L.scrollTop=L.scrollHeight}
async function poll(){
  try{
    const r=await fetch('/api/state?since='+seq,{signal:AbortSignal.timeout(3000)});
    draw(await r.json());fails=0}
  catch(e){if(++fails>2){
    $('power').textContent='No contact with ESP32';$('power').style.color='var(--bad)';
    for(const b of document.querySelectorAll('.cell b,dd'))b.textContent='--'}}
  setTimeout(poll,500)}
async function cmd(c,v){
  $('msg').textContent='';
  try{
    const r=await fetch('/api/cmd',{method:'POST',body:new URLSearchParams({c,v:v??''})});
    if(!r.ok)$('msg').textContent=await r.text();
    return r.ok}
  catch(e){$('msg').textContent='No contact with ESP32';return false}}
$('on').onclick=()=>cmd('on');$('off').onclick=()=>cmd('off');
$('spb').onclick=()=>cmd('sp',Math.round($('sp').value*100));
$('atmb').onclick=()=>cmd('atm',$('atm').value);
$('calb').onclick=async()=>{
  const f=$('fo2').value,p=$('atm').value;
  if(!confirm('This overwrites the calibration stored in the head.\n\nAre all cells sitting in '+f+'% O2 at '+p+' mbar?'))return;
  if(await cmd('atm',p))await cmd('cal',f)};
$('pause').onclick=()=>{paused=!paused;$('pause').textContent=paused?'Resume log':'Pause log'};
poll();
</script></body></html>)HTML";
