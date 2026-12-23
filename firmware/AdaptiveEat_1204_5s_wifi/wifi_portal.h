#pragma once
#include <WiFi.h>
#include "local_config.h"
static_assert(sizeof(LOCAL_AP_PASSWORD) >= 9 && sizeof(LOCAL_AP_PASSWORD) <= 64, "Set a private 8-63 character AP password in local_config.h");
#include <WebServer.h>
#include <DNSServer.h>

// Externs from main AdaptiveEat sketch
extern uint16_t gEatSpeed;
extern uint16_t gLevelSpeed;
extern uint8_t  gAssistPct;
extern uint8_t  gTorquePct;
extern int16_t  gRestPos[3];
extern int16_t  gBowlPos[3];
extern int16_t  gMouthPos[3];
extern int16_t  gPresentPos[3];
extern bool     gArmed;
extern bool     gLevelArmed;
extern bool     gPaused;
extern uint8_t  gEatPhaseRaw();
extern float    gSpoonRoll(), gSpoonPitch(), gForearmRoll(), gForearmPitch();
extern void     saveWebTuningParams();
extern void     resetWebTuningParams();
extern void     applyTorquePctLive();
extern bool     disarmAll(const char* reason);
extern bool     webTeachPoint(uint8_t which, int16_t* savedPosOut = nullptr, const char** errOut = nullptr); // 0=rest, 1=bowl, 2=mouth
extern void     triggerEatOnce();
extern void     togglePauseAction();

static DNSServer gDns;
static WebServer gWeb(80);
#include "trial125.h"
static bool gWifiReady = false;

static const char PORTAL_HTML[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>辅助进食 · 手机控制</title>
<style>
*{box-sizing:border-box}
body{margin:0;background:#0e1726;color:#e8f1fa;font:14px/1.45 -apple-system,"PingFang SC","Microsoft YaHei",sans-serif;padding:12px 12px 28px}
.top{display:flex;justify-content:space-between;align-items:center;margin-bottom:10px}
.title{font-size:18px;font-weight:700}.title span{color:#34d399}
.badge{padding:4px 10px;border-radius:99px;font-size:12px;font-weight:600;background:#1e293b;border:1px solid #334155}
.b-ok{background:#064e3b;color:#6ee7b7;border-color:#059669}
.b-warn{background:#78350f;color:#fcd34d;border-color:#d97706}
.b-bad{background:#7f1d1d;color:#fca5a5;border-color:#dc2626}
.card{background:#162235;border:1px solid #263852;border-radius:14px;padding:13px;margin-bottom:11px}
.card h2{margin:0 0 10px;font-size:15px;color:#93c5fd;display:flex;justify-content:space-between;align-items:center}
.sub{font-size:12px;color:#94a3b8}
.grid2{display:grid;grid-template-columns:1fr 1fr;gap:8px}
.grid3{display:grid;grid-template-columns:1fr 1fr 1fr;gap:8px}
.stat{background:#0f1928;border:1px solid #1f3047;border-radius:10px;padding:8px 10px;text-align:center}
.stat small{display:block;color:#94a3b8;font-size:11px}
.stat b{font:700 15px Consolas,monospace;color:#f8fafc}
.row{margin-bottom:12px}
.row:last-child{margin-bottom:0}
.lbl{display:flex;justify-content:space-between;font-size:14px;margin-bottom:5px}
.lbl b{font-family:Consolas,monospace;color:#38bdf8}
input[type=range]{width:100%;height:30px;accent-color:#38bdf8;margin:0}
button{font:inherit;font-weight:600;padding:13px 10px;border-radius:11px;border:1px solid #334155;background:#1e2f47;color:#f1f5f9;cursor:pointer}
button:disabled{opacity:.42}button:active{transform:scale(.97)}
.go{background:#059669;border-color:#34d399;color:#fff;font-size:16px}
.pause{background:#b45309;border-color:#f59e0b;color:#fff;font-size:16px}
.danger{background:#dc2626;border-color:#f87171;color:#fff;width:100%;margin-top:8px;font-size:15px}
.save{background:#0284c7;border-color:#38bdf8;color:#fff}
.toast{position:fixed;left:50%;bottom:16px;transform:translateX(-50%);background:#0f172a;border:1px solid #38bdf8;color:#e0f2fe;padding:8px 16px;border-radius:99px;font-size:13px;opacity:0;transition:opacity .2s;pointer-events:none}
.toast.show{opacity:1}
</style>
</head>
<body>
<style>
#browser138{margin:0 0 12px;padding:10px 12px;border:1px solid #33546b;border-radius:12px;background:#142538}#url138{font-size:17px;color:white;user-select:all;-webkit-user-select:all}#browser138 a,#copy138{display:block;text-align:center;background:#135684;color:white;font-size:14px;line-height:22px;padding:9px 0;border:1px solid #4d87aa;border-radius:8px;text-decoration:none}#browser138 .grid2{margin:7px 0}#note138{color:#d4e5ef;font-size:12px}
#choices138{max-height:210px;overflow:auto;display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:6px;padding:6px;background:#0d1929}#test125 #choices138 button,#histPick{background:#203a52;color:#fff;border:1px solid #557389;margin:0;min-height:44px}#test125 #choices138 button[aria-pressed=true]{background:#a4f5dc;color:#082f2d}.unit136,.unit136 option{color:#102338!important;background:#f3f8ff!important;color-scheme:light}
</style>
<section id="browser138"><span id="url138">http://192.168.4.1/</span><div class="grid2"><a id="go138" href="http://192.168.4.1/" target="_blank" rel="noopener noreferrer">用浏览器打开</a><button id="copy138" onclick="copy138url()">复制网址</button></div><div id="note138" role="status">导出请用系统浏览器。若未跳转，请复制网址到浏览器打开。</div></section>
<div class="top">
  <div class="title">辅助进食 <span>手机控制</span></div>
  <div class="badge" id="stBadge">连接中…</div>
</div>

<div class="card">
  <h2>一键控制 <span class="sub" id="phaseTxt">待机</span></h2>
  <div class="grid2">
    <button class="go" onclick="act('/api/eat','开始吃一次')">开始吃一次</button>
    <button class="pause" id="pauseBtn" onclick="act('/api/pause','已切换暂停/继续')">暂停 / 继续</button>
  </div>
  <button class="danger" onclick="estop()">急停卸力</button>
  <div id="stopInfo" role="alert"></div>
  <section style="margin-top:10px;padding:10px 12px;border-radius:10px;background:#0e1726">
    <div style="display:flex;align-items:center;justify-content:space-between"><strong>肘部电机 ID1</strong><span id="fb153" style="color:#fcd34d">等待反馈</span></div>
    <div style="margin:5px 0">实际位置　<b id="raw153" style="font:700 26px monospace;color:#6ee7b7">—</b> 步</div>
    <div id="cont154"></div><div id="single153">单圈位置　—</div><div id="lim153" style="color:#bbd0e7">限位寄存器 9–12　—</div>
  </section>
  <button id="unlock" hidden onclick="unlockStop()">解除急停并恢复保平</button>
</div>

<div class="card">
  <h2>三点位置设定 <span class="sub">单圈位置  <b id="p1" style="color:#38bdf8">—</b></span></h2>
  <div class="grid3" style="margin-bottom:9px">
    <div class="stat"><small>手肘位</small><b id="vRest">—</b></div>
    <div class="stat"><small>碗位</small><b id="vBowl">—</b></div>
    <div class="stat"><small>嘴位</small><b id="vMouth">—</b></div>
  </div>
  <div class="grid3">
    <button class="teach-btn" onclick="teach('rest')">设为手肘位</button>
    <button class="teach-btn" onclick="teach('bowl')">设为碗位</button>
    <button class="teach-btn" onclick="teach('mouth')">设为嘴位</button>
  </div>
  <div class="sub" style="margin-top:7px">卸力未确认时请切断舵机电源，勿手动扳动。</div>
</div>

<div class="card">
  <h2>速度与力度</h2>
  <div class="row">
    <div class="lbl"><span>速度</span><b id="vEatSpd">560</b></div>
    <input type="range" id="eatSpd" min="150" max="800" step="10" value="560" oninput="upd()">
  </div>
  <div class="row">
    <div class="lbl"><span>力度</span><b id="vTorque">85 %</b></div>
    <input type="range" id="torquePct" min="30" max="95" step="5" value="85" oninput="upd()">
  </div>
  <div class="grid2" style="margin-top:10px">
    <button class="save" onclick="saveParams()">保存到板子</button>
    <button onclick="resetParams()">恢复默认</button>
  </div>
</div>

<div class="card">
  <div class="grid2">
    <div class="stat"><small>勺座姿态 (R/P)</small><b id="spAng">—</b></div>
    <div class="stat"><small>前臂姿态 (R/P)</small><b id="faAng">—</b></div>
  </div>
</div>

<style>.unit136{margin:4px 0 6px;padding:6px 9px;font-size:16px;border:1px solid #617b95;border-radius:8px;background:#172b43;color:white;width:100%}#test125 input{width:100%;min-width:0;background:#0e1726;color:white;border:1px solid #476081;padding:10px;border-radius:8px;font:inherit}#test125 .grid2>*{min-width:0}#test125 svg{width:100%;height:78px}#test125 .stat{padding:9px 6px}#test125 p{margin:9px 0}#test125 button{width:100%;margin:5px 0}#test125 strong{color:#6ee7b7}#live125{color:#fcd34d}#test125 .sub{color:#b5c6d9}#test125 [hidden]{display:none}</style>
<button id="open125" class="save" style="width:100%" onclick="openTest()">对比测试</button>
<section id="test125" class="card" hidden>
<h2>对比测试 <span class="sub">同一份量 · 同一起止姿势</span></h2>
<div id="live125" role="status"></div>
<p class="sub">自动会带动机械臂完成一轮。手动会卸力，请先支撑手臂，看到卸力确认再开始，回到起始位后点结束。手动结束保持锁定，恢复保平需在上方解除急停。</p>
<div class="grid2"><button id="auto125" class="go" onclick="send125('start',0)">自动进食</button><button id="manual125" class="save" onclick="send125('start',1)">手动进食</button></div>
<button id="end125" class="save" hidden onclick="send125('end',1)">结束手动</button>
<button id="pause125" class="pause" hidden onclick="act('/api/pause','切换暂停')">暂停</button>
<button class="danger" onclick="estop()">急停卸力</button>
<p class="sub">主板收指令起计时，含准备及暂停，单次上限 120 秒。自动测试请保持页面前台，主板超过 4 秒未收到页面心跳会中断并尝试卸力。未确认急停时请立即断电。</p>
<div class="grid2" id="pair125"></div>
<div class="sub">勺子姿态（°）　<span style="color:#34d399">● 横滚</span>　<span style="color:#60a5fa">● 俯仰</span>　横轴为各组经过时间，纵轴共用刻度。前臂及各阶段见 CSV。</div>
<button id="export125" onclick="export125()">导出对比和动作 CSV</button>
<div class="sub">上方各显示最近一次。切换单位后请重新填写，保存才生效。请定期导出备份。</div><p id="disk" role="status"></p><button id="histBtn" onclick="browse128()">历史记录</button>
<div id="past128" hidden style="padding:12px;background:#0e1726;border-radius:12px">
<div style="display:flex;gap:8px;align-items:center"><button id="histPick" aria-expanded="false" aria-controls="choices138" onclick="picker138()">切换记录 ▾</button><select hidden id="histId" aria-label="记录编号" style="font:inherit;padding:10px;width:100%;background:#172b43;color:white;border-radius:8px" onchange="browse128(+this.value)"></select><button id="latest128" onclick="browse128()">最新一条</button></div>
<div hidden id="choices138"></div><div id="histInfo"></div><div id="histPlot"></div>
本次洒落量<div id="unitBox136"></div><label><input id="pastWeight" inputmode="decimal" placeholder="未填写"></label>
<div class="grid2"><button id="histSave" class="save" onclick="write128()">保存数据</button><button id="histCSV" onclick="download128()">导出此条</button></div><p id="pastMsg" role="status"></p></div>
<p id="msg125" role="alert"></p></section>

<div class="toast" id="toast">已更新</div>
<script>
const $=id=>document.getElementById(id);
const PHASES=['待机','去碗位','倾斜舀饭','肘部舀取','抬平勺子','送往嘴边','嘴边停留','回手肘位','手动','暂停','先回手肘位'];

let cmpState=null, sending125=false, curves=[null,null],fetching125=false;
const groups125=['自动 · 辅助开','手动 · 辅助关'],status125=['待测试','记录中','已完成','已中断'],phase125=[...PHASES.slice(0,8),'手动','暂停','回手肘位'];
function qty136(v){return v===-1?'':v<=-2?-v-2:v/1000}
function label136(v){return v===-1?'':v<=-2?'个':'克'}
function unit136(k){return `<select aria-label="洒落量单位" class="unit136" id="unit${k}" onchange="mode136('${k}',true)"><option value="g">克</option><option value="pc">个</option></select>`}
function mode136(k,clear){let e=$(k==='H'?'pastWeight':'gram'+k),pc=$('unit'+k).value==='pc';e.inputMode=pc?'numeric':'decimal';e.placeholder=pc?'填整数':'最多三位小数';if(clear)e.value=''}
function restore136(k,v){$('unit'+k).value=v<=-2?'pc':'g';mode136(k,false);$(k==='H'?'pastWeight':'gram'+k).value=qty136(v)}
function valid136(value,unit,msg){let pc=unit==='pc';if((pc?/^\d{1,5}$/:/^\d{1,5}(\.\d{1,3})?$/).test(value)&&+value<=10000)return true;$(msg).textContent=pc?'请填 0–10000 的整数个数':'请填 0–10000 克，最多三位小数';return false}
$('unitBox136').innerHTML=unit136('H');
$('pair125').innerHTML=groups125.map((name,i)=>`<div class="stat"><strong>${name}</strong><p id="res${i}"></p><div id="plot${i}"></div>洒落量${unit136(i)}<label><input id="gram${i}" inputmode="decimal" placeholder="未填写" maxlength="9"></label><button id="save${i}" onclick="send125('save',${i})">保存数据</button><small id="weight${i}"></small></div>`).join('');

let past=null,gen128=0,writing128=false;
async function copy138url(){
 const el=$('url138'),sel=window.getSelection(),r=document.createRange();r.selectNodeContents(el);sel.removeAllRanges();sel.addRange(r);let ok=false;
 try{ok=document.execCommand('copy')}catch(e){}
 if(!ok&&navigator.clipboard)try{await navigator.clipboard.writeText(el.textContent);ok=true}catch(e){}
 if(ok)sel.removeAllRanges();$('note138').textContent=ok?'已复制，请粘贴到系统浏览器地址栏。':'请长按上方网址复制，再粘贴到系统浏览器。';
}
const android138=/Android/i.test(navigator.userAgent);
if(android138)$('go138').href='intent://192.168.4.1/#Intent;scheme=http;action=android.intent.action.VIEW;category=android.intent.category.BROWSABLE;S.browser_fallback_url=http%3A%2F%2F192.168.4.1%2F;end';
$('go138').onclick=e=>{if(window.preview138||cmpState?.cmp[1]>=0||cmpState?.armed){e.preventDefault();$('note138').textContent=window.preview138?'演示不连接设备。':'请先结束测试，再打开浏览器。'}};
function hide138(){$('choices138').hidden=true;$('histPick').setAttribute('aria-expanded','false')}
function picker138(){let box=$('choices138');if(!box.hidden){hide138();return}if(!cmpState||writing128||cmpState.armed||cmpState.cmp[1]>=0)return;
 box.replaceChildren();for(let i=cmpState.history[0];i>0;i--){let b=document.createElement('button');b.className='entry138';b.textContent='第 '+i+' 次';b.setAttribute('aria-pressed',String(i===+$('histId').value));b.onclick=()=>{if(!cmpState||writing128||cmpState.armed||cmpState.cmp[1]>=0)return;hide138();browse128(i)};box.append(b)}box.hidden=false;box.scrollTop=0;$('histPick').setAttribute('aria-expanded','true')}
function historyUI(s){
 let [n,ok,max]=s.history,run=s.cmp[1]>=0||s.armed;
 $('disk').textContent=!ok?'主板存储不可用，请立即导出可见记录。':n>=max?`存满 ${n} 次，已停止新测试，请导出。`:`已存 ${n} / ${max} 次 · 主板断电保留`;
 if(!ok||n>=max)$('auto125').disabled=$('manual125').disabled=true;
 if(!ok)$('save0').disabled=$('save1').disabled=true;
 $('histBtn').disabled=!n||!!run;if(run||writing128)hide138();$('histPick').disabled=$('histId').disabled=$('latest128').disabled=!!run||writing128;
 if(run&&!$('past128').hidden){gen128++;past=null;$('past128').hidden=true}
 $('unitH').disabled=$('histSave').disabled=$('pastWeight').disabled=!ok||!!run||writing128||past?.meta[2]!==2;
 $('histCSV').disabled=!!run||!past||writing128;
 if($('histId').options.length!==n){let old=$('histId').value;$('histId').replaceChildren();for(let i=n;i;i--)$('histId').add(new Option('第 '+i+' 次',i));if(old&&+old<=n)$('histId').value=old}
 if(past&&past.rev!==s.cmp[0]&&!writing128&&!run)browse128(past.meta[0]);
}
async function browse128(id=cmpState?.history[0]){
 if(!cmpState||!id||cmpState.cmp[1]>=0)return;let token=++gen128,rev=cmpState.cmp[0];past=null;$('past128').hidden=false;hide138();$('histPick').textContent='第 '+id+' 次 ▾';$('histId').value=String(id);$('pastWeight').value='';$('histPlot').replaceChildren();$('histInfo').textContent='读取中…';$('pastMsg').textContent='';historyUI(cmpState);
 async function get(url){let ctl=new AbortController(),t=setTimeout(()=>ctl.abort(),3000);try{let r=await fetch(url,{cache:'no-store',signal:ctl.signal});if(!r.ok||token!==gen128)throw Error();return await r.json()}finally{clearTimeout(t)}}
 try{let meta=await get('/api/history?id='+id),[,m,st,ms,mg,n]=meta,pts=[];
 while(pts.length<n){let rows=await get(`/api/trace?history=1&mode=${m}&id=${id}&from=${pts.length}`);if(!rows.length)throw Error();pts.push(...rows)}
 if(token!==gen128||!cmpState)return;past={meta,pts,rev};$('histInfo').textContent=`${groups125[m]} · ${status125[st]} · ${(ms/1000).toFixed(3)} 秒 · ${n} 点 · ${mg===-1?'未填写':qty136(mg)+' '+label136(mg)}`;
 restore136('H',mg);let peak=Math.max(10,...pts.flatMap(p=>[Math.abs(p[1]),Math.abs(p[2])]));
 $('histPlot').innerHTML=`<svg viewBox="0 0 300 80"><path d="M0 40H300" stroke="#617081"/>${['#34d399','#60a5fa'].map((col,k)=>`<polyline fill="none" stroke="${col}" stroke-width="1.8" points="${pts.map(p=>`${2+296*p[0]/(ms||1)},${40-36*p[k+1]/peak}`).join(' ')}"/>`).join('')}</svg><div class="sub">勺子横滚 / 俯仰　±${peak/10}°</div>`;historyUI(cmpState);
 }catch(e){if(token===gen128)$('histInfo').textContent='读取失败，请重新选择。'}
}
async function write128(){
 if(!cmpState||!past||writing128)return;let [id,mode]=past.meta,grams=$('pastWeight').value.trim(),rev=past.rev;
 const unit=$('unitH').value;if(!valid136(grams,unit,'pastMsg'))return;
 writing128=true;historyUI(cmpState);let ctl=new AbortController(),tm=setTimeout(()=>ctl.abort(),3500);
 try{let r=await fetch('/api/compare',{method:'POST',body:new URLSearchParams({op:'save',mode,rev,id,grams,unit}),signal:ctl.signal});$('pastMsg').textContent=await r.text()}
 catch(e){$('pastMsg').textContent='写入未确认，请重新查看'}finally{clearTimeout(tm);writing128=false;loadState(false)}
}
function download128(){if(!past)return;let [id,m,st,ms,mg]=past.meta;let rows=['记录号,模式,状态,总用时ms,洒落量,单位,经过ms,阶段,勺横滚°,勺俯仰°,前臂横滚°,前臂俯仰°',...past.pts.map(p=>[id,groups125[m],status125[st],ms,qty136(mg),label136(mg),p[0],phase125[p[5]],...p.slice(1,5).map(v=>v/10)].join(','))];let a=document.createElement('a');a.href=URL.createObjectURL(new Blob(['\ufeff'+rows.join('\r\n')],{type:'text/csv;charset=utf-8'}));a.download='进食记录_'+id+'.csv';a.click();setTimeout(()=>URL.revokeObjectURL(a.href),5000)}

function openTest(){let t=$('test125');t.hidden=!t.hidden;if(!t.hidden){if(cmpState)draw125(cmpState);t.scrollIntoView({block:'start'})}}
async function send125(op,m){
 if(!cmpState||sending125||pendingStop)return;
 const [rev,active,...r]=cmpState.cmp,id=r[m][0],grams=$('gram'+m).value.trim();
 const unit=$('unit'+m).value;if(op==='save'&&!valid136(grams,unit,'msg125'))return;

 sending125=true;draw125(cmpState);const epoch=++stopEpoch;
 let ctl=new AbortController(),timer=setTimeout(()=>ctl.abort(),3200);
 try{const resp=await fetch('/api/compare',{method:'POST',body:new URLSearchParams({op,mode:m,rev,id,grams,unit}),signal:ctl.signal});const text=await resp.text();if(epoch===stopEpoch)$('msg125').textContent=text}
 catch(e){if(epoch===stopEpoch)unknown('操作未确认，请检查设备')}
 finally{clearTimeout(timer);sending125=false;loadState(false)}
}
let lastPulse154=-1000;
function draw125(s){
 cmpState=s;const [rev,a,...rows]=s.cmp,run=a>=0;
 $('open125').disabled=false;
 if(a===0&&!document.hidden&&!pendingStop&&performance.now()-lastPulse154>=550){lastPulse154=performance.now();fetch('/api/compare',{method:'POST',body:new URLSearchParams({op:'pulse',mode:0,rev,id:rows[0][0]})}).catch(()=>{});}
 if(run){for(let e of document.querySelectorAll('.card:not(#test125) button:not(.danger):not(#pauseBtn),input[type=range]'))e.disabled=true;$('unlock').hidden=true;$('test125').hidden=false;clearTimeout(pushT)}
 if($('test125').hidden)return;
 $('auto125').disabled=run||sending125||!!(s.locked||s.paused||s.armed||!s.level);
 $('manual125').disabled=run||sending125||!!(s.paused||s.armed||(s.locked&&!(s.verified&&s.saved)));
 $('end125').hidden=a!==1;$('end125').disabled=sending125||a!==1;
 $('pause125').hidden=a!==0;$('pause125').textContent=s.paused?'继续':'暂停';
 if(!run&&rows.some(r=>r[1]===3)&&$('msg125').textContent.includes('开始'))$('msg125').textContent='测试中断，请检查设备';
 $('live125').textContent=a===1?'三轴已确认卸力 · 手动记录中':a===0?(s.paused?'已暂停，计时继续':PHASES[s.phase]):s.locked?$('stopInfo').textContent:s.paused?'已暂停':s.level?'待机保平，可开始测试':'请检查保平和传感器状态';
 rows.forEach(([id,st,ms,mg,n],i)=>{
 const input=$('gram'+i);if(input.dataset.key!==String(id)+'/'+mg){restore136(String(i),mg);input.dataset.key=id+'/'+mg}
 $('unit'+i).disabled=input.disabled=$('save'+i).disabled=run||sending125||st!==2;
 $('weight'+i).textContent=mg===-1?'未填写':'已保存 · '+qty136(mg)+' '+label136(mg)+(qty136(mg)===0?'（无洒落）':'');
 $('res'+i).textContent=status125[st]+(st?' · '+(ms/1000).toFixed(2)+' 秒 · '+n+' 点':'');
 if(curves[i]?.id!==id){curves[i]=null;$('plot'+i).replaceChildren()}
 });
 historyUI(s);
 const missing=rows.findIndex((r,i)=>r[4]&&!curves[i]);
 $('export125').disabled=run||missing>=0||!rows.some(r=>r[4]);
 if(!run&&!s.armed&&missing>=0&&!fetching125)read125(missing,rows[missing]);
}
async function read125(i,[id,st,ms,mg,n]){
 fetching125=true;let pts=[];
 try{while(pts.length<n){let c=new AbortController(),t=setTimeout(()=>c.abort(),2500);try{let r=await fetch(`/api/trace?mode=${i}&id=${id}&from=${pts.length}`,{cache:'no-store',signal:c.signal});if(!r.ok)return;let chunk=await r.json();if(!chunk.length)return;pts.push(...chunk)}finally{clearTimeout(t)}}
 if(cmpState?.cmp[i+2][0]!==id)return;curves[i]={id,pts};
 let peak=Math.max(10,...curves.flatMap(c=>c?c.pts.flatMap(p=>[Math.abs(p[1]),Math.abs(p[2])]):[]));
 curves.forEach((c,j)=>{if(!c)return;let max=c.pts.at(-1)[0]||1;$('plot'+j).innerHTML=`<svg viewBox="0 0 155 80"><path d="M0 40H155" stroke="#617081"/>${['#34d399','#60a5fa'].map((col,k)=>`<polyline fill="none" stroke="${col}" stroke-width="1.8" points="${c.pts.map(p=>`${2+150*p[0]/max},${40-36*p[k+1]/peak}`).join(' ')}"/>`).join('')}</svg><small>±${peak/10}° · 0–${(max/1000).toFixed(1)} 秒</small>`});draw125(cmpState)
 }catch(e){$('msg125').textContent='曲线读取失败，正在重试'}finally{fetching125=false}
}
function export125(){if(!cmpState)return;let csv=['记录号,模式,状态,总用时ms,洒落量,单位,经过ms,阶段,勺横滚°,勺俯仰°,前臂横滚°,前臂俯仰°'];curves.forEach((c,i)=>{if(!c)return;let [id,st,ms,mg]=cmpState.cmp[i+2];for(let p of c.pts)csv.push([id,groups125[i],status125[st],ms,qty136(mg),label136(mg),p[0],phase125[p[5]],...p.slice(1,5).map(v=>v/10)].join(','))});let a=document.createElement('a');a.href=URL.createObjectURL(new Blob(['\ufeff'+csv.join('\r\n')],{type:'text/csv;charset=utf-8'}));a.download='辅助进食对比_'+Date.now()+'.csv';a.click();setTimeout(()=>URL.revokeObjectURL(a.href),5000)}

let dirty=false, pushT=null;
function toast(m){const t=$('toast');t.textContent=m;t.classList.add('show');setTimeout(()=>t.classList.remove('show'),1600);}
function syncLabels(){
  $('vEatSpd').textContent=$('eatSpd').value;
  $('vTorque').textContent=$('torquePct').value+' %';
}
function upd(){
  dirty=true; syncLabels();
  clearTimeout(pushT); pushT=setTimeout(pushParams,120);
}
async function pushParams(){
  const q=new URLSearchParams({eatSpd:$('eatSpd').value,torquePct:$('torquePct').value});
  try{await fetch('/api/set?'+q.toString()); dirty=false;}catch(e){}
}
let stopEpoch=0, polling=false, pendingStop=false;
function blockControls(block,online=false){
  for(const el of document.querySelectorAll('button:not(.danger):not(#unlock):not(#copy138):not(#histPick):not(.entry138),input')){
    // Online weight fields are managed by draw125 and historyUI. Disabling them even briefly closes the mobile keyboard.
    if(online && el.matches('#gram0,#gram1,#pastWeight'))continue;
    el.disabled=block;
  }
  if(block){clearTimeout(pushT);dirty=false;}
}
let expiry153;
function display153(s,lag=0){
 clearTimeout(expiry153);
 const fresh=s&&Number.isInteger(s.p1)&&Math.abs(s.p1)<=32767&&s.p1Age>=0&&s.p1Age+lag<1000;
 const one=fresh?((s.p1%4096)+4096)%4096:'—';
 $('raw153').textContent=fresh?String(s.p1):'—';$('p1').textContent=one;
 $('cont154').textContent=fresh&&s.phase&&Number.isInteger(s.path1)?'进食连续位置　'+s.path1+' 步':'';
 $('single153').textContent='单圈位置　'+one+(fresh?' 步':'');
 $('fb153').textContent=!s?'状态未知':fresh?'实时反馈':s.p1Age<0?'无反馈':'反馈过期';
 $('lim153').textContent='限位寄存器 9–12　'+(s&&s.lim1?.[0]>=0?s.lim1[0]+' / '+s.lim1[1]+'（上次读取）':'未读取');
 if(fresh)expiry153=setTimeout(()=>display153(null),1000-s.p1Age-lag);
}
document.addEventListener('visibilitychange',()=>display153(null));
function unknown(label){
  display153(null);
  cmpState=null;$('disk').textContent='存档状态未知';$('histBtn').disabled=true;$('msg125').textContent='';$('live125').textContent='连接中断，状态未知，请查看急停提示';
  hide138();$('histPick').disabled=true;blockControls(true);document.querySelectorAll('.unit136').forEach(e=>e.disabled=true);
  $('unlock').hidden=true;
  $('stBadge').className='badge b-bad';
  $('stBadge').textContent=label;
  for(const id of ['phaseTxt','p1','vRest','vBowl','vMouth','spAng','faAng','vEatSpd','vTorque'])$(id).textContent='—';
  $('stopInfo').textContent=pendingStop?'急停未确认，请立即切断舵机电源':'状态未知，请保持舵机断电';
}
async function estop(){
  const epoch=++stopEpoch;
  pendingStop=true;
  unknown('急停确认中');
  $('unlock').hidden=true;
  $('stopInfo').textContent='正在请求急停，未确认请断电';
  try{
    const r=await fetch('/api/disarm',{cache:'no-store'});
    if(epoch!==stopEpoch)return;
  }catch(e){if(epoch!==stopEpoch)return;}
  if(pendingStop)unknown('等待主板确认');
  loadState(true);
}
async function unlockStop(){
  if(!confirm('解除后保平电机会动作。确认已清空活动范围？'))return;
  try{const r=await fetch('/api/unlock',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:'resume=level'});
    toast(await r.text());loadState(true);
  }catch(e){toast('状态未知，请断电');}
}
async function act(url,msg){
  try{const r=await fetch(url); toast(r.ok?(await r.text()||msg):'操作失败'); loadState(true);}catch(e){toast('连接中断');}
}
async function teach(pt){
  try{const r=await fetch('/api/teach?pt='+pt); toast(await r.text()); loadState(true);}catch(e){toast('标定失败');}
}
async function saveParams(){
  await pushParams();
  const r=await fetch('/api/save');
  toast(r.ok?'已保存到主板':'保存失败');
}
async function resetParams(){
  const r=await fetch('/api/reset');
  if(r.ok){dirty=false; await loadState(true); toast('已恢复默认');}
}
function detail153(f){
 if(!f?.[0])return '上电时已锁定，原始原因未记录';
 const [code,phase,pos,target,axis]=f,names=["", "回手肘位超时", "舀取未到位", "目标位置超时", "肘部起点变化", "肘部超出路径范围", "舵机反馈中断", "对比测试中断", "手动测试主动卸力", "网页急停", "肘部卸力未确认", "勺子传感器失联", "前臂传感器失联", "舵机持续过载", "暂停时反馈中断", "继续时反馈中断", "自动测试页面失联超过4秒", "对比测试达到时限", "对比测试采样已满", "对比测试传感器离线", "肘部反馈跳变或超时"];
 return (names[code]||'保护触发')+(axis?' ID'+axis:'')+(phase?' · '+PHASES[phase]+' · 肘部末次反馈 '+pos+' / 目标 '+target+' 步':'');
}
async function loadState(force){
  if(polling)return;
  polling=true;
  const epoch=stopEpoch;
  const ctl=new AbortController();
  const timer=setTimeout(()=>ctl.abort(),2400);
  try{
    const sent153=performance.now();const r=await fetch('/api/state',{cache:'no-store',signal:ctl.signal});
    if(!r.ok)throw Error('http');
    const s=await r.json();
    const b=$('stBadge');
    if(epoch!==stopEpoch)return;
    if(!['locked','verified','saved','paused','armed','level'].every(k=>s[k]===0||s[k]===1))throw Error('state');
    if(pendingStop&&!s.locked){unknown('急停未确认');return;}
    if(s.locked)pendingStop=false;
    blockControls(!!s.locked,true);
    document.querySelectorAll('.teach-btn').forEach(el=>el.disabled=!!s.phase || (!!s.locked && !s.verified));
    $('unlock').hidden=!(s.locked && s.verified && s.saved);
    $('pauseBtn').disabled=$('pauseBtn').previousElementSibling.disabled=!!s.locked;
    if(s.locked){
      b.textContent='急停锁定'; b.className='badge b-bad';
      $('stopInfo').textContent=!s.verified?'卸力未确认，请立即断电':!s.saved?'锁定保存失败，请断电':'三轴已回读卸力，急停锁定';
      $('stopInfo').textContent+='。'+detail153(s.fault153);
    }else $('stopInfo').textContent='';
    if(s.locked){$('phaseTxt').textContent='已锁定';}
    else if(s.paused){b.textContent='已暂停';b.className='badge b-warn';$('pauseBtn').textContent='继续进食';}
    else if(s.armed){b.textContent='进食中';b.className='badge b-ok';$('pauseBtn').textContent='暂停';}
    else if(s.level){b.textContent='待机保平';b.className='badge b-ok';$('pauseBtn').textContent='暂停';}
    else{b.textContent='未运行';b.className='badge b-bad';$('pauseBtn').textContent='暂停';}
    if(!s.locked)$('phaseTxt').textContent=PHASES[s.phase]||s.phase;
    display153(document.hidden?null:s,performance.now()-sent153);
    $('vRest').textContent=s.rest1;
    $('vBowl').textContent=s.bowl1;
    $('vMouth').textContent=s.mouth1;
    $('spAng').textContent=s.sr.toFixed(1)+'° / '+s.sp.toFixed(1)+'°';
    $('faAng').textContent=s.fr.toFixed(1)+'° / '+s.fp.toFixed(1)+'°';
    draw125(s);
    if(force||!dirty){
      $('eatSpd').value=s.eatSpd;
      $('torquePct').value=s.torquePct;
      syncLabels();
    }
  }catch(e){if(epoch===stopEpoch)unknown('状态未知，重连中');}
  finally{clearTimeout(timer);polling=false;}
}
unknown('连接中');
loadState(true);
setInterval(()=>loadState(false),200);
</script>
<style id="touch-controls-139">
/* Touch layout for the mobile console. Keep controls separate when labels wrap. */
.grid2 { grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 12px; }
.grid3 { grid-template-columns: repeat(3, minmax(0, 1fr)); gap: 12px; }
button, select, #test125 input, #browser138 a, #copy138 {
  min-width: 0;
  min-height: 60px;
  font-size: 17px;
  line-height: 1.3;
}
button, #browser138 a, #copy138 {
  padding: 12px 8px;
  overflow-wrap: anywhere;
  touch-action: manipulation;
}
button:active { transform: none; }
button:focus-visible, select:focus-visible, input:focus-visible, #browser138 a:focus-visible {
  outline: 3px solid #93c5fd;
  outline-offset: 2px;
}
#browser138 a, #copy138 { display: grid; place-items: center; }
.go, .pause, #manual125, #end125 {
  min-height: 68px;
  font-size: 19px;
}
.danger, #test125 .danger {
  min-height: 72px;
  margin-top: 14px;
  font-size: 20px;
}
#unlock { width: 100%; margin-top: 12px; }
input[type=range] { height: 60px; }
#test125 input, #test125 select { font-size: 17px; }
#test125 #choices138 button, #histPick { min-height: 60px; }
#choices138 {
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: 12px;
  max-height: 270px;
  padding: 8px;
}
#histPick, #latest128 { flex: 1 1 0; }
@media (max-width: 380px) {
  #pair125 { grid-template-columns: minmax(0, 1fr); }
}
</style>
</body>
</html>)HTML";

static void handlePortalRoot() {
  gWeb.sendHeader("Cache-Control", "no-store");
  gWeb.send_P(200, "text/html; charset=utf-8", PORTAL_HTML);
}

static void handlePortalState() {
  displayPoll153();
  uint32_t age153=millis()-seen153;
  char p153[16]="null";if(valid153 && age153<1000)snprintf(p153,sizeof p153,"%d",rawElbow153);
  char j[512];
  snprintf(j, sizeof(j),
    "{\"locked\":%d,\"verified\":%d,\"saved\":%d,\"armed\":%d,\"level\":%d,\"paused\":%d,\"phase\":%u,"
    "\"sr\":%.1f,\"sp\":%.1f,\"fr\":%.1f,\"fp\":%.1f,"
    "\"p1\":%s,\"path1\":%d,\"p1Age\":%d,\"lim1\":[%d,%d],\"rest1\":%d,\"bowl1\":%d,\"mouth1\":%d,"
    "\"eatSpd\":%u,\"torquePct\":%u,\"lvlSpd\":%u,\"assist\":%u}",
    stopLocked, stopVerified, stopSaved, gArmed ? 1 : 0, gLevelArmed ? 1 : 0, gPaused ? 1 : 0, (unsigned)gEatPhaseRaw(),
    (double)gSpoonRoll(), (double)gSpoonPitch(), (double)gForearmRoll(), (double)gForearmPitch(),
    p153,(int)gPresentPos[0],valid153?(int)min(age153,(uint32_t)60000):-1,lo153,hi153, (int)gRestPos[0], (int)gBowlPos[0], (int)gMouthPos[0],
    (unsigned)gEatSpeed, (unsigned)gTorquePct, (unsigned)gLevelSpeed, (unsigned)gAssistPct);
  gWeb.sendHeader("Cache-Control", "no-store");
  j[strlen(j)-1]=0;
  char diag[100];snprintf(diag,sizeof diag,",\"fault153\":[%d,%d,%d,%d,%d]",fault153[0],fault153[1],fault153[2],fault153[3],fault153[4]);
  gWeb.send(200,"application/json",String(j)+diag+summary125());
}

static void handlePortalSet() {
  if(busy125())return;
  if (stopLocked) { gWeb.send(423, "text/plain; charset=utf-8", "急停锁定"); return; }
  if (gWeb.hasArg("eatSpd"))    gEatSpeed  = (uint16_t)constrain(gWeb.arg("eatSpd").toInt(), 150, 800);
  if (gWeb.hasArg("torquePct")) {
    gTorquePct = (uint8_t)constrain(gWeb.arg("torquePct").toInt(), 30, 95);
    applyTorquePctLive();
  }
  gWeb.send(200, "text/plain", "OK");
}

extern char     gLastEatErr[64];

static void handlePortalEat() {
  if(busy125())return;
  if (stopLocked) { gWeb.send(423, "text/plain; charset=utf-8", "急停锁定"); return; }
  triggerEatOnce();
  if (gLastEatErr[0] != '\0') {
    gWeb.send(200, "text/plain; charset=utf-8", String("未启动: ") + gLastEatErr);
  } else {
    gWeb.send(200, "text/plain; charset=utf-8", "已开始吃一次");
  }
}

static void handlePortalPause() {
  if (stopLocked) { gWeb.send(423, "text/plain; charset=utf-8", "急停锁定"); return; }
  togglePauseAction();
  gWeb.send(200, "text/plain", gPaused ? "已暂停" : "已继续");
}

static void handlePortalSave() {
  if(busy125())return;
  saveWebTuningParams();
  gWeb.send(200, "text/plain", "SAVED");
}

static void handlePortalReset() {
  if(busy125())return;
  if (stopLocked) { gWeb.send(423, "text/plain; charset=utf-8", "急停锁定"); return; }
  resetWebTuningParams();
  gWeb.send(200, "text/plain", "RESET");
}

static void handlePortalDisarm() {
  stopLocked = true;
  gPaused = false;
  stopVerified = disarmAll("web emergency stop");
  stopSaved = setStopLock(true);
  gWeb.sendHeader("Cache-Control", "no-store");
  gWeb.send(stopVerified && stopSaved ? 200 : 503, "text/plain; charset=utf-8",
    !stopVerified ? "卸力未确认，请立即断电" : !stopSaved ? "急停保存失败，请断电" : "三轴已回读卸力，急停锁定");
}

static void handlePortalUnlock() {
  if(busy125())return;
  if (!stopLocked || !stopVerified || !stopSaved || gWeb.arg("resume") != "level") {
    gWeb.send(409, "text/plain; charset=utf-8", "不能解除，请检查急停状态"); return;
  }
  stopVerified = disarmAll("verify before reset");
  if (!stopVerified || !setStopLock(false)) {
    gWeb.send(503, "text/plain; charset=utf-8", "解除失败，请断电"); return;
  }
  stopLocked = false;fault153[0]=0;
  gWeb.send(200, "text/plain; charset=utf-8", "已解除急停");
}

static void handlePortalTeach() {
  if(busy125())return;
  String pt = gWeb.arg("pt");
  uint8_t which = 255;
  const char* label = nullptr;
  if (pt == "rest")       { which = 0; label = "手肘位"; }
  else if (pt == "bowl")  { which = 1; label = "碗位"; }
  else if (pt == "mouth") { which = 2; label = "嘴位"; }
  else {
    gWeb.send(400, "text/plain; charset=utf-8", "无效示教点，未保存");
    return;
  }
  if (stopLocked && !stopVerified) {
    gWeb.send(423, "text/plain; charset=utf-8", "卸力未确认，禁止示教");
    return;
  }
  int16_t savedPos = 0;
  const char* err = nullptr;
  if (!webTeachPoint(which, &savedPos, &err)) {
    gWeb.send(500, "text/plain; charset=utf-8", err ? err : "示教保存失败，未覆盖旧值");
    return;
  }
  char msg[64];
  snprintf(msg, sizeof(msg), "已保存为%s(ID1=%d)%s", label, (int)savedPos, stopLocked ? "[保持急停锁]" : "");
  gWeb.send(200, "text/plain; charset=utf-8", msg);
}

static void handleCaptiveRedirect() {
  gWeb.sendHeader("Location", "http://192.168.4.1/", true);
  gWeb.send(302, "text/plain", "");
}

static void wifiPortalInit() {
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  IPAddress ip(192, 168, 4, 1), mask(255, 255, 255, 0);
  WiFi.softAPConfig(ip, ip, mask);
  if (!WiFi.softAP("AdaptiveEat", LOCAL_AP_PASSWORD)) return;
  delay(80);
  gDns.setErrorReplyCode(DNSReplyCode::NoError);
  gDns.start(53, "*", ip);
  gWeb.on("/api/compare",HTTP_POST,request125);
  gWeb.on("/api/history",HTTP_GET,history125);
  gWeb.on("/api/trace",HTTP_GET,trace125);
  gWeb.on("/", handlePortalRoot);
  gWeb.on("/api/state", handlePortalState);
  gWeb.on("/api/set", handlePortalSet);
  gWeb.on("/api/eat", handlePortalEat);
  gWeb.on("/api/pause", handlePortalPause);
  gWeb.on("/api/save", handlePortalSave);
  gWeb.on("/api/reset", handlePortalReset);
  gWeb.on("/api/disarm", handlePortalDisarm);
  gWeb.on("/api/unlock", HTTP_POST, handlePortalUnlock);
  gWeb.on("/api/teach", handlePortalTeach);
  gWeb.on("/hotspot-detect.html", handlePortalRoot);
  gWeb.on("/generate_204", handleCaptiveRedirect);
  gWeb.on("/fwlink", handleCaptiveRedirect);
  gWeb.on("/connecttest.txt", handleCaptiveRedirect);
  gWeb.onNotFound(handleCaptiveRedirect);
  gWeb.begin();
  gWifiReady = true;
  Serial.println("[WIFI] AP ready");
}

static void wifiPortalPoll() {
  if (!gWifiReady) return;
  gDns.processNextRequest();
  gWeb.handleClient();
}
