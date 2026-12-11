/*
 * web_page.h - the ESP32 Motion web page (served at http://<name>.local and, during the
 * first setup, at http://192.168.4.1). Built into the firmware: one Upload sends it too.
 *
 * Two tabs:
 *   Wi-Fi     - network status and settings (first tab until the board is on a network);
 *   Machines  - every ESP32 Motion board on the network; tap one to see it, pair it with
 *               a Mach3 (confirmed with the BOOT button of that board), unpair or rename it.
 * The page reads /api/state of this board and of the other boards (by IP), and sends the
 * changes straight to the board they belong to.
 */
#pragma once

static const char WEB_PAGE[] PROGMEM = R"HTML(<!DOCTYPE html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>ESP32 Motion</title>
<style>
body{font-family:sans-serif;background:#0d1117;color:#e5e7eb;max-width:480px;margin:0 auto;padding:12px 14px 40px;font-size:15px;line-height:1.5}
h1{font-size:19px;font-weight:600;margin:6px 0 2px}
.sm{color:#94a3b8;font-size:13px}
.tabs{display:flex;border-bottom:1px solid #1f2937;margin:10px 0}
.tb{flex:1;text-align:center;padding:10px;color:#94a3b8;cursor:pointer;border-bottom:2px solid transparent}
.tb.on{color:#e5e7eb;border-bottom-color:#14b8a6}
.item{background:#111827;border:1px solid #1f2937;border-radius:8px;padding:11px;margin:8px 0;cursor:pointer;display:flex;justify-content:space-between;align-items:center;gap:8px}
.id{font-weight:600}
.tag{font-size:12px;border-radius:4px;padding:2px 7px;white-space:nowrap}
.Stopped{background:#1f2937;color:#cbd5e1}.Running{background:#7c2d12;color:#fed7aa}.E-stop{background:#7f1d1d;color:#fecaca}.Offline,.Checking{background:#1f2937;color:#64748b}
.here{background:#134e4a;color:#99f6e4;margin-left:6px}
.ok{color:#86efac}.warn{color:#fcd34d}.bad{color:#fca5a5}
.kv{display:grid;grid-template-columns:90px 1fr;gap:4px 10px;margin:10px 0}
.kv>span:nth-child(odd){color:#94a3b8}
button,select,input{width:100%;padding:10px;margin:5px 0;font-size:15px;box-sizing:border-box;border-radius:6px}
button{background:#14b8a6;color:#fff;border:0;cursor:pointer}
button.gh{background:transparent;border:1px solid #334155;color:#cbd5e1}
button.red{background:#b91c1c}
select,input{background:#fff;color:#111827;border:0}
.box{background:#111827;border:1px solid #1f2937;border-radius:8px;padding:12px;margin:10px 0}
.okbox{background:#052e16;border:1px solid #22c55e;border-radius:8px;padding:12px;margin:10px 0;color:#bbf7d0}
.note{background:#422006;border:1px solid #b45309;border-radius:8px;padding:10px;margin:10px 0;color:#fde68a}
.back{color:#5eead4;cursor:pointer;display:inline-block;margin:4px 0 6px}
.lab{font-size:13px;color:#cbd5e1;margin-top:8px}
.hid{display:none}
</style></head><body>
<h1 id="title">ESP32 Motion</h1>
<div class="sm" id="sub"></div>
<div class="tabs" id="tabs"></div>
<div id="view"></div>
<script>
var S=null,PEERS={},tab=null,detail=null,msg='',wifiWait=0;
function e(s){return String(s==null?'':s).replace(/[&<>"']/g,function(c){return{'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c];});}
function bid(st){return 'ESP32-Motion-'+st.chip;}
function api(base,path,data){var o={method:data?'POST':'GET'};if(data){o.body=new URLSearchParams(data);}
 return fetch(base+path,o).then(function(r){return r.json();});}
function getJ(url,ms){return Promise.race([fetch(url).then(function(r){return r.json();}),new Promise(function(_,rej){setTimeout(rej,ms);})]);}
function m3name(st,id){if(!id)return '';for(var i=0;i<st.mach3.length;i++)if(st.mach3[i].id==id)return st.mach3[i].name||id;return id;}
function m3label(m){return (m.name||m.id)+(m.prof?' ('+m.prof+')':'');}
function load(){
 api('','/api/state').then(function(s){S=s;
  if(!tab)tab=S.wifi.connected?'m':'w';
  (S.peers||[]).forEach(function(p){if(!PEERS[p.chip])PEERS[p.chip]={chip:p.chip,name:p.name,ip:p.ip,state:'Checking',paired:p.pair=='-'?'':p.pair,mach3:[],offline:1};getJ('http://'+p.ip+'/api/state',2500).then(function(ps){ps.ip=p.ip;PEERS[p.chip]=ps;draw();}).catch(function(){var o=PEERS[p.chip];if(o&&o.offline){o.state='Offline';draw();}});});
  draw();}).catch(function(){});
}
function boards(){var a=[S];for(var k in PEERS)if(k!=S.chip)a.push(PEERS[k]);return a;}
function draw(){
 if(!S)return;
 document.getElementById('title').textContent=bid(S)+(S.name?' - '+S.name:'');
 document.getElementById('sub').textContent='Firmware '+S.fw+(S.wifi.connected?' - http://'+S.name+'.local':'');
 var order=S.wifi.connected?[['m','Machines'],['w','Wi-Fi']]:[['w','Wi-Fi'],['m','Machines']];
 var t='';order.forEach(function(o){t+='<div class="tb'+(tab==o[0]?' on':'')+'" onclick="tab=\''+o[0]+'\';detail=null;msg=\'\';draw()">'+o[1]+'</div>';});
 document.getElementById('tabs').innerHTML=t;
 var v=tab=='w'?wifiView():(detail?detailView():listView());
 document.getElementById('view').innerHTML=(msg?'<div class="note">'+msg+'</div>':'')+v;
}
function listView(){
 var b=boards(),h='<div class="sm">'+b.length+' ESP32 Motion board'+(b.length>1?'s':'')+' on this network. Tap one to see it or change its pairing.</div>';
 b.forEach(function(st){var pn=st.paired?(st.pairedName||m3name(st,st.paired)):'';
  h+='<div class="item" onclick="detail=\''+st.chip+'\';msg=\'\';draw()"><div><div class="id">'+e(bid(st))+(st.chip==S.chip?'<span class="tag here">you are here</span>':'')+'</div>'
  +'<div class="sm">'+e(st.name||'no name')+' - Mach3 '+(pn?'<span class="ok">'+e(pn)+'</span>':'<span class="warn">not paired</span>')+'</div></div>'
  +'<span class="tag '+e(st.state)+'">'+e(st.state)+'</span></div>';});
 return h;
}
function cur(){if(detail==S.chip)return S;return PEERS[detail];}
function base(st){return st.chip==S.chip?'':'http://'+st.ip;}
function detailView(){
 var st=cur();if(!st)return '';
 var pn=st.paired?(st.pairedName||m3name(st,st.paired)):'';
 var h='<span class="back" onclick="detail=null;msg=\'\';draw()">&#8249; All machines</span>'
 +'<div class="id" style="font-size:17px">'+e(bid(st))+(st.chip==S.chip?'<span class="tag here">you are here</span>':'')+'</div>'
 +'<div class="kv"><span>State</span><span><span class="tag '+e(st.state)+'">'+e(st.state)+'</span></span>'
 +'<span>Machine</span><span>'+e(st.name||'no name')+'</span>'
 +'<span>Address</span><span>'+e((st.name||'esp32-motion')+'.local')+(st.ip?' ('+e(st.ip)+')':'')+'</span>'
 +'<span>Mach3</span><span>'+(pn?'<span class="ok">'+e(pn)+'</span>':'<span class="warn">not paired</span>')+'</span></div>';
 if(st.offline)return h+'<div class="sm">This board does not answer right now.</div>';
 if(st.pending&&st.pending.active){h+='<div class="note">Press the <b>BOOT</b> button on board <b>'+e(bid(st))+'</b> within '+st.pending.left+' s to '+(st.pending.id?'pair it with <b>'+e(m3name(st,st.pending.id))+'</b>':'<b>unpair</b> it')+'.</div>';}
 var opts='';(st.mach3||[]).forEach(function(m){if(m.id!=st.paired)opts+='<option value="'+e(m.id)+'">'+e(m3label(m))+(m.link=='search'?' - searching':'')+'</option>';});
 h+='<div class="lab"><b>Pairing</b></div>';
 if(opts)h+='<select id="pm">'+opts+'</select><button onclick="pair(\''+st.chip+'\',document.getElementById(\'pm\').value)">Pair</button>';
 else h+='<div class="sm">Open Mach3 on the PC that will drive this machine: it appears here in a few seconds.</div>';
 if(st.paired)h+='<button class="gh" onclick="pair(\''+st.chip+'\',\'\')">Unpair</button>';
 h+='<div class="sm">Then press BOOT on board '+e(bid(st))+' within 30 s. Or connect that Mach3 by USB once.'
 +(st.state=='Running'?' <span class="warn">If the Mach3 driving this machine loses the pairing, the machine stops.</span>':'')+'</div>';
 h+='<div class="lab"><b>Machine name</b> (address http://name.local)</div><input id="nm" maxlength="24" value="'+e(st.name)+'"><button class="gh" onclick="rename(\''+st.chip+'\')">Rename</button>';
 return h;
}
function stOf(chip){return chip==S.chip?S:PEERS[chip];}
function pair(chip,id){var st=stOf(chip);api(base(st),'/api/pair',{id:id}).then(function(r){msg=r.ok?'':e(r.error);refresh(chip);}).catch(function(){msg='The board did not answer.';draw();});}
function rename(chip){var st=stOf(chip);api(base(st),'/api/name',{name:document.getElementById('nm').value}).then(function(r){msg=r.ok?'Renamed. The new address works in a few seconds.':e(r.error);refresh(chip);}).catch(function(){msg='The board did not answer.';draw();});}
function refresh(chip){if(chip==S.chip){load();return;}var st=PEERS[chip];getJ('http://'+st.ip+'/api/state',2500).then(function(ps){ps.ip=st.ip;PEERS[chip]=ps;draw();}).catch(function(){draw();});}
function wifiView(){
 var w=S.wifi,h='';
 if(wifiWait){
  if(w.connected){h+='<div class="okbox"><b>Connected to '+e(w.ssid)+'</b><br>'+e(bid(S))+' is now at <b>http://'+e(S.name)+'.local</b> ('+e(w.ip)+')</div>'
   +'<div class="lab"><b>Next: pair this board with a Mach3</b></div><button onclick="tab=\'m\';detail=S.chip;wifiWait=0;draw()">Pair with a Mach3</button><button class="gh" onclick="done()">Skip for now</button>';return h;}
  if(Date.now()<wifiWait)return '<div class="box">Connecting to <b>'+e(w.ssid)+'</b>...</div>';
  h+='<div class="note">Could not connect to '+e(w.ssid)+'. Check the name and the password.</div>';wifiWait=0;
 }
 h+='<div class="kv"><span>Network</span><span>'+(w.ssid?'<b>'+e(w.ssid)+'</b> ':'')+(w.connected?'<span class="ok">connected</span>':'<span class="warn">not connected</span>')+'</span>'
 +(w.connected?'<span>Signal</span><span>'+w.rssi+' dBm</span><span>Address</span><span>'+e(w.ip)+'</span>':'')+'</div>';
 if(w.safe)h+='<div class="note">Wi-Fi was turned off after a restart caused by a crash or a power dip. Power the board off and on to try again.</div>';
 var open=!w.connected;
 h+='<div id="wf" class="'+(open?'':'hid')+'"><div class="lab">Network name (SSID)</div><input id="ss" maxlength="32" value="'+e(w.ssid)+'">'
 +'<div class="lab">Password</div><input id="pw" type="password" maxlength="64" placeholder="'+(w.saved?'empty = keep the current one':'')+'">'
 +'<button onclick="saveWifi()">Connect</button>'+(w.saved?'<button class="red" onclick="forget()">Forget this network</button>':'')+'</div>';
 if(!open)h+='<button class="gh" onclick="document.getElementById(\'wf\').className=\'\';this.style.display=\'none\'">Change network</button>';
 h+='<div class="sm">Wi-Fi changes are accepted only while the machine is stopped.</div>';
 return h;
}
function saveWifi(){api('','/api/wifi',{ssid:document.getElementById('ss').value,pass:document.getElementById('pw').value}).then(function(r){if(!r.ok){msg=e(r.error);draw();return;}msg='';wifiWait=Date.now()+25000;load();}).catch(function(){msg='The board did not answer.';draw();});}
function forget(){if(!confirm('Forget this Wi-Fi network? The board restarts.'))return;api('','/api/forget',{x:1}).then(function(r){msg=r.ok?'Forgotten. Restarting...':e(r.error);draw();});}
function done(){api('','/api/done',{x:1});wifiWait=0;tab='m';draw();}
load();setInterval(function(){if(document.activeElement&&document.activeElement.tagName=='INPUT')return;load();},3000);
</script></body></html>)HTML";
