/* C linkage so C translation units (http_server.c) can reference PAGE_HTML */
extern "C" const char PAGE_HTML[] = R"rawliteral(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>Umbreon</title>
<style>
*{margin:0;padding:0;box-sizing:border-box}
body{font-family:system-ui,sans-serif;background:#0f172a;color:#e2e8f0;font-size:14px}
header{background:#1e293b;padding:10px 14px;display:flex;align-items:center;justify-content:space-between;flex-wrap:wrap;gap:6px;border-bottom:1px solid #334155}
.logo{font-size:18px;font-weight:700;letter-spacing:1px;background:linear-gradient(135deg,#f59e0b,#ef4444);-webkit-background-clip:text;-webkit-text-fill-color:transparent}
.hr{display:flex;align-items:center;gap:10px;font-size:12px}
.dot{width:10px;height:10px;border-radius:50%;display:inline-block}
.on{background:#22c55e}.off{background:#ef4444}
.bg{font-size:11px;font-weight:700;padding:2px 8px;border-radius:4px}
.run{background:#15803d}.stp{background:#b91c1c}.mon{background:#a16207}
section{margin:8px;padding:12px;background:#1e293b;border-radius:8px;border:1px solid #334155}
h2{font-size:13px;color:#94a3b8;margin-bottom:8px;cursor:pointer;user-select:none}
h2::before{content:'\25b8 '}h2.open::before{content:'\25be '}
.g4{display:grid;grid-template-columns:1fr 1fr;gap:6px}
.g6{display:grid;grid-template-columns:1fr 1fr 1fr;gap:6px}
.sb{background:#0f172a;padding:8px;border-radius:6px;text-align:center}
.sb .v{font-size:22px;font-weight:700;font-variant-numeric:tabular-nums}
.sb .l{font-size:10px;color:#64748b;margin-top:2px}
.ir{display:flex;gap:8px;align-items:center;margin-top:8px;flex-wrap:wrap;font-variant-numeric:tabular-nums}
.ir .l{color:#64748b;font-size:12px}.ir .v{font-weight:600;font-size:13px;min-width:50px}
.bt{display:flex;gap:6px;flex-wrap:wrap}
button{background:#334155;color:#e2e8f0;border:none;padding:10px 16px;border-radius:6px;font-size:13px;cursor:pointer;touch-action:manipulation}
button:active{background:#475569}
.bg0{background:#15803d;font-weight:700}.bg0:active{background:#166534}
.bn{background:#b91c1c;font-weight:700}.bn:active{background:#991b1b}
.bb{background:#1d4ed8}.bb:active{background:#1e40af}
.pm{display:grid;grid-template-columns:1fr 1fr;gap:4px 10px;margin:8px 0}
.pi{display:flex;align-items:center;justify-content:space-between;gap:4px;position:relative}
.pi label{font-size:11px;color:#94a3b8;flex:1;overflow:hidden;text-overflow:ellipsis;white-space:nowrap}
.pi input{width:68px;background:#0f172a;color:#e2e8f0;border:1px solid #334155;border-radius:4px;padding:4px;text-align:right;font-size:12px;font-variant-numeric:tabular-nums}
.pi input:focus{border-color:#3b82f6;outline:none}
.pi input:disabled{color:#64748b}
.tb{display:grid;grid-template-columns:repeat(auto-fill,minmax(65px,1fr));gap:4px}
.tb button{padding:8px 4px;font-size:11px}
#log{background:#020617;color:#a3e635;font-family:monospace;font-size:11px;padding:6px;border-radius:4px;max-height:130px;overflow-y:auto;margin-top:6px;white-space:pre-wrap;word-break:break-all;min-height:24px}
.sr{display:flex;align-items:center;gap:8px}
.sr label{min-width:48px;font-size:12px;color:#94a3b8}
.sr input[type=range]{flex:1;accent-color:#3b82f6}
.sr .sv{min-width:48px;text-align:right;font-size:12px;font-variant-numeric:tabular-nums}
.toast{position:fixed;bottom:16px;left:50%;transform:translateX(-50%);padding:8px 18px;border-radius:6px;font-size:13px;z-index:99;opacity:0;transition:opacity .2s}
.toast.show{opacity:1}
.toast.ok{background:#15803d}.toast.err{background:#b91c1c}.toast.inf{background:#1d4ed8}
.hid{display:none}
.cb{font-size:18px;min-width:44px}
#jC.jD{opacity:.3;pointer-events:none}
.fs{font-size:11px;color:#64748b}
#cLog{background:#020617;color:#22d3ee;font-family:monospace;font-size:11px;padding:6px;border-radius:4px;height:260px;overflow-y:auto;white-space:pre-wrap;word-break:break-all;border:1px solid #334155}
#cLog .ct{color:#22d3ee}#cLog .cc{color:#a3e635}#cLog .cs{color:#f59e0b}#cLog .cr{color:#94a3b8}#cLog .cl{color:#c084fc}
.cI{display:flex;gap:4px;margin-top:6px}
.cI input{flex:1;background:#0f172a;color:#e2e8f0;border:1px solid #334155;border-radius:4px;padding:8px;font-family:monospace;font-size:12px}
.cI input:focus{border-color:#3b82f6;outline:none}
.cI button{padding:8px 12px}
.cF{display:flex;gap:6px;flex-wrap:wrap;margin:6px 0;align-items:center}
.cF label{font-size:11px;color:#94a3b8}
.cF select,.cF input[type=text]{background:#0f172a;color:#e2e8f0;border:1px solid #334155;border-radius:4px;padding:4px 6px;font-size:11px}
.cP{display:flex;gap:4px;flex-wrap:wrap;margin-top:6px}
.cP button{padding:6px 10px;font-size:11px;background:#1e3a5f;border:1px solid #334155}
.cP button:active{background:#2563eb}
.tt-icon{color:#475569;cursor:pointer;margin-left:3px;font-size:10px;user-select:none;flex-shrink:0}
.tt-icon:hover{color:#94a3b8}
.tt-box{display:none;position:absolute;z-index:9;left:0;right:0;top:100%;margin-top:2px;padding:5px 8px;background:#1e2d4a;border:1px solid #3b82f6;border-radius:5px;font-size:10px;color:#93c5fd;line-height:1.4}
.tt-box.show{display:block}
</style>
</head>
<body>

<header>
<span class="logo">UMBREON</span>
<div class="hr">
<span class="dot off" id="D"></span>
<span id="W">Connecting</span>
<span id="nI" style="font-size:11px;color:#64748b;padding:2px 6px;background:#0f172a;border-radius:4px"></span>
<span id="rssi" style="font-size:11px;font-weight:600;padding:2px 6px;background:#0f172a;border-radius:4px" class="hid"></span>
<span class="bg stp" id="R">STOP</span>
<span id="fwV" style="font-size:11px;color:#94a3b8;padding:2px 6px;background:#0f172a;border-radius:4px" class="hid"></span>
<span id="espV" style="font-size:11px;color:#94a3b8;padding:2px 6px;background:#0f172a;border-radius:4px" class="hid"></span>
<span id="bV" style="font-weight:600" class="hid">--V</span>
<span style="color:#64748b" id="F">#0</span>
</div>
</header>

<section>
<div id="sG" class="g4">
<div class="sb"><div class="v" id="s0">&mdash;</div><div class="l">Left (cm)</div></div>
<div class="sb"><div class="v" id="s1">&mdash;</div><div class="l">Front-Left</div></div>
<div class="sb"><div class="v" id="s2">&mdash;</div><div class="l">Front-Right</div></div>
<div class="sb"><div class="v" id="s3">&mdash;</div><div class="l">Right</div></div>
<div class="sb hid" id="s4w"><div class="v" id="s4">&mdash;</div><div class="l">Hard-Right</div></div>
<div class="sb hid" id="s5w"><div class="v" id="s5">&mdash;</div><div class="l">Hard-Left</div></div>
</div>
<div class="ir">
<span class="l">Speed</span><span class="v" id="sp">&mdash;</span>
<span class="l">Target</span><span class="v" id="tg">&mdash;</span>
<span class="l">Steer</span><span class="v" id="st">&mdash;</span>
</div>
<div class="ir hid" id="iR">
<span class="l">Yaw</span><span class="v" id="yw">&mdash;</span>
<span class="l">Heading</span><span class="v" id="hd">&mdash;</span>
</div>
</section>

<section id="runSec" class="hid">
<div style="display:flex;align-items:center;gap:10px;flex-wrap:wrap">
<span style="font-size:11px;color:#94a3b8;font-weight:600">STATE</span>
<span id="runSt" style="font-size:13px;font-weight:700;padding:3px 10px;border-radius:4px;background:#15803d;color:#fff">CLEAR</span>
<span class="l" style="font-size:11px;color:#64748b">Stuck</span>
<span class="v" id="runSk" style="font-size:13px;font-weight:600;min-width:28px">0</span>
<span class="l" style="font-size:11px;color:#64748b">Turns</span>
<span class="v" id="runTn" style="font-size:13px;font-weight:600;min-width:44px">0.0&deg;</span>
<span class="l" style="font-size:11px;color:#64748b">Clear</span>
<span class="v" id="runHc" style="font-size:13px;font-weight:600;min-width:28px">0/2</span>
<span class="l" style="font-size:11px;color:#64748b">Diff</span>
<span class="v" id="runDf" style="font-size:13px;font-weight:600;min-width:44px">0</span>
</div>
</section>

<section>
<h2 id="mapH" class="open" onclick="tog('map')">Track Map</h2>
<div id="map">
<canvas id="mC" style="width:100%;height:220px;background:#020617;border-radius:4px;touch-action:none"></canvas>
<div style="display:flex;gap:6px;margin-top:4px;align-items:center;flex-wrap:wrap">
<button onclick="mR()" style="padding:6px 10px;font-size:11px">Reset</button>
<button onclick="mZ(1.4)" style="padding:6px 10px;font-size:11px">+</button>
<button onclick="mZ(.7)" style="padding:6px 10px;font-size:11px">&minus;</button>
<label class="fs" style="display:flex;align-items:center;gap:4px">
<input type="checkbox" id="mF" checked> Follow
</label>
<label class="fs" style="display:flex;align-items:center;gap:4px">
<input type="checkbox" id="mL" onchange="mLt(this.checked)"> Light
</label>
<label class="fs" style="display:flex;align-items:center;gap:4px" title="Also plot the two front sensors (debug)">
<input type="checkbox" id="mA" onchange="mAs(this.checked)"> All sensors
</label>
<span class="fs" id="mP">0, 0</span>
</div>
</div>
</section>

<section>
<div class="bt">
<button class="bg0" onclick="S('$START')">&#9654; START</button>
<button class="bn" onclick="S('$STOP')">&#9632; STOP</button>
<button class="bb" onclick="S('$MONITOR')">&#128065; MONITOR</button>
<button class="bb" onclick="S('$PING')">PING</button>
<button onclick="S('$STATUS')">STATUS</button>
</div>
</section>

<section>
<h2 id="settH" onclick="tog('sett')">Settings</h2>
<div id="sett" class="hid">
<div class="bt">
<button onclick="S('$GET')">Read</button>
<button onclick="wP()">Write</button>
<button onclick="S('$SAVE')">Save EE</button>
<button onclick="S('$LOAD');setTimeout(function(){S('$GET')},300)">Load EE</button>
<button onclick="S('$RST');setTimeout(function(){S('$GET')},300)">Reset</button>
</div>
<div class="pm" id="P"><div class="fs" style="grid-column:1/-1;padding:8px 0">Click Read to load settings</div></div>
</div>
</section>

<section>
<h2 id="testH" onclick="tog('test')">Hardware Tests</h2>
<div id="test" class="hid">
<div class="tb">
<button onclick="S('$TEST:lidar')">LiDAR</button>
<button onclick="S('$TEST:servo')">Servo</button>
<button onclick="S('$TEST:taho')">Tacho</button>
<button onclick="mt('esc')">ESC</button>
<button onclick="mt('speed')">Speed</button>
<button onclick="mt('autotune')">Tune</button>
<button onclick="mt('pidtune')">PID Tune</button>
<button onclick="S('$TEST:reactive')">React</button>
<button onclick="S('$BEEP')">Beep</button>
<button onclick="mt('cal')">Calibrate</button>
</div>
<div class="bt" style="margin-top:4px">
<button class="bn" onclick="S('$STOP')">Abort</button>
<button onclick="Q('log').textContent=''">Clear</button>
</div>
<div id="log"></div>
<div id="pt" class="hid" style="margin-top:8px">
<div style="display:flex;justify-content:space-between;align-items:center;margin-bottom:6px">
<span style="font-size:12px;color:#94a3b8" id="ptSt">&mdash;</span>
<span style="font-size:11px;color:#64748b" id="ptPh">idle</span>
</div>
<div style="background:#020617;border-radius:4px;border:1px solid #334155;height:120px;position:relative;overflow:hidden">
<canvas id="ptC" width="400" height="120" style="width:100%;height:100%"></canvas>
</div>
<div id="ptR" class="hid" style="margin-top:6px">
<table style="width:100%;font-size:11px;border-collapse:collapse">
<thead><tr style="color:#94a3b8"><th style="text-align:left;padding:2px 4px">#</th><th>ESC</th><th>m/s</th><th>K</th><th>L</th><th>&tau;</th></tr></thead>
<tbody id="ptTb"></tbody>
</table>
<div style="margin-top:6px;font-size:12px" id="ptPID"></div>
<div class="bt" style="margin-top:6px">
<button class="bb" id="ptAI" onclick="ptAp('imc')">Apply IMC</button>
<button class="bb" id="ptAP" onclick="ptAp('pi')">Apply PI</button>
<button onclick="ptAp('imc');S('$SAVE');tt('Saved','ok')">IMC+Save</button>
</div>
</div>
</div>
</div>
</section>

<section>
<h2 id="drvH" onclick="tog('drv')">Manual Drive</h2>
<div id="drv" class="hid">
<div style="display:flex;flex-direction:column;gap:10px">
<div style="display:flex;align-items:center;gap:8px;margin-bottom:6px">
<label style="display:flex;align-items:center;gap:6px;font-size:13px;cursor:pointer">
<input type="checkbox" id="dE" onchange="dT(this.checked)">
<span id="dL" style="color:#ef4444;font-weight:600">LOCKED</span>
</label>
</div>
<div style="display:flex;align-items:center;gap:8px">
<label style="display:flex;align-items:center;gap:6px;font-size:13px;cursor:pointer">
<input type="checkbox" id="aC" disabled>
<span style="color:#f59e0b;font-weight:600">Anti-Collision</span>
</label>
</div>
<div style="display:flex;justify-content:center">
<canvas id="jC" class="jD" width="200" height="200" style="width:min(200px,60vw);height:min(200px,60vw);border-radius:50%;background:#0f172a;border:2px solid #334155;touch-action:none;cursor:crosshair"></canvas>
</div>
<div style="text-align:center;font-size:11px;color:#64748b;margin-top:2px"><span id="jI">Joystick: 0, 0.0</span></div>
<div class="sr"><label>Steer</label><input type="range" id="dS" min="-1000" max="1000" step="50" value="0" disabled><span class="sv" id="dSV">0</span></div>
<div class="sr"><label>Speed</label><input type="range" id="dV" min="0" max="3.0" step="0.1" value="0" disabled><span class="sv" id="dVV">0.0</span></div>
<div class="bt">
<button class="bg0" id="dG" onclick="dO()" disabled>Drive</button>
<button class="bn" onclick="dX()">Release</button>
<button onclick="dC()">Center</button>
</div>
<div class="fs">Enable checkbox to unlock. Release stops motors.</div>
</div>
</div>
</section>

<section>
<h2 id="calH" onclick="tog('cal')">Servo Calibration</h2>
<div id="cal" class="hid">
<div id="cI">
<div class="ir" style="margin-bottom:8px">
<span class="l">Min</span><span class="v" id="cMn">40</span>
<span class="l">Neutral</span><span class="v" id="cNt">90</span>
<span class="l">Max</span><span class="v" id="cMx">140</span>
</div>
<div class="bt"><button class="bb" onclick="cS()">Calibrate Servo</button></div>
</div>
<div id="cW" class="hid">
<div style="font-size:13px;font-weight:600;margin-bottom:6px" id="cT">Step 1: Set MIN position</div>
<div style="font-size:24px;font-weight:700;text-align:center;margin:8px 0;font-variant-numeric:tabular-nums" id="cA">40&deg;</div>
<div class="bt" style="justify-content:center;margin-bottom:8px">
<button onclick="cJ(-10)" class="cb">&laquo;</button>
<button onclick="cJ(-1)" class="cb">&minus;</button>
<button onclick="cJ(1)" class="cb">+</button>
<button onclick="cJ(10)" class="cb">&raquo;</button>
</div>
<div class="bt">
<button class="bg0" onclick="cN()" id="cO">OK &rarr;</button>
<button class="bn" onclick="cX()">Cancel</button>
</div>
</div>
<div id="cV" class="hid">
<div style="font-size:13px;font-weight:600;margin-bottom:6px">Verify positions:</div>
<div class="ir" style="margin-bottom:8px">
<span class="l">Min</span><span class="v" id="vMn">40</span>
<span class="l">Neutral</span><span class="v" id="vNt">90</span>
<span class="l">Max</span><span class="v" id="vMx">140</span>
</div>
<div class="bt" style="margin-bottom:6px">
<button onclick="cP('min')">Test Min</button>
<button onclick="cP('ntp')">Test Neutral</button>
<button onclick="cP('max')">Test Max</button>
</div>
<div class="bt">
<button class="bg0" onclick="cSv()">Save</button>
<button class="bb" onclick="cS()">Redo</button>
<button class="bn" onclick="cX()">Cancel</button>
</div>
</div>
</div>
</section>

<section>
<h2 id="escH" onclick="tog('esc')">ESC Min Speed</h2>
<div id="esc" class="hid">
<div class="sr"><label>ESC</label><input type="range" id="eS" min="1500" max="1700" step="1" value="1540"><span class="sv" id="eV">1540</span></div>
<div class="ir" style="margin:8px 0"><span class="l">Current MSP</span><span class="v" id="eM">1540</span></div>
<div class="bt">
<button class="bg0" onclick="eA()">Apply &amp; Save</button>
<button class="bn" onclick="eX()">Stop Motor</button>
</div>
<div class="fs" style="margin-top:6px">Slide until wheels just start spinning. Apply to set as MSP.</div>
</div>
</section>

<section>
<h2 id="conH" class="open" onclick="tog('con')">Debug Console</h2>
<div id="con">
<div class="cF">
<label><input type="checkbox" id="cFt" checked> Telemetry</label>
<label><input type="checkbox" id="cFc" checked> Commands</label>
<label><input type="checkbox" id="cFs" checked> System</label>
<label><input type="checkbox" id="cFl" checked> Logs</label>
<label><input type="checkbox" id="cFx"> Sent</label>
<input type="text" id="cFr" placeholder="regex filter..." style="width:110px" oninput="cFu()">
<span style="border-left:1px solid #334155;height:16px;margin:0 4px"></span>
<label><input type="checkbox" id="cAu" checked> Auto&#8595;</label>
<label><input type="checkbox" id="cTs" checked> Time</label>
<select id="cDf" title="Download format"><option value="txt">TXT</option><option value="csv">CSV</option></select>
<button onclick="cDl()" style="padding:4px 10px;font-size:11px">Download</button>
<button onclick="cCl()" style="margin-left:auto;padding:4px 10px;font-size:11px">Clear</button>
</div>
<div id="cLog"></div>
<div class="cI">
<input type="text" id="cIn" placeholder="Send command..." onkeydown="if(event.key==='Enter')cSn()">
<button onclick="cSn()">Send</button>
</div>
<div style="font-size:11px;color:#64748b;margin-top:6px">Control</div>
<div class="cP">
<button onclick="cSc('$PING')">PING</button>
<button onclick="cSc('$STATUS')">STATUS</button>
<button onclick="cSc('$START')" style="background:#15803d">START</button>
<button onclick="cSc('$STOP')" style="background:#b91c1c">STOP</button>
<button onclick="cSc('$BAT')">BATTERY</button>
<button onclick="cSc('$BEEP')">BEEP</button>
</div>
<div style="font-size:11px;color:#64748b;margin-top:6px">Diagnostics</div>
<div class="cP">
<button onclick="cSc('$DIAG')">DIAG</button>
<button onclick="cSc('$SNS')">SENSORS</button>
<button onclick="cSc('$IMU')">IMU</button>
<button onclick="cSc('$PID')">PID</button>
<button onclick="cSc('$SYS')">SYS INFO</button>
<button onclick="cSc('$LOG:ON')">Log ON</button>
<button onclick="cSc('$LOG:OFF')">Log OFF</button>
<button onclick="cSc('$HELP')">HELP</button>
</div>
<div style="font-size:11px;color:#64748b;margin-top:6px">Settings</div>
<div class="cP">
<button onclick="cSc('$GET')">GET CFG</button>
<button onclick="cSc('$SAVE')">SAVE</button>
<button onclick="cSc('$LOAD')">LOAD</button>
<button onclick="cSc('$RST')">RESET</button>
</div>
<div style="font-size:11px;color:#64748b;margin-top:6px">Tests</div>
<div class="cP">
<button onclick="cSc('$TEST:lidar')">LiDAR</button>
<button onclick="cSc('$TEST:servo')">Servo</button>
<button onclick="cSc('$TEST:taho')">Tacho</button>
<button onclick="cSc('$TEST:reactive')">Reactive</button>
<button onclick="cSc('$BEEP:1200,120')">Buzzer</button>
<button onclick="if(confirm('Motor test — ESC will spin!'))cSc('$TEST:esc')">ESC ⚠</button>
<button onclick="if(confirm('Motor test — wheels will spin!'))cSc('$TEST:speed')">Speed ⚠</button>
<button onclick="if(confirm('Autotune — car will drive!'))cSc('$TEST:autotune')">Autotune ⚠</button>
<button onclick="if(confirm('Calibration — ESC will arm!'))cSc('$TEST:cal')">Calibrate ⚠</button>
</div>
</div>
</section>

<div class="toast" id="T"></div>

<script>
var ws,fc=0,di=null,lc='',gS=[],jA=false;
var sn=4; // detected sensor count (4 or 6)
// Sensor geometry configs: [angles_deg, lat_offsets, colors]
var SN4={SS:[1,0,0,1],SD:[45,0,0,-45],SL:[.09,.04,-.04,-.09],SC:['#2ca02c','#1f77b4','#ff7f0e','#d62728'],LB:['Left','Front-Left','Front-Right','Right']};
var SN6={SS:[1,0,1,1,0,1],SD:[-90,0,-45,45,0,90],SL:[-.12,-.04,-.09,.09,.04,.12],SC:['#e377c2','#ff7f0e','#d62728','#2ca02c','#1f77b4','#9467bd'],LB:['Hard-Right','Front-Right','Right','Left','Front-Left','Hard-Left']};
function SC(){return sn>=6?SN6:SN4}
function Q(id){return document.getElementById(id)}

function cn(){
ws=new WebSocket('ws://'+location.hostname+':81/');
ws.onopen=function(){Q('D').className='dot on';Q('W').textContent='Connected';Q('nI').textContent=location.hostname};
ws.onclose=function(){Q('D').className='dot off';Q('W').textContent='Reconnecting';setTimeout(cn,2000)};
ws.onmessage=function(e){pr(e.data)};
}
function S(c){if(ws&&ws.readyState===1){ws.send(c);lc=c}}
// Commands that must be confirmed: one at a time, each waits for $ACK/$NAK.
var pq=null;
function SA(c,cb){
if(!ws||ws.readyState!==1){cb(false,'offline');return}
if(pq){cb(false,'busy (UI)');return}
pq={cb:cb,t:setTimeout(function(){var p=pq;pq=null;if(p)p.cb(false,'no reply')},1500)};
S(c);
}
function SQ(cs,done){var i=0;(function nx(){if(i>=cs.length){done(true);return}var c=cs[i++];SA(c,function(ok,r){if(!ok){done(false,c.split(':')[0]+': '+r);return}nx()})})()}
// Raw hold commands ($SRVCAL/$ESC) hold 500 ms on the car: resend every 200 ms
// while in use; stop by itself after `ms` without a new value.
var ka=null,kaE=0;
function KA(c,ms){KX();kaE=Date.now()+(ms||30000);S(c);ka=setInterval(function(){if(Date.now()>kaE){KX();return}S(c)},200)}
function KX(){if(ka){clearInterval(ka);ka=null}}
// Stop holds, let in-flight replies arrive, then run a confirmed sequence.
function KQ(cs,done){KX();setTimeout(function(){SQ(cs,done)},300)}

// --- Detect sensor count from header or field count ---
function dSn(n){
if(n===sn)return;
sn=n;
var sg=Q('sG'),i;
// Rebuild sensor boxes
sg.innerHTML='';
sg.className=n>=6?'g6':'g4';
var cfg=SC();
for(i=0;i<n;i++){
var d=document.createElement('div');d.className='sb';
d.innerHTML='<div class="v" id="s'+i+'">&mdash;</div><div class="l">'+cfg.LB[i]+' (cm)</div>';
sg.appendChild(d);
}
// Reset map wall arrays
wl=[];for(i=0;i<n;i++)wl.push([]);
tt('Detected '+n+' sensors','inf');
}

// --- Protocol ---
function pr(l){
l=l.trim();if(!l)return;
// Header / system line
if(l[0]==='#'){
// Detect sensor count from CSV header
var hc=l.split(',');var sc=0;for(var i=0;i<hc.length;i++){if(hc[i].match(/^s\d+$/))sc++}
if(sc>0)dSn(sc);
// Parse WiFi status lines into header bar
var m;
if((m=l.match(/^# Umbreon WiFi Bridge.*ESP=(.+)$/)))uESP(m[1]);
else if((m=l.match(/^#ESPVER:(.+)$/)))uESP(m[1]);
else if((m=l.match(/^# ESP:\s*(.+)$/)))uESP(m[1]);
else if((m=l.match(/^# SSID:\s*(.+)/)))Q('nI').textContent=m[1].trim();
else if((m=l.match(/^# Mode:\s*(.+)/)))Q('nI').title='Mode: '+m[1].trim();
else if((m=l.match(/^# RSSI:\s*(-?\d+)/)))uRSSI(parseInt(m[1]));
return;
}
if(l[0]==='$'){
if(l==='$PONG')tt('PONG','ok');
else if(l==='$ACK'&&pq){var p=pq;pq=null;clearTimeout(p.t);p.cb(true)}
else if(l.indexOf('$NAK:')===0&&pq){var p=pq;pq=null;clearTimeout(p.t);p.cb(false,l.slice(5))}
else if(l==='$ACK'&&ka){}
else if(l.indexOf('$NAK:')===0&&ka){KX();tt('NAK: '+l.slice(5),'err')}
else if(l==='$ACK'){
if(lc.indexOf('$SET:')===0)tt('Write OK','ok');
else if(lc==='$SAVE')tt('Save EE OK','ok');
else tt('ACK','ok');
}
else if(l.indexOf('$NAK:')===0){
var r=l.slice(5);
if(lc.indexOf('$SET:')===0)tt('Write fail: '+r,'err');
else tt('NAK: '+r,'err');
}
else if(l.indexOf('$CFG:')===0)pC(l.slice(5));
else if(l.indexOf('$BOOT:')===0)pBoot(l.slice(6));
else if(l==='$STS:RUN')sR(1);
else if(l==='$STS:MONITOR')sR(2);
else if(l==='$STS:STARTING')sR(3);
else if(l==='$STS:STOP'){sR(0);if(Q('dE').checked){Q('dE').checked=false;dL(false)}}
else if(l.indexOf('$T:PTUNE')===0){aL(l);ptMsg(l)}
else if(l.indexOf('$TR:PTUNE')===0||l.indexOf('$TR:IMC')===0||l.indexOf('$TR:PI,')===0){aL(l);ptRes(l)}
else if(l.indexOf('$T:')===0)aL(l)
else if(l.indexOf('$TR:')===0)aL(l)
else if(l.indexOf('$TDONE:pidtune')===0){aL(l);ptDn();tt('PID Tune done','inf')}
else if(l.indexOf('$TDONE:')===0){aL(l);tt('Test done','inf')}
else if(l.indexOf('$BAT:')===0){var bv=parseFloat(l.slice(5));if(bv>0.5){Q('bV').classList.remove('hid');Q('bV').textContent=bv.toFixed(1)+'V';Q('bV').style.color=bv<6.2?'#ef4444':bv<7.0?'#f59e0b':'#22c55e'}}
else if(l.indexOf('$RUN:')===0)pRUN(l.slice(5))
else if(l.indexOf('$RSSI:')===0)uRSSI(parseInt(l.slice(6)))
}else{
var p=l.split(',');
// Dynamic field count: ms + sn sensors + steer + speed + target [+ yaw + heading]
var minF=sn+4; // ms + sensors + steer + speed + target
if(p.length>=minF){
// Auto-detect sensor count on first telemetry if not set by header
if(fc===0&&sn===4){
// 12 fields = 6 sensors + IMU, 10 fields could be 4+IMU or 6-noIMU
if(p.length>=12)dSn(6);
else if(p.length===10)dSn(4); // default to 4+IMU
}
fc++;
Q('F').textContent='#'+fc;
var sv=[];
for(var i=0;i<sn;i++){sv[i]=parseInt(p[1+i]);gS[i]=sv[i];var el=Q('s'+i);if(el)el.textContent=(sv[i]/10).toFixed(1)}
var si=1+sn; // index after sensors
Q('st').textContent=p[si];
Q('sp').textContent=parseFloat(p[si+1]).toFixed(2)+' m/s';
Q('tg').textContent=parseFloat(p[si+2]).toFixed(1)+' m/s';
var hi=p.length>=sn+6,yw=0;
if(hi){yw=parseFloat(p[si+3]);Q('iR').classList.remove('hid');Q('yw').textContent=yw.toFixed(1)+'\u00b0/s';Q('hd').textContent=parseFloat(p[si+4]).toFixed(1)+'\u00b0'}
if(mOn)mU(parseInt(p[0]),sv,parseInt(p[si]),parseFloat(p[si+1]),yw,hi);
}}}

// --- RUN sub-state ---
var RS_N=['CLEAR','BLOCKED','STUCK','REVERSE','WRONG_DIR','STALL'];
var RS_B=['#15803d','#a16207','#c2410c','#b91c1c','#991b1b','#9333ea'];
function pRUN(d){
var p=d.split(',');if(p.length<5)return;
var st=parseInt(p[0]),sk=parseInt(p[1]),tn=parseFloat(p[2]),hc=parseInt(p[3]),df=parseInt(p[4]);
var el=Q('runSt');if(el){el.textContent=RS_N[st]||'?';el.style.background=RS_B[st]||'#334155'}
var se=Q('runSk');if(se)se.textContent=sk;
var te=Q('runTn');if(te)te.textContent=tn.toFixed(1)+'\u00b0';
var he=Q('runHc');if(he)he.textContent=hc+'/2';
var de=Q('runDf');if(de)de.textContent=df;
}

// --- Settings ---
// <settings-params>
// Generated by tools/gen_settings.py from shared/settings_params.def; do not edit.
var SP=[["⚠ Obstacles",[["FOD","i",10,2000,"Front Obstacle","Расстояние до препятствия спереди (см×10). Порог для экстренного разворота."],["SOD","i",10,2000,"Side Open","Минимальное расстояние сбоку для оценки \"путь открыт\" (см×10)."],["ACD","i",10,2000,"All Close","Если все датчики ближе этого значения — путь полностью закрыт (см×10)."],["CFD","i",10,2000,"Close Front","Близкое препятствие прямо — аварийный порог (см×10)."]]],["⚙ PID",[["KP","f",0,5000,"PID Kp","Пропорциональный коэффициент PID регулятора скорости."],["KI","f",0,10000,"PID Ki","Интегральный коэффициент PID регулятора скорости."],["KD","f",0,2000,"PID Kd","Дифференциальный коэффициент PID регулятора скорости."]]],["⏱ Speed/ESC",[["MSP","i",1500,2000,"Min Spd µs","Минимальная команда ESC для движения вперёд (µs)."],["XSP","i",1500,2000,"Max Spd µs","Максимальная команда ESC вперёд (µs)."],["BSP","i",1000,1500,"Min Rev µs","Минимальная команда ESC для заднего хода (µs)."],["KOP","f",0,80,"Kick %","Стартовый буст: добавочный % от диапазона ESC на время KOM."],["KOM","i",0,5000,"Kick ms","Длительность стартового буста (мс)."],["CKU","i",0,120,"Corner Kick µs","Добавка к импульсу ESC при старте с колёсами до упора, пока скорость ниже ~0.12 м/с (µs)."]]],["⇄ Steering",[["MNP","i",0,180,"Min Steer","Минимальный угол сервы (°). Полный поворот влево."],["XNP","i",0,180,"Max Steer","Максимальный угол сервы (°). Полный поворот вправо."],["NTP","i",0,180,"Neutral","Нейтральное положение сервы (°). Прямолинейное движение."]]],["☸ Tachometer",[["ENH","i",1,2000,"Enc Holes","Количество импульсов на один оборот колеса (магниты/дырки)."],["WDM","f",0.01,1,"Wheel Diam","Диаметр колеса (м). Используется для расчёта скорости в м/с."],["TGF","i",1,500,"Glitch µs","Фильтр помех тахометра: импульсы короче этого значения игнорируются (µs)."]]],["⏲ Control",[["LMS","i",10,1000,"Loop ms","Период главного цикла управления (мс)."],["SPD1","f",0,5,"Spd Clear","Целевая скорость при открытом пути (м/с)."],["SPD2","f",0,5,"Spd Block","Целевая скорость при заблокированном пути (м/с)."],["SLW","f",0,20,"Spd Slew","Максимальная скорость нарастания уставки скорости (м/с²). 0 = мгновенно."],["COE1","f",0,5,"Coef Clear","Коэффициент рулевого управления при открытом пути."],["COE2","f",0,5,"Coef Block","Коэффициент рулевого управления при заблокированном пути."]]],["⌖ Navigation",[["WDD","f",1,360,"Wrong Dir","Угол отклонения для детектирования неверного направления (°)."],["RCW","b",0,1,"Race CW","Направление трассы: включено = по часовой стрелке."],["STK","i",0,10000,"Stuck Thr","Время блокировки спереди до манёвра выезда назад (мс, не зависит от LMS)."],["STL","i",0,20000,"Stall Thr","Время почти нулевой скорости при заданной скорости до манёвра разблокировки (мс, не зависит от LMS; 0 = выкл)."],["WDT","e",0,1,"Wrong Detect","Источник детекции неверного направления: 0 = IMU (угол WDD), 1 = баланс боковых датчиков (порог WST)."],["WMT","e",0,1,"Wrong Maneuver","Манёвр при неверном направлении: 0 = длинный задний ход (LBM/LDM/LFS/LFM), 1 = бёрст-разворот (BSM/BPS/BFS/BFM)."],["WST","f",-10000,10000,"Sensor Thr","Порог баланса боковых датчиков для детекции неверного направления (при WDT=1). Знак зависит от RCW."]]],["↺ Maneuver",[["RBC","i",-1000,0,"Rev Brk Cmd","ESC-команда торможения перед реверсом (сырая команда скорости)."],["RDC","i",-1000,0,"Rev Drv Cmd","ESC-команда заднего хода при коротком манёвре (сырая команда скорости)."],["RBM","i",0,5000,"Rev Brk ms","Время подачи тормозного импульса ESC перед задним ходом (мс)."],["RDM","i",0,5000,"Rev Drv ms","Длительность заднего хода при коротком манёвре (мс)."],["LBM","i",0,5000,"Long Brk ms","Время торможения перед задним ходом в длинном манёвре (мс)."],["LDM","i",0,5000,"Long Drv ms","Длительность заднего хода в длинном манёвре (мс)."],["LFS","f",0,2,"Long Fwd Spd","Ограничение скорости при движении вперёд в длинном манёвре (м/с)."],["LFM","i",0,5000,"Long Fwd ms","Длительность движения вперёд в длинном манёвре (мс)."],["BSM","i",0,5000,"Burst Stop ms","Бёрст-манёвр: длительность остановки (мс)."],["BPS","i",0,5000,"Burst Steer ms","Бёрст-манёвр: поворот колёс до упора перед движением (мс)."],["BFS","f",0,5,"Burst Spd","Бёрст-манёвр: скорость движения вперёд (м/с)."],["BFM","i",0,5000,"Burst Fwd ms","Бёрст-манёвр: длительность движения вперёд (мс)."]]],["☑ Hardware",[["IMR","b",0,1,"IMU Rot","Повернуть IMU на 180°. Включить если гироскоп установлен перевёрнуто."],["SVR","b",0,1,"Srv Rev","Инвертировать направление сервы."],["CAL","b",0,1,"Calibrated","Флаг калибровки ESC. Установить после процедуры калибровки."],["BEN","b",0,1,"Bat Monitor","Включить мониторинг напряжения аккумулятора."],["BML","f",0.1,20,"Bat Mult","Множитель для пересчёта АЦП в вольты. Зависит от делителя напряжения."],["BLV","f",0.1,20,"Bat Low V","Порог низкого заряда аккумулятора (В). При достижении — предупреждение."]]]];
// </settings-params>
/* Settable keys: labels, kinds, ranges and tooltips come from SP (generated
 * from shared/settings_params.def). The read-only $CFG tail is listed here. */
var LB={},FL={},BL={},TT={},RG={},GR=[];
SP.forEach(function(g){
var row=[g[0]];
g[1].forEach(function(p){
var k=p[0],t=p[1];
row.push(k);LB[k]=p[4];
if(t==='f')FL[k]=1;
if(t==='b')BL[k]=1;else RG[k]=[p[2],p[3]];
TT[k]=p[5]+(t==='b'?'':(p[5]?' ':'')+'Диапазон: '+p[2]+'…'+p[3]+'.');
});
GR.push(row);
});
LB.IMU='IMU';LB.DBG='Debug';LB.SNS='Sensors';LB.SMX='Max Range';LB.FWV='Firmware';
BL.IMU=1;BL.DBG=1;
GR.push(['\u2139 Info','IMU','DBG','SNS','SMX','FWV']);
var RO={IMU:1,DBG:1,SNS:1,SMX:1,FWV:1},ST={FWV:1},OR={};

function uFW(v,subj,rst){
var el=Q('fwV');if(!el||!v)return;
el.classList.remove('hid');
el.textContent=v;
var t='Firmware '+v;
if(rst)t+=' | reset '+rst;
if(subj)t+=' | '+subj;
el.title=t;
}

function uESP(label){
var el=Q('espV');label=(label||'').trim();if(!el||!label)return;
el.classList.remove('hid');
var hm=label.match(/ heap=(\d+)\/(\d+)$/),hp='';
if(hm){label=label.slice(0,hm.index);hp=' | heap free '+hm[1]+' min '+hm[2]+' B';}
el.textContent='ESP '+label.split(' ')[0];
el.title='ESP bridge '+label+hp;
}

function pBoot(d){
var m=d.match(/(?:^|,)SNS=(\d+)/);if(m)dSn(parseInt(m[1]));
var fw=(m=d.match(/(?:^|,)FW=([^,]+)/))?m[1].trim():'';
var rst=(m=d.match(/(?:^|,)RST=([^,]+)/))?m[1].trim():'';
var subj=(m=d.match(/(?:^|,)SUBJ=(.*)$/))?m[1].trim():'';
if(fw)uFW(fw,subj,rst);
}

function pC(cfg){
var el=Q('P');el.innerHTML='';OR={};
var vals={},ps=cfg.split(','),i,kv;
for(i=0;i<ps.length;i++){kv=ps[i].split('=');if(kv.length>=2){vals[kv[0]]=kv[1];OR[kv[0]]=kv[1]}}
// Detect sensor count from SNS config value
if(vals['SNS']){var ns=parseInt(vals['SNS']);if(ns>0)dSn(ns)}
if(vals['FWV'])uFW(vals['FWV']);
if(vals['XSP']){Q('eS').min=1500;Q('eS').max=vals['XSP']}
for(var g=0;g<GR.length;g++){
var grp=GR[g],name=grp[0];
var hdr=document.createElement('div');
hdr.style.cssText='grid-column:1/-1;font-size:11px;font-weight:600;color:#94a3b8;padding:6px 0 2px;border-top:1px solid #334155;margin-top:4px';
if(g===0)hdr.style.borderTop='none';
hdr.textContent=name;
el.appendChild(hdr);
for(var j=1;j<grp.length;j++){
var k=grp[j],v=vals[k];
if(v===undefined)continue;
var d=document.createElement('div');d.className='pi';
var lb=document.createElement('label');lb.textContent=LB[k]||k;lb.title=k;
var inp;
if(BL[k]){
inp=document.createElement('input');inp.type='checkbox';inp.id='p_'+k;inp.checked=parseInt(v)!==0;
inp.style.cssText='width:20px;height:20px;accent-color:#3b82f6';
}else{
inp=document.createElement('input');inp.type=ST[k]?'text':'number';inp.id='p_'+k;inp.value=v;
inp.step=FL[k]?'any':'1';
if(RG[k]){inp.min=RG[k][0];inp.max=RG[k][1]}
}
if(RO[k])inp.disabled=true;
d.appendChild(lb);if(TT[k]){var ic=document.createElement('span');ic.className='tt-icon';ic.textContent='ⓘ';ic.onclick=function(e){e.stopPropagation();var b=this.nextElementSibling;document.querySelectorAll('.tt-box.show').forEach(function(x){x.classList.remove('show')});b.classList.toggle('show');};var tb=document.createElement('div');tb.className='tt-box';tb.textContent=TT[k];d.appendChild(ic);d.appendChild(tb);}d.appendChild(inp);el.appendChild(d);
}}
var mnp=Q('p_MNP'),xnp=Q('p_XNP'),ntp=Q('p_NTP');
if(mnp){cm=parseInt(mnp.value);Q('cMn').textContent=cm}
if(xnp){cx=parseInt(xnp.value);Q('cMx').textContent=cx}
if(ntp){cn2=parseInt(ntp.value);Q('cNt').textContent=cn2}
var msp=Q('p_MSP');
if(msp){Q('eM').textContent=msp.value;Q('eS').value=msp.value;Q('eV').textContent=msp.value}
tt('Config loaded','inf');
}

document.addEventListener('click',function(){document.querySelectorAll('.tt-box.show').forEach(function(x){x.classList.remove('show')});});
function wP(){
var inp=Q('P').querySelectorAll('input:not([disabled])'),a=[],i,k,nv;
for(i=0;i<inp.length;i++){
k=inp[i].id.slice(2);
if(!k||k.length<2||!LB[k])continue;
nv=BL[k]?(inp[i].checked?'1':'0'):inp[i].value;
if(OR.hasOwnProperty(k)){if(FL[k]?parseFloat(OR[k])===parseFloat(nv):OR[k]===nv)continue;}
a.push(k+'='+nv);
}
if(a.length){S('$SET:'+a.join(','));tt('Writing '+a.length+' params','inf')}
else tt('No changes','err');
}

function mt(n){if(confirm('Motor will spin! OK?'))S('$TEST:'+n)}
function aL(l){var e=Q('log');e.textContent+=l+'\n';e.scrollTop=e.scrollHeight}

// --- PID Tune ---
var ptD={},ptIMC=null,ptPI=null,ptCurN=0,ptEsc={};
function ptKV(l){var o={};l.replace(/([\w]+)=([\w.\-\/]+)/g,function(_,k,v){o[k]=v});return o}
function ptRst(){ptD={};ptIMC=null;ptPI=null;ptCurN=0;ptEsc={};Q('ptTb').innerHTML='';Q('ptPID').innerHTML='';Q('ptR').classList.add('hid')}
function ptMsg(l){
var kv=ptKV(l);
if(kv.phase==='arm'){ptRst();Q('pt').classList.remove('hid');Q('ptSt').textContent='Arming...';Q('ptPh').textContent='arm';return}
if(kv.phase==='error'){Q('ptSt').textContent='Error: '+(kv.msg||'?');Q('ptPh').textContent='error';return}
if(kv.phase==='step'){var sp=kv.n.split('/');ptCurN=parseInt(sp[0]);ptEsc[ptCurN]=kv.esc;Q('ptSt').textContent='Step '+kv.n+' (ESC '+kv.esc+')';Q('ptPh').textContent='step '+ptCurN;ptD[ptCurN]=[];var c=Q('ptC'),x=c.getContext('2d');x.clearRect(0,0,c.width,c.height);return}
if(kv.v!==undefined&&kv.t!==undefined){var n=parseInt(kv.n);if(!ptD[n])ptD[n]=[];ptD[n].push({t:parseFloat(kv.t),v:parseFloat(kv.v)});ptDrw(ptD[n]);return}
if(l.indexOf('step_skip')>=0){Q('ptR').classList.remove('hid');Q('ptTb').innerHTML+='<tr style="color:#64748b"><td style="padding:2px 4px">'+(kv.n||'?')+'</td><td colspan=5>skip</td></tr>'}
}
function ptRes(l){
var kv=ptKV(l);
if(kv.n&&kv.K&&kv.ss){Q('ptR').classList.remove('hid');var e=ptEsc[parseInt(kv.n)]||'';Q('ptTb').innerHTML+='<tr><td style="padding:2px 4px">'+kv.n+'</td><td style="text-align:center">'+e+'</td><td style="text-align:center">'+parseFloat(kv.ss).toFixed(3)+'</td><td style="text-align:center">'+parseFloat(kv.K).toFixed(5)+'</td><td style="text-align:center">'+parseFloat(kv.L).toFixed(2)+'</td><td style="text-align:center">'+parseFloat(kv.tau).toFixed(2)+'</td></tr>';return}
if(l.indexOf('$TR:IMC')===0){ptIMC={kp:kv.KP,ki:kv.KI,kd:kv.KD};Q('ptPID').innerHTML+='<b>IMC:</b> Kp='+kv.KP+' Ki='+kv.KI+' Kd='+kv.KD+'<br>';return}
if(l.indexOf('$TR:PI,')===0){ptPI={kp:kv.KP,ki:kv.KI};Q('ptPID').innerHTML+='<b>PI:</b> Kp='+kv.KP+' Ki='+kv.KI+'<br>';return}
if(kv.ff_esc){Q('ptPID').innerHTML+='<b>FF:</b> '+kv.ff_esc+' &micro;s<br>'}
}
function ptDrw(pts){
if(!pts||pts.length<2)return;
var c=Q('ptC'),x=c.getContext('2d'),W=c.width,H=c.height;
x.clearRect(0,0,W,H);
var mV=0;for(var i=0;i<pts.length;i++)if(pts[i].v>mV)mV=pts[i].v;
if(mV<0.1)mV=0.1;mV*=1.2;
x.strokeStyle='#1e293b';x.lineWidth=1;
for(var g=0;g<=4;g++){var y=H-g*(H/4);x.beginPath();x.moveTo(0,y);x.lineTo(W,y);x.stroke()}
x.strokeStyle='#a3e635';x.lineWidth=2;x.beginPath();
for(var i=0;i<pts.length;i++){var px=pts[i].t/4.0*W,py=H-pts[i].v/mV*H;if(i===0)x.moveTo(px,py);else x.lineTo(px,py)}
x.stroke();
x.fillStyle='#94a3b8';x.font='10px monospace';x.fillText(mV.toFixed(2)+' m/s',4,12)
}
function ptAp(m){var c=m==='imc'?ptIMC:ptPI;if(!c){tt('No results','err');return}S('$SET:KP='+c.kp+',KI='+c.ki+',KD='+(c.kd||'0'));tt('Applied '+m.toUpperCase(),'ok')}
function ptDn(){Q('ptSt').textContent='Done';Q('ptPh').textContent='done'}
function sR(r){var b=Q('R');b.textContent=r===3?'STARTING':r===2?'MON':r===1?'RUN':'STOP';b.className='bg '+(r===3?'mon':r===2?'mon':r===1?'run':'stp');var rs=Q('runSec');if(rs){if(r===1)rs.classList.remove('hid');else rs.classList.add('hid')}}
function tog(id){
Q(id).classList.toggle('hid');Q(id+'H').classList.toggle('open');
if(id==='map')mOn=!Q('map').classList.contains('hid');
}

// --- Manual drive ---
Q('dS').oninput=function(){Q('dSV').textContent=this.value};
Q('dV').oninput=function(){Q('dVV').textContent=parseFloat(this.value).toFixed(1)};
function dT(en){
S(en?'$DRVEN':'$DRVOFF');
dL(en);
if(!en)dX();
}
// UI only: the car may leave MANUAL by itself ($STS:STOP), so no commands here.
function dL(en){
Q('dS').disabled=!en;Q('dV').disabled=!en;Q('dG').disabled=!en;Q('aC').disabled=!en;
Q('jC').className=en?'':'jD';
Q('dL').textContent=en?'ENABLED':'LOCKED';
Q('dL').style.color=en?'#22c55e':'#ef4444';
if(!en){jA=false;if(di){clearInterval(di);di=null}dC();jD(0,0)}
}
function dO(){if(di||!Q('dE').checked)return;di=setInterval(function(){
var st=parseInt(Q('dS').value),sp=parseFloat(Q('dV').value);
if(Q('aC').checked&&gS.length>=sn){var r=cA(st,sp);st=r[0];sp=r[1]}
if(!(sp>=0))sp=0; /* reverse unsupported by the car: $NAK:bad_drv would let the 500 ms timeout stop it */
S('$DRV:'+st+','+sp)
},200)}
function dX(){if(di){clearInterval(di);di=null}S('$DRV:0,0');dC();jD(0,0)}
function dC(){Q('dS').value=0;Q('dSV').textContent='0';Q('dV').value=0;Q('dVV').textContent='0.0';Q('jI').textContent='Joystick: 0, 0.0'}

// --- Joystick ---
function jD(nx,ny){
var c=Q('jC'),x=c.getContext('2d'),w=c.width,h=c.height,r=w/2;
x.clearRect(0,0,w,h);
x.strokeStyle='#334155';x.lineWidth=1;
x.beginPath();x.arc(r,r,r-2,0,6.283);x.stroke();
x.strokeStyle='#1e293b';x.lineWidth=1;
x.beginPath();x.moveTo(r,4);x.lineTo(r,w-4);x.stroke();
x.beginPath();x.moveTo(4,r);x.lineTo(w-4,r);x.stroke();
x.strokeStyle='#1e293b';
x.beginPath();x.arc(r,r,r*0.1,0,6.283);x.stroke();
var kx=r+nx*(r-10),ky=r-ny*(r-10);
x.fillStyle=jA?'#3b82f6':'#64748b';
x.beginPath();x.arc(kx,ky,12,0,6.283);x.fill();
x.strokeStyle='#e2e8f0';x.lineWidth=2;
x.beginPath();x.arc(kx,ky,12,0,6.283);x.stroke();
}
function jP(e){
var c=Q('jC'),b=c.getBoundingClientRect();
var cx=b.width/2,cy=b.height/2;
var dx=(e.clientX-b.left-cx)/cx,dy=(cy-(e.clientY-b.top))/cy;
var d=Math.sqrt(dx*dx+dy*dy);
if(d>1){dx/=d;dy/=d}
if(d<0.1){dx=0;dy=0}
return[dx,dy];
}
function jU(dx,dy){
var st=Math.round(dx*1000/50)*50;
st=Math.max(-1000,Math.min(1000,st));
var sp=Math.round(dy*5)/10;
sp=Math.max(0,Math.min(0.5,sp)); /* no reverse: car $DRV accepts 0..5 m/s only */
Q('dS').value=st;Q('dSV').textContent=st;
Q('dV').value=sp;Q('dVV').textContent=sp.toFixed(1);
Q('jI').textContent='Joystick: '+st+', '+sp.toFixed(1);
jD(dx,dy);
}
(function(){
var c=Q('jC');
c.addEventListener('pointerdown',function(e){
if(!Q('dE').checked)return;
e.preventDefault();c.setPointerCapture(e.pointerId);
jA=true;var p=jP(e);jU(p[0],p[1]);dO();
});
c.addEventListener('pointermove',function(e){
if(!jA)return;var p=jP(e);jU(p[0],p[1]);
});
c.addEventListener('pointerup',function(e){
if(!jA)return;jA=false;jU(0,0);jD(0,0);dX();
});
c.addEventListener('pointercancel',function(e){
if(!jA)return;jA=false;jU(0,0);jD(0,0);dX();
});
})();
jD(0,0);

// --- Anti-Collision ---
function cA(st,sp){
var cfg=SC(),fMin=9999,lMin=9999,rMin=9999;
for(var i=0;i<sn;i++){
var d=gS[i]/10;
if(d<=0||d>800)continue;
if(cfg.SD[i]===0)fMin=Math.min(fMin,d);
else if(cfg.SD[i]>0)lMin=Math.min(lMin,d);
else rMin=Math.min(rMin,d);
}
if(sp>0){
if(fMin<=10)sp=0;
else if(fMin<=15)sp*=(fMin-10)/5;
}
if(lMin<=10){if(st<0)st=0;st+=200}
else if(lMin<=15&&st<0){st=Math.round(st*(lMin-10)/5);st+=Math.round((15-lMin)/5*100)}
if(rMin<=10){if(st>0)st=0;st-=200}
else if(rMin<=15&&st>0){st=Math.round(st*(rMin-10)/5);st-=Math.round((15-rMin)/5*100)}
st=Math.max(-1000,Math.min(1000,st));
return[st,sp];
}

// --- Servo Cal ---
var cm=40,cn2=90,cx=140,ca=90,cs=0;
var CT=['Step 1: Set MIN position','Step 2: Set MAX position','Step 3: Set NEUTRAL position'];
function cSP(p){Q('cI').className=p==='idle'?'':'hid';Q('cW').className=p==='wiz'?'':'hid';Q('cV').className=p==='verify'?'':'hid'}
function cM(a){ca=Math.max(0,Math.min(180,a));Q('cA').innerHTML=ca+'&deg;';KA('$SRVCAL:'+ca)}
function cJ(d){cM(ca+d)}
function cS(){cs=0;ca=cm;cSP('wiz');Q('cT').textContent=CT[0];Q('cO').innerHTML='OK &rarr;';cM(ca)}
function cN(){
if(cs===0){cm=ca;cs=1;ca=cx;Q('cT').textContent=CT[1];cM(ca)}
else if(cs===1){cx=ca;cs=2;ca=cn2;Q('cT').textContent=CT[2];Q('cO').innerHTML='OK &#10003;';cM(ca)}
else{cn2=ca;Q('vMn').textContent=cm;Q('vNt').textContent=cn2;Q('vMx').textContent=cx;cSP('verify')}
}
function cP(w){cM(w==='min'?cm:w==='max'?cx:cn2)}
function cSv(){
if(!(cm<=cn2&&cn2<=cx)){tt('Need Min \u2264 Neutral \u2264 Max','err');return}
var a=cm,n=cn2,x=cx;
KQ(['$STOP','$SET:MNP='+a+',NTP='+n+',XNP='+x,'$SAVE'],function(ok,r){
if(!ok){tt('Servo cal not saved: '+r,'err');return}
Q('cMn').textContent=a;Q('cNt').textContent=n;Q('cMx').textContent=x;
cSP('idle');tt('Servo cal saved','ok');
});
}
function cX(){KX();cSP('idle')}

// --- ESC Min Speed ---
// Motor runs only while the slider is held (resend 200 ms, 10 s cap);
// releasing it lets the car's 500 ms hold expire.
Q('eS').oninput=function(){Q('eV').textContent=this.value;KA('$ESC:'+this.value,10000)};
Q('eS').addEventListener('pointerup',function(){KX()});
Q('eS').addEventListener('pointercancel',function(){KX()});
Q('eS').addEventListener('blur',function(){KX()});
function eA(){var v=Q('eS').value;
KQ(['$STOP','$SET:MSP='+v,'$SAVE'],function(ok,r){
if(!ok){tt('MSP not saved: '+r,'err');return}
Q('eM').textContent=v;tt('MSP='+v+' saved','ok');
});
}
function eX(){KX();Q('eS').value=1500;Q('eV').textContent='1500'}

// --- Track Map ---
var mx=0,my=0,mh=0,mp=0,ms=150,mo=0,mn=0;
var tr=[],wl=[[],[],[],[]],md=false;
var mOn=true,mLi=false,mAll=false;
// Valid ToF range for the map (mm). The car reports 9999 for no target/invalid,
// clamps good readings at 2000 (MAX_SENSOR_RANGE), and the raw VL53L0X overflow
// is 8190/8191, so anything outside [MP_MIN,MP_MAX) is "no point", never a far wall.
// MP_MIN: below ~20 mm the VL53L0X is unreliable; 0 means no reading.
var MP_MIN=20,MP_MAX=2000;
try{mAll=localStorage.getItem('mapAll')==='1'}catch(e){}
Q('mA').checked=mAll;
var TRL=600,WLL=400;
var SF=.253,WB=.173,MX=28*Math.PI/180;

function mOk(mm){return mm>=MP_MIN&&mm<MP_MAX}
// Side sensors: 90 deg and 45 deg (front sensors excluded) unless 'All sensors' is on
function mUse(i,cfg){return mAll||cfg.SS[i]===1}
function mAs(on){
mAll=on;
try{localStorage.setItem('mapAll',on?'1':'0')}catch(e){}
for(var i=0;i<sn;i++)wl[i]=[];
md=true;
}

function mLt(on){
mLi=on;
if(on){TRL=150;WLL=100;
while(tr.length>TRL)tr.shift();
for(var i=0;i<sn;i++)while(wl[i]&&wl[i].length>WLL)wl[i].shift();
}else{TRL=600;WLL=400}
}

function mU(t,sv,st,sp,yw,hi){
if(mp===0){mp=t;return}
var dt=(t-mp)/1000;mp=t;
if(dt<=0||dt>1)return;
if(hi){mh+=yw*Math.PI/180*dt}
else{var sa=st/1000*MX;if(Math.abs(sa)>.001)mh+=sp*dt/(WB/Math.tan(sa))}
mx+=sp*dt*Math.cos(mh);my+=sp*dt*Math.sin(mh);
tr.push([mx,my]);if(tr.length>TRL)tr.shift();
if(!mLi){
var cfg=SC(),ch=Math.cos(mh),sh=Math.sin(mh),i,dm,sx,sy,ra;
for(i=0;i<sn;i++){
if(!mUse(i,cfg)||!mOk(sv[i]))continue;
dm=sv[i]/1000;
sx=mx+SF*ch-cfg.SL[i]*sh;sy=my+SF*sh+cfg.SL[i]*ch;
ra=mh+cfg.SD[i]*Math.PI/180;
if(!wl[i])wl[i]=[];
wl[i].push([sx+dm*Math.cos(ra),sy+dm*Math.sin(ra)]);
if(wl[i].length>WLL)wl[i].shift();
}}
md=true;
}

function mD(){
var c=Q('mC');if(!c||!mOn)return;
var w=c.clientWidth,h=c.clientHeight;if(w<2)return;
c.width=w;c.height=h;
var ctx=c.getContext('2d'),ox=mo,oy=mn,i,j,p,p0,pl;
var cfg=SC();
ctx.fillStyle='#020617';ctx.fillRect(0,0,w,h);
if(Q('mF').checked&&tr.length>0){ox=-(mx*ms);oy=my*ms}
function tx(a,b){return[w/2+a*ms+ox,h/2-b*ms+oy]}
if(!mLi){
ctx.strokeStyle='#1e293b';ctx.lineWidth=1;
var gs=ms<50?1:ms<150?.5:.2;
var x0=(-w/2-ox)/ms,x1=(w/2-ox)/ms,y0=(-h/2+oy)/ms,y1=(h/2+oy)/ms;
for(var gx=Math.floor(x0/gs)*gs;gx<=x1;gx+=gs){p=tx(gx,0);ctx.beginPath();ctx.moveTo(p[0],0);ctx.lineTo(p[0],h);ctx.stroke()}
for(var gy=Math.floor(y0/gs)*gs;gy<=y1;gy+=gs){p=tx(0,gy);ctx.beginPath();ctx.moveTo(0,p[1]);ctx.lineTo(w,p[1]);ctx.stroke()}
}
if(!mLi){
for(i=0;i<sn;i++){if(!wl[i])continue;ctx.fillStyle=cfg.SC[i];for(j=0;j<wl[i].length;j++){p=tx(wl[i][j][0],wl[i][j][1]);ctx.fillRect(p[0]-1.5,p[1]-1.5,3,3)}}
}
if(tr.length>1){
ctx.strokeStyle='#eab308';ctx.lineWidth=1.5;ctx.beginPath();
p0=tx(tr[0][0],tr[0][1]);ctx.moveTo(p0[0],p0[1]);
var step=Math.max(1,Math.floor(tr.length/300));
for(j=step;j<tr.length;j+=step){p=tx(tr[j][0],tr[j][1]);ctx.lineTo(p[0],p[1])}
pl=tx(tr[tr.length-1][0],tr[tr.length-1][1]);ctx.lineTo(pl[0],pl[1]);ctx.stroke();
}
if(tr.length>0){
var cp=tx(mx,my);
ctx.fillStyle='#fff';ctx.beginPath();ctx.arc(cp[0],cp[1],5,0,6.283);ctx.fill();
ctx.strokeStyle='#eab308';ctx.lineWidth=2;ctx.beginPath();
ctx.moveTo(cp[0],cp[1]);ctx.lineTo(cp[0]+14*Math.cos(-mh),cp[1]+14*Math.sin(-mh));ctx.stroke();
if(!mLi){
var ch2=Math.cos(mh),sh2=Math.sin(mh);
for(i=0;i<sn;i++){
if(!mUse(i,cfg))continue;
var sx2=mx+SF*ch2-cfg.SL[i]*sh2,sy2=my+SF*sh2+cfg.SL[i]*ch2;
var ra2=mh+cfg.SD[i]*Math.PI/180;
var sp2=tx(sx2,sy2),ep=tx(sx2+.5*Math.cos(ra2),sy2+.5*Math.sin(ra2));
ctx.strokeStyle=cfg.SC[i];ctx.lineWidth=1;ctx.globalAlpha=.4;
ctx.beginPath();ctx.moveTo(sp2[0],sp2[1]);ctx.lineTo(ep[0],ep[1]);ctx.stroke();
ctx.globalAlpha=1;
}}}
Q('mP').textContent=mx.toFixed(2)+', '+my.toFixed(2);
}

function mR(){mx=0;my=0;mh=0;mp=0;mo=0;mn=0;tr=[];wl=[];for(var i=0;i<sn;i++)wl.push([]);mD()}
function mZ(f){ms*=f;ms=Math.max(10,Math.min(3000,ms));mD()}

(function(){
var c=Q('mC'),dg=null,pn=0;
c.addEventListener('pointerdown',function(e){if(Q('mF').checked)Q('mF').checked=false;dg={x:e.clientX,y:e.clientY};c.setPointerCapture(e.pointerId)});
c.addEventListener('pointermove',function(e){if(!dg)return;mo+=e.clientX-dg.x;mn+=e.clientY-dg.y;dg={x:e.clientX,y:e.clientY};mD()});
c.addEventListener('pointerup',function(){dg=null});
c.addEventListener('pointercancel',function(){dg=null});
c.addEventListener('wheel',function(e){e.preventDefault();mZ(e.deltaY<0?1.15:.87)},{passive:false});
c.addEventListener('touchstart',function(e){if(e.touches.length===2){var dx=e.touches[0].clientX-e.touches[1].clientX,dy=e.touches[0].clientY-e.touches[1].clientY;pn=Math.sqrt(dx*dx+dy*dy)}},{passive:true});
c.addEventListener('touchmove',function(e){if(e.touches.length===2&&pn>0){var dx=e.touches[0].clientX-e.touches[1].clientX,dy=e.touches[0].clientY-e.touches[1].clientY;var d=Math.sqrt(dx*dx+dy*dy);mZ(d/pn);pn=d}},{passive:true});
})();
setInterval(function(){if(md){md=false;mD()}},200);

// --- Toast ---
var ti=null;
function tt(m,t){var e=Q('T');e.textContent=m;e.className='toast '+(t||'inf')+' show';if(ti)clearTimeout(ti);ti=setTimeout(function(){e.classList.remove('show')},2000)}

// --- Debug Console ---
var cMx=500,cMax=2000,cRx=null,cHs=[],cBuf=[];var cHi=-1;
function cTm(d){return ('0'+d.getHours()).slice(-2)+':'+('0'+d.getMinutes()).slice(-2)+':'+('0'+d.getSeconds()).slice(-2)+'.'+('00'+d.getMilliseconds()).slice(-3)}
function cTy(c){return c==='cr'?'telemetry':c==='cs'?'command':c==='ct'?'system':c==='cl'?'log':c==='cc'?'sent':'entry'}
function cCv(v){return '"'+String(v).replace(/"/g,'""')+'"'}
function cAl(msg,cls){
var el=Q('cLog');if(!el)return;
var now=new Date(),cl=cls||'cr';
cBuf.push({t:now,c:cl,m:msg});
while(cBuf.length>cMax)cBuf.shift();
// Checkbox filter: cls = cr(telemetry), cs(command $), ct(system #), cl(log $L:), cc(sent)
if(cl==='cr'&&!Q('cFt').checked)return;
if(cl==='cs'&&!Q('cFc').checked)return;
if(cl==='ct'&&!Q('cFs').checked)return;
if(cl==='cl'&&!Q('cFl').checked)return;
if(cl==='cc'&&!Q('cFx').checked)return;
// Regex filter (applied on top of checkboxes)
var rx=Q('cFr').value;
if(rx){try{if(!cRx||cRx._s!==rx){cRx=new RegExp(rx,'i');cRx._s=rx}}catch(e){}
if(cRx&&!cRx.test(msg))return}
var s=document.createElement('span');
s.className=cl;
if(Q('cTs').checked){s.textContent='['+cTm(now)+'] '+msg+'\n'}
else{s.textContent=msg+'\n'}
el.appendChild(s);
while(el.childNodes.length>cMx)el.removeChild(el.firstChild);
if(Q('cAu').checked)el.scrollTop=el.scrollHeight;
}
function cFu(){cRx=null} // reset cached regex on input change
function cCl(){Q('cLog').innerHTML='';cBuf=[]}
function cDl(){
if(!cBuf.length){tt('No logs','err');return}
var fmt=Q('cDf').value,data,mime,ext;
if(fmt==='csv'){
var rows=['time,type,message'];
for(var i=0;i<cBuf.length;i++){var e=cBuf[i];rows.push([cCv(e.t.toISOString()),cCv(cTy(e.c)),cCv(e.m)].join(','))}
data=rows.join('\n')+'\n';mime='text/csv';ext='csv';
}else{
data=cBuf.map(function(e){return '['+cTm(e.t)+'] ['+cTy(e.c)+'] '+e.m}).join('\n')+'\n';mime='text/plain';ext='txt';
}
var b=new Blob([data],{type:mime+';charset=utf-8'}),a=document.createElement('a');
a.href=URL.createObjectURL(b);
a.download='umbreon-log-'+new Date().toISOString().replace(/[:.]/g,'-')+'.'+ext;
document.body.appendChild(a);a.click();
setTimeout(function(){URL.revokeObjectURL(a.href);a.remove()},0);
tt('Log downloaded','ok');
}
function cSn(){var inp=Q('cIn'),v=inp.value.trim();if(!v)return;S(v);cAl('> '+v,'cc');cHs.push(v);if(cHs.length>50)cHs.shift();cHi=-1;inp.value=''}
function cSc(c){S(c);cAl('> '+c,'cc')}
// Arrow key history in console input
Q('cIn').addEventListener('keydown',function(e){
if(e.key==='ArrowUp'&&cHs.length){e.preventDefault();if(cHi<0)cHi=cHs.length;cHi--;if(cHi>=0)this.value=cHs[cHi]}
if(e.key==='ArrowDown'&&cHs.length){e.preventDefault();cHi++;if(cHi>=cHs.length){cHi=-1;this.value=''}else{this.value=cHs[cHi]}}
});

// Hook into existing ws.onmessage to log all incoming
var _origPr=pr;
var cTel=0; // telemetry throttle: only log every Nth line
pr=function(l){
l=l.trim();if(!l)return;
if(l.indexOf('$L:')===0){
cAl(l,'cl'); // debug log line
}else if(l[0]==='$'){
cAl(l,'cs');
}else if(l[0]==='#'){
cAl(l,'ct');
}else{
// Telemetry: throttle (every 25th line)
cTel++;if(cTel%25===0)cAl(l,'cr');
}
_origPr(l);
};

// --- RSSI display ---
function uRSSI(r){
var el=Q('rssi');if(!el||r===0)return;
el.classList.remove('hid');
// Signal bars: ▂▄▆█
var bars,color;
if(r>-50){bars='\u2582\u2584\u2586\u2588';color='#22c55e'}
else if(r>-60){bars='\u2582\u2584\u2586\u2007';color='#22c55e'}
else if(r>-70){bars='\u2582\u2584\u2007\u2007';color='#f59e0b'}
else if(r>-80){bars='\u2582\u2007\u2007\u2007';color='#ef4444'}
else{bars='\u2582\u2007\u2007\u2007';color='#991b1b'}
el.innerHTML='<span style="letter-spacing:-1px">'+bars+'</span> '+r+'dBm';
el.style.color=color;
}

cn();
setInterval(function(){S('$BAT');S('$RSSI')},5000);
</script>
</body>
</html>)rawliteral";
