"""Small, dependency-free browser dashboard for a live rover simulation."""
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import threading
import time
from urllib.parse import urlparse

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, Imu, JointState, LaserScan
from std_msgs.msg import Float64, Float64MultiArray, String


PAGE = r'''<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Rover Terrain Lab</title>
<style>
:root{color-scheme:dark;--bg:#101513;--panel:#19211e;--line:#303b35;--muted:#a8b5ad;--green:#a6d67b;--orange:#dfa65d;--red:#eb7770}
*{box-sizing:border-box}body{margin:0;background:radial-gradient(ellipse at 15% 0,#29372e 0,transparent 38%),var(--bg);color:#edf2ee;font:15px/1.5 system-ui,-apple-system,Segoe UI,sans-serif}
main{max-width:1240px;margin:auto;padding:26px 22px 48px}.top{display:flex;justify-content:space-between;align-items:center;gap:18px;margin-bottom:20px}.eyebrow{color:var(--green);font-size:12px;letter-spacing:.15em;text-transform:uppercase;font-weight:700}.top h1{font-size:clamp(27px,4vw,42px);line-height:1.1;margin:5px 0}.muted{color:var(--muted)}.connection{border:1px solid var(--line);border-radius:999px;padding:8px 12px;white-space:nowrap}.dot{display:inline-block;width:9px;height:9px;border-radius:50%;background:var(--red);margin-right:8px}.dot.live{background:var(--green);box-shadow:0 0 12px #a6d67b88}
.grid{display:grid;grid-template-columns:1.1fr .9fr;gap:16px}.card{background:linear-gradient(140deg,#1b2420,#151b18);border:1px solid var(--line);border-radius:16px;padding:18px;box-shadow:0 12px 32px #0002}.wide{grid-column:1/-1}.card h2{font-size:17px;margin:0 0 4px}.card h3{font-size:13px;color:var(--muted);margin:0 0 10px;font-weight:600}.worldrow{display:flex;gap:12px;align-items:center}.preview{width:43%;height:196px;object-fit:cover;border-radius:12px;border:1px solid #3d4a41;background:linear-gradient(180deg,#6e8b9a 0 42%,#657951 43%,#343d30 100%)}.worldinfo{flex:1}.badge{display:inline-block;color:var(--green);border:1px solid #637d55;border-radius:999px;padding:3px 9px;font-size:12px;margin-bottom:9px}.worldinfo p{margin:7px 0 14px}.world-actions{display:flex;gap:8px;flex-wrap:wrap}.button,button{font:inherit;color:#edf2ee;background:#28352e;border:1px solid #425348;border-radius:9px;padding:9px 12px;cursor:pointer}.button:hover,button:hover{background:#35483a}.primary{background:#49683c;border-color:#6d945a}.small{font-size:12px;padding:7px 9px}.metric-grid{display:grid;grid-template-columns:repeat(4,1fr);gap:9px;margin-top:14px}.metric{background:#111714;border:1px solid #2b3730;border-radius:11px;padding:12px}.metric .label{color:var(--muted);font-size:12px}.metric .value{font-size:22px;font-weight:650;margin-top:3px;font-variant-numeric:tabular-nums}.metric .unit{font-size:12px;color:var(--muted);font-weight:400}.controls{display:grid;grid-template-columns:1fr auto;gap:14px;align-items:center}.pad{display:grid;grid-template-columns:repeat(3,62px);grid-template-rows:repeat(2,52px);gap:6px;justify-content:center}.pad button{font-size:21px;touch-action:none;user-select:none}.pad [data-v="1"]{grid-column:2}.pad [data-v="-1"]{grid-column:2;grid-row:2}.pad [data-w="1"]{grid-column:1;grid-row:2}.pad [data-w="-1"]{grid-column:3;grid-row:2}.sliderbox{min-width:130px}.sliderbox input{width:100%;accent-color:var(--green)}.note{font-size:12px;color:var(--muted);margin:12px 0 0}.table{width:100%;border-collapse:collapse;margin-top:12px;font-size:13px}.table th,.table td{padding:10px 8px;text-align:right;border-bottom:1px solid #2d3731;font-variant-numeric:tabular-nums}.table th:first-child,.table td:first-child{text-align:left}.table th{color:var(--muted);font-weight:600}.chart{width:100%;height:255px;display:block;background:#101613;border:1px solid #29342d;border-radius:10px;margin-top:12px}.legend{display:flex;gap:15px;flex-wrap:wrap;font-size:12px;color:var(--muted)}.legend i{display:inline-block;width:8px;height:8px;border-radius:50%;margin-right:5px}.foot{font-size:12px;color:var(--muted);margin-top:11px}.code{font:12px ui-monospace,SFMono-Regular,monospace;background:#101613;border:1px solid #303b35;border-radius:7px;padding:8px;overflow-wrap:anywhere}.statusline{display:flex;justify-content:space-between;gap:10px;color:var(--muted);font-size:12px;margin-top:10px}
@media(max-width:800px){.grid{grid-template-columns:1fr}.wide{grid-column:auto}.metric-grid{grid-template-columns:repeat(2,1fr)}.worldrow{align-items:flex-start;flex-direction:column}.preview{width:100%;height:180px}.controls{grid-template-columns:1fr}.sliderbox{max-width:220px}}
.cam-grid{display:grid;grid-template-columns:1.25fr .75fr;gap:18px;align-items:start}.camera-feed{display:block;width:100%;aspect-ratio:4/3;max-height:410px;object-fit:cover;background:#080b09;border:1px solid #39443d;border-radius:11px}.decision{min-height:54px;background:#111714;border:1px solid #2c3830;border-radius:10px;padding:12px;margin:12px 0;color:var(--green);font-weight:650}.auto-buttons{display:flex;gap:8px;flex-wrap:wrap;margin-top:12px}.auto-buttons button{flex:1;min-width:140px}.autobadge{color:var(--orange);font-size:12px;font-weight:700;letter-spacing:.08em}.autobadge.active{color:var(--green)}
@media(max-width:800px){.cam-grid{grid-template-columns:1fr}}
.map-wrap{display:grid;grid-template-columns:minmax(0,1.3fr) minmax(220px,.7fr);gap:16px;align-items:start}.map-canvas{display:block;width:100%;aspect-ratio:1;max-width:640px;background:#101613;border:1px solid #39443d;border-radius:11px}.scan-canvas{display:block;width:100%;max-width:360px;aspect-ratio:1;background:#101613;border:1px solid #39443d;border-radius:11px}.twin-grid{display:grid;grid-template-columns:repeat(4,1fr);gap:9px;margin-top:14px}.limit{display:inline-flex;align-items:center;gap:7px;background:#302c1c;border:1px solid #706136;border-radius:999px;padding:6px 11px;color:#f1d887;font-size:13px;font-weight:700}.auto-speed-control{max-width:420px;margin-top:14px}.auto-speed-control input{width:100%;accent-color:var(--green)}.status-good{color:var(--green)}
@media(max-width:800px){.map-wrap{grid-template-columns:1fr}.twin-grid{grid-template-columns:repeat(2,1fr)}}
</style></head>
<body><main>
<header class="top"><div><div class="eyebrow">Live lidar · mapped autonomy · Gazebo Harmonic</div><h1>Rover Terrain Lab</h1><div class="muted">Track the rover on the generated mountain route, inspect sensors and twin decisions, or drive manually.</div></div><div class="connection"><span id="dot" class="dot"></span><span id="connection">Waiting for simulation</span></div></header>
<div class="grid">
 <section class="card wide"><h2>Active environment</h2><h3>Locally generated mountain and wet-road worlds with physical terrain collision and friction regions.</h3><div class="worldrow"><img id="preview" src="/terrain-preview.png" class="preview" alt="Generated terrain and route preview"><div class="worldinfo"><div id="worldbadge" class="badge">Detecting world…</div><p id="worlddescription">Waiting for dashboard connection.</p><div id="postedLimit" class="limit">POSTED ROUTE LIMIT · 100 km/h</div><div class="world-actions"><button id="copyMountain" class="small">Copy mountain simulation command</button><button id="copyForest" class="small">Copy muddy forest command</button><button id="copyRain" class="small">Copy rainy-road command</button><button id="copySmooth" class="small">Copy smooth control command</button></div><p class="note">The research rover remains at its existing small scale and model speed (maximum 0.6 m/s in Gazebo); the posted route limit does not override the model's physical speed cap.</p></div></div></section>
 <section class="card wide"><h2>Route map · digital twin</h2><h3>Generated terrain preview, autonomous ghat path, physical speed breakers, live Gazebo pose and digital twin pose</h3><div class="map-wrap"><canvas id="map" class="map-canvas" aria-label="Live route map"></canvas><div><div class="legend"><span><i style="background:#f0cf74"></i>Gazebo</span><span><i style="background:#79c7ed"></i>Digital twin</span><span><i style="background:#42c3e6"></i>Speed breaker</span></div><div id="mapStatus" class="decision">Waiting for vehicle position</div><div id="speedBreakerStatus" class="statusline">Route has 5 physical speed breakers</div><div id="routeStatus" class="statusline">Autonomous route ready · press START VEHICLE</div></div></div></section>
 <section class="card wide"><div class="cam-grid"><div><h2>Live onboard camera</h2><h3>Front RGB camera stream from the moving rover</h3><img id="camera" class="camera-feed" alt="Waiting for live camera frames"><div id="cameraStatus" class="statusline"><span>Waiting for camera stream</span><span>RGB · live</span></div><h2 style="margin-top:18px">Lidar signal · 360° scan</h2><h3>Live ROS 2 /scan ranges around the rover</h3><canvas id="scan" class="scan-canvas" aria-label="Live lidar scan"></canvas><div id="scanStatus" class="statusline"><span>Waiting for /scan</span><span>0–18 m</span></div></div><div><h2>Autonomous decisions</h2><h3>Mapped route, lidar safety, twin slip decision and closed-loop speed control</h3><div id="autoBadge" class="autobadge">MANUAL MODE</div><div id="decision" class="decision">Manual control ready</div><div class="metric-grid"><div class="metric"><div class="label">Front lidar</div><div class="value" id="frontRange">—<span class="unit"> m</span></div></div><div class="metric"><div class="label">Left lidar</div><div class="value" id="leftRange">—<span class="unit"> m</span></div></div><div class="metric"><div class="label">Right lidar</div><div class="value" id="rightRange">—<span class="unit"> m</span></div></div><div class="metric"><div class="label">Speed target</div><div class="value" id="targetSpeed">0.00<span class="unit"> m/s</span></div></div></div><div class="metric-grid"><div class="metric"><div class="label">Measured speed</div><div class="value" id="measuredAutoSpeed">—<span class="unit"> m/s</span></div></div><div class="metric"><div class="label">Speed error</div><div class="value" id="speedError">—<span class="unit"> m/s</span></div></div><div class="metric"><div class="label">Controller output</div><div class="value" id="autoSpeed">0.00<span class="unit"> m/s</span></div></div></div><div class="auto-speed-control"><label for="autoLimit">Autonomous speed cap <span id="autoLimitLabel">0.18</span> m/s</label><input id="autoLimit" type="range" min="0.05" max="0.35" step="0.01" value="0.18"></div><div class="auto-buttons"><button id="startAuto" class="primary">START AUTONOMOUS PATH</button><button id="stopAuto">STOP</button></div><p class="note">The PI controller compares target and measured Gazebo speed. It rate-limits acceleration, slows on wet road, standing water, scree, speed breakers and steep tilt, and uses the digital twin slip decision to reduce speed.</p></div></div></section>
 <section class="card"><h2>Live terrain response</h2><h3>Sensor and motion values from ROS 2 topics</h3><div class="metric-grid"><div class="metric"><div class="label">IMU pitch</div><div class="value" id="pitch">—<span class="unit"> °</span></div></div><div class="metric"><div class="label">IMU roll</div><div class="value" id="roll">—<span class="unit"> °</span></div></div><div class="metric"><div class="label">Wheel speed</div><div class="value" id="wheel">—<span class="unit"> m/s</span></div></div><div class="metric"><div class="label">Ground speed</div><div class="value" id="ground">—<span class="unit"> m/s</span></div></div></div><div class="metric-grid"><div class="metric"><div class="label">Speed difference proxy</div><div class="value" id="slip">—<span class="unit"> %</span></div></div><div class="metric"><div class="label">Command speed</div><div class="value" id="cmdspeed">0.00<span class="unit"> m/s</span></div></div><div class="metric"><div class="label">Left wheel</div><div class="value" id="leftwheel">—<span class="unit"> rad/s</span></div></div><div class="metric"><div class="label">Right wheel</div><div class="value" id="rightwheel">—<span class="unit"> rad/s</span></div></div></div><p class="note">Speed difference compares wheel-derived speed with Gazebo body speed. It is a diagnostic proxy, not a direct tire contact measurement.</p></section>
 <section class="card"><h2>Hold to drive</h2><h3>Release a button to stop. Escape also sends stop.</h3><div class="controls"><div class="pad"><button data-v="1" aria-label="Forward">▲</button><button data-w="1" aria-label="Turn left">↶</button><button data-v="-1" aria-label="Reverse">▼</button><button data-w="-1" aria-label="Turn right">↷</button></div><div class="sliderbox"><label for="speed">Forward speed <span id="speedlabel">0.25</span> m/s</label><input id="speed" type="range" min="0.05" max="0.35" step="0.05" value="0.25"><button id="stop" class="primary" style="width:100%;margin-top:9px">STOP</button></div></div><div id="cmdstate" class="statusline"><span>Dashboard drive idle</span><span>max 0.35 m/s</span></div></section>
 <section class="card wide"><h2>Digital twin & decision layer</h2><h3>Independent encoder + IMU twin, slip-aware confidence and online calibration decision</h3><div class="twin-grid"><div class="metric"><div class="label">Twin confidence</div><div class="value" id="twinConfidence">—<span class="unit"> %</span></div></div><div class="metric"><div class="label">Yaw-rate residual</div><div class="value" id="twinResidual">—<span class="unit"> rad/s</span></div></div><div class="metric"><div class="label">Calibration confidence</div><div class="value" id="calibConfidence">—<span class="unit"> %</span></div></div><div class="metric"><div class="label">Twin track width</div><div class="value" id="twinTrack">—<span class="unit"> m</span></div></div><div class="metric"><div class="label">Twin/Gazebo offset</div><div class="value" id="twinOffset">—<span class="unit"> m</span></div></div></div><div id="decisionStatus" class="decision">Waiting for digital twin and calibration decision topics</div><div class="statusline"><span id="twinStatus">/odom/digital_twin · waiting</span><span id="calibrationStatus">Online calibration · waiting</span></div></section>
 <section class="card wide"><h2>Odometry comparison</h2><h3>Live XY paths, beginning at each estimator's first received position</h3><div class="legend"><span><i style="background:#f0cf74"></i>Gazebo</span><span><i style="background:#79c7ed"></i>Encoder</span><span><i style="background:#a6d67b"></i>Fused</span><span><i style="background:#dc92d3"></i>EKF</span><span><i style="background:#79c7ed"></i>Digital twin</span></div><canvas id="plot" class="chart"></canvas><table class="table"><thead><tr><th>Source</th><th>X (m)</th><th>Y (m)</th><th>Yaw (°)</th><th>Forward (m/s)</th></tr></thead><tbody id="poses"></tbody></table><div class="statusline"><span id="simclock">Simulation clock: waiting</span><span id="updates">Waiting for ROS data</span></div></section>
</div><div class="foot">Dashboard serves locally at 127.0.0.1. Odometry estimates are displayed as published; experimental sources should not be treated as validated measurements.</div>
</main>
<script>
const $=id=>document.getElementById(id);let data=null;let active={v:0,w:0};let timer=null;
const colors={gazebo:'#f0cf74',encoder:'#b78be0',fused:'#a6d67b',ekf:'#dc92d3',digital_twin:'#79c7ed'};
const terrainMap=new Image();terrainMap.src='/terrain-preview.png';terrainMap.onload=()=>{if(data)drawMap()};
async function post(v,w){try{await fetch('/command',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({linear:v,angular:w})})}catch(e){}}
async function postAutonomy(enabled){try{await fetch('/autonomy',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({enabled})})}catch(e){}}
async function postAutoSpeed(mps){try{await fetch('/auto-speed',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({mps})})}catch(e){}}
function stop(){active={v:0,w:0};if(timer){clearInterval(timer);timer=null}postAutonomy(false);post(0,0);$('cmdstate').innerHTML='<span>Dashboard drive idle</span><span>stop sent</span>'}
function start(v,w){postAutonomy(false);if(timer)clearInterval(timer);active={v,w};post(v,w);timer=setInterval(()=>post(active.v,active.w),180);$('cmdstate').innerHTML='<span>Sending held manual command</span><span>release to stop</span>'}
document.querySelectorAll('.pad button').forEach(b=>{const v=Number(b.dataset.v||0),w=Number(b.dataset.w||0);b.addEventListener('pointerdown',e=>{e.preventDefault();b.setPointerCapture(e.pointerId);start(v*Number($('speed').value),w*0.65)});b.addEventListener('pointerup',stop);b.addEventListener('pointercancel',stop);b.addEventListener('lostpointercapture',stop)});
$('stop').addEventListener('click',stop);$('stopAuto').addEventListener('click',stop);$('startAuto').addEventListener('click',()=>{if(timer){clearInterval(timer);timer=null}postAutonomy(true);$('cmdstate').innerHTML='<span>Autonomous mode requested</span><span>use STOP to halt</span>'});window.addEventListener('keydown',e=>{if(e.key==='Escape')stop()});$('speed').addEventListener('input',()=> $('speedlabel').textContent=Number($('speed').value).toFixed(2));
$('autoLimit').addEventListener('input',()=>{const speed=Number($('autoLimit').value);$('autoLimitLabel').textContent=speed.toFixed(2);postAutoSpeed(speed)});
async function copyWorld(world,launch='sim.launch.py'){const cmd=`source /opt/ros/jazzy/setup.bash && source ~/Desktop/iot/ros2_ws/install/setup.bash && ros2 launch research_bringup ${launch} headless:=false dashboard:=true speed_limit_kmh:=100 left_friction:=1.0 right_friction:=1.0 left_slip:=0.02 right_slip:=0.02${launch==='sim.launch.py'?' world:='+world:''}`;try{await navigator.clipboard.writeText(cmd);$('cmdstate').innerHTML='<span>Launch command copied</span><span>'+world+'</span>'}catch(e){prompt('Copy launch command:',cmd)}}
$('copyMountain').onclick=()=>copyWorld('mountain_terrain.sdf');$('copyForest').onclick=()=>copyWorld('wet_mountain_forest.sdf','mountain_forest.launch.py');$('copyRain').onclick=()=>copyWorld('rainy_road.sdf');$('copySmooth').onclick=()=>copyWorld('smooth_terrain.sdf');
function fmt(n,d=2){return Number.isFinite(n)?n.toFixed(d):'—'}
function setMetric(id,n,d=2){$(id).innerHTML=fmt(n,d)+'<span class="unit">'+($(id).querySelector('.unit')?.textContent||'')+'</span>'}
function canvasContext(id){const c=$(id),ctx=c.getContext('2d'),r=c.getBoundingClientRect(),dpr=window.devicePixelRatio||1;c.width=Math.max(1,r.width*dpr);c.height=Math.max(1,r.height*dpr);ctx.setTransform(dpr,0,0,dpr,0,0);return {c,ctx,w:r.width,h:r.height}}
function draw(){const {ctx,w,h}=canvasContext('plot');ctx.fillStyle='#101613';ctx.fillRect(0,0,w,h);ctx.strokeStyle='#29342d';ctx.lineWidth=1;for(let i=1;i<5;i++){ctx.beginPath();ctx.moveTo(0,h*i/5);ctx.lineTo(w,h*i/5);ctx.stroke();ctx.beginPath();ctx.moveTo(w*i/5,0);ctx.lineTo(w*i/5,h);ctx.stroke()}if(!data)return;let pts=[];for(const k of Object.keys(colors)){const a=data.history?.[k]||[];if(a.length)pts.push(...a)}if(!pts.length)return;const xs=pts.map(p=>p[0]),ys=pts.map(p=>p[1]);let xmin=Math.min(...xs),xmax=Math.max(...xs),ymin=Math.min(...ys),ymax=Math.max(...ys);const span=Math.max(xmax-xmin,ymax-ymin,.8),pad=20,s=Math.min((w-2*pad)/span,(h-2*pad)/span),cx=(xmin+xmax)/2,cy=(ymin+ymax)/2;for(const [k,color] of Object.entries(colors)){const a=data.history?.[k]||[];if(a.length<2)continue;ctx.strokeStyle=color;ctx.lineWidth=2;ctx.beginPath();a.forEach((p,i)=>{const x=w/2+(p[0]-cx)*s,y=h/2-(p[1]-cy)*s;i?ctx.lineTo(x,y):ctx.moveTo(x,y)});ctx.stroke();ctx.fillStyle=color;const p=a[a.length-1];ctx.beginPath();ctx.arc(w/2+(p[0]-cx)*s,h/2-(p[1]-cy)*s,3,0,Math.PI*2);ctx.fill()}}
function drawMap(){const {ctx,w,h}=canvasContext('map');if(terrainMap.complete&&terrainMap.naturalWidth)ctx.drawImage(terrainMap,0,0,w,h);else{ctx.fillStyle='#18221d';ctx.fillRect(0,0,w,h)}if(!data)return;const size=data.terrain_size_m||120,xy=(x,y)=>[(x+size/2)/size*w,(size/2-y)/size*h];const route=data.route?.waypoints||[];if(route.length){ctx.strokeStyle='#e9ddba';ctx.lineWidth=3;ctx.beginPath();route.forEach((p,i)=>{const [x,y]=xy(p.x,p.y);i?ctx.lineTo(x,y):ctx.moveTo(x,y)});ctx.stroke()}for(const b of (data.route?.speed_breakers||[])){const [x,y]=xy(b.x,b.y);ctx.fillStyle='#42c3e6';ctx.beginPath();ctx.arc(x,y,5,0,Math.PI*2);ctx.fill();ctx.strokeStyle='#09202a';ctx.lineWidth=1;ctx.stroke()}for(const [key,color] of [['gazebo','#f0cf74'],['digital_twin','#79c7ed']]){const path=data.history?.[key]||[];if(path.length){ctx.strokeStyle=color;ctx.lineWidth=2;ctx.beginPath();path.forEach((p,i)=>{const [x,y]=xy(p[0],p[1]);i?ctx.lineTo(x,y):ctx.moveTo(x,y)});ctx.stroke()}}const p=data.odom?.gazebo;if(p){const [x,y]=xy(p.x,p.y),a=p.yaw_deg*Math.PI/180;ctx.fillStyle='#f0cf74';ctx.beginPath();ctx.arc(x,y,6,0,Math.PI*2);ctx.fill();ctx.strokeStyle='#17140a';ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(x,y);ctx.lineTo(x+17*Math.cos(a),y-17*Math.sin(a));ctx.stroke();$('mapStatus').textContent=`Vehicle ${fmt(p.x,1)} m, ${fmt(p.y,1)} m · yaw ${fmt(p.yaw_deg,0)}°`}const astate=data.autonomy||{};$('routeStatus').textContent=astate.active?`AUTONOMOUS · ${astate.route_progress||0}% route · ${astate.decision}`:'Autonomous route ready · press START VEHICLE'}
function drawScan(){const {ctx,w,h}=canvasContext('scan'),scan=data?.scan;ctx.fillStyle='#101613';ctx.fillRect(0,0,w,h);const cx=w/2,cy=h/2,radius=Math.min(w,h)*.42;ctx.strokeStyle='#35443a';ctx.lineWidth=1;for(const f of [.25,.5,.75,1]){ctx.beginPath();ctx.arc(cx,cy,radius*f,0,Math.PI*2);ctx.stroke()}ctx.strokeStyle='#26352c';for(let a=0;a<360;a+=45){const t=a*Math.PI/180;ctx.beginPath();ctx.moveTo(cx,cy);ctx.lineTo(cx+Math.sin(t)*radius,cy-Math.cos(t)*radius);ctx.stroke()}ctx.fillStyle='#a8b5ad';ctx.font='11px system-ui';ctx.fillText('0°',cx-8,cy-radius+13);if(!scan){$('scanStatus').innerHTML='<span>Waiting for /scan</span><span>0–18 m</span>';return}const max=scan.range_max||18;scan.ranges.forEach((d,i)=>{if(!Number.isFinite(d))return;const angle=scan.angle_min+i*scan.angle_increment,rr=Math.min(1,d/max)*radius;ctx.fillStyle=d<1.2?'#eb7770':'#a6d67b';ctx.fillRect(cx+Math.sin(angle)*rr-1,cy-Math.cos(angle)*rr-1,2.5,2.5)});const age=data.ages?.scan;$('scanStatus').innerHTML=age!==undefined&&age<.65?`<span>LiDAR live · ${fmt(age,2)} s old</span><span>${scan.ranges.filter(Number.isFinite).length} beams · ${fmt(max,0)} m</span>`:'<span>LiDAR scan stale</span><span>Autonomy will stop</span>'}
function updateRainWorld(d){if(d.world!=='rainy_road.sdf')return;$('worldbadge').textContent='ACTIVE · RAINY ROAD';$('worlddescription').textContent='Winding 58 m wet road with visible rain, reflective pavement, low-grip standing-water sections, and friction-matched collision meshes. The autonomy controller slows on wet road and standing water.';$('preview').style.display='block';$('speedBreakerStatus').textContent='Five wet-friction road zones · dry-to-water grip comparison'}
function updateForestWorld(d){if(d.world!=='wet_mountain_forest.sdf')return;$('worldbadge').textContent='ACTIVE · MUDDY MOUNTAIN FOREST';$('worlddescription').textContent=`120 m procedural 3D mountains with ${fmt(d.terrain_relief_m,1)} m relief, 360 collidable pines, a 58 m winding muddy trail, three collidable puddles, rain particles and fog. Trail collision friction changes by surface.`;$('preview').style.display='block';$('speedBreakerStatus').textContent='Surface friction zones · dry gravel 0.75 · wet gravel 0.40 · mud 0.25 · wet rock 0.20 · water 0.15'}
function update(d){data=d;const live=d.connected;$('dot').className='dot '+(live?'live':'');$('connection').textContent=live?'Gazebo / ROS live':'Waiting for simulation';const isMountain=d.world==='mountain_terrain.sdf'||d.world==='terrain_comparison.sdf';const isForest=d.world==='wet_mountain_forest.sdf';const isSmooth=d.world==='smooth_terrain.sdf';$('worldbadge').textContent=isMountain?'ACTIVE · TIRUMALA GHAT INSPIRED':isForest?'ACTIVE · MUDDY MOUNTAIN FOREST':isSmooth?'ACTIVE · SMOOTH CONTROL':'ACTIVE · FLAT / FRICTION WORLD';$('worlddescription').textContent=isMountain?`${fmt(d.terrain_size_m,0)} m procedural hilly terrain with ${fmt(d.terrain_relief_m,1)} m relief, winding ghat path, rocky slopes, valley and 5 raised speed breakers. Terrain color and collision use the same generated mesh.`:isForest?`${fmt(d.terrain_size_m,0)} m procedurally generated mountain forest with ${fmt(d.terrain_relief_m,1)} m relief, muddy trail and physical friction zones.`:isSmooth?'100 m level plane. Use this control run to compare wheel and odometry behavior without terrain slopes.':'Flat test world.';$('preview').style.display=(isMountain||isForest)?'block':'none';$('pitch').innerHTML=fmt(d.imu?.pitch_deg)+'<span class="unit"> °</span>';$('roll').innerHTML=fmt(d.imu?.roll_deg)+'<span class="unit"> °</span>';$('wheel').innerHTML=fmt(d.motion?.wheel_speed_mps,3)+'<span class="unit"> m/s</span>';$('ground').innerHTML=fmt(d.motion?.ground_speed_mps,3)+'<span class="unit"> m/s</span>';$('slip').innerHTML=fmt(d.motion?.speed_difference_pct,1)+'<span class="unit"> %</span>';$('cmdspeed').innerHTML=fmt(d.command?.linear,2)+'<span class="unit"> m/s</span>';$('leftwheel').innerHTML=fmt(d.motion?.left_wheel_radps,2)+'<span class="unit"> rad/s</span>';$('rightwheel').innerHTML=fmt(d.motion?.right_wheel_radps,2)+'<span class="unit"> rad/s</span>';
const a=d.autonomy||{},sc=d.speed_controller||{};$('autoBadge').textContent=a.active?'AUTONOMOUS MODE':'MANUAL MODE';$('autoBadge').className='autobadge '+(a.active?'active':'');$('decision').textContent=a.decision||'Manual control ready';$('frontRange').innerHTML=fmt(a.front_m,2)+'<span class="unit"> m</span>';$('leftRange').innerHTML=fmt(a.left_m,2)+'<span class="unit"> m</span>';$('rightRange').innerHTML=fmt(a.right_m,2)+'<span class="unit"> m</span>';$('targetSpeed').innerHTML=fmt(sc.target_mps,2)+'<span class="unit"> m/s</span>';$('measuredAutoSpeed').innerHTML=fmt(sc.measured_mps,2)+'<span class="unit"> m/s</span>';$('speedError').innerHTML=fmt(sc.error_mps,2)+'<span class="unit"> m/s</span>';$('autoSpeed').innerHTML=fmt(sc.command_mps,2)+'<span class="unit"> m/s</span>';if(document.activeElement!==$('autoLimit'))$('autoLimit').value=String(sc.limit_mps??0.18);$('autoLimitLabel').textContent=fmt(sc.limit_mps??0.18,2);$('postedLimit').textContent=`POSTED ROUTE LIMIT · ${fmt(d.speed_limit_kmh,0)} km/h`;const cameraAge=d.ages?.camera;$('cameraStatus').innerHTML=cameraAge!==undefined&&cameraAge<1?`<span>Camera live · ${fmt(cameraAge,2)} s old</span><span>${d.camera_encoding||'RGB'} · onboard</span>`:'<span>Waiting for live camera frames</span><span>Check Gazebo rendering</span>';
const t=d.twin||{};$('twinConfidence').innerHTML=fmt(t.confidence===null?null:t.confidence*100,1)+'<span class="unit"> %</span>';$('twinResidual').innerHTML=fmt(t.yaw_residual,3)+'<span class="unit"> rad/s</span>';$('calibConfidence').innerHTML=fmt(d.calibration?.confidence===null?null:d.calibration?.confidence*100,1)+'<span class="unit"> %</span>';$('twinTrack').innerHTML=fmt(t.track_m,3)+'<span class="unit"> m</span>';$('twinOffset').innerHTML=fmt(t.gazebo_offset_m,2)+'<span class="unit"> m</span>';$('twinStatus').textContent=d.ages?.digital_twin!==undefined&&d.ages.digital_twin<1?`Digital twin live · x ${fmt(d.odom?.digital_twin?.x,2)} m · y ${fmt(d.odom?.digital_twin?.y,2)} m`:'/odom/digital_twin · waiting';let decisionText='Waiting for calibration decision';try{const s=JSON.parse(d.calibration?.status||'{}');decisionText=`Slip suspected: ${s.slip_suspected?'YES':'no'} · sensor reliable: ${s.sensor_reliable?'yes':'no'} · calibration update allowed: ${s.calibration_update_allowed?'YES':'no'}`}catch(e){}$('decisionStatus').textContent=decisionText;$('calibrationStatus').textContent=d.calibration?.confidence===null?'Online calibration · waiting':`Online calibration confidence · ${fmt(d.calibration.confidence*100,1)}%`;
const labels={gazebo:'Gazebo',encoder:'Encoder',fused:'Fused',ekf:'EKF',digital_twin:'Digital twin'};let rows='';for(const k of Object.keys(colors)){const p=d.odom?.[k];if(p)rows+=`<tr><td style="color:${colors[k]}">${labels[k]}</td><td>${fmt(p.x)}</td><td>${fmt(p.y)}</td><td>${fmt(p.yaw_deg,1)}</td><td>${fmt(p.speed,3)}</td></tr>`}$('poses').innerHTML=rows||'<tr><td colspan="5">Waiting for odometry topics</td></tr>';$('simclock').textContent=d.sim_time===null?'Simulation clock: waiting':'Simulation clock: '+fmt(d.sim_time,2)+' s';updateRainWorld(d);updateForestWorld(d);$('updates').textContent=`LiDAR ${fmt(d.ages?.scan,1)} s · IMU ${fmt(d.ages?.imu,1)} s · odometry ${fmt(d.ages?.gazebo,1)} s`;draw();drawMap();drawScan()}
async function poll(){try{const r=await fetch('/state',{cache:'no-store'});if(r.ok)update(await r.json())}catch(e){$('dot').className='dot';$('connection').textContent='Dashboard disconnected'}}
async function cameraPoll(){try{const r=await fetch('/camera.jpg?t='+Date.now(),{cache:'no-store'});if(!r.ok)return;const blob=await r.blob();const url=URL.createObjectURL(blob);const old=$('camera').dataset.url;$('camera').dataset.url=url;$('camera').src=url;if(old)setTimeout(()=>URL.revokeObjectURL(old),1000)}catch(e){}}
poll();setInterval(poll,350);setInterval(cameraPoll,100);window.addEventListener('resize',()=>{if(data){draw();drawMap();drawScan()}});
</script></body></html>'''


class ExperimentDashboard(Node):
    """ROS subscriptions and a tiny same-machine HTTP dashboard server."""

    def __init__(self):
        super().__init__('experiment_dashboard')
        self.declare_parameter('world', 'mountain_terrain.sdf')
        self.declare_parameter('port', 8080)
        self.declare_parameter('wheel_radius', 0.05)
        self.declare_parameter('speed_limit_kmh', 100.0)
        self.world = str(self.get_parameter('world').value)
        self.port = int(self.get_parameter('port').value)
        self.wheel_radius = float(self.get_parameter('wheel_radius').value)
        self.speed_limit_kmh = max(1.0, min(100.0, float(self.get_parameter('speed_limit_kmh').value)))
        self.lock = threading.RLock()
        self.started = time.monotonic()
        self.last = {}
        self.odoms = {}
        self.history = {key: deque(maxlen=600) for key in
                        ('gazebo', 'encoder', 'fused', 'ekf', 'digital_twin')}
        self.imu = {'roll_deg': None, 'pitch_deg': None}
        self.wheels = {'left': None, 'right': None}
        self.camera_jpeg = None
        self.camera_encoding = None
        self.depth_ranges = {'front_m': None, 'left_m': None, 'right_m': None}
        self.lidar_ranges = {'front_m': None, 'left_m': None, 'right_m': None}
        self.scan = None
        self.twin = {'left_mps': None, 'right_mps': None, 'yaw_residual': None,
                     'confidence': None, 'track_m': None}
        self.twin_parameters = None
        self.autonomy_active = False
        self.autonomy_command = {'linear': 0.0, 'angular': 0.0}
        self.autonomy_decision = 'Manual control ready'
        self.autonomy_route_index = 0
        self.autonomy_speed_limit_mps = 0.18
        self.speed_controller_target = 0.0
        self.speed_controller_output = 0.0
        self.speed_controller_error = 0.0
        self.speed_controller_integral = 0.0
        self.speed_controller_time = None
        self.twin_divergence_m = None
        self.calibration_flags = {}
        self.ground_speed = None
        self.command = {'linear': 0.0, 'angular': 0.0}
        self.sim_time = None
        self.command_received_at = 0.0
        self.command_lease = 0.0
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)

        self.create_subscription(Clock, '/clock', self.on_clock, 10)
        self.create_subscription(Imu, '/imu/data', self.on_imu, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_subscription(Image, '/camera/image', self.on_camera, 2)
        self.create_subscription(Image, '/camera/depth_image', self.on_depth, 2)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 3)
        self.create_subscription(Twist, '/cmd_vel', self.on_command, 10)
        for key, topic in (
                ('gazebo', '/model/research_rover/odometry'),
                ('encoder', '/odom/encoder'), ('fused', '/odom/fused'),
                ('ekf', '/odom/ekf'), ('digital_twin', '/odom/digital_twin')):
            self.create_subscription(Odometry, topic,
                                     lambda msg, name=key: self.on_odom(name, msg), 10)
        self.create_subscription(Float64, '/calibration/confidence', self.on_confidence, 10)
        self.create_subscription(String, '/calibration/status', self.on_calibration_status, 10)
        self.create_subscription(Float64MultiArray, '/twin/prediction_residual', self.on_twin, 10)
        self.create_subscription(Float64MultiArray, '/calibration/parameters', self.on_twin_parameters, 10)
        self.confidence = None
        self.calibration_status = None
        self.drive_timer = self.create_timer(0.05, self.publish_dashboard_command)

        terrain_dir = Path(get_package_share_directory('research_robot')) / 'worlds' / 'terrain'
        preview_name = (
            'rainy_road_preview.png' if self.world == 'rainy_road.sdf'
            else 'mountain_forest_preview.png' if self.world == 'wet_mountain_forest.sdf'
            else 'mountain_preview.png'
        )
        self.preview_path = terrain_dir / preview_name
        route_name = (
            'rainy_road_route.json' if self.world == 'rainy_road.sdf'
            else 'mountain_forest_route.json' if self.world == 'wet_mountain_forest.sdf'
            else 'mountain_route.json'
        )
        try:
            self.route = json.loads((terrain_dir / route_name).read_text())
        except (OSError, json.JSONDecodeError):
            self.route = {'world_size_m': 120.0, 'route_end_x_m': 58.0,
                          'waypoints': [], 'speed_breakers': []}
        try:
            stats_name = ('mountain_forest_stats.json'
                          if self.world == 'wet_mountain_forest.sdf'
                          else 'mountain_stats.json')
            terrain_stats = json.loads((terrain_dir / stats_name).read_text())
        except (OSError, json.JSONDecodeError):
            terrain_stats = {'height_max_m': 0.0, 'terrain_relief_m': 0.0, 'world_size_m': 120.0}
        self.terrain_max_m = float(terrain_stats.get(
            'height_max_m', terrain_stats.get('terrain_max_elevation_m', 0.0)
        ))
        self.terrain_relief_m = float(terrain_stats.get('terrain_relief_m', 0.0))
        self.terrain_size_m = float(terrain_stats.get('world_size_m', 120.0))
        try:
            self.server = ThreadingHTTPServer(('127.0.0.1', self.port), self.make_handler())
        except OSError as exc:
            raise RuntimeError(f'Cannot start dashboard on 127.0.0.1:{self.port}: {exc}') from exc
        self.server.daemon_threads = True
        self.server_thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.server_thread.start()
        self.get_logger().info(f'Rover Terrain Lab dashboard: http://127.0.0.1:{self.port} (world={self.world})')

    def touch(self, name):
        with self.lock:
            self.last[name] = time.monotonic()

    def on_clock(self, msg):
        with self.lock:
            self.sim_time = msg.clock.sec + msg.clock.nanosec * 1e-9
            self.last['clock'] = time.monotonic()

    def on_imu(self, msg):
        q = msg.orientation
        sinr = 2.0 * (q.w * q.x + q.y * q.z)
        cosr = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
        roll = math.atan2(sinr, cosr)
        sinp = max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x)))
        pitch = math.asin(sinp)
        with self.lock:
            self.imu = {'roll_deg': math.degrees(roll), 'pitch_deg': math.degrees(pitch)}
            self.last['imu'] = time.monotonic()

    def on_camera(self, msg):
        try:
            channels = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1}
            channel_count = channels.get(msg.encoding.lower())
            if channel_count is None or msg.height <= 0 or msg.width <= 0:
                return
            rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
            pixels = rows[:, :msg.width * channel_count].reshape(
                msg.height, msg.width, channel_count)
            encoding = msg.encoding.lower()
            if encoding == 'rgb8':
                frame = cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)
            elif encoding == 'rgba8':
                frame = cv2.cvtColor(pixels, cv2.COLOR_RGBA2BGR)
            elif encoding == 'bgra8':
                frame = cv2.cvtColor(pixels, cv2.COLOR_BGRA2BGR)
            else:
                frame = pixels
            ok, encoded = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 78])
            if not ok:
                return
        except (ValueError, cv2.error):
            return
        with self.lock:
            self.camera_jpeg = encoded.tobytes()
            self.camera_encoding = msg.encoding
            self.last['camera'] = time.monotonic()

    @staticmethod
    def depth_meters(msg):
        encoding = msg.encoding.lower()
        if encoding in ('32fc1', '32sc1'):
            dtype = np.dtype('>f4' if msg.is_bigendian else '<f4')
            scale = 1.0
        elif encoding in ('16uc1', 'mono16'):
            dtype = np.dtype('>u2' if msg.is_bigendian else '<u2')
            scale = 0.001
        else:
            return None
        row_values = msg.step // dtype.itemsize
        if msg.width <= 0 or msg.height <= 0 or row_values < msg.width:
            return None
        image = np.frombuffer(msg.data, dtype=dtype).reshape(msg.height, row_values)
        return image[:, :msg.width].astype(np.float32) * scale

    @staticmethod
    def sector_distance(depth, x0, x1):
        height, width = depth.shape
        # Stay around the horizon and exclude most of the nearby ground pixels.
        y0, y1 = int(height * 0.42), int(height * 0.60)
        xa, xb = int(width * x0), max(int(width * x1), int(width * x0) + 1)
        region = depth[y0:y1, xa:xb]
        valid = region[np.isfinite(region) & (region > 0.12) & (region < 12.0)]
        if valid.size < 12:
            return None
        return float(np.percentile(valid, 20))

    def on_depth(self, msg):
        try:
            depth = self.depth_meters(msg)
            if depth is None:
                return
            depth = depth[::3, ::3]
            ranges = {
                'left_m': self.sector_distance(depth, 0.05, 0.37),
                'front_m': self.sector_distance(depth, 0.39, 0.61),
                'right_m': self.sector_distance(depth, 0.63, 0.95),
            }
        except (ValueError, TypeError):
            return
        with self.lock:
            self.depth_ranges = ranges
            self.last['depth'] = time.monotonic()

    @staticmethod
    def wrap_angle(angle):
        return (angle + math.pi) % (2.0 * math.pi) - math.pi

    @staticmethod
    def lidar_sector(ranges, angles, low, high, max_range):
        sector = ranges[(angles >= low) & (angles <= high)]
        obstacle = sector[np.isfinite(sector) & (sector > 0.12) &
                          (sector < max_range - 0.12)]
        return float(np.min(obstacle)) if obstacle.size else float(max_range)

    def on_scan(self, msg):
        values = np.asarray(msg.ranges, dtype=np.float32)
        if values.size == 0:
            return
        angles = msg.angle_min + np.arange(values.size, dtype=np.float32) * msg.angle_increment
        max_range = float(msg.range_max) if msg.range_max > 0 else 18.0
        ranges = {
            'front_m': self.lidar_sector(values, angles, -0.34, 0.34, max_range),
            'left_m': self.lidar_sector(values, angles, 0.45, 1.40, max_range),
            'right_m': self.lidar_sector(values, angles, -1.40, -0.45, max_range),
        }
        scan_data = {
            'ranges': [round(float(v), 2) if np.isfinite(v) and
                       msg.range_min <= v <= max_range else None for v in values],
            'angle_min': float(msg.angle_min),
            'angle_increment': float(msg.angle_increment),
            'range_max': max_range,
        }
        with self.lock:
            self.scan = scan_data
            self.lidar_ranges = ranges
            self.last['scan'] = time.monotonic()
            if self.autonomy_active:
                self.update_autonomy_locked()

    def stop_autonomy_locked(self, decision):
        self.autonomy_command = {'linear': 0.0, 'angular': 0.0}
        self.autonomy_decision = decision
        self.speed_controller_target = 0.0
        self.speed_controller_output = 0.0
        self.speed_controller_error = 0.0
        self.speed_controller_integral = 0.0
        self.speed_controller_time = time.monotonic()

    def update_autonomy_locked(self):
        now = time.monotonic()
        if now - self.last.get('gazebo', 0.0) > 0.75:
            self.stop_autonomy_locked('Gazebo pose stale — safe stop')
            return
        pose = self.odoms.get('gazebo')
        if pose is None:
            self.stop_autonomy_locked('Waiting for vehicle odometry')
            return
        if ((self.imu['pitch_deg'] is not None and abs(self.imu['pitch_deg']) > 28.0) or
                (self.imu['roll_deg'] is not None and abs(self.imu['roll_deg']) > 30.0)):
            self.stop_autonomy_locked('Rover tilt limit reached — safe stop')
            return

        waypoints = self.route.get('waypoints', [])
        if len(waypoints) < 2:
            self.stop_autonomy_locked('No route map loaded — safe stop')
            return
        x, y = pose['x'], pose['y']
        yaw = math.radians(pose['yaw_deg'])
        first = min(self.autonomy_route_index, len(waypoints) - 1)
        candidates = waypoints[first:]
        nearest = first + min(range(len(candidates)), key=lambda i:
                              (candidates[i]['x'] - x) ** 2 + (candidates[i]['y'] - y) ** 2)
        self.autonomy_route_index = max(first, nearest)
        goal = waypoints[-1]
        if math.hypot(goal['x'] - x, goal['y'] - y) < 1.0:
            self.stop_autonomy_locked('Ghat route complete — vehicle stopped')
            return
        target = waypoints[min(nearest + 4, len(waypoints) - 1)]
        dx, dy = target['x'] - x, target['y'] - y
        lookahead = max(math.hypot(dx, dy), 0.65)
        heading_error = self.wrap_angle(math.atan2(dy, dx) - yaw)
        linear = self.autonomy_speed_limit_mps
        angular = max(-0.62, min(0.62, 2.0 * linear * math.sin(heading_error) / lookahead))
        decision = 'Following mapped ghat waypoints'
        if abs(heading_error) > 0.48:
            linear = 0.0
            angular = max(-0.50, min(0.50, 1.1 * heading_error))
            decision = 'Aligning with mapped path before moving'

        front = self.lidar_ranges['front_m']
        left = self.lidar_ranges['left_m']
        right = self.lidar_ranges['right_m']
        sectors = (front, left, right)
        common_ground_return = (min(sectors) > 0.30 and max(sectors) < 1.20 and
                                max(sectors) - min(sectors) < 0.35)
        obstacle_turn = False
        if not common_ground_return:
            if front < 0.60:
                if max(left, right) < 0.85:
                    linear, angular = 0.0, 0.0
                    decision = 'Lidar path blocked on both sides — stopped'
                else:
                    linear = 0.0
                    angular = 0.42 if left >= right else -0.42
                    obstacle_turn = True
                    decision = 'Close lidar obstacle — turning toward clearer side'
            elif front < 1.35:
                linear = 0.07
                decision = 'Lidar obstacle ahead — slowing and steering around'

        breakers = self.route.get('speed_breakers', [])
        upcoming = min((math.hypot(b['x'] - x, b['y'] - y) for b in breakers), default=999.0)
        if front >= 1.35 and upcoming < 3.4:
            linear = min(linear, 0.075 if upcoming < 1.5 else 0.10)
            decision = f'Speed breaker ahead · {upcoming:.1f} m · slowing down'
        route_x = waypoints[nearest]['x']
        if 31.0 <= route_x <= 47.0 and linear > 0.0:
            linear = min(linear, 0.09)
            decision = 'Rough scree traverse — speed controller reduced target'
        if self.world == 'rainy_road.sdf' and linear > 0.0:
            wet_speed_cap = 0.07 if 24.0 <= route_x <= 34.0 else 0.12
            if linear > wet_speed_cap:
                linear = wet_speed_cap
                decision = ('Standing water — reduced speed for low wet-road grip'
                            if wet_speed_cap < 0.10 else
                            'Wet pavement — reduced speed for rain')
        if self.world == 'wet_mountain_forest.sdf' and linear > 0.0:
            surface = waypoints[nearest].get('surface', 'wet_gravel')
            surface_speed = {
                'dry_gravel': 0.14,
                'wet_gravel': 0.10,
                'mud': 0.075,
                'wet_rock': 0.065,
                'puddle': 0.045,
            }.get(surface, 0.075)
            if linear > surface_speed:
                linear = surface_speed
                decision = f'{surface.replace("_", " ").title()} · low-grip route speed cap'
        pitch = abs(self.imu['pitch_deg'] or 0.0)
        if pitch > 20.0 and linear > 0.0:
            linear = min(linear, 0.075)
            decision = 'Steep grade detected by IMU — reduced speed'
        elif pitch > 13.0 and linear > 0.10:
            linear = 0.10
            decision = 'Uphill or cross-slope detected — reduced speed'

        twin_pose = self.odoms.get('digital_twin')
        twin_age = now - self.last.get('digital_twin', 0.0)
        self.twin_divergence_m = (math.hypot(twin_pose['x'] - x, twin_pose['y'] - y)
                                  if twin_pose is not None and twin_age <= 0.75 else None)
        twin_confidence = self.twin.get('confidence')
        slip_flag = self.calibration_flags.get('slip_suspected', False)
        twin_slip = slip_flag or (twin_confidence is not None and twin_confidence < 0.35)
        if twin_slip and linear > 0.0:
            linear = min(linear, 0.07)
            decision = 'Digital twin slip risk — reduced speed target'
        elif self.twin_divergence_m is not None and self.twin_divergence_m > 0.75 and linear > 0.0:
            linear = min(linear, 0.07)
            decision = 'Digital twin trajectory diverged — slowing for slip check'

        if not obstacle_turn and abs(heading_error) <= 0.48:
            angular *= linear / max(self.autonomy_speed_limit_mps, 0.01)
        speed_command = self.closed_loop_speed(linear, now)
        self.autonomy_command = {'linear': speed_command, 'angular': angular}
        self.autonomy_decision = decision

    def on_twin(self, msg):
        if len(msg.data) < 7:
            return
        with self.lock:
            self.twin.update({'left_mps': float(msg.data[0]),
                              'right_mps': float(msg.data[1]),
                              'yaw_residual': float(msg.data[4]),
                              'confidence': float(msg.data[5])})
            self.last['twin'] = time.monotonic()

    def on_twin_parameters(self, msg):
        if len(msg.data) < 4:
            return
        with self.lock:
            self.twin_parameters = {'left_radius_m': float(msg.data[0]),
                                    'right_radius_m': float(msg.data[1]),
                                    'track_m': float(msg.data[2]),
                                    'confidence': float(msg.data[3])}
            self.twin['track_m'] = float(msg.data[2])
            self.last['twin_parameters'] = time.monotonic()

    def on_joints(self, msg):
        indices = {name: i for i, name in enumerate(msg.name)}
        values = {}
        for side in ('left', 'right'):
            index = indices.get(f'{side}_wheel_joint')
            values[side] = msg.velocity[index] if index is not None and index < len(msg.velocity) else None
        with self.lock:
            self.wheels = values
            self.last['joints'] = time.monotonic()

    def on_command(self, msg):
        with self.lock:
            self.command = {'linear': float(msg.linear.x), 'angular': float(msg.angular.z)}
            self.last['command'] = time.monotonic()

    def on_odom(self, key, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        item = {'x': float(p.x), 'y': float(p.y), 'yaw_deg': math.degrees(yaw),
                'speed': float(msg.twist.twist.linear.x)}
        with self.lock:
            self.odoms[key] = item
            self.history[key].append((item['x'], item['y']))
            now = time.monotonic()
            self.last[key] = now
            if key == 'gazebo':
                self.ground_speed = item['speed']
            if key in ('gazebo', 'digital_twin'):
                gazebo = self.odoms.get('gazebo')
                twin = self.odoms.get('digital_twin')
                if (gazebo is not None and twin is not None and
                        now - self.last.get('gazebo', 0.0) <= 0.75 and
                        now - self.last.get('digital_twin', 0.0) <= 0.75):
                    self.twin_divergence_m = math.hypot(
                        twin['x'] - gazebo['x'], twin['y'] - gazebo['y'])
                else:
                    self.twin_divergence_m = None

    def on_confidence(self, msg):
        with self.lock:
            self.confidence = float(msg.data)

    def on_calibration_status(self, msg):
        with self.lock:
            self.calibration_status = msg.data
            try:
                status = json.loads(msg.data)
                self.calibration_flags = {
                    key: bool(status.get(key, False)) for key in
                    ('slip_suspected', 'persistent_model_mismatch_suspected',
                     'calibration_update_allowed')}
            except json.JSONDecodeError:
                self.calibration_flags = {}

    def submit_command(self, linear, angular):
        linear = max(-0.35, min(0.35, float(linear)))
        angular = max(-0.65, min(0.65, float(angular)))
        now = time.monotonic()
        with self.lock:
            self.autonomy_active = False
            self.autonomy_command = {'linear': 0.0, 'angular': 0.0}
            self.autonomy_decision = 'Manual drive command received'
            self.command = {'linear': linear, 'angular': angular}
            self.command_received_at = now
            self.command_lease = now + 0.55

    def set_autonomy(self, enabled):
        now = time.monotonic()
        with self.lock:
            self.autonomy_active = bool(enabled)
            self.autonomy_command = {'linear': 0.0, 'angular': 0.0}
            self.speed_controller_target = 0.0
            self.speed_controller_output = 0.0
            self.speed_controller_error = 0.0
            self.speed_controller_integral = 0.0
            self.speed_controller_time = None
            if enabled:
                self.autonomy_route_index = 0
                self.autonomy_decision = 'Autonomy started — waiting for lidar and odometry'
                self.command_received_at = 0.0
            else:
                self.autonomy_decision = 'Stopped by user'
                self.command = {'linear': 0.0, 'angular': 0.0}
                self.command_received_at = now
                self.command_lease = now + 0.55

    def set_autonomy_speed(self, speed_mps):
        with self.lock:
            self.autonomy_speed_limit_mps = max(0.05, min(0.35, float(speed_mps)))

    def closed_loop_speed(self, target_mps, now):
        """PI speed control with acceleration limiting for rough-ground driving."""
        target = max(0.0, min(self.autonomy_speed_limit_mps, target_mps))
        measured = max(0.0, float(self.ground_speed or 0.0))
        dt = 0.08 if self.speed_controller_time is None else max(
            0.02, min(0.20, now - self.speed_controller_time))
        self.speed_controller_time = now
        self.speed_controller_target = target
        self.speed_controller_error = target - measured
        if target <= 0.001:
            self.speed_controller_integral = 0.0
            self.speed_controller_output = 0.0
            return 0.0
        self.speed_controller_integral = max(-0.25, min(
            0.25, self.speed_controller_integral + self.speed_controller_error * dt))
        raw = (target + 0.65 * self.speed_controller_error +
               0.20 * self.speed_controller_integral)
        raw = max(0.0, min(0.35, raw))
        max_step = 0.45 * dt
        output = max(self.speed_controller_output - max_step,
                     min(self.speed_controller_output + max_step, raw))
        self.speed_controller_output = max(0.0, min(self.autonomy_speed_limit_mps, output))
        return self.speed_controller_output

    def publish_dashboard_command(self):
        now = time.monotonic()
        with self.lock:
            autonomy_active = self.autonomy_active
            last_scan = self.last.get('scan', 0.0)
            last_gazebo = self.last.get('gazebo', 0.0)
            autonomy_command = dict(self.autonomy_command)
            lease = self.command_lease
            received = self.command_received_at
            command = dict(self.command)
        if autonomy_active:
            if now - last_scan > 0.65:
                autonomy_command = {'linear': 0.0, 'angular': 0.0}
                with self.lock:
                    self.stop_autonomy_locked('LiDAR scan stale — safe stop')
            elif now - last_gazebo > 0.75:
                autonomy_command = {'linear': 0.0, 'angular': 0.0}
                with self.lock:
                    self.stop_autonomy_locked('Vehicle odometry stale — safe stop')
            msg = Twist()
            msg.linear.x = autonomy_command['linear']
            msg.angular.z = autonomy_command['angular']
            self.publisher.publish(msg)
            return
        if received <= 0:
            return
        if now <= lease:
            msg = Twist()
            msg.linear.x = command['linear']
            msg.angular.z = command['angular']
            self.publisher.publish(msg)
        elif now <= lease + 0.25:
            self.publisher.publish(Twist())

    def snapshot(self):
        now = time.monotonic()
        with self.lock:
            ages = {key: max(0.0, now - stamp) for key, stamp in self.last.items()}
            odoms = {key: dict(value) for key, value in self.odoms.items()}
            history = {key: list(value) for key, value in self.history.items()}
            wheels = dict(self.wheels)
            imu = dict(self.imu)
            ground_speed = self.ground_speed
            sim_time = self.sim_time
            command = dict(self.command)
            camera_encoding = self.camera_encoding
            autonomy = {
                'active': self.autonomy_active,
                'decision': self.autonomy_decision,
                'linear': self.autonomy_command['linear'] if self.autonomy_active else 0.0,
                'target_speed_mps': self.speed_controller_target,
                'speed_error_mps': self.speed_controller_error,
                'speed_limit_mps': self.autonomy_speed_limit_mps,
                **self.lidar_ranges,
            }
            confidence = self.confidence
            calibration_status = self.calibration_status
            lidar_ranges = dict(self.lidar_ranges)
            scan = dict(self.scan) if self.scan is not None else None
            twin = dict(self.twin)
            twin_parameters = dict(self.twin_parameters or {})
            twin_divergence_m = self.twin_divergence_m
            calibration_flags = dict(self.calibration_flags)
            route = self.route
            route_index = self.autonomy_route_index
            speed_limit_kmh = self.speed_limit_kmh
        left = wheels['left']
        right = wheels['right']
        wheel_speed = (None if left is None or right is None else
                       self.wheel_radius * (left + right) / 2.0)
        slip_pct = (None if wheel_speed is None or ground_speed is None else
                    100.0 * abs(wheel_speed - ground_speed) / max(abs(wheel_speed), 0.05))
        return {
            'world': Path(self.world).name,
            'speed_limit_kmh': speed_limit_kmh,
            'terrain_max_m': self.terrain_max_m,
            'terrain_relief_m': self.terrain_relief_m,
            'terrain_size_m': self.terrain_size_m,
            'connected': any(ages.get(name, 1e9) < 2.0 for name in ('clock', 'gazebo', 'joints')),
            'ages': {key: round(value, 3) for key, value in ages.items()},
            'odom': odoms,
            'history': history,
            'imu': imu,
            'motion': {'left_wheel_radps': left, 'right_wheel_radps': right,
                       'wheel_speed_mps': wheel_speed, 'ground_speed_mps': ground_speed,
                       'speed_difference_pct': slip_pct},
            'command': command,
            'speed_controller': {
                'target_mps': autonomy['target_speed_mps'],
                'measured_mps': ground_speed,
                'command_mps': autonomy['linear'],
                'error_mps': autonomy['speed_error_mps'],
                'limit_mps': autonomy['speed_limit_mps'],
            },
            'autonomy': {**autonomy, 'route_progress': round(
                100.0 * route_index / max(1, len(route.get('waypoints', [])) - 1))},
            'lidar': lidar_ranges,
            'scan': scan,
            'route': route,
            'twin': {**twin, **twin_parameters, 'gazebo_offset_m': twin_divergence_m},
            'camera_encoding': camera_encoding,
            'sim_time': sim_time,
            'calibration': {'confidence': confidence, 'status': calibration_status,
                            'flags': calibration_flags},
        }

    def make_handler(self):
        node = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, fmt, *args):
                return

            def send_bytes(self, status, content_type, body):
                self.send_response(status)
                self.send_header('Content-Type', content_type)
                self.send_header('Content-Length', str(len(body)))
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                path = urlparse(self.path).path
                if path == '/':
                    self.send_bytes(200, 'text/html; charset=utf-8', PAGE.encode('utf-8'))
                elif path == '/state':
                    body = json.dumps(node.snapshot(), allow_nan=False).encode('utf-8')
                    self.send_bytes(200, 'application/json', body)
                elif path == '/camera.jpg':
                    with node.lock:
                        frame = node.camera_jpeg
                    if frame is None:
                        self.send_bytes(503, 'text/plain; charset=utf-8', b'Camera has not published a frame yet')
                    else:
                        self.send_bytes(200, 'image/jpeg', frame)
                elif path == '/terrain-preview.png' and node.preview_path.is_file():
                    self.send_bytes(200, 'image/png', node.preview_path.read_bytes())
                else:
                    self.send_bytes(404, 'text/plain; charset=utf-8', b'Not found')

            def do_POST(self):
                path = urlparse(self.path).path
                if path not in ('/command', '/autonomy', '/auto-speed'):
                    self.send_bytes(404, 'text/plain; charset=utf-8', b'Not found')
                    return
                try:
                    length = min(4096, int(self.headers.get('Content-Length', '0')))
                    payload = json.loads(self.rfile.read(length) or b'{}')
                    if path == '/autonomy':
                        if not isinstance(payload.get('enabled'), bool):
                            raise ValueError('enabled must be a boolean')
                        node.set_autonomy(payload['enabled'])
                    elif path == '/auto-speed':
                        speed = float(payload.get('mps', 0.18))
                        if not math.isfinite(speed) or not 0.05 <= speed <= 0.35:
                            raise ValueError('autonomous speed must be between 0.05 and 0.35 m/s')
                        node.set_autonomy_speed(speed)
                    else:
                        linear = float(payload.get('linear', 0.0))
                        angular = float(payload.get('angular', 0.0))
                        if not math.isfinite(linear) or not math.isfinite(angular):
                            raise ValueError('command values must be finite')
                        node.submit_command(linear, angular)
                    self.send_bytes(200, 'application/json', b'{"ok":true}')
                except (ValueError, TypeError, json.JSONDecodeError):
                    self.send_bytes(400, 'application/json', b'{"ok":false}')

        return Handler

    def destroy_node(self):
        self.publisher.publish(Twist())
        self.server.shutdown()
        self.server.server_close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ExperimentDashboard()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except (RuntimeError, OSError) as exc:
        if node:
            node.get_logger().error(str(exc))
        else:
            print(f'Dashboard could not start: {exc}')
    finally:
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
