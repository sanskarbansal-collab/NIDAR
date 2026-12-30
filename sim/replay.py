"""Writes a self-contained HTML replay of one simulated flight."""
import json
from pathlib import Path

PAGE = """<!DOCTYPE html><html lang="en"><meta charset="utf-8"><title>Maze replay</title>
<meta name="viewport" content="width=device-width,initial-scale=1">
<style>body{font:15px system-ui;margin:20px auto;max-width:760px;padding:0 12px;color:#1c2733;background:#f6f8fa}
canvas{width:100%;background:#fff;border:1px solid #cfd8e0}input[type=range]{flex:1}
.bar{display:flex;gap:12px;align-items:center;margin:10px 0}button{font:inherit;padding:4px 14px}
h1{font-size:19px;margin:0 0 4px}p{margin:4px 0}</style>
<h1 id="h"></h1><p id="r"></p><canvas id="c" width="1440" height="1560"></canvas>
<div class="bar"><button id="b">Play</button><input id="s" type="range" min="0" value="0" aria-label="Time">
<span id="t"></span></div><p><label><input type="checkbox" id="g" checked> Show the true maze (grey) and real survivors (rings)</label></p>
<p>Black: wall found. Green: opening confirmed. Red dot: survivor tag. Blue: drone, its path and camera view.</p>
<script>const D=__DATA__;
const $=i=>document.getElementById(i),c=$('c'),x=c.getContext('2d'),W=D.w,H=D.h,M=50,S=(c.width-2*M)/W;
c.height=S*(H+1)+2*M;const X=a=>M+a*S,Y=a=>M+(H-a)*S;
$('h').textContent='Maze replay: '+D.name;const R=D.result;
$('r').textContent=`Cells mapped correctly ${R.cells_right}/${R.cells} · survivors ${R.found}/${R.survivors} · wrong tags ${R.false_tags} · wall contacts ${R.contacts} · ${(R.time/60).toFixed(1)} min · ${R.landed?'landed on pad':'did not return'}`;
const T=D.log.track;$('s').max=T.length-1;
function seg(e,k,w){const[a,i,j]=e;x.strokeStyle=k;x.lineWidth=w;x.beginPath();x.moveTo(X(i),Y(j));a=='v'?x.lineTo(X(i),Y(j+1)):x.lineTo(X(i+1),Y(j));x.stroke()}
function draw(){const n=+$('s').value,[t,px,py,yaw]=T[n];x.clearRect(0,0,c.width,c.height);
if($('g').checked){for(const e of D.walls)seg(e,'#c9d1d8',8);
for(const s of D.survivors){x.strokeStyle='#d64545';x.lineWidth=3;x.beginPath();x.arc(X(s[0]),Y(s[1]),17,0,7);x.stroke()}}
x.fillStyle='#d9efd2';x.fillRect(X(.2),Y(-.2),S*.6,S*.6);
const st=new Map;for(const e of D.log.edges){if(e[0]>t)break;st.set(e.slice(1,4).join(),e)}
for(const e of st.values())seg(e.slice(1,4),e[4]=='wall'?'#17212b':'#a8d8a0',e[4]=='wall'?7:3);
x.strokeStyle='#8db8e8';x.lineWidth=3;x.beginPath();for(let i=0;i<=n;i++)x.lineTo(X(T[i][1]),Y(T[i][2]));x.stroke();
x.fillStyle='rgba(40,110,200,.15)';x.beginPath();x.moveTo(X(px),Y(py));x.arc(X(px),Y(py),4*S,-yaw-.7,-yaw+.7);x.fill();
x.fillStyle='#2468b8';x.beginPath();x.arc(X(px),Y(py),.28*S,0,7);x.fill();
x.strokeStyle='#fff';x.lineWidth=4;x.beginPath();x.moveTo(X(px),Y(py));x.lineTo(X(px+.25*Math.cos(yaw)),Y(py+.25*Math.sin(yaw)));x.stroke();
let g=[];for(const e of D.log.tags){if(e[0]>t)break;g=e[1]}
for(const s of g){x.fillStyle='#c62828';x.beginPath();x.arc(X(s[0]),Y(s[1]),10,0,7);x.fill()}
$('t').textContent=`${Math.floor(t/60)}:${String(Math.floor(t%60)).padStart(2,'0')}`}
let play=null;$('s').oninput=draw;$('g').onchange=draw;
$('b').onclick=()=>{if(play){clearInterval(play);play=null;$('b').textContent='Play';return}
if(+$('s').value>=T.length-1)$('s').value=0;$('b').textContent='Pause';
play=setInterval(()=>{if(+$('s').value>=T.length-1)return $('b').onclick();$('s').value=+$('s').value+1;draw()},40)};
$('s').value=T.length-1;draw()</script></html>"""


def write_replay(path, maze, log, result, name):
    data = dict(w=maze.width, h=maze.height, walls=sorted(maze.walls), name=name, log=log,
                survivors=[[s.x, s.y] for s in maze.survivors], result=result)
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(PAGE.replace("__DATA__", json.dumps(data).replace("</", "<\\/")), encoding="utf-8")
