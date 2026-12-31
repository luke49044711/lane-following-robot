"""GUI 화면"""
PAGE = r"""<!DOCTYPE html><html lang="ko"><head><meta charset="utf-8"><title>자율주행 어시스턴트</title>
<meta name="viewport" content="width=device-width,initial-scale=1"><style>
:root{color-scheme:dark;--bg:#14181f;--card:#1f2530;--in:#161b23;--line:#343c4a;--ink:#eef1f6;--sub:#a3adbd;--blue:#2563eb;--red:#dc2f35;--green:#5fd39a}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--ink);font:15px/1.5 "Noto Sans KR","Noto Sans CJK KR","Malgun Gothic",sans-serif}
main{max-width:1360px;margin:auto;padding:12px;display:grid;grid-template-columns:1fr 1fr;gap:12px}
section{background:var(--card);border:1px solid var(--line);border-radius:12px;min-width:0}
.pad{padding:12px}.col{display:flex;flex-direction:column;gap:12px;min-width:0}h2{font-size:16px;margin:0}small{color:var(--sub);font-size:13px}
#bar{grid-column:1/3;display:flex;flex-wrap:wrap;gap:4px 18px;align-items:center;padding:10px 14px}#state{font-weight:700;font-size:18px}#info{color:var(--sub)}
#cam,#map{width:100%;display:block;border-radius:8px;margin-top:8px;aspect-ratio:4/3;background:#000}#cam{cursor:crosshair}#map{background:#10141a;aspect-ratio:16/10}
button{font:inherit;color:var(--ink);background:#2a3241;border:1px solid #465064;border-radius:9px;padding:8px 14px;cursor:pointer}button:hover{border-color:#8492ab}
button:focus-visible,input:focus-visible,summary:focus-visible{outline:2px solid #7aa7ff;outline-offset:2px}
#chat{display:flex;flex-direction:column;flex:1;min-height:480px}.head{display:flex;justify-content:space-between;align-items:center;padding:12px 14px;border-bottom:1px solid var(--line)}
#on{font-size:13px;padding:2px 10px;border-radius:6px;background:#1d3a2d;color:var(--green)}#on.off{background:#4a2023;color:#ff9da0}
#log{flex:1 1 0;min-height:240px;overflow:auto;padding:14px;display:flex;flex-direction:column;gap:12px}
.m{max-width:85%;align-self:flex-start}.m p{margin:0;padding:9px 13px;border-radius:10px;background:#2b3342;border:1px solid var(--line);overflow-wrap:anywhere}
.m small{display:block;margin-top:3px}.m.me{align-self:flex-end;text-align:right}.m.me p{background:var(--blue);border-color:var(--blue);text-align:left}
#quick{display:flex;flex-wrap:wrap;gap:8px;align-items:center;padding:10px 14px;border-top:1px solid var(--line)}#quick button{border-radius:20px;padding:5px 13px}
.b{background:#1e3f86!important;border-color:#4d7de0!important}.r{background:#6d2327!important;border-color:#cf5358!important}
form{display:flex;gap:8px;padding:0 14px 14px}#cmd{flex:1;min-width:0;font:inherit;color:var(--ink);background:var(--in);border:1px solid #465064;border-radius:9px;padding:10px 12px}#cmd::placeholder{color:#8f9aac}
#send{background:var(--blue);border-color:var(--blue);font-weight:700}#mic.on{background:var(--red)}
#drive{display:grid;grid-template-columns:1fr 1fr;gap:12px;margin-top:10px}#drive button{padding:16px 8px;color:#fff;font-size:18px;font-weight:700;border-radius:12px}#drive span{display:block;font-size:13px;font-weight:400}
#go{background:var(--blue);border-color:#5f8df5}#stop{background:var(--red);border-color:#ff8a8d}
details{grid-column:1/3;background:var(--card);border:1px solid var(--line);border-radius:12px;padding:12px 14px}summary{cursor:pointer;font-weight:700}
#set{display:grid;grid-template-columns:repeat(auto-fill,minmax(210px,1fr));gap:8px 20px;margin-top:12px}#set label{display:flex;justify-content:space-between;align-items:center;gap:6px}
.row input{width:110px;font:inherit;color:var(--ink);background:var(--in);border:1px solid #465064;border-radius:6px;padding:4px 6px}#set input{width:82px;font:inherit;color:var(--ink);background:var(--in);border:1px solid #465064;border-radius:6px;padding:4px 6px}.row{display:flex;flex-wrap:wrap;gap:8px;margin-top:12px}
@media(max-width:850px){main{grid-template-columns:1fr}#bar,details{grid-column:1}}</style></head><body><main>
<section id="bar"><span id="state">연결 중</span><span id="info"></span></section>
<div class="col"><section class="pad"><h2>카메라 <small>노란 선을 누르면 색을 맞춥니다</small></h2><img id="cam" src="/stream" alt="카메라 화면"></section>
<section class="pad"><h2>실시간 지도 <small id="pos"></small></h2><canvas id="map" role="img" aria-label="주행 지도"></canvas></section></div>
<div class="col"><section id="chat"><div class="head"><div><h2>AI 어시스턴트 대화</h2><small>말이나 글로 차를 움직이거나 상태를 물어보세요</small></div><span id="on" class="off">오프라인</span></div>
<div id="log" aria-live="polite"></div>
<div id="quick"><small>빠른 명령:</small><button>현재 상태 알려줘</button><button class="b">출발해</button><button class="r">긴급 정지</button><button>속도 줄여줘</button><button>속도 높여줘</button><button id="p1" class="b"></button><button id="p2" class="b"></button><button>출발선에 놓았어</button></div>
<form id="f"><input id="cmd" autocomplete="off" aria-label="명령" placeholder="예: 학교로 가줘"><button type="button" id="mic">말하기</button><button id="send">전송</button></form></section>
<section class="pad"><h2>주행 명령 제어</h2><div id="drive"><button id="go">출발 (START)<span>자율주행 시작</span></button><button id="stop">긴급 정지 (E-STOP)<span>즉시 멈춤 · Esc 키</span></button></div></section></div>
<details><summary>설정</summary><div class="row"><label>갈림길 왼쪽 목적지 <input id="place_left" maxlength="10"></label><label>오른쪽 목적지 <input id="place_right" maxlength="10"></label></div><div id="set"></div><div class="row"><button id="swap"></button><button data-t="steer">조향 방향 반대로</button><button data-t="forward">앞뒤 반대로</button><button data-t="half">차선 폭 다시 배우기</button><button data-t="map">지도 지우기</button></div></details>
</main><script>
const $=s=>document.querySelector(s),names={speed:"속도 (%)",look:"부드러움 (흔들리면 크게)",gain:"가운데 맞추는 힘 (%)",width:"굵은 선 기준",sign_area:"표지판 크기 (%)",sign_hold:"정지 시간 (초, 0=계속 정지)",early:"코너 일찍 꺾기 (cm)",sign_wait:"표지판 보고 멈추기까지 (초)",tee_early:"갈림길 일찍 돌기 (cm)",tag_size:"태그 최소 크기 (px)",lane_cm:"차선 폭 (cm)",pivot:"회전 힘 (%)",wheel:"바퀴 지름 (cm)",track:"바퀴 간격 (cm)",goal_cm:"도착 거리 (0=길 끝)"};
let path=[],pid=-1,ln=0,fail=0,last=null;
async function send(o){try{const r=await fetch("/cmd",{method:"POST",headers:{"X-Mission":"1","Content-Type":"application/json"},body:JSON.stringify(o)});const t=await r.text();if(t!=="ok")add("화면",t)}catch(e){add("화면","명령을 보내지 못했습니다")}}
function add(w,t,at){const d=document.createElement("div"),p=document.createElement("p"),i=document.createElement("small");d.className=w==="나"?"m me":"m";p.textContent=t;i.textContent=(w==="나"?"나":w==="Qwen"?"어시스턴트 (Qwen)":w==="화면"?"화면":"어시스턴트")+" · "+(at||new Date().toTimeString().slice(0,8));d.append(p,i);$("#log").append(d);$("#log").scrollTop=1e9}
function online(v){$("#on").textContent=v?"온라인":"오프라인";$("#on").className=v?"":"off"}
for(const k in names){const l=document.createElement("label");l.textContent=names[k];const i=document.createElement("input");i.type="number";i.step="any";i.id="s_"+k;i.onchange=()=>send({a:"set",k,v:+i.value});l.append(i);$("#set").append(l)}
for(const k of["place_left","place_right"])$("#"+k).onchange=e=>send({a:"place",k,v:e.target.value});
$("#go").onclick=e=>{send({a:"go"});e.target.blur()};$("#stop").onclick=()=>send({a:"stop"});
document.querySelectorAll("#quick button").forEach(b=>b.onclick=()=>{send({a:"say",t:b.textContent});b.blur()});
$("#swap").onclick=()=>send({a:"toggle",k:"tag100"});document.querySelectorAll("[data-t]").forEach(b=>b.onclick=()=>send({a:"toggle",k:b.dataset.t}));
$("#cam").onclick=e=>{const r=e.target.getBoundingClientRect();send({a:"color",x:Math.round((e.clientX-r.left)/r.width*640),y:Math.round((e.clientY-r.top)/r.height*480)})};
$("#f").onsubmit=e=>{e.preventDefault();const t=$("#cmd").value;$("#cmd").value="";if(t.trim())send({a:"say",t})};
addEventListener("keydown",e=>{if(e.key==="Escape"||e.code==="Space"&&!/INPUT|BUTTON/.test(document.activeElement.tagName)){e.preventDefault();send({a:"stop"})}});
document.addEventListener("visibilitychange",()=>{if(document.hidden&&last&&last.busy)send({a:"stop"})});
const SR=window.SpeechRecognition||window.webkitSpeechRecognition;
$("#mic").onclick=()=>{if(!SR){add("화면","이 브라우저는 말하기를 지원하지 않습니다. PC의 Chrome에서 여세요");return}
 const r=new SR();r.lang="ko-KR";r.onstart=()=>$("#mic").className="on";r.onend=()=>$("#mic").className="";
 r.onerror=e=>add("화면","음성 인식 오류: "+e.error);r.onresult=e=>send({a:"say",t:e.results[0][0].transcript});r.start()};
async function poll(){const ac=new AbortController(),tm=setTimeout(()=>ac.abort(),1000);
 try{const d=await(await fetch(`/state?p=${path.length}&i=${pid}&l=${ln}`,{signal:ac.signal,cache:"no-store"})).json();fail=0;last=d;online(true);
  if(d.path_id!==pid){path=[];pid=d.path_id}path.length=Math.min(path.length,d.path_from);path.push(...d.path);
  for(const m of d.log){if(m[0]>ln){ln=m[0];add(m[1],m[2],m[3])}}
  $("#state").textContent=d.state;$("#info").textContent=`${d.goal?"목적지 "+d.goal+" · ":""}${d.source} · 가운데에서 ${d.offset===null?"-":Math.abs(d.offset)<0.5?"딱 맞음":(d.offset>0?"오른쪽 ":"왼쪽 ")+Math.abs(d.offset).toFixed(1)+"cm"}${d.cfg.use_tags?" · 태그 "+(d.tag?d.tag[0]+"번 "+d.tag[1].toFixed(0)+"px":"-"):""} · 표지판 ${d.sign?d.sign+"%":"-"} · 다음 갈림길 ${d.next?(d.next==="left"?"왼쪽":"오른쪽"):"-"} · 바퀴 ${d.wheels[0]} / ${d.wheels[1]}${d.imu?"":" · 방향 센서 없음"}`;
  $("#pos").textContent=`x ${d.x}cm, y ${d.y}cm, 방향 ${d.h}°`;$("#swap").textContent=d.cfg.tag100==="left"?"100번 왼쪽 / 200번 오른쪽 (바꾸기)":"100번 오른쪽 / 200번 왼쪽 (바꾸기)";
  $("#swap").hidden=!d.cfg.use_tags;
  ["#p1","#p2"].forEach((q,i)=>{if($(q).textContent!==d.quick[i])$(q).textContent=d.quick[i]});
  for(const k of["place_left","place_right"]){const i=$("#"+k);if(document.activeElement!==i)i.value=d.cfg[k]}
  for(const k in names){const i=$("#s_"+k);if(document.activeElement!==i)i.value=d.cfg[k]}draw(d)
 }catch(e){if(++fail>2){online(false);$("#state").textContent="프로그램과 연결이 끊겼습니다"}}clearTimeout(tm);setTimeout(poll,120)}
function draw(d){const c=$("#map"),r=devicePixelRatio||1,w=c.clientWidth,h=c.clientHeight;c.width=w*r;c.height=h*r;const g=c.getContext("2d");g.scale(r,r);
 let a=[-40,40,-40,40];for(const p of path){a[0]=Math.min(a[0],p[0]);a[1]=Math.max(a[1],p[0]);a[2]=Math.min(a[2],p[1]);a[3]=Math.max(a[3],p[1])}
 const s=Math.min(w/(a[1]-a[0]+50),h/(a[3]-a[2]+50)),X=x=>w/2+(x-(a[0]+a[1])/2)*s,Y=y=>h/2-(y-(a[2]+a[3])/2)*s;
 g.strokeStyle="#262d38";g.lineWidth=1;const st=s>1.2?20:50;g.beginPath();for(let x=-2000;x<=2000;x+=st){g.moveTo(X(x),0);g.lineTo(X(x),h);g.moveTo(0,Y(x));g.lineTo(w,Y(x))}g.stroke();
 g.lineJoin=g.lineCap="round";const pts=[...path,[d.x,d.y]];for(const [col,wd] of [["#e8c400",24],["#3a4252",22],["#ffd400",2]]){g.strokeStyle=col;g.lineWidth=Math.max(1.5,wd*s);g.beginPath();pts.forEach((p,i)=>i?g.lineTo(X(p[0]),Y(p[1])):g.moveTo(X(p[0]),Y(p[1])));g.stroke()}
 g.font="bold 13px sans-serif";g.textAlign="center";const mark=(t,x,y,col)=>{g.fillStyle=col;g.beginPath();g.arc(X(x),Y(y),6,0,7);g.fill();g.lineWidth=4;g.strokeStyle="#10141a";g.strokeText(t,X(x),Y(y)-11);g.fillText(t,X(x),Y(y)-11)};
 mark("출발",0,0,"#7aa7ff");const T={STOP:"정지",LEFT:"좌회전",RIGHT:"우회전"};for(const e of d.events)mark(T[e[0]]||e[0].slice(5),e[1],e[2],e[0].startsWith("GOAL")?"#5fd39a":e[0]==="STOP"?"#ff7b7f":"#c79bff");
 g.save();g.translate(X(d.x),Y(d.y));g.rotate(d.h*Math.PI/180);g.fillStyle="#e53935";g.strokeStyle="#fff";g.lineWidth=2;g.beginPath();g.moveTo(0,-15);g.lineTo(11,11);g.lineTo(-11,11);g.closePath();g.fill();g.stroke();g.restore();
 g.fillStyle="#a3adbd";g.font="12px sans-serif";g.textAlign="left";g.fillText("한 칸 "+st+"cm",8,h-8)}
poll();</script></body></html>"""
