'use strict';
const $ = id => document.getElementById(id);
const colors = ['#2166c5','#d44960','#14856f','#9455b5','#cb8e20'];
let state=null, draft={}, selected=new Set(), active=null, lastHover=null;
let markerIndex=-1, playing=false, lastTick=0, rendering=false;
const map=$('map'), ctx=map.getContext('2d');
let view={scale:1,cx:0,cy:0,w:1,h:1}, drag=null, hoverId=null;
// Buildings are static between pans/zooms/selections, so paint them once into an offscreen layer.
const layer=document.createElement('canvas'), layerCtx=layer.getContext('2d');let layerDirty=true;
const dirtyLayer=()=>{layerDirty=true;};
const featureId = f=>f.properties.osm_id;
const polygons = g=>g.type==='MultiPolygon'?g.coordinates:[g.coordinates];
const editable = id=>state?.buildings.features.find(f=>featureId(f)===id)?.properties.height_editable;
const feature = id=>state?.buildings.features.find(f=>featureId(f)===id);
const applied = ()=>state?.overrides||{};
const has = (o,k)=>Object.prototype.hasOwnProperty.call(o,k);
let viewMode='coordinated';
// The solution currently on screen: coordinated (SCP) or the independent baseline.
function shown(){const r=state?.result;if(!r)return null;return r.modes?.[viewMode]||r.modes?.independent||{trajectory:r.trajectory,verification:r.verification,corridors:r.corridors};}
function conflicts(){const s=shown();if(!s)return [];return s.verification.pairwise_minima.filter(p=>p.minimum_distance_m<state.config.separation_m-1e-4);}
function heightFor(id){return has(draft,id)?draft[id]:state.config.unknown_height_m;}
function sameOverrides(a,b){return changedCount(a,b)===0;}
function changedCount(a,b){const keys=new Set([...Object.keys(a),...Object.keys(b)]);return [...keys].filter(k=>a[k]!==b[k]).length;}
function message(text){$('editMessage').textContent=text;}
function updateSelection(){
 $('selectedCount').textContent=`${selected.size} buildings selected`;
 const dirty=!sameOverrides(draft,applied());
 $('draftCount').textContent=dirty?'Edits queued. Shown flight uses the last applied heights.':'No unapplied edits';
 const edits=changedCount(draft,applied()),retimed=!!state&&Number($('duration').value)!==state.config.duration_s;
 $('optimize').textContent=edits?`Apply ${edits} edit${edits>1?'s':''} & optimize`:retimed?'Apply new duration & optimize':'Re-optimize';
 $('optimize').classList.toggle('dirty',edits>0||retimed);
 if(active){const p=feature(active).properties;
  $('buildingInfo').textContent=`${active} · ${p.height_editable?'editable assumption':p.modeled_height_source+' (read-only)'} · applied ${p.modeled_height_m.toFixed(1)} m`;
  $('height').value=p.height_editable?heightFor(active):p.modeled_height_m;
 }
 $('setHeight').disabled=!active||!editable(active)||state?.status==='running';
 $('resetHeight').disabled=!selected.size||state?.status==='running';
 dirtyLayer();drawMap();
}
$('duration').oninput=()=>updateSelection();
function choose(id,multiple=false){
 if(!id)return;
 active=id;
 if(!multiple)selected.clear();
 if(editable(id)){
  if(multiple&&selected.has(id))selected.delete(id);else selected.add(id);
 }
 updateSelection();
}
function validHeight(value){if(!Number.isFinite(value)||value<=0||value>300)throw Error('Use a height above 0 and at most 300 metres.');return value;}
function edit(fn){try{fn();message('');updateSelection();}catch(e){message(e.message);}}
$('setHeight').onclick=()=>edit(()=>{if(active&&editable(active))draft[active]=validHeight(Number($('height').value));});
$('resetHeight').onclick=()=>edit(()=>{for(const id of selected)delete draft[id];});
$('selectUnknown').onclick=()=>{selected=new Set(state.buildings.features.filter(f=>f.properties.height_editable).map(featureId));updateSelection();};
$('clearSelection').onclick=()=>{selected.clear();active=null;$('buildingInfo').textContent='Right-click an orange building in the map or 3D view.';updateSelection();};
$('addHeight').onclick=()=>edit(()=>{
 if(!selected.size)throw Error('Select buildings first, or choose Select all unknown.');
 const amount=Number($('delta').value);if(!Number.isFinite(amount))throw Error('Enter a finite addition.');
 const updates={};for(const id of selected)updates[id]=validHeight(heightFor(id)+amount);Object.assign(draft,updates);
});
$('setBulk').onclick=()=>edit(()=>{
 if(!selected.size)throw Error('Select buildings first.');
 const value=validHeight(Number($('bulkHeight').value));for(const id of selected)draft[id]=value;
});
$('resetAll').onclick=()=>edit(()=>{draft={};});
$('optimize').onclick=async()=>{
 playing=false;$('play').textContent='Play';$('time').value=0;
 try{
  const response=await fetch('/api/solve',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({overrides:draft,duration_s:Number($('duration').value)})});
  const data=await response.json();if(!response.ok)throw Error(data.error);
  message('');await loadState();
 }catch(e){message(e.message);}
};
// Position and velocity of every drone at time t (exact double-integrator motion inside an interval).
function kin(t){
 const r=state?.result;if(!r)return [];
 const a=shown().trajectory,dt=r.scenario.dt_s,k=Math.max(0,Math.min(Math.floor(t/dt),a.time_s.length-2)),tau=t-a.time_s[k];
 return a.position_m.map((p,i)=>{const v=a.velocity_m_s[i][k],c=a.acceleration_m_s2[i][k];
  return {pos:p[k].map((value,j)=>value+tau*v[j]+0.5*tau*tau*c[j]),vel:v.map((value,j)=>value+tau*c[j])};});
}
const sample=t=>kin(t).map(d=>d.pos);
const dist=(a,b)=>Math.hypot(...a.map((v,i)=>v-b[i]));
function telemetry(t,data){
 const box=$('telemetry');box.replaceChildren();
 const c=shown().corridors,k=Math.min(Math.floor(t/state.result.scenario.dt_s),state.config.intervals-1);
 data.forEach((d,i)=>{
  const phase=c.drone_cells[i][c.interval_cell_ids[i][k]].phase;
  addText(box,`D${i+1} · ${phase} · z ${d.pos[2].toFixed(1)} m · ${Math.hypot(...d.vel).toFixed(1)} m/s`,`drone d${i}`);
 });
 for(let i=0;i<data.length;i++)for(let j=i+1;j<data.length;j++){
  const d=dist(data[i].pos,data[j].pos),ok=d>=state.config.separation_m-1e-4;
  addText(box,`D${i+1}–D${j+1} now ${d.toFixed(1)} m ${ok?'':'· TOO CLOSE'}`,ok?'pair':'pair fail');
 }
}
function updateTime(){
 if(!state?.result)return;
 const t=Number($('time').value),data=kin(t),positions=data.map(d=>d.pos);
 $('clock').textContent=`${t.toFixed(1)} s`;telemetry(t,data);
 const k=Math.min(Math.floor(t/state.result.scenario.dt_s),state.config.intervals-1);
 const c=shown().corridors;
 $('phase').textContent=c.drone_cells.map((cells,i)=>`D${i+1}: ${cells[c.interval_cell_ids[i][k]].phase}`).join(' · ');
 if(markerIndex>=0)Plotly.restyle('scene',{x:[positions.map(p=>p[0])],y:[positions.map(p=>p[1])],z:[positions.map(p=>p[2])]},[markerIndex]);
 drawMap();
}
function pause(){playing=false;$('play').textContent='Play';}
function seek(t){$('time').value=Math.min(Number($('time').max),Math.max(0,t));updateTime();}
$('time').oninput=()=>{pause();updateTime();};
$('play').onclick=()=>{if(!state?.result)return;if(Number($('time').value)>=Number($('time').max))$('time').value=0;playing=!playing;$('play').textContent=playing?'Pause':'Play';lastTick=0;};
// Space plays/pauses, arrows step 1 s (Shift: 10 s), Home restarts; ignored while typing in a field.
if(document.addEventListener)document.addEventListener('keydown',e=>{
 const tag=(e.target?.tagName||'').toLowerCase();
 if(!state?.result||['input','select','textarea'].includes(tag)&&e.target.type!=='range')return;
 const step=e.shiftKey?10:1;
 if(e.key===' '){e.preventDefault();$('play').onclick();}
 else if(e.key==='ArrowRight'){e.preventDefault();pause();seek(Number($('time').value)+step);}
 else if(e.key==='ArrowLeft'){e.preventDefault();pause();seek(Number($('time').value)-step);}
 else if(e.key==='Home'){e.preventDefault();pause();seek(0);}
});
function animate(now){
 if(playing&&state?.result){
  if(lastTick&&now-lastTick>=75){
   $('time').value=Math.min(Number($('time').max),Number($('time').value)+(now-lastTick)/1000*(Number($('speed').value)||8));
   updateTime();lastTick=now;
   if(Number($('time').value)>=Number($('time').max)){playing=false;$('play').textContent='Play';}
  }else if(!lastTick)lastTick=now;
 }
 requestAnimationFrame(animate);
}
requestAnimationFrame(animate);
function cellMesh(cells){
 const data={x:[],y:[],z:[],i:[],j:[],k:[]};
 for(const cell of cells){
  const ring=cell.footprint.coordinates[0].slice(0,-1),base=data.x.length;
  for(const z of [cell.z_min_m,cell.z_max_m])for(const p of ring){data.x.push(p[0]);data.y.push(p[1]);data.z.push(z);}
  const faces=[[0,1,2],[0,2,3],[4,5,6],[4,6,7],[0,1,5],[0,5,4],[1,2,6],[1,6,5],[2,3,7],[2,7,6],[3,0,4],[3,4,7]];
  for(const face of faces){data.i.push(base+face[0]);data.j.push(base+face[1]);data.k.push(base+face[2]);}
 }
 return data;
}
async function renderScene(){
 if(!state)return;
 const traces=[],palette={recorded:'#869aa9',unknown:'#d6a45b',manual:'#a477c7'};
 for(const [key,mesh] of Object.entries(state.meshes))traces.push({type:'mesh3d',...mesh,color:palette[key],opacity:0.92,name:key==='recorded'?'OSM / levels × 3 m':key==='unknown'?'Unknown-height assumption':'Manual height',hovertemplate:'%{customdata}<extra>'+key+'</extra>',flatshading:true});
 const r=state.result;
 if(r){
  const s=shown();
  if($('corridors').checked)s.corridors.drone_cells.forEach((cells,i)=>traces.push({type:'mesh3d',...cellMesh(cells),color:colors[i],opacity:0.12,hoverinfo:'skip',name:`D${i+1} corridor`,showlegend:false}));
  s.trajectory.position_m.forEach((p,i)=>traces.push({type:'scatter3d',x:p.map(v=>v[0]),y:p.map(v=>v[1]),z:p.map(v=>v[2]),mode:'lines',line:{color:colors[i],width:5},name:`Drone ${i+1} · ${state.instance.stops[i].stop_id}`}));
  if($('guides').checked)s.corridors.guide_paths_xy_m.forEach((p,i)=>{
   const z=s.corridors.drone_cells[i][1].z_min_m+state.config.transit_half_band_m;
   traces.push({type:'scatter3d',x:p.map(v=>v[0]),y:p.map(v=>v[1]),z:p.map(()=>z),mode:'lines',line:{color:colors[i],width:2,dash:'dash'},hoverinfo:'skip',showlegend:false});
  });
  const pads=[...r.scenario.start_pads,...r.scenario.landing_pads];
  traces.push({type:'scatter3d',x:pads.map(p=>p.position_m[0]),y:pads.map(p=>p.position_m[1]),z:pads.map(p=>p.position_m[2]),mode:'markers',marker:{size:4,symbol:'diamond',color:'#132d40'},text:pads.map(p=>p.surface),name:'Surface pads',hovertemplate:'%{text}<extra></extra>'});
  const hits=conflicts().map(p=>{const q=sample(p.time_s);return q[p.drones[0]].map((v,j)=>(v+q[p.drones[1]][j])/2);});
  if(hits.length)traces.push({type:'scatter3d',x:hits.map(h=>h[0]),y:hits.map(h=>h[1]),z:hits.map(h=>h[2]),mode:'markers',marker:{size:9,symbol:'x',color:'#c0392b'},text:conflicts().map(p=>`D${p.drones[0]+1}–D${p.drones[1]+1}: ${p.minimum_distance_m.toFixed(2)} m at ${p.time_s.toFixed(1)} s`),name:'Separation conflict',hovertemplate:'%{text}<extra></extra>'});
  const positions=sample(Number($('time').value));markerIndex=traces.length;
  traces.push({type:'scatter3d',x:positions.map(p=>p[0]),y:positions.map(p=>p[1]),z:positions.map(p=>p[2]),mode:'markers',marker:{size:5,color:colors.slice(0,positions.length)},showlegend:false,hoverinfo:'skip'});
 }else markerIndex=-1;
 const scene=$('scene');
 const coords=state.buildings.features.flatMap(f=>polygons(f.geometry).flatMap(p=>p[0]));
 const xs=coords.map(p=>p[0]),ys=coords.map(p=>p[1]);
 const dx=Math.max(...xs)-Math.min(...xs),dy=Math.max(...ys)-Math.min(...ys);
 const aspect=$('heightScale').checked?{aspectmode:'manual',aspectratio:{x:1,y:dy/dx,z:6*state.config.altitude_ceiling_m/dx}}:{aspectmode:'data'};
 await Plotly.react(scene,traces,{margin:{l:0,r:0,t:10,b:0},paper_bgcolor:'white',legend:{x:0,y:1,font:{size:11}},scene:{uirevision:state.instance.instance_id,...aspect,camera:{eye:{x:0.8,y:-1.4,z:0.9}},xaxis:{title:'East (m)'},yaxis:{title:'North (m)'},zaxis:{title:'Altitude (m)',range:[0,Math.max(40,state.config.altitude_ceiling_m)]}},uirevision:state.instance.instance_id},{responsive:true,displaylogo:false});
 if(!scene._editorEvents){
  scene.on('plotly_hover',event=>{const p=event.points[0];lastHover=typeof p.customdata==='string'&&feature(p.customdata)?p.customdata:null;});
  scene.on('plotly_unhover',()=>{lastHover=null;});
  scene.addEventListener('contextmenu',event=>{if(lastHover){event.preventDefault();choose(lastHover,event.shiftKey);}});
  scene._editorEvents=true;
 }
}
const cameras={iso:{eye:{x:0.8,y:-1.4,z:0.9}},top:{eye:{x:0,y:0,z:2.4},up:{x:0,y:1,z:0}},side:{eye:{x:0,y:-2.4,z:0.3}}};
for(const [id,name] of [['camIso','iso'],['camTop','top'],['camSide','side']])$(id).onclick=()=>{if(state)Plotly.relayout('scene',{'scene.camera':cameras[name]});};
$('heightScale').onchange=()=>renderScene();
$('mode').onchange=()=>{viewMode=$('mode').value;if(state?.result){updateTime();summaries();renderScene();drawMap();}};
$('corridors').onchange=()=>{renderScene();drawMap();};$('guides').onchange=()=>{renderScene();drawMap();};
function fitMap(){
 if(!state)return;
 const points=state.buildings.features.flatMap(f=>polygons(f.geometry).flatMap(p=>p[0]));
 const xs=points.map(p=>p[0]),ys=points.map(p=>p[1]);
 const minx=Math.min(...xs),maxx=Math.max(...xs),miny=Math.min(...ys),maxy=Math.max(...ys);
 view.cx=(minx+maxx)/2;view.cy=(miny+maxy)/2;view.scale=Math.min((view.w-40)/(maxx-minx),(view.h-40)/(maxy-miny));
}
function screen(p){return [(p[0]-view.cx)*view.scale+view.w/2,view.h/2-(p[1]-view.cy)*view.scale];}
function world(p){return [(p[0]-view.w/2)/view.scale+view.cx,(view.h/2-p[1])/view.scale+view.cy];}
function pathPolygon(polygon,c=ctx){c.beginPath();for(const ring of polygon){ring.forEach((p,i)=>{const [x,y]=screen(p);if(i)c.lineTo(x,y);else c.moveTo(x,y);});c.closePath();}}
function paintBuildings(c){
 const picked=[];
 for(const f of state.buildings.features){const p=f.properties;
  if(selected.has(p.osm_id)){picked.push(f);continue;}
  c.fillStyle=p.modeled_height_source==='manual_override'?'#b394cf':p.height_editable?'#e0b877':'#b8c6cf';
  c.strokeStyle='#788f9f';c.lineWidth=0.5;
  for(const poly of polygons(f.geometry)){pathPolygon(poly,c);c.fill('evenodd');c.stroke();}
 }
 for(const f of picked){const p=f.properties;  // selected last, so the green outline is never overpainted
  c.fillStyle=p.modeled_height_source==='manual_override'?'#b394cf':'#e0b877';c.strokeStyle='#0b9b64';c.lineWidth=2.5;
  for(const poly of polygons(f.geometry)){pathPolygon(poly,c);c.fill('evenodd');c.stroke();}
 }
}
function drawMap(){
 if(!state)return;
 const ratio=window.devicePixelRatio||1;ctx.setTransform(ratio,0,0,ratio,0,0);ctx.clearRect(0,0,view.w,view.h);
 if(layerDirty||layer.width!==map.width||layer.height!==map.height){
  layer.width=map.width;layer.height=map.height;layerCtx.setTransform(ratio,0,0,ratio,0,0);layerCtx.clearRect(0,0,view.w,view.h);
  paintBuildings(layerCtx);layerDirty=false;
 }
 ctx.drawImage(layer,0,0,view.w,view.h);
 const r=state.result;if(!r)return;
 const s=shown(),t=Number($('time').value),kNow=Math.min(Math.floor(t/r.scenario.dt_s),s.trajectory.time_s.length-1),now=sample(t);
 s.corridors.drone_cells.forEach((cells,i)=>{
  if($('corridors').checked)for(const c of cells){ctx.fillStyle=colors[i]+'17';ctx.strokeStyle=colors[i]+'65';ctx.lineWidth=0.6;pathPolygon(c.footprint.coordinates);ctx.fill();ctx.stroke();}
 });
 s.trajectory.position_m.forEach((points,i)=>{
  const trace=(upTo,end)=>{ctx.beginPath();points.slice(0,upTo+1).forEach((p,k)=>{const [x,y]=screen(p);if(k)ctx.lineTo(x,y);else ctx.moveTo(x,y);});if(end){const [x,y]=screen(end);ctx.lineTo(x,y);}ctx.stroke();};
  ctx.strokeStyle=colors[i];ctx.lineWidth=1.4;ctx.globalAlpha=0.35;trace(points.length-1);   // whole route, faint
  ctx.globalAlpha=1;ctx.lineWidth=2.6;trace(kNow,now[i]);                                  // already flown, bold
 });
 for(const p of [...r.scenario.start_pads,...r.scenario.landing_pads]){const [x,y]=screen(p.position_m);ctx.fillStyle='#173147';ctx.fillRect(x-3,y-3,6,6);}
 for(const p of conflicts()){const q=sample(p.time_s),[x,y]=screen(q[p.drones[0]].map((v,j)=>(v+q[p.drones[1]][j])/2));ctx.strokeStyle='#c0392b';ctx.lineWidth=2.5;ctx.beginPath();ctx.moveTo(x-7,y-7);ctx.lineTo(x+7,y+7);ctx.moveTo(x+7,y-7);ctx.lineTo(x-7,y+7);ctx.stroke();}
 now.forEach((p,i)=>{const [x,y]=screen(p);ctx.beginPath();ctx.arc(x,y,6,0,Math.PI*2);ctx.fillStyle=colors[i];ctx.fill();ctx.strokeStyle='white';ctx.lineWidth=2;ctx.stroke();});
}
function insideRing(point,ring){let yes=false;for(let i=0,j=ring.length-1;i<ring.length;j=i++){const a=ring[i],b=ring[j];if((a[1]>point[1])!==(b[1]>point[1])&&point[0]<(b[0]-a[0])*(point[1]-a[1])/(b[1]-a[1])+a[0])yes=!yes;}return yes;}
function hitAt(event){
 if(!state)return null;
 const rect=map.getBoundingClientRect(),p=world([event.clientX-rect.left,event.clientY-rect.top]);
 for(const f of [...state.buildings.features].reverse())for(const poly of polygons(f.geometry))if(insideRing(p,poly[0])&&!poly.slice(1).some(ring=>insideRing(p,ring)))return featureId(f);
 return null;
}
map.addEventListener('contextmenu',e=>{e.preventDefault();choose(hitAt(e),e.shiftKey);});
map.addEventListener('pointerdown',e=>{if(e.button===0){drag={x:e.clientX,y:e.clientY,cx:view.cx,cy:view.cy,moved:false};map.setPointerCapture(e.pointerId);}});
function describe(id){const p=feature(id).properties;return `${id} · ${p.modeled_height_m.toFixed(1)} m · ${p.height_editable?'unknown height (right-click to edit)':p.modeled_height_source==='manual_override'?'manual assumption':'recorded, read-only'}`;}
map.addEventListener('pointermove',e=>{
 if(!drag){const id=hitAt(e);if(id!==hoverId){hoverId=id;$('mapInfo').textContent=id?describe(id):'';}return;}const dx=e.clientX-drag.x,dy=e.clientY-drag.y;if(Math.abs(dx)+Math.abs(dy)>4)drag.moved=true;if(drag.moved){view.cx=drag.cx-dx/view.scale;view.cy=drag.cy+dy/view.scale;dirtyLayer();drawMap();}});
map.addEventListener('pointerleave',()=>{hoverId=null;$('mapInfo').textContent='';});
map.addEventListener('pointerup',e=>{if(drag&&!drag.moved)choose(hitAt(e),e.shiftKey);drag=null;});
map.addEventListener('wheel',e=>{e.preventDefault();const rect=map.getBoundingClientRect(),p=[e.clientX-rect.left,e.clientY-rect.top],before=world(p);view.scale=Math.min(25,Math.max(0.05,view.scale*Math.exp(-e.deltaY*0.001)));const after=world(p);view.cx+=before[0]-after[0];view.cy+=before[1]-after[1];dirtyLayer();drawMap();},{passive:false});
map.addEventListener('dblclick',()=>{fitMap();dirtyLayer();drawMap();});
new ResizeObserver(()=>{const rect=map.getBoundingClientRect(),ratio=window.devicePixelRatio||1,first=view.w===1;view.w=rect.width;view.h=rect.height;map.width=rect.width*ratio;map.height=rect.height*ratio;if(first||state&&!state._mapFitted){fitMap();if(state)state._mapFitted=true;}dirtyLayer();drawMap();}).observe(map);
function addText(parent,text,className){const p=document.createElement('div');p.textContent=text;if(className)p.className=className;parent.appendChild(p);}
function kpi(label,value,className=''){const box=document.createElement('div');box.className='kpi '+className;addText(box,label,'k');addText(box,value,'v');$('kpis').appendChild(box);}
function summaries(){
 const r=state.result,v=$('verification'),pads=$('pads');v.replaceChildren();pads.replaceChildren();$('kpis').replaceChildren();
 if(!r){addText(v,state.status==='failed'?`Failed: ${state.error}`:'Planning corridors and optimizing…');return;}
 const report=shown().verification,m=r.metrics;
 const coordinated=!!r.modes?.coordinated;
 addText(v,`Showing: ${coordinated&&viewMode==='coordinated'?'coordinated (SCP)':'independent baseline'}`);
 if(coordinated){
  addText(v,m.status==='verified_coordinated'?'Coordinated solution: VERIFIED':'Coordinated solution: FAILED',m.status==='verified_coordinated'?'pass':'fail');
  if(m.price_of_realism_pct!=null)addText(v,`Price of realism: ${m.price_of_realism_pct.toFixed(3)} % (vs same-timing independent ${m.objective_independent_same_timing.toFixed(3)} → ${m.objective_coordinated.toFixed(3)} m²/s³)`);
  addText(v,`Timing: ${m.selected_timing}${m.launch_delay_s.some(d=>d>0)?' · launch delays '+m.launch_delay_s.map(d=>d.toFixed(0)+' s').join(' / '):''}`);
 }else if(r.coordination_error)addText(v,`Coordination failed: ${r.coordination_error}`,'fail');
 addText(v,'Individual continuous checks: '+(report.independent_feasible?'PASS':'FAIL'),report.independent_feasible?'pass':'fail');
 addText(v,'Pairwise separation: '+(report.joint_feasible?'PASS':'FAIL — conflicts marked ✕'),report.joint_feasible?'pass':'fail');
 addText(v,`Control effort: ${report.objective_recomputed.toFixed(3)} m²/s³`);
 addText(v,r.cache?.hit?`Loaded from cache (originally solved in ${r.metrics.wall_time_s.toFixed(1)} s)`:`Total build + solve + verify: ${r.metrics.wall_time_s.toFixed(1)} s`);
 const closest=Math.min(...report.pairwise_minima.map(p=>p.minimum_distance_m));
 const safe=report.independent_feasible&&report.joint_feasible;
 kpi('Status',coordinated&&viewMode==='coordinated'?(m.status==='verified_coordinated'?'Verified':'Failed'):safe?'Feasible':'Conflicts',safe?'pass':'fail');
 kpi('Control effort',`${report.objective_recomputed.toFixed(2)} m²/s³`);
 if(coordinated&&viewMode==='coordinated'&&m.price_of_realism_pct!=null)kpi('Price of realism',`+${m.price_of_realism_pct.toFixed(3)} %`);
 if(Number.isFinite(closest))kpi('Closest pair',`${closest.toFixed(2)} m / ${state.config.separation_m} m`,closest>=state.config.separation_m-1e-4?'pass':'fail');
 if(coordinated&&viewMode==='coordinated'&&m.launch_delay_s?.some(d=>d>0))kpi('Launch delay',m.launch_delay_s.map(d=>d.toFixed(0)+' s').join(' / '));
 kpi('Solve',r.cache?.hit?'⚡ cached':`${r.metrics.wall_time_s.toFixed(1)} s`);
 for(const p of report.pairwise_minima)addText(v,`D${p.drones[0]+1}–D${p.drones[1]+1}: ${p.minimum_distance_m.toFixed(3)} m at ${p.time_s.toFixed(2)} s (requires ${state.config.separation_m} m)`);
 addText(v,'Verified under the saved height assumptions.');
 r.scenario.start_pads.forEach((p,i)=>{const goal=r.scenario.landing_pads[i];addText(pads,`Drone ${i+1}: ${state.instance.stops[i].stop_id} · ${(state.instance.stops[i].distance_m/1000).toFixed(2)} km`,'pad');addText(pads,`Launch: ${p.surface}, z=${p.position_m[2].toFixed(1)} m, offset ${p.offset_m.toFixed(1)} m`);addText(pads,`Delivery: ${goal.surface}, z=${goal.position_m[2].toFixed(1)} m, offset ${goal.offset_m.toFixed(1)} m`);addText(pads,`${shown().corridors.drone_cells[i].length} certified convex regions`);});
}
async function loadState(){
 if(rendering)return;rendering=true;
 try{
  const response=await fetch('/api/state');if(!response.ok)throw Error('Could not load viewer state.');
  const old=state;state=await response.json();draft={...state.overrides};playing=false;$('play').textContent='Play';$('time').value=0;$('clock').textContent='0.0 s';$('phase').textContent='';dirtyLayer();
  $('duration').value=state.config.duration_s;$('time').max=state.config.duration_s;
  $('play').disabled=!state.result;$('time').disabled=!state.result;$('speed').disabled=!state.result;$('optimize').disabled=state.status==='running';
  for(const id of ['setHeight','resetHeight','selectUnknown','clearSelection','addHeight','setBulk','resetAll','height','bulkHeight','delta','duration'])$(id).disabled=state.status==='running';
  const editableCount=state.buildings.features.filter(f=>f.properties.height_editable).length;
  $('scenarioLabel').textContent=`${state.instance.stops.length} drones · ${state.buildings.features.length} buildings · ${editableCount} editable`;
  $('mode').disabled=!state.result?.modes?.coordinated;if($('mode').disabled){viewMode='independent';$('mode').value='independent';}else{viewMode=$('mode').value;}
  $('status').textContent=state.status==='complete'?(state.result?.modes?.coordinated?'Coordinated flights optimized · checks below':'Independent flights optimized · checks below')+(state.result?.cache?.hit?' · ⚡ from cache':''):state.status==='running'?'Rebuilding corridors & optimizing…':`Optimization failed: ${state.error||''}`;
  $('status').className=state.status;document.title=(state.status==='running'?'⏳ ':'')+'Safe Skies · Flight laboratory';
  if(!state.result)$('telemetry').replaceChildren();
  if(!old){fitMap();state._mapFitted=true;}
  updateSelection();summaries();await renderScene();updateTime();drawMap();
 }catch(e){message(e.message);}finally{rendering=false;}
}
setInterval(async()=>{if(rendering||!state)return;try{const response=await fetch('/api/status');const status=await response.json();if(status.status!==state.status||status.revision!==state.revision)await loadState();
   else if(status.status==='running')$('status').textContent=`Rebuilding corridors & optimizing… ${Math.round(status.elapsed_s)} s`;}catch(e){$('status').textContent='Backend disconnected. Restart scripts/viewer.py.';}},1000);
loadState();
