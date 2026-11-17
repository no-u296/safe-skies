// Test our UI event handlers in a DOM/canvas stub; no browser or external services.
const assert=require('node:assert/strict');
const fs=require('node:fs');
const vm=require('node:vm');
const elements={};
const canvasContext=new Proxy({}, {get:(object,key)=>object[key]||(()=>{}),set:(object,key,value)=>{object[key]=value;return true;}});
function element(id){
 return elements[id]??=(
  {value:'',textContent:'',checked:['corridors','heightScale'].includes(id),disabled:false,listeners:{},children:[],
   addEventListener(name,fn){this.listeners[name]=fn;},on(){},classList:{toggle(){}},getContext(){return canvasContext;},
   getBoundingClientRect(){return {left:0,top:0,width:1000,height:460};},setPointerCapture(){},
   replaceChildren(){this.children=[];},appendChild(child){this.children.push(child);}}
 );
}
const makeFeature=(id,x,editable)=>({properties:{osm_id:id,height_editable:editable,modeled_height_m:20,modeled_height_source:editable?'scenario_default':'height_tag'},geometry:{type:'Polygon',coordinates:[[[x,0],[x+10,0],[x+10,10],[x,10],[x,0]]]}});
const base={status:'complete',revision:1,error:null,overrides:{},meshes:{},
 instance:{instance_id:'test',stops:[{stop_id:'A',distance_m:1000}]},
 config:{unknown_height_m:20,intervals:2,duration_s:150,altitude_ceiling_m:60,transit_half_band_m:2,separation_m:10},
 buildings:{features:[makeFeature('unknown-a',0,true),makeFeature('unknown-b',20,true),makeFeature('known',40,false)]}};
const pad={position_m:[0,0,0],surface:'nearby_free_ground_proxy',offset_m:0};
base.result={
 scenario:{dt_s:75,start_pads:[pad],landing_pads:[pad]},
 trajectory:{time_s:[0,75,150],position_m:[[[0,0,0],[20,10,10],[40,0,0]]],velocity_m_s:[[[0,0,0],[0,0,0],[0,0,0]]],acceleration_m_s2:[[[0,0,0],[0,0,0]]]},
 corridors:{drone_cells:[[{phase:'takeoff',z_min_m:0,z_max_m:12,footprint:{coordinates:[[[0,0],[1,0],[1,1],[0,1],[0,0]]]}}]],interval_cell_ids:[[0,0]],guide_paths_xy_m:[[[0,0],[40,0]]]},
 verification:{independent_feasible:true,joint_feasible:true,objective_recomputed:1,pairwise_minima:[]},metrics:{wall_time_s:1}
};
let current=structuredClone(base),posted=null;
const documentListeners={};const relayouts=[];
const context=vm.createContext({document:{getElementById:element,createElement:()=>element('generated-'+Math.random()),addEventListener(name,fn){documentListeners[name]=fn;}},window:{devicePixelRatio:1},console,
 setInterval(){},requestAnimationFrame(){},ResizeObserver:class{constructor(fn){this.fn=fn;}observe(){this.fn();}},
 Plotly:{react:async()=>{},restyle:async()=>{},relayout:async(id,update)=>{relayouts.push(update);}},
 fetch:async(url,options)=>{
  if(options){posted=JSON.parse(options.body);current={...structuredClone(base),status:'running',revision:2,result:null,overrides:posted.overrides};return {ok:true,json:async()=>({status:'running'})};}
  return {ok:true,json:async()=>structuredClone(current)};
 }});
vm.runInContext(fs.readFileSync('src/safe_skies/web/app.js','utf8'),context);
const tick=()=>new Promise(resolve=>setImmediate(resolve));
(async()=>{
 await tick();await tick();
 assert.match(element('scenarioLabel').textContent,/2 editable/);
 // A real map context-menu event selects the hit polygon and opens its inspector.
 const [x,y]=vm.runInContext('screen([5,5])',context);
 element('map').listeners.contextmenu({preventDefault(){},clientX:x,clientY:y,shiftKey:false});
 assert.match(element('buildingInfo').textContent,/unknown-a/);
 assert.equal(element('selectedCount').textContent,'1 buildings selected');
 const [x2,y2]=vm.runInContext('screen([25,5])',context);
 element('map').listeners.contextmenu({preventDefault(){},clientX:x2,clientY:y2,shiftKey:true});
 assert.equal(element('selectedCount').textContent,'2 buildings selected');
 element('delta').value='5';element('addHeight').onclick();
 assert.deepEqual(JSON.parse(vm.runInContext('JSON.stringify(draft)',context)),{'unknown-a':25,'unknown-b':25});
 element('clearSelection').onclick();element('selectUnknown').onclick();
 assert.equal(element('selectedCount').textContent,'2 buildings selected');
 // Atomic validation: one invalid operation must not partially alter selected heights.
 element('delta').value='-100';element('addHeight').onclick();
 assert.match(element('editMessage').textContent,/height/);
 assert.deepEqual(JSON.parse(vm.runInContext('JSON.stringify(draft)',context)),{'unknown-a':25,'unknown-b':25});
 element('duration').value='150';await element('optimize').onclick();await tick();
 assert.deepEqual(posted.overrides,{'unknown-a':25,'unknown-b':25});
 assert.equal(vm.runInContext('state.result',context),null);
 assert.equal(element('play').disabled,true);
 assert.equal(element('optimize').disabled,true);
 assert.match(element('status').textContent,/Rebuilding/);
 // A failed job displays no former trajectory and exposes its reason.
 current={...current,status:'failed',error:'No safe corridor'};
 await vm.runInContext('loadState()',context);
 assert.equal(element('play').disabled,true);
 assert.match(element('verification').children[0].textContent,/No safe corridor/);
 // Coordinated result: default view is SCP (verified); the toggle shows the baseline's conflict.
 const coordinated=structuredClone(base);
 const conflict={...base.result.verification,joint_feasible:false,pairwise_minima:[{drones:[0,0],minimum_distance_m:2,time_s:75}]};
 coordinated.result.modes={independent:{trajectory:base.result.trajectory,verification:conflict,corridors:base.result.corridors},
  coordinated:{trajectory:base.result.trajectory,verification:base.result.verification,corridors:base.result.corridors}};
 coordinated.result.metrics={wall_time_s:1,status:'verified_coordinated',price_of_realism_pct:0.5,objective_independent_same_timing:1,objective_coordinated:1.005,selected_timing:'delay drone 1 by 4 s',launch_delay_s:[4]};
 current={...coordinated,revision:3};element('mode').value='coordinated';
 await vm.runInContext('loadState()',context);
 const lines=()=>element('verification').children.map(c=>c.textContent).join('\n');
 assert.match(element('status').textContent,/Coordinated flights/);
 assert.equal(element('mode').disabled,false);
 assert.match(lines(),/Showing: coordinated/);
 assert.match(lines(),/VERIFIED/);
 assert.match(lines(),/Price of realism: 0\.500 %/);
 assert.match(lines(),/launch delays 4 s/);
 const kpis=()=>element('kpis').children.map(c=>c.children.map(x=>x.textContent).join('=')).join('|');
 assert.match(kpis(),/Status=Verified/);
 assert.match(kpis(),/Price of realism=\+0\.500 %/);
 assert.match(kpis(),/Launch delay=4 s/);
 // Telemetry, keyboard playback and camera presets.
 element('time').max=150;element('time').value=0;
 documentListeners.keydown({key:'ArrowRight',shiftKey:true,preventDefault(){},target:{tagName:'BODY'}});
 assert.equal(element('time').value,10);
 assert.match(element('telemetry').children[0].textContent,/D1 · takeoff · z .* m · .* m\/s/);
 documentListeners.keydown({key:' ',preventDefault(){},target:{tagName:'BODY'}});
 assert.equal(vm.runInContext('playing',context),true);
 documentListeners.keydown({key:' ',preventDefault(){},target:{tagName:'INPUT',type:'number'}});   // typing in a field must not toggle playback
 assert.equal(vm.runInContext('playing',context),true);
 documentListeners.keydown({key:'Home',preventDefault(){},target:{tagName:'BODY'}});
 assert.equal(vm.runInContext('playing',context),false);assert.equal(element('time').value,0);
 element('camTop').onclick();assert.equal(relayouts.length,1);assert.equal(relayouts[0]['scene.camera'].eye.z,2.4);
 // Queued edits relabel the primary button; reverting restores it.
 vm.runInContext("draft={'unknown-a':30}",context);vm.runInContext('updateSelection()',context);
 assert.match(element('optimize').textContent,/Apply 1 edit & optimize/);
 vm.runInContext('draft={}',context);vm.runInContext('updateSelection()',context);
 assert.equal(element('optimize').textContent,'Re-optimize');
 element('mode').value='independent';element('mode').onchange();
 assert.match(lines(),/Showing: independent baseline/);
 assert.match(lines(),/conflicts marked/);
 assert.equal(vm.runInContext('conflicts().length',context),1);
 // A cached result is labelled as such.
 const cachedState=structuredClone(coordinated);cachedState.result.cache={hit:true,key:'abc'};current={...cachedState,revision:4};
 await vm.runInContext('loadState()',context);
 assert.match(element('status').textContent,/from cache/);
 assert.match(kpis(),/Solve=⚡ cached/);
 console.log('Viewer UI handlers passed: right-click, multiselect, bulk edits, validation, restart, failure state, mode toggle, KPIs, telemetry, keyboard, cameras and cache label.');
})().catch(error=>{console.error(error);process.exitCode=1;});
